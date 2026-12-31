// SPDX-License-Identifier: GPL-2.0-only
//! V3D CPU-job executors (no MMIO).
//!
//! Mirrors the pure-data half of upstream V3D CPU-job dispatch in
//! `v3d_sched.c` (7.2 lines):
//!
//! * `v3d_rewrite_csd_job_wg_counts_from_indirect` — lines 408-452
//! * `v3d_timestamp_query`                         — lines 454-472
//! * `v3d_reset_timestamp_queries`                 — lines 474-492
//! * `write_to_buffer{,_32,_64}`                   — lines 494-511
//! * `v3d_copy_query_results`                      — lines 513-552
//! * `v3d_write_performance_query_result`          — lines 582-620
//! * `v3d_copy_performance_query`                  — lines 622-654
//!
//! Plus the BO-handle count table `cpu_job_bo_handle_count[]` from
//! `v3d_submit.c:1372-1379` and the reset-timestamp offset stride from
//! `v3d_submit.c:807` (`reset.offset + 8 * i`), and the submit-time bound
//! checks of 7.4 `v3d_submit.c`: `v3d_check_copy_extent` (:1382-1407) and
//! `v3d_cpu_job_bounds_check` (:1410-1499).
//!
//! These executors mutate raw byte buffers (BO CPU maps) and register-image
//! `args->cfg[]` arrays. Because the BO offsets come from userspace ioctls
//! and are not guaranteed to be aligned, we use `to_le_bytes`/`from_le_bytes`
//! rather than pointer casts (upstream C dereferences a `u64 *` — legal there
//! because the DRM UAPI ABI aligns those offsets, but we prefer the checked,
//! alignment-agnostic form on principle).
//!
//! Every fallible operation returns `Result<_, CpuJobError>` — upstream
//! `WARN_ON`/`BUG_ON` conditions map to `Err`, never to a panic.

use crate::pigra_regs::csd::V3D_CSD_CFG012_WG_COUNT_SHIFT;

/// Errors from CPU-job executors. `OutOfBounds` = an offset/index reaches
/// past a slice's end; `Overflow` = checked arithmetic (`checked_mul`,
/// `checked_add`) saturated, or an upstream `WARN_ON` condition (e.g. the
/// `cfg[4] == ~0` guard at v3d_sched.c:431, or a workgroup count so large
/// that `<< 16` would clip its top bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CpuJobError {
    OutOfBounds,
    Overflow,
}

/// Mirrors `enum v3d_cpu_job_type` (7.2 v3d_drv.h:438-445).
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CpuJobType {
    IndirectCsd = 1,
    TimestampQuery = 2,
    ResetTimestampQuery = 3,
    CopyTimestampQuery = 4,
    ResetPerformanceQuery = 5,
    CopyPerformanceQuery = 6,
}

/// The most BOs a CPU job takes, the largest entry of
/// `cpu_job_bo_handle_count[]` (7.4 v3d_submit.c:1372-1379: COPY_TIMESTAMP's
/// two); `bo_handle_count_matches_upstream_table` keeps it the maximum.
pub const CPU_JOB_BOS_MAX: usize = 2;

impl CpuJobType {
    /// Mirrors `cpu_job_bo_handle_count[]` v3d_submit.c:1372-1379: 1,1,1,2,0,1.
    pub const fn bo_handle_count(self) -> u32 {
        match self {
            CpuJobType::IndirectCsd => 1,
            CpuJobType::TimestampQuery => 1,
            CpuJobType::ResetTimestampQuery => 1,
            CpuJobType::CopyTimestampQuery => 2,
            CpuJobType::ResetPerformanceQuery => 0,
            CpuJobType::CopyPerformanceQuery => 1,
        }
    }
}

/// Sentinel `0xffffffff` = "uniform rewrite not needed" (v3d_sched.c:434-435).
pub const WG_UNIFORM_REWRITE_NONE: u32 = 0xffff_ffff;

/// `DIV_ROUND_UP(wg_size, 16)` — batches-per-workgroup rounding divisor
/// (v3d_sched.c:422).
pub const CSD_WG_PER_BATCH: u32 = 16;

/// Each timestamp query value is a `u64`; reset offsets step by 8 bytes
/// (`reset.offset + 8 * i`, v3d_submit.c:807).
pub const TIMESTAMP_QUERY_STRIDE: u32 = 8;

/// Per-perfmon stride inside a perf-query result row.
/// Upstream uses `DRM_V3D_MAX_PERF_COUNTERS` at v3d_sched.c:586-588 (the
/// `offset += DRM_V3D_MAX_PERF_COUNTERS` step). Value 32 mirrors
/// `include/uapi/drm/v3d_drm.h`.
pub const PERF_COUNTERS_PER_PERFMON: usize = 32;

/// Number of workgroup dimensions (X, Y, Z) written by indirect-CSD
/// (`args->cfg[0..3]`, v3d_sched.c:415-417).
const WG_DIMENSIONS: usize = 3;

/// Maximum workgroup count representable in the 16-bit `NUM_WGS_[XYZ]` field
/// (bits 31:16 of CFG0/1/2). Anything larger would lose bits under
/// `<< V3D_CSD_CFG012_WG_COUNT_SHIFT`. Userspace clamps to 65535 already
/// (per the CSD IOCTL contract); we reject overflow rather than truncating.
const WG_COUNT_MAX: u32 = 0xffff;

/// V3D generation at which `num_batches - 1` was replaced by `num_batches`.
/// Upstream comment: "V3D 7.1.6 and later don't subtract 1 from the number
/// of batches" (v3d_sched.c:426). Encoded as (ver, rev).
const NUM_BATCHES_NO_MINUS_ONE_VER: u32 = 71;
const NUM_BATCHES_NO_MINUS_ONE_REV: u32 = 6;

/// Number of `u32` words in the CSD `args->cfg[]` image the CPU-job path
/// touches (0..=6 populated by userspace; index 4 patched here). Kept as
/// a slice-length hint for the parameter type.
pub const CSD_CFG_WORDS: usize = 7;

/// Read three little-endian `u32` workgroup counts at `offset` of the
/// wg-counts BO (v3d_sched.c:413 `wg_counts = (uint32_t *)(vaddr + offset)`).
///
/// Returns `Err(OutOfBounds)` if `offset + 12 > bo.len()`; `Err(Overflow)`
/// on `u32`/`usize` arithmetic overflow.
pub fn read_wg_counts(bo: &[u8], offset: u32) -> Result<[u32; WG_DIMENSIONS], CpuJobError> {
    let off = offset as usize;
    let end = off
        .checked_add(WG_DIMENSIONS * core::mem::size_of::<u32>())
        .ok_or(CpuJobError::Overflow)?;
    if end > bo.len() {
        return Err(CpuJobError::OutOfBounds);
    }
    let mut out = [0u32; WG_DIMENSIONS];
    for (i, slot) in out.iter_mut().enumerate() {
        let base = off + i * core::mem::size_of::<u32>();
        let bytes: [u8; 4] = bo[base..base + 4]
            .try_into()
            .map_err(|_| CpuJobError::OutOfBounds)?;
        *slot = u32::from_le_bytes(bytes);
    }
    Ok(out)
}

/// v3d_sched.c:415-431. Populates `cfg[0..3]` with
/// `wg_counts[i] << V3D_CSD_CFG012_WG_COUNT_SHIFT` and, unless any workgroup
/// dimension is zero, `cfg[4]` with the batch count.
///
/// Returns `Ok(false)` if any `wg_counts[i] == 0` — upstream `goto unmap_bo`
/// leaves `cfg[4]` untouched and skips the uniform rewrite (v3d_sched.c:420).
/// The caller MUST also skip [`rewrite_wg_uniforms`] on `Ok(false)`.
///
/// On non-zero counts: `num_batches = div_ceil(wg_size, CSD_WG_PER_BATCH) *
/// wg_counts[0]*wg_counts[1]*wg_counts[2]` via `checked_mul` (Err(Overflow)
/// on overflow). `cfg[4] = num_batches - 1` if
/// `ver < 71 || (ver == 71 && rev < 6)` else `num_batches`
/// (v3d_sched.c:425-429). Upstream `WARN_ON(cfg[4] == ~0)` → Err(Overflow).
///
/// Workgroup counts > `0xffff` would lose their top bits under the 16-bit
/// shift; userspace clamps to 65535 already, so we reject them with
/// Err(Overflow) rather than silently truncating.
pub fn rewrite_csd_wg_counts(
    cfg: &mut [u32; CSD_CFG_WORDS],
    wg_counts: [u32; WG_DIMENSIONS],
    wg_size: u32,
    ver: u32,
    rev: u32,
) -> Result<bool, CpuJobError> {
    // Reject counts that would clip under the `<< 16` shift.
    for &c in &wg_counts {
        if c > WG_COUNT_MAX {
            return Err(CpuJobError::Overflow);
        }
    }

    // Always write cfg[0..3] first — upstream does this before the zero-check
    // (v3d_sched.c:415-417 run before the `goto unmap_bo`).
    for i in 0..WG_DIMENSIONS {
        cfg[i] = wg_counts[i] << V3D_CSD_CFG012_WG_COUNT_SHIFT;
    }

    if wg_counts.contains(&0) {
        return Ok(false);
    }

    let batches_per_wg = wg_size.div_ceil(CSD_WG_PER_BATCH);
    let mut num_batches = batches_per_wg;
    for &c in &wg_counts {
        num_batches = num_batches.checked_mul(c).ok_or(CpuJobError::Overflow)?;
    }

    let use_minus_one = ver < NUM_BATCHES_NO_MINUS_ONE_VER
        || (ver == NUM_BATCHES_NO_MINUS_ONE_VER && rev < NUM_BATCHES_NO_MINUS_ONE_REV);
    let cfg4 = if use_minus_one {
        num_batches.checked_sub(1).ok_or(CpuJobError::Overflow)?
    } else {
        num_batches
    };

    // Upstream `WARN_ON(args->cfg[4] == ~0)` — v3d_sched.c:431.
    if cfg4 == u32::MAX {
        return Err(CpuJobError::Overflow);
    }
    cfg[4] = cfg4;
    Ok(true)
}

/// v3d_sched.c:433-439. For each `i in 0..3`, if
/// `offsets[i] != WG_UNIFORM_REWRITE_NONE`, write `wg_counts[i]` at
/// `indirect[offsets[i]]` (a `u32` slot).
///
/// Upstream has no bounds check; we return `Err(OutOfBounds)` if the index
/// is out of range.
pub fn rewrite_wg_uniforms(
    indirect: &mut [u32],
    offsets: [u32; WG_DIMENSIONS],
    wg_counts: [u32; WG_DIMENSIONS],
) -> Result<(), CpuJobError> {
    for i in 0..WG_DIMENSIONS {
        if offsets[i] == WG_UNIFORM_REWRITE_NONE {
            continue;
        }
        let idx = offsets[i] as usize;
        let slot = indirect.get_mut(idx).ok_or(CpuJobError::OutOfBounds)?;
        *slot = wg_counts[i];
    }
    Ok(())
}

/// Write an unaligned little-endian `u64` at `bo[offset..offset+8]`.
/// Helper for the timestamp paths; bounds-checked.
fn write_u64_le(bo: &mut [u8], offset: usize, value: u64) -> Result<(), CpuJobError> {
    let end = offset.checked_add(8).ok_or(CpuJobError::Overflow)?;
    if end > bo.len() {
        return Err(CpuJobError::OutOfBounds);
    }
    bo[offset..end].copy_from_slice(&value.to_le_bytes());
    Ok(())
}

/// v3d_sched.c:455-458. For each `i`, write LE `u64` at
/// `bo[offsets[i]..offsets[i]+8]` = `if i == 0 { now_ns } else { 0 }`.
///
/// Bounds-checked per element. Upstream dereferences a `u64 *` at the raw
/// offset; we use `copy_from_slice` so unaligned `offsets[i]` are accepted.
pub fn write_timestamp_queries(
    bo: &mut [u8],
    offsets: &[u32],
    now_ns: u64,
) -> Result<(), CpuJobError> {
    for (i, &off) in offsets.iter().enumerate() {
        let value = if i == 0 { now_ns } else { 0 };
        write_u64_le(bo, off as usize, value)?;
    }
    Ok(())
}

/// The `i`-th RESET_TIMESTAMP_QUERY offset, `reset.offset + 8 * i`
/// (7.4 v3d_submit.c:807): `u32` arithmetic in C (`offset` is `u32`, `i`
/// `unsigned int`), so it wraps modulo 2^32 there and here alike — the one
/// definition the submit-time bound check ([`cpu_job_bounds_check`]) and the
/// executor ([`reset_timestamp_queries`]) share, so a query the check admits
/// is the query the run writes.
pub const fn reset_timestamp_offset(base_offset: u32, i: u32) -> u32 {
    base_offset.wrapping_add(TIMESTAMP_QUERY_STRIDE.wrapping_mul(i))
}

/// v3d_submit.c:807 + v3d_sched.c:476-478. Write LE `u64` 0 at
/// [`reset_timestamp_offset`]`(base_offset, i)` for `i in 0..count`.
///
/// Each write is bounds-checked (`Err(OutOfBounds)` past the BO); the submit
/// refuses those offsets first ([`cpu_job_bounds_check`]).
pub fn reset_timestamp_queries(
    bo: &mut [u8],
    base_offset: u32,
    count: u32,
) -> Result<(), CpuJobError> {
    for i in 0..count {
        write_u64_le(bo, reset_timestamp_offset(base_offset, i) as usize, 0)?;
    }
    Ok(())
}

/// Copy-parameters shared by `drm_v3d_copy_timestamp_query` and
/// `drm_v3d_copy_performance_query` (`struct v3d_copy_query_results_info`,
/// v3d_drv.h — the four `do_*`/availability flags plus the byte
/// offset and stride within the destination BO).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CopyQueryLayout {
    pub do_64bit: bool,
    pub do_partial: bool,
    pub availability_bit: bool,
    pub offset: u32,
    pub stride: u32,
}

/// Slice of `dst` for query `i`:
/// `dst[layout.offset + i * layout.stride ..]` (v3d_sched.c:522 sets
/// `data = vaddr + copy->offset` and v3d_sched.c:537/649 steps
/// `data += copy->stride`).
///
/// The returned slice extends to the end of `dst`; callers pass it to
/// [`write_to_buffer`] which does its own per-element bounds check.
///
/// `Err(OutOfBounds)` if the start already lies past `dst.len()`;
/// `Err(Overflow)` on arithmetic overflow.
pub fn query_row<'a>(
    dst: &'a mut [u8],
    layout: &CopyQueryLayout,
    i: usize,
) -> Result<&'a mut [u8], CpuJobError> {
    let stride = layout.stride as usize;
    let step = stride.checked_mul(i).ok_or(CpuJobError::Overflow)?;
    let start = (layout.offset as usize)
        .checked_add(step)
        .ok_or(CpuJobError::Overflow)?;
    if start > dst.len() {
        return Err(CpuJobError::OutOfBounds);
    }
    Ok(&mut dst[start..])
}

/// v3d_sched.c:486-503 (`write_to_buffer`). Element `idx` of `row` treated as
/// an array of `u32` or `u64` (little-endian). The `u32` variant truncates
/// `value` with `as u32` — upstream `write_to_buffer_32` accepts the value
/// pre-cast at the call site (v3d_sched.c:544 passes `available ? 1u : 0u`).
///
/// Bounds-checked with `checked_mul`/`checked_add`.
pub fn write_to_buffer(
    row: &mut [u8],
    idx: usize,
    do_64bit: bool,
    value: u64,
) -> Result<(), CpuJobError> {
    let elem_size = if do_64bit { 8usize } else { 4usize };
    let start = idx.checked_mul(elem_size).ok_or(CpuJobError::Overflow)?;
    let end = start.checked_add(elem_size).ok_or(CpuJobError::Overflow)?;
    if end > row.len() {
        return Err(CpuJobError::OutOfBounds);
    }
    if do_64bit {
        row[start..end].copy_from_slice(&value.to_le_bytes());
    } else {
        // Documented `as u32` narrowing: mirrors upstream's `u32 value` arg
        // (v3d_sched.c:486 `static void write_to_buffer_32(u32 *dst, ..., u32 value)`).
        row[start..end].copy_from_slice(&(value as u32).to_le_bytes());
    }
    Ok(())
}

/// v3d_sched.c:528-535 for ONE timestamp query.
///
/// * If `available || layout.do_partial` → write the LE `u64` at
///   `timestamps[query_offset..query_offset+8]` into element 0 of `row`.
/// * If `layout.availability_bit` → write `available as u64` into element 1
///   of `row`.
pub fn copy_timestamp_query(
    row: &mut [u8],
    timestamps: &[u8],
    query_offset: u32,
    available: bool,
    layout: &CopyQueryLayout,
) -> Result<(), CpuJobError> {
    if available || layout.do_partial {
        let off = query_offset as usize;
        let end = off.checked_add(8).ok_or(CpuJobError::Overflow)?;
        if end > timestamps.len() {
            return Err(CpuJobError::OutOfBounds);
        }
        let bytes: [u8; 8] = timestamps[off..end]
            .try_into()
            .map_err(|_| CpuJobError::OutOfBounds)?;
        let value = u64::from_le_bytes(bytes);
        write_to_buffer(row, 0, layout.do_64bit, value)?;
    }
    if layout.availability_bit {
        write_to_buffer(row, 1, layout.do_64bit, available as u64)?;
    }
    Ok(())
}

/// v3d_sched.c:604-626 for ONE perfmon (`perfmon_idx`) of one query.
///
/// For each `k`, writes `values[k]` at
/// `row[(perfmon_idx * PERF_COUNTERS_PER_PERFMON + k)]` using the do_64bit
/// element size. Mirrors the `offset += DRM_V3D_MAX_PERF_COUNTERS` step at
/// v3d_sched.c:588.
///
/// `Err(Overflow)` if `values.len() > PERF_COUNTERS_PER_PERFMON` — a perfmon
/// can only expose that many counters (`DRM_V3D_MAX_PERF_COUNTERS`).
pub fn write_perfmon_values(
    row: &mut [u8],
    perfmon_idx: usize,
    do_64bit: bool,
    values: &[u64],
) -> Result<(), CpuJobError> {
    if values.len() > PERF_COUNTERS_PER_PERFMON {
        return Err(CpuJobError::Overflow);
    }
    let base = perfmon_idx
        .checked_mul(PERF_COUNTERS_PER_PERFMON)
        .ok_or(CpuJobError::Overflow)?;
    for (k, &v) in values.iter().enumerate() {
        let idx = base.checked_add(k).ok_or(CpuJobError::Overflow)?;
        write_to_buffer(row, idx, do_64bit, v)?;
    }
    Ok(())
}

/// v3d_sched.c:629-631. If `layout.availability_bit`, write `available as u64`
/// at element `ncounters` of `row` (immediately after the last perfmon
/// counter word). No-op otherwise.
pub fn write_perf_availability(
    row: &mut [u8],
    ncounters: usize,
    available: bool,
    layout: &CopyQueryLayout,
) -> Result<(), CpuJobError> {
    if !layout.availability_bit {
        return Ok(());
    }
    write_to_buffer(row, ncounters, layout.do_64bit, available as u64)
}

/// Why a CPU job is refused at submit (7.4 `v3d_cpu_job_bounds_check` /
/// `v3d_check_copy_extent`; every case is `-EINVAL` there). The two upstream
/// cases print different `drm_dbg` lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoundsError {
    /// `err_range` (7.4 v3d_submit.c:1496-1498): «CPU job query offset
    /// exceeds the BO.»
    QueryOffset,
    /// `v3d_check_copy_extent` (:1400-1403): «CPU job copy buffer exceeds
    /// the destination BO.»
    CopyExtent,
    /// A BO the job type needs is not in `bo_sizes`: unreachable after the
    /// ioctl's count check against [`CpuJobType::bo_handle_count`] (upstream
    /// would index `job->base.bo[]` past its end).
    MissingBo,
}

/// Bytes of one timestamp slot (`sizeof(u64)`, 7.4 v3d_submit.c:1428).
const TIMESTAMP_SLOT_BYTES: u64 = core::mem::size_of::<u64>() as u64;

/// Bytes of one uniform rewrite (`sizeof(u32)`, 7.4 v3d_submit.c:1486) and
/// of one workgroup count (`3 * sizeof(u32)`, :1473).
const U32_BYTES: u64 = core::mem::size_of::<u32>() as u64;

/// `v3d_check_copy_extent` (7.4 v3d_submit.c:1382-1407): `count` rows of
/// `write_size` bytes, `stride` apart from `offset`, must end inside a BO of
/// `bo_size` bytes — the furthest byte is `offset + (count - 1) * stride +
/// write_size`. `count == 0` writes nothing (:1388-1389). The product is
/// exact in `u64` (:1400); the one sum upstream checks is checked here too
/// (`check_add_overflow`, :1400), and so is `write_size + offset` (:1399),
/// which upstream leaves unchecked as it cannot wrap for its callers' sizes.
pub fn check_copy_extent(
    bo_size: u64,
    offset: u32,
    stride: u32,
    count: u32,
    write_size: u64,
) -> Result<(), BoundsError> {
    if count == 0 {
        return Ok(());
    }
    let last = write_size
        .checked_add(offset as u64)
        .and_then(|last| ((count - 1) as u64 * stride as u64).checked_add(last))
        .ok_or(BoundsError::CopyExtent)?;
    if last > bo_size {
        return Err(BoundsError::CopyExtent);
    }
    Ok(())
}

/// What [`cpu_job_bounds_check`] needs of one parsed CPU job, by type (7.4
/// `struct v3d_cpu_job`'s query, copy and indirect-CSD fields).
#[derive(Debug, Clone, Copy)]
pub enum CpuJobBounds<'a> {
    /// TIMESTAMP_QUERY: each query's `u64` slot at `offsets[i]` in `bo[0]`.
    Timestamp { offsets: &'a [u32] },
    /// RESET_TIMESTAMP_QUERY: `count` slots at [`reset_timestamp_offset`].
    ResetTimestamp { offset: u32, count: u32 },
    /// COPY_TIMESTAMP_QUERY: each query read at `offsets[i]` of `bo[1]`, the
    /// rows written to `bo[0]` by `layout`.
    CopyTimestamp {
        offsets: &'a [u32],
        layout: &'a CopyQueryLayout,
    },
    /// COPY_PERFORMANCE_QUERY: `count` rows of `nperfmons` perfmons'
    /// counters plus, with availability, the slot at `ncounters`.
    CopyPerformance {
        layout: &'a CopyQueryLayout,
        count: u32,
        nperfmons: u32,
        ncounters: u32,
    },
    /// INDIRECT_CSD: the workgroup counts at `offset` of `bo[0]`, the uniform
    /// rewrites at `wg_uniform_offsets` of the `indirect` BO.
    IndirectCsd {
        offset: u32,
        wg_uniform_offsets: [u32; WG_DIMENSIONS],
        indirect_size: u64,
    },
    /// RESET_PERFORMANCE_QUERY: no BO (the `default:` arm, 7.4
    /// v3d_submit.c:1492-1493).
    None,
}

/// `v3d_cpu_job_bounds_check` (7.4 v3d_submit.c:1410-1499), upstream's
/// formulas, run at submit before any job is armed; `bo_sizes[k]` is
/// `job->base.bo[k]->size`. The copy-performance extent is upstream's
/// over-approximation — `nperfmons * DRM_V3D_MAX_PERF_COUNTERS` slots, raised
/// to `ncounters + 1` with availability (:1457-1461) — kept as is: a tighter
/// bound would admit offsets upstream refuses.
pub fn cpu_job_bounds_check(job: &CpuJobBounds<'_>, bo_sizes: &[u64]) -> Result<(), BoundsError> {
    let bo = |k: usize| bo_sizes.get(k).copied().ok_or(BoundsError::MissingBo);
    let elem = |layout: &CopyQueryLayout| -> u64 {
        if layout.do_64bit {
            core::mem::size_of::<u64>() as u64
        } else {
            core::mem::size_of::<u32>() as u64
        }
    };
    let slot_fits = |off: u32, size: u64| off as u64 + TIMESTAMP_SLOT_BYTES <= size;
    match *job {
        // :1422-1432
        CpuJobBounds::Timestamp { offsets } => {
            let dst = bo(0)?;
            if offsets.iter().all(|&off| slot_fits(off, dst)) {
                Ok(())
            } else {
                Err(BoundsError::QueryOffset)
            }
        }
        // :1422-1432 over the offsets `v3d_get_cpu_reset_timestamp_params`
        // stored (:807)
        CpuJobBounds::ResetTimestamp { offset, count } => {
            let dst = bo(0)?;
            if (0..count).all(|i| slot_fits(reset_timestamp_offset(offset, i), dst)) {
                Ok(())
            } else {
                Err(BoundsError::QueryOffset)
            }
        }
        // :1433-1447
        CpuJobBounds::CopyTimestamp { offsets, layout } => {
            let dst = bo(0)?;
            let src = bo(1)?;
            if !offsets.iter().all(|&off| slot_fits(off, src)) {
                return Err(BoundsError::QueryOffset);
            }
            let rows = if layout.availability_bit { 2 } else { 1 };
            let count = u32::try_from(offsets.len()).map_err(|_| BoundsError::CopyExtent)?;
            check_copy_extent(
                dst,
                layout.offset,
                layout.stride,
                count,
                rows * elem(layout),
            )
        }
        // :1448-1467
        CpuJobBounds::CopyPerformance {
            layout,
            count,
            nperfmons,
            ncounters,
        } => {
            let dst = bo(0)?;
            let mut slots = nperfmons as u64 * PERF_COUNTERS_PER_PERFMON as u64;
            if layout.availability_bit {
                slots = slots.max(ncounters as u64 + 1);
            }
            check_copy_extent(
                dst,
                layout.offset,
                layout.stride,
                count,
                slots * elem(layout),
            )
        }
        // :1468-1491
        CpuJobBounds::IndirectCsd {
            offset,
            wg_uniform_offsets,
            indirect_size,
        } => {
            let src = bo(0)?;
            if offset as u64 + WG_DIMENSIONS as u64 * U32_BYTES > src {
                return Err(BoundsError::QueryOffset);
            }
            let fits = |uidx: u32| {
                uidx == WG_UNIFORM_REWRITE_NONE
                    || uidx as u64 * U32_BYTES + U32_BYTES <= indirect_size
            };
            if wg_uniform_offsets.iter().all(|&uidx| fits(uidx)) {
                Ok(())
            } else {
                Err(BoundsError::QueryOffset)
            }
        }
        CpuJobBounds::None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // ---------- CpuJobType::bo_handle_count -----------------------------

    #[test]
    fn bo_handle_count_matches_upstream_table() {
        // Upstream v3d_submit.c:1372-1379.
        let table: [(CpuJobType, u32); 6] = [
            (CpuJobType::IndirectCsd, 1),
            (CpuJobType::TimestampQuery, 1),
            (CpuJobType::ResetTimestampQuery, 1),
            (CpuJobType::CopyTimestampQuery, 2),
            (CpuJobType::ResetPerformanceQuery, 0),
            (CpuJobType::CopyPerformanceQuery, 1),
        ];
        for (kind, expected) in table {
            assert_eq!(kind.bo_handle_count(), expected, "for {:?}", kind);
        }
        // CPU_JOB_BOS_MAX is the table's maximum (the bound check's array).
        let max = table.iter().map(|&(k, _)| k.bo_handle_count()).max();
        assert_eq!(max, Some(CPU_JOB_BOS_MAX as u32));
    }

    // ---------- read_wg_counts ------------------------------------------

    #[test]
    fn read_wg_counts_decodes_little_endian_triples() {
        // 3 u32 in LE at offset 4.
        let mut bo = [0u8; 32];
        bo[4..8].copy_from_slice(&64u32.to_le_bytes());
        bo[8..12].copy_from_slice(&32u32.to_le_bytes());
        bo[12..16].copy_from_slice(&16u32.to_le_bytes());
        assert_eq!(read_wg_counts(&bo, 4).unwrap(), [64, 32, 16]);
    }

    #[test]
    fn read_wg_counts_out_of_bounds() {
        let bo = [0u8; 10];
        // Needs 12 bytes starting at 0 — fits at 0 (len 12 required, have 10 → OOB).
        assert_eq!(read_wg_counts(&bo, 0), Err(CpuJobError::OutOfBounds));
        // Overflow: offset + 12 wraps u32/usize.
        assert_eq!(
            read_wg_counts(&bo, u32::MAX - 4),
            Err(CpuJobError::OutOfBounds)
        );
    }

    // ---------- rewrite_csd_wg_counts -----------------------------------

    fn zero_cfg() -> [u32; CSD_CFG_WORDS] {
        [0; CSD_CFG_WORDS]
    }

    #[test]
    fn rewrite_csd_wg_counts_71_rev10_uses_num_batches() {
        // ver=71, rev=10 → newer path, cfg[4] = num_batches (no minus one).
        let mut cfg = zero_cfg();
        // wg_size=32, counts=[2,3,4]. batches_per_wg = ceil(32/16) = 2.
        // num_batches = 2 * 2 * 3 * 4 = 48.
        let ok = rewrite_csd_wg_counts(&mut cfg, [2, 3, 4], 32, 71, 10).unwrap();
        assert!(ok);
        assert_eq!(cfg[0], 2 << 16);
        assert_eq!(cfg[1], 3 << 16);
        assert_eq!(cfg[2], 4 << 16);
        assert_eq!(cfg[4], 48);
    }

    #[test]
    fn rewrite_csd_wg_counts_vk_dispatch_indirect_64x1x1_wg_size_64() {
        // vkCmdDispatchIndirect with VkDispatchIndirectCommand{64,1,1} and a
        // local_size_x = 64 shader (v3dv computes wg_size =
        // local_size[0]*[1]*[2] = 64, Mesa
        // src/broadcom/vulkan/v3dv_cmd_buffer.c:4305-4307).
        //
        // Derived by hand from v3d_sched.c:415-431:
        //   cfg[0] = 64 << V3D_CSD_CFG012_WG_COUNT_SHIFT = 64 << 16 = 0x0040_0000
        //   cfg[1] = cfg[2] = 1 << 16                              = 0x0001_0000
        //   num_batches = DIV_ROUND_UP(64, 16) * (64 * 1 * 1)       (line 430-431)
        //               = 4 * 64 = 256
        // v3d_sched.c:425-429: "V3D 7.1.6 and later don't subtract 1 from the
        // number of batches". Pi 5 is V3D 7.1.10 (HUB_IDENT3.IPREV = 10,
        // v3d_drv.c:436-437; v3dv prints it as "V3D 7.1.10.2"), so
        // rev = 10 >= 6 and cfg[4] = num_batches = 256 — 256 * 16 = 4096
        // invocations.
        let mut cfg = zero_cfg();
        let ok = rewrite_csd_wg_counts(&mut cfg, [64, 1, 1], 64, 71, 10).unwrap();
        assert!(ok);
        assert_eq!(cfg[0], 0x0040_0000);
        assert_eq!(cfg[1], 0x0001_0000);
        assert_eq!(cfg[2], 0x0001_0000);
        assert_eq!(cfg[4], 256);

        // With `rev` taken from HUB_IDENT1.REV (= 1 on Pi 5, the ".1" of
        // ver 71) instead of HUB_IDENT3.IPREV the same call gives cfg[4] = 255:
        // 4080 invocations, one 16-lane batch short.
        let mut cfg_old = zero_cfg();
        rewrite_csd_wg_counts(&mut cfg_old, [64, 1, 1], 64, 71, 1).unwrap();
        assert_eq!(cfg_old[4], 255);
        assert_eq!((256 - cfg_old[4]) * CSD_WG_PER_BATCH, 4096 - 4080);
    }

    #[test]
    fn ip_rev_from_ident3_reads_iprev_not_ident1_rev() {
        use crate::probe::ip_rev_from_ident3;
        // v3d_drv.c:436-437 / v3d_regs.h:57-58: IPREV = IDENT3 bits 15:8.
        // Pi 5 word with IPREV = 10, IPIDX = 2 (v3dv "V3D 7.1.10.2").
        assert_eq!(ip_rev_from_ident3((10 << 8) | 2), 10);
        // The batches gate must take the no-minus-one branch at that rev.
        assert!(ip_rev_from_ident3((10 << 8) | 2) >= NUM_BATCHES_NO_MINUS_ONE_REV);
    }

    #[test]
    fn rewrite_csd_wg_counts_ver42_uses_num_batches_minus_one() {
        let mut cfg = zero_cfg();
        // batches_per_wg = ceil(17/16) = 2; num_batches = 2*1*1*1 = 2.
        let ok = rewrite_csd_wg_counts(&mut cfg, [1, 1, 1], 17, 42, 0).unwrap();
        assert!(ok);
        assert_eq!(cfg[4], 1); // 2 - 1
    }

    #[test]
    fn rewrite_csd_wg_counts_71_rev5_still_minus_one() {
        // Boundary: rev < 6 on ver == 71 still uses num_batches - 1.
        let mut cfg = zero_cfg();
        // batches_per_wg = ceil(16/16) = 1; num_batches = 1*2*2*2 = 8.
        let ok = rewrite_csd_wg_counts(&mut cfg, [2, 2, 2], 16, 71, 5).unwrap();
        assert!(ok);
        assert_eq!(cfg[4], 7);
    }

    #[test]
    fn rewrite_csd_wg_counts_zero_dim_returns_false_leaves_cfg4() {
        // Pre-fill cfg[4] with a sentinel to prove it stays untouched.
        let mut cfg = zero_cfg();
        cfg[4] = 0xdead_beef;
        let ok = rewrite_csd_wg_counts(&mut cfg, [5, 0, 3], 32, 71, 10).unwrap();
        assert!(!ok);
        // cfg[0..3] are still written (upstream does this before the goto).
        assert_eq!(cfg[0], 5 << 16);
        assert_eq!(cfg[1], 0);
        assert_eq!(cfg[2], 3 << 16);
        // But cfg[4] is untouched.
        assert_eq!(cfg[4], 0xdead_beef);
    }

    #[test]
    fn rewrite_csd_wg_counts_shift_overflow() {
        let mut cfg = zero_cfg();
        // 0x10000 << 16 would clip the top bit — reject.
        let e = rewrite_csd_wg_counts(&mut cfg, [0x10000, 1, 1], 16, 71, 10);
        assert_eq!(e, Err(CpuJobError::Overflow));
    }

    #[test]
    fn rewrite_csd_wg_counts_product_overflow() {
        let mut cfg = zero_cfg();
        // 0xffff * 0xffff * 0xffff * batches_per_wg overflows u32.
        let e = rewrite_csd_wg_counts(&mut cfg, [0xffff, 0xffff, 0xffff], 16, 71, 10);
        assert_eq!(e, Err(CpuJobError::Overflow));
    }

    // ---------- rewrite_wg_uniforms -------------------------------------

    #[test]
    fn rewrite_wg_uniforms_skips_none_sentinel() {
        let mut indirect = [0u32; 8];
        // Only Y offset is valid; X and Z are NONE.
        rewrite_wg_uniforms(
            &mut indirect,
            [WG_UNIFORM_REWRITE_NONE, 3, WG_UNIFORM_REWRITE_NONE],
            [10, 20, 30],
        )
        .unwrap();
        assert_eq!(indirect, [0, 0, 0, 20, 0, 0, 0, 0]);
    }

    #[test]
    fn rewrite_wg_uniforms_out_of_bounds() {
        let mut indirect = [0u32; 4];
        let e = rewrite_wg_uniforms(&mut indirect, [0, 1, 99], [1, 2, 3]);
        assert_eq!(e, Err(CpuJobError::OutOfBounds));
    }

    // ---------- write_timestamp_queries ---------------------------------

    #[test]
    fn write_timestamp_queries_first_is_now_rest_zero() {
        let mut bo = [0xffu8; 64];
        // Deliberately unaligned offsets (5, 21, 33).
        write_timestamp_queries(&mut bo, &[5, 21, 33], 0x0011_2233_4455_6677).unwrap();
        assert_eq!(&bo[5..13], &0x0011_2233_4455_6677u64.to_le_bytes());
        assert_eq!(&bo[21..29], &0u64.to_le_bytes());
        assert_eq!(&bo[33..41], &0u64.to_le_bytes());
    }

    #[test]
    fn write_timestamp_queries_out_of_bounds() {
        let mut bo = [0u8; 16];
        let e = write_timestamp_queries(&mut bo, &[12], 42);
        assert_eq!(e, Err(CpuJobError::OutOfBounds));
    }

    // ---------- reset_timestamp_queries ---------------------------------

    #[test]
    fn reset_timestamp_queries_writes_every_stride_8() {
        let mut bo = [0xaau8; 40];
        reset_timestamp_queries(&mut bo, 8, 3).unwrap();
        for i in 0..3 {
            let base = 8 + 8 * i;
            assert_eq!(&bo[base..base + 8], &[0; 8], "slot {i}");
        }
        // Untouched prefix.
        assert_eq!(&bo[0..8], &[0xaa; 8]);
        // Untouched suffix.
        assert_eq!(&bo[32..40], &[0xaa; 8]);
    }

    // ---------- query_row / write_to_buffer -----------------------------

    fn layout(do_64bit: bool, avail: bool, partial: bool) -> CopyQueryLayout {
        CopyQueryLayout {
            do_64bit,
            do_partial: partial,
            availability_bit: avail,
            offset: 0,
            stride: 16,
        }
    }

    #[test]
    fn query_row_walks_by_stride() {
        let mut dst = [0u8; 48];
        let l = layout(false, false, false);
        let row = query_row(&mut dst, &l, 2).unwrap();
        // Starts at offset 32; row length = 16.
        assert_eq!(row.len(), 48 - 32);
    }

    #[test]
    fn write_to_buffer_32_truncates() {
        let mut row = [0u8; 16];
        write_to_buffer(&mut row, 0, false, 0x1_0000_0007).unwrap();
        // Only the low 32 bits land.
        assert_eq!(&row[0..4], &7u32.to_le_bytes());
    }

    #[test]
    fn write_to_buffer_64_writes_full_u64() {
        let mut row = [0u8; 16];
        write_to_buffer(&mut row, 1, true, 0xdead_beef_c0ff_ee00).unwrap();
        assert_eq!(&row[8..16], &0xdead_beef_c0ff_ee00u64.to_le_bytes());
    }

    #[test]
    fn write_to_buffer_out_of_bounds() {
        let mut row = [0u8; 4];
        let e = write_to_buffer(&mut row, 1, true, 0);
        assert_eq!(e, Err(CpuJobError::OutOfBounds));
    }

    // ---------- copy_timestamp_query ------------------------------------

    #[test]
    fn copy_timestamp_query_matrix() {
        // Prepare timestamps BO with value 0xabcd at offset 8.
        let mut timestamps = [0u8; 32];
        timestamps[8..16].copy_from_slice(&0xabcdu64.to_le_bytes());

        // (available, do_partial, avail_bit, do_64bit, expect_value_written,
        //  expect_avail_bit_written)
        let cases = [
            (true, false, false, false, true, false),
            (false, true, false, false, true, false),
            (false, false, false, false, false, false),
            (false, false, true, false, false, true),
            (true, false, true, true, true, true),
        ];
        for (i, &(avail, partial, abit, wide, wrote_val, wrote_avail)) in cases.iter().enumerate() {
            let mut row = [0xa5u8; 32];
            let l = layout(wide, abit, partial);
            copy_timestamp_query(&mut row, &timestamps, 8, avail, &l).unwrap();

            let esize = if wide { 8 } else { 4 };
            if wrote_val {
                // Element 0 = timestamp value.
                if wide {
                    assert_eq!(&row[0..8], &0xabcdu64.to_le_bytes(), "case {i} val64");
                } else {
                    assert_eq!(&row[0..4], &(0xabcdu32).to_le_bytes(), "case {i} val32");
                }
            } else {
                // Element 0 untouched.
                assert_eq!(row[0], 0xa5, "case {i} val untouched");
            }
            if wrote_avail {
                let start = esize;
                let end = 2 * esize;
                let expected: u64 = if avail { 1 } else { 0 };
                if wide {
                    assert_eq!(
                        &row[start..end],
                        &expected.to_le_bytes(),
                        "case {i} avail64"
                    );
                } else {
                    assert_eq!(
                        &row[start..end],
                        &(expected as u32).to_le_bytes(),
                        "case {i} avail32"
                    );
                }
            }
        }
    }

    // ---------- write_perfmon_values ------------------------------------

    #[test]
    fn write_perfmon_values_indexes_at_perfmon_stride() {
        // Row big enough for perfmon 2 * 32 + 3 = 67 u32 = 268 bytes.
        let mut row = [0u8; 400];
        let values = [11u64, 22, 33];
        write_perfmon_values(&mut row, 2, false, &values).unwrap();
        // perfmon_idx=2, so first value at u32 index 64.
        let base = 64 * 4;
        assert_eq!(&row[base..base + 4], &11u32.to_le_bytes());
        assert_eq!(&row[base + 4..base + 8], &22u32.to_le_bytes());
        assert_eq!(&row[base + 8..base + 12], &33u32.to_le_bytes());
    }

    #[test]
    fn write_perfmon_values_rejects_too_many_counters() {
        let mut row = [0u8; 4096];
        let values = [0u64; PERF_COUNTERS_PER_PERFMON + 1];
        let e = write_perfmon_values(&mut row, 0, false, &values);
        assert_eq!(e, Err(CpuJobError::Overflow));
    }

    // ---------- write_perf_availability ---------------------------------

    #[test]
    fn write_perf_availability_writes_at_ncounters_slot() {
        let mut row = [0u8; 64];
        let l = layout(true, true, false);
        write_perf_availability(&mut row, 4, true, &l).unwrap();
        // Element 4 in u64s = byte 32.
        assert_eq!(&row[32..40], &1u64.to_le_bytes());
    }

    #[test]
    fn write_perf_availability_noop_without_bit() {
        let mut row = [0u8; 64];
        let l = layout(true, false, false);
        write_perf_availability(&mut row, 4, true, &l).unwrap();
        assert!(row.iter().all(|&b| b == 0));
    }

    // ---------- submit-time bound checks (7.4) --------------------------

    #[test]
    fn check_copy_extent_matches_upstream_formula() {
        // count == 0 writes nothing (7.4 v3d_submit.c:1388-1389), any size.
        assert_eq!(
            check_copy_extent(0, u32::MAX, u32::MAX, 0, u64::MAX),
            Ok(())
        );
        // offset + (count - 1) * stride + write_size == bo_size: admitted.
        assert_eq!(check_copy_extent(4 + 2 * 16 + 8, 4, 16, 3, 8), Ok(()));
        // One byte past: refused.
        assert_eq!(
            check_copy_extent(4 + 2 * 16 + 8 - 1, 4, 16, 3, 8),
            Err(BoundsError::CopyExtent)
        );
        // An overflowing sum is refused, never wrapped into range.
        assert_eq!(
            check_copy_extent(u64::MAX, 1, 0, 1, u64::MAX),
            Err(BoundsError::CopyExtent)
        );
        assert_eq!(
            check_copy_extent(
                u64::MAX,
                u32::MAX,
                u32::MAX,
                u32::MAX,
                u64::MAX - u32::MAX as u64
            ),
            Err(BoundsError::CopyExtent)
        );
    }

    #[test]
    fn bounds_timestamp_slot_must_fit() {
        let job = CpuJobBounds::Timestamp {
            offsets: &[0, 8, 24],
        };
        assert_eq!(cpu_job_bounds_check(&job, &[32]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&job, &[31]),
            Err(BoundsError::QueryOffset)
        );
        // An offset near u32::MAX is widened, as `(u64)offset + 8` (:1428).
        let far = CpuJobBounds::Timestamp {
            offsets: &[u32::MAX],
        };
        assert_eq!(cpu_job_bounds_check(&far, &[u64::MAX]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&far, &[u32::MAX as u64 + 7]),
            Err(BoundsError::QueryOffset)
        );
        assert_eq!(cpu_job_bounds_check(&job, &[]), Err(BoundsError::MissingBo));
    }

    #[test]
    fn bounds_reset_timestamp_uses_the_stored_wrapped_offsets() {
        // 7.4 v3d_submit.c:807 stores `reset.offset + 8 * i` in u32.
        assert_eq!(reset_timestamp_offset(u32::MAX - 7, 1), 0);
        let job = CpuJobBounds::ResetTimestamp {
            offset: 8,
            count: 3,
        };
        assert_eq!(cpu_job_bounds_check(&job, &[32]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&job, &[31]),
            Err(BoundsError::QueryOffset)
        );
        // The first slot does not fit, whatever the wrap does to the second.
        let wrap = CpuJobBounds::ResetTimestamp {
            offset: u32::MAX - 7,
            count: 2,
        };
        assert_eq!(
            cpu_job_bounds_check(&wrap, &[64]),
            Err(BoundsError::QueryOffset)
        );
    }

    #[test]
    fn bounds_copy_timestamp_source_then_extent() {
        let l = layout(false, true, false); // 32-bit, availability: 2 * 4 bytes a row
        let mut l = l;
        l.offset = 4;
        l.stride = 16;
        let job = CpuJobBounds::CopyTimestamp {
            offsets: &[0, 8],
            layout: &l,
        };
        // dst: 4 + 16 + 8 = 28; src: 8 + 8 = 16.
        assert_eq!(cpu_job_bounds_check(&job, &[28, 16]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&job, &[27, 16]),
            Err(BoundsError::CopyExtent)
        );
        assert_eq!(
            cpu_job_bounds_check(&job, &[28, 15]),
            Err(BoundsError::QueryOffset)
        );
        assert_eq!(
            cpu_job_bounds_check(&job, &[28]),
            Err(BoundsError::MissingBo)
        );
    }

    #[test]
    fn bounds_copy_performance_keeps_upstreams_over_approximation() {
        // 1 perfmon, 4 counters, 32-bit, availability: the job writes 5 slots
        // (20 bytes), upstream's bound asks for max(1 * 32, 4 + 1) = 32 slots.
        let l = layout(false, true, false);
        let job = CpuJobBounds::CopyPerformance {
            layout: &l,
            count: 1,
            nperfmons: 1,
            ncounters: 4,
        };
        assert_eq!(cpu_job_bounds_check(&job, &[128]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&job, &[127]),
            Err(BoundsError::CopyExtent)
        );
        // ncounters past the perfmons' slots raises the bound (:1459-1461).
        let wide = CpuJobBounds::CopyPerformance {
            layout: &l,
            count: 1,
            nperfmons: 1,
            ncounters: 40,
        };
        assert_eq!(cpu_job_bounds_check(&wide, &[41 * 4]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&wide, &[41 * 4 - 1]),
            Err(BoundsError::CopyExtent)
        );
        // Without availability only the perfmon slots count.
        let l64 = layout(true, false, false);
        let plain = CpuJobBounds::CopyPerformance {
            layout: &l64,
            count: 2,
            nperfmons: 2,
            ncounters: 40,
        };
        // offset 0 + (2 - 1) * stride 16 + 64 slots * 8 bytes
        assert_eq!(cpu_job_bounds_check(&plain, &[16 + 64 * 8]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&plain, &[16 + 64 * 8 - 1]),
            Err(BoundsError::CopyExtent)
        );
    }

    #[test]
    fn bounds_indirect_csd_counts_and_uniforms() {
        let none = WG_UNIFORM_REWRITE_NONE;
        let job = CpuJobBounds::IndirectCsd {
            offset: 4,
            wg_uniform_offsets: [0, none, 3],
            indirect_size: 16,
        };
        assert_eq!(cpu_job_bounds_check(&job, &[16]), Ok(()));
        assert_eq!(
            cpu_job_bounds_check(&job, &[15]),
            Err(BoundsError::QueryOffset)
        );
        let past = CpuJobBounds::IndirectCsd {
            offset: 0,
            wg_uniform_offsets: [4, none, none],
            indirect_size: 16,
        };
        assert_eq!(
            cpu_job_bounds_check(&past, &[12]),
            Err(BoundsError::QueryOffset)
        );
        // The sentinel is never checked, even against an empty BO.
        let skip = CpuJobBounds::IndirectCsd {
            offset: 0,
            wg_uniform_offsets: [none; 3],
            indirect_size: 0,
        };
        assert_eq!(cpu_job_bounds_check(&skip, &[12]), Ok(()));
        assert_eq!(cpu_job_bounds_check(&CpuJobBounds::None, &[]), Ok(()));
    }

    /// What the submit admits, the executors write without a refusal: their
    /// run-time checks are unreachable after it.
    #[test]
    fn admitted_jobs_never_fail_at_run() {
        for size in 0usize..48 {
            for base in [0u32, 1, 7, 8, 9, 16, 40, u32::MAX - 7] {
                for count in 0u32..5 {
                    let job = CpuJobBounds::ResetTimestamp {
                        offset: base,
                        count,
                    };
                    if cpu_job_bounds_check(&job, &[size as u64]).is_ok() {
                        let mut bo = [0u8; 48];
                        assert_eq!(
                            reset_timestamp_queries(&mut bo[..size], base, count),
                            Ok(())
                        );
                    }
                }
                let offsets = [base, base.wrapping_add(8)];
                let job = CpuJobBounds::Timestamp { offsets: &offsets };
                if cpu_job_bounds_check(&job, &[size as u64]).is_ok() {
                    let mut bo = [0u8; 48];
                    assert_eq!(
                        write_timestamp_queries(&mut bo[..size], &offsets, 1),
                        Ok(())
                    );
                }
            }
            for (do_64bit, avail) in [(false, false), (false, true), (true, false), (true, true)] {
                let mut l = layout(do_64bit, avail, true);
                l.offset = 3;
                l.stride = 12;
                let offsets = [0u32, 8];
                let job = CpuJobBounds::CopyTimestamp {
                    offsets: &offsets,
                    layout: &l,
                };
                let ts = [0u8; 16];
                if cpu_job_bounds_check(&job, &[size as u64, ts.len() as u64]).is_ok() {
                    let mut dst = [0u8; 48];
                    let dst = &mut dst[..size];
                    for (i, &q) in offsets.iter().enumerate() {
                        let row = query_row(dst, &l, i).unwrap();
                        assert_eq!(copy_timestamp_query(row, &ts, q, true, &l), Ok(()));
                    }
                }
            }
        }
    }
}
