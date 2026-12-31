// SPDX-License-Identifier: GPL-2.0-only
//! V3D >= 71 performance-counter start/stop/capture primitives.
//!
//! Mirrors the hardware helpers of 7.4 `v3d_perfmon.c`:
//! `v3d_perfmon_hw_start` (:226-252), `v3d_perfmon_hw_capture` (:254-262) and
//! `v3d_perfmon_hw_stop` (:264-271), the ver >= 71 path only (Pi 5). A capture
//! clears the counters it read (`PCTR_0_CLR = mask`, :261) so that a
//! GET_VALUES can capture without stopping.
//!
//! Design notes:
//! - Pure `MmioBank` fns; no kernel resource ownership. The device-wide
//!   `perfmon_state.lock` (7.4 v3d_drv.h:182-208, a spinlock taken with
//!   interrupts off) and the `pm_runtime_get_if_active` bracket stay in the
//!   kernel-module wrapper (`kernel/v3d/perfmon.rs`).
//! - Return `Result<_, PerfmonError>` on bad shape, before any write; the
//!   upstream `WARN_ON_ONCE(active)` of `v3d_perfmon_start` (:283) is the
//!   wrapper's.

use super::error::PerfmonError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::pctr;

/// Descriptor for one v71 hardware counter, mirroring the C struct
/// `v3d_perf_counter_desc { const char *category; const char *name;
/// const char *description; }` (v3d_drv.h).
///
/// Transcribed verbatim from `v3d_v71_performance_counters[]` in
/// `v3d_perfmon.c:99-193`. Layout order: `(category, name, description)`.
pub type PerfCounterDesc = (&'static str, &'static str, &'static str);

/// The v71 counter description table — 93 entries transcribed verbatim from
/// `v3d_perfmon.c:99-193`. Index matches the HW counter selector byte
/// (0..V3D_V71_PERF_COUNTERS-1).
pub static V3D_V71_COUNTER_DESCS: [PerfCounterDesc; pctr::V3D_V71_PERF_COUNTERS as usize] = [
    ("CORE", "cycle-count", "[CORE] Cycle counter"),
    (
        "CORE",
        "core-active",
        "[CORE] Bin/Render/Compute active cycles",
    ),
    (
        "CLE",
        "CLE-bin-thread-active-cycles",
        "[CLE] Bin thread active cycles",
    ),
    (
        "CLE",
        "CLE-render-thread-active-cycles",
        "[CLE] Render thread active cycles",
    ),
    (
        "CORE",
        "compute-active-cycles",
        "[CORE] Compute active cycles",
    ),
    (
        "FEP",
        "FEP-valid-primitives-no-rendered-pixels",
        "[FEP] Valid primitives that result in no rendered pixels, for all rendered tiles",
    ),
    (
        "FEP",
        "FEP-valid-primitives-rendered-pixels",
        "[FEP] Valid primitives for all rendered tiles (primitives may be counted in more than one tile)",
    ),
    (
        "FEP",
        "FEP-clipped-quads",
        "[FEP] Early-Z/Near/Far clipped quads",
    ),
    ("FEP", "FEP-valid-quads", "[FEP] Valid quads"),
    (
        "TLB",
        "TLB-quads-not-passing-stencil-test",
        "[TLB] Quads with no pixels passing the stencil test",
    ),
    (
        "TLB",
        "TLB-quads-not-passing-z-and-stencil-test",
        "[TLB] Quads with no pixels passing the Z and stencil tests",
    ),
    (
        "TLB",
        "TLB-quads-passing-z-and-stencil-test",
        "[TLB] Quads with any pixels passing the Z and stencil tests",
    ),
    (
        "TLB",
        "TLB-quads-written-to-color-buffer",
        "[TLB] Quads with valid pixels written to colour buffer",
    ),
    (
        "TLB",
        "TLB-partial-quads-written-to-color-buffer",
        "[TLB] Partial quads written to the colour buffer",
    ),
    (
        "PTB",
        "PTB-primitives-need-clipping",
        "[PTB] Primitives that need clipping",
    ),
    (
        "PTB",
        "PTB-primitives-discarded-outside-viewport",
        "[PTB] Primitives discarded by being outside the viewport",
    ),
    (
        "PTB",
        "PTB-primitives-binned",
        "[PTB] Total primitives binned",
    ),
    (
        "PTB",
        "PTB-primitives-discarded-reversed",
        "[PTB] Primitives that are discarded because they are reversed",
    ),
    (
        "QPU",
        "QPU-total-instr-cache-hit",
        "[QPU] Total instruction cache hits for all slices",
    ),
    (
        "QPU",
        "QPU-total-instr-cache-miss",
        "[QPU] Total instruction cache misses for all slices",
    ),
    (
        "QPU",
        "QPU-total-uniform-cache-hit",
        "[QPU] Total uniforms cache hits for all slices",
    ),
    (
        "QPU",
        "QPU-total-uniform-cache-miss",
        "[QPU] Total uniforms cache misses for all slices",
    ),
    ("TMU", "TMU-active-cycles", "[TMU] Active cycles"),
    ("TMU", "TMU-stalled-cycles", "[TMU] Stalled cycles"),
    (
        "TMU",
        "TMU-total-text-quads-access",
        "[TMU] Total texture cache accesses",
    ),
    (
        "TMU",
        "TMU-cache-x4-active-cycles",
        "[TMU] Cache active cycles for x4 access",
    ),
    (
        "TMU",
        "TMU-cache-x4-stalled-cycles",
        "[TMU] Cache stalled cycles for x4 access",
    ),
    (
        "TMU",
        "TMU-total-text-quads-x4-access",
        "[TMU] Total texture cache x4 access",
    ),
    (
        "L2T",
        "L2T-total-cache-hit",
        "[L2T] Total Level 2 cache hits",
    ),
    (
        "L2T",
        "L2T-total-cache-miss",
        "[L2T] Total Level 2 cache misses",
    ),
    ("L2T", "L2T-local", "[L2T] Local mode access"),
    ("L2T", "L2T-writeback", "[L2T] Writeback"),
    ("L2T", "L2T-zero", "[L2T] Zero"),
    ("L2T", "L2T-merge", "[L2T] Merge"),
    ("L2T", "L2T-fill", "[L2T] Fill"),
    (
        "L2T",
        "L2T-stalls-no-wid",
        "[L2T] Stalls because no WID available",
    ),
    (
        "L2T",
        "L2T-stalls-no-rid",
        "[L2T] Stalls because no RID available",
    ),
    (
        "L2T",
        "L2T-stalls-queue-full",
        "[L2T] Stalls because internal queue full",
    ),
    (
        "L2T",
        "L2T-stalls-wrightback",
        "[L2T] Stalls because writeback in flight",
    ),
    (
        "L2T",
        "L2T-stalls-mem",
        "[L2T] Stalls because AXI blocks read",
    ),
    (
        "L2T",
        "L2T-stalls-fill",
        "[L2T] Stalls because fill pending for victim cache-line",
    ),
    ("L2T", "L2T-hitq", "[L2T] Sent request via hit queue"),
    (
        "L2T",
        "L2T-hitq-full",
        "[L2T] Sent request via main queue because hit queue is full",
    ),
    (
        "L2T",
        "L2T-stalls-read-data",
        "[L2T] Stalls because waiting for data from SDRAM",
    ),
    ("L2T", "L2T-TMU-read-hits", "[L2T] TMU read hits"),
    ("L2T", "L2T-TMU-read-miss", "[L2T] TMU read misses"),
    ("L2T", "L2T-VCD-read-hits", "[L2T] VCD read hits"),
    ("L2T", "L2T-VCD-read-miss", "[L2T] VCD read misses"),
    (
        "L2T",
        "L2T-SLC-read-hits",
        "[L2T] SLC read hits (all slices)",
    ),
    (
        "L2T",
        "L2T-SLC-read-miss",
        "[L2T] SLC read misses (all slices)",
    ),
    (
        "AXI",
        "AXI-writes-seen-watch-0",
        "[AXI] Writes seen by watch 0",
    ),
    (
        "AXI",
        "AXI-reads-seen-watch-0",
        "[AXI] Reads seen by watch 0",
    ),
    (
        "AXI",
        "AXI-writes-stalled-seen-watch-0",
        "[AXI] Write stalls seen by watch 0",
    ),
    (
        "AXI",
        "AXI-reads-stalled-seen-watch-0",
        "[AXI] Read stalls seen by watch 0",
    ),
    (
        "AXI",
        "AXI-write-bytes-seen-watch-0",
        "[AXI] Total bytes written seen by watch 0",
    ),
    (
        "AXI",
        "AXI-read-bytes-seen-watch-0",
        "[AXI] Total bytes read seen by watch 0",
    ),
    (
        "AXI",
        "AXI-writes-seen-watch-1",
        "[AXI] Writes seen by watch 1",
    ),
    (
        "AXI",
        "AXI-reads-seen-watch-1",
        "[AXI] Reads seen by watch 1",
    ),
    (
        "AXI",
        "AXI-writes-stalled-seen-watch-1",
        "[AXI] Write stalls seen by watch 1",
    ),
    (
        "AXI",
        "AXI-reads-stalled-seen-watch-1",
        "[AXI] Read stalls seen by watch 1",
    ),
    (
        "AXI",
        "AXI-write-bytes-seen-watch-1",
        "[AXI] Total bytes written seen by watch 1",
    ),
    (
        "AXI",
        "AXI-read-bytes-seen-watch-1",
        "[AXI] Total bytes read seen by watch 1",
    ),
    ("CORE", "core-memory-writes", "[CORE] Total memory writes"),
    ("L2T", "L2T-memory-writes", "[L2T] Total memory writes"),
    ("PTB", "PTB-memory-writes", "[PTB] Total memory writes"),
    ("TLB", "TLB-memory-writes", "[TLB] Total memory writes"),
    ("CORE", "core-memory-reads", "[CORE] Total memory reads"),
    ("L2T", "L2T-memory-reads", "[L2T] Total memory reads"),
    ("PTB", "PTB-memory-reads", "[PTB] Total memory reads"),
    ("PSE", "PSE-memory-reads", "[PSE] Total memory reads"),
    ("TLB", "TLB-memory-reads", "[TLB] Total memory reads"),
    (
        "PTB",
        "PTB-memory-words-writes",
        "[PTB] Total memory words written",
    ),
    (
        "TLB",
        "TLB-memory-words-writes",
        "[TLB] Total memory words written",
    ),
    (
        "PSE",
        "PSE-memory-words-reads",
        "[PSE] Total memory words read",
    ),
    (
        "TLB",
        "TLB-memory-words-reads",
        "[TLB] Total memory words read",
    ),
    ("AXI", "AXI-read-trans", "[AXI] Read transaction count"),
    ("AXI", "AXI-write-trans", "[AXI] Write transaction count"),
    (
        "AXI",
        "AXI-read-wait-cycles",
        "[AXI] Read total wait cycles",
    ),
    (
        "AXI",
        "AXI-write-wait-cycles",
        "[AXI] Write total wait cycles",
    ),
    (
        "AXI",
        "AXI-max-outstanding-reads",
        "[AXI] Maximum outstanding read transactions",
    ),
    (
        "AXI",
        "AXI-max-outstanding-writes",
        "[AXI] Maximum outstanding write transactions",
    ),
    (
        "QPU",
        "QPU-wait-bubble",
        "[QPU] Pipeline bubble in qcycles due all threads waiting",
    ),
    (
        "QPU",
        "QPU-ic-miss-bubble",
        "[QPU] Pipeline bubble in qcycles due instruction-cache miss",
    ),
    ("QPU", "QPU-active", "[QPU] Executed shader instruction"),
    (
        "QPU",
        "QPU-total-active-clk-cycles-fragment-shading",
        "[QPU] Total active clock cycles for all QPUs doing fragment shading (counts only when QPU is not stalled)",
    ),
    (
        "QPU",
        "QPU-stalls",
        "[QPU] Stalled qcycles executing shader instruction",
    ),
    (
        "QPU",
        "QPU-total-clk-cycles-waiting-fragment-shading",
        "[QPU] Total stalled clock cycles for all QPUs doing fragment shading",
    ),
    (
        "QPU",
        "QPU-stalls-TMU",
        "[QPU] Stalled qcycles waiting for TMU",
    ),
    (
        "QPU",
        "QPU-stalls-TLB",
        "[QPU] Stalled qcycles waiting for TLB",
    ),
    (
        "QPU",
        "QPU-stalls-VPM",
        "[QPU] Stalled qcycles waiting for VPM",
    ),
    (
        "QPU",
        "QPU-stalls-uniforms",
        "[QPU] Stalled qcycles waiting for uniforms",
    ),
    (
        "QPU",
        "QPU-stalls-SFU",
        "[QPU] Stalled qcycles waiting for SFU",
    ),
    (
        "QPU",
        "QPU-stalls-other",
        "[QPU] Stalled qcycles waiting for any other reason (vary/W/Z)",
    ),
];

/// Maximum number of hardware counters that can run simultaneously — this is
/// the width of `V3D_V4_PCTR_0_EN` in bits (one bit per counter). Matches
/// `DRM_V3D_MAX_PERF_COUNTERS` in v3d_drm.h.
pub const MAX_ACTIVE_COUNTERS: usize = 32;

// -- Kick / capture / stop ----------------------------------------------------

/// Mirror of `v3d_perfmon_hw_start` (7.4 v3d_perfmon.c:226-252), ver >= 71
/// form.
///
/// Programs the SRC-mux registers with the requested counter selectors,
/// zero-fills any trailing S1..S3 slot in the final register, then arms via
/// `EN = mask`, clears via `CLR = mask`, and clears any prior overflow via
/// `OVERFLOW = mask`, where `mask = GENMASK(ncounters-1, 0)`.
///
/// Caller is responsible for `pm_runtime_get_if_active` bracketing and for
/// mutual exclusion (the device's perfmon spinlock and its "one active
/// perfmon at a time" test, :283, are the wrapper's).
pub fn perfmon_start<C: MmioBank>(core_bank: &C, counters: &[u8]) -> Result<(), PerfmonError> {
    let ncounters = counters.len();
    let mask = counter_mask(ncounters)?;

    // SRC-mux programming: four 8-bit selectors per register. Mirrors the
    // dual-increment loop in v3d_perfmon.c:232-247 (outer `for i in 0..n
    // step 4`, inner packing of up to 4 selectors, trailing zero-fill via
    // `i < ncounters ? counters[i] : 0`).
    let mut i: usize = 0;
    while i < ncounters {
        let source = i / 4;
        let s0 = counters[i] as u32;
        let s1 = if i + 1 < ncounters {
            counters[i + 1] as u32
        } else {
            0
        };
        let s2 = if i + 2 < ncounters {
            counters[i + 2] as u32
        } else {
            0
        };
        let s3 = if i + 3 < ncounters {
            counters[i + 3] as u32
        } else {
            0
        };
        let channel = (s0 << pctr::V3D_PCTR_S0_SHIFT)
            | (s1 << pctr::V3D_PCTR_S1_SHIFT)
            | (s2 << pctr::V3D_PCTR_S2_SHIFT)
            | (s3 << pctr::V3D_PCTR_S3_SHIFT);
        core_bank.write32(pctr::v3d_v4_pctr_0_src_x(source), channel);
        i += 4;
    }

    // Arm, clear, and clear-overflow with the same mask. Order matches
    // upstream 7.4 v3d_perfmon.c:249-251.
    core_bank.write32(pctr::V3D_V4_PCTR_0_EN, mask);
    core_bank.write32(pctr::V3D_V4_PCTR_0_CLR, mask);
    core_bank.write32(pctr::V3D_PCTR_0_OVERFLOW, mask);

    Ok(())
}

/// `GENMASK(ncounters - 1, 0)` (7.4 v3d_perfmon.c:229, :256), refusing a count
/// outside `1..=MAX_ACTIVE_COUNTERS`. Computed in u64 to allow the
/// ncounters == 32 case (`1u32 << 32` is UB), then narrowed.
fn counter_mask(ncounters: usize) -> Result<u32, PerfmonError> {
    if ncounters == 0 || ncounters > MAX_ACTIVE_COUNTERS {
        return Err(PerfmonError::InvalidCounterCount { got: ncounters });
    }
    Ok(((1u64 << ncounters) - 1) as u32)
}

/// Mirror of `v3d_perfmon_hw_capture` (7.4 v3d_perfmon.c:254-262), ver >= 71
/// form: reads counters `0..ncounters` from `PCTR_0_PCTRX(i)` and accumulates
/// them into `values[i]` (`perfmon->values[i] += V3D_CORE_READ(...)`, :258-259),
/// then clears them with `CLR = mask` (:261), so the counters keep running
/// from zero and the next capture adds only what came after this one. The
/// counter file stays armed (GET_VALUES' capture, :473-504).
///
/// Refuses a bad shape before any access, so nothing is read or cleared.
pub fn perfmon_capture<C: MmioBank>(
    core_bank: &C,
    ncounters: usize,
    values: &mut [u64],
) -> Result<(), PerfmonError> {
    let mask = counter_mask(ncounters)?;
    if values.len() < ncounters {
        return Err(PerfmonError::ValuesBufferTooSmall {
            need: ncounters,
            got: values.len(),
        });
    }
    for (i, val) in values.iter_mut().enumerate().take(ncounters) {
        let v = core_bank.read32(pctr::v3d_pctr_0_pctrx(i)) as u64;
        // saturating_add: HW counter overflow accumulator; a well-behaved
        // 64-bit total should never reach u64::MAX in realistic runtimes,
        // but saturate rather than wrap on the pathological case.
        *val = val.saturating_add(v);
    }
    // 7.4 v3d_perfmon.c:261 — new in 7.4: the read counters restart from 0.
    core_bank.write32(pctr::V3D_V4_PCTR_0_CLR, mask);
    Ok(())
}

/// Mirror of `v3d_perfmon_hw_stop(v3d, perfmon, true)` (7.4
/// v3d_perfmon.c:264-271): [`perfmon_capture`] (:268-269), then the counter
/// file disabled via `EN = 0` (:270).
///
/// A refused capture (bad shape) refuses the whole stop before any write, so
/// the caller sees the counter file still armed (`Err`), never a silent
/// half-stop.
pub fn perfmon_stop_capture<C: MmioBank>(
    core_bank: &C,
    ncounters: usize,
    values: &mut [u64],
) -> Result<(), PerfmonError> {
    perfmon_capture(core_bank, ncounters, values)?;
    perfmon_disarm(core_bank);
    Ok(())
}

/// Mirror of `v3d_perfmon_hw_stop(v3d, perfmon, false)` (7.4
/// v3d_perfmon.c:264-271): the `if (capture)` read-back (:267-268) is skipped
/// and only the `V3D_V4_PCTR_0_EN = 0` disarm at :270 is issued. Used by a
/// DESTROY or fd close of the active perfmon (:381), the timeout handler's
/// stop of the guilty job's (7.4 v3d_sched.c:709) and the
/// RESET_PERFORMANCE_QUERY CPU job (v3d_sched.c:563), where the counters are
/// not wanted.
pub fn perfmon_disarm<C: MmioBank>(core_bank: &C) {
    core_bank.write32(pctr::V3D_V4_PCTR_0_EN, 0);
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use pigra_test_bank::{RecordingBank, StatefulBank};
    use std::collections::HashMap;

    /// 2 counters [0, 1] pack into a single SRC_0_3 register with
    /// S0=0x00, S1=0x01, S2=0x00 (zero-fill), S3=0x00 (zero-fill).
    /// Then EN, CLR, OVERFLOW all get mask=0b11=0x3.
    #[test]
    fn start_two_counters_writes_one_src_and_masks() {
        let bank = RecordingBank::new();
        perfmon_start(&bank, &[0, 1]).expect("start");
        let ops = bank.writes.borrow().clone();
        // Expect exactly 4 writes: SRC_0_3, EN, CLR, OVERFLOW.
        assert_eq!(ops.len(), 4, "ops: {ops:?}");
        assert_eq!(
            ops[0],
            (pctr::V3D_V4_PCTR_0_SRC_0_3, 0x0000_0100),
            "SRC_0_3 = S1=0x01 << 8 | S0=0x00 << 0"
        );
        assert_eq!(ops[1], (pctr::V3D_V4_PCTR_0_EN, 0x3));
        assert_eq!(ops[2], (pctr::V3D_V4_PCTR_0_CLR, 0x3));
        assert_eq!(ops[3], (pctr::V3D_PCTR_0_OVERFLOW, 0x3));
    }

    /// 5 counters [10, 20, 30, 40, 50] straddle two SRC registers:
    /// SRC_0_3 gets all four, SRC_4_7 gets the fifth in S0 with S1..S3 zero.
    #[test]
    fn start_five_counters_writes_two_src_regs() {
        let bank = RecordingBank::new();
        perfmon_start(&bank, &[10, 20, 30, 40, 50]).expect("start");
        let ops = bank.writes.borrow().clone();
        assert_eq!(ops.len(), 5, "ops: {ops:?}");
        assert_eq!(
            ops[0],
            (
                pctr::V3D_V4_PCTR_0_SRC_0_3,
                // S3=40 <<24 | S2=30 <<16 | S1=20 <<8 | S0=10
                (40u32 << 24) | (30u32 << 16) | (20u32 << 8) | 10u32,
            )
        );
        assert_eq!(
            ops[1],
            (
                pctr::v3d_v4_pctr_0_src_x(1),
                50u32 << pctr::V3D_PCTR_S0_SHIFT
            )
        );
        assert_eq!(ops[2], (pctr::V3D_V4_PCTR_0_EN, 0x1f));
        assert_eq!(ops[3], (pctr::V3D_V4_PCTR_0_CLR, 0x1f));
        assert_eq!(ops[4], (pctr::V3D_PCTR_0_OVERFLOW, 0x1f));
    }

    #[test]
    fn start_ncounters_32_uses_full_mask() {
        let bank = RecordingBank::new();
        let ctrs: [u8; 32] = core::array::from_fn(|i| i as u8);
        perfmon_start(&bank, &ctrs).expect("start");
        let ops = bank.writes.borrow().clone();
        // 8 SRC regs + EN + CLR + OVERFLOW = 11 writes.
        assert_eq!(ops.len(), 11);
        assert_eq!(ops[8], (pctr::V3D_V4_PCTR_0_EN, 0xffff_ffff));
        assert_eq!(ops[9], (pctr::V3D_V4_PCTR_0_CLR, 0xffff_ffff));
        assert_eq!(ops[10], (pctr::V3D_PCTR_0_OVERFLOW, 0xffff_ffff));
    }

    #[test]
    fn start_zero_or_overlarge_ncounters_rejects() {
        let bank = RecordingBank::new();
        assert_eq!(
            perfmon_start(&bank, &[]),
            Err(PerfmonError::InvalidCounterCount { got: 0 })
        );
        let too_many: [u8; 33] = [0; 33];
        assert_eq!(
            perfmon_start(&bank, &too_many),
            Err(PerfmonError::InvalidCounterCount { got: 33 })
        );
        assert!(bank.writes.borrow().is_empty(), "no writes on error");
    }

    #[test]
    fn stop_captures_from_pctrx_clears_then_disables_en() {
        // Preload 3 counter-value registers with distinct values. Identity
        // read-hook: return whatever the state map holds (no HW simulation).
        let mut initial: HashMap<usize, u32> = HashMap::new();
        initial.insert(pctr::v3d_pctr_0_pctrx(0), 100);
        initial.insert(pctr::v3d_pctr_0_pctrx(1), 200);
        initial.insert(pctr::v3d_pctr_0_pctrx(2), 300);
        let bank = StatefulBank::new(initial, |_state, _off, cur, _idx| cur);

        let mut values = [10u64, 20, 30, 999];
        perfmon_stop_capture(&bank, 3, &mut values).expect("stop");

        // Upstream: values[i] += read; so 10+100=110, 20+200=220, 30+300=330.
        // values[3] must be untouched.
        assert_eq!(&values, &[110u64, 220, 330, 999]);

        // 7.4 v3d_perfmon.c:261 then :270: CLR = GENMASK(2, 0), then EN = 0,
        // and nothing else.
        let writes = bank.writes.borrow();
        assert_eq!(
            &*writes,
            &[(pctr::V3D_V4_PCTR_0_CLR, 0x7), (pctr::V3D_V4_PCTR_0_EN, 0)]
        );
    }

    /// 7.4 GET_VALUES' capture (v3d_perfmon.c:254-262): read and clear, the
    /// counter file left armed — no `EN` write.
    #[test]
    fn capture_reads_then_clears_and_leaves_en() {
        let mut initial: HashMap<usize, u32> = HashMap::new();
        initial.insert(pctr::v3d_pctr_0_pctrx(0), 7);
        initial.insert(pctr::v3d_pctr_0_pctrx(4), 9);
        let bank = StatefulBank::new(initial, |_state, _off, cur, _idx| cur);

        let mut values = [1u64; 5];
        perfmon_capture(&bank, 5, &mut values).expect("capture");
        assert_eq!(&values, &[8u64, 1, 1, 1, 10]);
        assert_eq!(&*bank.writes.borrow(), &[(pctr::V3D_V4_PCTR_0_CLR, 0x1f)]);

        // A full file: CLR = GENMASK(31, 0).
        let bank = StatefulBank::new(HashMap::new(), |_s, _o, cur, _i| cur);
        let mut values = [0u64; 32];
        perfmon_capture(&bank, 32, &mut values).expect("capture 32");
        assert_eq!(
            &*bank.writes.borrow(),
            &[(pctr::V3D_V4_PCTR_0_CLR, 0xffff_ffff)]
        );
    }

    /// A refused capture touches nothing: no read is accumulated and neither
    /// `CLR` nor `EN` is written (the wrapper counts the refusal).
    #[test]
    fn refused_capture_or_stop_writes_nothing() {
        let bank = StatefulBank::new(HashMap::new(), |_s, _o, cur, _i| cur);
        let mut values = [0u64; 4];
        assert_eq!(
            perfmon_capture(&bank, 0, &mut values),
            Err(PerfmonError::InvalidCounterCount { got: 0 })
        );
        assert_eq!(
            perfmon_stop_capture(&bank, 33, &mut values),
            Err(PerfmonError::InvalidCounterCount { got: 33 })
        );
        assert!(bank.writes.borrow().is_empty());
    }

    #[test]
    fn disarm_writes_only_en_zero() {
        let bank = RecordingBank::new();
        perfmon_disarm(&bank);
        // Upstream 7.4 v3d_perfmon.c:270 with capture=false: the single write
        // is EN=0 and nothing else is touched.
        assert_eq!(&*bank.writes.borrow(), &[(pctr::V3D_V4_PCTR_0_EN, 0)]);
    }

    #[test]
    fn stop_rejects_short_values_buffer() {
        let bank = StatefulBank::new(HashMap::new(), |_s, _o, cur, _i| cur);
        let mut values = [0u64; 2];
        assert_eq!(
            perfmon_stop_capture(&bank, 3, &mut values),
            Err(PerfmonError::ValuesBufferTooSmall { need: 3, got: 2 })
        );
    }

    #[test]
    fn descs_table_len_matches_regs_constant() {
        assert_eq!(
            V3D_V71_COUNTER_DESCS.len(),
            pctr::V3D_V71_PERF_COUNTERS as usize
        );
        // Spot-check first + last entries against the upstream C.
        assert_eq!(V3D_V71_COUNTER_DESCS[0].0, "CORE");
        assert_eq!(V3D_V71_COUNTER_DESCS[0].1, "cycle-count");
        assert_eq!(V3D_V71_COUNTER_DESCS[92].0, "QPU");
        assert_eq!(V3D_V71_COUNTER_DESCS[92].1, "QPU-stalls-other");
    }
}
