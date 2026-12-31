// SPDX-License-Identifier: GPL-2.0

//! Allocation of the HVS pools at atomic check: LBM, UPM and dlist RAM.
//!
//! Upstream allocates every plane's LBM and UPM ranges in the plane's
//! `.atomic_check` (`vc4_plane_allocate_lbm` / `vc6_plane_allocate_upm`,
//! vc4_plane.c:1083-1260), refcounts them across state duplication
//! (vc4_plane.c:347-385) and frees them in state destruction (:417-449); the CRTC
//! check allocates the whole display list (`vc4_hvs_atomic_check`,
//! vc4_hvs.c:1639-1690) and the CRTC state's destruction retires it behind a
//! FRCNT stamp (vc4_hvs.c:1156-1194). This file does the same over three
//! `range_alloc::RangeAllocator` pools (drm_mm `DRM_MM_INSERT_BEST` placement,
//! ida handles, refcounts):
//!
//! | FFI (modeset_shim.c caller)       | upstream                                   |
//! |-----------------------------------|--------------------------------------------|
//! | `pigra_drm_plane_alloc` (check)   | `vc4_plane_atomic_check` vc4_plane.c:2468-2491 |
//! | `pigra_drm_hw_get` (duplicate)    | `vc4_plane_duplicate_state` vc4_plane.c:361-366 |
//! | `pigra_drm_hw_put` (destroy, off) | `vc4_plane_destroy_state` vc4_plane.c:425-445, :2457-2466 |
//! | `pigra_drm_crtc_dlist_alloc`      | `vc4_hvs_alloc_dlist_entry` vc4_hvs.c:1090-1142 |
//! | `pigra_drm_dlist_retire`          | `vc4_hvs_mark_dlist_entry_stale` vc4_hvs.c:1156-1194 |
//!
//! # IRQ safety
//!
//! `SpinCell` is a bare `AtomicBool` guard that does not mask interrupts, so no
//! allocator may ever be touched from IRQ context. Every access is in this file,
//! `plane_update.rs`, `hvs_debug.rs` or `driver.rs`, and each caller is process
//! context: plane and CRTC `.atomic_check`, plane and CRTC state duplicate and
//! destroy (atomic ioctl, commit worker, `drm_mode_config_reset`, state free),
//! the CRTC `.atomic_flush` in the commit tail, the async plane hooks (atomic
//! ioctl), debugfs reads and `PinnedDrop`. Upstream needs `spin_lock_irqsave`
//! only because its stale-dlist worker is queued from the EOF IRQ
//! (vc4_hvs.c:1196-1210); here the stale sweep runs inside
//! `pigra_drm_crtc_dlist_alloc`, so the IRQ handlers (`pigra_drm_hvs_eof_irq_ch`,
//! the PV vblank and flip-done gate) read `LIVE_*` atomics only and never take
//! these guards (deviation DEV-95).

use core::sync::atomic::{AtomicU32, Ordering};

use crate::mirror::pigra_hvs::dlist::UpmAssign;
use crate::mirror::pigra_hvs::dlist_ram::{
    DLIST_POOL, DLIST_POOL_HOLES, DlistEntry, Region, Retired, StaleDlistEntry,
};
use crate::mirror::pigra_hvs::range_alloc::{
    Alloc, Handle, RangeAllocator, RangeCore, RangeError, Span, SpinCell, hole_capacity_ok,
};
use crate::mirror::pigra_hvs::scaling::{LBM_POOL_TOTAL_UNITS, lbm_alloc_units, upm_size};
use crate::mirror::pigra_hvs::upm::{MAX_UPM_HANDLES, UPM_BUFF_LINES_LOG2, UPM_POOL_WORDS};
use crate::mirror::pigra_hvs::{DlistError, PlaneDlistState, PlaneHwInputs, compute_plane_dlist};
use crate::pigra_regs::hvs::{HVS_NUM_CHANNELS, HVS_UBM_WORD_SIZE};
use crate::plane_update::{
    CheckReject, DLIST_BUF_WORDS, DRM_UT_DRIVER, DescInvalid, NUM_CHANNELS, PLANE_CHECK_REJECTS,
    PigraPlaneDesc, PigraPlaneWords, UPM_DIAG_FRESH, UPM_DIAG_REUSE, build_plane_words,
    desc_to_inputs, dlist_einval, drm_debug_enabled, einval, load_stepping,
};

// ---------------------------------------------------------------------------
// The per-state handle block crossing the FFI edge.
// ---------------------------------------------------------------------------

/// The hardware references a plane state owns: `struct pigra_hw_handles`
/// (modeset_shim.h), the `lbm_handle` / `upm_handle[]` fields of `struct
/// vc4_plane_state` (vc4_drv.h:496-499). 0 = none. Each non-zero field is
/// exactly one reference.
#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct PigraHwHandles {
    pub lbm: u16,
    pub upm: [u16; UPM_MEM_PLANES],
}

/// Memory planes a UPM handle is kept for: the three the flush path fetches
/// (`PlaneHwInputs::upm`). Upstream reserves `DRM_FORMAT_MAX_PLANES` = 4
/// (vc4_drv.h:499); no format this driver advertises has a fourth.
pub const UPM_MEM_PLANES: usize = 3;

/// Byte size of `struct pigra_hw_handles` (modeset_shim.h), the 8-byte tail
/// of `struct pigra_plane_desc` but its `words` pointer
/// (`PIGRA_PLANE_DESC_SIZEOF`).
pub const PIGRA_HW_HANDLES_SIZEOF: usize = 8;
const _: () = assert!(core::mem::size_of::<PigraHwHandles>() == PIGRA_HW_HANDLES_SIZEOF);

// ---------------------------------------------------------------------------
// Pools.
// ---------------------------------------------------------------------------

/// UPM handles: `ida_alloc_range(…, 1, VC4_NUM_UPM_HANDLES = 32)`
/// (vc4_drv.h:328, vc4_plane.c:1221-1223).
const UPM_HANDLES: usize = MAX_UPM_HANDLES as usize;
/// `drm_mm_init(&hvs->upm_mm, 0, 1024 * HVS_UBM_WORD_SIZE)` (vc4_hvs.c:2267),
/// in UBM words: every upstream UPM size is a multiple of the word
/// (`vc6_upm_size` aligns, vc4_plane.c:978), so word units lose nothing.
const UPM_SEED: [Span; 1] = [Span {
    start: 0,
    len: UPM_POOL_WORDS,
}];
/// Hole slots: holes never exceed live ranges plus seed holes
/// (`range_alloc`, "Hole bound").
const UPM_HOLES: usize = UPM_HANDLES + UPM_SEED.len();
const _: () = assert!(hole_capacity_ok(UPM_HANDLES, UPM_HOLES, UPM_SEED.len()));
/// The UPM pool (`hvs->upm_mm` + `upm_handles` + `upm_refcounts`).
static UPM_ALLOC: RangeAllocator<UPM_HANDLES, UPM_HOLES> =
    SpinCell::new(RangeCore::new(&UPM_SEED));

/// LBM handles: `VC4_NUM_LBM_HANDLES` (vc4_drv.h:315), ida 1..=64
/// (vc4_plane.c:1132-1134).
pub(crate) const LBM_HANDLES: usize = 64;
/// `drm_mm_init(&hvs->lbm_mm, 0, lbm_size)` with the GEN_6 `lbm_size = 1024`
/// (vc4_hvs.c:2246, :2254), in LBM units.
const LBM_SEED: [Span; 1] = [Span {
    start: 0,
    len: LBM_POOL_TOTAL_UNITS,
}];
const LBM_HOLES: usize = LBM_HANDLES + LBM_SEED.len();
const _: () = assert!(hole_capacity_ok(LBM_HANDLES, LBM_HOLES, LBM_SEED.len()));
/// The LBM pool (`hvs->lbm_mm` + `lbm_handles` + `lbm_refcounts`).
static LBM_ALLOC: RangeAllocator<LBM_HANDLES, LBM_HOLES> =
    SpinCell::new(RangeCore::new(&LBM_SEED));

/// Live and stale dlist allocations at once: per channel the installed list, one
/// checked but not yet committed list, and the stale lists waiting for their
/// FRCNT stamp. Upstream allocates nodes without a count limit; running out here
/// takes the same exit as a full `dlist_mm` (free the stale entries by force,
/// retry, vc4_hvs.c:1116-1134). Deviation DEV-97.
pub(crate) const DLIST_HANDLES: usize = 16;
/// `DLIST_POOL` as `Span`s: the dlist RAM left over by the fixed regions
/// (`dlist_ram.rs`), address-ordered and non-adjacent.
const DLIST_SEED: [Span; DLIST_POOL_HOLES] = {
    let mut s = [Span { start: 0, len: 0 }; DLIST_POOL_HOLES];
    let mut i = 0;
    while i < DLIST_POOL_HOLES {
        s[i] = Span {
            start: DLIST_POOL[i].start,
            len: DLIST_POOL[i].len,
        };
        i += 1;
    }
    s
};
const DLIST_HOLES: usize = DLIST_HANDLES + DLIST_SEED.len();
const _: () = assert!(hole_capacity_ok(DLIST_HANDLES, DLIST_HOLES, DLIST_SEED.len()));

/// What a dlist handle currently is (upstream: a `vc4_hvs_dlist_allocation`
/// owned by a CRTC state, or on `hvs->stale_dlist_entries`).
#[derive(Clone, Copy)]
enum DlistSlot {
    Free,
    Live(DlistEntry),
    Stale(StaleDlistEntry),
}

/// The dlist pool (`hvs->dlist_mm` + `stale_dlist_entries`) under one guard,
/// so a slot's state and its range can never disagree.
struct DlistPool {
    core: RangeCore<DLIST_HANDLES, DLIST_HOLES>,
    /// Indexed by `handle - 1`.
    slots: [DlistSlot; DLIST_HANDLES],
    /// The HVS may be read (FRCNT and ENB for the sweep and the retire stamp).
    /// Set by probe once `HVS_BANK_BASE` is published, cleared by `PinnedDrop`
    /// right after `pigra_drm_hw_kill` and by the probe unwind, both under this
    /// guard: a reader holding it either finishes its reads before teardown
    /// proceeds or sees `false` and does bookkeeping only (the state destroys of
    /// `drm_mode_config_cleanup`, which run after the unbind).
    hw_live: bool,
}

static DLIST_ALLOC: SpinCell<DlistPool> = SpinCell::new(DlistPool {
    core: RangeCore::new(&DLIST_SEED),
    slots: [DlistSlot::Free; DLIST_HANDLES],
    hw_live: false,
});

// ---------------------------------------------------------------------------
// Counters.
// ---------------------------------------------------------------------------

/// Stale dlists freed by force because the pool or its handle table was full:
/// the escape of `vc4_hvs_alloc_dlist_entry` (vc4_hvs.c:1116-1137), which may hand
/// out a range the HVS still reads. Expected 0; rises under a commit burst that
/// outruns the frame counter (many non-blocking legacy cursor commits within one
/// frame). Printed by `hvs_dump`.
pub(crate) static DLIST_FORCED_REUSE_COUNT: AtomicU32 = AtomicU32::new(0);

/// Handles named by a plane or CRTC state that their pool does not hold (get, put
/// or lookup refused). Must read 0: any other value means a reference was used
/// after its release or dropped twice. Printed by `hvs_dump`.
pub(crate) static HW_REF_REJECTED: AtomicU32 = AtomicU32::new(0);

/// High-water mark of dlist handles held at once (live and stale, both channels),
/// sampled after every successful `pigra_drm_crtc_dlist_alloc`: how close the pool
/// came to `DLIST_HANDLES`, without which a zero `DLIST_FORCED_REUSE` says little.
/// At least 1 after the first modeset; climbs under a burst of programmed commits
/// inside one frame (non-async legacy cursor moves; two heads each hold installed,
/// checked and stale lists). Never decreases while the module is loaded. Printed
/// by `hvs_dump` as `DLIST_HANDLES_HWM=<n>/<DLIST_HANDLES>`.
pub(crate) static DLIST_HANDLES_HWM: AtomicU32 = AtomicU32::new(0);

/// Count and report one refused reference operation (first five lines, then
/// one in `REPORT_EVERY`).
fn hw_ref_rejected(pool: &str, op: &str, raw: u32, e: RangeError) {
    /// Lines printed before falling back to one in `REPORT_EVERY`.
    const REPORT_FIRST: u32 = 5;
    /// Same cadence as the flush-path `HANDLE_ERROR` warning.
    const REPORT_EVERY: u32 = 300;
    let n = HW_REF_REJECTED.fetch_add(1, Ordering::Relaxed);
    if n < REPORT_FIRST || n.is_multiple_of(REPORT_EVERY) {
        kernel::pr_err!(
            "pigra-drm: {} {} refused for handle {}: {:?} (#{})\n",
            pool,
            op,
            raw,
            e,
            n,
        );
    }
}

/// `-ENOSPC`: a pool or its handle table is full (vc4_plane.c:1137, :1157,
/// :1226, :1245; vc4_hvs.c:1136).
#[inline(always)]
fn enospc() -> core::ffi::c_int {
    use kernel::error::code::ENOSPC;
    ENOSPC.to_errno()
}

// ---------------------------------------------------------------------------
// Plane side.
// ---------------------------------------------------------------------------

/// `vc4_plane_allocate_lbm` / `vc6_plane_allocate_upm` for one handle field: keep
/// `*field` if its range already has `size` units, else drop it and allocate. On
/// every exit `*field` names exactly the reference the state owns, also when the
/// allocation fails after the drop: a field left at the dropped handle would be
/// put a second time by the state's destroy. `Err` carries the refusal.
fn keep_or_replace<const H: usize, const HO: usize>(
    pool: &RangeAllocator<H, HO>,
    field: &mut u16,
    size: u32,
) -> Result<u16, RangeError> {
    let res = pool.with(|c| c.keep_or_replace(Handle::from_raw(*field), size));
    match res {
        Ok(h) => {
            *field = h.into_raw();
            Ok(*field)
        }
        Err((e, kept)) => {
            *field = kept.map_or(0, Handle::into_raw);
            Err(e)
        }
    }
}

/// The plane check's allocation step: dlist size, then LBM, then UPM per memory
/// plane, as `vc4_plane_atomic_check` after `vc6_plane_mode_set`
/// (vc4_plane.c:2468-2491). `Err` is the refusal reason and errno.
fn plane_alloc(
    d: &PigraPlaneDesc,
    hw: &mut PigraHwHandles,
) -> Result<u32, (CheckReject, core::ffi::c_int)> {
    // Probe sets the stepping before the device is registered, so no check
    // can run without it; refuse rather than size the list for a guess.
    let stepping = load_stepping().map_err(|_| (CheckReject::DescInvalid, einval()))?;
    let inputs = desc_to_inputs(d, stepping).map_err(|DescInvalid| (CheckReject::DescInvalid, einval()))?;
    let mut scratch = [0u32; DLIST_BUF_WORDS];
    let state = match compute_plane_dlist(&inputs, &mut scratch) {
        Ok(s) => s,
        Err(e) => {
            // Logs what upstream logs for the same condition.
            let errno = dlist_einval(e, d.modifier);
            let why = match e {
                DlistError::Overflow { .. } => CheckReject::DlistOverflow,
                DlistError::UnsupportedFormat => CheckReject::UnsupportedFormat,
                DlistError::UnsupportedModifier | DlistError::SandHeightTooLarge { .. } => {
                    CheckReject::UnsupportedModifier
                }
                DlistError::ZeroDimension => CheckReject::ZeroDimension,
                DlistError::NoLbmSlot => CheckReject::NoLbmSlot,
                DlistError::FieldOverflow { .. } => CheckReject::FieldOverflow,
                DlistError::SourceBelowChromaSample => CheckReject::SourceBelowChromaSample,
                DlistError::TpzScaleTooLarge => CheckReject::TpzScaleTooLarge,
            };
            return Err((why, errno));
        }
    };

    // LBM (vc4_plane.c:1083-1164): nothing when the plane needs none (:1096-1098,
    // before the handle is touched); GEN_6 does not align (:1100-1107).
    let lbm_units = lbm_alloc_units(&inputs, state.x_scaling, state.y_scaling);
    if lbm_units != 0 {
        // WARN_ON(!vc4_state->lbm_offset), -EINVAL (:1112-1113).
        if state.lbm_offset.is_none() {
            return Err((CheckReject::NoLbmSlot, dlist_einval(DlistError::NoLbmSlot, d.modifier)));
        }
        let before = hw.lbm;
        if let Err(e) = keep_or_replace(&LBM_ALLOC, &mut hw.lbm, lbm_units) {
            return Err(pool_refusal("LBM", CheckReject::LbmExhausted, lbm_units, before, e));
        }
    }

    // UPM, every memory plane (vc4_plane.c:1183-1260).
    let mem_planes = usize::from(inputs.format.num_planes).min(UPM_MEM_PLANES);
    for (m, field) in hw.upm.iter_mut().enumerate().take(mem_planes) {
        // `vc6_upm_size` is 256-aligned bytes (vc4_plane.c:978): exact in words.
        let words = (upm_size(&inputs, m, UPM_BUFF_LINES_LOG2).bytes / HVS_UBM_WORD_SIZE) as u32;
        let before = *field;
        match keep_or_replace(&UPM_ALLOC, field, words) {
            Ok(raw) if raw == before => {
                UPM_DIAG_REUSE.fetch_add(1, Ordering::Relaxed);
            }
            Ok(_) => {
                UPM_DIAG_FRESH.fetch_add(1, Ordering::Relaxed);
            }
            Err(e) => return Err(pool_refusal("UPM", CheckReject::UpmExhausted, words, before, e)),
        }
    }
    Ok(state.dlist_count)
}

/// Map a pool refusal for a request of `size` units (the field held `handle`
/// before) to the reason and errno upstream returns, logging as upstream does.
fn pool_refusal(
    pool: &str,
    exhausted: CheckReject,
    size: u32,
    handle: u16,
    e: RangeError,
) -> (CheckReject, core::ffi::c_int) {
    match e {
        // `upm_size == 0`: -EINVAL (vc4_plane.c:1204-1205).
        RangeError::ZeroSize => (CheckReject::DescInvalid, einval()),
        // "Out of lbm_handles" drm_err (vc4_plane.c:1136) / "Out of
        // upm_handles" drm_dbg = DRM_UT_DRIVER (:1225, drm_print.h:672).
        RangeError::OutOfHandles => {
            match exhausted {
                CheckReject::LbmExhausted => kernel::pr_err!("pigra-drm: Out of lbm_handles\n"),
                _ => {
                    if drm_debug_enabled(DRM_UT_DRIVER) {
                        kernel::pr_info!("pigra-drm: Out of upm_handles\n");
                    }
                }
            }
            (exhausted, enospc())
        }
        // "Failed to allocate LBM/UPM entry: %d" drm_err (vc4_plane.c:1153, :1241).
        RangeError::NoSpace => {
            kernel::pr_err!(
                "pigra-drm: Failed to allocate {} entry of {}: {}\n",
                pool,
                size,
                enospc(),
            );
            (exhausted, enospc())
        }
        RangeError::InvalidHandle | RangeError::HoleTableFull | RangeError::RefOverflow => {
            hw_ref_rejected(pool, "keep_or_replace", u32::from(handle), e);
            (CheckReject::HwRef, einval())
        }
    }
}

/// Plane `.atomic_check` allocation: computes the plane's dlist length into
/// `*dlist_count`, keeps or replaces the LBM and per-memory-plane UPM handles in
/// `*hw`, the state's owned references, then builds the state's words with those
/// handles into `*words` (as `vc6_plane_mode_set` builds `vc4_state->dlist` at
/// check, for the flush to copy). Returns 0, -EINVAL (descriptor, dlist, zero size
/// or broken handle) or -ENOSPC (pool or handle table full).
///
/// On every return `*hw` names exactly the references the state owns: a field is
/// replaced only after its old reference was dropped, and a failed allocation
/// leaves it 0. (Upstream keeps the dropped handle in the field when the ida runs
/// out while another state still holds it, vc4_plane.c:1126-1138, and its destroy
/// puts it again.) The state's destroy (`pigra_drm_hw_put`) therefore releases
/// correctly whatever this returned.
///
/// # Safety
///
/// `d` must point at one fully initialised [`PigraPlaneDesc`] (read only;
/// no `paddr` is dereferenced), `hw` at the new plane state's
/// `struct pigra_hw_handles`, `dlist_count` at a writable `u32` and `words`
/// at the same state's `struct pigra_plane_words`, all valid for the call and
/// not yet visible to any flush (a new state). Null is rejected with
/// -EINVAL. Process context (`.atomic_check`), never from an IRQ.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_plane_alloc(
    d: *const PigraPlaneDesc,
    hw: *mut PigraHwHandles,
    dlist_count: *mut u32,
    words: *mut PigraPlaneWords,
) -> core::ffi::c_int {
    if d.is_null() || hw.is_null() || dlist_count.is_null() || words.is_null() {
        PLANE_CHECK_REJECTS[CheckReject::NullDesc as usize].fetch_add(1, Ordering::Relaxed);
        return einval();
    }
    // SAFETY: non-null and valid for the call (caller contract).
    let (d, hw, words) = unsafe { (&*d, &mut *hw, &mut *words) };
    match plane_alloc(d, hw) {
        Ok(count) => {
            // The words read the handles this check kept or allocated. After a
            // successful sizing pass over the same inputs, the only failure
            // left is a handle lookup (`fill_upm` / `apply_lbm`, counted and
            // logged in `HW_REF_REJECTED` by them).
            let built = load_stepping()
                .map_err(|()| einval())
                .and_then(|stepping| build_plane_words(d, hw, stepping, words));
            if let Err(errno) = built {
                PLANE_CHECK_REJECTS[CheckReject::HwRef as usize].fetch_add(1, Ordering::Relaxed);
                return errno;
            }
            // SAFETY: non-null and writable (caller contract).
            unsafe { *dlist_count = count };
            0
        }
        Err((why, errno)) => {
            PLANE_CHECK_REJECTS[why as usize].fetch_add(1, Ordering::Relaxed);
            errno
        }
    }
}

/// One more reference on `raw` (`refcount_inc`, vc4_plane.c:361-366). The
/// source state keeps its own reference; the new one is the duplicate's.
fn get_ref<const H: usize, const HO: usize>(pool: &RangeAllocator<H, HO>, name: &str, raw: u16) {
    let res = pool.with(|c| {
        let src = Handle::from_raw(raw).ok_or(RangeError::InvalidHandle)?;
        let dup = c.get(&src);
        // `src` stands for the source state's reference, which it keeps.
        let _source_keeps: u16 = src.into_raw();
        dup.map(Handle::into_raw)
    });
    if let Err(e) = res {
        hw_ref_rejected(name, "get", u32::from(raw), e);
    }
}

/// Drop the reference on `raw`, releasing the range at zero
/// (`refcount_dec_and_test`, `vc4_plane_release_*_ida`, vc4_plane.c:387-415).
fn put_ref<const H: usize, const HO: usize>(pool: &RangeAllocator<H, HO>, name: &str, raw: u16) {
    let res = pool.with(|c| match Handle::from_raw(raw) {
        Some(h) => c.put(h).map_err(|(e, still_owned)| {
            // Refused with nothing changed. The state is going away, so the
            // reference is abandoned and the refusal reported.
            let _abandoned: u16 = still_owned.into_raw();
            e
        }),
        None => Err(RangeError::InvalidHandle),
    });
    if let Err(e) = res {
        hw_ref_rejected(name, "put", u32::from(raw), e);
    }
}

/// Plane state duplication: one more reference on every non-zero handle of `*hw`
/// (`vc4_plane_duplicate_state`, vc4_plane.c:361-366).
///
/// # Safety
///
/// `hw` must be null or point at the duplicated state's (already copied)
/// `struct pigra_hw_handles`, readable for the call. Process context.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hw_get(hw: *const PigraHwHandles) {
    if hw.is_null() {
        return;
    }
    // SAFETY: non-null and readable (caller contract).
    let h = unsafe { *hw };
    if h.lbm != 0 {
        get_ref(&LBM_ALLOC, "LBM", h.lbm);
    }
    for &u in h.upm.iter().filter(|&&u| u != 0) {
        get_ref(&UPM_ALLOC, "UPM", u);
    }
}

/// Plane state destruction or plane disable: drop the reference on every non-zero
/// handle of `*hw`, then zero it (`vc4_plane_destroy_state`, vc4_plane.c:425-445;
/// `vc4_plane_free_lbm` / `vc6_plane_free_upm` from the check's disable path,
/// :2457-2467). A range is released when its last state goes away; the commit
/// machinery destroys old states only after flip-done, which here means that LACT
/// shows the new list.
///
/// # Safety
///
/// `hw` must be null or point at the state's `struct pigra_hw_handles`,
/// writable for the call. Process context.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hw_put(hw: *mut PigraHwHandles) {
    if hw.is_null() {
        return;
    }
    // SAFETY: non-null and writable (caller contract).
    let h = unsafe { &mut *hw };
    if h.lbm != 0 {
        put_ref(&LBM_ALLOC, "LBM", h.lbm);
        h.lbm = 0;
    }
    for u in h.upm.iter_mut().filter(|u| **u != 0) {
        put_ref(&UPM_ALLOC, "UPM", *u);
        *u = 0;
    }
}

/// Fill `inputs.upm[m]` (UPM_BASE and UPM_HANDLE of PTR0, vc4_plane.c:1250-1256)
/// from the state's UPM handles, for the paths that never allocate (flush and
/// async). `Err` when a memory plane has no live handle, which a checked state
/// cannot produce (counted in `HW_REF_REJECTED`).
pub(crate) fn fill_upm(inputs: &mut PlaneHwInputs, hw: &PigraHwHandles) -> Result<(), ()> {
    let mem_planes = usize::from(inputs.format.num_planes).min(UPM_MEM_PLANES);
    for (slot, &raw) in inputs.upm.iter_mut().zip(hw.upm.iter()).take(mem_planes) {
        match UPM_ALLOC.with(|c| c.snapshot(raw)) {
            Some(a) => {
                *slot = UpmAssign {
                    base_words: a.start,
                    // `upm_handle - 1` (vc4_plane.c:1253); a live handle is
                    // >= FIRST_HANDLE = 1, so this never saturates.
                    handle_field: u32::from(a.handle).saturating_sub(1),
                };
            }
            None => {
                hw_ref_rejected("UPM", "lookup", u32::from(raw), RangeError::InvalidHandle);
                return Err(());
            }
        }
    }
    Ok(())
}

/// Write the LBM base word (`vc4_state->dlist[lbm_offset] = lbm.start`,
/// vc4_plane.c:1161) from the state's LBM handle, when the plane needs LBM
/// at all (the same `lbm_alloc_units` test as the check, so the two cannot
/// disagree). `Err` when it needs one and holds none.
pub(crate) fn apply_lbm(
    inputs: &PlaneHwInputs,
    state: &mut PlaneDlistState<'_>,
    hw: &PigraHwHandles,
) -> Result<(), ()> {
    if lbm_alloc_units(inputs, state.x_scaling, state.y_scaling) == 0 {
        return Ok(());
    }
    let Some(a) = LBM_ALLOC.with(|c| c.snapshot(hw.lbm)) else {
        hw_ref_rejected("LBM", "lookup", u32::from(hw.lbm), RangeError::InvalidHandle);
        return Err(());
    };
    state.set_lbm_base(a.start).map_err(|_| ())
}

// ---------------------------------------------------------------------------
// CRTC side: the display list.
// ---------------------------------------------------------------------------

/// Sample every HVS channel's FRCNT and ENB, the `frcnt[]` / `active[]` of the
/// stale sweep (vc4_hvs.c:1273-1277). `None` without a live HVS. Called only with
/// the `DLIST_ALLOC` guard held and `hw_live` set.
fn sample_channels() -> Option<([u8; HVS_NUM_CHANNELS], [bool; HVS_NUM_CHANNELS])> {
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return None;
    }
    let stepping = load_stepping().ok()?;
    let bank = crate::mmio_adapter::RawPtrBank::new(base, crate::banks::HVS_IOMEM_SIZE);
    let mut frcnt = [0u8; HVS_NUM_CHANNELS];
    let mut active = [false; HVS_NUM_CHANNELS];
    for (ch, (f, a)) in frcnt.iter_mut().zip(active.iter_mut()).enumerate() {
        *f = crate::plane_update::read_frcnt(&bank, stepping, ch);
        *a = crate::mirror::pigra_hvs::channel::channel_active(&bank, stepping, ch);
    }
    Some((frcnt, active))
}

impl DlistPool {
    /// `sample_channels` while the HVS may be read; `None` after teardown.
    fn sample(&self) -> Option<([u8; HVS_NUM_CHANNELS], [bool; HVS_NUM_CHANNELS])> {
        if self.hw_live { sample_channels() } else { None }
    }

    fn slot_index(raw: u32) -> Option<usize> {
        let i = usize::try_from(raw).ok()?.checked_sub(1)?;
        if i < DLIST_HANDLES { Some(i) } else { None }
    }

    /// Return slot `i`'s range to the pool (`vc4_hvs_free_dlist_entry_locked`,
    /// vc4_hvs.c:1144-1154). On a refusal the slot is left as it was.
    fn release(&mut self, i: usize) {
        let Ok(raw) = u16::try_from(i + 1) else {
            return;
        };
        let res = match Handle::from_raw(raw) {
            Some(h) => self.core.put(h).map_err(|(e, still_owned)| {
                let _kept_in_slot: u16 = still_owned.into_raw();
                e
            }),
            None => Err(RangeError::InvalidHandle),
        };
        match res {
            Ok(()) => self.slots[i] = DlistSlot::Free,
            Err(e) => hw_ref_rejected("dlist", "free", u32::from(raw), e),
        }
    }

    /// The stale sweep (`vc4_hvs_dlist_free_work`, vc4_hvs.c:1264-1286): free
    /// every stale entry whose channel is off or whose stamp has passed.
    fn sweep(&mut self, frcnt: &[u8; HVS_NUM_CHANNELS], active: &[bool; HVS_NUM_CHANNELS]) {
        for i in 0..DLIST_HANDLES {
            if let DlistSlot::Stale(s) = self.slots[i] {
                if s.releasable(frcnt, active) == Ok(true) {
                    self.release(i);
                }
            }
        }
    }

    /// Free every stale entry regardless of its stamp (vc4_hvs.c:1126-1129).
    /// Returns how many were freed.
    fn force_free_stale(&mut self) -> u32 {
        let mut n = 0;
        for i in 0..DLIST_HANDLES {
            if matches!(self.slots[i], DlistSlot::Stale(_)) {
                self.release(i);
                n += 1;
            }
        }
        n
    }

    /// `vc4_hvs_alloc_dlist_entry` (vc4_hvs.c:1090-1142), with the sweep run
    /// first instead of from the EOF IRQ.
    fn alloc(&mut self, ch: usize, dwords: u32) -> Result<u32, RangeError> {
        if let Some((frcnt, active)) = self.sample() {
            self.sweep(&frcnt, &active);
        }
        let h = match self.core.alloc(dwords) {
            Ok(h) => h,
            Err(RangeError::NoSpace | RangeError::OutOfHandles) => {
                kernel::pr_err!(
                    "pigra-drm: Failed to allocate DLIST entry. Requested size={}. ret={}\n",
                    dwords,
                    enospc(),
                );
                let n = self.force_free_stale();
                DLIST_FORCED_REUSE_COUNT.fetch_add(n, Ordering::Relaxed);
                self.core.alloc(dwords)?
            }
            Err(e) => return Err(e),
        };
        let raw = h.into_raw();
        let Some(i) = Self::slot_index(u32::from(raw)) else {
            // Unreachable, `RangeCore` hands out 1..=DLIST_HANDLES; reported all
            // the same.
            hw_ref_rejected("dlist", "alloc", u32::from(raw), RangeError::InvalidHandle);
            return Err(RangeError::InvalidHandle);
        };
        let entry = self.core.snapshot(raw).and_then(|a| {
            DlistEntry::new(
                Region {
                    start: a.start,
                    len: a.len,
                },
                ch,
            )
            .ok()
        });
        match entry {
            Some(e) => {
                self.slots[i] = DlistSlot::Live(e);
                let held = self.slots.iter().filter(|s| !matches!(s, DlistSlot::Free)).count();
                DLIST_HANDLES_HWM.fetch_max(u32::try_from(held).unwrap_or(u32::MAX), Ordering::Relaxed);
                Ok(u32::from(raw))
            }
            None => {
                // Unreachable: the handle was just allocated and `ch` is a
                // validated channel. Give the range back and refuse.
                self.release(i);
                Err(RangeError::InvalidHandle)
            }
        }
    }

    /// `vc4_hvs_mark_dlist_entry_stale` (vc4_hvs.c:1156-1194). Returns the
    /// retired list's channel and start when the hardware was pointed at it.
    fn retire(&mut self, id: u32, programmed: bool) -> Result<Option<(usize, u32)>, ()> {
        let i = Self::slot_index(id).ok_or(())?;
        let DlistSlot::Live(mut e) = self.slots[i] else {
            return Err(());
        };
        if programmed {
            e.mark_programmed();
        }
        let installed = e.programmed();
        let retired = if installed {
            match self.sample().and_then(|(frcnt, _)| frcnt.get(e.channel()).copied()) {
                Some(frcnt) => e.retire(frcnt),
                // No HVS left to read FRCNT from: the device is torn down
                // (`drm_mode_config_cleanup` after the unbind) and nothing scans
                // the list, so it is freed at once.
                None => Retired::FreeNow(e.region()),
            }
        } else {
            // Never programmed: freed at once (vc4_hvs.c:1176-1181); the
            // frame count is not consulted on this arm.
            e.retire(0)
        };
        match retired {
            Retired::FreeNow(_) => self.release(i),
            Retired::Stale(s) => self.slots[i] = DlistSlot::Stale(s),
        }
        Ok(if installed {
            Some((e.channel(), e.region().start))
        } else {
            None
        })
    }
}

/// CRTC `.atomic_check`: allocate the CRTC state's display list of `dwords` (sum
/// of the planes' `dlist_count`, plus 1 for END) on HVS channel `ch` and return
/// its id in `*id` (`vc4_hvs_atomic_check`, vc4_hvs.c:1639-1690). A fresh list
/// every check, TEST_ONLY included; the caller skips it for a CRTC with no channel
/// (`crtc_state->enable == 0`, vc4_kms.c:1040-1063, vc4_hvs.c:1102-1103). Stale
/// lists whose frame has passed are freed first; on exhaustion every stale list is
/// freed by force and the allocation retried (vc4_hvs.c:1116-1134). Returns 0,
/// -EINVAL (bad argument) or -ENOSPC.
///
/// # Safety
///
/// `id` must point at the new CRTC state's `dlist_id`, writable for the
/// call; null is rejected with -EINVAL. Process context (`.atomic_check`).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_crtc_dlist_alloc(ch: u32, dwords: u32, id: *mut u32) -> core::ffi::c_int {
    if id.is_null() || ch as usize >= NUM_CHANNELS || dwords == 0 {
        return einval();
    }
    match DLIST_ALLOC.with(|p| p.alloc(ch as usize, dwords)) {
        Ok(raw) => {
            // SAFETY: non-null and writable (caller contract).
            unsafe { *id = raw };
            0
        }
        Err(RangeError::NoSpace | RangeError::OutOfHandles) => enospc(),
        Err(e) => {
            hw_ref_rejected("dlist", "alloc", dwords, e);
            einval()
        }
    }
}

/// CRTC state destruction: retire the state's list (`vc4_crtc_destroy_state`,
/// vc4_crtc.c:1143-1153, through `vc4_hvs_mark_dlist_entry_stale`,
/// vc4_hvs.c:1156-1194). A list the hardware never saw (`!programmed`: TEST_ONLY,
/// a failed or aborted commit, an inactive CRTC) is freed at once; an installed
/// one is stamped `FRCNT(ch) + 1` and freed by a later sweep once the channel's
/// frame counter reaches the stamp or the channel is off. `id == 0` (no list) is a
/// no-op, as `!alloc` upstream.
///
/// # Safety
///
/// Not an `unsafe fn`: no pointer crosses the ABI and `id` is validated. Call from
/// CRTC state destruction (process context; the one caller,
/// `pigra_pipe_destroy_crtc_state` in modeset_shim.c, takes no hardware bracket).
/// The FRCNT read is gated by the pool's `hw_live` flag under the `DLIST_ALLOC`
/// guard (`set_hw_live`, closed in `PinnedDrop` right after `pigra_drm_hw_kill`):
/// with the HVS gone `sample` returns `None` and an installed list is freed at
/// once.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_dlist_retire(id: u32, programmed: bool) {
    if id == 0 {
        return;
    }
    match DLIST_ALLOC.with(|p| p.retire(id, programmed)) {
        Ok(Some((ch, start))) => crate::plane_update::live_retire_region(ch, start),
        Ok(None) => {}
        Err(()) => hw_ref_rejected("dlist", "retire", id, RangeError::InvalidHandle),
    }
}

/// The range of live list `id` when it belongs to channel `ch` (the flush's
/// `vc4_state->mm->mm_node`, vc4_hvs.c:1831).
pub(crate) fn dlist_region(id: u32, ch: usize) -> Option<Region> {
    let found = DLIST_ALLOC.with(|p| match DlistPool::slot_index(id).map(|i| p.slots[i]) {
        Some(DlistSlot::Live(e)) if e.channel() == ch => Some(e.region()),
        _ => None,
    });
    if found.is_none() {
        hw_ref_rejected("dlist", "lookup", id, RangeError::InvalidHandle);
    }
    found
}

/// `vc4_state->mm->dlist_programmed = true` (vc4_hvs.c:1705) for live list
/// `id`, just before its LPTRS write.
pub(crate) fn dlist_mark_programmed(id: u32) {
    let marked = DLIST_ALLOC.with(|p| {
        let Some(i) = DlistPool::slot_index(id) else {
            return false;
        };
        match &mut p.slots[i] {
            DlistSlot::Live(e) => {
                e.mark_programmed();
                true
            }
            _ => false,
        }
    });
    if !marked {
        hw_ref_rejected("dlist", "mark", id, RangeError::InvalidHandle);
    }
}

// ---------------------------------------------------------------------------
// Diagnostics (debugfs) and teardown.
// ---------------------------------------------------------------------------

/// Snapshot of UPM handle `raw` (`hvs->upm_refcounts[raw]`).
pub(crate) fn upm_snapshot(raw: u16) -> Option<Alloc> {
    UPM_ALLOC.with(|c| c.snapshot(raw))
}

/// Snapshot of LBM handle `raw` (`hvs->lbm_refcounts[raw]`).
pub(crate) fn lbm_snapshot(raw: u16) -> Option<Alloc> {
    LBM_ALLOC.with(|c| c.snapshot(raw))
}

/// One stale list as `hvs_dlist_allocs` prints it.
#[derive(Clone, Copy)]
pub(crate) struct StaleNode {
    pub(crate) span: Span,
    pub(crate) channel: usize,
    pub(crate) target_frame_count: u8,
}

/// Maximum dlist allocations `dlist_nodes` can report.
pub(crate) const DLIST_NODES_MAX: usize = DLIST_HANDLES;

/// Copy every allocated list range (live and stale: a stale node is still in
/// `drm_mm_nodes`, vc4_hvs.c:372-374) into `allocated` and the stale ones into
/// `stale`, under one guard. Returns both counts (each capped by its slice;
/// `DLIST_NODES_MAX` entries always fit).
pub(crate) fn dlist_nodes(allocated: &mut [Span], stale: &mut [StaleNode]) -> (usize, usize) {
    DLIST_ALLOC.with(|p| {
        let (mut na, mut ns) = (0, 0);
        for slot in p.slots.iter() {
            let region = match slot {
                DlistSlot::Free => continue,
                DlistSlot::Live(e) => e.region(),
                DlistSlot::Stale(s) => {
                    if let Some(dst) = stale.get_mut(ns) {
                        *dst = StaleNode {
                            span: Span {
                                start: s.region().start,
                                len: s.region().len,
                            },
                            channel: s.channel(),
                            target_frame_count: s.target_frame_count(),
                        };
                        ns += 1;
                    }
                    s.region()
                }
            };
            if let Some(dst) = allocated.get_mut(na) {
                *dst = Span {
                    start: region.start,
                    len: region.len,
                };
                na += 1;
            }
        }
        (na, ns)
    })
}

/// Open (`true`, probe, after `HVS_BANK_BASE` is published) or close (`false`,
/// right after `pigra_drm_hw_kill` in `PinnedDrop`, and in the probe unwind) the
/// HVS reads of the dlist sweep and retire. Closing waits for a reader already
/// inside (same guard). The pools themselves are never reset: plane and CRTC
/// states still hold references until `drm_mode_config_cleanup` destroys them,
/// which returns every range.
pub(crate) fn set_hw_live(live: bool) {
    DLIST_ALLOC.with(|p| p.hw_live = live);
}
