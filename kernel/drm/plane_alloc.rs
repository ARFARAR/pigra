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
//! `range_alloc::RangeCore` pools (drm_mm `DRM_MM_INSERT_BEST` placement, ida
//! handles, refcounts), the dlist one inside `dlist_pool::DlistPool`:
//!
//! | FFI (modeset_shim.c caller)       | upstream                                   |
//! |-----------------------------------|--------------------------------------------|
//! | `pigra_drm_plane_alloc` (check)   | `vc4_plane_atomic_check` vc4_plane.c:2468-2491 |
//! | `pigra_drm_hw_get` (duplicate)    | `vc4_plane_duplicate_state` vc4_plane.c:361-366 |
//! | `pigra_drm_hw_put` (destroy, off) | `vc4_plane_destroy_state` vc4_plane.c:425-445, :2457-2466 |
//! | `pigra_drm_crtc_dlist_alloc`      | `vc4_hvs_alloc_dlist_entry` vc4_hvs.c:1090-1142 |
//! | `pigra_drm_dlist_retire`          | `vc4_hvs_mark_dlist_entry_stale` vc4_hvs.c:1156-1194 |
//! | `schedule_dlist_sweep` (EOF IRQ)  | `vc4_hvs_schedule_dlist_sweep` vc4_hvs.c:1196-1210 |
//! | `pigra_drm_dlist_sweep` (work)    | `vc4_hvs_dlist_free_work` vc4_hvs.c:1264-1286 |
//!
//! # The lock
//!
//! One spinlock with interrupts off guards the three pools, upstream's
//! `hvs->mm_lock` (vc4_drv.h:392): the end-of-frame hard interrupt takes it to
//! look for stale lists, every other user is process context. It is a leaf:
//! nothing under it takes another lock of this driver, sleeps, allocates or
//! prints on a path that can run.
//!
//! # Old display lists
//!
//! - Marked: the CRTC state's destruction retires its list. Never programmed: freed
//!   at once. Programmed: stale, stamped one frame past the channel's FRCNT.
//! - Swept: every end-of-frame interrupt queues the sweep work while there is a
//!   stale list. The work frees each stale list whose channel is off or whose frame
//!   has come. FRCNT has 6 bits and the compare is right for 32 frames only, so the
//!   sweep must follow the frames and not the next allocation.
//! - A channel that goes off: its list waits, as upstream, for the next sweep, which
//!   any channel's end-of-frame interrupt starts, or for the forced free.
//! - No room: the allocation reports it, frees every stale list and tries again
//!   (vc4_hvs.c:1116-1137).
//! - Unbind and probe unwind: [`set_hw_live`]`(false)`, after the hardware gate is
//!   closed and before the clocks go off, frees the stale lists and cancels the work;
//!   a list retired later is freed at once. The next bind starts with no stale list
//!   and a new end-of-frame line, armed at its first vblank enable.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::mirror::pigra_hvs::dlist::UpmAssign;
use crate::mirror::pigra_hvs::dlist_pool::{DlistPool, DlistSlot, Freed};
use crate::mirror::pigra_hvs::dlist_ram::Region;
use crate::mirror::pigra_hvs::range_alloc::{
    Alloc, Handle, RangeCore, RangeError, Span, hole_capacity_ok,
};
use crate::mirror::pigra_hvs::scaling::{LBM_POOL_TOTAL_UNITS, lbm_alloc_units, upm_size};
use crate::mirror::pigra_hvs::upm::{MAX_UPM_HANDLES, UPM_BUFF_LINES_LOG2, UPM_POOL_WORDS};
use crate::mirror::pigra_hvs::{
    DlistError, PlaneDlistState, PlaneHwInputs, Stepping, compute_plane_dlist,
};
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

unsafe extern "C" {
    /// modeset_shim.h: the lock of the pools, interrupts off.
    fn pigra_drm_hvs_mm_lock_irqsave() -> core::ffi::c_ulong;
    fn pigra_drm_hvs_mm_unlock_irqrestore(flags: core::ffi::c_ulong);
    /// modeset_shim.h: queue [`pigra_drm_dlist_sweep`]; any context.
    fn pigra_drm_dlist_sweep_queue();
    /// modeset_shim.h: cancel it and wait for a run in progress; may sleep.
    fn pigra_drm_dlist_sweep_cancel();
}

/// A pool under the one pool lock. The closure of [`Self::with`] must not sleep and
/// must not touch another pool.
struct MmLocked<T>(UnsafeCell<T>);

// SAFETY: every access to the value goes through `with`, which holds the lock.
unsafe impl<T: Send> Sync for MmLocked<T> {}

impl<T> MmLocked<T> {
    const fn new(v: T) -> Self {
        Self(UnsafeCell::new(v))
    }

    /// Run `f` on the pool with the lock held.
    fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        // SAFETY: a static spinlock, released below on this CPU with these flags.
        let flags = unsafe { pigra_drm_hvs_mm_lock_irqsave() };
        // SAFETY: the lock is held, so this is the only reference to the value.
        let r = f(unsafe { &mut *self.0.get() });
        // SAFETY: pairs the lock above.
        unsafe { pigra_drm_hvs_mm_unlock_irqrestore(flags) };
        r
    }
}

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
static UPM_ALLOC: MmLocked<RangeCore<UPM_HANDLES, UPM_HOLES>> =
    MmLocked::new(RangeCore::new(&UPM_SEED));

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
static LBM_ALLOC: MmLocked<RangeCore<LBM_HANDLES, LBM_HOLES>> =
    MmLocked::new(RangeCore::new(&LBM_SEED));

/// Display lists held at once by both channels, live and stale: a limit upstream
/// does not have (deviation DEV-97).
pub(crate) use crate::mirror::pigra_hvs::dlist_pool::DLIST_HANDLES;

/// The dlist pool and whether the HVS behind it may be read.
struct DlistState {
    pool: DlistPool,
    /// The HVS may be read (FRCNT and ENB). Set by probe once `HVS_BANK_BASE` is
    /// published, cleared by [`set_hw_live`]`(false)`, both under the pool lock: a
    /// reader holding it either finishes its reads before the teardown proceeds or
    /// sees `false` and does bookkeeping only (the state destroys of
    /// `drm_mode_config_cleanup`, which run after the unbind).
    hw_live: bool,
}

static DLIST_ALLOC: MmLocked<DlistState> = MmLocked::new(DlistState {
    pool: DlistPool::new(),
    hw_live: false,
});

// ---------------------------------------------------------------------------
// Counters.
// ---------------------------------------------------------------------------

/// Stale dlists freed by force because the pool or its handle table was full:
/// the escape of `vc4_hvs_alloc_dlist_entry` (vc4_hvs.c:1116-1137), which may hand
/// out a range the HVS still reads. Expected 0; rises only under a commit burst
/// within one frame (many non-blocking legacy cursor commits). Printed by `hvs_dump`.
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
    pool: &MmLocked<RangeCore<H, HO>>,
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
            // Upstream leaves the dropped handle here (vc4_plane.c:1127; deviation DEV-144).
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
fn get_ref<const H: usize, const HO: usize>(pool: &MmLocked<RangeCore<H, HO>>, name: &str, raw: u16) {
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
fn put_ref<const H: usize, const HO: usize>(pool: &MmLocked<RangeCore<H, HO>>, name: &str, raw: u16) {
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
/// shows the new list. A legacy cursor commit does not wait for it
/// (drm_atomic_helper.c:2560-2564), as with vc4.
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

/// The HVS bank and stepping; `None` before probe publishes them and after the
/// unbind. The callers hold the pool lock with `hw_live` set.
fn hvs() -> Option<(crate::mmio_adapter::RawPtrBank, Stepping)> {
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return None;
    }
    let bank = crate::mmio_adapter::RawPtrBank::new(base, crate::banks::HVS_IOMEM_SIZE);
    Some((bank, load_stepping().ok()?))
}

/// Report the stale lists `freed` could not give back.
fn check_freed(freed: Freed) -> u32 {
    if freed.refused != 0 {
        hw_ref_rejected("dlist", "free", freed.refused, RangeError::InvalidHandle);
    }
    freed.freed
}

/// The end-of-frame interrupt's second half, `vc4_hvs_schedule_dlist_sweep`
/// (vc4_hvs.c:1196-1210): queue the sweep if a list is stale. Queued with the lock
/// held, so that no sweep is queued once [`set_hw_live`]`(false)` has returned. The
/// line stays on when no list is stale (deviation DEV-16). Hard-IRQ safe.
pub(crate) fn schedule_dlist_sweep() {
    DLIST_ALLOC.with(|s| {
        if s.hw_live && s.pool.stale_pending() {
            // SAFETY: void FFI, any context.
            unsafe { pigra_drm_dlist_sweep_queue() };
        }
    });
}

/// The body of the sweep work, `vc4_hvs_dlist_free_work` (vc4_hvs.c:1264-1286):
/// read every channel's FRCNT and ENB (:1273-1277) and free the stale lists whose
/// channel is off or whose frame has come, all under the lock as upstream. Nothing
/// once the HVS is gone.
///
/// # Safety
///
/// Not an `unsafe fn`: no argument. Called by the work item in modeset_shim.c, which
/// [`set_hw_live`]`(false)` cancels before `HVS_BANK_BASE` goes.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_dlist_sweep() {
    let freed = DLIST_ALLOC.with(|s| {
        let (bank, stepping) = if s.hw_live { hvs()? } else { return None };
        let mut frcnt = [0u8; HVS_NUM_CHANNELS];
        let mut active = [false; HVS_NUM_CHANNELS];
        for (ch, (f, a)) in frcnt.iter_mut().zip(active.iter_mut()).enumerate() {
            *f = crate::plane_update::read_frcnt(&bank, stepping, ch);
            *a = crate::mirror::pigra_hvs::channel::channel_active(&bank, stepping, ch);
        }
        Some(s.pool.sweep(&frcnt, &active))
    });
    check_freed(freed.unwrap_or_default());
}

/// `vc4_hvs_alloc_dlist_entry` (vc4_hvs.c:1090-1142): insert, and if there is no
/// room report it, free every stale list and insert once more. The report is printed
/// between the two locked sections, as upstream.
fn dlist_alloc(ch: usize, dwords: u32) -> Result<u32, RangeError> {
    let first = DLIST_ALLOC.with(|s| (s.pool.alloc(ch, dwords), s.pool.held()));
    let (res, held) = match first {
        (Err(RangeError::NoSpace | RangeError::OutOfHandles), _) => {
            kernel::pr_err!(
                "pigra-drm: Failed to allocate DLIST entry. Requested size={}. ret={}\n",
                dwords,
                enospc(),
            );
            let (freed, res, held) = DLIST_ALLOC.with(|s| {
                let freed = s.pool.force_free_stale();
                (freed, s.pool.alloc(ch, dwords), s.pool.held())
            });
            DLIST_FORCED_REUSE_COUNT.fetch_add(check_freed(freed), Ordering::Relaxed);
            (res, held)
        }
        r => r,
    };
    DLIST_HANDLES_HWM.fetch_max(u32::try_from(held).unwrap_or(u32::MAX), Ordering::Relaxed);
    res
}

/// CRTC `.atomic_check`: allocate the CRTC state's display list of `dwords` (sum
/// of the planes' `dlist_count`, plus 1 for END) on HVS channel `ch` and return
/// its id in `*id` (`vc4_hvs_atomic_check`, vc4_hvs.c:1639-1690). A fresh list
/// every check, TEST_ONLY included; the caller skips it for a CRTC with no channel
/// (`crtc_state->enable == 0`, vc4_kms.c:1040-1063, vc4_hvs.c:1102-1103). On
/// exhaustion every stale list is freed by force and the allocation retried
/// (vc4_hvs.c:1116-1134). Returns 0, -EINVAL (bad argument) or -ENOSPC.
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
    match dlist_alloc(ch as usize, dwords) {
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
/// one is stamped `FRCNT(ch) + 1` (the read of vc4_hvs.c:1183) and freed by the
/// sweep the next end-of-frame interrupts start. `id == 0` (no list) is a no-op, as
/// `!alloc` upstream.
///
/// # Safety
///
/// Not an `unsafe fn`: no pointer crosses the ABI and `id` is validated. Call from
/// CRTC state destruction (process context; the one caller,
/// `pigra_pipe_destroy_crtc_state` in modeset_shim.c, takes no hardware bracket).
/// The FRCNT read is gated by `hw_live` under the pool lock ([`set_hw_live`], closed
/// in `PinnedDrop` right after `pigra_drm_hw_kill`): with the HVS gone nothing scans
/// the list and it is freed at once.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_dlist_retire(id: u32, programmed: bool) {
    if id == 0 {
        return;
    }
    let retired = DLIST_ALLOC.with(|s| {
        let hw_live = s.hw_live;
        let e = s.pool.retire(id, programmed, |ch| {
            let (bank, stepping) = if hw_live { hvs()? } else { return None };
            Some(crate::plane_update::read_frcnt(&bank, stepping, ch))
        })?;
        if e.programmed() {
            // Under the lock, so that no sweep frees the range before the async paths
            // stop writing to it. Atomics only.
            crate::plane_update::live_retire_region(e.channel(), e.region().start);
        }
        Ok(())
    });
    if let Err(e) = retired {
        hw_ref_rejected("dlist", "retire", id, e);
    }
}

/// The range of live list `id` when it belongs to channel `ch` (the flush's
/// `vc4_state->mm->mm_node`, vc4_hvs.c:1831).
pub(crate) fn dlist_region(id: u32, ch: usize) -> Option<Region> {
    let found = DLIST_ALLOC
        .with(|s| s.pool.live(id))
        .filter(|e| e.channel() == ch)
        .map(|e| e.region());
    if found.is_none() {
        hw_ref_rejected("dlist", "lookup", id, RangeError::InvalidHandle);
    }
    found
}

/// `vc4_state->mm->dlist_programmed = true` (vc4_hvs.c:1705) for live list
/// `id`, just before its LPTRS write.
pub(crate) fn dlist_mark_programmed(id: u32) {
    if let Err(e) = DLIST_ALLOC.with(|s| s.pool.mark_programmed(id)) {
        hw_ref_rejected("dlist", "mark", id, e);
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
/// `stale`, under one lock. Returns both counts (each capped by its slice;
/// `DLIST_NODES_MAX` entries always fit).
pub(crate) fn dlist_nodes(allocated: &mut [Span], stale: &mut [StaleNode]) -> (usize, usize) {
    DLIST_ALLOC.with(|s| {
        let (mut na, mut ns) = (0, 0);
        for slot in s.pool.slots() {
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
/// right after `pigra_drm_hw_kill` in `PinnedDrop` and on a register failure, and in
/// the probe unwind) the HVS reads of the dlist pool. Closing also frees the stale
/// lists (the channels are off; `vc4_hvs_unbind` removes every node,
/// vc4_hvs.c:2843-2844) and cancels the sweep work: with `hw_live` false under the
/// lock no interrupt queues it again. It may sleep.
///
/// The live lists and the other pools are never reset: plane and CRTC states still
/// hold references until `drm_mode_config_cleanup` destroys them, which returns
/// every range.
pub(crate) fn set_hw_live(live: bool) {
    let freed = DLIST_ALLOC.with(|s| {
        s.hw_live = live;
        if live { Freed::default() } else { s.pool.force_free_stale() }
    });
    check_freed(freed);
    if !live {
        // SAFETY: void FFI; process context, no lock held.
        unsafe { pigra_drm_dlist_sweep_cancel() };
    }
}
