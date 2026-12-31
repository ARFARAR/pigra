// SPDX-License-Identifier: GPL-2.0

//! PV vblank IRQ handlers (hard-IRQ context), the `PV_INTEN` writes of the
//! vblank callbacks, and the flip-event counters.
//!
//! A handler reads `PV_INTSTAT`, acks `VFP_START` and advances the DRM vblank
//! counter with `drm_crtc_handle_vblank`; banks and CRTC pointers are per PV
//! instance, so each PV drives its own CRTC. It may touch only the module
//! statics below: no `Devres`, no `drm::Device`, nothing devres-managed.

use core::sync::atomic::{AtomicPtr, AtomicU32, AtomicUsize, Ordering};
use kernel::prelude::*;

use crate::mmio_adapter::RawPtrBank;

/// Number of PV instances the driver serves, the length of the per-instance
/// arrays. Instance 0 = PV0, HDMI0, HVS channel 0 (required); instance 1 = PV1,
/// HDMI1, channel 1 (its pointers stay null when the DT node is absent).
pub const NUM_PV_INSTANCES: usize = 2;

/// Per-instance PV MMIO base: stored by probe right after the bank is mapped,
/// cleared by `PinnedDrop` after `free_irq` (index 1, then 0). Index 0 = PV0
/// (brcm,bcm2712-pixelvalve0), index 1 = PV1 (brcm,bcm2712-pixelvalve1).
pub(crate) static PV_BANK_BASE: [AtomicPtr<u8>; NUM_PV_INSTANCES] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];

/// Mapped byte length of `PV_BANK_BASE[i]`'s DT `reg` window
/// (`ForeignBank::size_for_irq`), with which `RawPtrBank` checks every PV access.
/// 0 = never stored: every access is refused and counted in `MMIO_OOB`.
pub(crate) static PV_BANK_SIZE: [AtomicUsize; NUM_PV_INSTANCES] =
    [AtomicUsize::new(0), AtomicUsize::new(0)];

/// Per-instance `drm_crtc` pointer, set by modeset_shim.c once both pipes are
/// initialised, cleared in `PinnedDrop`. Index 0 = pipe.crtc, index 1 =
/// pipe1.crtc.
pub(crate) static DRM_CRTC_PTR: [AtomicPtr<kernel::bindings::drm_crtc>; NUM_PV_INSTANCES] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];

/// Per-instance Linux IRQ number returned by of_irq_get, for the `free_irq` in
/// `PinnedDrop`.
pub(crate) static PV_IRQ_LINUX: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// `dev_id` cookies for request_irq/free_irq, one per instance. They are not
/// pointers: IRQF_SHARED only needs a value that names the handler.
pub(crate) const IRQ_DEV_ID_SENTINEL_PV0: usize = 0xdead_beef;
pub(crate) const IRQ_DEV_ID_SENTINEL_PV1: usize = 0xdead_bef1;

// irqreturn_t values: 0 = IRQ_NONE, 1 = IRQ_HANDLED (linux/irqreturn.h:11-14).
const IRQ_NONE: u32 = 0;
const IRQ_HANDLED: u32 = 1;

extern "C" {
    /// drm_vblank.c:2017. Advances the vblank counter and wakes
    /// drm_atomic_helper_wait_for_flip_done.
    fn drm_crtc_handle_vblank(crtc: *mut kernel::bindings::drm_crtc) -> bool;

    /// modeset_shim.c: `vc4_crtc_handle_page_flip` (vc4_crtc.c:848-884). Sends
    /// the instance's held flip event once
    /// `pigra_drm_should_deliver_flip_done` (plane_update.rs) sees the committed
    /// dlist latched. Callable from hard-IRQ context; takes
    /// crtc->dev->event_lock.
    fn pigra_drm_check_and_deliver_flip_done(
        instance: u32,
        crtc: *mut kernel::bindings::drm_crtc,
    );

    /// modeset_shim.c: stores `ktime_get()` for this PV instance, as
    /// `vc4_crtc_handle_vblank` first does with `t_vblank` (vc4_crtc.c:891).
    /// `pigra_crtc_get_scanout_position` returns it in place of a live
    /// `ktime_get()` when called from the vblank IRQ (vc4_crtc.c:224-227).
    /// Callable from hard-IRQ context: one aligned 64-bit store, no lock.
    fn pigra_drm_record_t_vblank(instance: u32);
}

/// Once-a-second log line of the vblank IRQ (`pv{N}_vblank IRQ #n`), for
/// bring-up. Off by default: it is printed in hard-IRQ context in front of the
/// flip-done delivery, and a serial console at 115200 baud takes about 5 ms for
/// it with interrupts disabled, a third of a 60 Hz frame.
const VBLANK_IRQ_HEARTBEAT: bool = false;

/// Per-instance vblank IRQ body, shared by the two C entry points below.
///
/// SAFETY: `instance` must be in [0, NUM_PV_INSTANCES), and
/// `PV_BANK_BASE[instance]`, while non-null, must be a live mapping: it is
/// cleared only after `free_irq`, and unmapped after that.
#[inline]
unsafe fn pv_irq(instance: usize) -> u32 {
    let pv_base = PV_BANK_BASE[instance].load(Ordering::Acquire);
    if pv_base.is_null() {
        return IRQ_NONE;
    }

    // Read PV_INTSTAT and, if VFP_START is latched, ack it (write 1 to clear):
    // `pigra_pv::irq::handle`, mirror of `vc4_crtc_irq_handler`
    // (vc4_crtc.c:903-916, ack at :910). pv_base stays mapped while the handler
    // can run (see above); RawPtrBank bounds-checks both accesses.
    let pv = RawPtrBank::new(pv_base, PV_BANK_SIZE[instance].load(Ordering::Acquire));
    if !crate::mirror::pigra_pv::irq::handle(&pv).vfp_start {
        return IRQ_NONE;
    }

    // The timestamp is taken before drm_crtc_handle_vblank, so it holds none of
    // the DRM core's lock latency. Same order upstream: ack (vc4_crtc.c:910),
    // t_vblank (vc4_crtc.c:891), drm_crtc_handle_vblank (:896).
    //
    // SAFETY: C helper in modeset_shim.c; it bounds-checks `instance` and does
    // one aligned 64-bit store. Safe from hard-IRQ context.
    unsafe { pigra_drm_record_t_vblank(instance as u32) };

    // Advance the DRM vblank counter; wakes drm_atomic_helper_wait_for_flip_done.
    let crtc = DRM_CRTC_PTR[instance].load(Ordering::Acquire);
    if !crtc.is_null() {
        // SAFETY (of the drm_crtc_handle_vblank call below): crtc is the
        // drm_crtc embedded in a drm_simple_display_pipe of the drmm-managed
        // modeset state, valid until DRM device release. drm_crtc_handle_vblank
        // is made for the vblank interrupt handler (drm_vblank.c:1997-2016).

        // `verbose` logs the first five IRQs of each instance: they show that the
        // line is live and that drm_crtc_vblank_on was called (handle_vblank =
        // true).
        static IRQ_COUNT: [core::sync::atomic::AtomicU32; NUM_PV_INSTANCES] = [
            core::sync::atomic::AtomicU32::new(0),
            core::sync::atomic::AtomicU32::new(0),
        ];
        let n = IRQ_COUNT[instance].fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        let handled = unsafe { drm_crtc_handle_vblank(crtc) };
        // The once-a-second repeat is gated by VBLANK_IRQ_HEARTBEAT.
        if n < 5 || (VBLANK_IRQ_HEARTBEAT && n % 60 == 0) {
            pr_verbose!(
                "pigra-drm: pv{}_vblank IRQ #{} handle_vblank={}\n",
                instance,
                n,
                handled
            );
        }

        // The second call of vc4_crtc_handle_vblank (vc4_crtc.c:897,
        // `vc4_crtc_handle_page_flip`): send the flip event held since
        // atomic_flush if SCALER6_DISPX_DL.LACT shows the committed dlist head.
        // On a mismatch the event stays held for a later vblank.
        //
        // SAFETY: `crtc` is the pointer pigra_drm_set_crtc_ptr stored, non-null
        // here; the C helper takes event_lock itself and is safe to call from
        // hard-IRQ context.
        unsafe { pigra_drm_check_and_deliver_flip_done(instance as u32, crtc) };
    }

    IRQ_HANDLED
}

/// PV0 vblank IRQ handler, a C-callable `irq_handler_t`.
///
/// Neither argument is read: under `IRQF_SHARED`, `dev_id` is the
/// `IRQ_DEV_ID_SENTINEL_PV0` cookie, not a pointer.
///
/// # Safety
///
/// Call only from the kernel IRQ subsystem, in hard-IRQ context, on the line
/// `pigra_foreign_irq_install` registered against the PV0 DT node; nothing here
/// may sleep.
///
/// `PV_BANK_BASE[0]`, while non-null, must name a live PV0 MMIO mapping for the
/// whole call: the body reads `PV_INTSTAT` and writes 1 back through it.
/// `PinnedDrop` (driver.rs) guarantees that: `free_irq`, which waits for a
/// running handler, runs before `PV_BANK_BASE` is nulled. A null is handled and
/// returns `IRQ_NONE`. `DRM_CRTC_PTR[0]`, when non-null, must be the `drm_crtc`
/// embedded in the drmm-managed `pigra_drm_modeset`, alive until DRM device
/// release: it goes straight to `drm_crtc_handle_vblank` from this hard-IRQ
/// context.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_pv0_irq_handler(
    _irq: core::ffi::c_int,
    _dev_id: *mut core::ffi::c_void,
) -> u32 {
    // SAFETY: instance 0 is in-bounds; delegate to pv_irq.
    unsafe { pv_irq(0) }
}

/// PV1 vblank IRQ handler, a C-callable `irq_handler_t`. Returns `IRQ_NONE` if
/// PV1 was never mapped (its DT node is absent).
///
/// # Safety
///
/// Identical contract to [`pigra_drm_pv0_irq_handler`], read with instance 1:
/// hard-IRQ context only, on the line registered against the PV1 DT node,
/// `dev_id` = `IRQ_DEV_ID_SENTINEL_PV1` (a cookie, never dereferenced), and
/// `PV_BANK_BASE[1]` / `DRM_CRTC_PTR[1]` either null or live under the same
/// order of teardown, `free_irq` before the pointers are cleared.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_pv1_irq_handler(
    _irq: core::ffi::c_int,
    _dev_id: *mut core::ffi::c_void,
) -> u32 {
    // SAFETY: instance 1 is in-bounds; delegate to pv_irq.
    unsafe { pv_irq(1) }
}

// Vblank IRQ masking as in vc4. `pigra_drm_modeset_init` sets
// `dev->vblank_disable_immediate = true` before `drm_vblank_init`
// (vc4_kms.c:1222, :1224) and `pigra_pipe_enable` calls `drm_crtc_vblank_on`
// before `configure_mode` (vc4_crtc.c:694). `PV_INTEN` is written only where vc4
// writes it: `= 0` at bind and unbind (vc4_crtc.c:1550, :1570; [`pv_bind_clear`],
// [`pv_unbind_clear`]), `= VFP_START` by `.enable_vblank` when DRM takes the
// first vblank reference (:824) and `= 0` by `.disable_vblank` (:843) on the
// first vblank after the last reference drops (drm_vblank.c:1981-1991).

/// Diagnostic knob, `false` in a normal build. `true` sends the flip event of an
/// enabling commit from `pigra_crtc_atomic_flush`, before `configure_mode`:
/// vblank is still off there, `drm_crtc_vblank_get` fails
/// (drm_vblank.c:1243-1246), and every such event is counted in
/// [`FLIP_EVENT_IMMEDIATE`]. It shows that the counter can move.
pub(crate) const PIGRA_DRM_ABLATE_ENABLE_EVENT_IN_FLUSH: bool = false;

/// C side of [`PIGRA_DRM_ABLATE_ENABLE_EVENT_IN_FLUSH`], read by
/// `pigra_crtc_atomic_flush`.
///
/// # Safety
///
/// FFI-safe: no arguments, returns a compile-time constant, touches nothing.
/// `pub(crate)`, as the C entry points below: `#[no_mangle]` alone puts the
/// symbol in the object for `modeset_shim.c`, and a `pub` item of this private
/// module draws an `unreachable_pub` warning.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_ablate_enable_event_in_flush() -> bool {
    PIGRA_DRM_ABLATE_ENABLE_EVENT_IN_FLUSH
}

/// Calls of [`pigra_drm_pv_enable_vblank`] / [`pigra_drm_pv_disable_vblank`]
/// that wrote `PV_INTEN`, per PV instance: the DRM core switching the vblank IRQ
/// on and off (the bind and unbind writes are not counted). Both move around
/// every burst of vblank references (a held flip event, a WAIT_VBLANK), and
/// `pv_vblank_disable` once more when the CRTC is disabled with vblank on
/// (drm_vblank.c:1388-1389). Printed in `hvs_dump` (`CRTC_VBLANK`), never reset
/// while the module is loaded.
pub(crate) static PV_VBLANK_ENABLE: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];
pub(crate) static PV_VBLANK_DISABLE: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// Flip events of a CRTC lit in the new state that were sent without a vblank
/// whose LACT showed the committed dlist: no vblank reference could be taken,
/// the dlist upload or `configure_mode` failed, or a held event was superseded
/// unsent. Must stay 0. Printed in `hvs_dump` (`CRTC_VBLANK`).
pub(crate) static FLIP_EVENT_IMMEDIATE: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// Flip events of enabling commits that `pigra_pipe_enable` held for the
/// LACT-gated vblank delivery. Every commit that lights a CRTC carries an event
/// (`drm_atomic_helper_setup_commit`, drm_atomic_helper.c), so this grows by one
/// per enable of the head from off.
pub(crate) static FLIP_EVENT_ENABLE_HELD: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// Commit events `pigra_pipe_disable` sent, as `vc4_crtc_atomic_disable` sends
/// `crtc->state->event` (vc4_crtc.c:668, :629-641): the event of a commit that
/// switches the CRTC off and of a modeset of a lit CRTC. Every commit that
/// touches a lit CRTC carries an event (`drm_atomic_helper_setup_commit`,
/// drm_atomic_helper.c), so this grows by one per disable; a modeset of a lit
/// CRTC moves it, not [`FLIP_EVENT_ENABLE_HELD`]. Printed in `hvs_dump`
/// (`CRTC_VBLANK`).
pub(crate) static FLIP_EVENT_DISABLE_SENT: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// One count in `counters[instance]`; a bad instance is logged, not indexed.
fn count_flip_event(counters: &[AtomicU32; NUM_PV_INSTANCES], instance: u32, what: &str) {
    match counters.get(instance as usize) {
        Some(c) => {
            c.fetch_add(1, Ordering::Relaxed);
        }
        None => pr_warn!("pigra-drm: {} counted for bad instance={}\n", what, instance),
    }
}

/// C-callable: count one [`FLIP_EVENT_IMMEDIATE`] event on `instance`.
///
/// # Safety
///
/// FFI-safe: scalar argument only, touches nothing but an atomic counter
/// array, and a bad `instance` is logged instead of indexed. Callable from
/// any context (one atomic add, no lock), including under `event_lock`.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_flip_event_immediate(instance: u32) {
    count_flip_event(&FLIP_EVENT_IMMEDIATE, instance, "immediate flip event");
}

/// C-callable: count one [`FLIP_EVENT_ENABLE_HELD`] event on `instance`.
///
/// # Safety
///
/// Same contract as [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_flip_event_enable_held(instance: u32) {
    count_flip_event(&FLIP_EVENT_ENABLE_HELD, instance, "enable-held flip event");
}

/// C-callable: count one [`FLIP_EVENT_DISABLE_SENT`] event on `instance`.
///
/// # Safety
///
/// As [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_flip_event_disable_sent(instance: u32) {
    count_flip_event(&FLIP_EVENT_DISABLE_SENT, instance, "disable-sent flip event");
}

/// Async page flips (`DRM_MODE_PAGE_FLIP_ASYNC` through the legacy page-flip
/// ioctl, `pigra_crtc_page_flip` in `modeset_shim.c`) per PV instance, printed in
/// `hvs_dump` `CRTC_VBLANK`, never reset while the module is loaded. Every
/// accepted flip ends in exactly one of [`ASYNC_FLIPS`], [`ASYNC_FLIPS_STORED`]
/// and [`ASYNC_FLIPS_SUPERSEDED`] and sends its event (if it asked for one) right
/// then, not at a vblank: an async flip's event is not a held flip event and
/// never reaches [`FLIP_EVENT_IMMEDIATE`].
///
/// This one counts flips whose pointer pairs were written into the primary's
/// stored words and the live list.
pub(crate) static ASYNC_FLIPS: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];
/// Flips whose pairs went into the stored words only: the live list did not hold
/// that words build (the CRTC was off, or a list of another build was live); the
/// next flush composing the primary shows them.
pub(crate) static ASYNC_FLIPS_STORED: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];
/// Accepted flips whose stored words were rebuilt after the ioctl (a commit
/// re-checked the primary, and its words already name the flip's fb or a later
/// one), so the live list got the pairs only while it still scanned the prepared
/// build; or the device was torn down and nothing was written.
pub(crate) static ASYNC_FLIPS_SUPERSEDED: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];
/// Accepted flips that waited for their framebuffer's producer fence (the
/// dma_fence callback path, `vc4_async_set_fence_cb`, vc4_crtc.c:993-996); the
/// rest completed inside the ioctl, or right after the flips already queued.
/// Rises only with a GPU-rendered buffer.
pub(crate) static ASYNC_FLIPS_FENCED: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];
/// Async flips this driver refused (-EBUSY, -EINVAL, -ENOMEM, a vblank reference
/// it could not take). vc4 refuses none of its own; the DRM core's refusals (no
/// `DRM_CAP_ASYNC_PAGE_FLIP`, a format change) never reach the driver.
pub(crate) static ASYNC_FLIPS_REFUSED: [AtomicU32; NUM_PV_INSTANCES] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// C-callable: count one [`ASYNC_FLIPS`] flip on `instance`.
///
/// # Safety
///
/// Same contract as [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_async_flip(instance: u32) {
    count_flip_event(&ASYNC_FLIPS, instance, "async flip");
}

/// C-callable: count one [`ASYNC_FLIPS_STORED`] flip on `instance`.
///
/// # Safety
///
/// Same contract as [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_async_flip_stored(instance: u32) {
    count_flip_event(&ASYNC_FLIPS_STORED, instance, "stored-only async flip");
}

/// C-callable: count one [`ASYNC_FLIPS_SUPERSEDED`] flip on `instance`.
///
/// # Safety
///
/// Same contract as [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_async_flip_superseded(instance: u32) {
    count_flip_event(&ASYNC_FLIPS_SUPERSEDED, instance, "superseded async flip");
}

/// C-callable: count one [`ASYNC_FLIPS_FENCED`] flip on `instance`.
///
/// # Safety
///
/// Same contract as [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_async_flip_fenced(instance: u32) {
    count_flip_event(&ASYNC_FLIPS_FENCED, instance, "fenced async flip");
}

/// C-callable: count one [`ASYNC_FLIPS_REFUSED`] flip on `instance`.
///
/// # Safety
///
/// Same contract as [`pigra_drm_count_flip_event_immediate`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_count_async_flip_refused(instance: u32) {
    count_flip_event(&ASYNC_FLIPS_REFUSED, instance, "refused async flip");
}

/// The pipe's `.enable_vblank` callback in modeset_shim.c calls this with its PV
/// instance (0 = PV0/HDMI0, 1 = PV1/HDMI1). Writes `PV_INTEN = VFP_START`, the
/// absolute write of `vc4_enable_vblank` (vc4_crtc.c:824), via the mirror
/// `pigra_pv::irq::enable_vblank`. Any other `PV_INT_*` mask bit the firmware
/// left set is cleared, as upstream does.
///
/// Returns 0 on success, -ENODEV when the PV bank is not mapped, -EINVAL on
/// an out-of-range instance.
///
/// # Safety
///
/// No pointer crosses the ABI and `instance` is bounds-checked here, so no
/// argument can make this unsound. What the caller owes is serialisation: the
/// body writes `PV_INTEN`, and the other writers of that register are
/// [`pigra_drm_pv_disable_vblank`] and the bind and unbind writes
/// ([`pv_bind_clear`], [`pv_unbind_clear`]), which run while no CRTC has vblank
/// on (before the IRQ is requested; after `drm_atomic_helper_shutdown` turned
/// every CRTC's vblank off). The DRM core provides it: `drm_vblank_enable` runs
/// with `dev->vbl_lock` held and `dev->vblank_time_lock` taken
/// (drm_vblank.c:1193-1195). So call this from the `.enable_vblank` callback
/// only, in that atomic (IRQs disabled) context, never from the PV IRQ handler
/// and never concurrently on the same instance. `PV_BANK_BASE[instance]` must be
/// live for the call; a null is handled and returns -ENODEV.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_pv_enable_vblank(instance: u32) -> core::ffi::c_int {
    if (instance as usize) >= NUM_PV_INSTANCES {
        return kernel::error::code::EINVAL.to_errno();
    }
    let pv_base = PV_BANK_BASE[instance as usize].load(Ordering::Acquire);
    if pv_base.is_null() {
        return kernel::error::code::ENODEV.to_errno();
    }
    // Mapped while published; RawPtrBank bounds-checks.
    let pv = RawPtrBank::new(pv_base, PV_BANK_SIZE[instance as usize].load(Ordering::Acquire));
    crate::mirror::pigra_pv::irq::enable_vblank(&pv);
    PV_VBLANK_ENABLE[instance as usize].fetch_add(1, Ordering::Relaxed);
    0
}

/// The pipe's `.disable_vblank` callback in modeset_shim.c calls this with its PV
/// instance. Writes `PV_INTEN = 0`, the absolute write of `vc4_disable_vblank`
/// (vc4_crtc.c:843), via the mirror `pigra_pv::irq::disable_vblank`; upstream's
/// DSI0 exception (:842) does not apply (the Pi 5 is HDMI only here). A no-op on
/// an unmapped instance.
///
/// # Safety
///
/// Same contract as [`pigra_drm_pv_enable_vblank`]: `instance` is bounds-checked,
/// no pointer crosses the ABI, and the caller owes only serialisation of the
/// `PV_INTEN` write against that function. The DRM core calls this under
/// `dev->vbl_lock` (`vblank_disable_fn`, drm_vblank.c:514-519, a timer callback in
/// softirq context, so this must not sleep). With `vblank_disable_immediate`
/// (vc4_kms.c:1222) the same function also runs from `drm_handle_vblank`
/// (drm_vblank.c:1990-1991), i.e. from this file's PV IRQ handler in hard-IRQ
/// context, still under `vbl_lock`. `PV_BANK_BASE[instance]` must be live for the
/// call; a null is handled as a no-op.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_pv_disable_vblank(instance: u32) {
    if (instance as usize) >= NUM_PV_INSTANCES {
        return;
    }
    let pv_base = PV_BANK_BASE[instance as usize].load(Ordering::Acquire);
    if pv_base.is_null() {
        return;
    }
    // Mapped while published; RawPtrBank bounds-checks.
    let pv = RawPtrBank::new(pv_base, PV_BANK_SIZE[instance as usize].load(Ordering::Acquire));
    crate::mirror::pigra_pv::irq::disable_vblank(&pv);
    PV_VBLANK_DISABLE[instance as usize].fetch_add(1, Ordering::Relaxed);
}

/// The PV bank `instance` names, or `None` while it is unmapped (PV1 on a
/// board without the node) or out of range.
fn pv_bank(instance: usize) -> Option<RawPtrBank> {
    let base = PV_BANK_BASE.get(instance)?.load(Ordering::Acquire);
    if base.is_null() {
        return None;
    }
    let size = PV_BANK_SIZE.get(instance)?.load(Ordering::Acquire);
    // Mapped while published; RawPtrBank bounds-checks.
    Some(RawPtrBank::new(base, size))
}

/// `vc4_crtc_bind`'s pair `PV_INTEN = 0; PV_INTSTAT = VFP_START`
/// (vc4_crtc.c:1550-1551, `pigra_pv::irq::clear_at_bind`). Probe runs it right
/// before it requests `instance`'s vblank IRQ (:1552), as upstream does. It must
/// not run at a modeset: after `drm_crtc_vblank_on` it could mask an IRQ the DRM
/// core has just enabled for a reference holder. A no-op on an unmapped instance.
pub(crate) fn pv_bind_clear(instance: usize) {
    if let Some(pv) = pv_bank(instance) {
        crate::mirror::pigra_pv::irq::clear_at_bind(&pv);
    }
}

/// `vc4_crtc_unbind`'s `PV_INTEN = 0` (vc4_crtc.c:1570), through the mirror's
/// `disable_vblank` (:843 is the same write). `PinnedDrop` runs it after
/// `drm_atomic_helper_shutdown` (every CRTC's vblank off, so no reference holder
/// can re-enable the IRQ: `drm_vblank_get` fails while `inmodeset`,
/// drm_vblank.c:1240-1245, :1397-1400) and before `free_irq`, the order of
/// component unbind and its devres. Not counted in [`PV_VBLANK_DISABLE`], as it
/// is not the DRM core's. A no-op on an unmapped instance.
pub(crate) fn pv_unbind_clear(instance: usize) {
    if let Some(pv) = pv_bank(instance) {
        crate::mirror::pigra_pv::irq::disable_vblank(&pv);
    }
}

/// Stores the `drm_crtc` address of each pipe for its IRQ handler. Called from
/// modeset_shim.c after both pipes are initialised.
///
/// # Safety
///
/// `crtc` must be the address of `pipe.crtc` or `pipe1.crtc` inside the
/// drmm-managed `pigra_drm_modeset` struct (modeset_shim.c) and must stay valid
/// until DRM device release: the PV IRQ handler loads this cell on every vblank
/// and passes it to `drm_crtc_handle_vblank` from hard-IRQ context, so
/// publishing a stack address or a structure freed earlier is a use-after-free in
/// interrupt context. A null `crtc` is accepted and disarms vblank delivery for
/// that instance.
///
/// `instance` must match the pipe (0 or 1); out-of-range values are ignored.
/// Call from process context at bind time only: the `Release` store pairs with
/// the handler's `Acquire` load, but nothing serialises a second publish against
/// a live IRQ.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_set_crtc_ptr(
    crtc: *mut kernel::bindings::drm_crtc,
    instance: u32,
) {
    if (instance as usize) < NUM_PV_INSTANCES {
        DRM_CRTC_PTR[instance as usize].store(crtc, Ordering::Release);
    }
}
