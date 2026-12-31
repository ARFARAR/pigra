// SPDX-License-Identifier: GPL-2.0

//! V4L2 registration glue: the Rust side of `v4l2_shim.c`.
//!
//! [`v4l2_prepare`] builds the device-wide state (`v4l2_device`, M2M device,
//! media device, 36-bit DMA mask) and [`v4l2_publish`] registers the
//! `/dev/video<N>` node, upstream's hevc_d.c:233-294. The per-fd context is
//! allocated in C, in `pigra_hevc_open()`.
//!
//! `HEVC_DEV` and `VIDEO_DEV` hold raw pointers to objects the C shim owns.
//! Probe writes each with `publish_slot`, into a null slot only;
//! [`v4l2_unpublish`] and [`v4l2_unbind`] swap in null, so a rollback and a
//! remove may both run them. The statics are the handles a bind needs for its
//! remove, not the objects' lifetime: the C state is refcounted through its
//! embedded `v4l2_device` and outlives the unbind while a `/dev/videoN` fd is
//! open (`struct pigra_hevc_dev` in v4l2_shim.c).

use core::sync::atomic::{AtomicPtr, Ordering};

use kernel::bindings;
use kernel::device::{Bound, Device};
use kernel::prelude::*;

/// The bind's `struct pigra_hevc_dev *`: embeds the `v4l2_device` and
/// owns the m2m_dev, the media device and dev_mutex. Allocated by
/// `pigra_hevc_dev_alloc` (`v4l2_prepare`); `v4l2_unbind` swaps it to null
/// and drops the bind's reference (`pigra_hevc_dev_unbind`). The memory is
/// freed at the last reference: that one, or the last close of
/// `/dev/videoN`.
pub(crate) static HEVC_DEV: AtomicPtr<core::ffi::c_void> =
    AtomicPtr::new(core::ptr::null_mut());

/// Heap-allocated `struct video_device *`. After
/// `pigra_hevc_video_register_device` succeeds, the v4l2-dev core owns the
/// release lifecycle (the `vfd->release` callback frees it after final fd
/// close post-`video_unregister_device`). We only hold the pointer to call
/// `pigra_hevc_video_unregister_device` from `v4l2_unpublish`.
pub(crate) static VIDEO_DEV: AtomicPtr<core::ffi::c_void> =
    AtomicPtr::new(core::ptr::null_mut());

/// `which` selector of [`pigra_hevc_c_pool_realloc`]; must equal
/// `PIGRA_HEVC_POOL_PU` / `PIGRA_HEVC_POOL_COEFF` in `v4l2_shim.h`.
pub(crate) const PIGRA_HEVC_POOL_PU: core::ffi::c_uint = 0;
pub(crate) const PIGRA_HEVC_POOL_COEFF: core::ffi::c_uint = 1;

unsafe extern "C" {
    /// FFI: `pigra_hevc_dev_alloc` (see `v4l2_shim.h`): the bind's state
    /// with its `v4l2_device` registered against `dev`; writes it to
    /// `*out_hevc_dev` on success (0), leaves nothing allocated on an errno.
    fn pigra_hevc_dev_alloc(
        dev: *mut bindings::device,
        out_hevc_dev: *mut *mut core::ffi::c_void,
    ) -> core::ffi::c_int;

    /// FFI: `pigra_hevc_dev_unbind`: disarm the watchdog, log the bind's
    /// unbind line, drop its reference. NULL-safe; the caller must not use
    /// the state afterwards.
    fn pigra_hevc_dev_unbind(
        hevc_dev: *mut core::ffi::c_void,
        error_at_unbind: core::ffi::c_uint,
        clock_holds: core::ffi::c_uint,
    );

    /// FFI: `pigra_hevc_m2m_init`: `dma_set_mask_and_coherent(36)`, then
    /// `v4l2_m2m_init`, whose m2m_dev is kept in the bind's state.
    fn pigra_hevc_m2m_init(
        hevc_dev: *mut core::ffi::c_void,
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;

    /// FFI: `pigra_hevc_video_device_alloc`; returns NULL on OOM.
    fn pigra_hevc_video_device_alloc() -> *mut core::ffi::c_void;

    /// FFI: `pigra_hevc_video_register_device`. The node number is the C
    /// shim's `video_nr` module parameter, default 19 (hevc_d.c:33-40).
    /// `hevc_dev` supplies the v4l2_dev, dev_mutex and drvdata wiring
    /// (hevc_d.c:241-246). On failure the shim has disposed of `vfd` (kfree,
    /// or the release callback), so the caller must not free it.
    fn pigra_hevc_video_register_device(
        vfd: *mut core::ffi::c_void,
        hevc_dev: *mut core::ffi::c_void,
    ) -> core::ffi::c_int;

    /// FFI: `pigra_hevc_c_debug_level`: the C shim's `debug` module
    /// parameter (hevc_d.c:29-31), read with `READ_ONCE` (sysfs 0644).
    pub(crate) fn pigra_hevc_c_debug_level() -> core::ffi::c_int;

    /// FFI: `pigra_hevc_video_unregister_device`. After it returns, the
    /// v4l2-dev core owns `vfd` (freed after the last close) and the
    /// liveness gate is dead: no gated call into Rust is running and every
    /// later one is refused.
    fn pigra_hevc_video_unregister_device(vfd: *mut core::ffi::c_void);

    // ── Async completion helpers ──────────────────────────────────────────
    // Used by the IRQ thread (`crate::irq::HevcIrqHandler::handle_threaded`):
    // C wrappers around vb2_buffer_done, v4l2_m2m_job_finish and
    // media_request_manual_complete.

    /// `vb2_buffer_done` on a `vb2_v4l2_buffer`; `state` is one of
    /// `VB2_BUF_STATE_{DONE,ERROR}`. Safe to call from kthread context.
    pub(crate) fn pigra_hevc_c_buf_done(vb: *mut core::ffi::c_void, state: core::ffi::c_int);

    /// `v4l2_m2m_job_finish(m2m_dev, m2m_ctx)`: lets the m2m core schedule
    /// the next `device_run`. It completes no buffer; those go through
    /// `pigra_hevc_c_buf_done`, as in upstream's `phase1_done` and
    /// `phase2_done` (hevc_d_h265.c:2111, :2030).
    pub(crate) fn pigra_hevc_c_job_finish(pigra_ctx: *mut core::ffi::c_void);

    /// Grow one PU/Coeff pool slot. Mirror of upstream `hwbuf_realloc_new`
    /// (hevc_d_h265.c:71-102): frees the old buffer, allocates `new_size`,
    /// and on failure tries to re-allocate the old size; no copy (Phase 1
    /// re-runs from scratch). Writes the resulting DMA address and the size
    /// actually held to `*dma_out` / `*size_out` on every return path that
    /// had a valid slot, so a caller that gets an error still learns whether
    /// the slot holds the old allocation (recoverable: the frame errors) or
    /// nothing at all (fatal).
    ///
    /// `bufs` is the stream's C `struct pigra_hevc_stream_bufs *`
    /// (`StreamPools::bufs`).
    ///
    /// Returns 0, or a negative errno (`-ENOMEM` on alloc failure,
    /// `-EINVAL` on a null `bufs` or a bad slot/pool id).
    ///
    /// Sleeps (`dma_alloc_attrs(GFP_KERNEL)`): threaded-IRQ or process
    /// context only, never under a spinlock.
    pub(crate) fn pigra_hevc_c_pool_realloc(
        bufs: *mut core::ffi::c_void,
        slot: core::ffi::c_uint,
        which: core::ffi::c_uint,
        new_size: u64,
        dma_out: *mut u64,
        size_out: *mut u64,
    ) -> core::ffi::c_int;

    /// Allocate colmv slot `slot` of the stream pools `bufs` on its first
    /// use (mirror of `aux_q_alloc`'s `hwbuf_alloc`,
    /// hevc_d_h265.c:349-351); idempotent. `*dma_out` = the slot's DMA
    /// address, 0 on failure. Returns 0, `-ENOMEM` or `-EINVAL`. Sleeps:
    /// m2m worker (process) context only.
    pub(crate) fn pigra_hevc_c_colmv_alloc(
        bufs: *mut core::ffi::c_void,
        slot: core::ffi::c_uint,
        dma_out: *mut u64,
    ) -> core::ffi::c_int;

    /// Mirror of upstream `hwbuf_realloc_copy` (hevc_d_h265.c:105-120) on
    /// the stream's `dec_env` command buffer `slot` (attrs 0,
    /// kernel-mapped): allocate `new_size` bytes, copy, free the old buffer;
    /// allocates an empty slot outright (`dec_env_init`, :1492-1495). Keeps
    /// the old buffer on failure. `*cpu_out` / `*dma_out` = what the slot
    /// holds on return. Returns 0, `-ENOMEM` or `-EINVAL`. Sleeps: process
    /// context only.
    pub(crate) fn pigra_hevc_c_cmd_realloc(
        bufs: *mut core::ffi::c_void,
        slot: core::ffi::c_uint,
        new_size: u64,
        cpu_out: *mut *mut core::ffi::c_void,
        dma_out: *mut u64,
    ) -> core::ffi::c_int;

    /// `media_request_manual_complete(req)`; NULL-safe. Every object bound to
    /// the request must be complete before the call (mc-request.c:528).
    pub(crate) fn pigra_hevc_c_media_request_complete(req: *mut core::ffi::c_void);

    // ── Decode watchdog (see v4l2_shim.h) ────────────────────────────────

    /// Schedule the module's decode watchdog `delay_ms` from now. No-op
    /// while already pending or outside the dev_alloc..dev_unbind lifetime
    /// (C-side `pigra_hevc_watchdog_ready` gate). Sleep-free.
    pub(crate) fn pigra_hevc_c_watchdog_schedule(delay_ms: core::ffi::c_uint);

    /// Cancel a pending watchdog without waiting for a running expiry
    /// (`cancel_delayed_work`). Sleep-free. Callers hold the in-flight queue
    /// mutex the expiry takes, so the `_sync` variant would deadlock (see
    /// v4l2_shim.h); only `dev_unbind` uses it.
    pub(crate) fn pigra_hevc_c_watchdog_cancel();
    /// Monotonic nanoseconds (`ktime_get_ns`), for the job timing stamps.
    /// The kernel crate's `Instant` gives no absolute value to keep in an
    /// atomic static.
    pub(crate) fn pigra_hevc_ktime_ns() -> u64;

    /// FFI: `pigra_hevc_claim_regs` (see `v4l2_shim.c`): claims the address
    /// ranges of the decoder's registers for the bind, 0 or a negative errno.
    pub(crate) fn pigra_hevc_claim_regs(dev: *mut core::ffi::c_void) -> core::ffi::c_int;

    // ── The clock's rate (hevc_d_hw.c:317, :330, :377-396) ──────────────

    /// FFI: `pigra_hevc_firmware_max_clock_rate` (see `v4l2_shim.c`). Mirror
    /// of `get_max_clock_rate` (hevc_d_hw.c:377-396), called by probe:
    /// 0 with `*rate` set, `-EINVAL` without the firmware node,
    /// `-EPROBE_DEFER` until the firmware driver is up.
    pub(crate) fn pigra_hevc_firmware_max_clock_rate(
        rate: *mut core::ffi::c_ulong,
    ) -> core::ffi::c_int;

    /// FFI: `clk_set_min_rate` of the power-on and power-off (`power.rs`;
    /// hevc_d_hw.c:317, :330). The kernel crate's `Clk` has no
    /// `set_min_rate` binding, hence this shim.
    pub(crate) fn pigra_hevc_clk_set_min_rate(
        clk: *mut bindings::clk,
        rate_hz: core::ffi::c_ulong,
    ) -> core::ffi::c_int;
}

/// `VB2_BUF_STATE_DONE` of `enum vb2_buffer_state` (videobuf2-core.h), which
/// the kernel bindings do not cover; a `_Static_assert` in v4l2_shim.c checks
/// both values.
pub(crate) const VB2_BUF_STATE_DONE: core::ffi::c_int = 5;
/// `VB2_BUF_STATE_ERROR`.
pub(crate) const VB2_BUF_STATE_ERROR: core::ffi::c_int = 6;

/// Write a V4L2 static, into a null slot only: a write never overwrites.
/// `v4l2_prepare` reclaims a leaked slot before its first allocation
/// (`reclaim_leaked`), the driver core serialises probe per device, and a
/// second instance is refused before any static is touched (`driver.rs`
/// `INSTANCE_BOUND`), so a non-null slot is unreachable here; if one is found
/// it is logged and refused, and the caller frees `new` itself.
fn publish_slot(
    dev: &Device<Bound>,
    slot: &AtomicPtr<core::ffi::c_void>,
    new: *mut core::ffi::c_void,
    name: &str,
) -> Result {
    match slot.compare_exchange(
        core::ptr::null_mut(),
        new,
        Ordering::AcqRel,
        Ordering::Acquire,
    ) {
        Ok(_) => Ok(()),
        Err(_) => {
            dev_err!(
                dev,
                "pigra-hevc: prev stash non-null: {} (concurrent probe) - refusing\n",
                name,
            );
            Err(EBUSY)
        }
    }
}

/// A V4L2 static that is non-null when probe starts belongs to a previous
/// probe that leaked it. Each is logged and the set is reclaimed through
/// `v4l2_unpublish` then `v4l2_unbind`, the order the two objects need (the
/// video device borrows the state). It runs before this probe's `dev_alloc`,
/// which re-arms the module-wide watchdog that `dev_unbind` disarms.
fn reclaim_leaked(dev: &Device<Bound>) {
    let mut leaked = false;
    for (slot, name) in [(&VIDEO_DEV, "VIDEO_DEV"), (&HEVC_DEV, "HEVC_DEV")] {
        if !slot.load(Ordering::Acquire).is_null() {
            dev_warn!(
                dev,
                "pigra-hevc: prev stash non-null: {} (previous probe leaked) - reclaiming\n",
                name,
            );
            leaked = true;
        }
    }
    if leaked {
        v4l2_unpublish();
        v4l2_unbind(0, 0);
    }
}

/// Build the bind's state, V4L2 device and M2M backend (upstream
/// `hevc_d.c:233-271`) without a device node: userspace cannot reach the
/// driver until `v4l2_publish`. Called from `probe` after the hardware side
/// (upstream `hevc_d_hw_probe`, :227-231). On error its own partial state is
/// rolled back through the state's refcount and every V4L2 static is null.
///
/// Steps:
///   1. pigra_hevc_dev_alloc   (per-bind state + v4l2_device_register)
///   2. pigra_hevc_m2m_init    (DMA mask + v4l2_m2m_init + media_device_init)
pub(crate) fn v4l2_prepare(dev: &Device<Bound>) -> Result<()> {
    // `Device<Bound>` is repr(transparent) over `Opaque<bindings::device>`;
    // its `as_raw` is private to the kernel crate, so cast through the repr.
    let dev_raw: *mut bindings::device = dev as *const Device<Bound> as *mut bindings::device;

    reclaim_leaked(dev);

    // Step 1: pigra_hevc_dev_alloc (kzalloc + v4l2_device_register).
    let mut hevc_dev: *mut core::ffi::c_void = core::ptr::null_mut();
    // SAFETY: `dev_raw` is the Bound device handed in by platform core;
    // the shim writes through `out_hevc_dev` only on success.
    let rc = unsafe { pigra_hevc_dev_alloc(dev_raw, &mut hevc_dev) };
    if rc != 0 || hevc_dev.is_null() {
        dev_err!(dev, "pigra-hevc: pigra_hevc_dev_alloc failed ({})\n", rc);
        return Err(Error::from_errno(if rc < 0 { rc } else { -1 }));
    }
    if let Err(e) = publish_slot(dev, &HEVC_DEV, hevc_dev, "HEVC_DEV") {
        // SAFETY: step 1's own state, never published; its only reference
        // is the one this put drops.
        unsafe { pigra_hevc_dev_unbind(hevc_dev, 0, 0) };
        return Err(e);
    }

    // Step 2: pigra_hevc_m2m_init (DMA mask + v4l2_m2m_init).
    // SAFETY: hevc_dev from step 1; dev_raw from platform core.
    let rc = unsafe { pigra_hevc_m2m_init(hevc_dev, dev_raw) };
    if rc != 0 {
        dev_err!(dev, "pigra-hevc: pigra_hevc_m2m_init failed ({})\n", rc);
        v4l2_unbind(0, 0);
        // m2m_init logs its own errno via v4l2_err; a non-negative rc maps
        // to -1 (EPERM).
        return Err(Error::from_errno(if rc < 0 { rc } else { -1 }));
    }
    Ok(())
}

/// Allocate and register the video device and the media controller (upstream
/// `hevc_d.c:273-294`). This makes `/dev/video<N>` reachable, so `probe`
/// calls it last, after every module static is published. On error no device
/// node is left, the liveness gate is dead and `VIDEO_DEV` is null; the
/// objects `v4l2_prepare` built are the caller's to undo
/// (`driver::unbind_teardown`, then `v4l2_unbind`).
///
/// Steps:
///   3. pigra_hevc_video_device_alloc
///   4. pigra_hevc_video_register_device(VFL_TYPE_VIDEO, video_nr param)
pub(crate) fn v4l2_publish(dev: &Device<Bound>) -> Result<()> {
    let hevc_dev = HEVC_DEV.load(Ordering::Acquire);
    if hevc_dev.is_null() {
        dev_err!(dev, "pigra-hevc: v4l2_publish before v4l2_prepare\n");
        return Err(EINVAL);
    }

    // Step 3: video_device_alloc.
    // SAFETY: pure heap allocator + field init; NULL = OOM.
    let vfd = unsafe { pigra_hevc_video_device_alloc() };
    if vfd.is_null() {
        dev_err!(dev, "pigra-hevc: video_device_alloc failed (OOM)\n");
        return Err(ENOMEM);
    }

    // Step 4: video_register_device.
    // SAFETY: vfd from alloc; hevc_dev from step 1 (carries v4l2_dev +
    // dev_mutex). The shim registers at its `video_nr` parameter (default
    // 19) and logs the node it took. On failure the shim has disposed of vfd.
    let rc = unsafe { pigra_hevc_video_register_device(vfd, hevc_dev) };
    if rc != 0 {
        dev_err!(dev, "pigra-hevc: video_register_device failed ({})\n", rc);
        return Err(Error::from_errno(rc));
    }

    // Success: stash vfd for unregister path.
    if let Err(e) = publish_slot(dev, &VIDEO_DEV, vfd, "VIDEO_DEV") {
        // SAFETY: this call's own registered vfd, never published; the
        // release callback frees it.
        unsafe { pigra_hevc_video_unregister_device(vfd) };
        return Err(e);
    }
    dev_info!(
        dev,
        "pigra-hevc: V4L2 video_device registered (M2M + 36-bit DMA)\n"
    );
    Ok(())
}

/// Remove's first step: media controller and `/dev/video<N>` down, then the
/// liveness gate's kill. On return no gated call into the Rust statics is
/// running and every later one is refused, so the caller may drain and
/// withdraw them. Idempotent and NULL-safe (the slot is swapped to null).
pub(crate) fn v4l2_unpublish() {
    let vfd = VIDEO_DEV.swap(core::ptr::null_mut(), Ordering::AcqRel);
    if !vfd.is_null() {
        // SAFETY: vfd was returned by video_device_alloc and registered. The
        // v4l2-dev core frees it via the release callback once all open fds
        // are closed; the pointer must not be touched after this call.
        unsafe { pigra_hevc_video_unregister_device(vfd) };
    }
}

/// Remove's last step, and every probe rollback once the state exists:
/// watchdog disarmed, the bind's unbind line logged with the caller's counts,
/// the bind's reference on its state dropped. The state is freed at its last
/// reference: here, or at the last close of a `/dev/video<N>` fd. Idempotent
/// and NULL-safe.
pub(crate) fn v4l2_unbind(error_at_unbind: u32, clock_holds: u32) {
    let hd = HEVC_DEV.swap(core::ptr::null_mut(), Ordering::AcqRel);
    if !hd.is_null() {
        // SAFETY: hd is the state `v4l2_prepare` published, whose bind
        // reference this static carried; swapped out, nothing here uses it
        // again.
        unsafe { pigra_hevc_dev_unbind(hd, error_at_unbind, clock_holds) };
    }
}
