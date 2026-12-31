// SPDX-License-Identifier: GPL-2.0

//! `PigraHevcDriver`: the `platform::Driver` of the BCM2712 Argon HEVC decoder,
//! upstream's `hevc_d_probe` / `hevc_d_remove` (hevc_d.c:212-328). Probe runs
//! `hevc_d_hw_probe`'s steps in its order (hevc_d_hw.c:411-472: banks, clock,
//! the firmware's maximum rate, power-on, version, IRQ), then the V4L2 side
//! and runtime PM, `/dev/video<N>` last; remove is [`unbind_teardown`] followed by
//! the field drops (IRQ, then the statics).

use core::sync::atomic::{AtomicBool, AtomicPtr, Ordering};

use kernel::c_str;
use kernel::clk::Clk;
use kernel::device::{Bound, Core};
use kernel::of;
use kernel::platform;
use kernel::prelude::*;
use kernel::sizes::SZ_64K;
use kernel::sync::Arc;
use kernel::sync::aref::ARef;
use kernel::types::ScopeGuard;

use crate::bank::{HevcDevres, IntcDevres};
use crate::mirror::error::HevcError;
use crate::irq::HevcIrqHandler;
use crate::submit::{HEVC_CLK, HEVC_DEVRES, INTC_DEVRES, IN_FLIGHT_QUEUE};

/// The `platform::Driver` (the type `module_platform_driver!` names). The
/// bound state is a type of its own, [`PigraHevcData`], because it borrows the
/// device for the binding lifetime (the IRQ registration,
/// rust/kernel/irq/request.rs:377).
pub(crate) struct PigraHevcDriver;

/// The driver's bound state (`platform::Driver::Data<'bound>`,
/// rust/kernel/platform.rs:218), dropped at unbind.
#[pin_data(PinnedDrop)]
pub(crate) struct PigraHevcData<'bound> {
    /// The IRQ registration. The order of the fields matters: this one drops
    /// first, and its drop is `free_irq` (rust/kernel/irq/request.rs:446-458),
    /// which waits for every running handler. The fields drop after
    /// `PinnedDrop::drop` has returned, so [`unbind_teardown`] runs while the
    /// IRQ is still registered. Upstream's remove has the same order: V4L2
    /// first, `hevc_d_hw_remove` last (hevc_d.c:314-328), and the devm IRQ is
    /// freed after it. The registration borrows the device for `'bound`; the
    /// `KBox` makes this field its only owner.
    _hevc_irq: Pin<KBox<kernel::irq::ThreadedRegistration<'bound, HevcIrqHandler<'bound>>>>,
    /// Owner of the four statics `stash` published. It is declared right after
    /// `_hevc_irq`, so the statics are freed only once `free_irq` has returned
    /// and no handler can read them. Upstream gets this order from devres: the
    /// IRQ (hevc_d_hw.c:453) is released before the earlier allocations its
    /// handler reads (hevc_d.c:218, hevc_d_hw.c:419-423).
    _statics: PublishedStatics,
    /// The INTC bank; the IRQ handler holds its own reference.
    _intc: Arc<IntcDevres>,
    _pdev: ARef<platform::Device>,
}

/// Drop-order token for the statics `probe` published (see the
/// `_statics` field). Zero-sized; its only job is to run `release_statics`
/// at a fixed point of the field drop sequence, and then to return the
/// single-instance claim (`INSTANCE_BOUND`) once every module static is null
/// again: the V4L2 ones (`PinnedDrop`) and the submit ones (here).
struct PublishedStatics;

impl Drop for PublishedStatics {
    fn drop(&mut self) {
        release_statics();
        release_instance();
    }
}

/// The single-instance claim. Every piece of state `probe` writes outside its
/// own locals is module-wide: the four submit statics (`stash`), the two V4L2
/// statics (`v4l2.rs` `publish_slot`, and `reclaim_leaked`, which tears down
/// whatever it finds) and the C shim's file statics: the watchdog
/// (`pigra_hevc_dev_alloc` re-inits it, `pigra_hevc_dev_unbind` disarms it)
/// and the liveness gate's live bind (v4l2_shim.c). A second concurrent
/// instance would free the first one's live objects. Upstream keeps all of it
/// in a per-device `devm_kzalloc` (hevc_d.c:218).
///
/// Invariant: at most one probing or bound instance exists between a
/// successful claim and its release, so every module static has one writer.
/// The SoC has one matching node (`hevc_dec: codec@800000`,
/// bcm2712-ds.dtsi:364-365), and the driver core serialises one device's probe
/// against its own remove under `device_lock` (`__device_driver_lock`,
/// drivers/base/dd.c:1299 attach, :1377 release). That lock is per device, so
/// it does not cover a second node (an overlay): the claim turns that into a
/// logged `EBUSY` before any shared state is touched.
static INSTANCE_BOUND: AtomicBool = AtomicBool::new(false);

/// Return the single-instance claim. Callers: probe's `instance_guard`
/// (every failure exit, after all other locals and guards have unwound)
/// and `PublishedStatics::drop` (remove, after `release_statics`).
fn release_instance() {
    INSTANCE_BOUND.store(false, Ordering::Release);
}

kernel::of_device_table!(
    OF_TABLE,
    <PigraHevcDriver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c_str!("brcm,bcm2712-hevc-dec")), ())]
);

/// Fault injection for testing probe's unwind: a non-zero value makes probe
/// fail with `HEVC_PROBE_INJECT_ERRNO` right after the `HEVC_PROBE_STEP_*` of
/// that number. `0` is off, the only value for a normal build. After an
/// injected failure every static probe writes is null: the next normal probe
/// logs no `prev stash non-null` line and the decoder works.
const HEVC_PROBE_INJECT_FAIL_AT: u32 = 0;
/// Both banks mapped, decoder powered on, `power_guard` armed (unwind: power
/// off + `clk_put`).
const HEVC_PROBE_STEP_POWERED_ON: u32 = 1;
/// Version checked (hevc_d_hw.c:444).
const HEVC_PROBE_STEP_HW_SET_UP: u32 = 2;
/// IRQ registered (unwind adds `free_irq`).
const HEVC_PROBE_STEP_IRQ_REGISTERED: u32 = 3;
/// Queue + both Devres stash boxes allocated, not yet published.
const HEVC_PROBE_STEP_STASH_ALLOCATED: u32 = 4;
/// `v4l2_device`, the C bind state and m2m live, no `/dev/video<N>` yet
/// (`v4l2_guard` armed).
const HEVC_PROBE_STEP_V4L2_PREPARED: u32 = 5;
/// The four submit statics published (`statics_guard` armed): the first
/// failure whose unwind nulls a written static.
const HEVC_PROBE_STEP_STATICS_PUBLISHED: u32 = 6;
/// Runtime PM owns the power (`teardown_guard` armed: its unwind disables
/// runtime PM and powers off).
const HEVC_PROBE_STEP_RUNTIME_PM_ENABLED: u32 = 7;
/// `/dev/video<N>` registered (`teardown_guard` armed): the widest unwind.
const HEVC_PROBE_STEP_VIDEO_REGISTERED: u32 = 8;
/// Injected errno. Probe never returns it on its own, and it is not
/// ENODEV/ENXIO, which the driver core logs only at debug level
/// (drivers/base/dd.c:638-642); any other value is logged as a failed probe
/// (dd.c:643-646).
const HEVC_PROBE_INJECT_ERRNO: Error = ENOTBLK;

/// Fail probe at `step` when it is the injected one (see
/// `HEVC_PROBE_INJECT_FAIL_AT`).
fn probe_inject(dev: &kernel::device::Device, step: u32) -> Result {
    if HEVC_PROBE_INJECT_FAIL_AT == step {
        dev_err!(dev, "pigra-hevc: probe failure injected at step {}\n", step);
        return Err(HEVC_PROBE_INJECT_ERRNO);
    }
    Ok(())
}

/// Publish a probe-owned box into a module static.
///
/// Invariant: every static `stash` writes is null when it runs, because
/// `release_statics` nulls them at every unbind and failed probe. A non-null
/// `prev` means a previous probe leaked; it is logged and reclaimed.
fn stash<T>(dev: &kernel::device::Device, slot: &AtomicPtr<T>, boxed: KBox<T>, name: &str) {
    let prev = slot.swap(KBox::into_raw(boxed), Ordering::AcqRel);
    if !prev.is_null() {
        dev_warn!(
            dev,
            "pigra-hevc: prev stash non-null: {} (previous probe leaked) - reclaiming\n",
            name,
        );
        // SAFETY: `stash` is the only writer of a non-null value into these
        // statics, always via `KBox::into_raw`, and nothing else holds `prev`
        // once it has been swapped out.
        drop(unsafe { KBox::from_raw(prev) });
    }
}

impl platform::Driver for PigraHevcDriver {
    type IdInfo = ();
    type Data<'bound> = PigraHevcData<'bound>;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pin_init::pin_init_scope(move || {
            let dev = pdev.as_ref();
            // The IRQ handler's device: `Core<'_>` derefs to `Bound`
            // (rust/kernel/device.rs:682-685), keeping the `'bound` borrow.
            let bound_dev: &'bound kernel::device::Device<Bound> = dev;

            // Claim the single instance first, before the clock, the MMIO and
            // every module static (see `INSTANCE_BOUND`).
            if INSTANCE_BOUND
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .is_err()
            {
                dev_err!(
                    dev,
                    "pigra-hevc: second instance refused - module statics are single-instance (one brcm,bcm2712-hevc-dec node expected)\n"
                );
                return Err(EBUSY);
            }
            // Declared first, so it drops last on every `?` exit: the claim is
            // returned only after every guard and local below has unwound.
            let instance_guard = ScopeGuard::new(release_instance);

            // The IRQ event cursors start every bind at 0, as upstream's
            // per-bind claim queues do
            // (`ictl_init`, hevc_d_hw.c:416-417, first thing in
            // `hevc_d_hw_probe`). No handler can move them here: the
            // previous bind's IRQ was freed before its statics, and this
            // bind's is registered below.
            crate::irq::reset_irq_cursors();

            // The two register banks (hevc_d_hw.c:419-425): "intc" is `reg`
            // index 1 (0x1000 bytes), "hevc" index 0 (bcm2712-ds.dtsi). The
            // shim claims their address ranges. `iomap_exclusive_sized` cannot:
            // it requests a child of the device's own resource
            // (rust/kernel/io/resource.rs), which a device tree device has
            // outside `iomem_resource`, and releases it from `iomem_resource`.
            // The claim would not be in /proc/iomem and would outlast the bind.
            // The cast is `v4l2_prepare`'s: `Device` is repr(transparent) over
            // `struct device`, and its `as_raw` is private.
            let dev_raw: *mut core::ffi::c_void =
                core::ptr::from_ref(bound_dev).cast_mut().cast();
            // SAFETY: the platform device being probed.
            kernel::error::to_result(unsafe { crate::v4l2::pigra_hevc_claim_regs(dev_raw) })?;
            let intc_request = pdev.io_request_by_index(1).ok_or(ENODEV)?;
            let intc: Arc<IntcDevres> = Arc::new(
                intc_request
                    .iomap_sized::<{ crate::bank::INTC_MEM_SIZE }>()?
                    .into_devres()?,
                GFP_KERNEL,
            )?;
            let request = pdev.io_request_by_index(0).ok_or(ENODEV)?;
            let hevc: Arc<HevcDevres> =
                Arc::new(request.iomap_sized::<SZ_64K>()?.into_devres()?, GFP_KERNEL)?;

            // The first and only clock (`devm_clk_get(dev, NULL)`, :427), then
            // the firmware's maximum rate, which the power-on needs (:431):
            // -EINVAL without the firmware node, -EPROBE_DEFER until the
            // firmware driver is up.
            let clk = Clk::get(dev, None)?;
            let mut max_clock_rate: core::ffi::c_ulong = 0;
            // SAFETY: `max_clock_rate` is a live local the call writes once.
            kernel::error::to_result(unsafe {
                crate::v4l2::pigra_hevc_firmware_max_clock_rate(&mut max_clock_rate)
            })?;
            let hevc_clk: KBox<crate::submit::HevcClk> = KBox::new(
                crate::submit::HevcClk {
                    clk,
                    max_clock_rate,
                },
                GFP_KERNEL,
            )?;

            // Power on by hand (:435-442), before any other register access:
            // reading an unclocked decoder may raise an SError. Every failure
            // from here on powers off again (`fail_power_off`, :469-471);
            // `Clk`'s own drop only puts the handle. The guard owns the clock
            // until it is published below.
            crate::power::hw_power_on(&hevc_clk, &intc)?;
            let power_guard = ScopeGuard::new_with_data(
                hevc_clk,
                |hevc_clk: KBox<crate::submit::HevcClk>| crate::power::hw_power_off(&hevc_clk),
            );
            probe_inject(dev, HEVC_PROBE_STEP_POWERED_ON)?;

            // The version check (:444-446), powered.
            let version = {
                let access = hevc.access(dev)?;
                crate::mirror::probe::check_version(&crate::mmio_adapter::KernelBank::new(
                    &*access,
                ))
            };
            match version {
                Ok(info) => dev_info!(
                    dev,
                    "pigra-hevc: hw_setup OK (version {:#x}, ACTIVE1/ACTIVE2 IRQs enabled, firmware max clock {} Hz)\n",
                    info.version,
                    max_clock_rate,
                ),
                Err(HevcError::UnexpectedHardwareVersion { found, .. }) => {
                    dev_err!(dev, "Unexpected version {:#x} only 0x202 supported\n", found);
                    return Err(ENODEV);
                }
            }
            probe_inject(dev, HEVC_PROBE_STEP_HW_SET_UP)?;

            // The IRQ handler (DT interrupt 0, GIC SPI 98, level high):
            // hevc_d_hw.c:448-460, before any V4L2 registration.
            let irq_req = pdev.irq_by_index(0)?;
            // A clone of its own: `try_pin_init!` moves what it names.
            let intc_for_handler = intc.clone();
            let handler_init = try_pin_init!(HevcIrqHandler {
                dev: bound_dev,
                intc: intc_for_handler,
            });
            let hevc_irq: Pin<KBox<kernel::irq::ThreadedRegistration<'bound, HevcIrqHandler<'bound>>>> =
                KBox::pin_init(
                    // SAFETY: the `ThreadedRegistration::new` contract is
                    // "never `mem::forget`" (rust/kernel/irq/request.rs:
                    // 392-395). `hevc_irq` is this registration's only owner
                    // (a `KBox`, by type) and is dropped, never forgotten: by a
                    // `?` unwind or `statics_guard` on a probe failure (its
                    // `dismiss` hands the value back, rust/kernel/types.rs:
                    // 239-243), else by the `_hevc_irq` field at unbind.
                    unsafe {
                        kernel::irq::ThreadedRegistration::new(
                            irq_req,
                            // Upstream's flags 0 (hevc_d_hw.c:453-456): the line is
                            // not shared; `TRIGGER_NONE` is the 0 value
                            // (rust/kernel/irq/flags.rs:31).
                            kernel::irq::Flags::TRIGGER_NONE,
                            c_str!("pigra_hevc"),
                            handler_init,
                        )
                    },
                    GFP_KERNEL,
                )?;
            dev_verbose!(
                dev,
                "pigra-hevc: INTC mapped + IRQ handler registered (DT irq index 0, GIC SPI 98)\n"
            );
            probe_inject(dev, HEVC_PROBE_STEP_IRQ_REGISTERED)?;

            // The unwind is the drop order plus one guard. Every module static
            // probe writes (`IN_FLIGHT_QUEUE`, `HEVC_DEVRES`, `INTC_DEVRES`,
            // `HEVC_CLK`) is published by `stash` just before the video device
            // is registered. Until then the boxes below are plain locals that a
            // `?` drops. After `stash`, `statics_guard` owns them: a probe that
            // returns `Err` leaves every static null and releases each resource
            // once. On success the driver's data owns every release.
            // Nothing fallible follows this closure: `set_drvdata` allocates the
            // driver box before it runs the initializer (rust/kernel/device.rs:207
            // `KBox::pin_init`; `pin_init_scope` calls this closure from inside
            // `__pinned_init`, rust/pin-init/src/lib.rs:1308-1310), and the
            // `try_pin_init!` below only moves values.
            //
            // The clones of the two banks are for the m2m worker, which calls
            // `pigra_hevc_device_run` without a `Device<Bound>`. The queue lock
            // is heap-pinned because a kernel lock must not move. It is a mutex:
            // every taker may sleep, and executors hold it across sleeps
            // (submit.rs `IN_FLIGHT_QUEUE`). Its capacity is the most jobs it
            // can hold (pipeline.rs «Invariants»), so a push never allocates.
            let queue_pinned: Pin<KBox<crate::submit::InFlightQueue>> = KBox::pin_init(
                kernel::sync::new_mutex!(
                    kernel::alloc::KVec::with_capacity(
                        crate::mirror::pipeline::MAX_DEPTH + 1,
                        GFP_KERNEL
                    )?,
                    "pigra_hevc_in_flight_queue"
                ),
                GFP_KERNEL,
            )?;
            // SAFETY: the Mutex is heap-pinned by `KBox::pin_init`; the address
            // is stable. The wrapped Mutex is not moved out; `stash` keeps
            // the raw pointer to the same heap allocation; `release_statics`
            // reconstructs the box with `KBox::from_raw`.
            let queue_box: KBox<crate::submit::InFlightQueue> =
                unsafe { Pin::into_inner_unchecked(queue_pinned) };
            let hevc_for_static: KBox<Arc<HevcDevres>> =
                KBox::new(Arc::clone(&hevc), GFP_KERNEL)?;
            let intc_for_static: KBox<Arc<IntcDevres>> =
                KBox::new(Arc::clone(&intc), GFP_KERNEL)?;
            probe_inject(dev, HEVC_PROBE_STEP_STASH_ALLOCATED)?;

            // The decode buffers are per stream. start_streaming(OUTPUT) in
            // v4l2_shim.c allocates the PU, coefficient and colmv pools
            // (hevc_d_h265_start, hevc_d_h265.c:2332-2382) and the Phase 1
            // command buffers, one per `dec_env` (`dec_env_init`, :1473-1503),
            // which grow on demand (`cmds_check_space`, :266-291).
            // `submit::StreamPools` holds them.
            dev_verbose!(dev, "pigra-hevc: decode pools deferred to STREAMON\n");

            // Upstream's order: V4L2 comes after `hevc_d_hw_probe` and the video
            // device is registered last (hevc_d.c:227-231 hw probe, :233-271
            // v4l2_device/m2m/media init, :273 video_register_device, :282-294
            // media controller). `v4l2_prepare` is :233-271 and undoes itself on
            // error. There is no device node yet, so userspace cannot reach the
            // driver.
            //
            // The in-tree `rpi_hevc_dec` binds the same DT compatible: it has to
            // be blacklisted for this driver to bind.
            crate::v4l2::v4l2_prepare(dev)?;
            // Every later failure undoes the V4L2 objects (the err_* ladder,
            // hevc_d.c:298-309) by dropping the bind's reference on its state.
            // The call is idempotent (the slot is swapped to null): the teardown
            // guard below ends with it too and leaves this one a no-op.
            let v4l2_guard = ScopeGuard::new(|| crate::v4l2::v4l2_unbind(0, 0));
            probe_inject(dev, HEVC_PROBE_STEP_V4L2_PREPARED)?;

            // Publish. The queue goes before HEVC_DEVRES, so device_run never
            // sees a live bank without a queue; HEVC_CLK goes last, so a
            // published clock implies the rest.
            //
            // Invariant: every static the V4L2 ops (open, ioctl, STREAMON,
            // device_run) and the IRQ thread read is published here, before
            // `v4l2_publish` creates `/dev/video<N>`. If a later step fails,
            // `statics_guard` nulls and reclaims the four statics.
            stash(dev, &IN_FLIGHT_QUEUE, queue_box, "IN_FLIGHT_QUEUE");
            stash(dev, &HEVC_DEVRES, hevc_for_static, "HEVC_DEVRES");
            stash(dev, &INTC_DEVRES, intc_for_static, "INTC_DEVRES");
            stash(dev, &HEVC_CLK, power_guard.dismiss(), "HEVC_CLK");
            // The guard owns the IRQ registration: on failure it drops it first
            // (`free_irq` waits out every running handler, hard and threaded)
            // and only then frees the statics the threaded handler reads. The
            // `_hevc_irq` / `_statics` fields keep the same order on remove.
            let statics_guard = ScopeGuard::new_with_data(hevc_irq, |irq| {
                drop(irq);
                release_statics();
            });
            // The power is still probe's until runtime PM has taken it over:
            // `fail_power_off` again, now through the published clock.
            let power_guard = ScopeGuard::new(|| {
                // SAFETY: published above; `statics_guard`, declared before
                // this guard, frees it after.
                if let Some(hevc_clk) = unsafe { HEVC_CLK.load(Ordering::Acquire).as_ref() } {
                    crate::power::hw_power_off(hevc_clk);
                }
            });
            probe_inject(dev, HEVC_PROBE_STEP_STATICS_PUBLISHED)?;
            // Runtime PM (hevc_d_hw.c:462-465). Upstream enables it right
            // after the IRQ, with drvdata already set; its callbacks need the
            // statics, so here it follows their publication.
            crate::power::start(dev)?;
            power_guard.dismiss();

            // On failure `/dev/video<N>` must be gone, and every fd that reached
            // it done with the statics, before `statics_guard` withdraws them.
            // That is remove's own sequence, `unbind_teardown`. It is armed
            // before `v4l2_publish`: the node may have existed, and been opened,
            // inside a publish that then failed. Declared last, it runs first.
            let teardown_guard = ScopeGuard::new(unbind_teardown);
            probe_inject(dev, HEVC_PROBE_STEP_RUNTIME_PM_ENABLED)?;
            // Video device and media controller, the last fallible step
            // (hevc_d.c:273-294). On error it has already taken its node down
            // and killed the gate; the guards then run in reverse order of
            // declaration: teardown, statics, the V4L2 objects.
            crate::v4l2::v4l2_publish(dev)?;
            probe_inject(dev, HEVC_PROBE_STEP_VIDEO_REGISTERED)?;

            // Nothing fallible follows: the driver's data owns every release
            // from here on.
            teardown_guard.dismiss();
            let hevc_irq = statics_guard.dismiss();
            v4l2_guard.dismiss();
            // The claim now belongs to the `_statics` field.
            instance_guard.dismiss();

            Ok(try_pin_init!(PigraHevcData {
                _hevc_irq: hevc_irq,
                _statics: PublishedStatics,
                _intc: intc,
                _pdev: pdev.into(),
            }))
        })
    }
}

#[pinned_drop]
impl PinnedDrop for PigraHevcData<'_> {
    fn drop(self: Pin<&mut Self>) {
        // Upstream's remove order (hevc_d.c:314-327): the V4L2 side goes
        // first, the hardware side last. The statics are freed after this
        // returns, by the field drops: `_hevc_irq` (`free_irq`) first, then
        // `_statics`.
        unbind_teardown();
    }
}

/// Bound of the unbind's in-flight drain, the STREAMOFF drain's
/// (`submit::STOP_DRAIN_MAX_ITERS`). It is longer than the watchdog budget:
/// the watchdog completes a wedged queue with ERROR within
/// `HEVC_WATCHDOG_TIMEOUT_MS` of the Argon's last trigger, and the drain has to
/// outlive that before it completes leftovers itself.
const UNBIND_DRAIN_MAX_ITERS: u32 = crate::submit::STOP_DRAIN_MAX_ITERS;

/// Remove's sequence, shared by `PinnedDrop` and probe's `teardown_guard` (a
/// failure once `/dev/video<N>` may have existed). An fd of this bind may stay
/// open through all of it and close after the next probe: everything it still
/// reaches is its bind's refcounted C state (v4l2_shim.c
/// `struct pigra_hevc_dev`); the module statics are behind the liveness gate
/// that step 1 kills.
///
/// 1. `v4l2_unpublish`: media controller and `/dev/video<N>` down (no new
///    fd, ioctl or open), then `pigra_hevc_live_kill`. It waits for every
///    gated call still running (`device_run`'s arm, STREAMON's
///    `rs_h265_start`, STREAMOFF's `rs_h265_stop`; each is bounded) and
///    refuses every later one: the shim completes a refused frame with ERROR
///    (`refused_after_unbind`), a refused STREAMOFF takes
///    `pigra_hevc_rs_h265_stop_unbound`.
/// 2. Drain: nothing can push any more. The IRQ thread completes what the
///    Argon finishes; the watchdog, still armed, re-initialises the Argon
///    under a wedged head and completes the queue with ERROR. Bounded by
///    `UNBIND_DRAIN_MAX_ITERS`.
/// 3. Leftovers (deviation DEV-72): under the queue mutex every job is
///    completed with ERROR (`submit::complete_job_error`, counted as
///    `error_at_unbind`). A job dropped without a completion would leave its
///    holder in `vb2_wait_for_all_buffers` or `cancel_job` for ever. Nothing
///    stops the Argon first: it has no reset line and its clock is critical
///    (`submit::HEVC_CLK`), so a job the watchdog did not judge dead may still
///    write to a returned buffer, above all to the CAPTURE buffer of its
///    Phase 2. This step is reached only if the watchdog did not empty the
///    queue within the drain.
/// 4. `power::stop` (`hevc_d_hw_remove`, hevc_d_hw.c:474-479): runtime PM
///    disabled, the references of streams still open dropped, power off,
///    unless a job of step 3 or a watchdog expiry leaves the decoder not
///    proven idle. The queue is empty, so a late watchdog expiry touches
///    neither the power nor a register.
/// 5. `v4l2_unbind`: the watchdog disarmed (`cancel_delayed_work_sync`). It is
///    module-wide, so this belongs here and not to the state's last release,
///    which may come after the next probe. Then the `bind#N unbound:` line,
///    and the bind's reference is dropped.
pub(crate) fn unbind_teardown() {
    crate::v4l2::v4l2_unpublish();
    let error_at_unbind = drain_in_flight();
    let streams = crate::power::stop(error_at_unbind != 0);
    crate::v4l2::v4l2_unbind(error_at_unbind, streams);
}

/// Steps 2 and 3 of [`unbind_teardown`]: returns the jobs completed ERROR.
fn drain_in_flight() -> u32 {
    let queue_raw = IN_FLIGHT_QUEUE.load(Ordering::Acquire);
    if queue_raw.is_null() {
        return 0;
    }
    // SAFETY: the lifetime rules on `submit::HEVC_DEVRES`: teardown is the
    // unique reclaimer and `release_statics` runs after it.
    let queue: &crate::submit::InFlightQueue = unsafe { &*queue_raw };
    for _ in 0..UNBIND_DRAIN_MAX_ITERS {
        {
            let guard = queue.lock();
            if guard.is_empty() {
                return 0;
            }
        }
        kernel::time::delay::fsleep(kernel::time::Delta::from_millis(
            crate::submit::DRAIN_POLL_MS,
        ));
    }
    // The IRQ thread and the watchdog run each operation under this mutex and
    // reach jobs only through it, so nothing below can free a job either of
    // them is still using.
    let mut guard = queue.lock();
    if guard.is_empty() {
        return 0;
    }
    pr_err!(
        "pigra_hevc: unbind: {} in-flight job(s) left after {} ms; the Argon cannot be stopped (critical clock, no reset line), completing them with ERROR\n",
        guard.len(),
        i64::from(UNBIND_DRAIN_MAX_ITERS) * crate::submit::DRAIN_POLL_MS,
    );
    let mut completed = 0u32;
    while !guard.is_empty() {
        // `KVec::remove` (rust/kernel/alloc/kvec.rs:491) returns
        // `Result<T, RemoveError>` and can only fail on an out-of-range
        // index, which `!is_empty()` excludes. Break instead of trusting
        // that: a failure that did not shrink the queue would spin the
        // unbind forever.
        match guard.remove(0) {
            Ok(job) => {
                // SAFETY: popped under the queue mutex, so this context owns
                // the job and its C handles are live (its ctx waits in
                // stop_streaming for the stream's jobs). The helpers may
                // sleep: only the queue mutex is held.
                unsafe { crate::submit::complete_job_error(&job) };
                completed += 1;
            }
            Err(_) => {
                pr_err!(
                    "pigra_hevc: in-flight queue remove(0) failed with {} entr(ies) left - leaking them\n",
                    guard.len(),
                );
                break;
            }
        }
    }
    completed
}

/// Withdraw and free the four statics `probe` published with `stash`.
/// Callers: `PublishedStatics::drop` (the `_statics` field, after
/// `_hevc_irq`) and probe's `statics_guard` (a failure after publication,
/// after dropping the IRQ registration). Precondition: no IRQ handler can
/// run. Each slot is swapped to null before its box is rebuilt, so a second
/// call is a no-op.
fn release_statics() {
    let raw_queue = crate::submit::IN_FLIGHT_QUEUE
        .swap(core::ptr::null_mut(), core::sync::atomic::Ordering::AcqRel);
    if !raw_queue.is_null() {
        // SAFETY: stashed by probe via `KBox::into_raw`.
        drop(unsafe { KBox::from_raw(raw_queue) });
    }

    // Its consumers are done: `power::stop` has waited out the runtime PM
    // callbacks, or runtime PM was never enabled.
    let raw_clk = HEVC_CLK.swap(core::ptr::null_mut(), Ordering::AcqRel);
    if !raw_clk.is_null() {
        // SAFETY: stashed by probe via `KBox::into_raw`.
        drop(unsafe { KBox::from_raw(raw_clk) });
    }

    // The decode buffers belong to their stream (`submit::StreamPools`, from
    // `pigra_hevc_rs_h265_start` to `_stop`), never to a static. A stream still
    // open at the unbind keeps them past this point and frees them at its own
    // STREAMOFF (`pigra_hevc_rs_h265_stop_unbound`, which touches no static);
    // `unbind_teardown` has returned its power reference. A stream whose
    // STREAMOFF drain timed out stays leaked: its buffers may still be DMA
    // targets (deviation DEV-82).

    let raw_intc = INTC_DEVRES.swap(core::ptr::null_mut(), Ordering::AcqRel);
    if !raw_intc.is_null() {
        drop(unsafe { KBox::from_raw(raw_intc) });
    }

    let raw_hevc = HEVC_DEVRES.swap(core::ptr::null_mut(), Ordering::AcqRel);
    if !raw_hevc.is_null() {
        drop(unsafe { KBox::from_raw(raw_hevc) });
    }
}
