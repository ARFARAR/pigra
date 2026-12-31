// SPDX-License-Identifier: GPL-2.0

//! Power of the decoder: `hevc_d_hw_power_on` / `_off` and the runtime PM
//! around them (7.4 `hevc_d_hw.c:311-375`, `:462-479`; `hevc_d.c:330-344`).
//!
//! The device's runtime PM usage count owns the power. No register of the
//! decoder is touched without a reference, and a reference is dropped only
//! when the decoder is known to be done. [`PowerRefs`] decides who holds one
//! and when it goes; this file keeps that word in [`HEVC_POWER`] and makes
//! the calls. Runtime PM itself is reached through `pm_shim.c`.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use kernel::device::Device;
use kernel::prelude::*;
use kernel::sync::Arc;

use crate::bank::IntcDevres;
use crate::mirror::power::{NoStreamRef, PowerRefs, RefChange};
use crate::mmio_adapter::KernelBank;
use crate::submit::{HevcClk, HEVC_CLK, INTC_DEVRES};

unsafe extern "C" {
    /// `pm_runtime_set_active` + `pm_runtime_enable`, with the callbacks
    /// below installed. 0 or a negative errno.
    fn pigra_hevc_pm_start(dev: *mut c_void) -> core::ffi::c_int;
    /// `pm_runtime_resume_and_get`: 0, or a negative errno and no reference.
    fn pigra_hevc_pm_get(dev: *mut c_void) -> core::ffi::c_int;
    /// `pm_runtime_get_noresume`.
    fn pigra_hevc_pm_get_noresume(dev: *mut c_void);
    /// `pm_runtime_put`.
    fn pigra_hevc_pm_put(dev: *mut c_void);
    /// `pm_runtime_disable`, then drops `refs` references. Non-zero if the
    /// device is still powered.
    fn pigra_hevc_pm_stop(
        dev: *mut c_void,
        refs: core::ffi::c_uint,
    ) -> core::ffi::c_int;
    /// `pm_runtime_set_suspended`.
    fn pigra_hevc_pm_set_suspended(dev: *mut c_void);
}

/// The bind's [`PowerRefs`]. Streams start and stop inside the liveness gate;
/// a timeout and a completion happen under the in-flight queue mutex; the
/// unbind takes the word ([`stop`]) once neither can happen any more. 0
/// outside a bind.
static HEVC_POWER: AtomicU32 = AtomicU32::new(0);

/// Gates the one `verbose` line that reports the applied minimum rate: it is the same
/// firmware value at every power-on.
static HEVC_CLOCK_FLOOR_LOGGED: AtomicBool = AtomicBool::new(false);

/// Apply a transition of the word and return its second half. Transitions
/// that change nothing (a completed job without a wedge) only read.
fn update<T>(f: impl Fn(PowerRefs) -> (PowerRefs, T)) -> T {
    let mut current = HEVC_POWER.load(Ordering::Acquire);
    loop {
        let (next, out) = f(PowerRefs::from_bits(current));
        if next.bits() == current {
            return out;
        }
        match HEVC_POWER.compare_exchange_weak(
            current,
            next.bits(),
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => return out,
            Err(seen) => current = seen,
        }
    }
}

/// The clock and the interrupt bank probe published, or `None` outside a bind.
///
/// # Safety
/// The caller runs where `release_statics` cannot: inside the liveness gate,
/// under the in-flight queue mutex, in a runtime PM callback (none runs after
/// [`stop`]), or in probe / the unbind itself.
unsafe fn published<'a>() -> Option<(&'a HevcClk, &'a Arc<IntcDevres>)> {
    // SAFETY: both are published by probe through `KBox::into_raw` and freed
    // only by `release_statics`, which the caller excludes.
    unsafe {
        Some((
            HEVC_CLK.load(Ordering::Acquire).as_ref()?,
            INTC_DEVRES.load(Ordering::Acquire).as_ref()?,
        ))
    }
}

/// `dev` for the C side. `Device` is a transparent wrapper of the C struct;
/// its own accessor is private to the kernel crate. `c_void`, because the
/// bound struct is not FFI-safe to the compiler (`improper_ctypes`).
fn raw(dev: &Device) -> *mut c_void {
    dev as *const Device as *mut c_void
}

/// `hevc_d_hw_power_on` (`hevc_d_hw.c:325-355`): minimum rate, clock, then
/// the interrupt enable. Called by probe and by the resume callback, so no
/// job is running. Sleeps in the clock calls; the register access that
/// follows does not.
pub(crate) fn hw_power_on(hevc_clk: &HevcClk, intc: &IntcDevres) -> Result {
    let dev = intc.device();
    let rate = hevc_clk.max_clock_rate;
    // SAFETY: a live `struct clk *` by `Clk`'s type invariant.
    let rc = unsafe { crate::v4l2::pigra_hevc_clk_set_min_rate(hevc_clk.clk.as_raw(), rate) };
    if rc != 0 {
        // Upstream fails here (:331-334). A decoder at its default rate
        // decodes correctly, only slower (deviation DEV-84).
        dev_warn!(
            dev,
            "pigra-hevc: failed to set HEVC clock floor to {} Hz, rc={}\n",
            rate,
            rc
        );
    } else if !HEVC_CLOCK_FLOOR_LOGGED.swap(true, Ordering::AcqRel) {
        // `as usize`: `Hertz` wraps the kernel's `c_ulong` (`usize`), the FFI
        // signature uses `core`'s (`u64`); both are 8 bytes here.
        dev_verbose!(
            dev,
            "pigra-hevc: HEVC clock floor set to {} MHz\n",
            kernel::clk::Hertz(rate as usize).as_mhz()
        );
    }
    if let Err(e) = hevc_clk.clk.prepare_enable() {
        dev_err!(dev, "Failed to enable clock\n"); // :338
        return Err(e);
    }
    let Some(access) = intc.try_access() else {
        dev_err!(dev, "pigra-hevc: power on: INTC bank is gone\n");
        hw_power_off(hevc_clk);
        return Err(ENODEV);
    };
    crate::mirror::probe::enable_irqs(&KernelBank::new(&*access)); // :349-352
    Ok(())
}

/// `hevc_d_hw_power_off` (`hevc_d_hw.c:315-319`). The clock is critical, so
/// this lowers its rate and its enable count but never stops it.
pub(crate) fn hw_power_off(hevc_clk: &HevcClk) {
    // Upstream ignores the result too (:317): there is no floor to lose.
    // SAFETY: a live `struct clk *` by `Clk`'s type invariant.
    unsafe { crate::v4l2::pigra_hevc_clk_set_min_rate(hevc_clk.clk.as_raw(), 0) };
    hevc_clk.clk.disable_unprepare(); // :318
}

/// Hand a powered device to runtime PM (`hevc_d_hw.c:462-465`). The driver
/// core idles it once probe has returned. After an error the caller still
/// owns the power.
pub(crate) fn start(dev: &Device) -> Result {
    // SAFETY: `dev` is the device being probed.
    kernel::error::to_result(unsafe { pigra_hevc_pm_start(raw(dev)) })
}

/// Take the power back at the unbind (`hevc_d_hw_remove`,
/// `hevc_d_hw.c:474-479`). Call it after the liveness gate is killed and the
/// in-flight queue is empty, before `release_statics`. `jobs_abandoned`: the
/// drain completed jobs the decoder had not finished. Returns how many
/// streams still held a reference.
pub(crate) fn stop(jobs_abandoned: bool) -> u32 {
    // SAFETY: the unbind runs before `release_statics`.
    let Some((hevc_clk, intc)) = (unsafe { published() }) else {
        return 0;
    };
    let dev = intc.device();
    let plan = PowerRefs::from_bits(HEVC_POWER.swap(0, Ordering::AcqRel)).unbound(jobs_abandoned);
    // SAFETY: the bound device; probe enabled its runtime PM.
    let powered = unsafe { pigra_hevc_pm_stop(raw(dev), plan.refs) } != 0;
    if powered && plan.power_off {
        hw_power_off(hevc_clk);
    } else if powered {
        // Upstream powers off regardless. It has waited for the decoder
        // without a bound before that; this unbind has not.
        dev_err!(
            dev,
            "pigra-hevc: unbind: decoder not proven idle, leaving its clock enabled\n"
        );
    }
    // SAFETY: as above.
    unsafe { pigra_hevc_pm_set_suspended(raw(dev)) };
    plan.streams
}

/// Carry out what [`PowerRefs`] decided.
///
/// # Safety
/// As [`published`].
unsafe fn apply(change: RefChange) {
    // SAFETY: the caller's contract.
    let Some((_, intc)) = (unsafe { published() }) else {
        return;
    };
    let dev = raw(intc.device());
    match change {
        RefChange::None => {}
        // SAFETY: the bound device, active: `RefChange::Get`'s contract.
        RefChange::Get => unsafe { pigra_hevc_pm_get_noresume(dev) },
        // SAFETY: the bound device; the word counted this reference.
        RefChange::Put => unsafe { pigra_hevc_pm_put(dev) },
    }
}

/// `hevc_d_hw_pm_get` (`hevc_d_hw.c:362-370`): power for a stream about to
/// start. [`stream_started`] or [`stream_failed`] must follow. Call inside the
/// liveness gate.
pub(crate) fn stream_get() -> Result {
    // SAFETY: inside the liveness gate.
    let (_, intc) = unsafe { published() }.ok_or(ENODEV)?;
    let dev = intc.device();
    // SAFETY: the bound device.
    let rc = unsafe { pigra_hevc_pm_get(raw(dev)) };
    if rc != 0 {
        dev_err!(dev, "Failed to power up: {}\n", rc);
    }
    kernel::error::to_result(rc)
}

/// The stream started: it keeps the reference of [`stream_get`].
pub(crate) fn stream_started() {
    update(|refs| (refs.stream_started(), ()));
}

/// The stream did not start (`fail_pm_put`, `hevc_d_video.c:591-592`).
pub(crate) fn stream_failed() {
    // SAFETY: inside the liveness gate, as its `stream_get`.
    unsafe { apply(RefChange::Put) };
}

/// STREAMOFF has waited for the stream's jobs (`hevc_d_video.c:605-606`).
/// `drained`: none is left. Call inside the liveness gate.
pub(crate) fn stream_stopped(drained: bool) {
    let change = update(|refs| match refs.stream_stopped(drained) {
        Ok((next, change)) => (next, Ok(change)),
        Err(NoStreamRef) => (refs, Err(NoStreamRef)),
    });
    match change {
        // SAFETY: inside the liveness gate.
        Ok(change) => unsafe { apply(change) },
        Err(NoStreamRef) => {
            pr_err!("pigra_hevc: STREAMOFF of a stream that holds no power reference\n");
        }
    }
}

/// The watchdog gives up on a job. Call it under the in-flight queue mutex,
/// before the register access that follows.
pub(crate) fn job_timed_out() {
    let change = update(PowerRefs::job_timed_out);
    // SAFETY: under the in-flight queue mutex.
    unsafe { apply(change) };
}

/// A job completed both phases. Call it under the in-flight queue mutex.
pub(crate) fn job_completed() {
    let change = update(PowerRefs::job_completed);
    if change != RefChange::None {
        // SAFETY: under the in-flight queue mutex.
        unsafe { apply(change) };
    }
}

/// `hevc_d_runtime_resume` (`hevc_d.c:338-343`).
///
/// # Safety
/// Called by the PM core only, for the bound device.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_runtime_resume(
    _dev: *mut c_void,
) -> core::ffi::c_int {
    // SAFETY: a runtime PM callback; `stop` waits it out.
    let Some((hevc_clk, intc)) = (unsafe { published() }) else {
        pr_err!("pigra_hevc: runtime resume outside a bind\n");
        return ENODEV.to_errno();
    };
    match hw_power_on(hevc_clk, intc) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// `hevc_d_runtime_suspend` (`hevc_d.c:330-336`).
///
/// # Safety
/// Called by the PM core only, for the bound device.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_runtime_suspend(
    _dev: *mut c_void,
) -> core::ffi::c_int {
    // SAFETY: a runtime PM callback; `stop` waits it out.
    let Some((hevc_clk, _)) = (unsafe { published() }) else {
        pr_err!("pigra_hevc: runtime suspend outside a bind\n");
        return ENODEV.to_errno();
    };
    hw_power_off(hevc_clk);
    0
}
