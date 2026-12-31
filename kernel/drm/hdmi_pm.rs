// SPDX-License-Identifier: GPL-2.0

//! HDMI runtime PM. A bare line number is one of vc4_hdmi.c, Linux 7.4.0.
//!
//! The `pigra-hdmi` platform driver (`hdmi_pm_shim.c`) owns the HDMI devices
//! and their `dev_pm_ops`; its two callbacks land here and run upstream's
//! `vc4_hdmi_runtime_resume` (:3195-3254) and `_suspend` (:3178-3193) over the
//! clocks and banks that pigra_drm's probe publishes in module statics. Runtime
//! PM is enabled only inside that bind, after the statics are published, and
//! disabled before they are cleared (`driver.rs`), so a callback never runs
//! without them (an empty static is still logged, not dereferenced). The
//! callbacks take neither the infoframes mutex nor any lock of the bind: only
//! the device's `hw_lock`, never across anything that sleeps.
//!
//! References: the bind (`bind_get` / `bind_put`, :3344 / :3383); the output
//! (`output_get` in the place of `pre_crtc_configure`, :1504, held until the
//! `output_put` of `post_crtc_powerdown`, :964; `PM_OUTPUT_REF`); and the
//! one-function brackets of [`PmRuntimeGuard`] (boot disable `vc4_crtc.c:612`,
//! debugfs vc4_hdmi.c:160, a disable without its output's reference, deviation
//! DEV-120). Detect and CEC take theirs in C through the same
//! `pigra_hdmi_pm_get` / `_put`.
//!
//! At rest `usage == out_ref + cec`, and a device is active exactly while its
//! usage is above 0. The `HDMI_PM` lines of `hvs_dump` print these values.

use core::ffi::{c_char, c_int, c_ulong};
use core::fmt;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use kernel::error::code::{EINVAL, ENODEV};
use kernel::error::Error;
use kernel::prelude::*;

use crate::mirror::pigra_hdmi;
use crate::mmio_adapter::RawPtrBank;

/// Number of HDMI instances (HDMI0, HDMI1): the length of every per-HDMI
/// static of `driver.rs` (`HDMI_PDEV_PTR`, the bank and clock arrays).
const HDMI_INSTANCES: usize = 2;

unsafe extern "C" {
    /// `hdmi_pm_shim.h`: runtime-PM references on HDMI `instance`'s
    /// `pigra-hdmi` device; `-ENODEV` without one.
    fn pigra_hdmi_pm_get(instance: u32) -> c_int;
    fn pigra_hdmi_pm_put(instance: u32);
    fn pigra_hdmi_pm_put_sync(instance: u32) -> c_int;
    fn pigra_hdmi_pm_unbind_suspend(instance: u32) -> bool;
    fn pigra_hdmi_pm_set_suspended(instance: u32);
    /// The device's `hw_lock` (`spin_lock_irqsave`); false = no device,
    /// nothing locked.
    fn pigra_hdmi_hw_lock(instance: u32, flags: *mut c_ulong) -> bool;
    fn pigra_hdmi_hw_unlock(instance: u32, flags: c_ulong);
    fn pigra_hdmi_rpm_status(instance: u32) -> *const c_char;
    fn pigra_hdmi_rpm_usage(instance: u32) -> c_int;
    /// `hdmi_cec_shim.c`: whether this bind's CEC adapter of `instance` holds
    /// its enable's reference.
    fn pigra_drm_hdmi_cec_enabled(instance: u32) -> bool;

    // of_node_shim.c clock wrappers (include/linux/clk.h).
    fn pigra_foreign_clk_prepare_enable(clk: *mut core::ffi::c_void) -> c_int;
    fn pigra_foreign_clk_disable_unprepare(clk: *mut core::ffi::c_void);
    fn pigra_foreign_clk_set_min_rate(clk: *mut core::ffi::c_void, rate: c_ulong) -> c_int;
    fn pigra_foreign_clk_get_rate(clk: *mut core::ffi::c_void) -> c_ulong;
    /// `reset_control_reset(vc4_hdmi->reset)` (:224); of_node_shim.c says why it
    /// returns `-ENOTSUPP` on the Pi 5.
    fn pigra_drm_hdmi_reset_control_reset(hdmi_idx: core::ffi::c_uint) -> c_int;
}

/// HDMI `instance` holds its output's reference: set by [`output_get`] in the
/// place of `pre_crtc_configure` (:1504), cleared by [`output_put`] in
/// `post_crtc_powerdown` (:964) or on the error exits of the former (:1594).
static PM_OUTPUT_REF: [AtomicBool; HDMI_INSTANCES] = [AtomicBool::new(false), AtomicBool::new(false)];

/// HDMI `instance` holds the bind-time HSM enable of an output the firmware left
/// on (:3348-3356), dropped at unbind (deviation DEV-121).
static BIND_HSM_HELD: [AtomicBool; HDMI_INSTANCES] = [AtomicBool::new(false), AtomicBool::new(false)];

/// Set by PinnedDrop right after `drm_dev_unplug`, cleared by probe: a get
/// in between is counted in [`HDMI_PM_GET_AFTER_UNPLUG`].
static HDMI_PM_UNPLUGGED: AtomicBool = AtomicBool::new(false);

/// Counters per HDMI: runtime resumes that succeeded, suspends, resumes that
/// failed, and unbinds that found the device still active (deviation DEV-119).
pub(crate) static HDMI_PM_RESUMES: [AtomicU32; HDMI_INSTANCES] = [AtomicU32::new(0), AtomicU32::new(0)];
pub(crate) static HDMI_PM_SUSPENDS: [AtomicU32; HDMI_INSTANCES] = [AtomicU32::new(0), AtomicU32::new(0)];
pub(crate) static HDMI_PM_RESUME_ERR: [AtomicU32; HDMI_INSTANCES] = [AtomicU32::new(0), AtomicU32::new(0)];
pub(crate) static HDMI_PM_UNBIND_ACTIVE: [AtomicU32; HDMI_INSTANCES] = [AtomicU32::new(0), AtomicU32::new(0)];
/// Gets made after this bind's unplug: must read 0.
pub(crate) static HDMI_PM_GET_AFTER_UNPLUG: AtomicU32 = AtomicU32::new(0);

/// HDMI `instance`'s `hw_lock` for a mirror section (`pigra_hdmi::HwLock`):
/// upstream's `spin_lock_irqsave(&vc4_hdmi->hw_lock)`. Without a device the
/// section runs unlocked and is logged. No caller reaches that: a head without a
/// device refuses its modeset and has no CEC or audio.
pub(crate) struct DevHwLock(pub(crate) u32);

impl pigra_hdmi::HwLock for DevHwLock {
    fn locked<R>(&self, f: impl FnOnce() -> R) -> R {
        let mut flags: c_ulong = 0;
        // SAFETY: `flags` is a valid out-pointer; the shim range-checks the
        // instance and locks the device's spinlock, released below with the
        // same flags on this CPU.
        let held = unsafe { pigra_hdmi_hw_lock(self.0, &mut flags) };
        if !held {
            pr_err!("pigra-drm: HDMI{} hw_lock: no pigra-hdmi device, section unlocked\n", self.0);
        }
        let r = f();
        if held {
            // SAFETY: pairs the successful lock above.
            unsafe { pigra_hdmi_hw_unlock(self.0, flags) };
        }
        r
    }
}

/// A runtime-PM reference held for one function: the boot disable
/// (`vc4_crtc.c:612`, dropped by the powerdown's put, vc4_hdmi.c:964), debugfs
/// (:160 / :171), a disable without its output's reference (deviation DEV-120).
/// The output's own reference is [`output_get`].
pub(crate) struct PmRuntimeGuard {
    instance: u32,
}

impl PmRuntimeGuard {
    /// `pm_runtime_resume_and_get` on HDMI `instance` (vc4_crtc.c:612,
    /// vc4_hdmi.c:160). `ENODEV` without a device, the core's errno on a failed
    /// resume; the caller logs in upstream's shape.
    pub(crate) fn acquire(instance: usize) -> Result<Self, Error> {
        let inst = instance_u32(instance)?;
        // SAFETY: scalar FFI; the shim checks the instance.
        let rc = unsafe { pigra_hdmi_pm_get(inst) };
        if rc < 0 {
            return Err(Error::from_errno(rc));
        }
        Ok(Self { instance: inst })
    }
}

impl Drop for PmRuntimeGuard {
    fn drop(&mut self) {
        // vc4_hdmi.c:964 / :171, the asynchronous put closing the bracket.
        // SAFETY: scalar FFI; pairs the get of `acquire`.
        unsafe { pigra_hdmi_pm_put(self.instance) };
    }
}

fn instance_u32(instance: usize) -> Result<u32, Error> {
    if instance < HDMI_INSTANCES { Ok(instance as u32) } else { Err(EINVAL) }
}

/// Whether HDMI `instance` has a `pigra-hdmi` device (probe found and checked
/// it, `driver.rs` `HDMI_PDEV_PTR`). A head without one has no runtime PM and
/// therefore no HSM clock: it refuses its modeset and reports disconnected.
pub(crate) fn has_device(instance: usize) -> bool {
    crate::driver::HDMI_PDEV_PTR
        .get(instance)
        .is_some_and(|p| !p.load(Ordering::Acquire).is_null())
}

/// `vc4_hdmi_encoder_pre_crtc_configure`'s get (:1504), with its error line
/// (:1506). The reference is the output's until [`output_put`].
pub(crate) fn output_get(instance: usize) -> Result<(), Error> {
    let inst = instance_u32(instance)?;
    if PM_OUTPUT_REF[instance].load(Ordering::Acquire) {
        // DRM enables only a disabled CRTC and every disable puts the reference,
        // so this is a broken invariant: logged, and the one reference is kept.
        pr_err!("pigra-drm: HDMI{} output already holds its runtime-PM reference — not taking a second\n", inst);
        return Ok(());
    }
    // vc4_hdmi.c:1504
    // SAFETY: scalar FFI; the shim checks the instance.
    let rc = unsafe { pigra_hdmi_pm_get(inst) };
    if rc < 0 {
        pr_err!("pigra-drm: HDMI{} Failed to retain power domain: {}\n", inst, rc); // :1506
        return Err(Error::from_errno(rc));
    }
    PM_OUTPUT_REF[instance].store(true, Ordering::Release);
    Ok(())
}

/// The output's put: `post_crtc_powerdown` (:964) or the error exit of
/// `pre_crtc_configure` (:1594). Deviation DEV-120: only a reference that
/// [`output_get`] took is dropped (upstream's put is unconditional and
/// underflows after a failed get); a missing one is logged.
pub(crate) fn output_put(instance: usize) {
    let Some(flag) = PM_OUTPUT_REF.get(instance) else {
        pr_err!("pigra-drm: output_put for bad instance={}\n", instance);
        return;
    };
    if !flag.swap(false, Ordering::AcqRel) {
        pr_warn!("pigra-drm: HDMI{} post_crtc_powerdown: no runtime-PM reference to drop (its get failed or never ran)\n", instance);
        return;
    }
    // vc4_hdmi.c:964 (deviation DEV-120: only when held)
    // SAFETY: scalar FFI; pairs the get of `output_get`.
    unsafe { pigra_hdmi_pm_put(instance as u32) };
}

/// Whether HDMI `instance`'s output holds its reference (a disable that finds
/// none takes its own, `crtc_disable_inner`, deviation DEV-120).
pub(crate) fn output_ref_held(instance: usize) -> bool {
    PM_OUTPUT_REF.get(instance).is_some_and(|f| f.load(Ordering::Acquire))
}

/// Unbind, after `drm_atomic_helper_shutdown`: a reference an output still holds
/// because its disable stopped before the powerdown is put and logged, like
/// `bvb_close_open_pairs`. Upstream's unbind leaks it (`vc4_crtc_disable`
/// returns at `drm_dev_enter`, vc4_crtc.c:528-529).
pub(crate) fn close_open_output_refs() {
    for (inst, flag) in PM_OUTPUT_REF.iter().enumerate().rev() {
        if flag.swap(false, Ordering::AcqRel) {
            pr_warn!("pigra-drm: HDMI{} output runtime-PM reference still held at unbind — dropped\n", inst);
            // deviation DEV-119: dropped before the synchronous suspend
            // SAFETY: scalar FFI; the get was `output_get`'s.
            unsafe { pigra_hdmi_pm_put(inst as u32) };
        }
    }
}

/// `vc4_hdmi_bind`'s `pm_runtime_resume_and_get` (:3344): the reference that
/// covers the bind's register reads and init (:3348-3381).
pub(crate) fn bind_get(instance: usize) -> Result<(), Error> {
    let inst = instance_u32(instance)?;
    // vc4_hdmi.c:3344
    // SAFETY: scalar FFI; the shim checks the instance.
    let rc = unsafe { pigra_hdmi_pm_get(inst) };
    if rc < 0 {
        pr_err!("pigra-drm: HDMI{} bind: pm_runtime_resume_and_get failed: {}\n", inst, rc);
        return Err(Error::from_errno(rc));
    }
    Ok(())
}

/// `vc4_hdmi_bind`'s `pm_runtime_put_sync` (:3383, its error exit :3388).
pub(crate) fn bind_put(instance: usize) {
    // vc4_hdmi.c:3383
    // SAFETY: scalar FFI; pairs the get of `bind_get`.
    let rc = unsafe { pigra_hdmi_pm_put_sync(instance as u32) };
    if rc < 0 {
        pr_err!("pigra-drm: HDMI{} bind: pm_runtime_put_sync failed: {}\n", instance, rc);
    }
}

/// Deviation DEV-119: the unbind's synchronous suspend, before
/// `pm_runtime_disable`. Returns whether the device was left active (logged
/// by the shim, counted here).
pub(crate) fn unbind_suspend(instance: usize) -> bool {
    // deviation DEV-119
    // SAFETY: scalar FFI; the shim checks the instance.
    let suspended = unsafe { pigra_hdmi_pm_unbind_suspend(instance as u32) };
    if !suspended {
        if let Some(c) = HDMI_PM_UNBIND_ACTIVE.get(instance) {
            c.fetch_add(1, Ordering::Relaxed);
        }
    }
    !suspended
}

/// Deviation DEV-119: after `pm_runtime_disable` of a device the synchronous
/// suspend left active, run the suspend body by hand and mark the device
/// suspended, so that the unbind gives back the HSM and audio enables and the
/// next bind starts from `suspended`.
pub(crate) fn force_suspended(instance: usize) {
    if let Ok(inst) = instance_u32(instance) {
        suspend_body(inst);
        // deviation DEV-119
        // SAFETY: scalar FFI; runtime PM of the device is disabled (caller).
        unsafe { pigra_hdmi_pm_set_suspended(inst) };
    }
}

/// `vc4_hdmi_bind` enables the HSM once more for an HDMI the firmware left on
/// (`VID_CTL.ENABLE`, :3348-3356). Taken at probe on the handle the callbacks
/// use, released by [`bind_hsm_release`] at unbind (deviation DEV-121; upstream
/// never releases it). Its `pixel_clock` enable (:3353) is a no-op on BCM2712
/// (`vc5_hdmi_init_resources` gets no such clock, :3113-3135), and its BVB
/// enable (:3355) is deviation DEV-107.
pub(crate) fn bind_hsm_take(instance: usize) {
    let Some(flag) = BIND_HSM_HELD.get(instance) else { return };
    let hsm = crate::driver::HDMI_HSM_CLK[instance].load(Ordering::Acquire);
    if hsm.is_null() || flag.load(Ordering::Acquire) {
        return;
    }
    // vc4_hdmi.c:3354
    // SAFETY: a non-null static is probe's live `ForeignClk`.
    let rc = unsafe { pigra_foreign_clk_prepare_enable(hsm) };
    if rc < 0 {
        // Upstream ignores this return (:3354).
        pr_err!("pigra-drm: HDMI{} bind-time HSM enable failed: {}\n", instance, rc);
        return;
    }
    flag.store(true, Ordering::Release);
}

/// Deviation DEV-121: the [`bind_hsm_take`] enable goes with the bind
/// (PinnedDrop, and the failed probe's guard), while the clock is live.
pub(crate) fn bind_hsm_release(instance: usize) {
    let Some(flag) = BIND_HSM_HELD.get(instance) else { return };
    if !flag.swap(false, Ordering::AcqRel) {
        return;
    }
    let hsm = crate::driver::HDMI_HSM_CLK[instance].load(Ordering::Acquire);
    if hsm.is_null() {
        pr_err!("pigra-drm: HDMI{} bind-time HSM enable held without its clock — left\n", instance);
        return;
    }
    // SAFETY: the clock `bind_hsm_take` enabled, still owned by the bind.
    unsafe { pigra_foreign_clk_disable_unprepare(hsm) };
}

/// PinnedDrop (after `unplug`) and probe (first step): see
/// [`HDMI_PM_UNPLUGGED`].
pub(crate) fn set_unplugged(unplugged: bool) {
    HDMI_PM_UNPLUGGED.store(unplugged, Ordering::Release);
}

/// C-callable: every `pigra_hdmi_pm_get` reports here.
///
/// # Safety
///
/// FFI-safe: one scalar argument; touches two atomics only.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_hdmi_rs_note_get(instance: u32) {
    if HDMI_PM_UNPLUGGED.load(Ordering::Acquire) {
        HDMI_PM_GET_AFTER_UNPLUG.fetch_add(1, Ordering::Relaxed);
        pr_warn!("pigra-drm: HDMI{} runtime-PM get after unplug\n", instance);
    }
}

/// The instance's bank from a base / size static pair, or `None`.
fn bank(
    base: &[core::sync::atomic::AtomicPtr<u8>; HDMI_INSTANCES],
    size: &[core::sync::atomic::AtomicUsize; HDMI_INSTANCES],
    instance: usize,
) -> Option<RawPtrBank> {
    let p = base[instance].load(Ordering::Acquire);
    if p.is_null() {
        None
    } else {
        Some(RawPtrBank::new(p, size[instance].load(Ordering::Acquire)))
    }
}

/// `vc4_hdmi_runtime_resume` (:3195-3254) for HDMI `instance`.
fn resume_body(inst: u32) -> c_int {
    use crate::driver::{
        HDMI_AUDIO_CLK, HDMI_CEC_CLK, HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_DVP_BANK_BASE,
        HDMI_DVP_BANK_SIZE, HDMI_HD_BANK_BASE, HDMI_HD_BANK_SIZE, HDMI_HSM_CLK,
    };
    let i = inst as usize;
    let hsm = HDMI_HSM_CLK[i].load(Ordering::Acquire);
    let audio = HDMI_AUDIO_CLK[i].load(Ordering::Acquire);
    let (Some(core), Some(hd), Some(dvp)) = (
        bank(&HDMI_CORE_BANK_BASE, &HDMI_CORE_BANK_SIZE, i),
        bank(&HDMI_HD_BANK_BASE, &HDMI_HD_BANK_SIZE, i),
        bank(&HDMI_DVP_BANK_BASE, &HDMI_DVP_BANK_SIZE, i),
    ) else {
        pr_err!("pigra-drm: HDMI{} runtime resume: banks not published\n", inst);
        return ENODEV.to_errno();
    };
    if hsm.is_null() || audio.is_null() {
        pr_err!("pigra-drm: HDMI{} runtime resume: clocks not published\n", inst);
        return ENODEV.to_errno();
    }
    // SAFETY (every clock call below): the statics hold probe's live
    // `ForeignClk`s; runtime PM is disabled before they are cleared.
    // :3202
    let rc = unsafe { pigra_foreign_clk_prepare_enable(hsm) };
    if rc < 0 {
        return rc;
    }
    // :3206-3219: an HSM the firmware never started reads 0, and a register
    // access then stalls the CPU. Unreachable on the Pi 5 (M2MC is clamped to at
    // least 120 MHz at registration, clk-raspberrypi.c:116), kept as upstream's.
    if unsafe { pigra_foreign_clk_get_rate(hsm) } == 0 {
        pr_err!("pigra-drm: HDMI{} runtime resume: HSM rate 0\n", inst);
        unsafe { pigra_foreign_clk_disable_unprepare(hsm) }; // :3251-3253
        return EINVAL.to_errno();
    }
    // :3221-3223
    let rc = unsafe { pigra_foreign_clk_prepare_enable(audio) };
    if rc < 0 {
        unsafe { pigra_foreign_clk_disable_unprepare(hsm) }; // :3251-3253
        return rc;
    }
    // `variant->reset` (:3225-3226) = `vc5_hdmi_reset` (:211-237):
    // `reset_control_reset` (:224; -ENOTSUPP on the Pi 5, of_node_shim.c),
    // then DVP_CTL = 0 and CLOCK_STOP |= PIXEL under hw_lock (:226-233).
    // SAFETY: scalar FFI; the shim range-checks and owns its handle.
    let rc = unsafe { pigra_drm_hdmi_reset_control_reset(inst) };
    if rc != 0 && rc != kernel::error::code::ENOTSUPP.to_errno() {
        // Upstream discards the result (:224); any errno but the Pi 5's is logged.
        pr_err!("pigra-drm: HDMI{} reset_control_reset rc={} (continuing, vc4_hdmi.c:224)\n", inst, rc);
    }
    let lock = DevHwLock(inst);
    pigra_hdmi::HwLock::locked(&lock, || pigra_hdmi::reset::vc5_reset(&hd, &dvp));
    // The CEC block (:3228-3236, with CONFIG_DRM_VC4_HDMI_CEC): logical address
    // Unregistered and the divider, the CEC clock's rate read before the lock
    // (:258). Its CEC_CPU_MASK_SET (:3238-3242) is not written: BCM2712 has an
    // external IRQ controller (:3502, :3530). A refused divider is logged
    // (deviation DEV-47) and the resume goes on, as upstream's block is void.
    let cec_clk = HDMI_CEC_CLK[i].load(Ordering::Acquire);
    let cec_rate = if cec_clk.is_null() { 0 } else { unsafe { pigra_foreign_clk_get_rate(cec_clk) } };
    pigra_hdmi::HwLock::locked(&lock, || crate::hdmi_cec::resume_init(inst, cec_rate));
    // RAM_PACKET_CONFIG = ENABLE under hw_lock (:3245-3247).
    pigra_hdmi::HwLock::locked(&lock, || pigra_hdmi::runtime::ram_packet_resume(&core));
    0
}

/// `vc4_hdmi_runtime_suspend` (:3178-3193) for HDMI `instance`; always 0.
fn suspend_body(inst: u32) {
    use crate::driver::{HDMI_AUDIO_CLK, HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_HSM_CLK};
    let i = inst as usize;
    // RAM_PACKET_CONFIG = 0 under hw_lock (:3183-3185).
    match bank(&HDMI_CORE_BANK_BASE, &HDMI_CORE_BANK_SIZE, i) {
        Some(core) => {
            pigra_hdmi::HwLock::locked(&DevHwLock(inst), || pigra_hdmi::runtime::ram_packet_suspend(&core));
        }
        None => {
            pr_err!("pigra-drm: HDMI{} runtime suspend: core bank not published\n", inst);
        }
    }
    let hsm = HDMI_HSM_CLK[i].load(Ordering::Acquire);
    let audio = HDMI_AUDIO_CLK[i].load(Ordering::Acquire);
    if hsm.is_null() || audio.is_null() {
        pr_err!("pigra-drm: HDMI{} runtime suspend: clocks not published\n", inst);
        return;
    }
    // SAFETY (the three calls): live `ForeignClk`s, since runtime PM is disabled
    // before the statics are cleared; the enables are the ones the resume took
    // on these handles.
    unsafe {
        pigra_foreign_clk_disable_unprepare(audio); // :3187
        // :3189, on the handle `configure_mode` set the minimum rate on (:1529).
        let rc = pigra_foreign_clk_set_min_rate(hsm, 0);
        if rc < 0 {
            pr_warn!("pigra-drm: HDMI{} runtime suspend: hsm set_min_rate(0) rc={}\n", inst, rc);
        }
        pigra_foreign_clk_disable_unprepare(hsm); // :3190
    }
}

/// C-callable runtime resume of HDMI `instance` (the `pigra-hdmi` callback).
///
/// # Safety
///
/// FFI-safe: one scalar argument. Called by the PM core in process context,
/// serialised with the suspend of the same device (`power.lock` /
/// `runtime_status`), only while pigra_drm's bind has runtime PM enabled.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_hdmi_rs_runtime_resume(instance: u32) -> c_int {
    if instance as usize >= HDMI_INSTANCES {
        return EINVAL.to_errno();
    }
    let rc = resume_body(instance);
    let counter = if rc == 0 { &HDMI_PM_RESUMES } else { &HDMI_PM_RESUME_ERR };
    counter[instance as usize].fetch_add(1, Ordering::Relaxed);
    rc
}

/// C-callable runtime suspend of HDMI `instance`; returns 0, as upstream.
///
/// # Safety
///
/// As [`pigra_hdmi_rs_runtime_resume`].
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_hdmi_rs_runtime_suspend(instance: u32) -> c_int {
    if instance as usize >= HDMI_INSTANCES {
        return 0;
    }
    suspend_body(instance);
    HDMI_PM_SUSPENDS[instance as usize].fetch_add(1, Ordering::Relaxed);
    0
}

/// The `HDMI_PM` lines of `hvs_dump`, one per HDMI. Reads atomics and the
/// device's PM words only: no lock, nothing that sleeps.
pub(crate) fn dump_lines(f: &mut fmt::Formatter<'_>) -> fmt::Result {
    for inst in 0..HDMI_INSTANCES as u32 {
        let i = inst as usize;
        // SAFETY: scalar FFI; the shim returns a static string literal.
        let status = unsafe { core::ffi::CStr::from_ptr(pigra_hdmi_rpm_status(inst)) };
        writeln!(
            f,
            "HDMI_PM inst={} status={} usage={} out_ref={} cec={} resumes={} suspends={} resume_err={} unbind_active={} get_after_unplug={}",
            inst,
            status.to_str().unwrap_or("?"),
            // SAFETY: scalar FFI.
            unsafe { pigra_hdmi_rpm_usage(inst) },
            PM_OUTPUT_REF[i].load(Ordering::Relaxed) as u8,
            // SAFETY: scalar FFI.
            unsafe { pigra_drm_hdmi_cec_enabled(inst) } as u8,
            HDMI_PM_RESUMES[i].load(Ordering::Relaxed),
            HDMI_PM_SUSPENDS[i].load(Ordering::Relaxed),
            HDMI_PM_RESUME_ERR[i].load(Ordering::Relaxed),
            HDMI_PM_UNBIND_ACTIVE[i].load(Ordering::Relaxed),
            HDMI_PM_GET_AFTER_UNPLUG.load(Ordering::Relaxed),
        )?;
    }
    Ok(())
}
