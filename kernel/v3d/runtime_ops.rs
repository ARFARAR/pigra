// SPDX-License-Identifier: GPL-2.0
//
// Rust-side implementations for the dev_pm_ops callbacks installed by
// kernel/v3d/pm_ops_shim.c. Mirrors upstream:
//   - 7.2 v3d_power.c:11-28  (v3d_resume_sms)
//   - 7.2 v3d_gem.c:113-127  (v3d_reset_sms)
//   - 7.2 v3d_power.c:30-45  (v3d_suspend_sms)
// `v3d_resume_sms` and `v3d_suspend_sms` return `-ETIMEDOUT`; `v3d_reset_sms`
// is a `void` that logs and carries on ([`reset_sms`]).
//
// Shape, upstream's step for step:
//   - resume callback = `v3d_power_resume` (v3d_power.c:75-95):
//     `clk_prepare_enable` (:83), then tee::clear_power_off + [`reset_sms`]
//     (`v3d_resume_sms`, :87), then [`power_resume_tail`]: init_core, MMU
//     set_page_table, irq::enable (:93-95). Probe also runs that tail, once
//     the statics it needs are published, with `v3d->cores` = 0 (hub IRQs
//     only). Any failure after the clock is on gives the enable back (:87-91);
//     `set_page_table`'s is not one (`:94` drops it).
//   - suspend callback = `v3d_power_suspend` (v3d_power.c:47-73): IRQ disable,
//     cache clean, idle_axi, tee::power_off (unwound on failure, :63-70), then
//     `clk_disable_unprepare` (:72).
//   System sleep reaches the same two callbacks through
//   pm_runtime_force_suspend / pm_runtime_force_resume, upstream's
//   DEFINE_RUNTIME_DEV_PM_OPS pair (v3d_drv.c:487-488; pm_ops_shim.c);
//   compiled out without CONFIG_PM_SLEEP.
//   The clock enable is taken and given back here and nowhere else
//   (`crate::driver::V3D_CLK`). That includes teardown's gate for a final
//   suspend that left the device active ([`gate_clock_left_enabled`]).

use core::ffi::c_int;
use core::sync::atomic::Ordering;

use kernel::bindings;
use kernel::clk::Clk;
use kernel::device::{Bound, Device};
use kernel::prelude::*;
use kernel::sync::Arc;

use crate::mirror::{irq, reset, sms, tee};
use crate::mmio_adapter::KernelBank;
use crate::pigra_asm::MmioBank;
use crate::bank::{CoreDevres, HubDevres, SmsDevres};
use crate::driver::{V3D_CLK, V3D_CORE_DEVRES, V3D_HUB_DEVRES, V3D_SMS_DEVRES};
use crate::drm::PIGRA_V3D_RESET_MAX_ITERS;

/// `v3d->cores` as `v3d_irq_enable`'s per-core loops (`v3d_irq.c:309`, `:314`)
/// see it: the two values a BCM2712 can take.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum V3dCores {
    /// Probe's own resume: still 0. Upstream assigns it at `v3d_drv.c:433`,
    /// after the resume at `:392`, so the core loops run zero times and only
    /// the hub opens. Core 0 opens at the first runtime resume or GPU reset.
    Zero,
    /// Every later resume: 1, `V3D_HUB_IDENT1_NCORES` on BCM2712. Upstream
    /// drives one core only (`v3d_drv.c:433-434`, "multicore not yet
    /// implemented"), as the `irq` mirror does.
    One,
}

/// Upstream `v3d_reset_sms` (7.2 `v3d_gem.c:113-127`), a `void`: request the
/// SMS reset (`RESET_REQUEST` to REE_CS, `:119`) and poll it out of
/// ISOLATING_FOR_RESET / RESETTING (`:121-124`); a timeout prints upstream's
/// `drm_err` "Failed to wait for SMS reset" (`:125`, the `[drm] *ERROR* `
/// prefix of `drm_print.h:614-615`, `:627-628`) and the caller goes on. Called
/// by every GPU reset (`v3d_gem.c:146`, `crate::drm::recovery_reset_with_mmu`)
/// and every runtime resume (`v3d_resume_sms`, `v3d_power.c:25`).
pub(crate) fn reset_sms(dev: &kernel::device::Device, sms_bank: &impl MmioBank) {
    if sms::reset(sms_bank, PIGRA_V3D_RESET_MAX_ITERS).is_err() {
        dev_err!(dev, "[drm] *ERROR* Failed to wait for SMS reset\n");
    }
}

/// The tail of upstream `v3d_power_resume` (7.4 `v3d_power.c:93-97`): the
/// three restores a power-up or an SMS reset wipes, in upstream's order, then
/// `v3d_perfmon_resume` (`:97`: the active perfmon re-armed; a no-op at probe,
/// before the perfmon state is published).
/// Shared by [`pigra_v3d_runtime_resume_impl`] (`V3dCores::One`) and by
/// probe (`V3dCores::Zero`), which runs it once the PT /
/// scratch and core/hub statics are published. Infallible, as upstream's: the
/// MMU step's failure is logged and counted
/// (`crate::drm::reprogram_mmu_after_reset_logged`) and the IRQs open
/// regardless.
pub(crate) fn power_resume_tail(
    dev: &kernel::device::Device,
    core_bank: &impl MmioBank,
    pctr: &crate::perfmon::CorePctr<'_>,
    hub_bank: &impl MmioBank,
    cores: V3dCores,
) {
    let ver = crate::pigra_regs::V3D_GEN_71;
    // v3d_power.c:93: `v3d_init_hw_state(v3d)` = `v3d_init_core(v3d, 0)`
    // (v3d_gem.c:277-280): L2TFLSTA = 0, L2TFLEND = ~0 (:35-36). Core 0 by
    // index, not through `v3d->cores`, so probe runs it too.
    reset::init_core(core_bank, ver);

    // v3d_power.c:94: `v3d_mmu_set_page_table(v3d)`, its return dropped as
    // upstream's; a flush timeout prints upstream's own line
    // (`v3d_mmu.c:55` / `:65`, reached from `:101`), so the resume is not
    // silent about an `MMU_CTL` it could not flush.
    crate::drm::reprogram_mmu_after_reset_logged(dev, hub_bank);

    // v3d_power.c:95: `v3d_irq_enable(v3d)` (v3d_irq.c:303-321).
    match cores {
        // The core loops (`:309-310`, `:314-317`) are empty; the hub's clear
        // (`:311`) and mask set / clear (`:319-320`) are all that runs.
        V3dCores::Zero => irq::enable_hub_only(hub_bank, ver),
        V3dCores::One => irq::enable(hub_bank, core_bank, ver),
    }

    // 7.4 v3d_power.c:97: `v3d_perfmon_resume(v3d)`.
    crate::perfmon::resume(pctr);
}

/// Upstream `v3d_irq_disable` (7.4 `v3d_irq.c:323-345`), whole and in its
/// order: every interrupt masked (`:328-331`), the handlers in flight
/// finished (`synchronize_irq`, `:333-337`), pending ones cleared
/// (`:339-342`), then the binner's OOM work cancelled (`cancel_work_sync`,
/// `:344`), after the mask, so no OOM interrupt can queue it again. The
/// runtime suspend's step 1 (7.4 `v3d_power.c:56`) and the teardown's for a
/// final suspend that left the device active (`gate_clock_left_enabled`); the
/// reset runs the same four (`crate::drm::recovery_reset_with_mmu`). The
/// teardown frees the work only after its final suspend, so the work is still
/// published whenever a suspend callback can run.
pub(crate) fn irq_disable(hub_bank: &impl MmioBank, core_bank: &impl MmioBank) {
    irq::mask_all(hub_bank, core_bank);
    crate::driver::synchronize_v3d_irqs();
    irq::clear_pending(hub_bank, core_bank, crate::pigra_regs::V3D_GEN_71);
    crate::overflow::cancel_bind_work();
}

/// runtime_resume callback = upstream `v3d_power_resume` (7.2
/// `v3d_power.c:75-95`: `clk_prepare_enable`, `v3d_resume_sms`,
/// `v3d_init_hw_state`, `v3d_mmu_set_page_table`, `v3d_irq_enable`). The
/// clock bracket (`:83-91`) is here; the rest is [`runtime_resume_clocked`].
///
/// Named by the `dev_pm_ops` of pm_ops_shim.c; invoked by
/// `pm_runtime_resume_and_get` when V3D goes from suspended back to active.
///
/// # Safety
/// `dev` is the platform_device's `struct device *`, valid for the callback
/// duration per pm_runtime contract.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_v3d_runtime_resume_impl(dev: *mut bindings::device) -> c_int {
    if dev.is_null() {
        // `Error::to_errno` already returns the negative value: `declare_err!`
        // builds each constant as `try_from_errno(-(bindings::E… as i32))`
        // (rust/kernel/error.rs). Negating again would hand the PM core a
        // positive errno, and `rpm_callback` callers test `ret < 0`, so a
        // failed resume would read as success.
        return EINVAL.to_errno();
    }

    // SAFETY: caller (pm_runtime framework) guarantees dev validity.
    let device: &Device = unsafe { Device::from_raw(dev) };
    // SAFETY: pm_runtime callback runs while the device is bound.
    let bound: &Device<Bound> = unsafe { device.as_bound() };

    // `clk_prepare_enable(v3d->clk)` comes first (`v3d_power.c:83-85`): every
    // register access below needs the clock. No published clock means probe has not got this far or teardown
    // is done: refuse before any MMIO, which on an unclocked V3D is an SError.
    let raw_clk = V3D_CLK.load(Ordering::Acquire);
    if raw_clk.is_null() {
        dev_err!(bound, "pigra-v3d: runtime_resume failed — V3D clock not published (no MMIO touched)\n");
        return ENODEV.to_errno();
    }
    // SAFETY: published by probe before pm_runtime is enabled and reclaimed by
    // `teardown_device` only after the final suspend (`V3D_CLK`'s contract),
    // so it outlives every runtime PM callback that loads it non-null.
    let clk: &Clk = unsafe { &*raw_clk };
    if let Err(e) = clk.prepare_enable() {
        dev_err!(bound, "pigra-v3d: runtime_resume — clk_prepare_enable failed: {:?}\n", e);
        return e.to_errno();
    }
    let rc = runtime_resume_clocked(bound);
    if rc != 0 {
        // `v3d_power.c:87-91`: a failed resume leaves the device suspended, so
        // it gives the enable back. Upstream has one fallible step after the
        // clock (`v3d_resume_sms`); ours has more, and every one of them ends
        // here.
        clk.disable_unprepare();
    }
    rc
}

/// Everything `v3d_power_resume` does after `clk_prepare_enable`
/// (`v3d_power.c:87-95`): `v3d_resume_sms` + `v3d_reset_sms`, then
/// [`power_resume_tail`] once probe has published the statics it needs.
/// Returns 0 or the negative errno the PM core receives.
fn runtime_resume_clocked(bound: &Device<Bound>) -> c_int {
    // The SMS bank comes from a module static: a runtime PM callback has no
    // access to the driver data. NULL only for a resume before probe has
    // published it; return success in that case.
    let raw_s = V3D_SMS_DEVRES.load(Ordering::Acquire);
    if raw_s.is_null() {
        pr_verbose!("pigra-v3d: runtime_resume — SMS not yet bound (early call)\n");
        return 0;
    }
    // SAFETY: V3D_SMS_DEVRES was published by probe via KBox::into_raw; the
    // teardown clears and frees it only after the final suspend, past which no
    // resume callback runs.
    let sms_arc: &Arc<SmsDevres> = unsafe { &*raw_s };
    let sms_acc = match (*sms_arc).access(bound) {
        Ok(io) => io,
        Err(_) => {
            dev_err!(bound, "pigra-v3d: runtime_resume — SMS Devres revoked\n");
            return ENODEV.to_errno();
        }
    };
    let sms_bank = KernelBank::new(&*sms_acc);

    // Mirrors v3d_resume_sms (7.2 v3d_power.c:11-28): write CLEAR_POWER_OFF
    // to TEE_CS, poll for STATE == IDLE.
    if let Err(e) = tee::clear_power_off(&sms_bank, PIGRA_V3D_RESET_MAX_ITERS) {
        dev_err!(
            bound,
            "[drm] *ERROR* Failed to power up SMS ({:?})\n", // v3d_power.c:21
            e
        );
        return ETIMEDOUT.to_errno();
    }

    // `v3d_resume_sms`' last step (`v3d_power.c:25`): `v3d_reset_sms`
    // (v3d_gem.c:113-127), a `void`: a timeout logs upstream's line and the
    // resume goes on.
    reset_sms(bound, &sms_bank);

    // The rest of upstream `v3d_power_resume` (7.2 v3d_power.c:93-95):
    //
    //     v3d_init_hw_state(v3d);       <- init_core
    //     v3d_mmu_set_page_table(v3d);  <- reprogram_mmu_after_reset_logged
    //     v3d_irq_enable(v3d);          <- irq::enable
    //
    // The SMS reset above wiped the core state, the MMU registers and the
    // interrupt masks. Without the MMU step `MMU_CTL` stays 0 and every CLE
    // fetch of the next submit faults; without the IRQ step no completion is
    // seen and that submit runs into its timeout.
    //
    //   * Statics not yet published: this is probe's own first resume. Return
    //     0 and touch neither counter; probe runs the three steps itself,
    //     through [`power_resume_tail`], once the statics are published.
    //   * Statics published: all three steps run, unconditionally, as
    //     upstream's; only a revoked bank fails the resume (`ENODEV`).
    //     `set_page_table`'s flush timeout does not (upstream drops that
    //     return, `v3d_power.c:94`): it prints upstream's line and counts
    //     `MMU_REPROG_FAIL`.
    let raw_c = V3D_CORE_DEVRES.load(Ordering::Acquire);
    let raw_h = V3D_HUB_DEVRES.load(Ordering::Acquire);
    if raw_c.is_null() || raw_h.is_null() {
        dev_verbose!(
            bound,
            "pigra-v3d: runtime_resume — SMS recovered to IDLE (probe-early: core/hub not yet bound)\n"
        );
        return 0;
    }

    // SAFETY: same lifetime argument as the SMS devres above.
    let core_arc: &Arc<CoreDevres> = unsafe { &*raw_c };
    // SAFETY: same lifetime argument as the SMS devres above.
    let hub_arc: &Arc<HubDevres> = unsafe { &*raw_h };
    let (core_acc, hub_acc) = match ((*core_arc).access(bound), (*hub_arc).access(bound)) {
        (Ok(c), Ok(h)) => (c, h),
        _ => {
            crate::drm::V3D_RESUME_PARTIAL.fetch_add(1, Ordering::Relaxed);
            dev_err!(
                bound,
                "pigra-v3d: runtime_resume — core/hub Devres revoked; MMU left unprogrammed\n"
            );
            return ENODEV.to_errno();
        }
    };
    let core_bank = KernelBank::new(&*core_acc);
    let hub_bank = KernelBank::new(&*hub_acc);

    // v3d_power.c:93-95: the same three steps probe runs, with core 0
    // (`v3d->cores` = 1 after probe). Infallible, as upstream's.
    power_resume_tail(bound, &core_bank, &crate::perfmon::CorePctr::new(&*core_acc), &hub_bank, V3dCores::One);

    crate::drm::V3D_RESUME_FULL.fetch_add(1, Ordering::Relaxed);
    dev_verbose!(bound, "pigra-v3d: runtime_resume — SMS recovered to IDLE\n");
    0
}

/// runtime_suspend callback. Mirrors upstream `v3d_power_suspend`
/// (7.2 v3d_power.c:47-73) in order:
///
/// ```text
/// v3d_irq_disable(v3d);
/// v3d_clean_caches(v3d);
/// v3d_idle_axi(v3d, 0);
/// v3d_idle_gca(v3d);                    // no-op for ver >= 41 (Pi 5)
/// ret = v3d_suspend_sms(v3d);
/// if (ret) {
///     V3D_WRITE(V3D_GMP_CFG, ~STOP_REQ); // unwind idle_axi's STOP_REQ
///     v3d_irq_enable(v3d);
///     return ret;                        // propagate errno up
/// }
/// clk_disable_unprepare(v3d->clk);
/// ```
///
/// The steps before the power-off are needed: dirty L2T lines and pending TMU
/// write-combiner stores are lost when the domain gates, and in-flight AXI
/// transactions would be cut.
///
/// `v3d_idle_gca` is not mirrored: it returns immediately for
/// `ver >= V3D_GEN_41` (v3d_gem.c:65-68).
///
/// `clk_disable_unprepare` (`:72`) is the last step below, on the success path
/// only; the HW sequence is [`runtime_suspend_clocked`].
///
/// # Safety
/// `dev` is the platform_device's `struct device *`, valid for the callback
/// duration per pm_runtime contract.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_v3d_runtime_suspend_impl(dev: *mut bindings::device) -> c_int {
    if dev.is_null() {
        // Unnegated on purpose, see `pigra_v3d_runtime_resume_impl`.
        return EINVAL.to_errno();
    }

    // SAFETY: caller (pm_runtime framework) guarantees dev validity.
    let device: &Device = unsafe { Device::from_raw(dev) };
    // SAFETY: pm_runtime callback runs while the device is bound.
    let bound: &Device<Bound> = unsafe { device.as_bound() };

    let rc = runtime_suspend_clocked(bound);
    if rc == 0 {
        // v3d_power.c:72: `clk_disable_unprepare(v3d->clk)`, reached only
        // once the SMS is in POWER_OFF (`:63-70` return before it otherwise).
        // Also after the body's early `return 0`s (banks not bound / revoked):
        // the PM core marks the device suspended after any successful
        // callback, so each of them gives back the enable the preceding
        // resume took. Our enable count on `fw-clk-v3d` is therefore 1 exactly
        // while the device is runtime-active.
        let raw_clk = V3D_CLK.load(Ordering::Acquire);
        if !raw_clk.is_null() {
            // SAFETY: as in `pigra_v3d_runtime_resume_impl` (`V3D_CLK`'s
            // contract); null only before probe published it or after
            // teardown reclaimed it, and no resume can have enabled it then.
            unsafe { &*raw_clk }.disable_unprepare();
        }
    }
    rc
}

/// The HW sequence of `v3d_power_suspend` before `clk_disable_unprepare`
/// (`v3d_power.c:55-70`). Returns 0 or the negative errno the PM core
/// receives; on an errno the device stays active and keeps its clock.
fn runtime_suspend_clocked(bound: &Device<Bound>) -> c_int {
    // Load all three banks up front. HUB and CORE are needed for irq +
    // cache::clean + idle_axi; SMS is needed for tee::power_off. Missing or
    // revoked banks mean the device is unbinding: return 0 so the PM core can
    // complete its own teardown.
    let raw_c = V3D_CORE_DEVRES.load(Ordering::Acquire);
    let raw_h = V3D_HUB_DEVRES.load(Ordering::Acquire);
    let raw_s = V3D_SMS_DEVRES.load(Ordering::Acquire);
    if raw_c.is_null() || raw_h.is_null() || raw_s.is_null() {
        pr_verbose!("pigra-v3d: runtime_suspend — banks not yet bound\n");
        return 0;
    }
    // SAFETY (all three): published by probe via KBox::into_raw, cleared and
    // freed by the teardown only after its final suspend, past which no
    // suspend callback runs. Same argument as `runtime_resume_clocked` above.
    let core_arc: &Arc<CoreDevres> = unsafe { &*raw_c };
    let hub_arc: &Arc<HubDevres> = unsafe { &*raw_h };
    let sms_arc: &Arc<SmsDevres> = unsafe { &*raw_s };
    let core_acc = match (*core_arc).access(bound) {
        Ok(io) => io,
        Err(_) => return 0,
    };
    let hub_acc = match (*hub_arc).access(bound) {
        Ok(io) => io,
        Err(_) => return 0,
    };
    let sms_acc = match (*sms_arc).access(bound) {
        Ok(io) => io,
        Err(_) => return 0,
    };
    let core_bank = KernelBank::new(&*core_acc);
    let hub_bank = KernelBank::new(&*hub_acc);
    let sms_bank = KernelBank::new(&*sms_acc);
    let ver = crate::pigra_regs::V3D_GEN_71;

    // 0. `v3d_perfmon_suspend` (7.4 `v3d_power.c:53`): the active perfmon's
    //    counters captured and the file disarmed; `active` stays for the
    //    resume.
    crate::perfmon::suspend(&crate::perfmon::CorePctr::new(&*core_acc));

    // 1. `v3d_irq_disable` (7.4 `v3d_power.c:55`, `v3d_irq.c:323-345`),
    //    whole: mask, `synchronize_irq`, clear, then the OOM work cancelled
    //    ([`irq_disable`]).
    irq_disable(&hub_bank, &core_bank);

    // 2. `v3d_clean_caches`: flushes the L2T write-back queue and drains the
    //    TMU write-combiner. Under `V3D_CACHE_LOCK`, upstream's
    //    `cache_clean_lock` (v3d_gem.c:236): a concurrent
    //    `cache::invalidate` from a submit path must not confuse the poll for
    //    completion.
    if let Err(e) = crate::drm::with_cache_lock(|| {
        crate::mirror::cache::clean(&core_bank, crate::drm::PIGRA_V3D_RESET_MAX_ITERS)
    }) {
        dev_err!(
            bound,
            "pigra-v3d: runtime_suspend — cache::clean failed: {:?}\n",
            e
        );
        // Continue: upstream's `v3d_clean_caches` is a `void`, so a failed
        // clean does not block the suspend.
    }

    // 3. `v3d_idle_axi(v3d, 0)`: writes `GMP_CFG = STOP_REQ` and polls
    //    `GMP_STATUS` until the outstanding-transaction counts and
    //    `CFG_BUSY` drain. A timeout is logged and the suspend goes on, as
    //    upstream's `DRM_ERROR` (v3d_gem.c:49).
    if let Err(e) = crate::mirror::gmp::idle_axi(&hub_bank, crate::drm::PIGRA_V3D_RESET_MAX_ITERS) {
        dev_err!(
            bound,
            "pigra-v3d: runtime_suspend — gmp::idle_axi failed: {:?}\n",
            e
        );
    }

    // `v3d_idle_gca` is a no-op on ver >= V3D_GEN_41 (v3d_gem.c:65-68).

    // 4. `v3d_suspend_sms`: the SMS `POWER_OFF` transition. On failure, undo
    //    the GMP `STOP_REQ` from step 3, re-enable IRQs, and propagate the
    //    errno so the PM core keeps the device active (7.2
    //    v3d_power.c:64-70).
    if let Err(e) = tee::power_off(&sms_bank, crate::drm::PIGRA_V3D_RESET_MAX_ITERS) {
        // Upstream's "Failed to power off SMS" (`v3d_power.c:40`), counted in
        // `V3D_TEE_POWER_OFF_FAIL` (`counters` debugfs).
        crate::drm::V3D_TEE_POWER_OFF_FAIL.fetch_add(1, Ordering::Relaxed);
        dev_err!(
            bound,
            "[drm] *ERROR* Failed to power off SMS ({:?})\n", // v3d_power.c:40
            e
        );
        crate::mirror::gmp::clear_stop_req(&hub_bank);
        irq::enable(&hub_bank, &core_bank, ver);
        return ETIMEDOUT.to_errno();
    }

    // 5. Success. `clk_disable_unprepare(v3d->clk)` (7.2 v3d_power.c:72)
    //    follows in `pigra_v3d_runtime_suspend_impl`.
    0
}

/// Teardown's share of the clock contract (deviation DEV-115).
/// `crate::drm::teardown_device` calls it only when its final synchronous
/// suspend left the device runtime-active: the callback failed
/// (`v3d_power.c:63-70`), an earlier failure left `runtime_error` set, or a
/// usage count is still held (`power/control` = `on`). The enable taken by the
/// last resume is then still held (`V3D_CLK`'s contract). If teardown only
/// dropped the handle, the page table and scratch page would be freed under a
/// clocked V3D: a bus error and a watchdog reset. Later `pm_runtime_reinit`
/// would mark the device suspended without a callback (7.2 `dd.c:607`,
/// `runtime.c:1874-1875`), so the next bind would start one enable too high
/// and `fw-clk-v3d` would never gate again. Upstream's remove ignores the
/// failed suspend and frees both anyway (`v3d_drv.c:476-484`).
///
/// First the suspend callback's step 1, `v3d_irq_disable` ([`irq_disable`],
/// 7.4 `v3d_irq.c:323-345`, the OOM work's cancel included).
/// A failed suspend re-enabled the IRQs (`v3d_power.c:68`), the handlers stay
/// registered until the driver data drops, and a handler that reads an
/// unclocked V3D raises an SError. Then `clk_disable_unprepare`
/// (`v3d_power.c:72`). After that the PM core still records the device as
/// active, but no callback can run before `pm_runtime_reinit`, barring a
/// `power/control` write that races the unbind. A suspend is refused
/// (`runtime_error`, or the usage count). A resume of an active device returns
/// 1 without a callback (`rpm_resume`). Teardown also unpublishes `V3D_CLK`
/// next.
pub(crate) fn gate_clock_left_enabled(pm_dev: *mut bindings::device) {
    let raw_c = V3D_CORE_DEVRES.load(Ordering::Acquire);
    let raw_h = V3D_HUB_DEVRES.load(Ordering::Acquire);
    // Null only on a failed probe that stopped before the core/hub stash. Its
    // IRQ registrations are freed before its unwind runs (`ProbeUnwind` drops
    // last), so no handler is left to read the gated block.
    if !raw_c.is_null() && !raw_h.is_null() {
        // SAFETY: `pm_dev` is the device `teardown_device` was given. On
        // unbind that is `post_unbind_rust`, before devres is released; on a
        // failed probe it is probe's own device. Either way it is still bound.
        let device: &Device = unsafe { Device::from_raw(pm_dev) };
        // SAFETY: as above.
        let bound: &Device<Bound> = unsafe { device.as_bound() };
        // SAFETY: same lifetime argument as in `runtime_resume_clocked`;
        // teardown unpublishes both statics only after this call.
        let core_arc: &Arc<CoreDevres> = unsafe { &*raw_c };
        // SAFETY: as above.
        let hub_arc: &Arc<HubDevres> = unsafe { &*raw_h };
        if let (Ok(core_acc), Ok(hub_acc)) = ((*core_arc).access(bound), (*hub_arc).access(bound)) {
            let core_bank = KernelBank::new(&*core_acc);
            let hub_bank = KernelBank::new(&*hub_acc);
            irq_disable(&hub_bank, &core_bank);
        }
    }
    let raw_clk = V3D_CLK.load(Ordering::Acquire);
    if !raw_clk.is_null() {
        // SAFETY: `V3D_CLK`'s contract: teardown reclaims it only after this
        // call.
        unsafe { &*raw_clk }.disable_unprepare();
    }
}
