// SPDX-License-Identifier: GPL-2.0
//
// pm_runtime shim for pigra_v3d: int-returning C forwarders callable from
// Rust. The kernel has no Rust bindings for runtime PM (checked in 7.4).
//
// Entry points (no EXPORT_SYMBOL_GPL — same-module linkage only):
//
//   pigra_v3d_devm_pm_runtime_enable()      — register devres auto-cleanup
//   pigra_v3d_pm_runtime_resume_and_get()   — power on + take refcount
//   pigra_v3d_pm_runtime_set_autosuspend_delay() — set idle-suspend delay
//   pigra_v3d_pm_runtime_use_autosuspend()  — enable autosuspend mode
//   pigra_v3d_pm_runtime_mark_last_busy()   — update last-activity timestamp
//   pigra_v3d_pm_runtime_put_autosuspend()  — release refcount (autosuspend)
//   pigra_v3d_pm_runtime_suspend()          — synchronous suspend
//   pigra_v3d_pm_runtime_status_suspended() — read the runtime PM status
//
// Mirrors upstream probe bracket at:
//   7.2 v3d_drv.c:388-392  (enable + get)
//   7.4 v3d_drv.c:439-440  (autosuspend config)
//   7.2 v3d_drv.c:450-451  (mark_last_busy + put)
//   7.2 v3d_drv.c:476      (suspend in remove)
// And per-job bracket at:
//   7.2 v3d_submit.c:285   (resume_and_get)
//   7.2 v3d_submit.c:152   (put_autosuspend)
//
// The Pi 5 DT binds V3D to
// `power-domains = <&pm BCM2835_POWER_DOMAIN_GRAFX_V3D>`, so genpd's
// power_on/power_off fire on pm_runtime resume/suspend, and the runtime PM
// callbacks (pm_ops_shim.c, runtime_ops.rs) run upstream's v3d_power_suspend /
// v3d_power_resume around them. A job's reference is taken by its first run
// and put by its free (sched_shim.c, DEV-7).
//
// Return-value convention:
//   Functions wrapping void kernel APIs return 0 (uniform int FFI contract).
//   Functions wrapping int-returning kernel APIs return the result directly.
//
// Forward declarations — avoids -Wmissing-prototypes warnings that Kbuild
// enables for out-of-tree modules.

#include <linux/pm_runtime.h>
#include <linux/device.h>

int pigra_v3d_devm_pm_runtime_enable(struct device *dev);
int pigra_v3d_pm_runtime_resume_and_get(struct device *dev);
int pigra_v3d_pm_runtime_get_if_active(struct device *dev);
int pigra_v3d_pm_runtime_set_autosuspend_delay(struct device *dev, int delay);
int pigra_v3d_pm_runtime_use_autosuspend(struct device *dev);
int pigra_v3d_pm_runtime_mark_last_busy(struct device *dev);
int pigra_v3d_pm_runtime_put_autosuspend(struct device *dev);
int pigra_v3d_pm_runtime_suspend(struct device *dev);
int pigra_v3d_pm_runtime_put_sync_suspend(struct device *dev);
int pigra_v3d_pm_runtime_status_suspended(struct device *dev);

// pigra_v3d_devm_pm_runtime_enable — enable pm_runtime with devres cleanup.
// devm_pm_runtime_enable installs a devres action that calls pm_runtime_disable
// automatically on device unbind, so no explicit disable is needed in
// PinnedDrop unless ordering must be overridden.
// Mirrors upstream v3d_drv.c:388.
int pigra_v3d_devm_pm_runtime_enable(struct device *dev)
{
	return devm_pm_runtime_enable(dev);
}

// pigra_v3d_pm_runtime_resume_and_get — power on the device and take a
// pm_runtime refcount. Returns 0 on success, negative errno on failure.
// Called at probe (v3d_drv.c:392) and at a job's first run (v3d_submit.c:285).
int pigra_v3d_pm_runtime_resume_and_get(struct device *dev)
{
	return pm_runtime_resume_and_get(dev);
}

// pigra_v3d_pm_runtime_get_if_active — take a pm_runtime refcount only if the
// device is already active; never resumes it. Returns pm_runtime_get_if_active
// unchanged (7.2 drivers/base/power/runtime.c:1228-1249): 1 if the ref was
// taken; 0 if the device was not active (no ref); -EINVAL if runtime PM is
// disabled (no ref either). Callers test `== 0`, upstream's `!ret`
// (v3d_perfmon.c:279, v3d_mmu.c:75), so -EINVAL is let through as upstream
// lets it through. Without CONFIG_PM_SLEEP runtime PM is never disabled while
// a caller can run: probe enables it before V3D_DEVICE_PTR is published, and
// teardown clears that pointer before devm disables it. With CONFIG_PM_SLEEP
// the system-sleep pair runs pm_runtime_force_suspend, which disables runtime
// PM first (runtime.c:2015); a caller in that window gets -EINVAL, goes on to
// MMIO on a powered-down V3D, and then puts a reference it never took
// (usage-count underflow). Upstream has the same window.
//
// This is the guard upstream puts around the performance-counter capture in
// v3d_perfmon_stop (v3d_perfmon.c:279-280): if the device is suspended it
// skips the capture entirely (`goto out_clear`) rather than reading the PCTR
// registers of a powered-down block. Those reads return zero, and writing that
// zero back into the running totals would destroy them. Resuming instead of
// skipping would be wrong too: the counter file does not survive the power
// domain going off, so there is nothing left to capture.
int pigra_v3d_pm_runtime_get_if_active(struct device *dev)
{
	return pm_runtime_get_if_active(dev);
}

// pigra_v3d_pm_runtime_set_autosuspend_delay — set the idle-to-suspend delay.
// pm_runtime_set_autosuspend_delay is void; wrap to return 0 for uniform FFI.
// Mirrors upstream 7.4 v3d_drv.c:439 (`pm_runtime_set_autosuspend_delay(dev, 50)`).
int pigra_v3d_pm_runtime_set_autosuspend_delay(struct device *dev, int delay)
{
	pm_runtime_set_autosuspend_delay(dev, delay);
	return 0;
}

// pigra_v3d_pm_runtime_use_autosuspend — switch V3D to autosuspend mode.
// pm_runtime_use_autosuspend is void; wrap to return 0 for uniform FFI.
// Mirrors upstream v3d_drv.c:440.
int pigra_v3d_pm_runtime_use_autosuspend(struct device *dev)
{
	pm_runtime_use_autosuspend(dev);
	return 0;
}

// pigra_v3d_pm_runtime_mark_last_busy — update last-activity timestamp so
// the autosuspend timer starts from now.
// pm_runtime_mark_last_busy is void; wrap to return 0 for uniform FFI.
// Mirrors upstream v3d_drv.c:450 and v3d_submit.c:152 (via v3d_pm_runtime_put).
int pigra_v3d_pm_runtime_mark_last_busy(struct device *dev)
{
	pm_runtime_mark_last_busy(dev);
	return 0;
}

// pigra_v3d_pm_runtime_put_autosuspend — decrement pm_runtime refcount,
// scheduling autosuspend after the configured delay if count reaches zero.
// Returns the pm_runtime_put_autosuspend result directly.
// Mirrors upstream v3d_drv.c:451 and v3d_submit.c:152 (via v3d_pm_runtime_put).
int pigra_v3d_pm_runtime_put_autosuspend(struct device *dev)
{
	return pm_runtime_put_autosuspend(dev);
}

// pigra_v3d_pm_runtime_suspend — synchronously suspend the device.
// Called from PinnedDrop (mirrors v3d_drv.c:476 in v3d_platform_drm_remove)
// to trigger genpd power_off (BCM2835_POWER_DOMAIN_GRAFX_V3D) before unbind.
// Returns the pm_runtime_suspend result directly.
int pigra_v3d_pm_runtime_suspend(struct device *dev)
{
	return pm_runtime_suspend(dev);
}

// pigra_v3d_pm_runtime_put_sync_suspend — drop the usage count and suspend
// synchronously. Called from the probe unwind (via teardown_device) when a
// probe fails after pm_runtime_resume_and_get: mirrors upstream's `runtime_pm_put:` label (v3d_drv.c:457-458).
int pigra_v3d_pm_runtime_put_sync_suspend(struct device *dev)
{
	return pm_runtime_put_sync_suspend(dev);
}

// pigra_v3d_pm_runtime_status_suspended — non-zero iff the runtime PM status
// is RPM_SUSPENDED (pm_runtime_status_suspended, include/linux/pm_runtime.h:
// 183-186). teardown_device reads it after the final suspend.
// The runtime PM callbacks own the V3D clock enable, which is held exactly
// while this returns 0. Upstream has no such read: its remove ignores a
// failed pm_runtime_suspend (v3d_drv.c:476).
int pigra_v3d_pm_runtime_status_suspended(struct device *dev)
{
	return pm_runtime_status_suspended(dev);
}
