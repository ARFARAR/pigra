// SPDX-License-Identifier: GPL-2.0
//
// pm_ops shim for pigra_v3d: hosts the dev_pm_ops struct and a setter that
// patches platform_driver->driver->pm at probe time, so our Rust extern
// callbacks fire from inside pm_runtime_resume_and_get / pm_runtime_suspend.
// It is C because Rust's platform::Driver does not expose the .pm field.
//
// Mirrors upstream (7.2 line numbers):
//   - v3d_drv.c:487-498
//     (DEFINE_RUNTIME_DEV_PM_OPS + .pm = pm_ptr(&v3d_pm_ops))
//   - v3d_power.c:47-95
//     (v3d_power_suspend / v3d_power_resume bodies)
//
// Return-value convention (matches pm_runtime_shim.c):
//   pigra_v3d_install_pm_ops: 0 on success, -EINVAL if dev->driver is NULL.

#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/device.h>
#include <linux/errno.h>

// Forward declarations.
int pigra_v3d_install_pm_ops(struct device *dev);

// Rust-side callbacks (defined in kernel/v3d/runtime_ops.rs).
// Both take *mut struct device and return int (0 = success, negative errno).
extern int pigra_v3d_runtime_resume_impl(struct device *dev);
extern int pigra_v3d_runtime_suspend_impl(struct device *dev);

// upstream's own definition, `static DEFINE_RUNTIME_DEV_PM_OPS(v3d_pm_ops,
// v3d_power_suspend, v3d_power_resume, NULL)` (v3d_drv.c:487-488): the
// runtime pair, idle NULL, and the system-sleep pair the macro adds,
// pm_runtime_force_suspend / pm_runtime_force_resume (pm_runtime.h:38-41,
// _DEFINE_DEV_PM_OPS, pm.h:371-377). The PM core does not fall back to
// pm_runtime_force_* by itself: the platform bus calls `drv->pm->suspend`
// only when set (platform.c:1264-1266). The sleep callbacks go through
// pm_sleep_ptr() and are NULL without CONFIG_PM_SLEEP.
static DEFINE_RUNTIME_DEV_PM_OPS(pigra_v3d_pm_ops,
				 pigra_v3d_runtime_suspend_impl,
				 pigra_v3d_runtime_resume_impl,
				 NULL);

// pigra_v3d_install_pm_ops: patch dev->driver->pm to point to our ops.
// Called from Rust probe (driver.rs) after pm_runtime is enabled and before
// the first pm_runtime_resume_and_get, which already needs the resume
// callback. Mirrors upstream v3d_drv.c:496 (.pm = pm_ptr(&v3d_pm_ops)).
//
// This modifies the platform_driver-wide struct device_driver,
// not a per-device copy. Safe here because our module binds a single V3D
// device (singleton) and the patch is idempotent across rebind cycles.
int pigra_v3d_install_pm_ops(struct device *dev)
{
	if (!dev || !dev->driver)
		return -EINVAL;

	dev->driver->pm = &pigra_v3d_pm_ops;
	return 0;
}
