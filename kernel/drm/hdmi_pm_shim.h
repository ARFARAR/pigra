/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_DRM_HDMI_PM_SHIM_H
#define PIGRA_DRM_HDMI_PM_SHIM_H

#include <linux/spinlock_types.h>
#include <linux/types.h>

struct device;

#define PIGRA_HDMI_PM_INSTANCES	2	/* HDMI0, HDMI1 */

/*
 * The `pigra-hdmi` platform driver on brcm,bcm2712-hdmi0/1: it owns the HDMI
 * devices' drvdata and their runtime-PM callbacks (vc4_hdmi_pm_ops,
 * vc4_hdmi.c:3552-3560). Registered once per module, before the HVS driver
 * (mod_main.rs); 0 / -errno.
 */
int pigra_drm_hdmi_driver_register(void);
void pigra_drm_hdmi_driver_unregister(void);

/*
 * First step of pigra_drm's probe: 0 when @hdmi is bound to pigra-hdmi as
 * HDMI@instance; -EPROBE_DEFER (recorded with dev_err_probe on @probing) when
 * it is not bound yet; -EBUSY (dev_err) when another driver holds it, for
 * example vc4_hdmi.
 */
int pigra_hdmi_check_bound(struct device *probing, struct device *hdmi,
			   u32 instance);

/* Whether HDMI@instance has a device bound to pigra-hdmi. */
bool pigra_hdmi_present(u32 instance);

/*
 * Runtime-PM references on HDMI@instance's device, the calls of
 * vc4_hdmi.c:1504 / :964 / :419 / :438 / :2719 / :2796 / :160 / :171 / :3344 /
 * :3383. -ENODEV when the instance has no pigra-hdmi device.
 */
int pigra_hdmi_pm_get(u32 instance);
void pigra_hdmi_pm_put(u32 instance);
int pigra_hdmi_pm_put_sync(u32 instance);

/*
 * Unbind (deviation DEV-119): a synchronous runtime suspend; true when the
 * device is suspended after it, false (logged) otherwise.
 * pigra_hdmi_pm_set_suspended is the fallback: it marks a device whose runtime
 * PM is already disabled as suspended.
 */
bool pigra_hdmi_pm_unbind_suspend(u32 instance);
void pigra_hdmi_pm_set_suspended(u32 instance);

/*
 * The HDMI device's hw_lock (upstream vc4_hdmi->hw_lock, vc4_hdmi.c:3281): the
 * runtime callbacks, the CEC paths and every RAM_PACKET_CONFIG section take it.
 * lock returns false (nothing locked) when the instance has no pigra-hdmi
 * device. The pointer form is for the CEC adapter, whose hard IRQ handlers take
 * it with spin_lock.
 */
bool pigra_hdmi_hw_lock(u32 instance, unsigned long *flags);
void pigra_hdmi_hw_unlock(u32 instance, unsigned long flags);
spinlock_t *pigra_hdmi_hw_lock_ptr(u32 instance);

/*
 * For the HDMI_PM line of hvs_dump: the runtime_status word of sysfs and the
 * usage count (sysfs has it only with CONFIG_PM_ADVANCED_DEBUG). "none" / -1
 * without a device.
 */
const char *pigra_hdmi_rpm_status(u32 instance);
int pigra_hdmi_rpm_usage(u32 instance);

/* Rust side (hdmi_pm.rs): the callback bodies and the get counter. */
int pigra_hdmi_rs_runtime_suspend(u32 instance);
int pigra_hdmi_rs_runtime_resume(u32 instance);
void pigra_hdmi_rs_note_get(u32 instance);

#endif
