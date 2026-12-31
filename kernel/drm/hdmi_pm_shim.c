// SPDX-License-Identifier: GPL-2.0

/*
 * The `pigra-hdmi` platform driver, owner of the runtime PM of the BCM2712 HDMI
 * devices. A bare line number is one of vc4_hdmi.c, Linux 7.4.0.
 *
 * Upstream: vc4_hdmi_driver (:3562-3570) binds brcm,bcm2712-hdmi0/1
 * (:3547-3548), its probe is component_add (:3397-3400), and its dev_pm_ops
 * hold the two runtime callbacks (:3552-3560), which reach the bind's `struct
 * vc4_hdmi` through drvdata (:3180, :3197, set at :3284). Here the probe
 * allocates only what the callbacks need from the HDMI device itself, its
 * instance and its hw_lock (:3281), and never defers. The clocks and banks the
 * callbacks drive are module statics of pigra_drm's bind, and runtime PM is
 * enabled only inside that bind (driver.rs), after they are published and
 * until just before they are cleared, so a callback always finds them.
 *
 * In C because Linux 7.4 has no Rust abstraction of dev_pm_ops, and the Rust
 * platform driver adapter owns drvdata itself (rust/kernel/platform.rs:109,
 * device.rs:207-211). The callbacks call into hdmi_pm.rs; this file writes no
 * register.
 *
 * Differences from upstream: suppress_bind_attrs (deviation DEV-118: a sysfs
 * unbind of an HDMI device under a bound pigra_drm would run
 * pm_runtime_get_sync in __device_release_driver, drivers/base/dd.c:1332,
 * before anything releases its users) and the driver name `pigra-hdmi`
 * (deviation DEV-122).
 */

#include <linux/atomic.h>
#include <asm/barrier.h>
#include <linux/device.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "../common/verbose.h"
#include "hdmi_pm_shim.h"

#define PIGRA_HDMI_DRV_NAME	"pigra-hdmi"

/* The callbacks' state on the HDMI device (devm, so it lives exactly as long
 * as this driver's bind of that device: from module load to module unload, as
 * the driver cannot be unbound through sysfs, deviation DEV-118). */
struct pigra_hdmi_dev {
	struct device *dev;
	u32 instance;
	/* upstream vc4_hdmi->hw_lock (:3281); one per HDMI device */
	spinlock_t hw_lock;
};

/* HDMI@instance's state while pigra-hdmi is bound to it; NULL otherwise. */
static struct pigra_hdmi_dev *pigra_hdmi_devs[PIGRA_HDMI_PM_INSTANCES];

static const u32 pigra_hdmi_instance_ids[PIGRA_HDMI_PM_INSTANCES] = { 0, 1 };

static struct pigra_hdmi_dev *pigra_hdmi_dev_of(u32 instance)
{
	if (instance >= PIGRA_HDMI_PM_INSTANCES)
		return NULL;
	return smp_load_acquire(&pigra_hdmi_devs[instance]);
}

/* vc4_hdmi_runtime_suspend (:3178-3193), body in Rust. */
static int pigra_hdmi_runtime_suspend(struct device *dev)
{
	struct pigra_hdmi_dev *hd = dev_get_drvdata(dev);	/* :3180 */

	return pigra_hdmi_rs_runtime_suspend(hd->instance);
}

/* vc4_hdmi_runtime_resume (:3195-3254), body in Rust. */
static int pigra_hdmi_runtime_resume(struct device *dev)
{
	struct pigra_hdmi_dev *hd = dev_get_drvdata(dev);	/* :3197 */

	return pigra_hdmi_rs_runtime_resume(hd->instance);
}

/* vc4_hdmi_pm_ops (:3552-3560), the runtime callbacks only: no system sleep. */
static const struct dev_pm_ops pigra_hdmi_pm_ops = {
	SET_RUNTIME_PM_OPS(pigra_hdmi_runtime_suspend,
			   pigra_hdmi_runtime_resume,
			   NULL)
};

static int pigra_hdmi_probe(struct platform_device *pdev)
{
	const u32 *instance = of_device_get_match_data(&pdev->dev);
	struct pigra_hdmi_dev *hd;

	if (!instance || *instance >= PIGRA_HDMI_PM_INSTANCES)
		return -EINVAL;
	hd = devm_kzalloc(&pdev->dev, sizeof(*hd), GFP_KERNEL);
	if (!hd)
		return -ENOMEM;
	hd->dev = &pdev->dev;
	hd->instance = *instance;
	spin_lock_init(&hd->hw_lock);				/* :3281 */
	dev_set_drvdata(&pdev->dev, hd);			/* :3284 */
	smp_store_release(&pigra_hdmi_devs[hd->instance], hd);
	pigra_verbose(dev_info, &pdev->dev,
		      "pigra-drm: HDMI%u bound to %s (runtime PM owner)\n",
		      hd->instance, PIGRA_HDMI_DRV_NAME);
	return 0;
}

static void pigra_hdmi_remove(struct platform_device *pdev)
{
	struct pigra_hdmi_dev *hd = platform_get_drvdata(pdev);

	/* pigra_drm's bind owns runtime PM and is gone before this driver is
	 * unregistered (mod_main.rs field order); the enable is the devm of
	 * vc4_hdmi_bind (vc4_hdmi.c:3336), undone with the bind. */
	WARN(pm_runtime_enabled(&pdev->dev),
	     "pigra-drm: HDMI%u removed with runtime PM still enabled (module order broken)\n",
	     hd->instance);
	smp_store_release(&pigra_hdmi_devs[hd->instance], NULL);
}

/* vc4_hdmi_dt_match, BCM2712 rows (:3547-3548). */
static const struct of_device_id pigra_hdmi_dt_match[] = {
	{ .compatible = "brcm,bcm2712-hdmi0", .data = &pigra_hdmi_instance_ids[0] },
	{ .compatible = "brcm,bcm2712-hdmi1", .data = &pigra_hdmi_instance_ids[1] },
	{}
};

static struct platform_driver pigra_hdmi_driver = {
	.probe = pigra_hdmi_probe,
	.remove = pigra_hdmi_remove,
	.driver = {
		.name = PIGRA_HDMI_DRV_NAME,			/* deviation DEV-122 */
		.of_match_table = pigra_hdmi_dt_match,
		.pm = &pigra_hdmi_pm_ops,
		.suppress_bind_attrs = true,			/* deviation DEV-118 */
	},
};

int pigra_drm_hdmi_driver_register(void)
{
	return platform_driver_register(&pigra_hdmi_driver);
}

void pigra_drm_hdmi_driver_unregister(void)
{
	platform_driver_unregister(&pigra_hdmi_driver);
}

int pigra_hdmi_check_bound(struct device *probing, struct device *hdmi,
			   u32 instance)
{
	const struct device_driver *drv;
	struct pigra_hdmi_dev *hd;

	if (instance >= PIGRA_HDMI_PM_INSTANCES)
		return -EINVAL;
	/* Under the device lock a probe of @hdmi has finished: a set driver
	 * means a completed bind (drivers/base/dd.c:682 sets it before the
	 * probe, device_unbind_cleanup clears it again on a failure, :747,
	 * :602). */
	device_lock(hdmi);
	drv = hdmi->driver;
	device_unlock(hdmi);
	if (!drv)
		return dev_err_probe(probing, -EPROBE_DEFER,
				     "pigra-drm: HDMI%u not bound to %s yet\n",
				     instance, PIGRA_HDMI_DRV_NAME);
	if (drv != &pigra_hdmi_driver.driver) {
		dev_err(probing, "pigra-drm: HDMI%u is bound to %s, not %s\n",
			instance, drv->name, PIGRA_HDMI_DRV_NAME);
		return -EBUSY;
	}
	hd = pigra_hdmi_dev_of(instance);
	if (!hd || hd->dev != hdmi) {
		dev_err(probing, "pigra-drm: HDMI%u bound to %s without its state\n",
			instance, PIGRA_HDMI_DRV_NAME);
		return -EINVAL;
	}
	return 0;
}

bool pigra_hdmi_present(u32 instance)
{
	return pigra_hdmi_dev_of(instance) != NULL;
}

/* Every get of an HDMI reference: vc4_hdmi.c:1504 (pre_crtc_configure),
 * :419 (detect), :2719 (CEC enable), :160 (debugfs), :3344 (bind),
 * vc4_crtc.c:612 (boot disable). */
int pigra_hdmi_pm_get(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	if (!hd)
		return -ENODEV;
	pigra_hdmi_rs_note_get(instance);
	return pm_runtime_resume_and_get(hd->dev);		/* vc4_hdmi.c:1504 */
}

/* vc4_hdmi.c:964 (powerdown), :438, :2796, :171, :1594; asynchronous. */
void pigra_hdmi_pm_put(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	if (hd)
		pm_runtime_put(hd->dev);			/* vc4_hdmi.c:964 */
}

/* vc4_hdmi.c:3383 / :3388: the bind's put, synchronous. */
int pigra_hdmi_pm_put_sync(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	if (!hd)
		return -ENODEV;
	return pm_runtime_put_sync(hd->dev);			/* vc4_hdmi.c:3383 */
}

/*
 * Deviation DEV-119: upstream's unbind leaves an HDMI with a lit output
 * active and its pending suspend is cancelled by pm_runtime_disable
 * (vc4_hdmi.c:3336 devm, drivers/base/power/runtime.c:1429-1440). Here the
 * suspend is run (or waited for) before the disable.
 */
bool pigra_hdmi_pm_unbind_suspend(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);
	int ret;

	if (!hd)
		return true;
	ret = pm_runtime_suspend(hd->dev);		/* deviation DEV-119 */
	if (pm_runtime_status_suspended(hd->dev))	/* deviation DEV-119 */
		return true;
	pr_err("pigra-drm: HDMI%u still active at unbind (usage=%d, suspend rc=%d)\n",
	       instance, atomic_read(&hd->dev->power.usage_count), ret);
	return false;
}

/* Fallback of deviation DEV-119, after pm_runtime_disable: the suspend body ran
 * by hand (hdmi_pm.rs), so the core's status follows it. */
void pigra_hdmi_pm_set_suspended(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);
	int ret;

	if (!hd)
		return;
	ret = pm_runtime_set_suspended(hd->dev);		/* deviation DEV-119 */
	if (ret)
		pr_err("pigra-drm: HDMI%u pm_runtime_set_suspended failed: %d\n",
		       instance, ret);
}

bool pigra_hdmi_hw_lock(u32 instance, unsigned long *flags)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	if (!hd)
		return false;
	spin_lock_irqsave(&hd->hw_lock, *flags);
	return true;
}

void pigra_hdmi_hw_unlock(u32 instance, unsigned long flags)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	if (hd)
		spin_unlock_irqrestore(&hd->hw_lock, flags);
}

spinlock_t *pigra_hdmi_hw_lock_ptr(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	return hd ? &hd->hw_lock : NULL;
}

/* The words of runtime_status_show (drivers/base/power/sysfs.c:149-177). */
const char *pigra_hdmi_rpm_status(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);
	struct dev_pm_info *p;

	if (!hd)
		return "none";
	p = &hd->dev->power;
	/* A diagnostic read without power.lock, like the one of sysfs (a
	 * bitfield: no READ_ONCE). */
	if (p->runtime_error)
		return "error";
	if (p->disable_depth)
		return "unsupported";
	switch (READ_ONCE(p->runtime_status)) {
	case RPM_SUSPENDED:
		return "suspended";
	case RPM_SUSPENDING:
		return "suspending";
	case RPM_RESUMING:
		return "resuming";
	case RPM_ACTIVE:
		return "active";
	default:
		return "invalid";
	}
}

int pigra_hdmi_rpm_usage(u32 instance)
{
	struct pigra_hdmi_dev *hd = pigra_hdmi_dev_of(instance);

	return hd ? atomic_read(&hd->dev->power.usage_count) : -1;
}
