// SPDX-License-Identifier: GPL-2.0
//
// Runtime PM of the HEVC decoder. rust/kernel has no runtime PM binding and
// its platform driver no .pm field, so the dev_pm_ops and the pm_runtime_*
// inlines are reached from here; power.rs holds the logic and the callbacks.
//
// The callbacks take no state from drvdata: the Rust driver core sets it only
// after probe returns, and owns it. They use what probe published before it
// called pigra_hevc_pm_start().

#include <linux/device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>

int pigra_hevc_pm_start(struct device *dev);
int pigra_hevc_pm_get(struct device *dev);
void pigra_hevc_pm_get_noresume(struct device *dev);
void pigra_hevc_pm_put(struct device *dev);
int pigra_hevc_pm_stop(struct device *dev, unsigned int refs);
void pigra_hevc_pm_set_suspended(struct device *dev);

int pigra_hevc_rs_runtime_suspend(struct device *dev);
int pigra_hevc_rs_runtime_resume(struct device *dev);

// The runtime half of hevc_d_pm_ops (hevc_d.c:378-381).
static const struct dev_pm_ops pigra_hevc_pm_ops = {
	RUNTIME_PM_OPS(pigra_hevc_rs_runtime_suspend,
		       pigra_hevc_rs_runtime_resume, NULL)
};

// End of hevc_d_hw_probe (hevc_d_hw.c:462-465), for a device that is powered
// on. dev->driver is shared by every device of the driver; there is one.
int pigra_hevc_pm_start(struct device *dev)
{
	int ret;

	dev->driver->pm = pm_ptr(&pigra_hevc_pm_ops);
	ret = pm_runtime_set_active(dev);
	if (ret)
		return ret;
	pm_runtime_enable(dev);
	return 0;
}

// hevc_d_hw_pm_get (hevc_d_hw.c:366).
int pigra_hevc_pm_get(struct device *dev)
{
	return pm_runtime_resume_and_get(dev);
}

// One more reference while another one keeps the device active.
void pigra_hevc_pm_get_noresume(struct device *dev)
{
	pm_runtime_get_noresume(dev);
}

// hevc_d_hw_pm_put (hevc_d_hw.c:374): the suspend runs asynchronously.
void pigra_hevc_pm_put(struct device *dev)
{
	pm_runtime_put(dev);
}

// First half of hevc_d_hw_remove (hevc_d_hw.c:476-477): no callback runs once
// this returns, and a non-zero return means the device is still powered.
// `refs` are the references the bind still holds. Nothing resets the usage
// count between two binds, so they are dropped here.
int pigra_hevc_pm_stop(struct device *dev, unsigned int refs)
{
	pm_runtime_disable(dev);
	while (refs--)
		pm_runtime_put_noidle(dev);
	return !pm_runtime_status_suspended(dev);
}

// hevc_d_hw_remove (hevc_d_hw.c:479).
void pigra_hevc_pm_set_suspended(struct device *dev)
{
	pm_runtime_set_suspended(dev);
}
