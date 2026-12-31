// SPDX-License-Identifier: GPL-2.0
//
// Access to DT nodes other than the driver's own: MMIO and IRQ of a sibling
// node, the named clocks, device, runtime PM and reset line of an HDMI device.
//
// In C because the kernel has no Rust bindings for `of_find_compatible_node`,
// `of_address_to_resource` or `clk_get` by device. No symbol is exported: the
// Rust objects of this module call these functions through the linker.

#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "of_node_shim.h"

// Forward declarations, for -Wmissing-prototypes.
int pigra_foreign_node_acquire(const char *compatible, int reg_index,
			       struct pigra_foreign_node *out);
void pigra_foreign_node_release(struct pigra_foreign_node *node);
int pigra_foreign_irq_install(struct device_node *np, int irq_index,
			      irqreturn_t (*handler)(int, void *),
			      void *dev_id, unsigned long flags,
			      const char *name, int *out_irq);
void pigra_foreign_irq_uninstall(int irq, void *dev_id);
int  pigra_foreign_clk_get_dev(struct device *dev, const char *clk_name,
			       struct clk **out);
void pigra_foreign_clk_release(struct clk *clk);
unsigned long pigra_foreign_clk_get_rate(struct clk *clk);
int  pigra_foreign_clk_prepare_enable(struct clk *clk);
void pigra_foreign_clk_disable_unprepare(struct clk *clk);
int  pigra_foreign_clk_set_min_rate(struct clk *clk, unsigned long rate_hz);
int  pigra_foreign_node_get_device(const char *compatible, struct device **out);
void pigra_foreign_node_put_device(struct device *dev);
void pigra_drm_pm_runtime_enable(struct device *dev);
void pigra_drm_pm_runtime_disable(struct device *dev);
int  pigra_drm_claim_hvs_regs(struct device *dev);
int  pigra_drm_hdmi_reset_control_reset(unsigned int hdmi_idx);
void pigra_drm_hdmi_reset_control_put(unsigned int hdmi_idx);

// The `reg-names` entry of the register window both HDMI nodes list.
#define PIGRA_HDMI_SHARED_REG	"hd"

// See of_node_shim.h. The request half of devm_platform_ioremap_resource
// (vc4_hvs.c:2675; lib/devres.c:134-157), under its name.
int pigra_drm_claim_hvs_regs(struct device *dev)
{
	const struct resource *res;
	const char *name;

	res = platform_get_resource(to_platform_device(dev), IORESOURCE_MEM, 0);
	if (!res)
		return dev_err_probe(dev, -EINVAL, "pigra-drm: no HVS registers\n");
	name = devm_kasprintf(dev, GFP_KERNEL, "%s %s", dev_name(dev), res->name);
	if (!name)
		return -ENOMEM;
	if (!devm_request_mem_region(dev, res->start, resource_size(res), name))
		return dev_err_probe(dev, -EBUSY,
				     "can't request region for resource %pR\n", res);
	return 0;
}

// The claim of __devm_ioremap_resource (lib/devres.c:144-160), under its name:
// "<device> <resource>", the device being named by its first `reg` entry
// (of_device_make_bus_id). A node that is disabled has no device to ask.
static int pigra_foreign_node_claim(struct device_node *np,
				    const struct resource *res,
				    struct pigra_foreign_node *out)
{
	struct resource first;
	char *name;
	int ret;

	ret = of_address_to_resource(np, 0, &first);
	if (ret)
		return ret;

	name = kasprintf(GFP_KERNEL, "%llx.%pOFn %s",
			 (unsigned long long)first.start, np, res->name);
	if (!name)
		return -ENOMEM;

	if (!request_mem_region(res->start, resource_size(res), name)) {
		pr_err("pigra-drm: can't request region for resource %pR (%s)\n",
		       res, name);
		kfree(name);
		return -EBUSY;
	}

	out->start = res->start;
	out->name  = name;
	return 0;
}

int pigra_foreign_node_acquire(const char *compatible, int reg_index,
			       struct pigra_foreign_node *out)
{
	struct device_node *np;
	struct resource res;
	int ret;

	// Zero the output struct first, so that any failure path leaves it clean.
	memset(out, 0, sizeof(*out));

	// NULL, NULL: search from the tree root, no type filter. The node comes
	// with a reference that of_node_put drops.
	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np)
		return -ENODEV;

	// The reg_index-th resource (DT `reg` entry).
	ret = of_address_to_resource(np, reg_index, &res);
	if (ret) {
		of_node_put(np);
		return ret;
	}

	out->size = resource_size(&res);
	out->np   = np;  // reference dropped in pigra_foreign_node_release

	// vc4_hdmi.c:3070-3079: every window but the shared one is claimed.
	if (strcmp(res.name, PIGRA_HDMI_SHARED_REG)) {
		ret = pigra_foreign_node_claim(np, &res, out);
		if (ret)
			goto err_release;
	}

	// No clock is enabled here, see of_node_shim.h.
	out->vaddr = ioremap(res.start, resource_size(&res));
	if (!out->vaddr) {
		ret = -ENOMEM;
		goto err_release;
	}
	return 0;

err_release:
	pigra_foreign_node_release(out);
	memset(out, 0, sizeof(*out));
	return ret;
}

void pigra_foreign_node_release(struct pigra_foreign_node *node)
{
	if (!node)
		return;

	// Reverse order: iounmap, the claim, of_node_put.
	if (node->vaddr) {
		iounmap(node->vaddr);
		node->vaddr = NULL;
	}
	if (node->name) {
		release_mem_region(node->start, node->size);
		kfree(node->name);
		node->name = NULL;
	}
	if (node->np) {
		of_node_put(node->np);
		node->np = NULL;
	}
}

int pigra_foreign_irq_install(struct device_node *np, int irq_index,
			      irqreturn_t (*handler)(int, void *),
			      void *dev_id, unsigned long flags,
			      const char *name, int *out_irq)
{
	int irq;
	int ret;

	*out_irq = 0;

	// of_irq_get returns the Linux IRQ number (> 0), 0 if not found, or a
	// negative errno. Treat 0 as ENODEV (no interrupts property).
	irq = of_irq_get(np, irq_index);
	if (irq <= 0)
		return irq ? irq : -ENODEV;

	ret = request_irq(irq, handler, flags, name, dev_id);
	if (ret) {
		*out_irq = 0;
		return ret;
	}

	*out_irq = irq;
	return 0;
}

void pigra_foreign_irq_uninstall(int irq, void *dev_id)
{
	if (irq > 0)
		free_irq(irq, dev_id);
}

int pigra_foreign_clk_get_dev(struct device *dev, const char *clk_name,
			      struct clk **out)
{
	struct clk *clk;

	*out = NULL;
	if (!dev)
		return -ENODEV;

	// clk_get: the device's `clock-names` lookup; the clk holds its own
	// reference, independent of the device's.
	clk = clk_get(dev, clk_name);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	*out = clk;
	return 0;
}

void pigra_foreign_clk_release(struct clk *clk)
{
	if (clk)
		clk_put(clk);
}

unsigned long pigra_foreign_clk_get_rate(struct clk *clk)
{
	if (!clk)
		return 0;
	return clk_get_rate(clk);
}

int pigra_foreign_clk_prepare_enable(struct clk *clk)
{
	if (!clk)
		return -EINVAL;
	return clk_prepare_enable(clk);
}

void pigra_foreign_clk_disable_unprepare(struct clk *clk)
{
	if (clk)
		clk_disable_unprepare(clk);
}

int pigra_foreign_clk_set_min_rate(struct clk *clk, unsigned long rate_hz)
{
	if (!clk)
		return -EINVAL;
	return clk_set_min_rate(clk, rate_hz);
}

/*
 * pigra_foreign_node_get_device - Find a platform device by compatible string
 * and return its `struct device *`.
 *
 * of_find_device_by_node "takes a reference to the embedded struct device which
 * needs to be dropped after use" (drivers/of/platform.c:31-32), so on success
 * the caller owns one reference and drops it with
 * pigra_foreign_node_put_device where it stops using the pointer, as vc4 holds
 * its DDC adapter for the bind and puts it at unbind (vc4_hdmi.c:3316-3323,
 * :3256-3261).
 *
 * Returns 0 on success with *out = device; -ENODEV if the DT node is absent or
 * no platform device exists for it (a node disabled in DT gets none,
 * drivers/of/platform.c:161-163).
 */
int pigra_foreign_node_get_device(const char *compatible, struct device **out)
{
	struct device_node *np;
	struct platform_device *pdev;

	*out = NULL;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np)
		return -ENODEV;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -ENODEV;

	*out = &pdev->dev;
	return 0;
}

/*
 * pigra_foreign_node_put_device - Drop the reference that
 * pigra_foreign_node_get_device took. A no-op with dev == NULL.
 */
void pigra_foreign_node_put_device(struct device *dev)
{
	if (dev)
		put_device(dev);
}

/*
 * pigra_drm_pm_runtime_enable - Start of runtime PM of an HDMI device inside
 * pigra_drm's bind, upstream's devm_pm_runtime_enable in vc4_hdmi_bind
 * (vc4_hdmi.c:3336). The device is bound to pigra-hdmi, whose callbacks then
 * run (hdmi_pm_shim.c).
 */
void pigra_drm_pm_runtime_enable(struct device *dev)
{
	if (!dev)
		return;
	pm_runtime_enable(dev);		/* vc4_hdmi.c:3336 */
}

/*
 * pigra_drm_pm_runtime_disable - The devm undo of vc4_hdmi.c:3336 at unbind and
 * on a failed probe, after the synchronous suspend of deviation DEV-119
 * (driver.rs pm_runtime_disable_hdmi).
 */
void pigra_drm_pm_runtime_disable(struct device *dev)
{
	if (!dev)
		return;
	pm_runtime_disable(dev);	/* vc4_hdmi.c:3336 (devm undo) */
}

/*
 * ---------------------------------------------------------------------------
 * HDMI DVP reset control.
 *
 * Upstream `vc5_hdmi_reset` (vc4_hdmi.c:211-237) starts with
 * `reset_control_reset(vc4_hdmi->reset)` (vc4_hdmi.c:224) before its two MMIO
 * writes, and `vc4_hdmi_runtime_resume` calls it through `variant->reset`
 * (vc4_hdmi.c:3225-3226). The runtime resume callback (hdmi_pm.rs) calls this
 * function at the same point, then the mirror `pigra_hdmi::reset::vc5_reset`.
 *
 * On the Pi 5 the reset is a no-op, with the in-tree driver too:
 *   - DT: hdmi0 `resets = <&dvp 1>`, hdmi1 `resets = <&dvp 2>`
 *     (bcm2712.dtsi:479, :509); `&dvp` is `clock@7c700000`,
 *     `compatible = "brcm,brcm2711-dvp"` (bcm2712.dtsi:413-414).
 *   - drivers/clk/bcm/clk-bcm2711-dvp.c:50 uses `reset_simple_ops`, which
 *     implements `.reset` (drivers/reset/reset-simple.c:98-103), so
 *     `reset_control_reset` is the correct call.
 *   - But `clk_dvp_probe` never sets `reset.reset_us` of its zeroed `struct
 *     clk_dvp` (clk-bcm2711-dvp.c:25-55), and `reset_simple_reset` returns
 *     -ENOTSUPP when `reset_us` is zero (reset-simple.c:72-73), touching no
 *     register. That is why upstream ignores the return value.
 * An assert and deassert pair in its place would pulse DVP_HT_RPI_SW_INIT,
 * which the in-tree driver never does. The call is kept, so that it takes
 * effect if the DVP driver ever sets `reset_us`.
 *
 * Handle lifetime: `of_reset_control_get_exclusive` is the non-devm getter
 * (include/linux/reset.h:503-508, RESET_CONTROL_EXCLUSIVE), matching upstream's
 * exclusive `devm_reset_control_get`. A shared control would be wrong:
 * `reset_control_reset` on one pulses only once until `reset_control_rearm`
 * (drivers/reset/core.c:400-405), and every resume needs a pulse. It is taken
 * on first use, cached per instance, and released by
 * `pigra_drm_hdmi_reset_control_put` from `pm_runtime_disable_hdmi` (driver.rs;
 * unbind and failed probe), right after the `pigra_drm_pm_runtime_disable` that
 * ends the device's callbacks.
 *
 * Concurrency: the cache store is unlocked. Its only caller is the runtime
 * resume of the same device, which the PM core serialises (one callback of a
 * device at a time), and the two instances use different slots.
 * ---------------------------------------------------------------------------
 */

// Number of BCM2712 HDMI transmitters (hdmi0, hdmi1), the length of the
// per-HDMI arrays in driver.rs.
#define PIGRA_HDMI_INSTANCES 2

// DT compatible string per HDMI instance, bcm2712.dtsi:460 and :490; the same
// strings the Rust probe passes to ForeignBank::acquire.
static const char * const pigra_hdmi_compatible[PIGRA_HDMI_INSTANCES] = {
	"brcm,bcm2712-hdmi0",
	"brcm,bcm2712-hdmi1",
};

// Cached per-instance DVP reset handle; NULL until the first successful acquire.
static struct reset_control *pigra_hdmi_reset_rc[PIGRA_HDMI_INSTANCES];

// Take the exclusive DVP reset handle of one HDMI instance if it is not cached
// yet. Returns 0, or a negative errno with the cache left NULL, so that a later
// resume can retry.
static int acquire_hdmi_rc(unsigned int hdmi_idx)
{
	struct device_node *np;
	struct reset_control *rc;

	if (pigra_hdmi_reset_rc[hdmi_idx])
		return 0;

	np = of_find_compatible_node(NULL, NULL,
				     pigra_hdmi_compatible[hdmi_idx]);
	if (!np)
		return -ENODEV;

	// The non-optional getter returns ERR_PTR, never NULL, when the `resets`
	// property is absent, so no NULL check is needed here.
	rc = of_reset_control_get_exclusive(np, NULL);
	of_node_put(np);
	if (IS_ERR(rc))
		return PTR_ERR(rc);

	pigra_hdmi_reset_rc[hdmi_idx] = rc;
	return 0;
}

/*
 * pigra_drm_hdmi_reset_control_reset - See of_node_shim.h. -ENOTSUPP (-524) on
 * the Pi 5, for the reason above.
 */
int pigra_drm_hdmi_reset_control_reset(unsigned int hdmi_idx)
{
	int ret;

	if (hdmi_idx >= PIGRA_HDMI_INSTANCES)
		return -EINVAL;

	ret = acquire_hdmi_rc(hdmi_idx);
	if (ret)
		return ret;

	return reset_control_reset(pigra_hdmi_reset_rc[hdmi_idx]);
}

/*
 * pigra_drm_hdmi_reset_control_put - See of_node_shim.h. Runs after runtime PM
 * of the device is disabled, so no resume can use the handle any more.
 */
void pigra_drm_hdmi_reset_control_put(unsigned int hdmi_idx)
{
	if (hdmi_idx >= PIGRA_HDMI_INSTANCES)
		return;

	if (pigra_hdmi_reset_rc[hdmi_idx]) {
		reset_control_put(pigra_hdmi_reset_rc[hdmi_idx]);
		pigra_hdmi_reset_rc[hdmi_idx] = NULL;
	}
}
