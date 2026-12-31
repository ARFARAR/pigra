/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_DRM_OF_NODE_SHIM_H
#define PIGRA_DRM_OF_NODE_SHIM_H

#include <linux/types.h>

/*
 * pigra_foreign_node: MMIO handle for a sibling DT node, acquired by
 * `pigra_foreign_node_acquire` and released by `pigra_foreign_node_release`.
 * `banks.rs` declares an identical `#[repr(C)]` struct, `PigraForeignNode`, and
 * reads only `vaddr` and `size`.
 */
struct pigra_foreign_node {
	void __iomem *vaddr;	/* mapped I/O virtual address; NULL on failure   */
	size_t        size;	/* mapped region byte-length (from DT resource)  */
	struct device_node *np;	/* OF node reference; kept for put on release    */
	resource_size_t start;	/* claimed region, with `size`; see `name`       */
	char *name;		/* its name in /proc/iomem; NULL: not claimed    */
};

/*
 * pigra_foreign_node_acquire - Locate a sibling DT node by `compatible`
 * string, claim its `reg_index`-th resource and ioremap it, as
 * devm_platform_ioremap_resource and its _byname form do for vc4 (vc4_drv.c:59,
 * vc4_hdmi.c:3065-3109). The HDMI "hd" window belongs to both HDMI nodes, so it
 * is mapped without a claim, as upstream (vc4_hdmi.c:3079). A claim lasts until
 * the release, so a second acquire of a claimed resource fails.
 * It enables no clock: on an HDMI node the first clock is the HSM
 * (bcm2712-rpi-5-b-base.dtsi:255-256), and an enable held per bank would keep runtime PM from ever gating it. A bank's
 * clock belongs to its owner: the HDMI ones to the HDMI runtime callbacks
 * (hdmi_pm.rs), the PV has none (bcm2712.dtsi:374-386).
 * @compatible: OF compatible string (NUL-terminated), e.g.
 *              "brcm,bcm2712-pixelvalve0".
 * @reg_index:  Index into the node's `reg` array (0-based).
 * @out:        Output; zeroed on entry by the C shim, filled on success.
 *
 * Returns 0 on success; negative errno on failure (ENODEV if node not found,
 * EBUSY, logged, if another driver holds the region, ENOMEM, or the errno of
 * of_address_to_resource).
 * On any failure `out` is left zeroed (vaddr == NULL).
 */
int pigra_foreign_node_acquire(const char *compatible, int reg_index,
			       struct pigra_foreign_node *out);

/*
 * pigra_foreign_node_release - Unmap and release resources held by a node
 * previously acquired via `pigra_foreign_node_acquire`.
 *
 * Safe to call with a zeroed struct (no-op if vaddr is NULL).
 * Reverses acquisition order: iounmap, the claim, of_node_put.
 */
void pigra_foreign_node_release(struct pigra_foreign_node *node);

/*
 * pigra_foreign_irq_install - Install an IRQ handler for a foreign DT node.
 *
 * Looks up the @irq_index-th IRQ from the node's `interrupts` property via
 * of_irq_get, then calls request_irq with the given handler.
 *
 * @np:        device_node returned by pigra_foreign_node_acquire (or otherwise).
 * @irq_index: index into the `interrupts` property (0 = first).
 * @handler:   extern "C" Rust fn pointer of type irq_handler_t.
 * @dev_id:    opaque cookie passed back to handler and used by free_irq.
 * @flags:     standard IRQF_* flags.
 * @name:      NUL-terminated CSTR for /proc/interrupts listing.
 * @out_irq:   receives the Linux IRQ number on success (for free_irq later).
 *
 * Returns: 0 on success, -errno on failure.  Sets *out_irq = 0 on failure.
 */
int pigra_foreign_irq_install(struct device_node *np, int irq_index,
			      irqreturn_t (*handler)(int, void *),
			      void *dev_id, unsigned long flags,
			      const char *name, int *out_irq);

/*
 * pigra_foreign_irq_uninstall - Release an IRQ previously installed via
 * pigra_foreign_irq_install.  Safe to call with irq == 0 (no-op).
 */
void pigra_foreign_irq_uninstall(int irq, void *dev_id);

/*
 * pigra_foreign_clk_get_dev - clk_get(dev, clk_name) on a foreign device: the
 * HDMI device's named clock (`clock-names`, bcm2712.dtsi), as
 * vc5_hdmi_init_resources takes them with devm_clk_get (vc4_hdmi.c:3113-3135),
 * so clk_summary names the consumer. It only acquires; the release is
 * pigra_foreign_clk_release (`clk_put`).
 *
 * Returns 0 with *out set, or the clock framework's negative errno (-ENOENT
 * for a missing name) with *out = NULL.
 */
struct clk;
struct device;

int  pigra_foreign_clk_get_dev(struct device *dev, const char *clk_name,
			       struct clk **out);
void pigra_foreign_clk_release(struct clk *clk);
unsigned long pigra_foreign_clk_get_rate(struct clk *clk);

/*
 * pigra_foreign_clk_prepare_enable - Wraps clk_prepare_enable() for a clk
 * previously acquired via pigra_foreign_clk_get_dev.
 *
 * Returns 0 on success; -EINVAL if clk == NULL; otherwise the errno of
 * clk_prepare_enable().
 */
int pigra_foreign_clk_prepare_enable(struct clk *clk);

/*
 * pigra_foreign_clk_disable_unprepare - Wraps clk_disable_unprepare(). A no-op
 * with clk == NULL.
 */
void pigra_foreign_clk_disable_unprepare(struct clk *clk);

/*
 * pigra_foreign_clk_set_min_rate - Wraps clk_set_min_rate(), which
 * vc4_hdmi.c:1526-1529 uses to keep the HSM clock at 120 MHz or above.
 */
int pigra_foreign_clk_set_min_rate(struct clk *clk, unsigned long rate_hz);

/*
 * pigra_foreign_node_get_device - Find a platform device by DT compatible
 * string and return its `struct device *` (for pm_runtime calls).
 *
 * On success the caller owns the device reference of_find_device_by_node took
 * (drivers/of/platform.c:31-32) and drops it with
 * pigra_foreign_node_put_device at the pointer's last use.
 *
 * Returns 0 on success and stores the device pointer in *out;
 * negative errno on failure with *out = NULL (no reference taken).
 */
struct device;
int pigra_foreign_node_get_device(const char *compatible, struct device **out);

/*
 * pigra_foreign_node_put_device - put_device() for a pointer that
 * pigra_foreign_node_get_device returned. NULL is a no-op.
 */
void pigra_foreign_node_put_device(struct device *dev);

/*
 * pigra_drm_claim_hvs_regs - Claims the register range of the HVS for this bind,
 * as /proc/iomem shows it for vc4. The Rust side maps it: `iomap_exclusive_sized`
 * would claim it outside /proc/iomem and not give it back (kernel/hevc/driver.rs).
 * devm releases it at the unbind or after a failed probe. 0 or a negative errno.
 */
int pigra_drm_claim_hvs_regs(struct device *dev);

/*
 * pigra_drm_pm_runtime_enable / _disable - Wrap pm_runtime_enable() and
 * pm_runtime_disable(). Runtime PM of an HDMI device is enabled for the length
 * of pigra_drm's bind, as vc4_hdmi_bind's devm_pm_runtime_enable
 * (vc4_hdmi.c:3336) enables it for the HDMI component's bind; the callbacks are
 * pigra-hdmi's (hdmi_pm_shim.c). The _disable runs at unbind and on a failed
 * probe (driver.rs pm_runtime_disable_hdmi).
 */
void pigra_drm_pm_runtime_enable(struct device *dev);
void pigra_drm_pm_runtime_disable(struct device *dev);

/*
 * pigra_drm_hdmi_reset_control_reset - Pulse the DVP reset line of HDMI
 * instance `hdmi_idx` (0 = hdmi0, 1 = hdmi1).
 *
 * Mirrors `reset_control_reset(vc4_hdmi->reset)` in `vc5_hdmi_reset`
 * (vc4_hdmi.c:224), which upstream reaches through `variant->reset` in
 * `vc4_hdmi_runtime_resume` (vc4_hdmi.c:3225-3226). Its caller is the same
 * path, the runtime resume of the pigra-hdmi device (hdmi_pm.rs).
 *
 * The handle is taken on first use with `of_reset_control_get_exclusive` (the
 * non-devm counterpart of upstream's `devm_reset_control_get`,
 * vc4_hdmi.c:3137), cached per instance, and released by
 * `pigra_drm_hdmi_reset_control_put`.
 *
 * Returns 0 on success, -EINVAL for an out-of-range index, -ENODEV if the DT
 * node is absent, or the reset framework's errno. On the Pi 5 the expected
 * value is -ENOTSUPP (-524) and no register is touched, see of_node_shim.c. The
 * caller logs it and continues; upstream discards this value.
 */
int pigra_drm_hdmi_reset_control_reset(unsigned int hdmi_idx);

/*
 * pigra_drm_hdmi_reset_control_put - Release the cached DVP reset handle of
 * HDMI instance `hdmi_idx`. Called right after `pigra_drm_pm_runtime_disable`,
 * at unbind and on a failed probe. Idempotent; a no-op for an instance that
 * never acquired one. Without it the in-tree vc4_hdmi's own exclusive
 * `devm_reset_control_get` (vc4_hdmi.c:3137) would fail with -EBUSY after this
 * module is removed.
 */
void pigra_drm_hdmi_reset_control_put(unsigned int hdmi_idx);

#endif /* PIGRA_DRM_OF_NODE_SHIM_H */
