// SPDX-License-Identifier: GPL-2.0
//
// V3D reset shim for Pi 5: the kernel has no Rust bindings for
// <linux/reset.h>, so the bind's reset handle is taken and used here, with two
// calls of upstream's probe that have no Rust binding either.
//
// Entry points:
//
//   pigra_v3d_reset_get()              — probe: take this bind's reset handle
//   pigra_v3d_reset_forget()           — teardown: unpublish it
//   pigra_v3d_reset_control_reset()    — atomic reset pulse, every GPU reset
//   pigra_v3d_clk_err_probe()          — probe: upstream's clock-lookup error
//   pigra_v3d_request_regs()           — probe: reserve the register ranges
//
// The V3D clock is not taken here: upstream has one consumer of `fw-clk-v3d`,
// `devm_clk_get_optional(dev, NULL)` (7.2 v3d_drv.c:367), and so has pigra,
// the `OptionalClk` that probe publishes in `V3D_CLK` (kernel/v3d/driver.rs)
// and runtime PM enables and gates.
//
// Only `.reset` is used: bcm2835-power.c implements .reset =
// bcm2835_reset_reset alone, and .assert / .deassert return -ENOTSUPP (-524).
// Upstream does not call them either; it gates V3D with
// `clk_disable_unprepare` (7.2 `v3d_power.c:72`), once `v3d_suspend_sms` has
// succeeded.
//
// The handle is taken once per bind by probe, where upstream takes it with
// `devm_reset_control_get_optional_exclusive(dev, NULL)` (7.2 v3d_drv.c:354),
// so that bind's devres puts it at unbind. Upstream keeps it in its per-bind
// `struct v3d_dev` (devm_drm_dev_alloc, v3d_drv.c:323); our reset runs from a
// timeout's reset bracket or the unbind's reset and reaches the device only
// via `V3D_DEVICE_PTR`, so `pigra_v3d_bind` below publishes the handle for
// exactly the bind's lifetime. Kept longer, a later bind's reset would use a
// freed `reset_control`.
//
// `pigra_v3d_reset_control_reset` is called by every GPU reset in
// kernel/v3d/drm.rs (`recovery_reset_with_mmu`: a timeout's bracket, or the
// unbind's, deviation DEV-66), after the SMS reset, as upstream's `v3d_reset`
// calls `v3d_reset_v3d` (7.2 `v3d_gem.c:147`, `:106`), the only caller of the
// reset framework on v3d.
//
// Return-value convention:
//   0           — success
//   -ENODEV     — DT has no `resets` property (optional binding absent), or
//                 `dev` is not the device of the live bind
//   other errno — propagated from reset framework
//
// Context: process context only, never under `Devres::try_access` (an RCU read
// lock) or a spinlock: the reset framework gives no atomic guarantee, and the
// generic `bcm2835_asb_power_on` path takes the clock framework's prepare
// mutex (`clk_prepare_enable`, drivers/pmdomain/bcm/bcm2835-power.c:286,
// :301). On BCM2712 that path is short: the pm node has no clocks and no ASB
// registers (bcm2712.dtsi:270-278), so `pd->clk` is NULL (`:505`,
// `devm_clk_get_optional`) and the ASB steps return 0 (`:160-161`); the pulse
// is PM_GRAFX_2712's PM_V3DRSTN cleared, `udelay(1)`, set (`:373-376`,
// `:442-445`), inside the framework's SRCU read section
// (drivers/reset/core.c:391). The reset bracket's mutex is the only lock a
// caller holds.

#include <linux/reset.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/platform_device.h>
#include "../common/verbose.h"

// Forward declarations — avoids -Wmissing-prototypes / -Wno-previous-prototype
// warnings that Kbuild enables for out-of-tree modules.
int pigra_v3d_reset_get(struct device *dev);
void pigra_v3d_reset_forget(void);
int pigra_v3d_reset_control_reset(struct device *dev);
int pigra_v3d_clk_err_probe(struct device *dev, int err);
int pigra_v3d_request_regs(struct device *dev);

// The live bind's handle. Invariant: `dev != NULL` iff the bind whose devres
// owns `rc` is alive; the entry points below act only for that `dev`. Set by
// pigra_v3d_reset_get() in probe, before `V3D_DEVICE_PTR` is published;
// cleared by pigra_v3d_reset_forget() from teardown_device
// (kernel/v3d/drm.rs, right after `V3D_DEVICE_PTR` is cleared), which runs
// from `post_unbind_rust` — or from probe's own unwind — strictly before
// devres_release_all() puts the handle (7.2 drivers/base/dd.c:596-598,
// rust/kernel/driver.rs:195-208). Neither write races a reset: those need
// `V3D_DEVICE_PTR`, and teardown_device closes the ioctl gate and finalises
// the schedulers (no timeout handler left) before it clears that pointer.
// `rc` stays NULL while `dev` is set if the DT lacks the optional binding
// (bcm2712.dtsi:721 has it).
// Single-instance assumption: one `brcm,2712-v3d` node per Pi 5 board.
static struct {
	struct device *dev;
	struct reset_control *rc;
} pigra_v3d_bind;

// pigra_v3d_reset_get — probe: take this bind's reset handle with upstream's
// error handling (7.2 v3d_drv.c:354-357): a framework error fails probe
// through dev_err_probe(), an absent optional binding is NULL and not an
// error. Upstream's `!v3d->reset` fallback to the "bridge" registers
// (:359-365) is not mirrored (the Pi 5 DT node has `resets`,
// bcm2712.dtsi:721). Returns 0 or the negative errno probe must fail with.
int pigra_v3d_reset_get(struct device *dev)
{
	struct reset_control *rc;

	rc = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(rc))
		return dev_err_probe(dev, PTR_ERR(rc),
				     "Failed to get reset control\n");

	pigra_v3d_bind.rc = rc;
	pigra_v3d_bind.dev = dev;
	// One line per bind.
	pigra_verbose(dev_info, dev, "pigra-v3d: reset handles taken for this bind (reset %s; clock: V3D_CLK, its only consumer)\n",
		      rc ? "present" : "absent");
	return 0;
}

// pigra_v3d_clk_err_probe — probe: upstream's report of a failed V3D clock
// lookup, verbatim (7.2 v3d_drv.c:367-369): `dev_err_probe` prints `error %pe:
// Failed to get V3D clock` (the errno as `-EINVAL`), is quiet for
// -EPROBE_DEFER and records it as the device's deferred-probe reason
// (drivers/base/core.c `device_set_deferred_probe_reason`). The kernel's Rust
// API has no binding for it. The clock itself is an `OptionalClk` (`V3D_CLK`,
// kernel/v3d/driver.rs); this only reports. Returns `err`.
int pigra_v3d_clk_err_probe(struct device *dev, int err)
{
	return dev_err_probe(dev, err, "Failed to get V3D clock\n");
}

// pigra_v3d_request_regs — probe: reserve the three register ranges upstream's
// `map_regs` reserves (v3d_drv.c:305-310, called at :334, :338, :343), the way
// `__devm_ioremap_resource` does it (lib/devres.c:134-157: the checks, the
// name "<device> <range>" in /proc/iomem, the refusal). The maps themselves are
// probe's (kernel/v3d/driver.rs). devm-owned: given back at unbind and after a
// failed probe, so the next bind can take them again. Returns 0 or the negative
// errno probe must fail with.
int pigra_v3d_request_regs(struct device *dev)
{
	static const char * const names[] = { "hub", "core0", "sms" };
	const struct resource *res;
	char *pretty_name;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		res = platform_get_resource_byname(to_platform_device(dev),
						   IORESOURCE_MEM, names[i]);
		if (!res)
			return dev_err_probe(dev, -EINVAL, "invalid resource %pR\n", res);
		pretty_name = devm_kasprintf(dev, GFP_KERNEL, "%s %s",
					     dev_name(dev), res->name);
		if (!pretty_name)
			return -ENOMEM;
		if (!devm_request_mem_region(dev, res->start, resource_size(res), pretty_name))
			return dev_err_probe(dev, -EBUSY,
					     "can't request region for resource %pR\n", res);
	}
	return 0;
}

// pigra_v3d_reset_forget — teardown: unpublish the bind's handle before its
// devres puts it (see `pigra_v3d_bind`). A no-op when probe failed before
// pigra_v3d_reset_get() published anything.
void pigra_v3d_reset_forget(void)
{
	if (pigra_v3d_bind.dev)
		pigra_verbose(dev_info, pigra_v3d_bind.dev,
			      "pigra-v3d: reset handle of this bind forgotten\n");
	pigra_v3d_bind.dev = NULL;
	pigra_v3d_bind.rc = NULL;
}

// pigra_v3d_reset_control_reset — atomic reset pulse via the framework's
// .reset op. On Pi 5 (bcm2835-power.c:582-585), only `.reset` is implemented
// (`.assert`/`.deassert` are NULL), so there is no fallback to assert+deassert:
// that path returns -ENOTSUPP (-524). The framework's `reset_control_reset`
// dispatches to bcm2835_reset_reset, which takes the V3D domain's ASB bridge
// and reset flags off and back on (drivers/pmdomain/bcm/bcm2835-power.c:534-562).
// Mirrors upstream `v3d_reset_v3d` (7.2 `v3d_gem.c:102-111`); the
// `reset_control_reset` call is at `:106`.
int pigra_v3d_reset_control_reset(struct device *dev)
{
	if (!dev || dev != pigra_v3d_bind.dev || !pigra_v3d_bind.rc)
		return -ENODEV;

	return reset_control_reset(pigra_v3d_bind.rc);
}
