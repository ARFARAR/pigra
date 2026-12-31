// SPDX-License-Identifier: GPL-2.0
//
// `drm_dbg` for the Rust side of pigra_v3d.
//
// Upstream reports every V3D MMU violation with drm_dbg (7.2
// v3d_irq.c:232-239). The kernel's Rust API has no drm_dbg, and its
// dev_dbg!/pr_debug! print only under CONFIG_RUST_DEBUG_ASSERTIONS
// (rust/kernel/device.rs:389-394). So the line goes through this shim and is
// drm_dbg itself: the DRM_UT_DRIVER gate (drm.debug bit 1), KERN_DEBUG and
// the "[drm:<caller>]" prefix are drm's own (drm_print.h:653-654, :672;
// drm_print.c:334-351, :185-208). The text is a Rust core::fmt::Arguments
// printed through %pA (lib/vsprintf.c:2601-2606), the way Rust dev_* printing
// hands it to _dev_printk (rust/kernel/device.rs:403-416). The
// "<caller>" drm prints is this shim, where upstream's line names v3d_hub_irq.
//
// The drm_dev_dbg macro, not __drm_dev_dbg called from Rust, keeps the gate
// right under both settings of CONFIG_DRM_USE_DYNAMIC_DEBUG: with dyndbg the
// gate is the call site's static key and __drm_dev_dbg no longer tests the
// category (drm_print.h:155-166, :561-568). That option depends on BROKEN
// (drivers/gpu/drm/Kconfig.debug:1-4), so in practice the
// __drm_dev_dbg(NULL, ...) branch is taken.
//
// Hard-IRQ safe, as upstream's call from v3d_hub_irq is: with the category
// off, __drm_dev_dbg returns at drm_print.c:340 before any formatting; with
// it on, the whole call is one dev_printk (drm_print.c:196-197), and the %pA
// callback only formats into printk's buffer (rust/kernel/print.rs:24-35).
// No lock that sleeps, no allocation.
//
// This file also defines the module's `verbose` parameter
// (kernel/common/verbose.h).

#include <linux/device.h>
#include <drm/drm_print.h>
#include "../common/verbose.h"

PIGRA_DEFINE_VERBOSE_PARAM("log the steps of mode setting, job and buffer handling");

void pigra_v3d_drm_dbg(const struct device *dev, const void *args);

/*
 * drm_dbg(drm, "%pA", args) for the drm_device whose ->dev is `dev`: drm_dbg
 * is drm_dbg_driver (drm_print.h:672) = drm_dev_dbg(drm->dev, DRM_UT_DRIVER,
 * ...) (:653-654), and v3d's drm->dev is its platform device (v3d_drv.c:323
 * -> drm_drv.c:736). `args` points to a live Rust fmt::Arguments.
 */
void pigra_v3d_drm_dbg(const struct device *dev, const void *args)
{
	drm_dev_dbg(dev, DRM_UT_DRIVER, "%pA", args);
}
