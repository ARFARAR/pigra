/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_COMMON_VERBOSE_H
#define PIGRA_COMMON_VERBOSE_H

/*
 * The `verbose` parameter of a pigra module, off by default: the lines that
 * trace the driver's normal work print only while it is set. Errors, warnings
 * and what the C driver logs at the same place do not depend on it. The Rust
 * side reads the same variable (verbose.rs).
 *
 * One C file of each module defines the parameter with
 * PIGRA_DEFINE_VERBOSE_PARAM(). The variable is named after the module
 * (`pigra_v3d_verbose`), so that modules built into one kernel do not collide.
 */
#include <linux/args.h>
#include <linux/compiler.h>
#include <linux/moduleparam.h>

#define PIGRA_VERBOSE_PARAM CONCATENATE(__KBUILD_MODNAME, _verbose)

extern bool PIGRA_VERBOSE_PARAM;

#define PIGRA_DEFINE_VERBOSE_PARAM(desc)				\
	bool PIGRA_VERBOSE_PARAM;					\
	module_param_named(verbose, PIGRA_VERBOSE_PARAM, bool, 0644);	\
	MODULE_PARM_DESC(verbose, desc)

/* pigra_verbose(drm_info, drm, "fmt", ...): that call while the parameter is
 * set; otherwise no argument is evaluated. READ_ONCE: the 0644 sysfs file may
 * change the parameter at any time.
 */
#define pigra_verbose(print, ...)					\
	do {								\
		if (READ_ONCE(PIGRA_VERBOSE_PARAM))			\
			print(__VA_ARGS__);				\
	} while (0)

#endif /* PIGRA_COMMON_VERBOSE_H */
