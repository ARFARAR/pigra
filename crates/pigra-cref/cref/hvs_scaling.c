/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the scaling arithmetic of pigra-hvs: `vc4_write_tpz` from
 * Linux 7.4 drivers/gpu/drm/vc4/vc4_plane.c:691-720. The upstream function
 * writes two words to the dlist; this one returns them, as
 * `pigra_hvs::scaling::compute_tpz` does.
 */

#include <stdint.h>

/* vc4_regs.h:1393-1398, with VC4_MASK expanded:
 * SCALER_TPZ0_SCALE_MASK = VC4_MASK(28, 8), SCALER_TPZ1_RECIP_MASK =
 * VC4_MASK(15, 0). */
#define SCALER_TPZ0_SCALE_SHIFT	8
#define SCALER_TPZ0_SCALE_MASK	((uint32_t)0x1FFFFF00u)
#define SCALER_TPZ1_RECIP_SHIFT	0
#define SCALER_TPZ1_RECIP_MASK	((uint32_t)0x0000FFFFu)

/* Same layout as `pigra_hvs::scaling::ScaleTpz` (#[repr(C)]). The fields are
 * in the order of the dlist writes, vc4_plane.c:710-719. */
struct cref_scale_tpz {
	uint32_t word0;
	uint32_t word1;
};

/*
 * The arithmetic of `vc4_write_tpz` (vc4_plane.c:691-720). The IPHASE field is
 * always 0 (:717).
 *
 * `src_16_16` is the source dimension in 16.16 fixed point. `dst` is in
 * pixels and must not be 0: the downscale path divides by it.
 */
struct cref_scale_tpz pigra_cref_compute_tpz(uint32_t src_16_16, uint32_t dst)
{
	uint32_t scale, recip;
	struct cref_scale_tpz out;

	if ((dst << 16) < src_16_16) {
		/* Downscale, vc4_plane.c:698-704 */
		scale = src_16_16 / dst;
		/* The specs note that while the reciprocal would be defined
		 * as (1<<32)/scale, ~0 is close enough.
		 */
		recip = (~0u) / scale;
	} else {
		/* Upscale or unity, vc4_plane.c:705-708 */
		scale = (1u << 16) + 1u;
		recip = (1u << 16) - 1u;
	}

	out.word0 = (scale << SCALER_TPZ0_SCALE_SHIFT) & SCALER_TPZ0_SCALE_MASK;
	out.word1 = (recip << SCALER_TPZ1_RECIP_SHIFT) & SCALER_TPZ1_RECIP_MASK;
	return out;
}
