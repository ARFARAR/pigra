/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the PixelValve FIFO level: `vc4_get_fifo_full_level` and
 * `vc4_crtc_get_fifo_full_level_bits` from Linux 7.4
 * drivers/gpu/drm/vc4/vc4_crtc.c:253-322. The `struct vc4_crtc *` argument is
 * reduced to the one field the Pi 5 path reads (`fifo_depth`), as in
 * `pigra_pv::fifo::fifo_full_level`.
 *
 * Pi 5 arms only: the `hvs_output == 5` (vc4_crtc.c:288) and
 * `gen == VC4_GEN_4` (:304) cases are left out.
 */

#include <stdint.h>

/* vc4_crtc.c:53 */
#define HVS_FIFO_LATENCY_PIX	6

/* vc4_regs.h:150-154 */
#define PV_CONTROL_FORMAT_24		0
#define PV_CONTROL_FORMAT_DSIV_16	1
#define PV_CONTROL_FORMAT_DSIC_16	2
#define PV_CONTROL_FORMAT_DSIV_18	3
#define PV_CONTROL_FORMAT_DSIV_24	4

/* vc4_regs.h:146-147, :156-157, with VC4_MASK expanded: bits 26:25 and 20:15. */
#define PV5_CONTROL_FIFO_LEVEL_HIGH_SHIFT	25
#define PV5_CONTROL_FIFO_LEVEL_HIGH_MASK	((uint32_t)0x06000000)
#define PV_CONTROL_FIFO_LEVEL_SHIFT		15
#define PV_CONTROL_FIFO_LEVEL_MASK		((uint32_t)0x001f8000)

/*
 * VC4_SET_FIELD: upstream's expands to FIELD_PREP, i.e. (value << shift) & mask,
 * plus a WARN_ON(!FIELD_FIT(...)) that does not change the value.
 */
#define CREF_SET_FIELD(value, FIELD) \
	(((uint32_t)(value) << FIELD##_SHIFT) & FIELD##_MASK)

/*
 * `vc4_get_fifo_full_level` (vc4_crtc.c:253-309), Pi 5 path. `format` is one of
 * PV_CONTROL_FORMAT_* (0..=4); `fifo_depth` is `pv_data->fifo_depth`.
 */
uint32_t pigra_cref_fifo_full_level(uint32_t format, uint32_t fifo_depth)
{
	uint32_t fifo_len_bytes = fifo_depth;

	switch (format) {
	case PV_CONTROL_FORMAT_DSIV_16:
	case PV_CONTROL_FORMAT_DSIC_16:
		return fifo_len_bytes - 2 * HVS_FIFO_LATENCY_PIX;
	case PV_CONTROL_FORMAT_DSIV_18:
		return fifo_len_bytes - 14;
	case PV_CONTROL_FORMAT_24:
	case PV_CONTROL_FORMAT_DSIV_24:
	default:
		/* Pi 5 arm: hvs_output != 5 and gen != VC4_GEN_4. */
		return fifo_len_bytes - 3 * HVS_FIFO_LATENCY_PIX;
	}
}

/* `vc4_crtc_get_fifo_full_level_bits` (vc4_crtc.c:311-322) */
uint32_t pigra_cref_fifo_full_level_bits(uint32_t format, uint32_t fifo_depth)
{
	uint32_t level = pigra_cref_fifo_full_level(format, fifo_depth);
	uint32_t ret = 0;

	ret |= CREF_SET_FIELD((level >> 6),
			      PV5_CONTROL_FIFO_LEVEL_HIGH);

	return ret | CREF_SET_FIELD(level & 0x3f,
				    PV_CONTROL_FIFO_LEVEL);
}
