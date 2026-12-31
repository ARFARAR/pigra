/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the scanout position: the VC4_GEN_6_C-and-later arms of
 * vc4_crtc_get_cob_allocation (:82-105) and vc4_crtc_get_scanout_position
 * (:107-251), copied from Linux 7.4 drivers/gpu/drm/vc4/vc4_crtc.c.
 *
 * Changes to the upstream text: the two HVS_READ() values are parameters
 * (`dispbase`, `val`); the drm_display_mode is reduced to the fields the body
 * reads; the `vc4->gen` tests keep the gen 6 arm; the ktime_get() pair and the
 * t_vblank stamps are dropped (the caller owns the clock).
 */

#include <stdbool.h>
#include <stdint.h>

typedef uint32_t u32;

/* vc4_regs.h:621-622, :630, :636 */
#define SCALER6_DISPX_COB_TOP(v)	(((v) >> 16) & 0xffff)
#define SCALER6_DISPX_COB_BASE(v)	((v) & 0xffff)
#define SCALER6_DISPX_STATUS_OFIELD	(1u << 15)
#define SCALER6_DISPX_STATUS_YLINE(v)	((v) & 0x1fff)

#define DRM_MODE_FLAG_INTERLACE		(1u << 4)

struct cref_scanout_mode {
	int crtc_hdisplay;
	int vdisplay;
	int vtotal;
	int crtc_htotal;
	u32 flags;
};

_Static_assert(sizeof(struct cref_scanout_mode) == 20,
	       "CrefScanoutMode (src/lib.rs) must match");

static unsigned int vc4_crtc_get_cob_allocation(u32 dispbase)
{
	u32 top, base;

	/* Top/base are supposed to be 4-pixel aligned, but the
	 * Raspberry Pi firmware fills the low bits (which are
	 * presumably ignored).
	 */
	top = SCALER6_DISPX_COB_TOP(dispbase) & ~3;
	base = SCALER6_DISPX_COB_BASE(dispbase) & ~3;

	return top - base + 4;
}

bool pigra_cref_scanout_position(u32 val, u32 dispbase,
				 const struct cref_scanout_mode *mode,
				 bool in_vblank_irq, int *vpos, int *hpos)
{
	unsigned int cob_size;
	int fifo_lines;
	int vblank_lines;
	bool ret = false;

	/* Vertical position of hvs composed scanline. */
	*vpos = SCALER6_DISPX_STATUS_YLINE(val);

	*hpos = 0;

	if (mode->flags & DRM_MODE_FLAG_INTERLACE) {
		bool field;

		*vpos /= 2;

		field = val & SCALER6_DISPX_STATUS_OFIELD;

		/*
		 * Use hpos to correct for field offset in interlaced mode.
		 * The offset applies when the field bit is clear.
		 */
		if (!field)
			*hpos += mode->crtc_htotal / 2;
	}

	cob_size = vc4_crtc_get_cob_allocation(dispbase);
	/* This is the offset we need for translating hvs -> pv scanout pos. */
	fifo_lines = cob_size / mode->crtc_hdisplay;

	if (fifo_lines > 0)
		ret = true;

	/*
	 * HVS more than fifo_lines into frame for compositing? The HVS parks
	 * at fifo_lines + 1 a few microseconds after the start of vblank, so
	 * this can't tell a late vblank irq from active scanout.
	 */
	if (!in_vblank_irq && *vpos > fifo_lines) {
		*vpos -= fifo_lines + 1;

		return ret;
	}

	vblank_lines = mode->vtotal - mode->vdisplay;

	if (in_vblank_irq) {
		*vpos = -vblank_lines;
	} else {
		/*
		 * No clue where we are inside vblank. Return a vpos of zero,
		 * which will cause calling code to just return the etime
		 * timestamp uncorrected. At least this is no worse than the
		 * standard fallback.
		 */
		*vpos = 0;
	}

	return ret;
}
