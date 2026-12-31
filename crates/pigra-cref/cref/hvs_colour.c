/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the CRTC colour management (GAMMA_LUT, CTM) of the BCM2712,
 * copied from Linux 7.4 drivers/gpu/drm/vc4/:
 *   vc4_hvs.c   vc6_hvs_debugfs_gamma (:422-497), vc6_hvs_write_gamma_entry
 *               (:682-701), vc6_hvs_reset_gamma_pwl (:703-717),
 *               vc6_hvs_pwl_write (:719-747), vc6_hvs_lut_load (:749-770),
 *               vc6_hvs_gamma_entry_from_lut to vc6d_hvs_load_ctm (:800-886),
 *               vc6c_hvs_load_ctm to vc4_hvs_update_colour (:911-1019),
 *               vc5_hvs_colour_atomic_check (:1617-1637), the GAMMA_LUT size
 *               test and the call of it in vc4_hvs_atomic_check (:1656-1666);
 *   vc4_crtc.c  the colour properties of __vc4_crtc_init (:1476-1487);
 *   vc4_drv.h   struct vc6_gamma_entry, vc6d_hvs_gamma_entry (:625-638);
 * drm_color_lut_extract from include/drm/drm_color_mgmt.h:43-51,
 * drm_color_lut_size from the same file, __KERNEL_DIV_ROUND_CLOSEST from
 * include/uapi/linux/const.h:59-69.
 *
 * Changes to the upstream text: the VC4_GEN_5 and VC4_GEN_4 branches are left
 * out; the structures carry only the members the bodies use; HVS_READ() reads
 * and HVS_WRITE() stores into a register window of the caller, and each write
 * is recorded; mm_lock is a no-op; drm_printf() appends to a buffer of the
 * caller; the two DRM property helpers record what they are given;
 * VC4_SET_FIELD() has no WARN_ON (every value here fits its field).
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;

#define BIT(n)			(1u << (n))
#define BIT_ULL(n)		(1ull << (n))
#define GENMASK(h, l)		((u32)(((~0ull) << (l)) & (~0ull >> (63 - (h)))))
#define ARRAY_SIZE(a)		(sizeof(a) / sizeof((a)[0]))
#define min_t(type, a, b)	((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define EINVAL			22

#define DIV_ROUND_CLOSEST(x, divisor)			\
({							\
	__typeof__(x) __x = x;				\
	__typeof__(divisor) __d = divisor;		\
							\
	(((__typeof__(x))-1) > 0 ||			\
	 ((__typeof__(divisor))-1) > 0 ||		\
	 (((__x) > 0) == ((__d) > 0))) ?		\
		(((__x) + ((__d) / 2)) / (__d)) :	\
		(((__x) - ((__d) / 2)) / (__d));	\
})

/* include/uapi/drm/drm_mode.h */
struct drm_color_lut {
	u16 red;
	u16 green;
	u16 blue;
	u16 reserved;
};

struct drm_color_ctm {
	u64 matrix[9];
};

/* include/drm/drm_color_mgmt.h:43-51, the bit_precision <= 16 arm. */
static u32 drm_color_lut_extract(u32 user_input, int bit_precision)
{
	return DIV_ROUND_CLOSEST(user_input * ((1 << bit_precision) - 1),
				 (1 << 16) - 1);
}

/* vc4_regs.h */
#define VC4_MASK(high, low)		GENMASK(high, low)
#define VC4_SET_FIELD(value, field)	(((u32)(value) << field##_SHIFT) & field##_MASK)
#define VC4_GET_FIELD(word, field)	(((word) & field##_MASK) >> field##_SHIFT)

#define SCALER_CHANNELS_COUNT			3

#define SCALER6_DISP0_CTRL1			0x00000034
#define SCALER6_DISP1_CTRL1			0x00000054
#define SCALER6D_DISP0_CTRL1			0x00000104
#define SCALER6D_DISP1_CTRL1			0x00000144
#define SCALER6_DISPX_CTRL1(x)		((hvs->vc4->gen == VC4_GEN_6_C) ? \
	(SCALER6_DISP0_CTRL1 + ((x) * (SCALER6_DISP1_CTRL1 - SCALER6_DISP0_CTRL1))) : \
	(SCALER6D_DISP0_CTRL1 + ((x) * (SCALER6D_DISP1_CTRL1 - SCALER6D_DISP0_CTRL1))))
# define SCALER6_DISPX_CTRL1_CSC_EN		BIT(2)

#define SCALER6_DISP0_STATUS			0x00000044
#define SCALER6_DISP1_STATUS			0x00000064
#define SCALER6D_DISP0_STATUS			0x00000118
#define SCALER6D_DISP1_STATUS			0x00000158
#define SCALER6_DISPX_STATUS(x)		((hvs->vc4->gen == VC4_GEN_6_C) ? \
	(SCALER6_DISP0_STATUS + ((x) * (SCALER6_DISP1_STATUS - SCALER6_DISP0_STATUS))) : \
	(SCALER6D_DISP0_STATUS + ((x) * (SCALER6D_DISP1_STATUS - SCALER6D_DISP0_STATUS))))
# define SCALER6_DISPX_STATUS_MODE_MASK		VC4_MASK(14, 13)
# define SCALER6_DISPX_STATUS_MODE_SHIFT	13
# define SCALER6_DISPX_STATUS_MODE_DISABLED	0
# define SCALER6_DISPX_STATUS_MODE_EOF		3

#define SCALER6D_DITHERGAMMA			0x00000500
# define SCALER6D_DITHERGAMMA_GAMMA(chan)	BIT(7 + (chan) * 8)
# define SCALER6D_DITHERGAMMA_CSC(chan)		BIT(6 + (chan) * 8)

#define SCALER6D_DISPX_CSC(x)			(0x00000400 + (x) * 0x40)
#define SCALER6D_DISPX_CSC_MAT0(x, row)		(SCALER6D_DISPX_CSC(x) + (row) * 0x10)
# define SCALER6D_CSC_MAT0_RY_MASK		VC4_MASK(15, 0)
# define SCALER6D_CSC_MAT0_RY_SHIFT		0
#define SCALER6D_DISPX_CSC_MAT1(x, row)		(SCALER6D_DISPX_CSC(x) + (row) * 0x10 + 0x4)
# define SCALER6D_CSC_MAT1_GU_MASK		VC4_MASK(31, 16)
# define SCALER6D_CSC_MAT1_GU_SHIFT		16
# define SCALER6D_CSC_MAT1_BV_MASK		VC4_MASK(15, 0)
# define SCALER6D_CSC_MAT1_BV_SHIFT		0
#define SCALER6D_DISPX_CSC_CLAMP(x, row)	(SCALER6D_DISPX_CSC(x) + (row) * 0x10 + 0x8)
# define SCALER6D_CSC_CLAMP_HIGH_MASK		VC4_MASK(31, 20)
# define SCALER6D_CSC_CLAMP_HIGH_SHIFT		20
# define SCALER6D_CSC_CLAMP_LOW_MASK		VC4_MASK(15, 4)
# define SCALER6D_CSC_CLAMP_LOW_SHIFT		4
#define SCALER6D_DISPX_CSC_CFG(x)		(SCALER6D_DISPX_CSC(x) + 0xc)

#define SCALER6C_CFC2(x)			(0x00008000 + (x) * 0x200)
#define SCALER6C_CFC2_NL_CSC_CTRL(x)		(SCALER6C_CFC2(x) + 0x0)
# define SCALER6C_CFC2_NL_CSC_CTRL_MA_EN	BIT(15)
#define SCALER6C_CFC2_MA_LSHF(x)		(SCALER6C_CFC2(x) + 0x4)
#define SCALER6C_CFC2_MA_COEFF(x, row, col)	(SCALER6C_CFC2(x) + 0x8 + ((row) * 4 + (col)) * 4)

#define SCALER6D_DSPGAMMA_NUM_POINTS		16
#define SCALER6D_DSPGAMMA_START			0x00008800
#define SCALER6D_DSPGAMMA_CHAN_OFFSET		0x200
# define SCALER6D_DSPGAMMA_OFF_X_MASK		VC4_MASK(31, 20)
# define SCALER6D_DSPGAMMA_OFF_X_SHIFT		20
# define SCALER6D_DSPGAMMA_OFF_C_MASK		VC4_MASK(15, 0)
# define SCALER6D_DSPGAMMA_OFF_C_SHIFT		0

enum vc4_gen {
	VC4_GEN_4,
	VC4_GEN_5,
	VC4_GEN_6_C,
	VC4_GEN_6_D,
};

struct cref_mmio_write {
	u32 offset;
	u32 value;
};

struct vc4_hvs;

struct vc4_dev {
	enum vc4_gen gen;
	struct vc4_hvs *hvs;
};

struct vc4_hvs {
	struct vc4_dev *vc4;
	int mm_lock;
	u32 *regs;
	u32 regs_bytes;
	struct cref_mmio_write *out;
	u32 cap;
	u32 n;
	bool overflow;
};

static u32 cref_hvs_read(struct vc4_hvs *hvs, u32 offset)
{
	if (offset >= hvs->regs_bytes) {
		hvs->overflow = true;
		return 0;
	}
	return hvs->regs[offset / 4];
}

static void cref_hvs_write(struct vc4_hvs *hvs, u32 offset, u32 value)
{
	if (offset >= hvs->regs_bytes || hvs->n >= hvs->cap) {
		hvs->overflow = true;
		return;
	}
	hvs->regs[offset / 4] = value;
	hvs->out[hvs->n].offset = offset;
	hvs->out[hvs->n].value = value;
	hvs->n++;
}

#define HVS_READ(offset)		cref_hvs_read(hvs, offset)
#define HVS_WRITE(offset, val)		cref_hvs_write(hvs, offset, val)
#define spin_lock_irqsave(lock, flags)	((void)(lock), (flags) = 0)
#define spin_unlock_irqrestore(lock, flags)	((void)(lock), (void)(flags))

struct drm_property_blob {
	size_t length;
	void *data;
};

struct drm_crtc_state {
	struct drm_property_blob *gamma_lut;
	struct drm_property_blob *ctm;
	unsigned int assigned_channel;
};

struct cref_colour_props {
	u32 gamma_size;
	u32 degamma_lut_size;
	u32 has_ctm;
	u32 gamma_lut_size;
};

_Static_assert(sizeof(struct cref_colour_props) == 16,
	       "CrefColourProps (src/lib.rs) must match");

struct drm_crtc {
	struct vc4_dev *dev;
	struct drm_crtc_state *state;
	u32 gamma_size;
	struct cref_colour_props *props;
};

/* vc4_drv.h:625-638 */
struct vc6_gamma_entry {
	u32 x_c_terms;
	u32 grad_term;
};

static inline struct vc6_gamma_entry vc6d_hvs_gamma_entry(u32 x, u32 c, u32 g)
{
	return (struct vc6_gamma_entry) {
		.x_c_terms = VC4_SET_FIELD(x, SCALER6D_DSPGAMMA_OFF_X) |
			     VC4_SET_FIELD(c, SCALER6D_DSPGAMMA_OFF_C),
		.grad_term = g,
	};
}

struct vc4_crtc {
	struct drm_crtc base;
	struct vc6_gamma_entry pwl_r[SCALER6D_DSPGAMMA_NUM_POINTS];
	struct vc6_gamma_entry pwl_g[SCALER6D_DSPGAMMA_NUM_POINTS];
	struct vc6_gamma_entry pwl_b[SCALER6D_DSPGAMMA_NUM_POINTS];
	struct vc6_gamma_entry pwl_a[SCALER6D_DSPGAMMA_NUM_POINTS];
};

#define to_vc4_dev(dev)			(dev)
#define to_vc4_crtc(crtc)		((struct vc4_crtc *)(crtc))
#define to_vc4_crtc_state(state)	(state)

static int drm_color_lut_size(const struct drm_property_blob *blob)
{
	return blob->length / sizeof(struct drm_color_lut);
}

static bool vc6_hvs_write_gamma_entry(struct vc4_dev *vc4,
				      unsigned int chan, u32 park_line,
				      u32 offset,
				      struct vc6_gamma_entry *gamma)
{
	struct vc4_hvs *hvs = vc4->hvs;

	(void)chan;
	(void)park_line;

	HVS_WRITE(offset, gamma->x_c_terms);
	HVS_WRITE(offset + 4, gamma->grad_term);
	return true;
}

static void vc6_hvs_reset_gamma_pwl(struct vc4_crtc *vc4_crtc)
{
	unsigned int i;

	/* Linear, assuming a 12-bit pipeline. */
	for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++) {
		struct vc6_gamma_entry entry =
			vc6d_hvs_gamma_entry(i << 8, i << 12, 1 << 8);

		vc4_crtc->pwl_r[i] = entry;
		vc4_crtc->pwl_g[i] = entry;
		vc4_crtc->pwl_b[i] = entry;
		vc4_crtc->pwl_a[i] = entry;
	}
}

static bool vc6_hvs_pwl_write(struct vc4_dev *vc4, struct vc4_crtc *vc4_crtc,
			      unsigned int chan, u32 park_line)
{
	struct vc6_gamma_entry *pwl[] = {
		vc4_crtc->pwl_b, vc4_crtc->pwl_g, vc4_crtc->pwl_r, vc4_crtc->pwl_a
	};
	/* Alpha only valid on channel 2 */
	unsigned int num_comps = chan == 2 ? 4 : 3;
	unsigned int comp, i;
	u32 offset;

	offset = SCALER6D_DSPGAMMA_START +
		chan * SCALER6D_DSPGAMMA_CHAN_OFFSET;

	for (comp = 0; comp < num_comps; comp++) {
		for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++, offset += 8) {
			/* If a write wasn't accepted, the rest won't be. */
			if (!vc6_hvs_write_gamma_entry(vc4, chan, park_line,
						       offset, &pwl[comp][i]))
				return false;
		}
	}

	return true;
}

static void vc6_hvs_lut_load(struct drm_crtc *crtc)
{
	struct vc4_dev *vc4 = to_vc4_dev(crtc->dev);
	struct vc4_crtc *vc4_crtc = to_vc4_crtc(crtc);
	unsigned int chan = to_vc4_crtc_state(crtc->state)->assigned_channel;

	vc6_hvs_pwl_write(vc4, vc4_crtc, chan, 0);
}

static struct vc6_gamma_entry vc6_hvs_gamma_entry_from_lut(u16 lut_start,
							   u16 lut_end,
							   unsigned int i,
							   unsigned int step)
{
	u32 start = drm_color_lut_extract(lut_start, 12);
	u32 end = drm_color_lut_extract(lut_end, 12);

	/* Negative gradients not permitted by the hardware, so
	 * flatten such points out.
	 */
	if (end < start)
		end = start;

	/* Assume 12bit pipeline.
	 * X evenly spread over full range (12 bit).
	 * C as U12.4 format.
	 * Gradient as U4.8 format.
	 */
	return vc6d_hvs_gamma_entry(i << 8, start << 4,
				    ((end - start) << 4) / (step - 1));
}

static void vc6_hvs_update_gamma_lut(struct drm_crtc *crtc)
{
	struct vc4_crtc *vc4_crtc = to_vc4_crtc(crtc);
	struct drm_color_lut *lut = crtc->state->gamma_lut->data;
	unsigned int step, i;

	/* HVS6 has a 16 point piecewise linear function for each colour
	 * channel (including alpha on channel 2) on each display channel.
	 *
	 * Currently take a crude subsample of the gamma LUT, but this could
	 * be improved to implement curve fitting.
	 */
	step = crtc->gamma_size / SCALER6D_DSPGAMMA_NUM_POINTS;
	for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++) {
		const struct drm_color_lut *start = &lut[i * step];
		const struct drm_color_lut *end = &lut[(i + 1) * step - 1];

		vc4_crtc->pwl_r[i] =
			vc6_hvs_gamma_entry_from_lut(start->red, end->red, i, step);
		vc4_crtc->pwl_g[i] =
			vc6_hvs_gamma_entry_from_lut(start->green, end->green, i, step);
		vc4_crtc->pwl_b[i] =
			vc6_hvs_gamma_entry_from_lut(start->blue, end->blue, i, step);
	}

	vc6_hvs_lut_load(crtc);
}

/* Converts a DRM S31.32 sign-magnitude value to two's complement with
 * frac_bits fractional bits, saturating to width bits.
 */
static u32 vc5_ctm_to_fixed(u64 in, unsigned int frac_bits,
			    unsigned int width)
{
	s64 max = BIT_ULL(width - 1) - 1;
	s64 val = min_t(u64, (in & ~BIT_ULL(63)) >> (32 - frac_bits), max);

	if (in & BIT_ULL(63))
		val = -val;

	return val & GENMASK(width - 1, 0);
}

static void vc6d_hvs_load_ctm(struct vc4_hvs *hvs, unsigned int chan,
			      const struct drm_color_ctm *ctm)
{
	const u64 *m = ctm->matrix;
	unsigned int row;

	for (row = 0; row < 3; row++) {
		HVS_WRITE(SCALER6D_DISPX_CSC_MAT0(chan, row),
			  VC4_SET_FIELD(vc5_ctm_to_fixed(m[row * 3 + 0], 13, 16),
					SCALER6D_CSC_MAT0_RY));
		HVS_WRITE(SCALER6D_DISPX_CSC_MAT1(chan, row),
			  VC4_SET_FIELD(vc5_ctm_to_fixed(m[row * 3 + 1], 13, 16),
					SCALER6D_CSC_MAT1_GU) |
			  VC4_SET_FIELD(vc5_ctm_to_fixed(m[row * 3 + 2], 13, 16),
					SCALER6D_CSC_MAT1_BV));
		HVS_WRITE(SCALER6D_DISPX_CSC_CLAMP(chan, row),
			  VC4_SET_FIELD(0xfff, SCALER6D_CSC_CLAMP_HIGH) |
			  VC4_SET_FIELD(0, SCALER6D_CSC_CLAMP_LOW));
	}
	HVS_WRITE(SCALER6D_DISPX_CSC_CFG(chan), 0);
}

static void vc6c_hvs_load_ctm(struct vc4_hvs *hvs, unsigned int chan,
			      const struct drm_color_ctm *ctm)
{
	unsigned int row, col;

	HVS_WRITE(SCALER6C_CFC2_MA_LSHF(chan), 0);
	for (row = 0; row < 3; row++) {
		for (col = 0; col < 3; col++)
			HVS_WRITE(SCALER6C_CFC2_MA_COEFF(chan, row, col),
				  vc5_ctm_to_fixed(ctm->matrix[row * 3 + col],
						   22, 25));
		HVS_WRITE(SCALER6C_CFC2_MA_COEFF(chan, row, 3), 0);
	}
}

/* The gamma PWL and CSC matrix are bypassed unless CSC_EN is set as well. */
static void vc6d_hvs_enable_colour(struct vc4_hvs *hvs, unsigned int chan,
				   bool gamma, bool ctm)
{
	unsigned long flags;
	u32 reg;

	spin_lock_irqsave(&hvs->mm_lock, flags);
	reg = HVS_READ(SCALER6D_DITHERGAMMA);
	reg &= ~(SCALER6D_DITHERGAMMA_GAMMA(chan) |
		 SCALER6D_DITHERGAMMA_CSC(chan));
	if (gamma)
		reg |= SCALER6D_DITHERGAMMA_GAMMA(chan);
	if (ctm)
		reg |= SCALER6D_DITHERGAMMA_CSC(chan);
	HVS_WRITE(SCALER6D_DITHERGAMMA, reg);
	spin_unlock_irqrestore(&hvs->mm_lock, flags);

	reg = HVS_READ(SCALER6_DISPX_CTRL1(chan));
	reg &= ~SCALER6_DISPX_CTRL1_CSC_EN;
	if (gamma || ctm)
		reg |= SCALER6_DISPX_CTRL1_CSC_EN;
	HVS_WRITE(SCALER6_DISPX_CTRL1(chan), reg);
}

static void vc4_hvs_update_colour(struct vc4_hvs *hvs, struct drm_crtc *crtc,
				  bool stopped)
{
	struct drm_crtc_state *state = crtc->state;
	unsigned int chan = to_vc4_crtc_state(state)->assigned_channel;
	const struct drm_color_ctm *ctm = state->ctm ? state->ctm->data : NULL;
	u32 reg;

	(void)stopped;

	switch (hvs->vc4->gen) {
	case VC4_GEN_6_C:
		if (ctm)
			vc6c_hvs_load_ctm(hvs, chan, ctm);
		HVS_WRITE(SCALER6C_CFC2_NL_CSC_CTRL(chan),
			  ctm ? SCALER6C_CFC2_NL_CSC_CTRL_MA_EN : 0);

		reg = HVS_READ(SCALER6_DISPX_CTRL1(chan));
		reg &= ~SCALER6_DISPX_CTRL1_CSC_EN;
		if (ctm)
			reg |= SCALER6_DISPX_CTRL1_CSC_EN;
		HVS_WRITE(SCALER6_DISPX_CTRL1(chan), reg);
		break;

	case VC4_GEN_6_D:
		if (state->gamma_lut)
			vc6_hvs_update_gamma_lut(crtc);
		if (ctm)
			vc6d_hvs_load_ctm(hvs, chan, ctm);
		vc6d_hvs_enable_colour(hvs, chan, state->gamma_lut, ctm);
		break;

	default:
		break;
	}
}

static int vc5_hvs_colour_atomic_check(struct vc4_dev *vc4,
				       struct drm_crtc_state *crtc_state)
{
	/* S0.9 on GEN_5, otherwise 2 integer bits. */
	u64 ctm_max = vc4->gen == VC4_GEN_5 ? BIT_ULL(32) : BIT_ULL(34) - 1;
	unsigned int i;

	if (crtc_state->ctm) {
		struct drm_color_ctm *ctm = crtc_state->ctm->data;

		for (i = 0; i < ARRAY_SIZE(ctm->matrix); i++)
			if ((ctm->matrix[i] & ~BIT_ULL(63)) > ctm_max)
				return -EINVAL;
	}

	/* GEN_6_D applies gamma before the matrix, rather than after. */
	if (vc4->gen == VC4_GEN_6_D && crtc_state->gamma_lut && crtc_state->ctm)
		return -EINVAL;

	return 0;
}

/* The colour tests of vc4_hvs_atomic_check, vc4_hvs.c:1656-1666. */
static int vc4_hvs_atomic_check_colour(struct drm_crtc *crtc,
				       struct drm_crtc_state *crtc_state)
{
	struct vc4_dev *vc4 = to_vc4_dev(crtc->dev);

	/* The LUT is copied into fixed size arrays. */
	if (crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) != (int)crtc->gamma_size)
		return -EINVAL;

	if (vc4->gen > VC4_GEN_4) {
		int ret = vc5_hvs_colour_atomic_check(vc4, crtc_state);

		if (ret)
			return ret;
	}

	return 0;
}

struct drm_printer {
	char *buf;
	size_t cap;
	size_t len;
};

static void drm_printf(struct drm_printer *p, const char *f, ...)
{
	size_t room = p->len < p->cap ? p->cap - p->len : 0;
	va_list args;
	int n;

	va_start(args, f);
	n = vsnprintf(room ? p->buf + p->len : NULL, room, f, args);
	va_end(args);
	if (n > 0)
		p->len += n;
}

static int vc6_hvs_debugfs_gamma(struct vc4_hvs *hvs, struct drm_printer p,
				 size_t *len)
{
	unsigned int i, chan;
	u32 dispstat, dither_gamma;

	for (chan = 0; chan < SCALER_CHANNELS_COUNT; chan++) {
		u32 x_c, grad;
		u32 offset = SCALER6D_DSPGAMMA_START +
			chan * SCALER6D_DSPGAMMA_CHAN_OFFSET;

		dispstat = VC4_GET_FIELD(HVS_READ(SCALER6_DISPX_STATUS(chan)),
					 SCALER6_DISPX_STATUS_MODE);
		if (dispstat == SCALER6_DISPX_STATUS_MODE_DISABLED ||
		    dispstat == SCALER6_DISPX_STATUS_MODE_EOF) {
			drm_printf(&p, "HVS channel %u: disabled\n", chan);
			continue;
		}

		dither_gamma = HVS_READ(SCALER6D_DITHERGAMMA);
		if (!(dither_gamma & SCALER6D_DITHERGAMMA_GAMMA(chan))) {
			drm_printf(&p, "HVS channel %u: Gamma disabled\n", chan);
			continue;
		}

		drm_printf(&p, "HVS channel %u:\n", chan);
		drm_printf(&p, "  blue:\n");
		for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++, offset += 8) {
			x_c = HVS_READ(offset);
			grad = HVS_READ(offset + 4);
			drm_printf(&p, "  %08x %08x - x %u, c %u, grad %u\n",
				   x_c, grad,
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_X),
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_C),
				   grad);
		}
		drm_printf(&p, "  green:\n");
		for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++, offset += 8) {
			x_c = HVS_READ(offset);
			grad = HVS_READ(offset + 4);
			drm_printf(&p, "  %08x %08x - x %u, c %u, grad %u\n",
				   x_c, grad,
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_X),
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_C),
				   grad);
		}
		drm_printf(&p, "  red:\n");
		for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++, offset += 8) {
			x_c = HVS_READ(offset);
			grad = HVS_READ(offset + 4);
			drm_printf(&p, "  %08x %08x - x %u, c %u, grad %u\n",
				   x_c, grad,
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_X),
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_C),
				   grad);
		}

		/* Alpha only valid on channel 2 */
		if (chan != 2)
			continue;

		drm_printf(&p, "  alpha:\n");
		for (i = 0; i < SCALER6D_DSPGAMMA_NUM_POINTS; i++, offset += 8) {
			x_c = HVS_READ(offset);
			grad = HVS_READ(offset + 4);
			drm_printf(&p, "  %08x %08x - x %u, c %u, grad %u\n",
				   x_c, grad,
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_X),
				   VC4_GET_FIELD(x_c, SCALER6D_DSPGAMMA_OFF_C),
				   grad);
		}
	}
	*len = p.len;
	return 0;
}

static int drm_mode_crtc_set_gamma_size(struct drm_crtc *crtc, int gamma_size)
{
	crtc->gamma_size = gamma_size;
	return 0;
}

static void drm_crtc_enable_color_mgmt(struct drm_crtc *crtc,
				       u32 degamma_lut_size, bool has_ctm,
				       u32 gamma_lut_size)
{
	crtc->props->degamma_lut_size = degamma_lut_size;
	crtc->props->has_ctm = has_ctm;
	crtc->props->gamma_lut_size = gamma_lut_size;
}

/* The colour part of __vc4_crtc_init (vc4_crtc.c:1476-1487). */
static void vc4_crtc_init_colour(struct vc4_dev *vc4, struct vc4_crtc *vc4_crtc)
{
	struct drm_crtc *crtc = &vc4_crtc->base;

	if (vc4->gen == VC4_GEN_6_C) {
		/* No display gamma block on 2712C0. */
		drm_crtc_enable_color_mgmt(crtc, 0, true, 0);
	} else {
		/* This is a lie for hvs5 which uses a 16 point PWL, but it
		 * allows for something smarter than just 16 linearly spaced
		 * segments. Conversion is done in vc6_hvs_update_gamma_lut.
		 */
		drm_mode_crtc_set_gamma_size(crtc, 256);
		drm_crtc_enable_color_mgmt(crtc, 0, true, crtc->gamma_size);
		vc6_hvs_reset_gamma_pwl(vc4_crtc);
	}
}

/* Entry points */

/* The colour part of a CRTC state. Both blobs may be NULL. */
struct cref_colour_state {
	const struct drm_color_lut *gamma_lut;
	const struct drm_color_ctm *ctm;
	u32 gamma_lut_len;
	int gen;
};

_Static_assert(sizeof(struct cref_colour_state) == 24,
	       "CrefColourState (src/lib.rs) must match");

struct cref_colour_ctx {
	struct vc4_dev vc4;
	struct vc4_hvs hvs;
	struct vc4_crtc crtc;
	struct drm_crtc_state state;
	struct drm_property_blob lut, ctm;
	struct cref_colour_props props;
};

static void cref_colour_init(struct cref_colour_ctx *c,
			     const struct cref_colour_state *in,
			     unsigned int chan)
{
	*c = (struct cref_colour_ctx) { 0 };
	c->vc4.gen = in->gen;
	c->vc4.hvs = &c->hvs;
	c->hvs.vc4 = &c->vc4;
	c->crtc.base.dev = &c->vc4;
	c->crtc.base.state = &c->state;
	c->crtc.base.props = &c->props;
	c->state.assigned_channel = chan;
	if (in->gamma_lut) {
		c->lut.data = (void *)in->gamma_lut;
		c->lut.length = in->gamma_lut_len * sizeof(struct drm_color_lut);
		c->state.gamma_lut = &c->lut;
	}
	if (in->ctm) {
		c->ctm.data = (void *)in->ctm;
		c->ctm.length = sizeof(struct drm_color_ctm);
		c->state.ctm = &c->ctm;
	}
	vc4_crtc_init_colour(&c->vc4, &c->crtc);
}

/* vc4_hvs_update_colour over the register window @regs. Returns the number of
 * writes recorded in @out, or 0 when the window or @out was too small. */
u32 pigra_cref_hvs_update_colour(const struct cref_colour_state *in, u32 chan,
				 u32 *regs, u32 regs_words,
				 struct cref_mmio_write *out, u32 cap)
{
	struct cref_colour_ctx c;

	cref_colour_init(&c, in, chan);
	c.hvs.regs = regs;
	c.hvs.regs_bytes = regs_words * 4;
	c.hvs.out = out;
	c.hvs.cap = cap;
	vc4_hvs_update_colour(&c.hvs, &c.crtc.base, false);
	return c.hvs.overflow ? 0 : c.hvs.n;
}

int pigra_cref_hvs_colour_check(const struct cref_colour_state *in)
{
	struct cref_colour_ctx c;

	cref_colour_init(&c, in, 0);
	return vc4_hvs_atomic_check_colour(&c.crtc.base, &c.state);
}

void pigra_cref_crtc_colour_props(int gen, struct cref_colour_props *out)
{
	struct cref_colour_state in = { .gen = gen };
	struct cref_colour_ctx c;

	cref_colour_init(&c, &in, 0);
	*out = c.props;
	out->gamma_size = c.crtc.base.gamma_size;
}

/* The text of the `gamma` debugfs file over the register window @regs.
 * Returns its length; the text is cut at @cap. */
size_t pigra_cref_hvs_debugfs_gamma(int gen, u32 *regs, u32 regs_words,
				    char *buf, size_t cap)
{
	struct cref_colour_state in = { .gen = gen };
	struct drm_printer p = { .buf = buf, .cap = cap };
	struct cref_colour_ctx c;
	size_t len = 0;

	cref_colour_init(&c, &in, 0);
	c.hvs.regs = regs;
	c.hvs.regs_bytes = regs_words * 4;
	vc6_hvs_debugfs_gamma(&c.hvs, p, &len);
	return c.hvs.overflow ? 0 : len;
}
