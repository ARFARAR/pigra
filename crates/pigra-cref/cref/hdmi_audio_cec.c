/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the HDMI audio (MAI) and CEC paths of pigra-hdmi, copied from
 * Linux 7.4:
 *
 *   lib/math/rational.c:35-107           rational_best_approximation
 *   drivers/gpu/drm/vc4/vc4_hdmi.c:
 *     262-271    vc4_hdmi_cec_update_clk_div (register read-modify-write)
 *     1874-1884  vc5_hdmi_channel_map
 *     1910-1929  vc4_hdmi_audio_set_mai_clock (MAI_SMP word)
 *     1937-1959  vc4_hdmi_set_n_cts
 *     2015-2020  vc4_hdmi_audio_startup (MAI_CTL write)
 *     2050-2052  vc4_hdmi_audio_reset (MAI_CTL writes)
 *     2071-2074  vc4_hdmi_audio_shutdown (MAI_CTL write)
 *     2090-2126  sample_rate_to_mai_fmt
 *     2162-2238  vc4_hdmi_audio_prepare (register block)
 *     2561-2585  vc4_cec_read_msg
 *     2705, 2729-2754  vc4_hdmi_cec_enable (register block)
 *     2828-2830  vc4_hdmi_cec_adap_log_addr (register read-modify-write)
 *     2862-2876  vc4_hdmi_cec_adap_transmit (register block)
 *   drivers/video/hdmi.c:
 *     35-52      hdmi_infoframe_checksum, hdmi_infoframe_set_checksum
 *     354-374    hdmi_audio_infoframe_init, hdmi_audio_infoframe_check_only
 *     391-456    hdmi_audio_infoframe_pack_payload, _pack_only
 *
 * Changes to the upstream text: HDMI_READ is an input word and HDMI_WRITE an
 * (offset, value) entry of a trace; the vc4_hdmi, drm and snd structs are
 * reduced to the scalars the bodies read; locking, drm_dev_enter, lockdep and
 * logging are left out. VC4_SET_FIELD has no WARN_ON: the Rust side returns an
 * error there, and the tests stay inside the fields.
 *
 * Three expressions differ, each marked "glue:" at its line:
 * `HDMI_CEC_*_DATA_1 + (i >> 2)`, an index into the register enum, is the byte
 * offset `+ 4 * (i >> 2)`; `msg[i + 3] << 24` has a (u32) cast, because the
 * kernel builds with -fno-strict-overflow and the host compiler does not (the
 * bits are the same); the `drm_err` and `return` of `read_msg` are
 * `return len`.
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

_Static_assert(sizeof(unsigned long) == 8,
	       "rational_best_approximation parity assumes LP64 (arm64 kernel)");

#define BIT(n)			(1U << (n))
#define ULONG_MAX		(~0UL)
#define min(a, b)		((a) < (b) ? (a) : (b))
#define GENMASK(h, l)		(((~0U) << (l)) & (~0U >> (31 - (h))))
#define VC4_MASK(high, low)	((u32)GENMASK(high, low))
/* FIELD_PREP (include/linux/bitfield.h): (val << __bf_shf(mask)) & mask. */
#define VC4_SET_FIELD(value, field) \
	((((u32)(value)) << __builtin_ctz(field##_MASK)) & (field##_MASK))

/* vc4_regs.h */
#define VC4_HDMI_MAI_CONFIG_FORMAT_REVERSE		BIT(27)
#define VC4_HDMI_MAI_CONFIG_BIT_REVERSE			BIT(26)
#define VC4_HDMI_MAI_CHANNEL_MASK_MASK			VC4_MASK(15, 0)
#define VC4_HDMI_AUDIO_PACKET_ZERO_DATA_ON_SAMPLE_FLAT		BIT(29)
#define VC4_HDMI_AUDIO_PACKET_ZERO_DATA_ON_INACTIVE_CHANNELS	BIT(24)
#define VC4_HDMI_AUDIO_PACKET_B_FRAME_IDENTIFIER_MASK		VC4_MASK(13, 10)
#define VC4_HDMI_AUDIO_PACKET_CEA_MASK_MASK			VC4_MASK(7, 0)
#define VC4_HDMI_MAI_FORMAT_AUDIO_FORMAT_MASK		VC4_MASK(23, 16)
enum {
	VC4_HDMI_MAI_FORMAT_PCM = 2,
	VC4_HDMI_MAI_FORMAT_HBR = 200,
};
#define VC4_HDMI_MAI_FORMAT_SAMPLE_RATE_MASK		VC4_MASK(15, 8)
enum {
	VC4_HDMI_MAI_SAMPLE_RATE_NOT_INDICATED = 0,
	VC4_HDMI_MAI_SAMPLE_RATE_8000 = 1,
	VC4_HDMI_MAI_SAMPLE_RATE_11025 = 2,
	VC4_HDMI_MAI_SAMPLE_RATE_12000 = 3,
	VC4_HDMI_MAI_SAMPLE_RATE_16000 = 4,
	VC4_HDMI_MAI_SAMPLE_RATE_22050 = 5,
	VC4_HDMI_MAI_SAMPLE_RATE_24000 = 6,
	VC4_HDMI_MAI_SAMPLE_RATE_32000 = 7,
	VC4_HDMI_MAI_SAMPLE_RATE_44100 = 8,
	VC4_HDMI_MAI_SAMPLE_RATE_48000 = 9,
	VC4_HDMI_MAI_SAMPLE_RATE_64000 = 10,
	VC4_HDMI_MAI_SAMPLE_RATE_88200 = 11,
	VC4_HDMI_MAI_SAMPLE_RATE_96000 = 12,
	VC4_HDMI_MAI_SAMPLE_RATE_128000 = 13,
	VC4_HDMI_MAI_SAMPLE_RATE_176400 = 14,
	VC4_HDMI_MAI_SAMPLE_RATE_192000 = 15,
};
#define VC4_HDMI_CRP_CFG_EXTERNAL_CTS_EN	BIT(24)
#define VC4_HDMI_CRP_CFG_N_MASK			VC4_MASK(19, 0)

#define VC4_HDMI_CEC_TX_STATUS_GOOD		BIT(30)
#define VC4_HDMI_CEC_REC_WRD_CNT_MASK		VC4_MASK(27, 24)
#define VC4_HDMI_CEC_REC_WRD_CNT_SHIFT		24
#define VC4_HDMI_CEC_START_XMIT_BEGIN		BIT(20)
#define VC4_HDMI_CEC_MESSAGE_LENGTH_MASK	VC4_MASK(19, 16)
#define VC4_HDMI_CEC_MESSAGE_LENGTH_SHIFT	16
#define VC4_HDMI_CEC_ADDR_MASK			VC4_MASK(15, 12)
#define VC4_HDMI_CEC_ADDR_SHIFT			12
#define VC4_HDMI_CEC_DIV_CLK_CNT_MASK		VC4_MASK(11, 0)
#define VC4_HDMI_CEC_DIV_CLK_CNT_SHIFT		0
#define VC4_HDMI_CEC_CNT_TO_1500_US_SHIFT	24
#define VC4_HDMI_CEC_CNT_TO_1300_US_SHIFT	17
#define VC4_HDMI_CEC_CNT_TO_800_US_SHIFT	11
#define VC4_HDMI_CEC_CNT_TO_600_US_SHIFT	5
#define VC4_HDMI_CEC_CNT_TO_400_US_SHIFT	0
#define VC4_HDMI_CEC_CNT_TO_2750_US_SHIFT	24
#define VC4_HDMI_CEC_CNT_TO_2400_US_SHIFT	16
#define VC4_HDMI_CEC_CNT_TO_2050_US_SHIFT	8
#define VC4_HDMI_CEC_CNT_TO_1700_US_SHIFT	0
#define VC4_HDMI_CEC_CNT_TO_4300_US_SHIFT	24
#define VC4_HDMI_CEC_CNT_TO_3900_US_SHIFT	16
#define VC4_HDMI_CEC_CNT_TO_3600_US_SHIFT	8
#define VC4_HDMI_CEC_CNT_TO_3500_US_SHIFT	0
#define VC4_HDMI_CEC_TX_SW_RESET		BIT(27)
#define VC4_HDMI_CEC_RX_SW_RESET		BIT(26)
#define VC4_HDMI_CEC_CNT_TO_4700_US_MASK	VC4_MASK(15, 8)
#define VC4_HDMI_CEC_CNT_TO_4700_US_SHIFT	8
#define VC4_HDMI_CEC_CNT_TO_4500_US_MASK	VC4_MASK(7, 0)
#define VC4_HDMI_CEC_CNT_TO_4500_US_SHIFT	0

#define VC4_HD_MAI_CTL_DLATE			BIT(15)
#define VC4_HD_MAI_CTL_CHALIGN			BIT(13)
#define VC4_HD_MAI_CTL_WHOLSMP			BIT(12)
#define VC4_HD_MAI_CTL_FLUSH			BIT(9)
#define VC4_HD_MAI_CTL_CHNUM_MASK		VC4_MASK(7, 4)
#define VC4_HD_MAI_CTL_ENABLE			BIT(3)
#define VC4_HD_MAI_CTL_ERRORE			BIT(2)
#define VC4_HD_MAI_CTL_ERRORF			BIT(1)
#define VC4_HD_MAI_CTL_RESET			BIT(0)
#define VC4_HD_MAI_THR_PANICHIGH_MASK		VC4_MASK(29, 24)
#define VC4_HD_MAI_THR_PANICLOW_MASK		VC4_MASK(21, 16)
#define VC4_HD_MAI_THR_DREQHIGH_MASK		VC4_MASK(13, 8)
#define VC4_HD_MAI_THR_DREQLOW_MASK		VC4_MASK(5, 0)
#define VC6_D_HD_MAI_THR_PANICHIGH_MASK		VC4_MASK(29, 23)
#define VC6_D_HD_MAI_THR_PANICLOW_MASK		VC4_MASK(21, 15)
#define VC6_D_HD_MAI_THR_DREQHIGH_MASK		VC4_MASK(13, 7)
#define VC6_D_HD_MAI_THR_DREQLOW_MASK		VC4_MASK(6, 0)
#define VC4_HD_MAI_SMP_N_MASK			VC4_MASK(31, 8)
#define VC4_HD_MAI_SMP_N_SHIFT			8
#define VC4_HD_MAI_SMP_M_MASK			VC4_MASK(7, 0)
#define VC4_HD_MAI_SMP_M_SHIFT			0

/* vc4_hdmi_regs.h, vc6_hdmi_hdmi0_fields[]: the core and CEC rows */
#define HDMI_MAI_CHANNEL_MAP		0x0a4	/* :462 */
#define HDMI_MAI_CONFIG			0x0a8	/* :463 */
#define HDMI_AUDIO_PACKET_CONFIG	0x0c0	/* :448 */
#define HDMI_CRP_CFG			0x0d0	/* :451 */
#define HDMI_CTS_0			0x0d4	/* :452 */
#define HDMI_CTS_1			0x0d8	/* :453 */
#define HDMI_CEC_CNTRL_1		0x010	/* :513 */
#define HDMI_CEC_CNTRL_2		0x014	/* :514 */
#define HDMI_CEC_CNTRL_3		0x018	/* :515 */
#define HDMI_CEC_CNTRL_4		0x01c	/* :516 */
#define HDMI_CEC_CNTRL_5		0x020	/* :517 */
#define HDMI_CEC_TX_DATA_1		0x028	/* :518 */

/* vc4_drv.h:85-90 */
enum vc4_gen { VC4_GEN_4, VC4_GEN_5, VC4_GEN_6_C, VC4_GEN_6_D };

/* vc4_hdmi.c:116; include/sound/asoundef.h:27 */
#define CEC_CLOCK_FREQ 40000
#define IEC958_AES0_NONAUDIO	(1<<1)

/* The write trace. */
struct cref_mmio_write {
	uint32_t offset;
	uint32_t value;
};

struct cref_trace {
	struct cref_mmio_write *out;
	uint32_t cap;
	uint32_t n;
};

static void trace_write(struct cref_trace *t, uint32_t offset, uint32_t value)
{
	if (t->n < t->cap) {
		t->out[t->n].offset = offset;
		t->out[t->n].value = value;
	}
	t->n++;
}

/* lib/math/rational.c:35-107 */
static void rational_best_approximation(
	unsigned long given_numerator, unsigned long given_denominator,
	unsigned long max_numerator, unsigned long max_denominator,
	unsigned long *best_numerator, unsigned long *best_denominator)
{
	unsigned long n, d, n0, d0, n1, d1, n2, d2;
	n = given_numerator;
	d = given_denominator;
	n0 = d1 = 0;
	n1 = d0 = 1;

	for (;;) {
		unsigned long dp, a;

		if (d == 0)
			break;
		dp = d;
		a = n / d;
		d = n % d;
		n = dp;

		n2 = n0 + a * n1;
		d2 = d0 + a * d1;

		if ((n2 > max_numerator) || (d2 > max_denominator)) {
			unsigned long t = ULONG_MAX;

			if (d1)
				t = (max_denominator - d0) / d1;
			if (n1)
				t = min(t, (max_numerator - n0) / n1);

			if (!d1 || 2u * t > a || (2u * t == a && d0 * dp > d1 * d)) {
				n1 = n0 + t * n1;
				d1 = d0 + t * d1;
			}
			break;
		}
		n0 = n1;
		n1 = n2;
		d0 = d1;
		d1 = d2;
	}
	*best_numerator = n1;
	*best_denominator = d1;
}

void pigra_cref_rational_best_approximation(
	unsigned long given_numerator, unsigned long given_denominator,
	unsigned long max_numerator, unsigned long max_denominator,
	unsigned long *best_numerator, unsigned long *best_denominator)
{
	rational_best_approximation(given_numerator, given_denominator,
				    max_numerator, max_denominator,
				    best_numerator, best_denominator);
}

/* vc4_hdmi_audio_set_mai_clock, vc4_hdmi.c:1910-1929 */
u32 pigra_cref_mai_smp_word(u32 hsm_clock, unsigned int samplerate)
{
	unsigned long n, m;

	rational_best_approximation(hsm_clock, samplerate,
				    VC4_HD_MAI_SMP_N_MASK >>
				    VC4_HD_MAI_SMP_N_SHIFT,
				    (VC4_HD_MAI_SMP_M_MASK >>
				     VC4_HD_MAI_SMP_M_SHIFT) + 1,
				    &n, &m);

	return VC4_SET_FIELD(n, VC4_HD_MAI_SMP_N) |
	       VC4_SET_FIELD(m - 1, VC4_HD_MAI_SMP_M);
}

/* vc4_hdmi_set_n_cts, vc4_hdmi.c:1937-1947 */
struct cref_n_cts {
	u32 n;
	u32 cts;
};

struct cref_n_cts pigra_cref_hdmi_n_cts(int mode_clock, unsigned int samplerate)
{
	struct cref_n_cts out;
	u32 n, cts;
	u64 tmp;

	n = 128 * samplerate / 1000;
	tmp = (u64)(mode_clock * 1000) * n;
	tmp /= 128 * samplerate;	/* do_div(tmp, 128 * samplerate) */
	cts = tmp;

	out.n = n;
	out.cts = cts;
	return out;
}

/* vc5_hdmi_channel_map, vc4_hdmi.c:1874-1884 */
u32 pigra_cref_vc5_hdmi_channel_map(u32 channel_mask)
{
	int i;
	u32 channel_map = 0;

	for (i = 0; i < 8; i++) {
		if (channel_mask & BIT(i))
			channel_map |= i << (4 * i);
	}
	return channel_map;
}

/* sample_rate_to_mai_fmt, vc4_hdmi.c:2090-2126 */
static int sample_rate_to_mai_fmt(int samplerate)
{
	switch (samplerate) {
	case 8000:
		return VC4_HDMI_MAI_SAMPLE_RATE_8000;
	case 11025:
		return VC4_HDMI_MAI_SAMPLE_RATE_11025;
	case 12000:
		return VC4_HDMI_MAI_SAMPLE_RATE_12000;
	case 16000:
		return VC4_HDMI_MAI_SAMPLE_RATE_16000;
	case 22050:
		return VC4_HDMI_MAI_SAMPLE_RATE_22050;
	case 24000:
		return VC4_HDMI_MAI_SAMPLE_RATE_24000;
	case 32000:
		return VC4_HDMI_MAI_SAMPLE_RATE_32000;
	case 44100:
		return VC4_HDMI_MAI_SAMPLE_RATE_44100;
	case 48000:
		return VC4_HDMI_MAI_SAMPLE_RATE_48000;
	case 64000:
		return VC4_HDMI_MAI_SAMPLE_RATE_64000;
	case 88200:
		return VC4_HDMI_MAI_SAMPLE_RATE_88200;
	case 96000:
		return VC4_HDMI_MAI_SAMPLE_RATE_96000;
	case 128000:
		return VC4_HDMI_MAI_SAMPLE_RATE_128000;
	case 176400:
		return VC4_HDMI_MAI_SAMPLE_RATE_176400;
	case 192000:
		return VC4_HDMI_MAI_SAMPLE_RATE_192000;
	default:
		return VC4_HDMI_MAI_SAMPLE_RATE_NOT_INDICATED;
	}
}

/* The register block of vc4_hdmi_audio_prepare, vc4_hdmi.c:2162-2238 */
struct cref_audio_prepare_in {
	u32 hd_mai_ctl;		/* variant->registers[HDMI_MAI_CTL].offset */
	u32 hd_mai_thr;
	u32 hd_mai_fmt;
	u32 hd_mai_smp;
	u32 hsm_clock;		/* clk_get_rate(audio_clock), :1918 */
	unsigned int sample_rate;	/* params->sample_rate */
	int channels;		/* params->channels */
	u8 iec_status0;		/* params->iec.status[0] */
	int mode_clock;		/* saved_adjusted_mode.crtc_clock, kHz */
	int gen;		/* vc4->gen */
};

u32 pigra_cref_hdmi_audio_prepare_writes(const struct cref_audio_prepare_in *in,
					 struct cref_mmio_write *out)
{
	struct cref_trace t = { .out = out, .cap = 16, .n = 0 };
	unsigned int sample_rate = in->sample_rate;
	unsigned int channels = in->channels;
	u32 audio_packet_config, channel_mask;
	u32 channel_map;
	u32 mai_audio_format;
	u32 mai_sample_rate;
	struct cref_n_cts ncts;

	/* vc4_hdmi_audio_set_mai_clock(vc4_hdmi, sample_rate), :2162 */
	trace_write(&t, in->hd_mai_smp,
		    pigra_cref_mai_smp_word(in->hsm_clock, sample_rate));

	/* Also reached on xrun recovery, where startup is not called */
	trace_write(&t, in->hd_mai_ctl,
		   VC4_HD_MAI_CTL_RESET |
		   VC4_HD_MAI_CTL_FLUSH |
		   VC4_HD_MAI_CTL_DLATE |
		   VC4_HD_MAI_CTL_ERRORE |
		   VC4_HD_MAI_CTL_ERRORF);
	trace_write(&t, in->hd_mai_ctl,
		   VC4_SET_FIELD(channels, VC4_HD_MAI_CTL_CHNUM) |
		   VC4_HD_MAI_CTL_WHOLSMP |
		   VC4_HD_MAI_CTL_CHALIGN |
		   VC4_HD_MAI_CTL_ENABLE);

	mai_sample_rate = sample_rate_to_mai_fmt(sample_rate);
	if (in->iec_status0 & IEC958_AES0_NONAUDIO &&
	    in->channels == 8)
		mai_audio_format = VC4_HDMI_MAI_FORMAT_HBR;
	else
		mai_audio_format = VC4_HDMI_MAI_FORMAT_PCM;
	trace_write(&t, in->hd_mai_fmt,
		   VC4_SET_FIELD(mai_sample_rate,
				 VC4_HDMI_MAI_FORMAT_SAMPLE_RATE) |
		   VC4_SET_FIELD(mai_audio_format,
				 VC4_HDMI_MAI_FORMAT_AUDIO_FORMAT));

	/* The B frame identifier should match the value used by alsa-lib (8) */
	audio_packet_config =
		VC4_HDMI_AUDIO_PACKET_ZERO_DATA_ON_SAMPLE_FLAT |
		VC4_HDMI_AUDIO_PACKET_ZERO_DATA_ON_INACTIVE_CHANNELS |
		VC4_SET_FIELD(0x8, VC4_HDMI_AUDIO_PACKET_B_FRAME_IDENTIFIER);

	channel_mask = GENMASK(channels - 1, 0);
	audio_packet_config |= VC4_SET_FIELD(channel_mask,
					     VC4_HDMI_AUDIO_PACKET_CEA_MASK);

	/* Set the MAI threshold */
	switch (in->gen) {
	case VC4_GEN_6_D:
		trace_write(&t, in->hd_mai_thr,
			   VC4_SET_FIELD(0x10, VC6_D_HD_MAI_THR_PANICHIGH) |
			   VC4_SET_FIELD(0x10, VC6_D_HD_MAI_THR_PANICLOW) |
			   VC4_SET_FIELD(0x1c, VC6_D_HD_MAI_THR_DREQHIGH) |
			   VC4_SET_FIELD(0x1c, VC6_D_HD_MAI_THR_DREQLOW));
		break;
	case VC4_GEN_6_C:
	case VC4_GEN_5:
		trace_write(&t, in->hd_mai_thr,
			   VC4_SET_FIELD(0x10, VC4_HD_MAI_THR_PANICHIGH) |
			   VC4_SET_FIELD(0x10, VC4_HD_MAI_THR_PANICLOW) |
			   VC4_SET_FIELD(0x1c, VC4_HD_MAI_THR_DREQHIGH) |
			   VC4_SET_FIELD(0x1c, VC4_HD_MAI_THR_DREQLOW));
		break;
	default:
		break;
	}

	trace_write(&t, HDMI_MAI_CONFIG,
		   VC4_HDMI_MAI_CONFIG_BIT_REVERSE |
		   VC4_HDMI_MAI_CONFIG_FORMAT_REVERSE |
		   VC4_SET_FIELD(channel_mask, VC4_HDMI_MAI_CHANNEL_MASK));

	channel_map = pigra_cref_vc5_hdmi_channel_map(channel_mask);
	trace_write(&t, HDMI_MAI_CHANNEL_MAP, channel_map);
	trace_write(&t, HDMI_AUDIO_PACKET_CONFIG, audio_packet_config);

	/* vc4_hdmi_set_n_cts(vc4_hdmi, sample_rate), :2238: its writes, :1949-1959 */
	ncts = pigra_cref_hdmi_n_cts(in->mode_clock, sample_rate);
	trace_write(&t, HDMI_CRP_CFG,
		   VC4_HDMI_CRP_CFG_EXTERNAL_CTS_EN |
		   VC4_SET_FIELD(ncts.n, VC4_HDMI_CRP_CFG_N));
	trace_write(&t, HDMI_CTS_0, ncts.cts);
	trace_write(&t, HDMI_CTS_1, ncts.cts);

	return t.n;
}

/* The MAI_CTL write of vc4_hdmi_audio_startup, vc4_hdmi.c:2015-2020 */
u32 pigra_cref_hdmi_audio_startup_writes(u32 hd_mai_ctl, struct cref_mmio_write *out)
{
	struct cref_trace t = { .out = out, .cap = 16, .n = 0 };

	trace_write(&t, hd_mai_ctl,
		   VC4_HD_MAI_CTL_RESET |
		   VC4_HD_MAI_CTL_FLUSH |
		   VC4_HD_MAI_CTL_DLATE |
		   VC4_HD_MAI_CTL_ERRORE |
		   VC4_HD_MAI_CTL_ERRORF);
	return t.n;
}

/* The MAI_CTL write of vc4_hdmi_audio_shutdown (vc4_hdmi.c:2071-2074), then
 * those of vc4_hdmi_audio_reset (:2050-2052). The stop of the audio infoframe
 * (:2044) writes to the core bank and is left out. */
u32 pigra_cref_hdmi_audio_shutdown_writes(u32 hd_mai_ctl, struct cref_mmio_write *out)
{
	struct cref_trace t = { .out = out, .cap = 16, .n = 0 };

	trace_write(&t, hd_mai_ctl,
		   VC4_HD_MAI_CTL_DLATE |
		   VC4_HD_MAI_CTL_ERRORE |
		   VC4_HD_MAI_CTL_ERRORF);
	trace_write(&t, hd_mai_ctl, VC4_HD_MAI_CTL_RESET);
	trace_write(&t, hd_mai_ctl, VC4_HD_MAI_CTL_ERRORF);
	trace_write(&t, hd_mai_ctl, VC4_HD_MAI_CTL_FLUSH);
	return t.n;
}

/* CEC */

/* vc4_hdmi.c:2705 */
u32 pigra_cref_cec_usecs(void)
{
	const u32 usecs = 1000000 / CEC_CLOCK_FREQ;

	return usecs;
}

/* vc4_hdmi_cec_update_clk_div, vc4_hdmi.c:262-271; `value` is the HDMI_READ. */
u32 pigra_cref_cec_update_clk_div(u32 value, unsigned long cec_rate)
{
	u16 clk_cnt;

	value &= ~VC4_HDMI_CEC_DIV_CLK_CNT_MASK;

	/*
	 * Set the clock divider: the hsm_clock rate and this divider
	 * setting will give a 40 kHz CEC clock.
	 */
	clk_cnt = cec_rate / CEC_CLOCK_FREQ;
	value |= clk_cnt << VC4_HDMI_CEC_DIV_CLK_CNT_SHIFT;
	return value;
}

/* The register block of vc4_hdmi_cec_enable, vc4_hdmi.c:2729-2754 */
u32 pigra_cref_cec_enable_writes(u32 cntrl5, struct cref_mmio_write *out, u32 cap)
{
	struct cref_trace t = { .out = out, .cap = cap, .n = 0 };
	/* clock period in microseconds */
	const u32 usecs = 1000000 / CEC_CLOCK_FREQ;
	u32 val;

	val = cntrl5;
	val &= ~(VC4_HDMI_CEC_TX_SW_RESET | VC4_HDMI_CEC_RX_SW_RESET |
		 VC4_HDMI_CEC_CNT_TO_4700_US_MASK |
		 VC4_HDMI_CEC_CNT_TO_4500_US_MASK);
	val |= ((4700 / usecs) << VC4_HDMI_CEC_CNT_TO_4700_US_SHIFT) |
	       ((4500 / usecs) << VC4_HDMI_CEC_CNT_TO_4500_US_SHIFT);

	trace_write(&t, HDMI_CEC_CNTRL_5, val |
		   VC4_HDMI_CEC_TX_SW_RESET | VC4_HDMI_CEC_RX_SW_RESET);
	trace_write(&t, HDMI_CEC_CNTRL_5, val);
	trace_write(&t, HDMI_CEC_CNTRL_2,
		   ((1500 / usecs) << VC4_HDMI_CEC_CNT_TO_1500_US_SHIFT) |
		   ((1300 / usecs) << VC4_HDMI_CEC_CNT_TO_1300_US_SHIFT) |
		   ((800 / usecs) << VC4_HDMI_CEC_CNT_TO_800_US_SHIFT) |
		   ((600 / usecs) << VC4_HDMI_CEC_CNT_TO_600_US_SHIFT) |
		   ((400 / usecs) << VC4_HDMI_CEC_CNT_TO_400_US_SHIFT));
	trace_write(&t, HDMI_CEC_CNTRL_3,
		   ((2750 / usecs) << VC4_HDMI_CEC_CNT_TO_2750_US_SHIFT) |
		   ((2400 / usecs) << VC4_HDMI_CEC_CNT_TO_2400_US_SHIFT) |
		   ((2050 / usecs) << VC4_HDMI_CEC_CNT_TO_2050_US_SHIFT) |
		   ((1700 / usecs) << VC4_HDMI_CEC_CNT_TO_1700_US_SHIFT));
	trace_write(&t, HDMI_CEC_CNTRL_4,
		   ((4300 / usecs) << VC4_HDMI_CEC_CNT_TO_4300_US_SHIFT) |
		   ((3900 / usecs) << VC4_HDMI_CEC_CNT_TO_3900_US_SHIFT) |
		   ((3600 / usecs) << VC4_HDMI_CEC_CNT_TO_3600_US_SHIFT) |
		   ((3500 / usecs) << VC4_HDMI_CEC_CNT_TO_3500_US_SHIFT));
	return t.n;
}

/* vc4_hdmi_cec_adap_log_addr, vc4_hdmi.c:2828-2830; `cntrl1` is the HDMI_READ. */
u32 pigra_cref_cec_log_addr_word(u32 cntrl1, u8 log_addr)
{
	return (cntrl1 & ~VC4_HDMI_CEC_ADDR_MASK) |
	       (log_addr & 0xf) << VC4_HDMI_CEC_ADDR_SHIFT;
}

/* vc4_hdmi_cec_adap_transmit, vc4_hdmi.c:2862-2876; `msg_bytes` has 16 bytes. */
u32 pigra_cref_cec_transmit_writes(const u8 *msg_bytes, u32 len, u32 cntrl1,
				   struct cref_mmio_write *out, u32 cap)
{
	struct cref_trace t = { .out = out, .cap = cap, .n = 0 };
	struct { u32 len; u8 msg[16]; } m, *msg = &m;
	unsigned int i;
	u32 val;

	msg->len = len;
	memcpy(msg->msg, msg_bytes, sizeof(msg->msg));

	for (i = 0; i < msg->len; i += 4)
		trace_write(&t, HDMI_CEC_TX_DATA_1 + 4 * (i >> 2),	/* glue: offset */
			   (msg->msg[i]) |
			   (msg->msg[i + 1] << 8) |
			   (msg->msg[i + 2] << 16) |
			   ((u32)msg->msg[i + 3] << 24));	/* glue: cast */

	val = cntrl1;
	val &= ~VC4_HDMI_CEC_START_XMIT_BEGIN;
	trace_write(&t, HDMI_CEC_CNTRL_1, val);
	val &= ~VC4_HDMI_CEC_MESSAGE_LENGTH_MASK;
	val |= (msg->len - 1) << VC4_HDMI_CEC_MESSAGE_LENGTH_SHIFT;
	val |= VC4_HDMI_CEC_START_XMIT_BEGIN;

	trace_write(&t, HDMI_CEC_CNTRL_1, val);
	return t.n;
}

/* vc4_cec_read_msg, vc4_hdmi.c:2561-2585; rx[k] is HDMI_READ(RX_DATA_1 + k). */
u32 pigra_cref_cec_read_msg(u32 cntrl1, const u32 *rx, u8 *msg_out)
{
	struct { u32 len; u8 msg[16]; } m = { 0 }, *msg = &m;
	unsigned int i;

	msg->len = 1 + ((cntrl1 & VC4_HDMI_CEC_REC_WRD_CNT_MASK) >>
					VC4_HDMI_CEC_REC_WRD_CNT_SHIFT);

	if (msg->len > 16)
		return msg->len;	/* glue: drm_err + return */

	for (i = 0; i < msg->len; i += 4) {
		u32 val = rx[i >> 2];

		msg->msg[i] = val & 0xff;
		msg->msg[i + 1] = (val >> 8) & 0xff;
		msg->msg[i + 2] = (val >> 16) & 0xff;
		msg->msg[i + 3] = (val >> 24) & 0xff;
	}
	memcpy(msg_out, msg->msg, sizeof(msg->msg));
	return msg->len;
}

/* The audio infoframe, drivers/video/hdmi.c */
#define HDMI_INFOFRAME_TYPE_AUDIO	0x84	/* include/linux/hdmi.h:61 */
#define HDMI_INFOFRAME_HEADER_SIZE	4	/* include/linux/hdmi.h:73 */
#define HDMI_AUDIO_INFOFRAME_SIZE	10	/* include/linux/hdmi.h:76 */
#define EINVAL 22
#define ENOSPC 28

/* include/linux/hdmi.h:346-359, the enums as int */
struct hdmi_audio_infoframe {
	int type;
	unsigned char version;
	unsigned char length;
	unsigned char channels;
	int coding_type;
	int sample_size;
	int sample_frequency;
	int coding_type_ext;
	unsigned char channel_allocation;
	unsigned char level_shift_value;
	_Bool downmix_inhibit;
};

static u8 hdmi_infoframe_checksum(const u8 *ptr, size_t size)
{
	u8 csum = 0;
	size_t i;

	/* compute checksum */
	for (i = 0; i < size; i++)
		csum += ptr[i];

	return 256 - csum;
}

static void hdmi_infoframe_set_checksum(void *buffer, size_t size)
{
	u8 *ptr = buffer;

	ptr[3] = hdmi_infoframe_checksum(buffer, size);
}

static int hdmi_audio_infoframe_init(struct hdmi_audio_infoframe *frame)
{
	memset(frame, 0, sizeof(*frame));

	frame->type = HDMI_INFOFRAME_TYPE_AUDIO;
	frame->version = 1;
	frame->length = HDMI_AUDIO_INFOFRAME_SIZE;

	return 0;
}

static int hdmi_audio_infoframe_check_only(const struct hdmi_audio_infoframe *frame)
{
	if (frame->type != HDMI_INFOFRAME_TYPE_AUDIO ||
	    frame->version != 1 ||
	    frame->length != HDMI_AUDIO_INFOFRAME_SIZE)
		return -EINVAL;

	return 0;
}

static void
hdmi_audio_infoframe_pack_payload(const struct hdmi_audio_infoframe *frame,
				  u8 *buffer)
{
	u8 channels;

	if (frame->channels >= 2)
		channels = frame->channels - 1;
	else
		channels = 0;

	buffer[0] = ((frame->coding_type & 0xf) << 4) | (channels & 0x7);
	buffer[1] = ((frame->sample_frequency & 0x7) << 2) |
		 (frame->sample_size & 0x3);
	buffer[2] = frame->coding_type_ext & 0x1f;
	buffer[3] = frame->channel_allocation;
	buffer[4] = (frame->level_shift_value & 0xf) << 3;

	if (frame->downmix_inhibit)
		buffer[4] |= BIT(7);
}

static ssize_t hdmi_audio_infoframe_pack_only(const struct hdmi_audio_infoframe *frame,
					      void *buffer, size_t size)
{
	u8 *ptr = buffer;
	size_t length;
	int ret;

	ret = hdmi_audio_infoframe_check_only(frame);
	if (ret)
		return ret;

	length = HDMI_INFOFRAME_HEADER_SIZE + frame->length;

	if (size < length)
		return -ENOSPC;

	memset(buffer, 0, size);

	ptr[0] = frame->type;
	ptr[1] = frame->version;
	ptr[2] = frame->length;
	ptr[3] = 0; /* checksum */

	hdmi_audio_infoframe_pack_payload(frame,
					  ptr + HDMI_INFOFRAME_HEADER_SIZE);

	hdmi_infoframe_set_checksum(buffer, length);

	return length;
}

/* init, the two fields the hdmi-codec fills for each stream, pack_only. */
ssize_t pigra_cref_hdmi_audio_infoframe_pack_only(u8 channels, u8 channel_allocation,
						  u8 *buffer, size_t size)
{
	struct hdmi_audio_infoframe frame;

	hdmi_audio_infoframe_init(&frame);
	frame.channels = channels;
	frame.channel_allocation = channel_allocation;
	return hdmi_audio_infoframe_pack_only(&frame, buffer, size);
}
