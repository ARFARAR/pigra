/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the VC6 PHY arithmetic of pigra-hdmi: `vc6_phy_get_vco_freq`
 * from Linux 7.4 drivers/gpu/drm/vc4/vc4_hdmi_phy.c:605-628. The body is
 * unchanged; the out-parameter `*vco_div` and the return value become one
 * returned struct, as in `pigra_hdmi::phy::Vc6VcoFreq`.
 *
 * The Rust `vc6_get_vco_freq` returns an error for tmds_rate == 0, a rate out
 * of band and a divider runaway. This code has no such checks, so the caller
 * must stay in the HDMI 2.0 TMDS range (about 1.57 MHz to 600 MHz).
 */

#include <stdint.h>

/* vc4_hdmi_phy.c:605-606 */
#define VC6_VCO_MIN_FREQ	((uint64_t)8ULL * 1000ULL * 1000ULL * 1000ULL)
#define VC6_VCO_MAX_FREQ	((uint64_t)12ULL * 1000ULL * 1000ULL * 1000ULL)

/* Same layout as `pigra_hdmi::phy::Vc6VcoFreq` (`#[repr(C)]`): u64, u32 and
 * trailing padding, 16 bytes. */
struct cref_vc6_vco_freq {
	uint64_t vco_freq;
	uint32_t divisor;
	uint32_t _pad;	/* the padding, named */
};

/*
 * `vc6_phy_get_vco_freq` (vc4_hdmi_phy.c:608-628), with `*vco_div` returned in
 * `divisor`.
 *
 * `tmds_rate` must not be 0: the first loop would never end.
 */
struct cref_vc6_vco_freq pigra_cref_vc6_phy_get_vco_freq(uint64_t tmds_rate)
{
	uint32_t min_div;
	uint32_t max_div;
	uint32_t div;
	struct cref_vc6_vco_freq out;

	div = 0;
	while (tmds_rate * div * 10 < VC6_VCO_MIN_FREQ)
		div++;
	min_div = div;

	while (tmds_rate * (div + 1) * 10 < VC6_VCO_MAX_FREQ)
		div++;
	max_div = div;

	div = min_div + (max_div - min_div) / 2;

	out.divisor = div;
	out._pad = 0;
	out.vco_freq = tmds_rate * div * 10;
	return out;
}
