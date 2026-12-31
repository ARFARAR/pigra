// SPDX-License-Identifier: GPL-2.0-only
//! VC6 (BCM2712) HDMI PHY bring-up. Mirrors the vc6_* functions of vc4_hdmi_phy.c:608–1207; the
//! BCM2835 and BCM2711 PHYs are not used on the Pi 5.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    phy::{
        OSCILLATOR_FREQUENCY, PHY_CTL_0, PHY_CTL_1, PHY_CTL_2, PHY_CTL_CK, PLL_CFG, PLL_MISC_0,
        PLL_MISC_1, PLL_MISC_2, PLL_MISC_3, PLL_MISC_4, PLL_MISC_5, PLL_MISC_6, PLL_MISC_7,
        PLL_MISC_8, PLL_POST_KDIV, PLL_POWERUP_CTL, PLL_REFCLK, PLL_RESET_CTL, PLL_VCOCLK_DIV,
        POWERUP_CTL, RESET_CTL, TMDS_CLK_WORD_SEL, VC6_HDMI_PHY_SETTINGS, VC6_VCO_DIV_MAX,
        VC6_VCO_MAX_FREQ, VC6_VCO_MIN_FREQ, Vc6PhyLaneSettings, Vc6PhySettings, phy_ctrl_chx,
        pll_cfg, pll_post_kdiv, pll_powerup_ctl, pll_refclk, pll_reset_ctl, pll_vcoclk_div,
        powerup_ctl,
    },
    rm::{RM_OFFSET, rm_offset},
};

use super::HdmiError;

/// TMDS character rate above which the PHY uses 10-bit TMDS word select mode.
/// `vc4_hdmi_phy.c:1171`: `if (pixel_freq >= 340000000) word_sel = 3;`
const TMDS_CLK_WORD_SEL_HIGH_THRESHOLD: u64 = 340_000_000;

/// Word select value for TMDS rate >= 340 MHz. vc4_hdmi_phy.c:1172.
const TMDS_CLK_WORD_SEL_HIGH: u32 = 3;

/// Word select value for TMDS rate < 340 MHz. vc4_hdmi_phy.c:1174.
const TMDS_CLK_WORD_SEL_LOW: u32 = 0;

/// Constant written to PLL_MISC_0 during PLL bring-up. vc4_hdmi_phy.c:974.
const PLL_MISC_0_INIT: u32 = 0x810c_6000;
/// Constant written to PLL_MISC_1 during PLL bring-up. vc4_hdmi_phy.c:975.
const PLL_MISC_1_INIT: u32 = 0x00b8_c451;
/// Constant written to PLL_MISC_2 during PLL bring-up. vc4_hdmi_phy.c:976.
const PLL_MISC_2_INIT: u32 = 0x4640_2e31;
/// Constant written to PLL_MISC_3 during PLL bring-up. vc4_hdmi_phy.c:977.
const PLL_MISC_3_INIT: u32 = 0x00b8_c005;
/// Constant written to PLL_MISC_4 during PLL bring-up. vc4_hdmi_phy.c:978.
const PLL_MISC_4_INIT: u32 = 0x4241_0261;
/// Constant written to PLL_MISC_5 during PLL bring-up. vc4_hdmi_phy.c:979.
const PLL_MISC_5_INIT: u32 = 0xcc02_1001;
/// Constant written to PLL_MISC_6 during PLL bring-up. vc4_hdmi_phy.c:980.
const PLL_MISC_6_INIT: u32 = 0xc830_1c80;
/// Constant written to PLL_MISC_7 during PLL bring-up. vc4_hdmi_phy.c:981.
const PLL_MISC_7_INIT: u32 = 0xb080_4444;
/// Constant written to PLL_MISC_8 during PLL bring-up. vc4_hdmi_phy.c:982.
const PLL_MISC_8_INIT: u32 = 0xf80f_8000;

/// REFFRQ value written to PLL_REFCLK: OSCILLATOR_FREQUENCY in MHz.
/// `VC4_SET_FIELD(54, VC6_HDMI_TX_PHY_PLL_REFCLK_REFFRQ)` — vc4_hdmi_phy.c:986.
const PLL_REFCLK_REFFRQ: u32 = 54;

/// RESET_CTL value written after PLL_MISC block to release resets.
/// `HDMI_WRITE(HDMI_TX_PHY_RESET_CTL, 0x7f)` — vc4_hdmi_phy.c:988.
const RESET_CTL_RELEASE: u32 = 0x7f;

/// POST_KDIV CLK0_SEL value written during PLL bring-up.
/// `VC4_SET_FIELD(2, VC6_HDMI_TX_PHY_PLL_POST_KDIV_CLK0_SEL)` — vc4_hdmi_phy.c:1004.
const PLL_POST_KDIV_CLK0_SEL: u32 = 2;

/// POST_KDIV KDIV value written during PLL bring-up.
/// `VC4_SET_FIELD(1, VC6_HDMI_TX_PHY_PLL_POST_KDIV_KDIV)` — vc4_hdmi_phy.c:1005.
const PLL_POST_KDIV_KDIV: u32 = 1;

/// VCO frequency + divisor returned by `vc6_get_vco_freq`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vc6VcoFreq {
    /// Computed VCO frequency in Hz.
    pub vco_freq: u64,
    /// Divisor applied: `vco_freq = tmds_rate * divisor * 10`.
    pub divisor: u32,
}

/// Identifies which PHY lane channel to read settings for.
///
/// Maps to `enum vc4_hdmi_phy_channel` values (`PHY_LANE_0/1/2/CK`)
/// as used in `vc6_hdmi_phy_init` (vc4_hdmi_phy.c:1007–1131).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vc6PhyChannel {
    /// Data lane 0 (`PHY_LANE_0`).
    Lane0,
    /// Data lane 1 (`PHY_LANE_1`).
    Lane1,
    /// Data lane 2 (`PHY_LANE_2`).
    Lane2,
    /// Clock lane (`PHY_LANE_CK`).
    Clock,
}

/// Inputs to `vc6_init` describing the TMDS rate and per-CTL lane mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vc6PhyInitInputs {
    /// TMDS character rate in Hz.
    pub tmds_rate: u64,
    /// Mapping from physical CTL register index (0=CTL_0, 1=CTL_1, 2=CTL_2,
    /// 3=CTL_CK) to logical PHY channel. Mirrors `variant->phy_lane_mapping[]`
    /// (vc4_hdmi.c:3494–3499, :3522–3527): both hdmi0 and hdmi1 use the natural order.
    pub lane_mapping: [Vc6PhyChannel; 4],
}

/// Find a VCO divisor placing `tmds_rate * div * 10` in [VC6_VCO_MIN_FREQ, VC6_VCO_MAX_FREQ].
///
/// Mirrors `vc6_phy_get_vco_freq` (vc4_hdmi_phy.c:608–628), which never fails. This one returns
/// `Err(TmdsRateOutOfRange)` when no divisor in [1, `VC6_VCO_DIV_MAX`] fits (deviation DEV-130).
///
/// For `tmds_rate > 0` the first loop increments `div` at least once (`tmds_rate * 0 * 10 = 0` is
/// below VC6_VCO_MIN_FREQ), so `min_div >= 1`. The final range check covers a rate whose
/// `min_div = 1` already gives `vco_freq > VC6_VCO_MAX_FREQ`.
///
/// `const fn` so that `src/asm_canary.rs` can check the result at compile time.
pub const fn vc6_get_vco_freq(tmds_rate: u64) -> Result<Vc6VcoFreq, HdmiError> {
    if tmds_rate == 0 {
        return Err(HdmiError::TmdsRateOutOfRange { rate: 0 });
    }

    // The C loop: find min_div such that tmds_rate*div*10 >= VCO_MIN.
    let mut div: u32 = 0;
    // saturating_mul: a product that would overflow becomes u64::MAX, which is >= VCO_MIN_FREQ and
    // ends the loop.
    while tmds_rate.saturating_mul(div as u64).saturating_mul(10) < VC6_VCO_MIN_FREQ {
        div = div.saturating_add(1);
        if div > VC6_VCO_DIV_MAX {
            // No divisor up to VC6_VCO_DIV_MAX reaches the band.
            return Err(HdmiError::TmdsRateOutOfRange { rate: tmds_rate });
        }
    }
    let min_div = div;

    // Find max_div such that tmds_rate*(div+1)*10 < VCO_MAX_FREQ.
    while tmds_rate
        .saturating_mul((div + 1) as u64)
        .saturating_mul(10)
        < VC6_VCO_MAX_FREQ
    {
        div = div.saturating_add(1);
        if div > VC6_VCO_DIV_MAX {
            break;
        }
    }
    let max_div = div;

    // C picks the midpoint: min_div + (max_div - min_div) / 2.
    div = min_div + (max_div - min_div) / 2;

    let vco_freq = tmds_rate.saturating_mul(div as u64).saturating_mul(10);

    // Reject a frequency outside the band. Two comparisons, because `RangeInclusive::contains` is
    // not callable in a `const fn`.
    if vco_freq < VC6_VCO_MIN_FREQ || vco_freq > VC6_VCO_MAX_FREQ {
        return Err(HdmiError::TmdsRateOutOfRange { rate: tmds_rate });
    }

    Ok(Vc6VcoFreq {
        vco_freq,
        divisor: div,
    })
}

/// Compute the RM offset from a VCO frequency.
///
/// Mirrors `phy_get_rm_offset` (vc4_hdmi_phy.c:250–262).
///
/// `offset = vco_freq * 2; offset <<= 22; offset /= fref; offset >>= 2;`
/// where `fref = OSCILLATOR_FREQUENCY = 54_000_000`.
///
/// The result is stored in `HDMI_RM_OFFSET` bits [30:0] (RM_OFFSET_MASK).
///
/// `const fn` for the same reason as `vc6_get_vco_freq` above.
pub const fn vc6_get_rm_offset(vco_freq: u64) -> u64 {
    // vc4_hdmi_phy.c:256–259: offset = vco_freq * 2; offset <<= 22; do_div(offset, fref); offset >>= 2;
    let offset = (vco_freq.saturating_mul(2) << 22) / OSCILLATOR_FREQUENCY;
    offset >> 2
}

/// Select the PHY settings row for a given TMDS character rate.
///
/// Mirrors `vc6_phy_get_settings` (vc4_hdmi_phy.c:913–931).
///
/// Saturates to the last row when `tmds_rate` exceeds the highest range,
/// matching the C `/* try the max setting anyway */` comment (vc4_hdmi_phy.c:929).
pub fn vc6_get_settings(tmds_rate: u64) -> &'static Vc6PhySettings {
    for s in VC6_HDMI_PHY_SETTINGS.iter() {
        if tmds_rate >= s.tmds_min && tmds_rate <= s.tmds_max {
            return s;
        }
    }
    // Saturate to last row — vc4_hdmi_phy.c:929–930.
    &VC6_HDMI_PHY_SETTINGS[VC6_HDMI_PHY_SETTINGS.len() - 1]
}

/// Select per-channel lane settings from a settings row.
///
/// Mirrors `vc6_phy_get_channel_settings` (vc4_hdmi_phy.c:933–943).
///
/// `Clock` takes `settings.clock`; data lane N takes `settings.data[N]`.
pub fn vc6_get_channel_settings(
    settings: &'static Vc6PhySettings,
    channel: Vc6PhyChannel,
) -> &'static Vc6PhyLaneSettings {
    match channel {
        Vc6PhyChannel::Clock => &settings.clock,
        Vc6PhyChannel::Lane0 => &settings.data[0],
        Vc6PhyChannel::Lane1 => &settings.data[1],
        Vc6PhyChannel::Lane2 => &settings.data[2],
    }
}

/// Pack a `Vc6PhyLaneSettings` into the 32-bit CTL register value.
///
/// Applies every field via the `phy_ctrl_chx` masks + shifts.
/// Each `VC4_SET_FIELD(val, FIELD)` = `(val << FIELD_SHIFT) & FIELD_MASK`.
fn pack_lane_ctl(s: &Vc6PhyLaneSettings) -> u32 {
    fn set_field(val: u32, mask: u32) -> u32 {
        // Shift = position of lowest set bit in mask.
        let shift = mask.trailing_zeros();
        (val << shift) & mask
    }
    set_field(s.ext_current_ctl, phy_ctrl_chx::EXT_CURRENT_CTL_MASK)
        | set_field(s.ffe_enable, phy_ctrl_chx::FFE_ENABLE_MASK)
        | set_field(s.slew_rate_ctl, phy_ctrl_chx::SLEW_RATE_CTL_MASK)
        | set_field(s.ffe_post_tap_en, phy_ctrl_chx::FFE_POST_TAP_EN_MASK)
        | set_field(s.ldmos_bias_ctl, phy_ctrl_chx::LDMOS_BIAS_CTL_MASK)
        | set_field(s.com_mode_ldmos_en, phy_ctrl_chx::COM_MODE_LDMOS_EN_MASK)
        | set_field(s.edge_sel, phy_ctrl_chx::EDGE_SEL_MASK)
        | set_field(
            s.ext_current_src_hs_en,
            phy_ctrl_chx::EXT_CURRENT_SRC_HS_EN_MASK,
        )
        | set_field(s.term_ctl, phy_ctrl_chx::TERM_CTL_MASK)
        | set_field(s.ext_current_src_en, phy_ctrl_chx::EXT_CURRENT_SRC_EN_MASK)
        | set_field(s.int_current_src_en, phy_ctrl_chx::INT_CURRENT_SRC_EN_MASK)
        | set_field(s.int_current_ctl, phy_ctrl_chx::INT_CURRENT_CTL_MASK)
        | set_field(
            s.int_current_src_hs_en,
            phy_ctrl_chx::INT_CURRENT_SRC_HS_EN_MASK,
        )
        | set_field(
            s.main_tap_current_select,
            phy_ctrl_chx::MAIN_TAP_CURRENT_SELECT_MASK,
        )
        | set_field(
            s.post_tap_current_select,
            phy_ctrl_chx::POST_TAP_CURRENT_SELECT_MASK,
        )
        | set_field(
            s.slew_ctl_slow_loading,
            phy_ctrl_chx::SLEW_CTL_SLOW_LOADING_MASK,
        )
        | set_field(
            s.slew_ctl_slow_driving,
            phy_ctrl_chx::SLEW_CTL_SLOW_DRIVING_MASK,
        )
        | set_field(s.ffe_pre_tap_en, phy_ctrl_chx::FFE_PRE_TAP_EN_MASK)
}

/// Reset the PHY to a known-off state.
///
/// Mirrors `vc6_hdmi_reset_phy` (vc4_hdmi_phy.c:945–952).
///
/// Three writes in order:
/// 1. `phy[RESET_CTL] = 0`
/// 2. `phy[POWERUP_CTL] = 0`
/// 3. `phy[PLL_POST_KDIV] = BYPASS_EN` (set bypass bit)
///
/// All three registers are in the `VC5_PHY` region.
pub fn vc6_reset_phy<P: MmioBank>(phy: &P) {
    // vc4_hdmi_phy.c:949
    phy.write32(RESET_CTL, 0);
    // vc4_hdmi_phy.c:950
    phy.write32(POWERUP_CTL, 0);
    // vc4_hdmi_phy.c:951
    phy.write32(PLL_POST_KDIV, pll_post_kdiv::BYPASS_EN);
}

/// Full PLL + lane bring-up sequence for VC6 PHY.
///
/// Mirrors `vc6_hdmi_phy_init` (vc4_hdmi_phy.c:954–1198).
///
/// Region mapping:
/// - `phy` bank: all `VC5_PHY_REG(...)` registers (RESET_CTL, POWERUP_CTL,
///   PLL_MISC_0–8, PLL_REFCLK, PLL_POST_KDIV, PLL_VCOCLK_DIV, PLL_CFG,
///   PHY_CTL_0/1/2/CK, TMDS_CLK_WORD_SEL, PLL_POWERUP_CTL, PLL_RESET_CTL).
/// - `rm` bank: `VC5_RM_REG(HDMI_RM_OFFSET, 0x018)` only.
///
/// `hw_lock`, which the C function takes, is not taken here.
pub fn vc6_init<P, R>(phy: &P, rm: &R, inputs: &Vc6PhyInitInputs) -> Result<(), HdmiError>
where
    P: MmioBank,
    R: MmioBank,
{
    let tmds_rate = inputs.tmds_rate;

    // Compute VCO frequency + divisor first, so that an error comes before any MMIO.
    let Vc6VcoFreq {
        vco_freq,
        divisor: vco_div,
    } = vc6_get_vco_freq(tmds_rate)?;

    // Step 1: reset PHY — vc4_hdmi_phy.c:972.
    vc6_reset_phy(phy);

    // Step 2: write PLL_MISC constants — vc4_hdmi_phy.c:974–982.
    phy.write32(PLL_MISC_0, PLL_MISC_0_INIT);
    phy.write32(PLL_MISC_1, PLL_MISC_1_INIT);
    phy.write32(PLL_MISC_2, PLL_MISC_2_INIT);
    phy.write32(PLL_MISC_3, PLL_MISC_3_INIT);
    phy.write32(PLL_MISC_4, PLL_MISC_4_INIT);
    phy.write32(PLL_MISC_5, PLL_MISC_5_INIT);
    phy.write32(PLL_MISC_6, PLL_MISC_6_INIT);
    phy.write32(PLL_MISC_7, PLL_MISC_7_INIT);
    phy.write32(PLL_MISC_8, PLL_MISC_8_INIT);

    // Step 3: program reference clock — vc4_hdmi_phy.c:984–986.
    // `VC4_SET_FIELD(54, REFFRQ)` = (54 << 0) & REFFRQ_MASK = 54 & 0x3ff = 54.
    phy.write32(
        PLL_REFCLK,
        pll_refclk::REFCLK_SEL_CMOS | (PLL_REFCLK_REFFRQ & pll_refclk::REFFRQ_MASK),
    );

    // Step 4: release RESET_CTL to 0x7f — vc4_hdmi_phy.c:988.
    phy.write32(RESET_CTL, RESET_CTL_RELEASE);

    // Step 5: write RM_OFFSET (RM region) — vc4_hdmi_phy.c:990–993.
    let rm_off = vc6_get_rm_offset(vco_freq) as u32;
    rm.write32(
        RM_OFFSET,
        rm_offset::ONLY | ((rm_off << rm_offset::OFFSET_SHIFT) & rm_offset::OFFSET_MASK),
    );

    // Step 6: write VCO clock divider — vc4_hdmi_phy.c:995–998.
    phy.write32(
        PLL_VCOCLK_DIV,
        pll_vcoclk_div::VCODIV_EN | (vco_div & pll_vcoclk_div::VCODIV_MASK),
    );

    // Step 7: write PLL_CFG PDIV=0 — vc4_hdmi_phy.c:1000–1001.
    phy.write32(PLL_CFG, (0u32 << pll_cfg::PDIV_SHIFT) & pll_cfg::PDIV_MASK);

    // Step 8: write PLL_POST_KDIV — vc4_hdmi_phy.c:1003–1005.
    phy.write32(
        PLL_POST_KDIV,
        ((PLL_POST_KDIV_CLK0_SEL << pll_post_kdiv::CLK0_SEL_MASK.trailing_zeros())
            & pll_post_kdiv::CLK0_SEL_MASK)
            | (PLL_POST_KDIV_KDIV & pll_post_kdiv::KDIV_MASK),
    );

    // Step 9: per-lane CTL writes — vc4_hdmi_phy.c:1007–1169.
    let settings = vc6_get_settings(tmds_rate);

    // Physical CTL_0 uses lane_mapping[0]. vc4_hdmi_phy.c:1007–1046.
    let ch0 = vc6_get_channel_settings(settings, inputs.lane_mapping[0]);
    phy.write32(PHY_CTL_0, pack_lane_ctl(ch0));

    // Physical CTL_1 uses lane_mapping[1]. vc4_hdmi_phy.c:1048–1087.
    let ch1 = vc6_get_channel_settings(settings, inputs.lane_mapping[1]);
    phy.write32(PHY_CTL_1, pack_lane_ctl(ch1));

    // Physical CTL_2 uses lane_mapping[2]. vc4_hdmi_phy.c:1089–1128.
    let ch2 = vc6_get_channel_settings(settings, inputs.lane_mapping[2]);
    phy.write32(PHY_CTL_2, pack_lane_ctl(ch2));

    // CTL_CK uses lane_mapping[3]. vc4_hdmi_phy.c:1130–1169.
    let ck = vc6_get_channel_settings(settings, inputs.lane_mapping[3]);
    phy.write32(PHY_CTL_CK, pack_lane_ctl(ck));

    // Step 10: TMDS clock word select — vc4_hdmi_phy.c:1171–1175.
    let word_sel = if tmds_rate >= TMDS_CLK_WORD_SEL_HIGH_THRESHOLD {
        TMDS_CLK_WORD_SEL_HIGH
    } else {
        TMDS_CLK_WORD_SEL_LOW
    };
    phy.write32(TMDS_CLK_WORD_SEL, word_sel);

    // Step 11: power up lanes — vc4_hdmi_phy.c:1177–1184.
    phy.write32(
        POWERUP_CTL,
        powerup_ctl::BG_PWRUP
            | powerup_ctl::LDO_PWRUP
            | powerup_ctl::BIAS_PWRUP
            | powerup_ctl::TX_CK_PWRUP
            | powerup_ctl::TX_2_PWRUP
            | powerup_ctl::TX_1_PWRUP
            | powerup_ctl::TX_0_PWRUP,
    );

    // Step 12: power up PLL — vc4_hdmi_phy.c:1186–1187.
    phy.write32(PLL_POWERUP_CTL, pll_powerup_ctl::PLL_PWRUP);

    // Step 13: release PLL reset (two RMW writes) — vc4_hdmi_phy.c:1189–1195.
    // First: clear PLL_RESETB.
    let pll_rst = phy.read32(PLL_RESET_CTL);
    phy.write32(PLL_RESET_CTL, pll_rst & !pll_reset_ctl::PLL_RESETB);

    // Then: set PLL_RESETB (release).
    let pll_rst2 = phy.read32(PLL_RESET_CTL);
    phy.write32(PLL_RESET_CTL, pll_rst2 | pll_reset_ctl::PLL_RESETB);

    Ok(())
}

/// Disable the VC6 PHY by resetting it to a known-off state.
///
/// Mirrors `vc6_hdmi_phy_disable` (vc4_hdmi_phy.c:1200–1207).
/// Delegates to `vc6_reset_phy`.
pub fn vc6_disable<P: MmioBank>(phy: &P) {
    vc6_reset_phy(phy);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;
    use std::vec::Vec;

    use pigra_regs::hdmi::{
        phy::{
            PHY_CTL_0, PHY_CTL_1, PHY_CTL_2, PHY_CTL_CK, PLL_MISC_0, PLL_MISC_1, PLL_MISC_2,
            PLL_MISC_3, PLL_MISC_4, PLL_MISC_5, PLL_MISC_6, PLL_MISC_7, PLL_MISC_8, PLL_POST_KDIV,
            PLL_POWERUP_CTL, PLL_REFCLK, PLL_RESET_CTL, PLL_VCOCLK_DIV, POWERUP_CTL, RESET_CTL,
            TMDS_CLK_WORD_SEL, VC6_HDMI_PHY_SETTINGS, pll_post_kdiv, pll_powerup_ctl,
            pll_reset_ctl, powerup_ctl,
        },
        rm::RM_OFFSET,
    };
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use crate::HdmiError;
    use crate::phy::{
        PLL_MISC_0_INIT, PLL_MISC_1_INIT, PLL_MISC_2_INIT, PLL_MISC_3_INIT, PLL_MISC_4_INIT,
        PLL_MISC_5_INIT, PLL_MISC_6_INIT, PLL_MISC_7_INIT, PLL_MISC_8_INIT, Vc6PhyChannel,
        Vc6PhyInitInputs, vc6_disable, vc6_get_channel_settings, vc6_get_rm_offset,
        vc6_get_settings, vc6_get_vco_freq, vc6_init, vc6_reset_phy,
    };

    // ── Natural lane mapping (BCM2712 hdmi0 and hdmi1 both use this) ─────────
    const NATURAL_MAPPING: [Vc6PhyChannel; 4] = [
        Vc6PhyChannel::Lane0,
        Vc6PhyChannel::Lane1,
        Vc6PhyChannel::Lane2,
        Vc6PhyChannel::Clock,
    ];

    // ═════════════════════════════════════════════════════════════════════════
    // Pure-function tests
    // ═════════════════════════════════════════════════════════════════════════

    // ── vc6_get_vco_freq ─────────────────────────────────────────────────────

    /// 1080p60 TMDS rate = 148_500_000 Hz.
    /// min_div = 6: 148.5M * 5 * 10 = 7.425G is below 8G, 148.5M * 6 * 10 = 8.91G is not.
    /// max_div = 8: 148.5M * 8 * 10 = 11.88G is below 12G, 148.5M * 9 * 10 = 13.365G is not.
    /// The midpoint is 6 + (8 - 6) / 2 = 7.
    #[test]
    fn vco_freq_1080p60() {
        let r = vc6_get_vco_freq(148_500_000).unwrap();
        assert_eq!(r.divisor, 7, "1080p60 divisor");
        assert_eq!(r.vco_freq, 148_500_000u64 * 7 * 10);
        // Verify VCO is in band.
        assert!(r.vco_freq >= 8_000_000_000);
        assert!(r.vco_freq <= 12_000_000_000);
    }

    /// 4Kp30 TMDS rate = 297_000_000 Hz.
    /// min_div = 3: 297M * 2 * 10 = 5.94G is below 8G, 297M * 3 * 10 = 8.91G is not.
    /// max_div = 4: 297M * 4 * 10 = 11.88G is below 12G, 297M * 5 * 10 = 14.85G is not.
    /// The midpoint is 3 + (4 - 3) / 2 = 3.
    #[test]
    fn vco_freq_4kp30() {
        let r = vc6_get_vco_freq(297_000_000).unwrap();
        assert_eq!(r.divisor, 3, "4Kp30 divisor");
        assert_eq!(r.vco_freq, 297_000_000u64 * 3 * 10);
        assert!(r.vco_freq >= 8_000_000_000);
        assert!(r.vco_freq <= 12_000_000_000);
    }

    /// 4Kp60 TMDS rate = 594_000_000 Hz.
    /// min_div = 2: 594M * 1 * 10 = 5.94G is below 8G, 594M * 2 * 10 = 11.88G is not.
    /// max_div = 2: 594M * 3 * 10 = 17.82G is not below 12G.
    /// The midpoint is 2.
    #[test]
    fn vco_freq_4kp60() {
        let r = vc6_get_vco_freq(594_000_000).unwrap();
        assert_eq!(r.divisor, 2, "4Kp60 divisor");
        assert_eq!(r.vco_freq, 594_000_000u64 * 2 * 10);
        assert!(r.vco_freq >= 8_000_000_000);
        assert!(r.vco_freq <= 12_000_000_000);
    }

    /// Rate 0 is an error.
    #[test]
    fn vco_freq_rate_zero_errors() {
        assert_eq!(
            vc6_get_vco_freq(0),
            Err(HdmiError::TmdsRateOutOfRange { rate: 0 })
        );
    }

    /// An absurdly high rate is an error: no divisor brings it into the band.
    #[test]
    fn vco_freq_absurd_high_errors() {
        // 1 THz: min_div = 1 already gives 1e12 * 1 * 10 = 10e12, above VC6_VCO_MAX_FREQ (12e9), so
        // the final range check fails.
        assert_eq!(
            vc6_get_vco_freq(1_000_000_000_000),
            Err(HdmiError::TmdsRateOutOfRange {
                rate: 1_000_000_000_000
            })
        );
    }

    // ── vc6_get_rm_offset ────────────────────────────────────────────────────

    /// For 1080p60: vco = 148_500_000 * 7 * 10 = 10_395_000_000.
    /// offset = ((10_395_000_000 * 2) << 22) / 54_000_000 >> 2
    ///   = 1_614_807_040 >> 2 = 403_701_760
    /// It is non-zero and fits the 31-bit field.
    #[test]
    fn rm_offset_1080p60_nonzero() {
        let vco = 148_500_000u64 * 7 * 10;
        let off = vc6_get_rm_offset(vco);
        assert!(off > 0, "RM offset must be non-zero");
        assert!(off <= 0x7fff_ffff, "RM offset must fit in 31-bit field");
    }

    /// For 4Kp30: vco = 297_000_000 * 3 * 10 = 8_910_000_000.
    #[test]
    fn rm_offset_4kp30_nonzero() {
        let vco = 297_000_000u64 * 3 * 10;
        let off = vc6_get_rm_offset(vco);
        assert!(off > 0);
        assert!(off <= 0x7fff_ffff);
    }

    /// For 4Kp60: vco = 594_000_000 * 2 * 10 = 11_880_000_000.
    #[test]
    fn rm_offset_4kp60_nonzero() {
        let vco = 594_000_000u64 * 2 * 10;
        let off = vc6_get_rm_offset(vco);
        assert!(off > 0);
        assert!(off <= 0x7fff_ffff);
    }

    /// Monotonicity: a higher VCO gives a higher offset.
    #[test]
    fn rm_offset_monotone() {
        let lo = vc6_get_rm_offset(8_000_000_000);
        let hi = vc6_get_rm_offset(12_000_000_000);
        assert!(hi > lo, "RM offset must increase with VCO frequency");
    }

    // ── vc6_get_settings ─────────────────────────────────────────────────────

    /// rate=0: row 0 (min=0, max=222M).
    #[test]
    fn settings_rate_zero_returns_row0() {
        let s = vc6_get_settings(0);
        assert_eq!(s.tmds_min, 0);
        assert_eq!(s.tmds_max, 222_000_000);
    }

    /// rate=221_999_999: row 0.
    #[test]
    fn settings_rate_below_222m_returns_row0() {
        let s = vc6_get_settings(221_999_999);
        assert_eq!(s.tmds_min, 0);
    }

    /// rate=222_000_000: row 0 (max of row 0 = 222_000_000, inclusive).
    #[test]
    fn settings_rate_222m_returns_row0() {
        let s = vc6_get_settings(222_000_000);
        assert_eq!(s.tmds_max, 222_000_000);
        assert_eq!(s.tmds_min, 0);
    }

    /// rate=222_000_001: row 1 (min of row 1 = 222_000_001).
    #[test]
    fn settings_rate_222m_plus1_returns_row1() {
        let s = vc6_get_settings(222_000_001);
        assert_eq!(s.tmds_min, 222_000_001);
    }

    /// rate=296_999_999: row 1.
    #[test]
    fn settings_rate_below_297m_returns_row1() {
        let s = vc6_get_settings(296_999_999);
        assert_eq!(s.tmds_min, 222_000_001);
    }

    /// rate=297_000_000: row 1 (max of row 1 = 297_000_000).
    #[test]
    fn settings_rate_297m_returns_row1() {
        let s = vc6_get_settings(297_000_000);
        assert_eq!(s.tmds_min, 222_000_001);
        assert_eq!(s.tmds_max, 297_000_000);
    }

    /// rate=297_000_001: row 2.
    #[test]
    fn settings_rate_297m_plus1_returns_row2() {
        let s = vc6_get_settings(297_000_001);
        assert_eq!(s.tmds_min, 297_000_001);
    }

    /// rate=597_000_044: row 2 (max of row 2 = 597_000_044).
    #[test]
    fn settings_rate_597m44_returns_row2() {
        let s = vc6_get_settings(597_000_044);
        assert_eq!(s.tmds_max, 597_000_044);
    }

    /// rate=1_000_000_000 saturates to row 2 (last row).
    #[test]
    fn settings_rate_absurd_saturates_row2() {
        let s = vc6_get_settings(1_000_000_000);
        assert_eq!(s.tmds_min, 297_000_001);
        assert_eq!(s.tmds_max, 597_000_044);
    }

    // ── vc6_get_channel_settings ─────────────────────────────────────────────

    /// Lane0 maps to data[0].
    #[test]
    fn channel_settings_lane0_maps_to_data0() {
        let s = &VC6_HDMI_PHY_SETTINGS[0];
        let cs = vc6_get_channel_settings(s, Vc6PhyChannel::Lane0);
        assert!(core::ptr::eq(cs, &s.data[0]));
    }

    /// Lane1 maps to data[1].
    #[test]
    fn channel_settings_lane1_maps_to_data1() {
        let s = &VC6_HDMI_PHY_SETTINGS[0];
        let cs = vc6_get_channel_settings(s, Vc6PhyChannel::Lane1);
        assert!(core::ptr::eq(cs, &s.data[1]));
    }

    /// Lane2 maps to data[2].
    #[test]
    fn channel_settings_lane2_maps_to_data2() {
        let s = &VC6_HDMI_PHY_SETTINGS[0];
        let cs = vc6_get_channel_settings(s, Vc6PhyChannel::Lane2);
        assert!(core::ptr::eq(cs, &s.data[2]));
    }

    /// Clock maps to clock field.
    #[test]
    fn channel_settings_clock_maps_to_clock() {
        let s = &VC6_HDMI_PHY_SETTINGS[0];
        let cs = vc6_get_channel_settings(s, Vc6PhyChannel::Clock);
        assert!(core::ptr::eq(cs, &s.clock));
    }

    // ═════════════════════════════════════════════════════════════════════════
    // MMIO tests
    // ═════════════════════════════════════════════════════════════════════════

    // ── vc6_reset_phy ────────────────────────────────────────────────────────

    /// vc6_reset_phy writes exactly 3 registers in order:
    /// RESET_CTL=0, POWERUP_CTL=0, PLL_POST_KDIV=BYPASS_EN.
    #[test]
    fn reset_phy_golden_write_sequence() {
        let phy = RecordingBank::new();
        vc6_reset_phy(&phy);
        let writes = phy.writes.borrow();
        assert_eq!(writes.len(), 3, "reset_phy must write exactly 3 registers");
        assert_eq!(writes[0], (RESET_CTL, 0), "RESET_CTL=0");
        assert_eq!(writes[1], (POWERUP_CTL, 0), "POWERUP_CTL=0");
        assert_eq!(
            writes[2],
            (PLL_POST_KDIV, pll_post_kdiv::BYPASS_EN),
            "PLL_POST_KDIV=BYPASS_EN"
        );
    }

    // ── vc6_disable ──────────────────────────────────────────────────────────

    /// vc6_disable produces same 3-write sequence as vc6_reset_phy.
    #[test]
    fn disable_same_sequence_as_reset_phy() {
        let phy_reset = RecordingBank::new();
        vc6_reset_phy(&phy_reset);

        let phy_disable = RecordingBank::new();
        vc6_disable(&phy_disable);

        assert_eq!(
            *phy_reset.writes.borrow(),
            *phy_disable.writes.borrow(),
            "vc6_disable must produce same sequence as vc6_reset_phy"
        );
    }

    // ── vc6_init error path ──────────────────────────────────────────────────

    /// vc6_init with rate=0 returns Err before any MMIO write.
    #[test]
    fn init_invalid_rate_errors_before_mmio() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 0,
            lane_mapping: NATURAL_MAPPING,
        };
        let err = vc6_init(&phy, &rm, &inputs);
        assert_eq!(err, Err(HdmiError::TmdsRateOutOfRange { rate: 0 }));
        assert!(
            phy.writes.borrow().is_empty(),
            "no writes to phy bank on error"
        );
        assert!(
            rm.writes.borrow().is_empty(),
            "no writes to rm bank on error"
        );
    }

    // ── vc6_init PLL_MISC block ──────────────────────────────────────────────

    /// For 1080p60, the PLL_MISC block (9 writes) appears after reset_phy (3 writes).
    #[test]
    fn init_writes_pll_misc_block_1080p60() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        // Writes 3..11 are PLL_MISC_0..8 (after 3 reset_phy writes).
        assert_eq!(writes[3], (PLL_MISC_0, PLL_MISC_0_INIT), "PLL_MISC_0");
        assert_eq!(writes[4], (PLL_MISC_1, PLL_MISC_1_INIT), "PLL_MISC_1");
        assert_eq!(writes[5], (PLL_MISC_2, PLL_MISC_2_INIT), "PLL_MISC_2");
        assert_eq!(writes[6], (PLL_MISC_3, PLL_MISC_3_INIT), "PLL_MISC_3");
        assert_eq!(writes[7], (PLL_MISC_4, PLL_MISC_4_INIT), "PLL_MISC_4");
        assert_eq!(writes[8], (PLL_MISC_5, PLL_MISC_5_INIT), "PLL_MISC_5");
        assert_eq!(writes[9], (PLL_MISC_6, PLL_MISC_6_INIT), "PLL_MISC_6");
        assert_eq!(writes[10], (PLL_MISC_7, PLL_MISC_7_INIT), "PLL_MISC_7");
        assert_eq!(writes[11], (PLL_MISC_8, PLL_MISC_8_INIT), "PLL_MISC_8");
    }

    // ── vc6_init REFCLK write ────────────────────────────────────────────────

    /// REFCLK write has REFCLK_SEL_CMOS set and REFFRQ=54 encoded.
    #[test]
    fn init_writes_refclk() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        // Write index 12 is PLL_REFCLK.
        let (off, val) = writes[12];
        assert_eq!(off, PLL_REFCLK, "PLL_REFCLK offset");
        // REFCLK_SEL_CMOS = BIT(13) = 0x2000; REFFRQ=54 = 0x36.
        assert_ne!(val & 0x2000, 0, "REFCLK_SEL_CMOS must be set");
        assert_eq!(val & 0x3ff, 54, "REFFRQ field must be 54");
    }

    // ── vc6_init RM_OFFSET write ─────────────────────────────────────────────

    /// RM_OFFSET goes to rm bank, not phy bank.
    #[test]
    fn init_rm_offset_written_to_rm_bank() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let rm_writes = rm.writes.borrow();
        assert_eq!(rm_writes.len(), 1, "rm bank must receive exactly 1 write");
        let (off, val) = rm_writes[0];
        assert_eq!(off, RM_OFFSET, "rm write must target RM_OFFSET (0x018)");
        // BIT(31) = ONLY flag.
        assert_ne!(val & (1 << 31), 0, "RM_OFFSET ONLY flag must be set");
        // Lower 31 bits = offset value (non-zero for valid rate).
        assert_ne!(val & 0x7fff_ffff, 0, "RM offset value must be non-zero");
    }

    // ── vc6_init VCOCLK_DIV write ────────────────────────────────────────────

    /// VCOCLK_DIV write has VCODIV_EN set and correct divisor for 1080p60.
    #[test]
    fn init_vcoclk_div_1080p60() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        // Index 14: PLL_VCOCLK_DIV (after RESET_CTL release at index 13).
        let (off, val) = writes[14];
        assert_eq!(off, PLL_VCOCLK_DIV, "PLL_VCOCLK_DIV offset");
        // VCODIV_EN = BIT(10).
        assert_ne!(val & (1 << 10), 0, "VCODIV_EN must be set");
        // divisor = 7 for 1080p60 (min_div=6, max_div=8, mid=7).
        let vcodiv = val & 0x3ff;
        assert_eq!(vcodiv, 7, "VCODIV must be 7 for 1080p60");
    }

    /// The PLL_POST_KDIV word of vc6_init is upstream's
    /// `VC4_SET_FIELD(2, …CLK0_SEL) | VC4_SET_FIELD(1, …KDIV)` (vc4_hdmi_phy.c:1003-1005),
    /// CLK0_SEL at bits 3:2 (:141), KDIV at 1:0 (:142): `(2 << 2) | 1` = 0x9, after the reset
    /// step's BYPASS_EN BIT(4) (:140).
    #[test]
    fn init_post_kdiv_word_matches_upstream() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        let kdiv: std::vec::Vec<u32> = writes
            .iter()
            .filter(|(off, _)| *off == PLL_POST_KDIV)
            .map(|w| w.1)
            .collect();
        assert_eq!(
            kdiv,
            std::vec![1 << 4, 0x9],
            "reset BYPASS_EN, then (2 << 2) | 1"
        );
    }

    /// The divisor guard of `vc6_get_vco_freq` (upstream's loops have none, vc4_hdmi_phy.c:616,
    /// :620) is 511. A rate whose minimum divisor is 511 is accepted (tmds·510·10 < 8e9 ≤
    /// tmds·511·10); one that needs 512 is refused.
    #[test]
    fn vco_freq_divisor_guard_at_511() {
        assert_eq!(
            vc6_get_vco_freq(1_566_000),
            Ok(crate::phy::Vc6VcoFreq {
                vco_freq: 1_566_000 * 511 * 10,
                divisor: 511,
            })
        );
        assert_eq!(
            vc6_get_vco_freq(1_560_000),
            Err(HdmiError::TmdsRateOutOfRange { rate: 1_560_000 })
        );
    }

    // ── vc6_init per-lane CTL writes with natural mapping ────────────────────

    /// With natural mapping [Lane0, Lane1, Lane2, Clock], CTL_0 gets data[0] settings,
    /// CTL_CK gets clock settings. For row 0 (0-222 MHz), ext_current_ctl=8 for all.
    #[test]
    fn init_per_lane_ctl_for_natural_mapping_low_rate() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000, // row 0 settings
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();

        // Find CTL writes by offset.
        let ctl0_write = writes.iter().find(|(o, _)| *o == PHY_CTL_0).unwrap();
        let ctl1_write = writes.iter().find(|(o, _)| *o == PHY_CTL_1).unwrap();
        let ctl2_write = writes.iter().find(|(o, _)| *o == PHY_CTL_2).unwrap();
        let ctlck_write = writes.iter().find(|(o, _)| *o == PHY_CTL_CK).unwrap();

        // For row 0, all data lanes and clock have ext_current_ctl=8, bits [31:28].
        let ctl0_ext = (ctl0_write.1 >> 28) & 0xf;
        let ctl1_ext = (ctl1_write.1 >> 28) & 0xf;
        let ctl2_ext = (ctl2_write.1 >> 28) & 0xf;
        let ctlck_ext = (ctlck_write.1 >> 28) & 0xf;
        assert_eq!(ctl0_ext, 8, "CTL_0 ext_current_ctl=8 for 148.5M");
        assert_eq!(ctl1_ext, 8, "CTL_1 ext_current_ctl=8 for 148.5M");
        assert_eq!(ctl2_ext, 8, "CTL_2 ext_current_ctl=8 for 148.5M");
        assert_eq!(ctlck_ext, 8, "CTL_CK ext_current_ctl=8 for 148.5M");
    }

    // ── vc6_init TMDS_CLK_WORD_SEL ───────────────────────────────────────────

    /// For 1080p60 (148.5 MHz < 340 MHz), TMDS_CLK_WORD_SEL = 0.
    #[test]
    fn init_tmds_clk_word_sel_low_rate() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        let w = writes
            .iter()
            .find(|(o, _)| *o == TMDS_CLK_WORD_SEL)
            .unwrap();
        assert_eq!(w.1, 0, "TMDS_CLK_WORD_SEL must be 0 for <340MHz");
    }

    /// For 4Kp60 (594 MHz >= 340 MHz), TMDS_CLK_WORD_SEL = 3.
    #[test]
    fn init_tmds_clk_word_sel_high_rate() {
        let phy = make_phy_stateful(0);
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 594_000_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        let w = writes
            .iter()
            .find(|(o, _)| *o == TMDS_CLK_WORD_SEL)
            .unwrap();
        assert_eq!(w.1, 3, "TMDS_CLK_WORD_SEL must be 3 for >=340MHz");
    }

    // ── vc6_init POWERUP_CTL ramp ────────────────────────────────────────────

    /// POWERUP_CTL write has all 7 lane power-up bits set.
    #[test]
    fn init_powerup_ctl_all_lanes() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        // Find POWERUP_CTL writes: the first is reset_phy writing 0.
        let pwrup_writes: Vec<_> = writes.iter().filter(|(o, _)| *o == POWERUP_CTL).collect();
        // There should be 2: one from reset_phy (0) and one from the ramp.
        assert_eq!(pwrup_writes.len(), 2);
        let (_, ramp_val) = pwrup_writes[1];
        let expected = powerup_ctl::BG_PWRUP
            | powerup_ctl::LDO_PWRUP
            | powerup_ctl::BIAS_PWRUP
            | powerup_ctl::TX_CK_PWRUP
            | powerup_ctl::TX_2_PWRUP
            | powerup_ctl::TX_1_PWRUP
            | powerup_ctl::TX_0_PWRUP;
        assert_eq!(*ramp_val, expected, "POWERUP_CTL ramp value");
    }

    // ── vc6_init PLL_RESET release ───────────────────────────────────────────

    /// PLL_RESET_CTL RMW sequence: clear PLL_RESETB then set PLL_RESETB.
    #[test]
    fn init_pll_reset_release_sequence() {
        // StatefulBank so the RMW reads back zero (simulates cleared state).
        let phy = make_phy_stateful(0);
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        // Find writes to PLL_RESET_CTL.
        let pll_rst_writes: Vec<_> = writes.iter().filter(|(o, _)| *o == PLL_RESET_CTL).collect();
        assert_eq!(pll_rst_writes.len(), 2, "must have 2 PLL_RESET_CTL writes");
        // First write clears PLL_RESETB (the bank reads 0, and 0 & ~RESETB = 0).
        assert_eq!(
            pll_rst_writes[0].1 & pll_reset_ctl::PLL_RESETB,
            0,
            "first write clears RESETB"
        );
        // Second write sets PLL_RESETB (the result of the first write, with RESETB ORed in).
        assert_ne!(
            pll_rst_writes[1].1 & pll_reset_ctl::PLL_RESETB,
            0,
            "second write sets RESETB"
        );
    }

    // ── vc6_init PLL_POWERUP_CTL write ──────────────────────────────────────

    /// PLL_POWERUP_CTL gets PLL_PWRUP.
    #[test]
    fn init_pll_powerup_ctl() {
        let phy = RecordingBank::new();
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 148_500_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        let w = writes.iter().find(|(o, _)| *o == PLL_POWERUP_CTL).unwrap();
        assert_eq!(
            w.1,
            pll_powerup_ctl::PLL_PWRUP,
            "PLL_POWERUP_CTL must be PLL_PWRUP"
        );
    }

    // ── vc6_init 4Kp30 ───────────────────────────────────────────────────────

    /// 4Kp30 (297 MHz): VCOCLK_DIV divisor=3.
    #[test]
    fn init_vcoclk_div_4kp30() {
        let phy = make_phy_stateful(0);
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 297_000_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        let w = writes.iter().find(|(o, _)| *o == PLL_VCOCLK_DIV).unwrap();
        let vcodiv = w.1 & 0x3ff;
        assert_eq!(vcodiv, 3, "VCODIV must be 3 for 4Kp30");
    }

    // ── vc6_init 4Kp60 ───────────────────────────────────────────────────────

    /// 4Kp60 (594 MHz): VCOCLK_DIV divisor=2.
    #[test]
    fn init_vcoclk_div_4kp60() {
        let phy = make_phy_stateful(0);
        let rm = RecordingBank::new();
        let inputs = Vc6PhyInitInputs {
            tmds_rate: 594_000_000,
            lane_mapping: NATURAL_MAPPING,
        };
        vc6_init(&phy, &rm, &inputs).unwrap();
        let writes = phy.writes.borrow();
        let w = writes.iter().find(|(o, _)| *o == PLL_VCOCLK_DIV).unwrap();
        let vcodiv = w.1 & 0x3ff;
        assert_eq!(vcodiv, 2, "VCODIV must be 2 for 4Kp60");
    }

    // ── helper ───────────────────────────────────────────────────────────────

    /// Create a StatefulBank seeded to return `init_val` for all reads on
    /// the phy bank. Used for PLL_RESET_CTL RMW tests.
    fn make_phy_stateful(init_val: u32) -> StatefulBank {
        StatefulBank::new(HashMap::new(), move |_s, _off, _cur, _idx| init_val)
    }
}
