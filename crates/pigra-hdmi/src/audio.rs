// SPDX-License-Identifier: GPL-2.0-only
//! HDMI audio (MAI) register programming.
//!
//! Mirrors:
//!   - `rational_best_approximation`  lib/math/rational.c:35-107
//!   - `vc5_hdmi_channel_map`         vc4_hdmi.c:1874-1884 (the BCM2712 variants, :3510, :3538)
//!   - `vc4_hdmi_audio_set_mai_clock` vc4_hdmi.c:1906-1933
//!   - `vc4_hdmi_set_n_cts`           vc4_hdmi.c:1935-1960
//!   - `vc4_hdmi_audio_startup`       vc4_hdmi.c:1991-2033
//!   - `vc4_hdmi_audio_reset`         vc4_hdmi.c:2035-2055
//!   - `vc4_hdmi_audio_shutdown`      vc4_hdmi.c:2057-2088
//!   - `sample_rate_to_mai_fmt`       vc4_hdmi.c:2090-2126
//!   - `vc4_hdmi_audio_prepare`       vc4_hdmi.c:2129-2254 (register block :2162-2238)
//!
//! The caller does `drm_dev_enter/exit`, the locks, `audio.streaming`, `clk_get_rate` of the audio
//! clock, `vc4_hdmi_audio_can_stream` (no register) and
//! `drm_atomic_helper_connector_hdmi_update_audio_infoframe`, which reaches
//! [`crate::infoframe::write_infoframe`] through the connector's `.audio.write_infoframe`.
//! `phy_rng_enable/disable` are NULL for both BCM2712 variants (vc4_hdmi.c:3487-3541), so the arms
//! at :2023 and :2078 never run on the Pi 5.
//!
//! Banks (vc4_hdmi_regs.h): MAI_CTL/THR/FMT/SMP are `VC4_HD_REG` rows at per-instance offsets
//! ([`HdRegLayout`], :439-443, :539-543); MAI_CHANNEL_MAP, MAI_CONFIG, AUDIO_PACKET_CONFIG, CRP_CFG
//! and CTS_0/1 are `VC4_HDMI_REG` rows in the core bank (:448-463, :548-563).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::HdRegLayout;
use crate::pigra_regs::hdmi::audio::{
    ACR_FS_MULTIPLIER, ACR_N_DIVISOR, AUDIO_PACKET_CONFIG, CHANNEL_MAP_BITS_PER_CHANNEL, CRP_CFG,
    CTS_0, CTS_1, HBR_CHANNELS, IEC958_AES0_NONAUDIO, INFOFRAME_TYPE_AUDIO, KHZ_TO_HZ,
    MAI_CHANNEL_MAP, MAI_CONFIG, MAX_CHANNELS, MIN_CHANNELS, audio_packet_config, crp_cfg,
    mai_config, mai_ctl, mai_fmt, mai_smp, mai_thr,
};

use super::HdmiError;
use super::infoframe::{HwLock, stop_packet};

/// `VC4_SET_FIELD(value, field)` (vc4_regs.h:14-18): `FIELD_PREP` guarded by `FIELD_FIT`, shift
/// taken from the mask. Upstream `WARN_ON`s and writes the truncated value; this returns
/// `Err(FieldOverflow)` (deviation DEV-48).
pub(crate) fn set_field(value: u32, mask: u32, field: &'static str) -> Result<u32, HdmiError> {
    let shift = mask.trailing_zeros();
    if value & !(mask >> shift) != 0 {
        return Err(HdmiError::FieldOverflow { field, value });
    }
    Ok(value << shift)
}

/// `vc4->gen` for the two BCM2712 steppings (`VC4_GEN_6_C` / `VC4_GEN_6_D`, vc4_drv.h:88-89).
/// Selects the `HDMI_MAI_THR` field layout (vc4_hdmi.c:2201-2216).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vc6Gen {
    /// `VC4_GEN_6_C`: BCM2712 C0.
    C,
    /// `VC4_GEN_6_D`: BCM2712 D0.
    D,
}

/// The `hdmi_codec_params` / mode inputs `vc4_hdmi_audio_prepare` reads
/// (vc4_hdmi.c:2129-2254, include/sound/hdmi-codec.h:46-52).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AudioPrepareParams {
    /// `clk_get_rate(vc4_hdmi->audio_clock)` (vc4_hdmi.c:1918). On the Pi 5 this is the `dvp` gate
    /// `hdmiN-108MHz` (bcm2712-rpi-5-b-base.dtsi:255, :261 `<&dvp 0>`/`<&dvp 1>`,
    /// clk-bcm2711-dvp.c:59-73, parent `clk_108MHz`, bcm2712.dtsi:764-769), not the HSM clock.
    pub audio_clock_hz: u64,
    /// `params->sample_rate` (vc4_hdmi.c:2136).
    pub sample_rate: u32,
    /// `params->channels` (vc4_hdmi.c:2137).
    pub channels: u32,
    /// `params->iec.status[0]` (vc4_hdmi.c:2179).
    pub iec_status0: u8,
    /// The clock, in kHz, that `vc4_hdmi_set_n_cts` turns into CTS (vc4_hdmi.c:1945): the TMDS
    /// character rate, from [`tmds_char_rate_khz`] (deviation DEV-38).
    ///
    /// Upstream uses `saved_adjusted_mode.crtc_clock`, the pixel clock. The HDMI ACR relation
    /// `128·fs = f_TMDS·N/CTS` and `drm_hdmi_acr_get_n_cts` (drm_hdmi_helper.c:398-444) need the
    /// TMDS rate: equal to the pixel clock at 8 bpc RGB/4:4:4, 1.25 times it at 10 bpc and 1.5
    /// times at 12 bpc (`drm_hdmi_compute_mode_clock`, drm_hdmi_helper.c:220-276).
    ///
    /// For frame packing both double: `drm_mode_set_crtcinfo` doubles `crtc_clock` under
    /// CRTC_STEREO_DOUBLE (drm_modes.c:1391-1396, vc4_hdmi.c:1820), the helper doubles the rate
    /// (drm_hdmi_helper.c:272-273). So at 8 bpc the two are equal for stereo modes as well (test
    /// `n_cts_frame_packed_1080p24_matches_doubled_crtc_clock`).
    pub acr_clock_khz: u32,
    /// `vc4->gen` (vc4_hdmi.c:2201).
    pub vc6_gen: Vc6Gen,
}

/// N and CTS for Audio Clock Regeneration as `vc4_hdmi_set_n_cts` computes
/// them (vc4_hdmi.c:1944-1947).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NCts {
    pub n: u32,
    pub cts: u32,
}

/// `rational_best_approximation` (lib/math/rational.c:35-107): the best rational approximation
/// `n/d` of `given_numerator / given_denominator` with `n <= max_numerator`, `d <= max_denominator`
/// (continued-fraction convergents, then the closest semi-convergent). `unsigned long` is 64-bit on
/// arm64; every product wraps as in C.
fn rational_best_approximation(
    given_numerator: u64,
    given_denominator: u64,
    max_numerator: u64,
    max_denominator: u64,
) -> (u64, u64) {
    let mut n = given_numerator;
    let mut d = given_denominator;
    let (mut n0, mut d1) = (0u64, 0u64);
    let (mut n1, mut d0) = (1u64, 1u64);

    loop {
        if d == 0 {
            break;
        }
        let dp = d;
        let a = n / d;
        d = n % d;
        n = dp;

        let n2 = n0.wrapping_add(a.wrapping_mul(n1));
        let d2 = d0.wrapping_add(a.wrapping_mul(d1));

        if n2 > max_numerator || d2 > max_denominator {
            // `if (d1) t = ...; if (n1) t = min(t, ...);` (rational.c:85-88)
            let mut t = max_denominator
                .wrapping_sub(d0)
                .checked_div(d1)
                .unwrap_or(u64::MAX);
            if let Some(tn) = max_numerator.wrapping_sub(n0).checked_div(n1) {
                t = t.min(tn);
            }
            if d1 == 0
                || t.wrapping_mul(2) > a
                || (t.wrapping_mul(2) == a && d0.wrapping_mul(dp) > d1.wrapping_mul(d))
            {
                n1 = n0.wrapping_add(t.wrapping_mul(n1));
                d1 = d0.wrapping_add(t.wrapping_mul(d1));
            }
            break;
        }
        n0 = n1;
        n1 = n2;
        d0 = d1;
        d1 = d2;
    }
    (n1, d1)
}

/// The `HDMI_MAI_SMP` word of `vc4_hdmi_audio_set_mai_clock`
/// (vc4_hdmi.c:1918-1929):
///
/// `(n, m) = rational_best_approximation(audio_clock, fs, 2^24 - 1, 256)`,
/// `word = VC4_SET_FIELD(n, N) | VC4_SET_FIELD(m - 1, M)`, so that the MAI "Sampling period
/// converges to N / (M + 1) cycles" (vc4_regs.h:1082-1083) of the audio clock, i.e.
/// `N / (M + 1) ≈ audio_clock / fs`.
pub fn mai_smp_word(audio_clock_hz: u64, sample_rate: u32) -> Result<u32, HdmiError> {
    let hsm_clock = u32::try_from(audio_clock_hz)
        .map_err(|_| HdmiError::AudioClockOutOfRange { hz: audio_clock_hz })?;
    if sample_rate == 0 {
        return Err(HdmiError::AudioSampleRateInvalid { rate: sample_rate });
    }
    let max_n = mai_smp::N_MASK >> mai_smp::N_MASK.trailing_zeros();
    let max_m = (mai_smp::M_MASK >> mai_smp::M_MASK.trailing_zeros()) + 1;
    let (n, m) = rational_best_approximation(
        u64::from(hsm_clock),
        u64::from(sample_rate),
        u64::from(max_n),
        u64::from(max_m),
    );
    // n <= max_n and 1 <= m <= max_m hold for sample_rate >= 1 (test
    // `mai_smp_fields_in_range_over_domain`); the conversions still refuse.
    let n = u32::try_from(n).map_err(|_| HdmiError::FieldOverflow {
        field: "VC4_HD_MAI_SMP_N",
        value: u32::MAX,
    })?;
    let m = u32::try_from(m).map_err(|_| HdmiError::FieldOverflow {
        field: "VC4_HD_MAI_SMP_M",
        value: u32::MAX,
    })?;
    Ok(set_field(n, mai_smp::N_MASK, "VC4_HD_MAI_SMP_N")?
        | set_field(m.wrapping_sub(1), mai_smp::M_MASK, "VC4_HD_MAI_SMP_M")?)
}

/// N and CTS of `vc4_hdmi_set_n_cts` (vc4_hdmi.c:1944-1947):
///
/// `N = 128·fs / 1000` (integer), `CTS = ⌊clock_kHz·1000·N / (128·fs)⌋`.
///
/// The HDMI ACR relation is `128·fs = f_TMDS·N / CTS`, so `clock_khz` is the TMDS character rate
/// (see [`AudioPrepareParams::acr_clock_khz`]).
pub fn n_cts(clock_khz: u32, sample_rate: u32) -> Result<NCts, HdmiError> {
    // `128 * samplerate` is `unsigned int` (:1944, :1946).
    let fs128 = ACR_FS_MULTIPLIER
        .checked_mul(sample_rate)
        .filter(|v| *v != 0)
        .ok_or(HdmiError::AudioSampleRateInvalid { rate: sample_rate })?;
    let n = fs128 / ACR_N_DIVISOR;
    // `mode->crtc_clock * 1000` is an `int` product (:1945).
    let clock_hz = clock_khz
        .checked_mul(KHZ_TO_HZ)
        .filter(|v| i32::try_from(*v).is_ok())
        .ok_or(HdmiError::AudioAcrClockOutOfRange { khz: clock_khz })?;
    // `do_div(tmp, 128 * samplerate); cts = tmp;` (:1946-1947). N <= fs128,
    // so CTS <= clock_hz <= INT_MAX: the u32 conversion cannot fail.
    let cts = u64::from(clock_hz) * u64::from(n) / u64::from(fs128);
    let cts =
        u32::try_from(cts).map_err(|_| HdmiError::AudioAcrClockOutOfRange { khz: clock_khz })?;
    Ok(NCts { n, cts })
}

/// kHz input of [`n_cts`] from the connector's TMDS character rate in Hz
/// (`drm_connector_state.hdmi.tmds_char_rate`), rounded to the closest kHz as
/// `drm_hdmi_acr_get_n_cts` does before its table lookup
/// (`DIV_ROUND_CLOSEST_ULL(tmds_char_rate, 1000)`, drm_hdmi_helper.c:405). The value is fractional
/// only at deep colour, when pixel kHz · 5/4 (10 bpc) or · 3/2 (12 bpc) is not an integer
/// (346.25 MHz · 5/4 = 432 812.5 kHz, rounded to 432 813).
///
/// `0` means that no mode was programmed and is refused, as is a rate whose kHz value does not fit
/// `u32`.
pub fn tmds_char_rate_khz(tmds_char_rate_hz: u64) -> Result<u32, HdmiError> {
    let khz = tmds_char_rate_hz.saturating_add(u64::from(KHZ_TO_HZ / 2)) / u64::from(KHZ_TO_HZ);
    match u32::try_from(khz) {
        Ok(khz) if khz != 0 => Ok(khz),
        _ => Err(HdmiError::AudioAcrClockOutOfRange {
            khz: u32::try_from(khz).unwrap_or(u32::MAX),
        }),
    }
}

/// `sample_rate_to_mai_fmt` (vc4_hdmi.c:2090-2126).
fn sample_rate_to_mai_fmt(sample_rate: u32) -> u32 {
    mai_fmt::SAMPLE_RATE_CODES
        .iter()
        .find(|(rate, _)| *rate == sample_rate)
        .map_or(mai_fmt::SAMPLE_RATE_NOT_INDICATED, |(_, code)| *code)
}

/// `vc5_hdmi_channel_map` (vc4_hdmi.c:1874-1884): slot `i` of every set
/// mask bit `i < 8` carries `i`, 4 bits per slot.
fn channel_map(channel_mask: u32) -> u32 {
    (0..MAX_CHANNELS)
        .filter(|i| channel_mask & (1 << i) != 0)
        .fold(0, |map, i| map | (i << (CHANNEL_MAP_BITS_PER_CHANNEL * i)))
}

/// `HDMI_MAI_THR` word (vc4_hdmi.c:2201-2216), VC4_GEN_6_D vs 6_C layout.
fn mai_thr_word(vc6_gen: Vc6Gen) -> Result<u32, HdmiError> {
    let (ph, pl, dh, dl) = match vc6_gen {
        Vc6Gen::D => (
            mai_thr::D_PANICHIGH_MASK,
            mai_thr::D_PANICLOW_MASK,
            mai_thr::D_DREQHIGH_MASK,
            mai_thr::D_DREQLOW_MASK,
        ),
        Vc6Gen::C => (
            mai_thr::PANICHIGH_MASK,
            mai_thr::PANICLOW_MASK,
            mai_thr::DREQHIGH_MASK,
            mai_thr::DREQLOW_MASK,
        ),
    };
    Ok(set_field(mai_thr::PANIC, ph, "MAI_THR_PANICHIGH")?
        | set_field(mai_thr::PANIC, pl, "MAI_THR_PANICLOW")?
        | set_field(mai_thr::DREQ, dh, "MAI_THR_DREQHIGH")?
        | set_field(mai_thr::DREQ, dl, "MAI_THR_DREQLOW")?)
}

/// The `MAI_CTL` word that empties the MAI FIFO and clears its sticky error
/// bits, written by both `vc4_hdmi_audio_startup` and
/// `vc4_hdmi_audio_prepare` (vc4_hdmi.c:2015-2020, :2166-2171).
const MAI_FIFO_RESET: u32 =
    mai_ctl::RESET | mai_ctl::FLUSH | mai_ctl::DLATE | mai_ctl::ERRORE | mai_ctl::ERRORF;

/// `vc4_hdmi_audio_startup` register write (vc4_hdmi.c:2015-2020):
/// `MAI_CTL = RESET | FLUSH | DLATE | ERRORE | ERRORF`.
pub fn startup<H: MmioBank>(hd: &H, layout: &HdRegLayout) {
    // vc4_hdmi.c:2015-2020
    hd.write32(layout.mai_ctl, MAI_FIFO_RESET);
}

/// `vc4_hdmi_audio_prepare` register block (vc4_hdmi.c:2162-2238),
/// with the `vc4_hdmi_audio_set_mai_clock` and `vc4_hdmi_set_n_cts` writes it
/// calls, in upstream order.
///
/// The FIFO reset is repeated here because ALSA recovers from an xrun by
/// calling prepare without startup: without it the FIFO keeps the samples and
/// the error bits of the stream that failed.
///
/// Every word is computed before the first write, so an `Err` leaves the
/// hardware untouched (upstream cannot fail here: it `WARN`s and writes).
pub fn prepare<H: MmioBank, C: MmioBank>(
    hd: &H,
    layout: &HdRegLayout,
    core: &C,
    p: &AudioPrepareParams,
) -> Result<(), HdmiError> {
    if !(MIN_CHANNELS..=MAX_CHANNELS).contains(&p.channels) {
        return Err(HdmiError::AudioChannelsInvalid {
            channels: p.channels,
        });
    }
    let smp = mai_smp_word(p.audio_clock_hz, p.sample_rate)?;
    let ctl = set_field(p.channels, mai_ctl::CHNUM_MASK, "VC4_HD_MAI_CTL_CHNUM")?
        | mai_ctl::WHOLSMP
        | mai_ctl::CHALIGN
        | mai_ctl::ENABLE;
    let audio_format = if p.iec_status0 & IEC958_AES0_NONAUDIO != 0 && p.channels == HBR_CHANNELS {
        mai_fmt::FORMAT_HBR
    } else {
        mai_fmt::FORMAT_PCM
    };
    let fmt = set_field(
        sample_rate_to_mai_fmt(p.sample_rate),
        mai_fmt::SAMPLE_RATE_MASK,
        "VC4_HDMI_MAI_FORMAT_SAMPLE_RATE",
    )? | set_field(
        audio_format,
        mai_fmt::AUDIO_FORMAT_MASK,
        "VC4_HDMI_MAI_FORMAT_AUDIO_FORMAT",
    )?;
    // GENMASK(channels - 1, 0) (:2196); channels in 1..=8.
    let channel_mask = (1u32 << p.channels) - 1;
    let packet_config = audio_packet_config::ZERO_DATA_ON_SAMPLE_FLAT
        | audio_packet_config::ZERO_DATA_ON_INACTIVE_CHANNELS
        | set_field(
            audio_packet_config::B_FRAME_IDENTIFIER_ALSA,
            audio_packet_config::B_FRAME_IDENTIFIER_MASK,
            "VC4_HDMI_AUDIO_PACKET_B_FRAME_IDENTIFIER",
        )?
        | set_field(
            channel_mask,
            audio_packet_config::CEA_MASK_MASK,
            "VC4_HDMI_AUDIO_PACKET_CEA_MASK",
        )?;
    let thr = mai_thr_word(p.vc6_gen)?;
    let config = mai_config::BIT_REVERSE
        | mai_config::FORMAT_REVERSE
        | set_field(
            channel_mask,
            mai_config::CHANNEL_MASK_MASK,
            "VC4_HDMI_MAI_CHANNEL_MASK",
        )?;
    let map = channel_map(channel_mask);
    let ncts = n_cts(p.acr_clock_khz, p.sample_rate)?;
    let crp = crp_cfg::EXTERNAL_CTS_EN | set_field(ncts.n, crp_cfg::N_MASK, "VC4_HDMI_CRP_CFG_N")?;

    hd.write32(layout.mai_smp, smp); // vc4_hdmi.c:1927-1929
    hd.write32(layout.mai_ctl, MAI_FIFO_RESET); // vc4_hdmi.c:2166-2171
    hd.write32(layout.mai_ctl, ctl); // vc4_hdmi.c:2172-2176
    hd.write32(layout.mai_fmt, fmt); // vc4_hdmi.c:2184-2188
    hd.write32(layout.mai_thr, thr); // vc4_hdmi.c:2203-2207 (6_D), :2211-2215 (6_C)
    core.write32(MAI_CONFIG, config); // vc4_hdmi.c:2229-2232
    core.write32(MAI_CHANNEL_MAP, map); // vc4_hdmi.c:2235
    core.write32(AUDIO_PACKET_CONFIG, packet_config); // vc4_hdmi.c:2236
    core.write32(CRP_CFG, crp); // vc4_hdmi.c:1949-1951
    core.write32(CTS_0, ncts.cts); // vc4_hdmi.c:1958
    core.write32(CTS_1, ncts.cts); // vc4_hdmi.c:1959
    Ok(())
}

/// `vc4_hdmi_audio_shutdown` register writes (vc4_hdmi.c:2071-2074) followed
/// by `vc4_hdmi_audio_reset` (:2082, :2044-2052).
///
/// Upstream logs a failed audio-infoframe stop and carries on with the MAI
/// writes (:2044-2046); so does this, returning that error afterwards for the
/// caller to log.
pub fn shutdown<H: MmioBank, C: MmioBank, L: HwLock>(
    hd: &H,
    layout: &HdRegLayout,
    core: &C,
    lock: &L,
) -> Result<(), HdmiError> {
    // vc4_hdmi.c:2071-2074
    hd.write32(
        layout.mai_ctl,
        mai_ctl::DLATE | mai_ctl::ERRORE | mai_ctl::ERRORF,
    );
    // vc4_hdmi_audio_reset: stop_packet(AUDIO, poll = false) (:2044), so
    // the wait is not called.
    let stopped = stop_packet(core, lock, INFOFRAME_TYPE_AUDIO, false, |_| false);
    hd.write32(layout.mai_ctl, mai_ctl::RESET); // vc4_hdmi.c:2050
    hd.write32(layout.mai_ctl, mai_ctl::ERRORF); // vc4_hdmi.c:2051
    hd.write32(layout.mai_ctl, mai_ctl::FLUSH); // vc4_hdmi.c:2052
    stopped
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;
    use std::vec::Vec;

    use pigra_cref::{
        CREF_AUDIO_MAX_WRITES, CREF_VC4_GEN_6_C, CREF_VC4_GEN_6_D, CrefAudioPrepareIn, CrefNCts,
        pigra_cref_hdmi_audio_prepare_writes, pigra_cref_hdmi_audio_shutdown_writes,
        pigra_cref_hdmi_audio_startup_writes, pigra_cref_hdmi_n_cts, pigra_cref_mai_smp_word,
        pigra_cref_rational_best_approximation, pigra_cref_vc5_hdmi_channel_map,
    };
    use pigra_regs::hdmi::core::RAM_PACKET_CONFIG;
    use pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT};
    use pigra_test_bank::{RecordingBank, StatefulBank};
    use proptest::prelude::*;

    use crate::HdmiError;
    use crate::audio::{
        AudioPrepareParams, NCts, Vc6Gen, channel_map, mai_smp_word, n_cts, prepare,
        rational_best_approximation, sample_rate_to_mai_fmt, shutdown, startup, tmds_char_rate_khz,
    };

    // Fixtures.
    const DAI_RATES: [u32; 7] = [32_000, 44_100, 48_000, 88_200, 96_000, 176_400, 192_000];
    /// Pi 5 audio clock: `hdmiN-108MHz` dvp gate (see AudioPrepareParams).
    const PI5_AUDIO_CLOCK: u64 = 108_000_000;
    /// HSM rates `vc4_hdmi_encoder_pre_crtc_configure` requests (`max(120 MHz, tmds/100*101)`,
    /// vc4_hdmi.c:1526-1528) for 1080p60, 1080p60 10 bpc, 4K30, 4K30 10 bpc, 4K60: the audio and
    /// CEC clock of the BCM2835 variant (`audio_clock = cec_clock = hsm_clock`, :3051-3052).
    const HSM_RATES: [u64; 6] = [
        120_000_000,
        149_985_000,
        187_481_250,
        299_970_000,
        374_962_500,
        599_940_000,
    ];
    /// Pixel clocks (kHz): 480p, 720p60, 1080p60, 4K30, 4K60.
    const PIXEL_CLOCKS_KHZ: [u32; 5] = [27_000, 74_250, 148_500, 297_000, 594_000];

    fn cref_rba(a: u64, b: u64, mn: u64, md: u64) -> (u64, u64) {
        let (mut n, mut d) = (0u64, 0u64);
        unsafe { pigra_cref_rational_best_approximation(a, b, mn, md, &mut n, &mut d) };
        (n, d)
    }

    // ── rational_best_approximation ─────────────────────────────────────────

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(20_000))]

        /// Parity with lib/math/rational.c over u32 inputs and
        /// arbitrary (non-zero) register-width limits.
        #[test]
        fn rational_matches_cref(
            a in 0u64..=u64::from(u32::MAX),
            b in 0u64..=u64::from(u32::MAX),
            mn in 1u64..=0xff_ffff,
            md in 1u64..=4096,
        ) {
            prop_assert_eq!(rational_best_approximation(a, b, mn, md), cref_rba(a, b, mn, md));
        }
    }

    /// Exhaustive over every denominator: for the Pi 5 audio clock, all HSM rates and all DAI
    /// rates, no fraction p/q with q <= 256, p <= 2^24-1 is strictly closer to clock/fs than the
    /// returned n/m.
    #[test]
    fn rational_is_best_over_all_denominators() {
        let mut clocks = std::vec![PI5_AUDIO_CLOCK];
        clocks.extend_from_slice(&HSM_RATES);
        for &clk in &clocks {
            for &fs in &DAI_RATES {
                let (n, m) = rational_best_approximation(clk, u64::from(fs), 0xff_ffff, 256);
                // |n/m - clk/fs| = |n*fs - clk*m| / (m*fs); compare
                // |n*fs - clk*m| * q  vs  |p*fs - clk*q| * m  (common fs).
                let err = |p: u64, q: u64| {
                    (i128::from(p) * i128::from(fs) - i128::from(clk) * i128::from(q)).abs()
                };
                let ours = err(n, m);
                for q in 1..=256u64 {
                    let p_floor = clk * q / u64::from(fs);
                    for p in [p_floor, p_floor + 1] {
                        if p > 0xff_ffff {
                            continue;
                        }
                        assert!(
                            err(p, q) * i128::from(m) >= ours * i128::from(q),
                            "clk={clk} fs={fs}: {p}/{q} closer than {n}/{m}"
                        );
                    }
                }
            }
        }
    }

    // ── MAI_SMP ──────────────────────────────────────────────────────────────

    #[test]
    fn mai_smp_pi5_fixed_vectors() {
        // 108 MHz / 48 kHz = 2250 exactly; / 32 kHz = 3375 exactly.
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 48_000), Ok(2250 << 8));
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 32_000), Ok(3375 << 8));
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 192_000), Ok((1125 << 8) | 1));
    }

    #[test]
    fn mai_smp_matches_cref_and_fields_in_range_over_domain() {
        let mut clocks = std::vec![PI5_AUDIO_CLOCK];
        clocks.extend_from_slice(&HSM_RATES);
        for &clk in &clocks {
            for &fs in &DAI_RATES {
                let ours = mai_smp_word(clk, fs).unwrap();
                let c = unsafe { pigra_cref_mai_smp_word(clk as u32, fs) };
                assert_eq!(ours, c, "clk={clk} fs={fs}");
                let n = u64::from(ours >> 8);
                let m = u64::from(ours & 0xff) + 1;
                // Rounding invariant: the period n/(M+1) = n/m is within
                // 1/512 cycle of clk/fs (the best approximation is at least
                // as close as round(256*clk/fs)/256), i.e.
                // |n*fs - clk*m| * 512 <= m*fs.
                let dev = (i128::from(n) * i128::from(fs) - i128::from(clk) * i128::from(m)).abs();
                assert!(
                    dev * 512 <= i128::from(m) * i128::from(fs),
                    "clk={clk} fs={fs} n={n} m={m}"
                );
            }
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(20_000))]

        /// Whole u32 clock × rate domain (rate >= 1): parity with the C word
        /// and N, M-1 always inside their fields.
        #[test]
        fn mai_smp_fields_in_range_over_domain(clk in 0u32.., fs in 1u32..) {
            let ours = mai_smp_word(u64::from(clk), fs).unwrap();
            prop_assert_eq!(ours, unsafe { pigra_cref_mai_smp_word(clk, fs) });
        }
    }

    #[test]
    fn mai_smp_rejects_out_of_domain() {
        assert_eq!(
            mai_smp_word(PI5_AUDIO_CLOCK, 0),
            Err(HdmiError::AudioSampleRateInvalid { rate: 0 })
        );
        let big = u64::from(u32::MAX) + 1;
        assert_eq!(
            mai_smp_word(big, 48_000),
            Err(HdmiError::AudioClockOutOfRange { hz: big })
        );
    }

    // ── N / CTS ──────────────────────────────────────────────────────────────

    #[test]
    fn n_cts_fixed_vectors() {
        // 1080p60, 48 kHz: N = 6144, CTS = 148500 (the HDMI table entry,
        // drm_hdmi_helper.c:343-346).
        assert_eq!(
            n_cts(148_500, 48_000),
            Ok(NCts {
                n: 6144,
                cts: 148_500
            })
        );
        // 44.1 kHz: N = 5644 (not the table's 6272: upstream uses the
        // 128·fs/1000 formula for every rate).
        assert_eq!(n_cts(148_500, 44_100).map(|v| v.n), Ok(5644));
    }

    #[test]
    fn n_cts_matches_cref_and_acr_relation_over_domain() {
        for &clk in &PIXEL_CLOCKS_KHZ {
            for &fs in &DAI_RATES {
                let v = n_cts(clk, fs).unwrap();
                let c: CrefNCts = unsafe { pigra_cref_hdmi_n_cts(clk as i32, fs) };
                assert_eq!((v.n, v.cts), (c.n, c.cts), "clk={clk} fs={fs}");
                // ACR relation with f = pixel clock (= TMDS clock at 8 bpc):
                // fs' = f*N/(128*CTS) >= fs and (fs' - fs)/fs < 1/CTS.
                let f = u128::from(clk) * 1000;
                let num = f * u128::from(v.n);
                let den = 128 * u128::from(v.cts);
                assert!(num >= u128::from(fs) * den, "fs' < fs at clk={clk} fs={fs}");
                assert!(
                    (num - u128::from(fs) * den) * u128::from(v.cts) < u128::from(fs) * den,
                    "clk={clk} fs={fs}: |fs'-fs|/fs >= 1/CTS"
                );
            }
        }
    }

    /// At 10 bpc RGB the TMDS clock is 10/8 of the pixel clock (`drm_hdmi_compute_mode_clock`,
    /// drm_hdmi_helper.c:275), so with CTS from the pixel clock a sink that regenerates fs from
    /// f_TMDS gets 1.25·fs (60 kHz for 48 kHz). Deviation DEV-38.
    #[test]
    fn n_cts_from_pixel_clock_would_regenerate_wrong_fs_at_10bpc() {
        let (clk, fs) = (297_000u32, 48_000u32);
        let v = n_cts(clk, fs).unwrap();
        let tmds_10bpc = u128::from(clk) * 1000 * 10 / 8;
        let recovered = tmds_10bpc * u128::from(v.n) / (128 * u128::from(v.cts));
        assert_eq!(recovered, 60_000);
    }

    /// The TMDS character rate restores
    /// the ACR relation at 8/10/12 bpc: the sink regenerates fs to within
    /// one CTS count, `|fs' − fs|·CTS < fs` (the floor in CTS), plus the
    /// ≤ 0.5 kHz rounding of f_TMDS, which adds at most `fs·N·500 /
    /// (128·fs·1000)·fs/CTS ≈ fs/(2·CTS)`; so `|fs' − fs|·CTS ≤ 2·fs`. With
    /// the pixel clock at 10 bpc the same product is ≈ CTS·fs/4.
    #[test]
    fn n_cts_from_tmds_rate_regenerates_fs_at_deep_colour() {
        for &pclk_khz in &PIXEL_CLOCKS_KHZ {
            for (num, den) in [(8u64, 8u64), (10, 8), (12, 8)] {
                let tmds_hz = u64::from(pclk_khz) * 1000 * num / den;
                let khz = tmds_char_rate_khz(tmds_hz).unwrap();
                for &fs in &DAI_RATES {
                    let v = n_cts(khz, fs).unwrap();
                    let recovered_mhz =
                        u128::from(tmds_hz) * u128::from(v.n) * 1000 / (128 * u128::from(v.cts));
                    let err = recovered_mhz.abs_diff(u128::from(fs) * 1000);
                    assert!(
                        err * u128::from(v.cts) <= 2 * u128::from(fs) * 1000,
                        "pclk={pclk_khz} bpc={num} fs={fs}: fs'={recovered_mhz} mHz"
                    );
                }
            }
        }
    }

    /// 3440x1440@60, pixel clock 346.25 MHz.
    #[test]
    fn mode_3440x1440_expected_registers() {
        const PCLK_HZ: u64 = 346_250_000;
        // 8 bpc: the TMDS rate is the pixel clock.
        let khz8 = tmds_char_rate_khz(PCLK_HZ).unwrap();
        assert_eq!(khz8, 346_250);
        assert_eq!(
            n_cts(khz8, 48_000),
            Ok(NCts {
                n: 6144,
                cts: 346_250
            })
        );
        assert_eq!(
            n_cts(khz8, 44_100),
            Ok(NCts {
                n: 5644,
                cts: 346_200
            })
        );
        assert_eq!(
            n_cts(khz8, 32_000),
            Ok(NCts {
                n: 4096,
                cts: 346_250
            })
        );
        // 10 bpc: TMDS = 5/4 · pixel = 432 812.5 kHz, rounded to 432 813.
        let khz10 = tmds_char_rate_khz(PCLK_HZ * 10 / 8).unwrap();
        assert_eq!(khz10, 432_813);
        assert_eq!(
            n_cts(khz10, 48_000),
            Ok(NCts {
                n: 6144,
                cts: 432_813
            })
        );
        assert_eq!(
            n_cts(khz10, 44_100),
            Ok(NCts {
                n: 5644,
                cts: 432_751
            })
        );
        // MAI_SMP depends only on the 108 MHz audio clock and fs.
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 48_000), Ok(0x0008_ca00));
        // 108 MHz / 44.1 kHz = 120000/49 exactly: N = 120000, M + 1 = 49.
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 44_100), Ok(0x01d4_c030));
    }

    /// The full `prepare` trace for 3440x1440@60 at 48 kHz stereo PCM on HDMI0, both steppings, 8
    /// and 10 bpc. Only `MAI_THR` depends on the stepping, only `CTS_0/1` on the bpc.
    #[test]
    fn mode_3440x1440_prepare_trace() {
        // RESET | ERRORF | ERRORE | FLUSH | DLATE.
        const MAI_CTL_RESET: u32 = 0x8207;
        const MAI_CTL_2CH: u32 = 0x3028;
        const MAI_FMT_48K_PCM: u32 = 0x0002_0900;
        const MAI_THR_C: u32 = 0x1010_1c1c;
        const MAI_THR_D: u32 = 0x0808_0e1c;
        for (g6, thr) in [(Vc6Gen::C, MAI_THR_C), (Vc6Gen::D, MAI_THR_D)] {
            for (acr_clock_khz, cts) in [(346_250u32, 346_250u32), (432_813, 432_813)] {
                let p = AudioPrepareParams {
                    audio_clock_hz: PI5_AUDIO_CLOCK,
                    sample_rate: 48_000,
                    channels: 2,
                    iec_status0: 0,
                    acr_clock_khz,
                    vc6_gen: g6,
                };
                let hd = RecordingBank::new();
                let core = RecordingBank::new();
                assert_eq!(prepare(&hd, &HD0_LAYOUT, &core, &p), Ok(()));
                assert_eq!(
                    *hd.writes.borrow(),
                    std::vec![
                        (HD0_LAYOUT.mai_smp, 0x0008_ca00),
                        (HD0_LAYOUT.mai_ctl, MAI_CTL_RESET),
                        (HD0_LAYOUT.mai_ctl, MAI_CTL_2CH),
                        (HD0_LAYOUT.mai_fmt, MAI_FMT_48K_PCM),
                        (HD0_LAYOUT.mai_thr, thr),
                    ]
                );
                assert_eq!(
                    *core.writes.borrow(),
                    std::vec![
                        (0x0a8, 0x0c00_0003),
                        (0x0a4, 0x0000_0010),
                        (0x0c0, 0x2100_2003),
                        (0x0d0, 0x0100_1800),
                        (0x0d4, cts),
                        (0x0d8, cts),
                    ]
                );
            }
        }
    }

    /// Closed form of `vc4_hdmi_set_n_cts` (vc4_hdmi.c:1944-1947) in exact integer arithmetic:
    /// `N = ⌊128·fs/1000⌋`, `CTS = ⌊f·N/(128·fs)⌋`. The floor is upstream's `do_div` (:1946). Also
    /// checks the bound the floor gives for the regenerated rate `fs' = f·N/(128·CTS)`: `0 ≤ fs' −
    /// fs < fs/CTS`.
    fn acr_closed_form(f_khz: u32, fs: u32) -> (u32, u32) {
        let n = 128 * fs / 1000;
        let f_hz = u128::from(f_khz) * 1000;
        let cts = f_hz * u128::from(n) / (128 * u128::from(fs));
        let num = f_hz * u128::from(n);
        let den = 128 * cts;
        assert!(num >= u128::from(fs) * den, "fs' < fs at f={f_khz} fs={fs}");
        assert!(
            (num - u128::from(fs) * den) * cts < u128::from(fs) * den,
            "fs' - fs >= fs/CTS at f={f_khz} fs={fs}"
        );
        (n, u32::try_from(cts).unwrap())
    }

    /// 1920x1080@120, pixel clock 297 MHz.
    ///
    /// Closed forms (f = TMDS kHz, `N = ⌊128·fs/1000⌋`, CTS = `⌊f·N/(128·fs)⌋`):
    ///   - 8 bpc, f = 297 000. 48 kHz: N 6144, CTS = 297000·6144/6144000 = 297 000 exactly.
    ///     44.1 kHz: N 5644, CTS = ⌊297000·5644/5644.8⌋ = ⌊296 957.908…⌋ = 296 957.
    ///   - 10 bpc, f = 5/4·297 000 = 371 250. 48 kHz: 371 250. 44.1 kHz: ⌊371 197.385…⌋ = 371 197.
    ///   - 1080p60, f = 148 500. 48 kHz: 148 500.
    #[test]
    fn mode_1920x1080_120_expected_registers() {
        const PCLK_HZ: u64 = 297_000_000;
        const PCLK_60_HZ: u64 = 148_500_000;
        let khz8 = tmds_char_rate_khz(PCLK_HZ).unwrap();
        let khz10 = tmds_char_rate_khz(PCLK_HZ * 10 / 8).unwrap();
        let khz60 = tmds_char_rate_khz(PCLK_60_HZ).unwrap();
        assert_eq!((khz8, khz10, khz60), (297_000, 371_250, 148_500));
        for (khz, fs, n, cts) in [
            (khz8, 48_000, 6144, 297_000),
            (khz8, 44_100, 5644, 296_957),
            (khz10, 48_000, 6144, 371_250),
            (khz10, 44_100, 5644, 371_197),
            (khz60, 48_000, 6144, 148_500),
        ] {
            let derived = n_cts(khz, fs).unwrap();
            assert_eq!(
                (derived.n, derived.cts),
                acr_closed_form(khz, fs),
                "khz={khz} fs={fs}"
            );
            assert_eq!(derived, NCts { n, cts }, "khz={khz} fs={fs}");
        }
        // MAI_SMP / MAI_FMT do not depend on the mode (108 MHz audio clock).
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 48_000), Ok(0x0008_ca00));
        assert_eq!(mai_smp_word(PI5_AUDIO_CLOCK, 44_100), Ok(0x01d4_c030));
    }

    /// 2560x2160@59.978, pixel clock 362.500 MHz, in the same form as 1920x1080@120.
    ///
    /// Closed forms (`N = ⌊128·fs/1000⌋`, CTS = `⌊f·N/(128·fs)⌋`):
    ///   - 8 bpc, f = 362 500. 48 kHz: 362 500 exactly. 44.1 kHz: ⌊362500·5644/5644.8⌋ =
    ///     ⌊362 448.625…⌋ = 362 448.
    ///   - 10 bpc, f = 5/4·362 500 = 453 125. 48 kHz: 453 125. 44.1 kHz: ⌊453 060.781…⌋ = 453 060.
    #[test]
    fn mode_2560x2160_60_expected_registers() {
        const PCLK_HZ: u64 = 362_500_000;
        let khz8 = tmds_char_rate_khz(PCLK_HZ).unwrap();
        let khz10 = tmds_char_rate_khz(PCLK_HZ * 10 / 8).unwrap();
        assert_eq!((khz8, khz10), (362_500, 453_125));
        for (khz, fs, n, cts) in [
            (khz8, 48_000, 6144, 362_500),
            (khz8, 44_100, 5644, 362_448),
            (khz10, 48_000, 6144, 453_125),
            (khz10, 44_100, 5644, 453_060),
        ] {
            let derived = n_cts(khz, fs).unwrap();
            assert_eq!(
                (derived.n, derived.cts),
                acr_closed_form(khz, fs),
                "khz={khz} fs={fs}"
            );
            assert_eq!(derived, NCts { n, cts }, "khz={khz} fs={fs}");
        }
    }

    /// The full `prepare` trace on HDMI1 (`HD1_LAYOUT`) for 1920x1080@120 (TMDS 297 000 / 371 250
    /// kHz) and 2560x2160@59.978 (362 500 / 453 125 kHz) at 8 / 10 bpc, stereo PCM, both steppings,
    /// 48 and 44.1 kHz. CTS comes from [`acr_closed_form`]; the literal values are in
    /// `mode_1920x1080_120_expected_registers` and
    /// `mode_2560x2160_60_expected_registers`.
    #[test]
    fn mode_1920x1080_120_prepare_trace() {
        // RESET | ERRORF | ERRORE | FLUSH | DLATE.
        const MAI_CTL_RESET: u32 = 0x8207;
        const MAI_CTL_2CH: u32 = 0x3028;
        const MAI_THR_C: u32 = 0x1010_1c1c;
        const MAI_THR_D: u32 = 0x0808_0e1c;
        // (fs, MAI_SMP, MAI_FMT, CRP_CFG): 44.1 kHz = code 8, N = 5644 = 0x160c.
        const RATES: [(u32, u32, u32, u32); 2] = [
            (48_000, 0x0008_ca00, 0x0002_0900, 0x0100_1800),
            (44_100, 0x01d4_c030, 0x0002_0800, 0x0100_160c),
        ];
        for (g6, thr) in [(Vc6Gen::C, MAI_THR_C), (Vc6Gen::D, MAI_THR_D)] {
            for acr_clock_khz in [297_000u32, 371_250, 362_500, 453_125] {
                for (fs, smp, fmt, crp) in RATES {
                    let (_, cts) = acr_closed_form(acr_clock_khz, fs);
                    let p = AudioPrepareParams {
                        audio_clock_hz: PI5_AUDIO_CLOCK,
                        sample_rate: fs,
                        channels: 2,
                        iec_status0: 0,
                        acr_clock_khz,
                        vc6_gen: g6,
                    };
                    let hd = RecordingBank::new();
                    let core = RecordingBank::new();
                    assert_eq!(prepare(&hd, &HD1_LAYOUT, &core, &p), Ok(()));
                    assert_eq!(
                        *hd.writes.borrow(),
                        std::vec![
                            (HD1_LAYOUT.mai_smp, smp),
                            (HD1_LAYOUT.mai_ctl, MAI_CTL_RESET),
                            (HD1_LAYOUT.mai_ctl, MAI_CTL_2CH),
                            (HD1_LAYOUT.mai_fmt, fmt),
                            (HD1_LAYOUT.mai_thr, thr),
                        ],
                        "{g6:?} {acr_clock_khz} kHz fs={fs}"
                    );
                    assert_eq!(
                        *core.writes.borrow(),
                        std::vec![
                            (0x0a8, 0x0c00_0003),
                            (0x0a4, 0x0000_0010),
                            (0x0c0, 0x2100_2003),
                            (0x0d0, crp),
                            (0x0d4, cts),
                            (0x0d8, cts),
                        ],
                        "{g6:?} {acr_clock_khz} kHz fs={fs}"
                    );
                }
            }
        }
    }

    #[test]
    fn tmds_char_rate_khz_rounds_and_refuses() {
        assert_eq!(tmds_char_rate_khz(148_500_000), Ok(148_500));
        assert_eq!(tmds_char_rate_khz(432_812_499), Ok(432_812));
        assert_eq!(tmds_char_rate_khz(432_812_500), Ok(432_813));
        assert_eq!(
            tmds_char_rate_khz(0),
            Err(HdmiError::AudioAcrClockOutOfRange { khz: 0 })
        );
        assert_eq!(
            tmds_char_rate_khz(u64::MAX),
            Err(HdmiError::AudioAcrClockOutOfRange { khz: u32::MAX })
        );
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(20_000))]

        /// Whole defined C domain: clock*1000 <= INT_MAX, 128*fs no overflow.
        #[test]
        fn n_cts_matches_cref_over_c_domain(clk in 1u32..=2_147_483, fs in 1u32..=33_554_431) {
            let v = n_cts(clk, fs).unwrap();
            let c = unsafe { pigra_cref_hdmi_n_cts(clk as i32, fs) };
            prop_assert_eq!((v.n, v.cts), (c.n, c.cts));
        }
    }

    #[test]
    fn n_cts_rejects_undefined_c_domain() {
        assert_eq!(
            n_cts(148_500, 0),
            Err(HdmiError::AudioSampleRateInvalid { rate: 0 })
        );
        assert_eq!(
            n_cts(148_500, 33_554_432),
            Err(HdmiError::AudioSampleRateInvalid { rate: 33_554_432 })
        );
        assert_eq!(
            n_cts(2_147_484, 48_000),
            Err(HdmiError::AudioAcrClockOutOfRange { khz: 2_147_484 })
        );
    }

    // ── small pure pieces ────────────────────────────────────────────────────

    #[test]
    fn channel_map_matches_cref_for_every_mask() {
        for mask in 0u32..=0x1ff {
            assert_eq!(channel_map(mask), unsafe {
                pigra_cref_vc5_hdmi_channel_map(mask)
            });
        }
        assert_eq!(channel_map(0x03), 0x0000_0010);
        assert_eq!(channel_map(0xff), 0x7654_3210);
    }

    #[test]
    fn sample_rate_code_table_is_the_switch() {
        // Every code 1..=15 once, strictly increasing rates, NOT_INDICATED
        // for anything else (vc4_hdmi.c:2090-2126, vc4_regs.h:861-876).
        let codes: Vec<u32> = [
            8_000, 11_025, 12_000, 16_000, 22_050, 24_000, 32_000, 44_100, 48_000, 64_000, 88_200,
            96_000, 128_000, 176_400, 192_000,
        ]
        .iter()
        .map(|&r| sample_rate_to_mai_fmt(r))
        .collect();
        assert_eq!(codes, (1..=15).collect::<Vec<u32>>());
        assert_eq!(sample_rate_to_mai_fmt(0), 0);
        assert_eq!(sample_rate_to_mai_fmt(44_000), 0);
    }

    // ── full write traces vs cref ────────────────────────────────────────────

    fn gen_c(g: Vc6Gen) -> i32 {
        match g {
            Vc6Gen::C => CREF_VC4_GEN_6_C,
            Vc6Gen::D => CREF_VC4_GEN_6_D,
        }
    }

    fn cref_trace(
        f: impl FnOnce(&mut [pigra_cref::PigraCrefMmioWrite; CREF_AUDIO_MAX_WRITES]) -> u32,
    ) -> Vec<(usize, u32)> {
        let mut out = [pigra_cref::PigraCrefMmioWrite {
            offset: 0,
            value: 0,
        }; CREF_AUDIO_MAX_WRITES];
        let n = f(&mut out) as usize;
        out[..n]
            .iter()
            .map(|w| (w.offset as usize, w.value))
            .collect()
    }

    /// One bank stands for both HD and core: their audio offsets are
    /// disjoint (HD 0x10-0x40, core 0xa4-0xd8), so the recorded order is the
    /// global write order.
    #[test]
    fn prepare_trace_matches_cref_over_domain() {
        let mut cases = 0u32;
        for layout in [&HD0_LAYOUT, &HD1_LAYOUT] {
            for g in [Vc6Gen::C, Vc6Gen::D] {
                for &fs in &DAI_RATES {
                    for channels in 1..=8u32 {
                        for iec in [0u8, 0x02, 0xff] {
                            for &clk in &PIXEL_CLOCKS_KHZ {
                                for aclk in [PI5_AUDIO_CLOCK, HSM_RATES[3]] {
                                    let p = AudioPrepareParams {
                                        audio_clock_hz: aclk,
                                        sample_rate: fs,
                                        channels,
                                        iec_status0: iec,
                                        acr_clock_khz: clk,
                                        vc6_gen: g,
                                    };
                                    let bank = RecordingBank::new();
                                    prepare(&bank, layout, &bank, &p).unwrap();
                                    let input = CrefAudioPrepareIn {
                                        hd_mai_ctl: layout.mai_ctl as u32,
                                        hd_mai_thr: layout.mai_thr as u32,
                                        hd_mai_fmt: layout.mai_fmt as u32,
                                        hd_mai_smp: layout.mai_smp as u32,
                                        hsm_clock: aclk as u32,
                                        sample_rate: fs,
                                        channels: channels as i32,
                                        iec_status0: iec,
                                        mode_clock: clk as i32,
                                        r#gen: gen_c(g),
                                    };
                                    let c = cref_trace(|o| unsafe {
                                        pigra_cref_hdmi_audio_prepare_writes(&input, o.as_mut_ptr())
                                    });
                                    assert_eq!(*bank.writes.borrow(), c, "{p:?}");
                                    cases += 1;
                                }
                            }
                        }
                    }
                }
            }
        }
        assert_eq!(cases, 2 * 2 * 7 * 8 * 3 * 5 * 2);
    }

    #[test]
    fn prepare_rejects_bad_channels_without_writing() {
        for channels in [0u32, 9, 16] {
            let p = AudioPrepareParams {
                audio_clock_hz: PI5_AUDIO_CLOCK,
                sample_rate: 48_000,
                channels,
                iec_status0: 0,
                acr_clock_khz: 148_500,
                vc6_gen: Vc6Gen::D,
            };
            let bank = RecordingBank::new();
            assert_eq!(
                prepare(&bank, &HD0_LAYOUT, &bank, &p),
                Err(HdmiError::AudioChannelsInvalid { channels })
            );
            assert!(bank.writes.borrow().is_empty());
        }
    }

    #[test]
    fn startup_and_shutdown_traces_match_cref() {
        for layout in [&HD0_LAYOUT, &HD1_LAYOUT] {
            let bank = RecordingBank::new();
            startup(&bank, layout);
            let c = cref_trace(|o| unsafe {
                pigra_cref_hdmi_audio_startup_writes(layout.mai_ctl as u32, o.as_mut_ptr())
            });
            assert_eq!(*bank.writes.borrow(), c);

            // Core bank holds RAM_PACKET_CONFIG with the audio slot (bit 4)
            // and the master enable set; stop_packet clears bit 4 only.
            let mut init = HashMap::new();
            init.insert(RAM_PACKET_CONFIG, 0x0001_0010);
            let core = StatefulBank::new(init, |_, _, cur, _| cur);
            let hd = RecordingBank::new();
            assert_eq!(
                shutdown(&hd, layout, &core, &crate::infoframe::Unlocked),
                Ok(())
            );
            let c = cref_trace(|o| unsafe {
                pigra_cref_hdmi_audio_shutdown_writes(layout.mai_ctl as u32, o.as_mut_ptr())
            });
            assert_eq!(*hd.writes.borrow(), c);
            assert_eq!(
                *core.writes.borrow(),
                std::vec![(RAM_PACKET_CONFIG, 0x0001_0000)]
            );
        }
    }

    // ── audio infoframe through the existing infoframe writer ────────────────

    /// The DRM helper packs the audio infoframe in C
    /// (`hdmi_audio_infoframe_pack_only`, drivers/video/hdmi.c:427-456) and
    /// hands the bytes to `.audio.write_infoframe`, which calls
    /// `infoframe::write_infoframe`. Pack with the verbatim C, write with the
    /// production Rust, and check the slot-4 RAM image for 2/6/8 channels.
    #[test]
    fn audio_infoframe_from_c_packer_lands_in_slot_4() {
        use crate::infoframe::write_infoframe;
        use pigra_cref::pigra_cref_hdmi_audio_infoframe_pack_only;
        use pigra_regs::hdmi::core::RAM_PACKET_STATUS;
        use pigra_regs::hdmi::ram::PACKET_STRIDE;

        // (channels, CEA-861 channel allocation): 2.0, 5.1, 7.1.
        for (channels, ca) in [(2u8, 0x00u8), (6, 0x0b), (8, 0x13)] {
            let mut buf = [0u8; 14];
            let len = unsafe {
                pigra_cref_hdmi_audio_infoframe_pack_only(channels, ca, buf.as_mut_ptr(), buf.len())
            };
            assert_eq!(len, 14);
            // Header: type 0x84, version 1, length 10; checksum closes the sum.
            assert_eq!(&buf[..3], &[0x84, 0x01, 0x0a]);
            assert_eq!(buf.iter().fold(0u8, |a, b| a.wrapping_add(*b)), 0);
            assert_eq!(buf[4] & 0x7, channels - 1);
            assert_eq!(buf[7], ca);

            let mut init = HashMap::new();
            init.insert(RAM_PACKET_CONFIG, 0x0001_0000);
            let core = StatefulBank::new(init, |state, off, cur, _| {
                if off == RAM_PACKET_STATUS {
                    *state.get(&RAM_PACKET_CONFIG).unwrap_or(&0) & 0xffff
                } else {
                    cur
                }
            });
            let ram = RecordingBank::new();
            write_infoframe(
                &core,
                &ram,
                &crate::infoframe::Unlocked,
                0x84,
                &buf,
                |cond: &mut dyn FnMut() -> bool| cond(),
                || {},
            )
            .unwrap();
            let base = 4 * PACKET_STRIDE;
            let w = ram.writes.borrow();
            assert_eq!(
                w[0],
                (
                    base,
                    u32::from(buf[0]) | u32::from(buf[1]) << 8 | u32::from(buf[2]) << 16
                )
            );
            assert_eq!(
                w[1],
                (
                    base + 4,
                    u32::from(buf[3])
                        | u32::from(buf[4]) << 8
                        | u32::from(buf[5]) << 16
                        | u32::from(buf[6]) << 24
                )
            );
            assert!(
                w.iter()
                    .all(|(off, _)| (base..base + PACKET_STRIDE).contains(off))
            );
        }
    }

    /// Upstream computes CTS from `saved_adjusted_mode.crtc_clock` (vc4_hdmi.c:1945), doubled for
    /// frame packing (drm_modes.c:1396 via vc4_hdmi.c:1820): 148 500 kHz for 1080p24. The ACR input
    /// here is the connector's TMDS character rate, which `drm_hdmi_compute_mode_clock` doubles for
    /// frame packing too (drm_hdmi_helper.c:272-273): 148.5 MHz at 8 bpc RGB, so N and CTS equal
    /// upstream's.
    #[test]
    fn n_cts_frame_packed_1080p24_matches_doubled_crtc_clock() {
        let base_khz = 74_250u32;
        let head_crtc_clock_khz = 2 * base_khz;
        let tmds_hz: u64 = 2 * u64::from(base_khz) * 1000;
        let ours_khz = tmds_char_rate_khz(tmds_hz).unwrap();
        assert_eq!(ours_khz, head_crtc_clock_khz);
        for fs in [32_000u32, 44_100, 48_000, 96_000, 192_000] {
            assert_eq!(n_cts(ours_khz, fs), n_cts(head_crtc_clock_khz, fs));
        }
        assert_eq!(
            n_cts(ours_khz, 48_000).unwrap(),
            NCts {
                n: 6144,
                cts: 148_500
            }
        );
    }
}
