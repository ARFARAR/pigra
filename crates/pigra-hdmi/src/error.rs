// SPDX-License-Identifier: GPL-2.0-only
//! Error type for HDMI operations.

/// Errors returned by HDMI operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HdmiError {
    /// PHY init: no divisor in [1, 511] puts the VCO in the [8 GHz, 12 GHz] band for this TMDS
    /// character rate. `vc6_phy_get_vco_freq` (vc4_hdmi_phy.c:608–628) returns an out-of-band rate
    /// instead (deviation DEV-130).
    TmdsRateOutOfRange { rate: u64 },

    /// Mode set: the FIFO recenter did not assert the DONE bit within the iteration budget.
    /// `WARN_ONCE` at vc4_hdmi.c:1478–1479.
    TimeoutWaitingForRecenter { iters: u32 },

    /// Post-enable: `HDMI_ACTIVE` did not assert within
    /// `max_iters_active_wait` iterations after setting `MODE_HDMI`.
    /// Mirrors `wait_for(..., 1000)` at vc4_hdmi.c:1674–1677.
    TimeoutWaitingForHdmiActive { iters: u32 },

    /// Post-enable: `HDMI_ACTIVE` did not de-assert within
    /// `max_iters_active_wait` iterations after clearing `MODE_HDMI`.
    /// Mirrors `wait_for(!, 1000)` at vc4_hdmi.c:1685–1688.
    TimeoutWaitingForHdmiInactive { iters: u32 },

    /// Post-enable: after the `wait_for` succeeded, a re-read of
    /// `SCHEDULER_CONTROL` did not show `HDMI_ACTIVE` set. Mirrors
    /// `WARN_ON(!(... & HDMI_ACTIVE))` at vc4_hdmi.c:1694–1695.
    HdmiActiveUnexpectedlyInactive,

    /// Infoframe: `type_byte - 0x80` is not in `[0, 15]`. Infoframe type bytes are in
    /// `[0x80, 0x8f]`: the per-packet bits of `RAM_PACKET_CONFIG` are bits 0–15 and the master
    /// enable is BIT(16) (vc4_regs.h:879). `type - 0x80` at vc4_hdmi.c:614, :666.
    InvalidInfoframeType { type_byte: u8 },

    /// Infoframe: the payload is longer than the addressable part of one packet slot. The C
    /// checks `len > VC4_HDMI_PACKET_SIZE` (31, vc4_hdmi_regs.h:14) at vc4_hdmi.c:683 and
    /// returns -ENOMEM (:684).
    InfoframeTooLong { len: usize, max: usize },

    /// Infoframe: polled `RAM_PACKET_STATUS` but the per-packet
    /// bit never went low within `max_iters` iterations after clearing it in
    /// `RAM_PACKET_CONFIG`. Mirrors `wait_for(!..., 100)` at vc4_hdmi.c:628–629.
    TimeoutWaitingForPacketStop { iters: u32 },

    /// Infoframe: polled `RAM_PACKET_STATUS` but the per-packet
    /// bit never went high within `max_iters` iterations after setting it in
    /// `RAM_PACKET_CONFIG`. Mirrors `wait_for(..., 100)` at vc4_hdmi.c:732–733.
    TimeoutWaitingForPacketStart { iters: u32 },

    /// Connector state: `conn_state->hdmi.output_bpc` is not one of the depths
    /// `vc5_hdmi_set_timings` encodes (8/10/12, vc4_hdmi.c:1391-1402). Unreachable while the
    /// connector is created with max_bpc = 12; reported instead of programming 8 bpc silently.
    UnsupportedOutputBpc { bpc: u32 },

    /// Connector state: `conn_state->hdmi.output_format` is not one of the formats the connector
    /// advertises (RGB444 / YCbCr422 / YCbCr444, vc4_hdmi.c:559-561). `vc5_hdmi_csc_setup` has no
    /// arm for anything else (its `default: break;`, vc4_hdmi.c:1257-1258).
    UnsupportedOutputFormat { format: u32 },

    /// `VC4_SET_FIELD` (vc4_regs.h:14-18) is `WARN_ON(!FIELD_FIT)`, then `FIELD_PREP`. Upstream
    /// warns and writes the truncated value; this crate refuses (deviation DEV-48).
    FieldOverflow { field: &'static str, value: u32 },

    /// Audio: the audio clock rate does not fit the `u32 hsm_clock` that
    /// `vc4_hdmi_audio_set_mai_clock` stores it in (vc4_hdmi.c:1910, :1918); upstream truncates it
    /// silently (deviation DEV-48).
    AudioClockOutOfRange { hz: u64 },

    /// Audio: sample rate 0, or `128 * samplerate` (vc4_hdmi.c:1944, :1946) overflows
    /// `unsigned int`. With 0, `rational_best_approximation` returns m = 0 (`m - 1` underflows at
    /// :1929) and `do_div` divides by zero (:1946). Deviation DEV-48.
    AudioSampleRateInvalid { rate: u32 },

    /// Audio: channel count outside the DAI's `channels_min..=channels_max` (1..=8,
    /// vc4_hdmi.c:2288-2289). `GENMASK(channels - 1, 0)` (:2196) is undefined for 0. Deviation
    /// DEV-48.
    AudioChannelsInvalid { channels: u32 },

    /// Audio: `mode->crtc_clock * 1000` (vc4_hdmi.c:1945) is an `int` product, so an ACR clock
    /// above `INT_MAX` Hz is signed overflow in C. The ACR clock is the TMDS character rate
    /// (`audio::tmds_char_rate_khz`), which also refuses 0 (no mode programmed) and a kHz value
    /// beyond `u32`. Deviation DEV-48.
    AudioAcrClockOutOfRange { khz: u32 },

    /// CEC: `cec_rate / CEC_CLOCK_FREQ` (vc4_hdmi.c:269) is 0 or does not fit
    /// `VC4_HDMI_CEC_DIV_CLK_CNT_MASK` (12 bits, vc4_regs.h:979). Upstream shifts it in unmasked
    /// (:270), so an oversize count would spill into the CEC logical address field (bits 15:12).
    /// Deviation DEV-47.
    CecClockOutOfRange { hz: u64 },

    /// CEC: message length outside `1..=CEC_MAX_MSG_SIZE`. Upstream rejects `len > 16` with
    /// `-ENOMEM` and a `drm_err` (vc4_hdmi.c:2852-2856); `len == 0` would make `msg->len - 1`
    /// (:2873) underflow (the CEC core never passes it, cec-adap.c:841).
    CecMessageLengthInvalid { len: usize },

    /// An interlaced mode (or any mode, on a variant with `unsupported_odd_h_timings`) that still
    /// has an odd `hdisplay`, `hsync_start`, `hsync_end` or `htotal` after the DBLCLK fixup:
    /// upstream's `-EINVAL` from `vc4_hdmi_encoder_atomic_check` (vc4_hdmi.c:1799-1802), which it
    /// returns without a log line.
    OddHTimingInterlaced,
}
