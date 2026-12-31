// SPDX-License-Identifier: GPL-2.0-only
//! HDMI register definitions for BCM2712 (Pi 5).
//! Covers vc6_hdmi_hdmi0_fields[] / vc6_hdmi_hdmi1_fields[]
//! (vc4_hdmi_regs.h:437–535), bit-field constants from vc4_hdmi.c:68–118,
//! vc4_hdmi_phy.c:117–171, and selected vc4_regs.h lines.
//!
//! Pi 5 uses two HDMI instances. Regions core/dvp/phy/ram/rm/csc are
//! identical between hdmi0 and hdmi1; only the HD region
//! has per-instance offsets captured in `HdRegLayout`.

// ── Per-instance HD-region layout ────────────────────────────────────────────

/// Per-instance offsets within the HD region.
///
/// hdmi0 and hdmi1 differ only in the seven HD-region offsets below, rows of
/// `vc6_hdmi_hdmi0_fields[]` (vc4_hdmi_regs.h:438–445) and `vc6_hdmi_hdmi1_fields[]`
/// (vc4_hdmi_regs.h:538–545). The five MAI fields are for audio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HdRegLayout {
    /// MAI DMA control. `HDMI_MAI_CTL` row in vc6_hdmi_hdmi{0,1}_fields[].
    pub mai_ctl: usize,
    /// MAI threshold. `HDMI_MAI_THR`.
    pub mai_thr: usize,
    /// MAI format. `HDMI_MAI_FMT`.
    pub mai_fmt: usize,
    /// MAI DMA data. `HDMI_MAI_DATA`.
    pub mai_data: usize,
    /// MAI sample. `HDMI_MAI_SMP`.
    pub mai_smp: usize,
    /// Video control. `HDMI_VID_CTL`. The Pi 5 disable path does not write this register: upstream
    /// notes that it should work but locks up (vc4_hdmi.c:918–926).
    pub vid_ctl: usize,
    /// Frame count. `HDMI_FRAME_COUNT`.
    pub frame_count: usize,
}

/// HD-region layout for HDMI instance 0 (`hdmi0@7c701400`).
///
/// Offsets from `vc6_hdmi_hdmi0_fields[]` (vc4_hdmi_regs.h:438–445).
pub const HD0_LAYOUT: HdRegLayout = HdRegLayout {
    mai_ctl: 0x0010,     // vc4_hdmi_regs.h:439
    mai_thr: 0x0014,     // vc4_hdmi_regs.h:440
    mai_fmt: 0x0018,     // vc4_hdmi_regs.h:441
    mai_data: 0x001c,    // vc4_hdmi_regs.h:442
    mai_smp: 0x0020,     // vc4_hdmi_regs.h:443
    vid_ctl: 0x0044,     // vc4_hdmi_regs.h:444
    frame_count: 0x0060, // vc4_hdmi_regs.h:445
};

/// HD-region layout for HDMI instance 1 (`hdmi1@7c706400`).
///
/// Offsets from `vc6_hdmi_hdmi1_fields[]` (vc4_hdmi_regs.h:538–545).
pub const HD1_LAYOUT: HdRegLayout = HdRegLayout {
    mai_ctl: 0x0030,     // vc4_hdmi_regs.h:539
    mai_thr: 0x0034,     // vc4_hdmi_regs.h:540
    mai_fmt: 0x0038,     // vc4_hdmi_regs.h:541
    mai_data: 0x003c,    // vc4_hdmi_regs.h:542
    mai_smp: 0x0040,     // vc4_hdmi_regs.h:543
    vid_ctl: 0x0048,     // vc4_hdmi_regs.h:544
    frame_count: 0x0064, // vc4_hdmi_regs.h:545
};

// ── Region sub-modules ────────────────────────────────────────────────────────

/// HDMI core region (`VC4_HDMI`).
///
/// All offsets from `vc6_hdmi_hdmi0_fields[]` (vc4_hdmi_regs.h:447–479);
/// identical for hdmi1 (vc4_hdmi_regs.h:547–579).
pub mod core {
    /// Hot-plug detect register. `HDMI_HOTPLUG` — vc4_hdmi_regs.h:477.
    pub const HOTPLUG: usize = 0x1c8;
    /// FIFO control. `HDMI_FIFO_CTL` — vc4_hdmi_regs.h:447.
    /// Note: `HDMI_CLOCK_STOP` is a DVP-region register; see `dvp::CLOCK_STOP`.
    pub const FIFO_CTL: usize = 0x07c;
    /// RAM packet configuration. `HDMI_RAM_PACKET_CONFIG` — vc4_hdmi_regs.h:449.
    pub const RAM_PACKET_CONFIG: usize = 0x0c4;
    /// RAM packet status. `HDMI_RAM_PACKET_STATUS` — vc4_hdmi_regs.h:450.
    pub const RAM_PACKET_STATUS: usize = 0x0cc;
    /// Scheduler control. `HDMI_SCHEDULER_CONTROL` — vc4_hdmi_regs.h:454.
    pub const SCHEDULER_CONTROL: usize = 0x0e8;
    /// Horizontal timing register A. `HDMI_HORZA` — vc4_hdmi_regs.h:455.
    pub const HORZA: usize = 0x0ec;
    /// Horizontal timing register B. `HDMI_HORZB` — vc4_hdmi_regs.h:456.
    pub const HORZB: usize = 0x0f0;
    /// Vertical timing register A (field 0). `HDMI_VERTA0` — vc4_hdmi_regs.h:457.
    pub const VERTA0: usize = 0x0f4;
    /// Vertical timing register B (field 0). `HDMI_VERTB0` — vc4_hdmi_regs.h:458.
    pub const VERTB0: usize = 0x0f8;
    /// Vertical timing register A (field 1, interlaced even). `HDMI_VERTA1` — vc4_hdmi_regs.h:459.
    pub const VERTA1: usize = 0x100;
    /// Vertical timing register B (field 1, interlaced odd). `HDMI_VERTB1` — vc4_hdmi_regs.h:460.
    pub const VERTB1: usize = 0x104;
    /// Miscellaneous control. `HDMI_MISC_CONTROL` — vc4_hdmi_regs.h:461.
    pub const MISC_CONTROL: usize = 0x114;
    /// Deep color configuration 1. `HDMI_DEEP_COLOR_CONFIG_1` — vc4_hdmi_regs.h:474.
    pub const DEEP_COLOR_CONFIG_1: usize = 0x18c;
    /// GCP configuration. `HDMI_GCP_CONFIG` — vc4_hdmi_regs.h:475.
    pub const GCP_CONFIG: usize = 0x194;
    /// GCP word 1. `HDMI_GCP_WORD_1` — vc4_hdmi_regs.h:476.
    pub const GCP_WORD_1: usize = 0x198;
    /// Scrambler control. `HDMI_SCRAMBLER_CTL` — vc4_hdmi_regs.h:478.
    pub const SCRAMBLER_CTL: usize = 0x1e4;

    /// `VC4_HDMI_RAM_PACKET_ENABLE = BIT(16)`. vc4_regs.h:879.
    /// Set in `RAM_PACKET_CONFIG` to enable infoframe transmission.
    pub const RAM_PACKET_CONFIG_ENABLE: u32 = 1 << 16;
    /// Infoframe packet slots: the per-packet enable bits of `RAM_PACKET_CONFIG`
    /// sit below the master enable BIT(16) (vc4_regs.h:879), so `packet_id`
    /// (`type - 0x80`, vc4_hdmi.c:614, :666) is in `[0, 16)`. Upstream has no
    /// bound check; the mirror's `InvalidInfoframeType` refusal uses this one.
    pub const RAM_PACKET_SLOTS: u32 = RAM_PACKET_CONFIG_ENABLE.trailing_zeros();

    /// `VC4_HDMI_HOTPLUG_CONNECTED = BIT(0)`. vc4_regs.h:829.
    pub const HOTPLUG_CONNECTED: u32 = 1 << 0;

    /// Minimum HSM (HDMI state machine) clock frequency in Hz.
    /// `HSM_MIN_CLOCK_FREQ = 120000000`. vc4_hdmi.c:115.
    pub const HSM_MIN_CLOCK_FREQ: u64 = 120_000_000;
    /// HDMI 1.4 maximum TMDS clock frequency in Hz.
    /// `HDMI_14_MAX_TMDS_CLK = 340 * 1000 * 1000`. vc4_hdmi.c:118.
    pub const HDMI_14_MAX_TMDS_CLK: u64 = 340_000_000;
    /// BCM2712 (Pi 5) maximum pixel clock for both HDMI instances in Hz.
    /// `bcm2712_hdmi0_variant.max_pixel_clock = 600000000`. vc4_hdmi.c:3491.
    /// Same value repeated for hdmi1 variant at vc4_hdmi.c:3519.
    pub const BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ: u32 = 600_000_000;

    /// The 1 % HSM-over-TMDS margin of `vc4_hdmi_encoder_pre_crtc_configure`:
    /// `div_u64(tmds_char_rate, 100) * 101` (vc4_hdmi.c:1526-1528) — divide
    /// first, then multiply. Divisor.
    pub const HSM_MARGIN_DIV: u64 = 100;
    /// Multiplier of the same expression (vc4_hdmi.c:1528).
    pub const HSM_MARGIN_MUL: u64 = 101;

    /// BVB (`pixel_bvb_clock`) floor ladder of
    /// `vc4_hdmi_encoder_pre_crtc_configure` (vc4_hdmi.c:1549-1554): a TMDS
    /// character rate above this gets [`BVB_RATE_HIGH_HZ`]. vc4_hdmi.c:1549.
    pub const BVB_TMDS_HIGH_TIER_HZ: u64 = 297_000_000;
    /// Above this (and not above [`BVB_TMDS_HIGH_TIER_HZ`]) the floor is
    /// [`BVB_RATE_MID_HZ`]. vc4_hdmi.c:1551.
    pub const BVB_TMDS_MID_TIER_HZ: u64 = 148_500_000;
    /// `bvb_rate = 300000000`. vc4_hdmi.c:1550.
    pub const BVB_RATE_HIGH_HZ: u64 = 300_000_000;
    /// `bvb_rate = 150000000`. vc4_hdmi.c:1552.
    pub const BVB_RATE_MID_HZ: u64 = 150_000_000;
    /// `bvb_rate = 75000000`. vc4_hdmi.c:1554.
    pub const BVB_RATE_LOW_HZ: u64 = 75_000_000;

    /// GCP colour-depth (CD) code of `vc5_hdmi_set_timings` for 8 bpc and for
    /// YCC422, "not indicated": `gcp = 0` (vc4_hdmi.c:1400, :1409). Written to
    /// `DEEP_COLOR_CONFIG_1.COLOR_DEPTH` and GCP subpacket byte 1.
    pub const GCP_CD_NOT_INDICATED: u32 = 0;
    /// GCP CD code for 10 bpc: `gcp = 5` (vc4_hdmi.c:1396).
    pub const GCP_CD_10BPC: u32 = 5;
    /// GCP CD code for 12 bpc: `gcp = 6` (vc4_hdmi.c:1393).
    pub const GCP_CD_12BPC: u32 = 6;

    // ── HORZA bit fields (vc4_hdmi.c:68–73) ──────────────────────────────────

    /// HORZA register bit-field constants.
    pub mod horza {
        /// Horizontal front porch shift. `VC5_HDMI_HORZA_HFP_SHIFT`. vc4_hdmi.c:68.
        pub const HFP_SHIFT: u32 = 16;
        /// Horizontal front porch mask. `VC5_HDMI_HORZA_HFP_MASK = VC4_MASK(28,16)`.
        /// vc4_hdmi.c:69.
        pub const HFP_MASK: u32 = 0x1fff_0000;
        /// Vertical sync polarity positive. `VC5_HDMI_HORZA_VPOS = BIT(15)`.
        /// vc4_hdmi.c:70.
        pub const VPOS: u32 = 1 << 15;
        /// Horizontal sync polarity positive. `VC5_HDMI_HORZA_HPOS = BIT(14)`.
        /// vc4_hdmi.c:71.
        pub const HPOS: u32 = 1 << 14;
        /// Horizontal active pixels shift. `VC5_HDMI_HORZA_HAP_SHIFT`. vc4_hdmi.c:72.
        pub const HAP_SHIFT: u32 = 0;
        /// Horizontal active pixels mask. `VC5_HDMI_HORZA_HAP_MASK = VC4_MASK(13,0)`.
        /// vc4_hdmi.c:73.
        pub const HAP_MASK: u32 = 0x0000_3fff;
    }

    // ── HORZB bit fields (vc4_hdmi.c:75–78) ──────────────────────────────────

    /// HORZB register bit-field constants.
    pub mod horzb {
        /// Horizontal back porch shift. `VC5_HDMI_HORZB_HBP_SHIFT`. vc4_hdmi.c:75.
        pub const HBP_SHIFT: u32 = 16;
        /// Horizontal back porch mask. `VC5_HDMI_HORZB_HBP_MASK = VC4_MASK(26,16)`.
        /// vc4_hdmi.c:76.
        pub const HBP_MASK: u32 = 0x07ff_0000;
        /// Horizontal sync pulse shift. `VC5_HDMI_HORZB_HSP_SHIFT`. vc4_hdmi.c:77.
        pub const HSP_SHIFT: u32 = 0;
        /// Horizontal sync pulse mask. `VC5_HDMI_HORZB_HSP_MASK = VC4_MASK(10,0)`.
        /// vc4_hdmi.c:78.
        pub const HSP_MASK: u32 = 0x0000_07ff;
    }

    // ── VERTA bit fields (vc4_hdmi.c:80–85) ──────────────────────────────────

    /// VERTA register bit-field constants.
    pub mod verta {
        /// Vertical sync pulse shift. `VC5_HDMI_VERTA_VSP_SHIFT`. vc4_hdmi.c:80.
        pub const VSP_SHIFT: u32 = 24;
        /// Vertical sync pulse mask. `VC5_HDMI_VERTA_VSP_MASK = VC4_MASK(28,24)`.
        /// vc4_hdmi.c:81.
        pub const VSP_MASK: u32 = 0x1f00_0000;
        /// Vertical front porch shift. `VC5_HDMI_VERTA_VFP_SHIFT`. vc4_hdmi.c:82.
        pub const VFP_SHIFT: u32 = 16;
        /// Vertical front porch mask. `VC5_HDMI_VERTA_VFP_MASK = VC4_MASK(22,16)`.
        /// vc4_hdmi.c:83.
        pub const VFP_MASK: u32 = 0x007f_0000;
        /// Vertical active lines shift. `VC5_HDMI_VERTA_VAL_SHIFT`. vc4_hdmi.c:84.
        pub const VAL_SHIFT: u32 = 0;
        /// Vertical active lines mask. `VC5_HDMI_VERTA_VAL_MASK = VC4_MASK(12,0)`.
        /// vc4_hdmi.c:85.
        pub const VAL_MASK: u32 = 0x0000_1fff;
    }

    // ── VERTB bit fields (vc4_hdmi.c:87–88 + vc4_regs.h:942–943) ────────────

    /// VERTB register bit-field constants.
    pub mod vertb {
        /// Vertical sync pulse offset shift. `VC5_HDMI_VERTB_VSPO_SHIFT`. vc4_hdmi.c:87.
        pub const VSPO_SHIFT: u32 = 16;
        /// Vertical sync pulse offset mask. `VC5_HDMI_VERTB_VSPO_MASK = VC4_MASK(29,16)`.
        /// vc4_hdmi.c:88.
        pub const VSPO_MASK: u32 = 0x3fff_0000;
        /// Vertical back porch shift. `VC4_HDMI_VERTB_VBP_SHIFT = 0`. vc4_regs.h:943.
        pub const VBP_SHIFT: u32 = 0;
        /// Vertical back porch mask. `VC4_HDMI_VERTB_VBP_MASK = VC4_MASK(8,0)`. vc4_regs.h:942.
        pub const VBP_MASK: u32 = 0x0000_01ff;
    }

    // ── FIFO_CTL bit fields (vc4_regs.h:910–920) ─────────────────────────────

    /// FIFO_CTL register bit-field constants.
    pub mod fifo_ctl {
        /// Master-slave-N mode. `VC4_HDMI_FIFO_CTL_MASTER_SLAVE_N = BIT(0)`. vc4_regs.h:919.
        pub const MASTER_SLAVE_N: u32 = 1 << 0;
        /// Trigger FIFO recentering. `VC4_HDMI_FIFO_CTL_RECENTER = BIT(6)`. vc4_regs.h:913.
        pub const RECENTER: u32 = 1 << 6;
        /// Recentering done. `VC4_HDMI_FIFO_CTL_RECENTER_DONE = BIT(14)`. vc4_regs.h:910.
        pub const RECENTER_DONE: u32 = 1 << 14;
        /// Valid write mask (bits that may be written without side-effects).
        /// `VC4_HDMI_FIFO_VALID_WRITE_MASK = 0xefff`. vc4_regs.h:920.
        pub const VALID_WRITE_MASK: u32 = 0xefff;
    }

    // ── SCHEDULER_CONTROL bit fields (vc4_regs.h:922–926) ────────────────────

    /// SCHEDULER_CONTROL register bit-field constants.
    pub mod scheduler_control {
        /// Manual format override. `VC4_HDMI_SCHEDULER_CONTROL_MANUAL_FORMAT = BIT(15)`.
        /// vc4_regs.h:922.
        pub const MANUAL_FORMAT: u32 = 1 << 15;
        /// Ignore vsync predictions. `VC4_HDMI_SCHEDULER_CONTROL_IGNORE_VSYNC_PREDICTS = BIT(5)`.
        /// vc4_regs.h:923.
        pub const IGNORE_VSYNC_PREDICTS: u32 = 1 << 5;
        /// HDMI active status. `VC4_HDMI_SCHEDULER_CONTROL_HDMI_ACTIVE = BIT(1)`.
        /// vc4_regs.h:925.
        pub const HDMI_ACTIVE: u32 = 1 << 1;
        /// Select HDMI mode (vs DVI). `VC4_HDMI_SCHEDULER_CONTROL_MODE_HDMI = BIT(0)`.
        /// vc4_regs.h:926.
        pub const MODE_HDMI: u32 = 1 << 0;
    }

    // ── MISC_CONTROL bit fields (vc4_hdmi.c:90–93) ───────────────────────────

    /// MISC_CONTROL register bit-field constants.
    pub mod misc_control {
        /// Pixel repetition shift. `VC5_HDMI_MISC_CONTROL_PIXEL_REP_SHIFT`. vc4_hdmi.c:92.
        pub const PIXEL_REP_SHIFT: u32 = 0;
        /// Pixel repetition mask. `VC5_HDMI_MISC_CONTROL_PIXEL_REP_MASK = VC4_MASK(3,0)`.
        /// vc4_hdmi.c:93.
        pub const PIXEL_REP_MASK: u32 = 0x0000_000f;
    }

    // ── SCRAMBLER_CTL bit fields (vc4_hdmi.c:95) ─────────────────────────────

    /// SCRAMBLER_CTL register bit-field constants.
    pub mod scrambler_ctl {
        /// Enable HDMI 2.0 scrambling. `VC5_HDMI_SCRAMBLER_CTL_ENABLE = BIT(0)`.
        /// vc4_hdmi.c:95.
        pub const ENABLE: u32 = 1 << 0;
    }

    // ── DEEP_COLOR_CONFIG_1 bit fields (vc4_hdmi.c:97–102) ───────────────────

    /// DEEP_COLOR_CONFIG_1 register bit-field constants.
    pub mod deep_color_config_1 {
        /// Initial packing phase shift.
        /// `VC5_HDMI_DEEP_COLOR_CONFIG_1_INIT_PACK_PHASE_SHIFT`. vc4_hdmi.c:97.
        pub const INIT_PACK_PHASE_SHIFT: u32 = 8;
        /// Initial packing phase mask.
        /// `VC5_HDMI_DEEP_COLOR_CONFIG_1_INIT_PACK_PHASE_MASK = VC4_MASK(10,8)`.
        /// vc4_hdmi.c:98.
        pub const INIT_PACK_PHASE_MASK: u32 = 0x0000_0700;
        /// Initial packing phase `vc5_hdmi_set_timings` programs:
        /// `VC4_SET_FIELD(2, VC5_HDMI_DEEP_COLOR_CONFIG_1_INIT_PACK_PHASE)`. vc4_hdmi.c:1415.
        pub const INIT_PACK_PHASE: u32 = 2;
        /// Color depth shift.
        /// `VC5_HDMI_DEEP_COLOR_CONFIG_1_COLOR_DEPTH_SHIFT`. vc4_hdmi.c:100.
        pub const COLOR_DEPTH_SHIFT: u32 = 0;
        /// Color depth mask.
        /// `VC5_HDMI_DEEP_COLOR_CONFIG_1_COLOR_DEPTH_MASK = VC4_MASK(3,0)`.
        /// vc4_hdmi.c:101.
        pub const COLOR_DEPTH_MASK: u32 = 0x0000_000f;
    }

    // ── GCP_CONFIG bit fields (vc4_hdmi.c:103) ───────────────────────────────

    /// GCP_CONFIG register bit-field constants.
    pub mod gcp_config {
        /// GCP enable. `VC5_HDMI_GCP_CONFIG_GCP_ENABLE = BIT(31)`. vc4_hdmi.c:103.
        pub const GCP_ENABLE: u32 = 1 << 31;
    }

    // ── GCP_WORD_1 bit fields (vc4_hdmi.c:105–110) ───────────────────────────

    /// GCP_WORD_1 register bit-field constants.
    pub mod gcp_word_1 {
        /// GCP subpacket byte 1 shift.
        /// `VC5_HDMI_GCP_WORD_1_GCP_SUBPACKET_BYTE_1_SHIFT`. vc4_hdmi.c:105.
        pub const GCP_SUBPACKET_BYTE_1_SHIFT: u32 = 8;
        /// GCP subpacket byte 1 mask.
        /// `VC5_HDMI_GCP_WORD_1_GCP_SUBPACKET_BYTE_1_MASK = VC4_MASK(15,8)`.
        /// vc4_hdmi.c:106.
        pub const GCP_SUBPACKET_BYTE_1_MASK: u32 = 0x0000_ff00;
        /// GCP subpacket byte 0 mask.
        /// `VC5_HDMI_GCP_WORD_1_GCP_SUBPACKET_BYTE_0_MASK = VC4_MASK(7,0)`.
        /// vc4_hdmi.c:108.
        pub const GCP_SUBPACKET_BYTE_0_MASK: u32 = 0x0000_00ff;
        /// Set AV mute. `VC5_HDMI_GCP_WORD_1_GCP_SUBPACKET_BYTE_0_SET_AVMUTE = BIT(0)`.
        /// vc4_hdmi.c:109.
        pub const GCP_SUBPACKET_BYTE_0_SET_AVMUTE: u32 = 1 << 0;
        /// Clear AV mute. `VC5_HDMI_GCP_WORD_1_GCP_SUBPACKET_BYTE_0_CLEAR_AVMUTE = BIT(4)`.
        /// vc4_hdmi.c:110.
        pub const GCP_SUBPACKET_BYTE_0_CLEAR_AVMUTE: u32 = 1 << 4;
    }
}

/// HD (High Definition) region (`VC4_HD`).
///
/// Per-instance offsets (MAI_*, VID_CTL, FRAME_COUNT) live in
/// `HdRegLayout` / `HD0_LAYOUT` / `HD1_LAYOUT`. This module holds offsets
/// and bit-field constants that are identical for hdmi0 and hdmi1.
pub mod hd {
    /// DVP control register. `HDMI_DVP_CTL` is in the `VC4_HD` region at offset 0x0000, for hdmi0
    /// (vc4_hdmi_regs.h:438) and hdmi1 (vc4_hdmi_regs.h:538) alike:
    /// `VC4_HD_REG(HDMI_DVP_CTL, 0x0000)`.
    pub const DVP_CTL: usize = 0x0000;

    /// VID_CTL register bit-field constants.
    pub mod vid_ctl {
        /// Video output enable. `VC4_HD_VID_CTL_ENABLE = BIT(31)`. vc4_regs.h:1090.
        pub const ENABLE: u32 = 1 << 31;
        /// Underflow enable. `VC4_HD_VID_CTL_UNDERFLOW_ENABLE = BIT(30)`. vc4_regs.h:1091.
        pub const UNDERFLOW_ENABLE: u32 = 1 << 30;
        /// Frame counter reset. `VC4_HD_VID_CTL_FRAME_COUNTER_RESET = BIT(29)`. vc4_regs.h:1092.
        pub const FRAME_COUNTER_RESET: u32 = 1 << 29;
        /// Vsync active-low polarity. `VC4_HD_VID_CTL_VSYNC_LOW = BIT(28)`. vc4_regs.h:1093.
        pub const VSYNC_LOW: u32 = 1 << 28;
        /// Hsync active-low polarity. `VC4_HD_VID_CTL_HSYNC_LOW = BIT(27)`. vc4_regs.h:1094.
        pub const HSYNC_LOW: u32 = 1 << 27;
        /// Clear RGB (output black). `VC4_HD_VID_CTL_CLRRGB = BIT(23)`. vc4_regs.h:1096.
        pub const CLRRGB: u32 = 1 << 23;
        /// Blank pixel insertion enable. `VC4_HD_VID_CTL_BLANKPIX = BIT(18)`. vc4_regs.h:1097.
        pub const BLANKPIX: u32 = 1 << 18;
        /// Blank insert enable. `VC4_HD_VID_CTL_BLANK_INSERT_EN = BIT(16)`. vc4_regs.h:1098.
        pub const BLANK_INSERT_EN: u32 = 1 << 16;
    }

    /// M_CTL register bit-field constants.
    pub mod m_ctl {
        /// Software reset. `VC4_HD_M_SW_RST = BIT(2)`. vc4_hdmi.c:112.
        pub const SW_RESET: u32 = 1 << 2;
        /// Module enable. `VC4_HD_M_ENABLE = BIT(0)`. vc4_hdmi.c:113.
        pub const ENABLE: u32 = 1 << 0;
    }
}

/// DVP (Digital Video Port) region (`VC5_DVP`).
///
/// Offsets from `vc6_hdmi_hdmi0_fields[]` rows `VC5_DVP_REG(...)`.
/// vc4_hdmi_regs.h:480–482. Identical for hdmi1 (vc4_hdmi_regs.h:580–582).
pub mod dvp {
    /// Clock stop register. `HDMI_CLOCK_STOP`. vc4_hdmi_regs.h:480.
    pub const CLOCK_STOP: usize = 0x0bc;
    /// VEC interface configuration. `HDMI_VEC_INTERFACE_CFG`. vc4_hdmi_regs.h:481.
    pub const VEC_INTERFACE_CFG: usize = 0x0f0;
    /// VEC interface crossbar. `HDMI_VEC_INTERFACE_XBAR`. vc4_hdmi_regs.h:482.
    pub const VEC_INTERFACE_XBAR: usize = 0x0f4;

    /// HT clock stop bit-field constants for `HDMI_CLOCK_STOP`.
    pub mod ht_clock_stop {
        /// Stop pixel clock. `VC4_DVP_HT_CLOCK_STOP_PIXEL = BIT(1)`. vc4_regs.h:1131.
        pub const PIXEL: u32 = 1 << 1;
    }

    /// VEC interface configuration register bit-field constants.
    /// `HDMI_VEC_INTERFACE_CFG` — vc4_hdmi_regs.h:481.
    pub mod vec_interface_cfg {
        /// YUV-422 format select shift. `VC5_DVP_HT_VEC_INTERFACE_CFG_SEL_422_MASK = VC4_MASK(3,2)`.
        /// vc4_regs.h:1133–1134. Shift = 2.
        pub const SEL_422_SHIFT: u32 = 2;
        /// YUV-422 format select mask. `VC5_DVP_HT_VEC_INTERFACE_CFG_SEL_422_MASK`.
        /// vc4_regs.h:1133–1134.
        pub const SEL_422_MASK: u32 = 0x0000_000c;
        /// Legacy 422 format. `VC5_DVP_HT_VEC_INTERFACE_CFG_SEL_422_FORMAT_422_LEGACY = 2`.
        /// vc4_regs.h:1135–1136.
        pub const SEL_422_FORMAT_422_LEGACY: u32 = 2;
    }
}

/// PHY region (`VC5_PHY`).
///
/// All offsets from `vc6_hdmi_hdmi0_fields[]` rows `VC5_PHY_REG(...)`.
/// vc4_hdmi_regs.h:484–505. Identical for hdmi1.
pub mod phy {
    /// PHY reset control. `HDMI_TX_PHY_RESET_CTL`. vc4_hdmi_regs.h:484.
    pub const RESET_CTL: usize = 0x000;
    /// PHY power-up control. `HDMI_TX_PHY_POWERUP_CTL`. vc4_hdmi_regs.h:485.
    pub const POWERUP_CTL: usize = 0x004;
    /// PHY lane 0 control. `HDMI_TX_PHY_CTL_0`. vc4_hdmi_regs.h:486.
    pub const PHY_CTL_0: usize = 0x008;
    /// PHY lane 1 control. `HDMI_TX_PHY_CTL_1`. vc4_hdmi_regs.h:487.
    pub const PHY_CTL_1: usize = 0x00c;
    /// PHY lane 2 control. `HDMI_TX_PHY_CTL_2`. vc4_hdmi_regs.h:488.
    pub const PHY_CTL_2: usize = 0x010;
    /// PHY clock lane control. `HDMI_TX_PHY_CTL_CK`. vc4_hdmi_regs.h:489.
    pub const PHY_CTL_CK: usize = 0x014;
    /// PLL reference clock. `HDMI_TX_PHY_PLL_REFCLK`. vc4_hdmi_regs.h:490.
    pub const PLL_REFCLK: usize = 0x01c;
    /// PLL post-KDIV. `HDMI_TX_PHY_PLL_POST_KDIV`. vc4_hdmi_regs.h:491.
    pub const PLL_POST_KDIV: usize = 0x028;
    /// PLL VCO clock divider. `HDMI_TX_PHY_PLL_VCOCLK_DIV`. vc4_hdmi_regs.h:492.
    pub const PLL_VCOCLK_DIV: usize = 0x02c;
    /// PLL configuration. `HDMI_TX_PHY_PLL_CFG`. vc4_hdmi_regs.h:493.
    pub const PLL_CFG: usize = 0x044;
    /// TMDS clock word select. `HDMI_TX_PHY_TMDS_CLK_WORD_SEL`. vc4_hdmi_regs.h:494.
    pub const TMDS_CLK_WORD_SEL: usize = 0x054;
    /// PLL miscellaneous 0. `HDMI_TX_PHY_PLL_MISC_0`. vc4_hdmi_regs.h:495.
    pub const PLL_MISC_0: usize = 0x060;
    /// PLL miscellaneous 1. `HDMI_TX_PHY_PLL_MISC_1`. vc4_hdmi_regs.h:496.
    pub const PLL_MISC_1: usize = 0x064;
    /// PLL miscellaneous 2. `HDMI_TX_PHY_PLL_MISC_2`. vc4_hdmi_regs.h:497.
    pub const PLL_MISC_2: usize = 0x068;
    /// PLL miscellaneous 3. `HDMI_TX_PHY_PLL_MISC_3`. vc4_hdmi_regs.h:498.
    pub const PLL_MISC_3: usize = 0x06c;
    /// PLL miscellaneous 4. `HDMI_TX_PHY_PLL_MISC_4`. vc4_hdmi_regs.h:499.
    pub const PLL_MISC_4: usize = 0x070;
    /// PLL miscellaneous 5. `HDMI_TX_PHY_PLL_MISC_5`. vc4_hdmi_regs.h:500.
    pub const PLL_MISC_5: usize = 0x074;
    /// PLL miscellaneous 6. `HDMI_TX_PHY_PLL_MISC_6`. vc4_hdmi_regs.h:501.
    pub const PLL_MISC_6: usize = 0x078;
    /// PLL miscellaneous 7. `HDMI_TX_PHY_PLL_MISC_7`. vc4_hdmi_regs.h:502.
    pub const PLL_MISC_7: usize = 0x07c;
    /// PLL miscellaneous 8. `HDMI_TX_PHY_PLL_MISC_8`. vc4_hdmi_regs.h:503.
    pub const PLL_MISC_8: usize = 0x080;
    /// PLL reset control. `HDMI_TX_PHY_PLL_RESET_CTL`. vc4_hdmi_regs.h:504.
    pub const PLL_RESET_CTL: usize = 0x190;
    /// PLL power-up control. `HDMI_TX_PHY_PLL_POWERUP_CTL`. vc4_hdmi_regs.h:505.
    pub const PLL_POWERUP_CTL: usize = 0x194;

    /// Oscillator frequency used as PLL reference clock input.
    /// `OSCILLATOR_FREQUENCY = 54000000`. vc4_hdmi_phy.c:171.
    pub const OSCILLATOR_FREQUENCY: u64 = 54_000_000;
    /// Minimum VCO output frequency in Hz. `VC6_VCO_MIN_FREQ`. vc4_hdmi_phy.c:605.
    pub const VC6_VCO_MIN_FREQ: u64 = 8_000_000_000;
    /// Maximum VCO output frequency in Hz. `VC6_VCO_MAX_FREQ`. vc4_hdmi_phy.c:606.
    pub const VC6_VCO_MAX_FREQ: u64 = 12_000_000_000;
    /// Largest VCO divisor `vc6_get_vco_freq` searches before it refuses the rate. Upstream's two
    /// loops have no bound (vc4_hdmi_phy.c:616, :620). The bound acts only below a TMDS rate of
    /// 1.57 MHz (8 GHz / (511 * 10)), far under any HDMI mode, and every divisor it lets through
    /// (at most 512, where the second loop exits) fits `VCODIV_MASK` (vc4_hdmi_phy.c:145).
    pub const VC6_VCO_DIV_MAX: u32 = 511;

    // ── POWERUP_CTL bit fields (vc4_hdmi_phy.c:128–135) ──────────────────────

    /// PHY power-up control bit-field constants.
    pub mod powerup_ctl {
        /// Band-gap power up. `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_BG_PWRUP = BIT(8)`.
        /// vc4_hdmi_phy.c:128.
        pub const BG_PWRUP: u32 = 1 << 8;
        /// LDO power up. `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_LDO_PWRUP = BIT(7)`.
        /// vc4_hdmi_phy.c:129.
        pub const LDO_PWRUP: u32 = 1 << 7;
        /// Bias power up. `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_BIAS_PWRUP = BIT(6)`.
        /// vc4_hdmi_phy.c:130.
        pub const BIAS_PWRUP: u32 = 1 << 6;
        /// Random number generator power up.
        /// `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_RNDGEN_PWRUP = BIT(4)`. vc4_hdmi_phy.c:131.
        pub const RNDGEN_PWRUP: u32 = 1 << 4;
        /// TX clock lane power up.
        /// `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_TX_CK_PWRUP = BIT(3)`. vc4_hdmi_phy.c:132.
        pub const TX_CK_PWRUP: u32 = 1 << 3;
        /// TX lane 2 power up.
        /// `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_TX_2_PWRUP = BIT(2)`. vc4_hdmi_phy.c:133.
        pub const TX_2_PWRUP: u32 = 1 << 2;
        /// TX lane 1 power up.
        /// `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_TX_1_PWRUP = BIT(1)`. vc4_hdmi_phy.c:134.
        pub const TX_1_PWRUP: u32 = 1 << 1;
        /// TX lane 0 power up.
        /// `VC6_HDMI_TX_PHY_HDMI_POWERUP_CTL_TX_0_PWRUP = BIT(0)`. vc4_hdmi_phy.c:135.
        pub const TX_0_PWRUP: u32 = 1 << 0;
    }

    // ── PLL_REFCLK bit fields (vc4_hdmi_phy.c:137–138) ───────────────────────

    /// PLL reference clock register bit-field constants.
    pub mod pll_refclk {
        /// Select CMOS reference clock.
        /// `VC6_HDMI_TX_PHY_PLL_REFCLK_REFCLK_SEL_CMOS = BIT(13)`. vc4_hdmi_phy.c:137.
        pub const REFCLK_SEL_CMOS: u32 = 1 << 13;
        /// Reference frequency mask.
        /// `VC6_HDMI_TX_PHY_PLL_REFCLK_REFFRQ_MASK = VC4_MASK(9,0)`. vc4_hdmi_phy.c:138.
        pub const REFFRQ_MASK: u32 = 0x0000_03ff;
    }

    // ── PLL_POST_KDIV bit fields (vc4_hdmi_phy.c:140–142) ────────────────────

    /// PLL post-KDIV register bit-field constants.
    pub mod pll_post_kdiv {
        /// Bypass enable.
        /// `VC6_HDMI_TX_PHY_PLL_POST_KDIV_BYPASS_EN = BIT(4)`. vc4_hdmi_phy.c:140.
        pub const BYPASS_EN: u32 = 1 << 4;
        /// CLK0 select mask.
        /// `VC6_HDMI_TX_PHY_PLL_POST_KDIV_CLK0_SEL_MASK = VC4_MASK(3,2)`.
        /// vc4_hdmi_phy.c:141.
        pub const CLK0_SEL_MASK: u32 = 0x0000_000c;
        /// KDIV mask.
        /// `VC6_HDMI_TX_PHY_PLL_POST_KDIV_KDIV_MASK = VC4_MASK(1,0)`. vc4_hdmi_phy.c:142.
        pub const KDIV_MASK: u32 = 0x0000_0003;
    }

    // ── PLL_VCOCLK_DIV bit fields (vc4_hdmi_phy.c:144–145) ──────────────────

    /// PLL VCO clock divider register bit-field constants.
    pub mod pll_vcoclk_div {
        /// VCO divider enable.
        /// `VC6_HDMI_TX_PHY_PLL_VCOCLK_DIV_VCODIV_EN = BIT(10)`. vc4_hdmi_phy.c:144.
        pub const VCODIV_EN: u32 = 1 << 10;
        /// VCO divider value mask.
        /// `VC6_HDMI_TX_PHY_PLL_VCOCLK_DIV_VCODIV_MASK = VC4_MASK(9,0)`.
        /// vc4_hdmi_phy.c:145.
        pub const VCODIV_MASK: u32 = 0x0000_03ff;
    }
    // The largest divisor the guard lets through is VC6_VCO_DIV_MAX + 1 (the
    // second loop exits past it); VCODIV's shift is 0, so it must fit the mask.
    const _: () = assert!(VC6_VCO_DIV_MAX < pll_vcoclk_div::VCODIV_MASK);

    // ── PHY_CTL_CHX bit fields (vc4_hdmi_phy.c:147–164) ─────────────────────

    /// PHY per-channel control register bit-field constants.
    /// Applies to CTL_0, CTL_1, CTL_2, and CTL_CK.
    pub mod phy_ctrl_chx {
        /// External current control mask. vc4_hdmi_phy.c:147.
        pub const EXT_CURRENT_CTL_MASK: u32 = 0xf000_0000;
        /// FFE enable mask. vc4_hdmi_phy.c:148.
        pub const FFE_ENABLE_MASK: u32 = 0x0800_0000;
        /// Slew rate control mask. vc4_hdmi_phy.c:149.
        pub const SLEW_RATE_CTL_MASK: u32 = 0x0400_0000;
        /// FFE post-tap enable mask. vc4_hdmi_phy.c:150.
        pub const FFE_POST_TAP_EN_MASK: u32 = 0x0200_0000;
        /// LDMOS bias control mask (bits [24:23]). vc4_hdmi_phy.c:151.
        pub const LDMOS_BIAS_CTL_MASK: u32 = 0x0180_0000;
        /// Common-mode LDMOS enable mask. vc4_hdmi_phy.c:152.
        pub const COM_MODE_LDMOS_EN_MASK: u32 = 0x0040_0000;
        /// Edge select mask. vc4_hdmi_phy.c:153.
        pub const EDGE_SEL_MASK: u32 = 0x0020_0000;
        /// External current source HS enable mask. vc4_hdmi_phy.c:154.
        pub const EXT_CURRENT_SRC_HS_EN_MASK: u32 = 0x0010_0000;
        /// Termination control mask (bits [19:18]). vc4_hdmi_phy.c:155.
        pub const TERM_CTL_MASK: u32 = 0x000c_0000;
        /// External current source enable mask. vc4_hdmi_phy.c:156.
        pub const EXT_CURRENT_SRC_EN_MASK: u32 = 0x0002_0000;
        /// Internal current source enable mask. vc4_hdmi_phy.c:157.
        pub const INT_CURRENT_SRC_EN_MASK: u32 = 0x0001_0000;
        /// Internal current control mask (bits [15:12]). vc4_hdmi_phy.c:158.
        pub const INT_CURRENT_CTL_MASK: u32 = 0x0000_f000;
        /// Internal current source HS enable mask. vc4_hdmi_phy.c:159.
        pub const INT_CURRENT_SRC_HS_EN_MASK: u32 = 0x0000_0800;
        /// Main tap current select mask (bits [10:8]). vc4_hdmi_phy.c:160.
        pub const MAIN_TAP_CURRENT_SELECT_MASK: u32 = 0x0000_0700;
        /// Post-tap current select mask (bits [7:5]). vc4_hdmi_phy.c:161.
        pub const POST_TAP_CURRENT_SELECT_MASK: u32 = 0x0000_00e0;
        /// Slew control slow loading mask (bits [4:3]). vc4_hdmi_phy.c:162.
        pub const SLEW_CTL_SLOW_LOADING_MASK: u32 = 0x0000_0018;
        /// Slew control slow driving mask (bits [2:1]). vc4_hdmi_phy.c:163.
        pub const SLEW_CTL_SLOW_DRIVING_MASK: u32 = 0x0000_0006;
        /// FFE pre-tap enable mask. vc4_hdmi_phy.c:164.
        pub const FFE_PRE_TAP_EN_MASK: u32 = 0x0000_0001;
    }

    // ── PLL_CFG bit fields (vc4_hdmi_phy.c:94–95) ───────────────────────────

    /// PLL configuration register bit-field constants.
    pub mod pll_cfg {
        /// PDIV field shift. `VC4_HDMI_TX_PHY_PLL_CFG_PDIV_SHIFT = 0`. vc4_hdmi_phy.c:94.
        pub const PDIV_SHIFT: u32 = 0;
        /// PDIV field mask. `VC4_HDMI_TX_PHY_PLL_CFG_PDIV_MASK = VC4_MASK(3,0)`. vc4_hdmi_phy.c:95.
        pub const PDIV_MASK: u32 = 0x0000_000f;
    }

    // ── PLL_RESET_CTL bit fields (vc4_hdmi_phy.c:166–167) ────────────────────

    /// PLL reset control register bit-field constants.
    pub mod pll_reset_ctl {
        /// PLL post-divider reset-bar (release = high).
        /// `VC6_HDMI_TX_PHY_PLL_RESET_CTL_PLL_PLLPOST_RESETB = BIT(1)`. vc4_hdmi_phy.c:166.
        pub const PLL_PLLPOST_RESETB: u32 = 1 << 1;
        /// PLL reset-bar (release = high).
        /// `VC6_HDMI_TX_PHY_PLL_RESET_CTL_PLL_RESETB = BIT(0)`. vc4_hdmi_phy.c:167.
        pub const PLL_RESETB: u32 = 1 << 0;
    }

    // ── PLL_POWERUP_CTL bit fields (vc4_hdmi_phy.c:169) ─────────────────────

    /// PLL power-up control register bit-field constants.
    pub mod pll_powerup_ctl {
        /// PLL power up.
        /// `VC6_HDMI_TX_PHY_PLL_POWERUP_CTL_PLL_PWRUP = BIT(0)`. vc4_hdmi_phy.c:169.
        pub const PLL_PWRUP: u32 = 1 << 0;
    }

    // ── VC6 PHY settings types + constant table ──────────────────────────────

    /// Per-lane PHY settings for one TMDS rate range.
    ///
    /// Mirrors `struct vc6_phy_lane_settings` (vc4_hdmi_phy.c:630–649).
    /// All fields are bit-widths matching the C bitfield struct; the `u32` type
    /// carries the field value that is later shifted into the CTL register via
    /// `phy_ctrl_chx` masks.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct Vc6PhyLaneSettings {
        /// `ext_current_ctl`: 4-bit field. vc4_hdmi_phy.c:631.
        pub ext_current_ctl: u32,
        /// `ffe_enable`: 1-bit field. vc4_hdmi_phy.c:632.
        pub ffe_enable: u32,
        /// `slew_rate_ctl`: 1-bit field. vc4_hdmi_phy.c:633.
        pub slew_rate_ctl: u32,
        /// `ffe_post_tap_en`: 1-bit field. vc4_hdmi_phy.c:634.
        pub ffe_post_tap_en: u32,
        /// `ldmos_bias_ctl`: 2-bit field. vc4_hdmi_phy.c:635.
        pub ldmos_bias_ctl: u32,
        /// `com_mode_ldmos_en`: 1-bit field. vc4_hdmi_phy.c:636.
        pub com_mode_ldmos_en: u32,
        /// `edge_sel`: 1-bit field. vc4_hdmi_phy.c:637.
        pub edge_sel: u32,
        /// `ext_current_src_hs_en`: 1-bit field. vc4_hdmi_phy.c:638.
        pub ext_current_src_hs_en: u32,
        /// `term_ctl`: 2-bit field. vc4_hdmi_phy.c:639.
        pub term_ctl: u32,
        /// `ext_current_src_en`: 1-bit field. vc4_hdmi_phy.c:640.
        pub ext_current_src_en: u32,
        /// `int_current_src_en`: 1-bit field. vc4_hdmi_phy.c:641.
        pub int_current_src_en: u32,
        /// `int_current_ctl`: 4-bit field. vc4_hdmi_phy.c:642.
        pub int_current_ctl: u32,
        /// `int_current_src_hs_en`: 1-bit field. vc4_hdmi_phy.c:643.
        pub int_current_src_hs_en: u32,
        /// `main_tap_current_select`: 3-bit field. vc4_hdmi_phy.c:644.
        pub main_tap_current_select: u32,
        /// `post_tap_current_select`: 3-bit field. vc4_hdmi_phy.c:645.
        pub post_tap_current_select: u32,
        /// `slew_ctl_slow_loading`: 2-bit field. vc4_hdmi_phy.c:646.
        pub slew_ctl_slow_loading: u32,
        /// `slew_ctl_slow_driving`: 2-bit field. vc4_hdmi_phy.c:647.
        pub slew_ctl_slow_driving: u32,
        /// `ffe_pre_tap_en`: 1-bit field. vc4_hdmi_phy.c:648.
        pub ffe_pre_tap_en: u32,
    }

    /// PHY settings row covering a TMDS rate range.
    ///
    /// Mirrors `struct vc6_phy_settings` (vc4_hdmi_phy.c:651–656).
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct Vc6PhySettings {
        /// Minimum TMDS character rate (inclusive) in Hz. vc4_hdmi_phy.c:652.
        pub tmds_min: u64,
        /// Maximum TMDS character rate (inclusive) in Hz. vc4_hdmi_phy.c:653.
        pub tmds_max: u64,
        /// Data lane settings (channels 0, 1, 2). vc4_hdmi_phy.c:654.
        pub data: [Vc6PhyLaneSettings; 3],
        /// Clock lane settings. vc4_hdmi_phy.c:655.
        pub clock: Vc6PhyLaneSettings,
    }

    /// Verbatim copy of `vc6_hdmi_phy_settings[]` (vc4_hdmi_phy.c:658–911).
    ///
    /// Three rows covering 0–222 MHz (HDMI 1.0–1.3), 222–297 MHz (HDMI 1.4), and 297–597 MHz (HDMI
    /// 2.0). `vc6_get_settings` selects the row.
    pub const VC6_HDMI_PHY_SETTINGS: [Vc6PhySettings; 3] = [
        // ── Row 0: 0 – 222 MHz ───────────────────────────────────────────────
        // vc4_hdmi_phy.c:659–727
        Vc6PhySettings {
            tmds_min: 0,
            tmds_max: 222_000_000,
            data: [
                Vc6PhyLaneSettings {
                    ext_current_ctl: 8, // 200mA. vc4_hdmi_phy.c:663
                    ffe_enable: 0,
                    slew_rate_ctl: 0,
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // 0.85V. vc4_hdmi_phy.c:666
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 0,
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:670
                    int_current_src_en: 0,
                    int_current_ctl: 8, // 200mA. vc4_hdmi_phy.c:673
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 7, // 17.6mA. vc4_hdmi_phy.c:676
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
                Vc6PhyLaneSettings {
                    ext_current_ctl: 8, // vc4_hdmi_phy.c:680
                    ffe_enable: 0,
                    slew_rate_ctl: 0,
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:683
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 0,
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:687
                    int_current_src_en: 0,
                    int_current_ctl: 8, // vc4_hdmi_phy.c:690
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 7, // vc4_hdmi_phy.c:693
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
                Vc6PhyLaneSettings {
                    ext_current_ctl: 8, // vc4_hdmi_phy.c:697
                    ffe_enable: 0,
                    slew_rate_ctl: 0,
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:700
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 0,
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:704
                    int_current_src_en: 0,
                    int_current_ctl: 8, // vc4_hdmi_phy.c:707
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 7, // vc4_hdmi_phy.c:710
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
            ],
            clock: Vc6PhyLaneSettings {
                ext_current_ctl: 8, // vc4_hdmi_phy.c:713
                ffe_enable: 0,
                slew_rate_ctl: 0,
                ffe_post_tap_en: 0,
                ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:716
                com_mode_ldmos_en: 0,
                edge_sel: 0,
                ext_current_src_hs_en: 0,
                term_ctl: 0,
                ext_current_src_en: 1, // vc4_hdmi_phy.c:720
                int_current_src_en: 0,
                int_current_ctl: 8, // vc4_hdmi_phy.c:723
                int_current_src_hs_en: 0,
                main_tap_current_select: 7, // vc4_hdmi_phy.c:726
                post_tap_current_select: 0,
                slew_ctl_slow_loading: 0,
                slew_ctl_slow_driving: 0,
                ffe_pre_tap_en: 0,
            },
        },
        // ── Row 1: 222_000_001 – 297 MHz ─────────────────────────────────────
        // vc4_hdmi_phy.c:729–799
        Vc6PhySettings {
            tmds_min: 222_000_001,
            tmds_max: 297_000_000,
            data: [
                Vc6PhyLaneSettings {
                    ext_current_ctl: 12, // 200mA+180mA. vc4_hdmi_phy.c:733
                    ffe_enable: 0,
                    slew_rate_ctl: 0,
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // 0.85V. vc4_hdmi_phy.c:736
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 1,           // 100 Ohm. vc4_hdmi_phy.c:739
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:742
                    int_current_src_en: 1, // vc4_hdmi_phy.c:745
                    int_current_ctl: 0,
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 0,
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
                Vc6PhyLaneSettings {
                    ext_current_ctl: 12, // vc4_hdmi_phy.c:749
                    ffe_enable: 0,
                    slew_rate_ctl: 0,
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:752
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 1,           // vc4_hdmi_phy.c:755
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:758
                    int_current_src_en: 1, // vc4_hdmi_phy.c:761
                    int_current_ctl: 0,
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 0,
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
                Vc6PhyLaneSettings {
                    ext_current_ctl: 12, // vc4_hdmi_phy.c:765
                    ffe_enable: 0,
                    slew_rate_ctl: 0,
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:768
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 1,           // vc4_hdmi_phy.c:771
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:774
                    int_current_src_en: 1, // vc4_hdmi_phy.c:777
                    int_current_ctl: 0,
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 0,
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
            ],
            clock: Vc6PhyLaneSettings {
                ext_current_ctl: 12, // vc4_hdmi_phy.c:782
                ffe_enable: 0,
                slew_rate_ctl: 0,
                ffe_post_tap_en: 0,
                ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:785
                com_mode_ldmos_en: 0,
                edge_sel: 0,
                ext_current_src_hs_en: 0,
                term_ctl: 1,           // vc4_hdmi_phy.c:788
                ext_current_src_en: 1, // vc4_hdmi_phy.c:791
                int_current_src_en: 1, // vc4_hdmi_phy.c:794
                int_current_ctl: 0,
                int_current_src_hs_en: 1, // vc4_hdmi_phy.c:797
                main_tap_current_select: 0,
                post_tap_current_select: 0,
                slew_ctl_slow_loading: 0,
                slew_ctl_slow_driving: 0,
                ffe_pre_tap_en: 0,
            },
        },
        // ── Row 2: 297_000_001 – 597_000_044 Hz ──────────────────────────────
        // vc4_hdmi_phy.c:800–910
        Vc6PhySettings {
            tmds_min: 297_000_001,
            tmds_max: 597_000_044,
            data: [
                Vc6PhyLaneSettings {
                    ext_current_ctl: 8, // 200mA. vc4_hdmi_phy.c:804
                    ffe_enable: 0,
                    slew_rate_ctl: 1, // Normal. vc4_hdmi_phy.c:807
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // 0.85V. vc4_hdmi_phy.c:810
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 3,           // 50 Ohm. vc4_hdmi_phy.c:813
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:816
                    int_current_src_en: 1, // vc4_hdmi_phy.c:819
                    int_current_ctl: 8,    // 200mA. vc4_hdmi_phy.c:822
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 7, // 17.6mA. vc4_hdmi_phy.c:825
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
                Vc6PhyLaneSettings {
                    ext_current_ctl: 8, // vc4_hdmi_phy.c:829
                    ffe_enable: 0,
                    slew_rate_ctl: 1, // vc4_hdmi_phy.c:832
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:835
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 3,           // vc4_hdmi_phy.c:838
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:841
                    int_current_src_en: 1, // vc4_hdmi_phy.c:844
                    int_current_ctl: 8,    // vc4_hdmi_phy.c:847
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 7, // vc4_hdmi_phy.c:850
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
                Vc6PhyLaneSettings {
                    ext_current_ctl: 8, // vc4_hdmi_phy.c:854
                    ffe_enable: 0,
                    slew_rate_ctl: 1, // vc4_hdmi_phy.c:857
                    ffe_post_tap_en: 0,
                    ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:860
                    com_mode_ldmos_en: 0,
                    edge_sel: 0,
                    ext_current_src_hs_en: 0,
                    term_ctl: 3,           // vc4_hdmi_phy.c:863
                    ext_current_src_en: 1, // vc4_hdmi_phy.c:866
                    int_current_src_en: 1, // vc4_hdmi_phy.c:869
                    int_current_ctl: 8,    // vc4_hdmi_phy.c:872
                    int_current_src_hs_en: 0,
                    main_tap_current_select: 7, // vc4_hdmi_phy.c:875
                    post_tap_current_select: 0,
                    slew_ctl_slow_loading: 0,
                    slew_ctl_slow_driving: 0,
                    ffe_pre_tap_en: 0,
                },
            ],
            clock: Vc6PhyLaneSettings {
                ext_current_ctl: 8, // vc4_hdmi_phy.c:880
                ffe_enable: 0,
                slew_rate_ctl: 1, // vc4_hdmi_phy.c:883
                ffe_post_tap_en: 0,
                ldmos_bias_ctl: 1, // vc4_hdmi_phy.c:886
                com_mode_ldmos_en: 0,
                edge_sel: 0,
                ext_current_src_hs_en: 1,   // vc4_hdmi_phy.c:889
                term_ctl: 3,                // vc4_hdmi_phy.c:892
                ext_current_src_en: 1,      // vc4_hdmi_phy.c:895
                int_current_src_en: 1,      // vc4_hdmi_phy.c:898
                int_current_ctl: 8,         // vc4_hdmi_phy.c:901
                int_current_src_hs_en: 1,   // vc4_hdmi_phy.c:904
                main_tap_current_select: 7, // vc4_hdmi_phy.c:907
                post_tap_current_select: 0,
                slew_ctl_slow_loading: 0,
                slew_ctl_slow_driving: 0,
                ffe_pre_tap_en: 0,
            },
        },
    ];
}

/// RAM region (`VC5_RAM`).
///
/// The per-infoframe packet data slots live here. `HDMI_RAM_PACKET_START` for
/// the VC6 field table is at offset 0x000 within this region
/// (vc4_hdmi_regs.h:511). The HDMI_CORE-region `RAM_PACKET_CONFIG` / `STATUS`
/// control which slots are active; the RAM-region holds the raw slot data.
/// `VC4_HDMI_PACKET_STRIDE = 0x24` (vc4_hdmi_regs.h:8) is the stride between
/// consecutive packet slots within this region.
pub mod ram {
    /// Stride between consecutive infoframe slots.
    /// `VC4_HDMI_PACKET_STRIDE = 0x24`. vc4_hdmi_regs.h:8.
    pub const PACKET_STRIDE: usize = 0x24;

    /// Addressable bytes of one packet slot: `VC4_HDMI_PACKET_SIZE = 31`
    /// (vc4_hdmi_regs.h:14). A slot is 9 words holding a
    /// 3-byte header plus four 7-byte subpackets, so 31 of its 36 bytes are
    /// addressable; `vc4_hdmi_write_infoframe` refuses `len > 31` (vc4_hdmi.c:683).
    pub const PACKET_SIZE: usize = 31;

    /// Base of the first RAM packet slot within the RAM region.
    /// `HDMI_RAM_PACKET_START` at offset 0x000. vc4_hdmi_regs.h:511.
    pub const RAM_PACKET_START: usize = 0x000;

    /// Base of the HDMI infoframe type-byte range (HDMI spec Table 8-1).
    /// Packet slot index = `type_byte - INFOFRAME_TYPE_BASE`; valid range [0x80, 0x8f].
    pub const INFOFRAME_TYPE_BASE: u8 = 0x80;
}

/// DRM HDMI connector-state enum values the HDMI code reads.
///
/// Not registers: these are the values of the kernel enums that
/// `drm_atomic_helper_connector_hdmi_check` writes into `drm_connector_state` and that `vc4_hdmi`
/// reads back on enable (`vc5_hdmi_csc_setup`, vc4_hdmi.c:1227-1255; `vc4_hdmi_set_timings`,
/// :1391-1408). They arrive from the C glue as plain integers (`pigra_drm_hdmi_output_config`,
/// kernel/drm/modeset_shim.h).
pub mod connector_state {
    /// `DRM_OUTPUT_COLOR_FORMAT_RGB444`. include/drm/drm_connector.h:626.
    pub const OUTPUT_COLOR_FORMAT_RGB444: u32 = 0;
    /// `DRM_OUTPUT_COLOR_FORMAT_YCBCR444`. include/drm/drm_connector.h:627.
    pub const OUTPUT_COLOR_FORMAT_YCBCR444: u32 = 1;
    /// `DRM_OUTPUT_COLOR_FORMAT_YCBCR422`. include/drm/drm_connector.h:628.
    pub const OUTPUT_COLOR_FORMAT_YCBCR422: u32 = 2;

    /// Deep-colour depths `hdmi_compute_format_bpc` can choose
    /// (`for (bpc = max_bpc; bpc >= 8; bpc -= 2)`,
    /// drm_hdmi_state_helper.c:640) under vc4's max_bpc = 12
    /// (vc4_hdmi.c:550-551); the only three `vc4_hdmi_set_timings` encodes
    /// (vc4_hdmi.c:1391-1402).
    pub const OUTPUT_BPC_8: u32 = 8;
    /// See [`OUTPUT_BPC_8`].
    pub const OUTPUT_BPC_10: u32 = 10;
    /// See [`OUTPUT_BPC_8`].
    pub const OUTPUT_BPC_12: u32 = 12;

    /// `enum drm_colorspace` values named by `vc5_hdmi_find_yuv_csc_coeffs`
    /// (vc4_hdmi.c:1179-1205). include/drm/drm_connector.h:584-601.
    pub const COLORIMETRY_SMPTE_170M_YCC: u32 = 1;
    /// include/drm/drm_connector.h:587.
    pub const COLORIMETRY_XVYCC_601: u32 = 3;
    /// include/drm/drm_connector.h:589.
    pub const COLORIMETRY_SYCC_601: u32 = 5;
    /// include/drm/drm_connector.h:590.
    pub const COLORIMETRY_OPYCC_601: u32 = 6;
    /// include/drm/drm_connector.h:592.
    pub const COLORIMETRY_BT2020_CYCC: u32 = 8;
    /// include/drm/drm_connector.h:593.
    pub const COLORIMETRY_BT2020_RGB: u32 = 9;
    /// include/drm/drm_connector.h:594.
    pub const COLORIMETRY_BT2020_YCC: u32 = 10;
    /// include/drm/drm_connector.h:596.
    pub const COLORIMETRY_DCI_P3_RGB_D65: u32 = 11;
    /// include/drm/drm_connector.h:597.
    pub const COLORIMETRY_DCI_P3_RGB_THEATER: u32 = 12;
    /// include/drm/drm_connector.h:601.
    pub const COLORIMETRY_BT601_YCC: u32 = 15;
}

/// `drm_display_mode::flags` bits the HDMI timing path reads.
///
/// Not registers: the uapi `DRM_MODE_FLAG_*` values that the kernel's
/// `struct drm_display_mode` carries in `flags` (include/drm/drm_modes.h:271-304)
/// and that `pigra_pipe_enable` hands to `pigra_drm_configure_mode` as `flags`.
pub mod mode_flags {
    /// `DRM_MODE_FLAG_INTERLACE`. include/uapi/drm/drm_mode.h:61.
    pub const INTERLACE: u32 = 1 << 4;
    /// `DRM_MODE_FLAG_DBLCLK`, "double-clocked mode". include/uapi/drm/drm_mode.h:69.
    pub const DBLCLK: u32 = 1 << 12;
}

/// RM (Rate Manager) region (`VC5_RM`).
///
/// Offsets from `vc6_hdmi_hdmi0_fields[]` rows `VC5_RM_REG(...)`.
/// vc4_hdmi_regs.h:507–509. Identical for hdmi1.
pub mod rm {
    /// RM control register. `HDMI_RM_CONTROL`. vc4_hdmi_regs.h:507.
    pub const RM_CONTROL: usize = 0x000;
    /// RM offset register. `HDMI_RM_OFFSET`. vc4_hdmi_regs.h:508.
    pub const RM_OFFSET: usize = 0x018;
    /// RM format register. `HDMI_RM_FORMAT`. vc4_hdmi_regs.h:509.
    pub const RM_FORMAT: usize = 0x01c;

    // ── RM_OFFSET bit fields (vc4_hdmi_phy.c:121–123) ────────────────────────

    /// RM_OFFSET register bit-field constants.
    pub mod rm_offset {
        /// Offset-only mode flag.
        /// `VC4_HDMI_RM_OFFSET_ONLY = BIT(31)`. vc4_hdmi_phy.c:121.
        pub const ONLY: u32 = 1 << 31;
        /// Offset field shift.
        /// `VC4_HDMI_RM_OFFSET_OFFSET_SHIFT = 0`. vc4_hdmi_phy.c:122.
        pub const OFFSET_SHIFT: u32 = 0;
        /// Offset field mask.
        /// `VC4_HDMI_RM_OFFSET_OFFSET_MASK = VC4_MASK(30,0)`. vc4_hdmi_phy.c:123.
        pub const OFFSET_MASK: u32 = 0x7fff_ffff;
    }

    // ── RM_FORMAT bit fields (vc4_hdmi_phy.c:125–126) ────────────────────────

    /// RM_FORMAT register bit-field constants.
    pub mod rm_format {
        /// Shift field shift.
        /// `VC4_HDMI_RM_FORMAT_SHIFT_SHIFT = 24`. vc4_hdmi_phy.c:125.
        pub const SHIFT_SHIFT: u32 = 24;
        /// Shift field mask.
        /// `VC4_HDMI_RM_FORMAT_SHIFT_MASK = VC4_MASK(25,24)`. vc4_hdmi_phy.c:126.
        pub const SHIFT_MASK: u32 = 0x0300_0000;
    }

    // ── RM_CONTROL bit fields (vc4_hdmi_phy.c:117–119) ───────────────────────

    /// RM_CONTROL register bit-field constants.
    pub mod rm_control {
        /// Enable freeze counters.
        /// `VC4_HDMI_RM_CONTROL_EN_FREEZE_COUNTERS = BIT(19)`. vc4_hdmi_phy.c:117.
        pub const EN_FREEZE_COUNTERS: u32 = 1 << 19;
        /// Enable load integrator.
        /// `VC4_HDMI_RM_CONTROL_EN_LOAD_INTEGRATOR = BIT(17)`. vc4_hdmi_phy.c:118.
        pub const EN_LOAD_INTEGRATOR: u32 = 1 << 17;
        /// Free-run mode (disables sync to TMDS clock).
        /// `VC4_HDMI_RM_CONTROL_FREE_RUN = BIT(4)`. vc4_hdmi_phy.c:119.
        pub const FREE_RUN: u32 = 1 << 4;
    }
}

/// CSC (Color Space Conversion) region (`VC5_CSC`).
///
/// Offsets from `vc6_hdmi_hdmi0_fields[]` rows `VC5_CSC_REG(...)`.
/// vc4_hdmi_regs.h:527–534. Identical for hdmi1.
pub mod csc {
    /// CSC control register. `HDMI_CSC_CTL`. vc4_hdmi_regs.h:527.
    pub const CSC_CTL: usize = 0x000;
    /// CSC coefficients rows [2:1] and [1:1]. `HDMI_CSC_12_11`. vc4_hdmi_regs.h:528.
    pub const CSC_12_11: usize = 0x004;
    /// CSC coefficients rows [1:4] and [1:3]. `HDMI_CSC_14_13`. vc4_hdmi_regs.h:529.
    pub const CSC_14_13: usize = 0x008;
    /// CSC coefficients rows [2:2] and [2:1]. `HDMI_CSC_22_21`. vc4_hdmi_regs.h:530.
    pub const CSC_22_21: usize = 0x00c;
    /// CSC coefficients rows [2:4] and [2:3]. `HDMI_CSC_24_23`. vc4_hdmi_regs.h:531.
    pub const CSC_24_23: usize = 0x010;
    /// CSC coefficients rows [3:2] and [3:1]. `HDMI_CSC_32_31`. vc4_hdmi_regs.h:532.
    pub const CSC_32_31: usize = 0x014;
    /// CSC coefficients rows [3:4] and [3:3]. `HDMI_CSC_34_33`. vc4_hdmi_regs.h:533.
    pub const CSC_34_33: usize = 0x018;
    /// CSC channel control. `HDMI_CSC_CHANNEL_CTL`. vc4_hdmi_regs.h:534.
    pub const CSC_CHANNEL_CTL: usize = 0x02c;

    // ── CSC_CTL bit fields (vc4_regs.h:1113–1124) ────────────────────────────

    /// CSC_CTL register bit-field constants (VC5 / Pi 5 path).
    pub mod ctl {
        /// Custom CSC mode value. `VC4_HD_CSC_CTL_MODE_CUSTOM = 3`. vc4_regs.h:1113.
        pub const MODE_CUSTOM: u32 = 3;
        /// Enable 444-to-422 downsampling. `VC5_MT_CP_CSC_CTL_USE_444_TO_422 = BIT(6)`.
        /// vc4_regs.h:1117.
        pub const USE_444_TO_422: u32 = 1 << 6;
        /// 444-to-422 filter mode shift. vc4_regs.h:1118–1119 (`VC4_MASK(5,4)`, shift 4).
        pub const FILTER_MODE_444_TO_422_SHIFT: u32 = 4;
        /// 444-to-422 filter mode mask. `VC5_MT_CP_CSC_CTL_FILTER_MODE_444_TO_422_MASK`.
        /// vc4_regs.h:1118–1119.
        pub const FILTER_MODE_444_TO_422_MASK: u32 = 0x0000_0030;
        /// Standard 444-to-422 filter mode. `VC5_MT_CP_CSC_CTL_FILTER_MODE_444_TO_422_STANDARD = 3`.
        /// vc4_regs.h:1120–1121.
        pub const FILTER_MODE_444_TO_422_STANDARD: u32 = 3;
        /// Enable range suppression. `VC5_MT_CP_CSC_CTL_USE_RNG_SUPPRESSION = BIT(3)`.
        /// vc4_regs.h:1122.
        pub const USE_RNG_SUPPRESSION: u32 = 1 << 3;
        /// Enable CSC. `VC5_MT_CP_CSC_CTL_ENABLE = BIT(2)`. vc4_regs.h:1123.
        pub const ENABLE: u32 = 1 << 2;
        /// CSC mode shift. `VC5_MT_CP_CSC_CTL_MODE_MASK = VC4_MASK(1,0)`, shift 0.
        /// vc4_regs.h:1124.
        pub const MODE_SHIFT: u32 = 0;
        /// CSC mode mask. vc4_regs.h:1124.
        pub const MODE_MASK: u32 = 0x0000_0003;
    }

    // ── CSC_CHANNEL_CTL bit fields (vc4_regs.h:1126–1129) ───────────────────

    /// CSC_CHANNEL_CTL register bit-field constants.
    pub mod channel_ctl {
        /// Output remap shift. `VC5_MT_CP_CHANNEL_CTL_OUTPUT_REMAP_MASK = VC4_MASK(7,6)`.
        /// vc4_regs.h:1126–1127. Shift = 6.
        pub const OUTPUT_REMAP_SHIFT: u32 = 6;
        /// Output remap mask. vc4_regs.h:1126–1127.
        pub const OUTPUT_REMAP_MASK: u32 = 0x0000_00c0;
        /// Legacy-style output remap. `VC5_MT_CP_CHANNEL_CTL_OUTPUT_REMAP_LEGACY_STYLE = 2`.
        /// vc4_regs.h:1128–1129.
        pub const OUTPUT_REMAP_LEGACY_STYLE: u32 = 2;
    }

    // ── VEC interface crossbar defaults (vc4_hdmi.c:1216, :1252) ─────────────

    /// VEC interface crossbar defaults for YUV and RGB output.
    pub mod xbar {
        /// Default crossbar value for YUV output. `if_xbar = 0x543210`. vc4_hdmi.c:1216.
        pub const IF_XBAR_YUV_DEFAULT: u32 = 0x543210;
        /// Default crossbar value for RGB output. `if_xbar = 0x354021`. vc4_hdmi.c:1252.
        pub const IF_XBAR_RGB_DEFAULT: u32 = 0x354021;
    }

    // ── CSC matrix type and tables ────────────────────────────────────────────

    /// A 3x4 CSC matrix in signed 2p13 fixed-point with signed 9p6 offsets.
    /// Rows are [row][col] with col 3 being the offset term.
    /// vc4_hdmi.c:1021–1025 doc-block.
    pub type CscMatrix = [[u16; 4]; 3];

    /// RGB-to-RGB CSC matrix table (full range and limited range).
    ///
    /// Index 0 = full range (unity matrix), index 1 = limited range
    /// (squash 0–255 to 16–235). vc4_hdmi.c:1026–1056.
    pub const VC5_HDMI_CSC_FULL_RGB_TO_RGB: [CscMatrix; 2] = [
        // Full range: unity
        [
            [0x2000, 0x0000, 0x0000, 0x0000],
            [0x0000, 0x2000, 0x0000, 0x0000],
            [0x0000, 0x0000, 0x2000, 0x0000],
        ],
        // Limited range
        [
            [0x1b80, 0x0000, 0x0000, 0x0400],
            [0x0000, 0x1b80, 0x0000, 0x0400],
            [0x0000, 0x0000, 0x1b80, 0x0400],
        ],
    ];

    /// Full-RGB to YUV BT.601 CSC matrix table.
    ///
    /// Index 0 = full range, index 1 = limited range. vc4_hdmi.c:1063–1087.
    pub const VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT601: [CscMatrix; 2] = [
        // Full Range
        [
            [0x0991, 0x12c9, 0x03a6, 0x0000],
            [0xfa9b, 0xf567, 0x1000, 0x2000],
            [0x1000, 0xf29b, 0xfd67, 0x2000],
        ],
        // Limited Range
        [
            [0x082f, 0x1012, 0x031f, 0x0400],
            [0xfb48, 0xf6ba, 0x0e00, 0x2000],
            [0x0e00, 0xf448, 0xfdba, 0x2000],
        ],
    ];

    /// Full-RGB to YUV BT.709 CSC matrix table.
    ///
    /// Index 0 = full range, index 1 = limited range. vc4_hdmi.c:1094–1119.
    pub const VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT709: [CscMatrix; 2] = [
        // Full Range
        [
            [0x06ce, 0x16e3, 0x024f, 0x0000],
            [0xfc56, 0xf3ac, 0x1000, 0x2000],
            [0x1000, 0xf179, 0xfe89, 0x2000],
        ],
        // Limited Range
        [
            [0x05d2, 0x1394, 0x01fa, 0x0400],
            [0xfccc, 0xf536, 0x0e00, 0x2000],
            [0x0e00, 0xf34a, 0xfeb8, 0x2000],
        ],
    ];

    /// Full-RGB to YUV BT.2020 CSC matrix table.
    ///
    /// Index 0 = full range, index 1 = limited range. vc4_hdmi.c:1126–1150.
    pub const VC5_HDMI_CSC_FULL_RGB_TO_YUV_BT2020: [CscMatrix; 2] = [
        // Full Range
        [
            [0x0868, 0x15b2, 0x01e6, 0x0000],
            [0xfb89, 0xf479, 0x1000, 0x2000],
            [0x1000, 0xf14a, 0xfeb8, 0x2000],
        ],
        // Limited Range
        [
            [0x082f, 0x1012, 0x031f, 0x0400],
            [0xfb48, 0xf6ba, 0x0e00, 0x2000],
            [0x0e00, 0xf448, 0xfdba, 0x2000],
        ],
    ];
}

// ── HDMI audio (MAI / CRP / CTS) ─────────────────────────────────────────

/// HDMI audio registers and bit fields.
///
/// Register offsets are `VC4_HDMI_REG` rows, that is, offsets in the HDMI core region (same bank as
/// [`core`]), identical for hdmi0 (vc4_hdmi_regs.h:448-463) and hdmi1 (:548-563). The five MAI
/// registers of the HD region are per-instance and live in [`HdRegLayout`]. The bit fields are from
/// `vc4_regs.h`.
pub mod audio {
    /// `HDMI_MAI_CHANNEL_MAP`. vc4_hdmi_regs.h:462 / :562.
    pub const MAI_CHANNEL_MAP: usize = 0x0a4;
    /// `HDMI_MAI_CONFIG`. vc4_hdmi_regs.h:463 / :563.
    pub const MAI_CONFIG: usize = 0x0a8;
    /// `HDMI_AUDIO_PACKET_CONFIG`. vc4_hdmi_regs.h:448 / :548.
    pub const AUDIO_PACKET_CONFIG: usize = 0x0c0;
    /// `HDMI_CRP_CFG`. vc4_hdmi_regs.h:451 / :551.
    pub const CRP_CFG: usize = 0x0d0;
    /// `HDMI_CTS_0`. vc4_hdmi_regs.h:452 / :552.
    pub const CTS_0: usize = 0x0d4;
    /// `HDMI_CTS_1`. vc4_hdmi_regs.h:453 / :553.
    pub const CTS_1: usize = 0x0d8;

    /// `HDMI_INFOFRAME_TYPE_AUDIO = 0x84`. include/linux/hdmi.h:61. The type
    /// byte `vc4_hdmi_audio_reset` stops (vc4_hdmi.c:2044).
    pub const INFOFRAME_TYPE_AUDIO: u8 = 0x84;

    /// Largest channel count the CPU DAI accepts: `channels_max = 8`
    /// (vc4_hdmi.c:2289); also the loop bound of `vc5_hdmi_channel_map`
    /// (:1879) and the `max_i2s_playback_channels` given to
    /// `drm_connector_hdmi_audio_init` (:568).
    pub const MAX_CHANNELS: u32 = 8;
    /// Smallest channel count the CPU DAI accepts: `channels_min = 1`
    /// (vc4_hdmi.c:2288). `GENMASK(channels - 1, 0)` (:2196) needs >= 1.
    pub const MIN_CHANNELS: u32 = 1;
    /// Bits per channel slot in `MAI_CHANNEL_MAP` on VC5+/BCM2712:
    /// `i << (4 * i)` in `vc5_hdmi_channel_map` (vc4_hdmi.c:1881).
    pub const CHANNEL_MAP_BITS_PER_CHANNEL: u32 = 4;

    /// `n = 128 * samplerate / 1000` (vc4_hdmi.c:1944): the multiplier.
    /// Also the `128 * samplerate` CTS divisor (:1946).
    pub const ACR_FS_MULTIPLIER: u32 = 128;
    /// `n = 128 * samplerate / 1000` (vc4_hdmi.c:1944): the divisor.
    pub const ACR_N_DIVISOR: u32 = 1000;
    /// `mode->crtc_clock * 1000` (vc4_hdmi.c:1945): `drm_display_mode`
    /// clocks are in kHz.
    pub const KHZ_TO_HZ: u32 = 1000;

    /// `IEC958_AES0_NONAUDIO = (1<<1)`. include/sound/asoundef.h:27. Checked
    /// on `params->iec.status[0]` to pick the HBR format (vc4_hdmi.c:2179).
    pub const IEC958_AES0_NONAUDIO: u8 = 1 << 1;
    /// Channel count that selects HBR for non-audio streams:
    /// `params->channels == 8` (vc4_hdmi.c:2180).
    pub const HBR_CHANNELS: u32 = 8;

    /// `HDMI_MAI_CTL` bits. vc4_regs.h:1043-1062.
    pub mod mai_ctl {
        /// `VC4_HD_MAI_CTL_DLATE = BIT(15)`. vc4_regs.h:1043.
        pub const DLATE: u32 = 1 << 15;
        /// `VC4_HD_MAI_CTL_CHALIGN = BIT(13)`. vc4_regs.h:1045.
        pub const CHALIGN: u32 = 1 << 13;
        /// `VC4_HD_MAI_CTL_WHOLSMP = BIT(12)`. vc4_regs.h:1046.
        pub const WHOLSMP: u32 = 1 << 12;
        /// `VC4_HD_MAI_CTL_FLUSH = BIT(9)`. vc4_regs.h:1049.
        pub const FLUSH: u32 = 1 << 9;
        /// `VC4_HD_MAI_CTL_CHNUM_MASK = VC4_MASK(7, 4)`. vc4_regs.h:1054.
        pub const CHNUM_MASK: u32 = 0x0000_00f0;
        /// `VC4_HD_MAI_CTL_ENABLE = BIT(3)`. vc4_regs.h:1056.
        pub const ENABLE: u32 = 1 << 3;
        /// `VC4_HD_MAI_CTL_ERRORE = BIT(2)`. vc4_regs.h:1058.
        pub const ERRORE: u32 = 1 << 2;
        /// `VC4_HD_MAI_CTL_ERRORF = BIT(1)`. vc4_regs.h:1060.
        pub const ERRORF: u32 = 1 << 1;
        /// `VC4_HD_MAI_CTL_RESET = BIT(0)`. vc4_regs.h:1062.
        pub const RESET: u32 = 1 << 0;
    }

    /// `HDMI_MAI_THR` fields and the values `vc4_hdmi_audio_prepare` programs.
    pub mod mai_thr {
        /// `VC4_HD_MAI_THR_PANICHIGH_MASK = VC4_MASK(29, 24)`. vc4_regs.h:1064.
        pub const PANICHIGH_MASK: u32 = 0x3f00_0000;
        /// `VC4_HD_MAI_THR_PANICLOW_MASK = VC4_MASK(21, 16)`. vc4_regs.h:1066.
        pub const PANICLOW_MASK: u32 = 0x003f_0000;
        /// `VC4_HD_MAI_THR_DREQHIGH_MASK = VC4_MASK(13, 8)`. vc4_regs.h:1068.
        pub const DREQHIGH_MASK: u32 = 0x0000_3f00;
        /// `VC4_HD_MAI_THR_DREQLOW_MASK = VC4_MASK(5, 0)`. vc4_regs.h:1070.
        pub const DREQLOW_MASK: u32 = 0x0000_003f;
        /// `VC6_D_HD_MAI_THR_PANICHIGH_MASK = VC4_MASK(29, 23)`. vc4_regs.h:1073.
        pub const D_PANICHIGH_MASK: u32 = 0x3f80_0000;
        /// `VC6_D_HD_MAI_THR_PANICLOW_MASK = VC4_MASK(21, 15)`. vc4_regs.h:1075.
        pub const D_PANICLOW_MASK: u32 = 0x003f_8000;
        /// `VC6_D_HD_MAI_THR_DREQHIGH_MASK = VC4_MASK(13, 7)`. vc4_regs.h:1077.
        pub const D_DREQHIGH_MASK: u32 = 0x0000_3f80;
        /// `VC6_D_HD_MAI_THR_DREQLOW_MASK = VC4_MASK(6, 0)`. vc4_regs.h:1079.
        pub const D_DREQLOW_MASK: u32 = 0x0000_007f;
        /// Panic threshold (high and low) for VC5/VC6: `0x10`
        /// (vc4_hdmi.c:2204-2205 for VC4_GEN_6_D, :2212-2213 for 6_C/5).
        pub const PANIC: u32 = 0x10;
        /// DREQ threshold (high and low) for VC5/VC6: `0x1c`
        /// (vc4_hdmi.c:2206-2207 for VC4_GEN_6_D, :2214-2215 for 6_C/5).
        pub const DREQ: u32 = 0x1c;
    }

    /// `HDMI_MAI_SMP` fields. vc4_regs.h:1082-1088: "Divider from HDMI HSM
    /// clock to MAI serial clock. Sampling period converges to N / (M + 1)
    /// cycles."
    pub mod mai_smp {
        /// `VC4_HD_MAI_SMP_N_MASK = VC4_MASK(31, 8)`. vc4_regs.h:1085.
        pub const N_MASK: u32 = 0xffff_ff00;
        /// `VC4_HD_MAI_SMP_M_MASK = VC4_MASK(7, 0)`. vc4_regs.h:1087.
        pub const M_MASK: u32 = 0x0000_00ff;
    }

    /// `HDMI_MAI_FMT` fields and codes. vc4_regs.h:849-876.
    pub mod mai_fmt {
        /// `VC4_HDMI_MAI_FORMAT_AUDIO_FORMAT_MASK = VC4_MASK(23, 16)`. vc4_regs.h:849.
        pub const AUDIO_FORMAT_MASK: u32 = 0x00ff_0000;
        /// `VC4_HDMI_MAI_FORMAT_SAMPLE_RATE_MASK = VC4_MASK(15, 8)`. vc4_regs.h:857.
        pub const SAMPLE_RATE_MASK: u32 = 0x0000_ff00;
        /// `VC4_HDMI_MAI_FORMAT_PCM = 2`. vc4_regs.h:853.
        pub const FORMAT_PCM: u32 = 2;
        /// `VC4_HDMI_MAI_FORMAT_HBR = 200`. vc4_regs.h:854.
        pub const FORMAT_HBR: u32 = 200;
        /// `VC4_HDMI_MAI_SAMPLE_RATE_NOT_INDICATED = 0`. vc4_regs.h:861,
        /// the `default:` arm of `sample_rate_to_mai_fmt` (vc4_hdmi.c:2123-2124).
        pub const SAMPLE_RATE_NOT_INDICATED: u32 = 0;
        /// `sample_rate_to_mai_fmt` (vc4_hdmi.c:2090-2126) as a table:
        /// `(rate_hz, VC4_HDMI_MAI_SAMPLE_RATE_*)`, codes vc4_regs.h:862-876.
        pub const SAMPLE_RATE_CODES: [(u32, u32); 15] = [
            (8_000, 1),
            (11_025, 2),
            (12_000, 3),
            (16_000, 4),
            (22_050, 5),
            (24_000, 6),
            (32_000, 7),
            (44_100, 8),
            (48_000, 9),
            (64_000, 10),
            (88_200, 11),
            (96_000, 12),
            (128_000, 13),
            (176_400, 14),
            (192_000, 15),
        ];
    }

    /// `HDMI_MAI_CONFIG` fields. vc4_regs.h:831-834.
    pub mod mai_config {
        /// `VC4_HDMI_MAI_CONFIG_FORMAT_REVERSE = BIT(27)`. vc4_regs.h:831.
        pub const FORMAT_REVERSE: u32 = 1 << 27;
        /// `VC4_HDMI_MAI_CONFIG_BIT_REVERSE = BIT(26)`. vc4_regs.h:832.
        pub const BIT_REVERSE: u32 = 1 << 26;
        /// `VC4_HDMI_MAI_CHANNEL_MASK_MASK = VC4_MASK(15, 0)`. vc4_regs.h:833.
        pub const CHANNEL_MASK_MASK: u32 = 0x0000_ffff;
    }

    /// `HDMI_AUDIO_PACKET_CONFIG` fields. vc4_regs.h:836-847.
    pub mod audio_packet_config {
        /// `VC4_HDMI_AUDIO_PACKET_ZERO_DATA_ON_SAMPLE_FLAT = BIT(29)`. vc4_regs.h:836.
        pub const ZERO_DATA_ON_SAMPLE_FLAT: u32 = 1 << 29;
        /// `VC4_HDMI_AUDIO_PACKET_ZERO_DATA_ON_INACTIVE_CHANNELS = BIT(24)`. vc4_regs.h:837.
        pub const ZERO_DATA_ON_INACTIVE_CHANNELS: u32 = 1 << 24;
        /// `VC4_HDMI_AUDIO_PACKET_B_FRAME_IDENTIFIER_MASK = VC4_MASK(13, 10)`. vc4_regs.h:840.
        pub const B_FRAME_IDENTIFIER_MASK: u32 = 0x0000_3c00;
        /// `VC4_HDMI_AUDIO_PACKET_CEA_MASK_MASK = VC4_MASK(7, 0)`. vc4_regs.h:846.
        pub const CEA_MASK_MASK: u32 = 0x0000_00ff;
        /// "The B frame identifier should match the value used by alsa-lib
        /// (8)": `VC4_SET_FIELD(0x8, ..._B_FRAME_IDENTIFIER)`, vc4_hdmi.c:2190-2194.
        pub const B_FRAME_IDENTIFIER_ALSA: u32 = 0x8;
    }

    /// `HDMI_CRP_CFG` fields. vc4_regs.h:881-892.
    pub mod crp_cfg {
        /// `VC4_HDMI_CRP_CFG_EXTERNAL_CTS_EN = BIT(24)`. vc4_regs.h:890.
        pub const EXTERNAL_CTS_EN: u32 = 1 << 24;
        /// `VC4_HDMI_CRP_CFG_N_MASK = VC4_MASK(19, 0)`. vc4_regs.h:891.
        pub const N_MASK: u32 = 0x000f_ffff;
    }
}

// ── HDMI CEC ─────────────────────────────────────────────────────────────

/// HDMI CEC registers.
///
/// `VC5_CEC_REG` rows (vc4_hdmi_regs.h:513-525 hdmi0, :613-625 hdmi1): the
/// DT `reg-names = "cec"` window (bcm2712.dtsi:468 hdmi0 `0x7d510800`, :498
/// hdmi1 `0x7d511000`). Offsets are identical for both instances.
/// The `HDMI_CEC_CPU_*` registers are VC4 (BCM2835) only: BCM2712 has
/// `external_irq_controller = true` (vc4_hdmi.c:3502/:3530) and never
/// touches them.
pub mod cec {
    /// `HDMI_CEC_CNTRL_1`. vc4_hdmi_regs.h:513.
    pub const CNTRL_1: usize = 0x010;
    /// `HDMI_CEC_CNTRL_2`. vc4_hdmi_regs.h:514.
    pub const CNTRL_2: usize = 0x014;
    /// `HDMI_CEC_CNTRL_3`. vc4_hdmi_regs.h:515.
    pub const CNTRL_3: usize = 0x018;
    /// `HDMI_CEC_CNTRL_4`. vc4_hdmi_regs.h:516.
    pub const CNTRL_4: usize = 0x01c;
    /// `HDMI_CEC_CNTRL_5`. vc4_hdmi_regs.h:517.
    pub const CNTRL_5: usize = 0x020;
    /// `HDMI_CEC_TX_DATA_1`; `_2.._4` follow at +4 (vc4_hdmi_regs.h:518-521).
    /// Upstream indexes them as `HDMI_CEC_TX_DATA_1 + (i >> 2)`
    /// (vc4_hdmi.c:2863), i.e. consecutive enum entries = consecutive words.
    pub const TX_DATA_1: usize = 0x028;
    /// `HDMI_CEC_RX_DATA_1`; `_2.._4` follow at +4 (vc4_hdmi_regs.h:522-525),
    /// indexed as `HDMI_CEC_RX_DATA_1 + (i >> 2)` (vc4_hdmi.c:2578).
    pub const RX_DATA_1: usize = 0x038;
    /// Bytes per `TX_DATA_n` / `RX_DATA_n` word: the `i += 4` loops
    /// (vc4_hdmi.c:2577, :2862) pack four message bytes per register.
    pub const BYTES_PER_DATA_WORD: usize = 4;
    /// Bits per message byte inside a data word: `msg[i + 1] << 8` etc.
    /// (vc4_hdmi.c:2581-2583, :2865-2867).
    pub const BITS_PER_BYTE: u32 = 8;
    /// `CEC_MAX_MSG_SIZE = 16`. include/uapi/linux/cec.h:14; the `len > 16`
    /// guards at vc4_hdmi.c:2572 and :2852.
    pub const MAX_MSG_SIZE: usize = 16;
    /// `log_addr & 0xf` (vc4_hdmi.c:2830): a CEC logical address is 4 bits.
    pub const LOG_ADDR_MASK: u8 = 0xf;

    /// `CEC_CLOCK_FREQ = 40000` (vc4_hdmi.c:116): the CEC bit clock the
    /// divider targets, "40 kHz = 25 usec" (vc4_regs.h:978).
    pub const CEC_CLOCK_FREQ: u64 = 40_000;
    /// `1000000 / CEC_CLOCK_FREQ`, "clock period in microseconds"
    /// (vc4_hdmi.c:2704-2705): the numerator.
    pub const USEC_PER_SEC: u32 = 1_000_000;

    /// The microsecond thresholds `vc4_hdmi_cec_enable` converts to bit-clock
    /// counts (vc4_hdmi.c:2733-2754). Each is also a CEC-spec window edge as
    /// the in-tree CEC pin framework names them (drivers/media/cec/core/
    /// cec-pin.c:17-33).
    pub mod timing_us {
        /// Start bit total, max: `CEC_TIM_START_BIT_TOTAL_MAX` (cec-pin.c:22).
        pub const T_4700: u32 = 4700;
        /// Start bit total, nominal: `CEC_TIM_START_BIT_TOTAL` (cec-pin.c:20).
        pub const T_4500: u32 = 4500;
        /// Start bit total, min: `CEC_TIM_START_BIT_TOTAL_MIN` (cec-pin.c:21).
        pub const T_4300: u32 = 4300;
        /// Start bit low, max: `CEC_TIM_START_BIT_LOW_MAX` (cec-pin.c:19).
        pub const T_3900: u32 = 3900;
        /// Start bit low: vc4_hdmi.c:2753. Not a cec-pin.c constant; lies in
        /// `[CEC_TIM_START_BIT_LOW_MIN, CEC_TIM_START_BIT_LOW]` (cec-pin.c:17-18).
        pub const T_3600: u32 = 3600;
        /// Start bit low, min: `CEC_TIM_START_BIT_LOW_MIN` (cec-pin.c:18).
        pub const T_3500: u32 = 3500;
        /// Data bit total, max: `CEC_TIM_DATA_BIT_TOTAL_MAX` (cec-pin.c:33).
        pub const T_2750: u32 = 2750;
        /// Data bit total, nominal: `CEC_TIM_DATA_BIT_TOTAL` (cec-pin.c:31).
        pub const T_2400: u32 = 2400;
        /// Data bit total, min: `CEC_TIM_DATA_BIT_TOTAL_MIN` (cec-pin.c:32).
        pub const T_2050: u32 = 2050;
        /// Data bit 0 low, max: `CEC_TIM_DATA_BIT_0_LOW_MAX` (cec-pin.c:27).
        pub const T_1700: u32 = 1700;
        /// Data bit 0 low, nominal: `CEC_TIM_DATA_BIT_0_LOW` (cec-pin.c:25).
        pub const T_1500: u32 = 1500;
        /// Data bit 0 low, min: `CEC_TIM_DATA_BIT_0_LOW_MIN` (cec-pin.c:26).
        pub const T_1300: u32 = 1300;
        /// Data bit 1 low, max: `CEC_TIM_DATA_BIT_1_LOW_MAX` (cec-pin.c:30).
        pub const T_800: u32 = 800;
        /// Data bit 1 low, nominal: `CEC_TIM_DATA_BIT_1_LOW` (cec-pin.c:28).
        pub const T_600: u32 = 600;
        /// Data bit 1 low, min: `CEC_TIM_DATA_BIT_1_LOW_MIN` (cec-pin.c:29).
        pub const T_400: u32 = 400;
    }

    /// `HDMI_CEC_CNTRL_1` fields. vc4_regs.h:946-980.
    pub mod cntrl_1 {
        /// `VC4_HDMI_CEC_TX_STATUS_GOOD = BIT(30)`. vc4_regs.h:951.
        pub const TX_STATUS_GOOD: u32 = 1 << 30;
        /// `VC4_HDMI_CEC_REC_WRD_CNT_MASK = VC4_MASK(27, 24)`. vc4_regs.h:955.
        pub const REC_WRD_CNT_MASK: u32 = 0x0f00_0000;
        /// `VC4_HDMI_CEC_REC_WRD_CNT_SHIFT = 24`. vc4_regs.h:956.
        pub const REC_WRD_CNT_SHIFT: u32 = 24;
        /// `VC4_HDMI_CEC_CLEAR_RECEIVE_OFF = BIT(21)`. vc4_regs.h:967.
        pub const CLEAR_RECEIVE_OFF: u32 = 1 << 21;
        /// `VC4_HDMI_CEC_START_XMIT_BEGIN = BIT(20)`. vc4_regs.h:971.
        pub const START_XMIT_BEGIN: u32 = 1 << 20;
        /// `VC4_HDMI_CEC_MESSAGE_LENGTH_MASK = VC4_MASK(19, 16)`. vc4_regs.h:972.
        pub const MESSAGE_LENGTH_MASK: u32 = 0x000f_0000;
        /// `VC4_HDMI_CEC_MESSAGE_LENGTH_SHIFT = 16`. vc4_regs.h:973.
        pub const MESSAGE_LENGTH_SHIFT: u32 = 16;
        /// `VC4_HDMI_CEC_ADDR_MASK = VC4_MASK(15, 12)`. vc4_regs.h:975.
        pub const ADDR_MASK: u32 = 0x0000_f000;
        /// `VC4_HDMI_CEC_ADDR_SHIFT = 12`. vc4_regs.h:976.
        pub const ADDR_SHIFT: u32 = 12;
        /// `VC4_HDMI_CEC_DIV_CLK_CNT_MASK = VC4_MASK(11, 0)`. vc4_regs.h:979.
        pub const DIV_CLK_CNT_MASK: u32 = 0x0000_0fff;
    }

    /// `HDMI_CEC_CNTRL_2` fields. vc4_regs.h:985-994.
    pub mod cntrl_2 {
        /// `VC4_HDMI_CEC_CNT_TO_1500_US_MASK = VC4_MASK(30, 24)`. vc4_regs.h:985.
        pub const CNT_TO_1500_US_MASK: u32 = 0x7f00_0000;
        /// `VC4_HDMI_CEC_CNT_TO_1300_US_MASK = VC4_MASK(23, 17)`. vc4_regs.h:987.
        pub const CNT_TO_1300_US_MASK: u32 = 0x00fe_0000;
        /// `VC4_HDMI_CEC_CNT_TO_800_US_MASK = VC4_MASK(16, 11)`. vc4_regs.h:989.
        pub const CNT_TO_800_US_MASK: u32 = 0x0001_f800;
        /// `VC4_HDMI_CEC_CNT_TO_600_US_MASK = VC4_MASK(10, 5)`. vc4_regs.h:991.
        pub const CNT_TO_600_US_MASK: u32 = 0x0000_07e0;
        /// `VC4_HDMI_CEC_CNT_TO_400_US_MASK = VC4_MASK(4, 0)`. vc4_regs.h:993.
        pub const CNT_TO_400_US_MASK: u32 = 0x0000_001f;
    }

    /// `HDMI_CEC_CNTRL_3` fields. vc4_regs.h:996-1003.
    pub mod cntrl_3 {
        /// `VC4_HDMI_CEC_CNT_TO_2750_US_MASK = VC4_MASK(31, 24)`. vc4_regs.h:996.
        pub const CNT_TO_2750_US_MASK: u32 = 0xff00_0000;
        /// `VC4_HDMI_CEC_CNT_TO_2400_US_MASK = VC4_MASK(23, 16)`. vc4_regs.h:998.
        pub const CNT_TO_2400_US_MASK: u32 = 0x00ff_0000;
        /// `VC4_HDMI_CEC_CNT_TO_2050_US_MASK = VC4_MASK(15, 8)`. vc4_regs.h:1000.
        pub const CNT_TO_2050_US_MASK: u32 = 0x0000_ff00;
        /// `VC4_HDMI_CEC_CNT_TO_1700_US_MASK = VC4_MASK(7, 0)`. vc4_regs.h:1002.
        pub const CNT_TO_1700_US_MASK: u32 = 0x0000_00ff;
    }

    /// `HDMI_CEC_CNTRL_4` fields. vc4_regs.h:1005-1012.
    pub mod cntrl_4 {
        /// `VC4_HDMI_CEC_CNT_TO_4300_US_MASK = VC4_MASK(31, 24)`. vc4_regs.h:1005.
        pub const CNT_TO_4300_US_MASK: u32 = 0xff00_0000;
        /// `VC4_HDMI_CEC_CNT_TO_3900_US_MASK = VC4_MASK(23, 16)`. vc4_regs.h:1007.
        pub const CNT_TO_3900_US_MASK: u32 = 0x00ff_0000;
        /// `VC4_HDMI_CEC_CNT_TO_3600_US_MASK = VC4_MASK(15, 8)`. vc4_regs.h:1009.
        pub const CNT_TO_3600_US_MASK: u32 = 0x0000_ff00;
        /// `VC4_HDMI_CEC_CNT_TO_3500_US_MASK = VC4_MASK(7, 0)`. vc4_regs.h:1011.
        pub const CNT_TO_3500_US_MASK: u32 = 0x0000_00ff;
    }

    /// `HDMI_CEC_CNTRL_5` fields. vc4_regs.h:1014-1024.
    pub mod cntrl_5 {
        /// `VC4_HDMI_CEC_TX_SW_RESET = BIT(27)`. vc4_regs.h:1014.
        pub const TX_SW_RESET: u32 = 1 << 27;
        /// `VC4_HDMI_CEC_RX_SW_RESET = BIT(26)`. vc4_regs.h:1015.
        pub const RX_SW_RESET: u32 = 1 << 26;
        /// `VC4_HDMI_CEC_CNT_TO_4700_US_MASK = VC4_MASK(15, 8)`. vc4_regs.h:1021.
        pub const CNT_TO_4700_US_MASK: u32 = 0x0000_ff00;
        /// `VC4_HDMI_CEC_CNT_TO_4500_US_MASK = VC4_MASK(7, 0)`. vc4_regs.h:1023.
        pub const CNT_TO_4500_US_MASK: u32 = 0x0000_00ff;
    }
}
