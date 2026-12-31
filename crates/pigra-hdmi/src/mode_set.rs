// SPDX-License-Identifier: GPL-2.0-only
//! Mode-set timings and FIFO recenter.
//! Mirrors `vc5_hdmi_set_timings` (vc4_hdmi.c:1335–1440), `vc4_hdmi_recenter_fifo`
//! (vc4_hdmi.c:1442–1482) and the horizontal-timing check of `vc4_hdmi_encoder_atomic_check`
//! (vc4_hdmi.c:1783–1803). The BCM2835 `vc4_hdmi_set_timings` (:1271–1333) is not used on the Pi 5.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    connector_state::{OUTPUT_BPC_8, OUTPUT_BPC_10, OUTPUT_BPC_12},
    core::{
        DEEP_COLOR_CONFIG_1, FIFO_CTL, GCP_CD_10BPC, GCP_CD_12BPC, GCP_CD_NOT_INDICATED,
        GCP_CONFIG, GCP_WORD_1, HORZA, HORZB, MISC_CONTROL, VERTA0, VERTA1, VERTB0, VERTB1,
        deep_color_config_1, fifo_ctl, gcp_config, gcp_word_1, horza, horzb, misc_control, verta,
        vertb,
    },
    dvp::CLOCK_STOP,
    mode_flags,
};

use super::{HdmiError, csc::HdmiOutputFormat, variant::HdmiVariant};

/// Pixel repetition mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PixelRep {
    /// No repetition (pixel_rep = 1). Standard mode.
    Single,
    /// Double repetition (pixel_rep = 2): every `DRM_MODE_FLAG_DBLCLK` mode,
    /// e.g. CEA 720(1440)x240p (VIC 8/9) and 720(1440)x288p (VIC 23/24).
    Double,
}

impl PixelRep {
    /// `pixel_rep = (mode->flags & DRM_MODE_FLAG_DBLCLK) ? 2 : 1`
    /// (vc4_hdmi.c:1343), the HDMI side only. The PV of an HDMI encoder
    /// stays at 1 (`(DBLCLK && !is_hdmi) ? 2 : 1`, vc4_crtc.c:373), so the
    /// HDMI block, not the PV, repeats each pixel of a DBLCLK mode.
    pub fn from_mode_flags(flags: u32) -> Self {
        if flags & mode_flags::DBLCLK != 0 {
            PixelRep::Double
        } else {
            PixelRep::Single
        }
    }

    /// Raw integer value used in arithmetic (1 or 2).
    #[inline]
    fn as_u32(self) -> u32 {
        match self {
            PixelRep::Single => 1,
            PixelRep::Double => 2,
        }
    }
}

/// Output bit depth.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputBpc {
    /// 8 bits per component. GCP color depth code = 0.
    Bpc8,
    /// 10 bits per component. GCP color depth code = 5.
    Bpc10,
    /// 12 bits per component. GCP color depth code = 6.
    Bpc12,
}

impl OutputBpc {
    /// Maps `conn_state->hdmi.output_bpc` (as chosen by
    /// `drm_atomic_helper_connector_hdmi_check`) onto the three depths
    /// `vc5_hdmi_set_timings` switches on (vc4_hdmi.c:1391–1402).
    pub fn from_bpc(bpc: u32) -> Result<Self, HdmiError> {
        match bpc {
            OUTPUT_BPC_8 => Ok(OutputBpc::Bpc8),
            OUTPUT_BPC_10 => Ok(OutputBpc::Bpc10),
            OUTPUT_BPC_12 => Ok(OutputBpc::Bpc12),
            _ => Err(HdmiError::UnsupportedOutputBpc { bpc }),
        }
    }

    /// GCP color depth packet byte value (vc4_hdmi.c:1391–1402).
    fn gcp_code(self) -> u32 {
        match self {
            OutputBpc::Bpc12 => GCP_CD_12BPC,
            OutputBpc::Bpc10 => GCP_CD_10BPC,
            OutputBpc::Bpc8 => GCP_CD_NOT_INDICATED,
        }
    }
}

/// The adjusted mode's timings as `vc5_hdmi_set_timings` reads them
/// (vc4_hdmi.c:1335-1440): the horizontals are the plain `h*` members, after
/// `encoder_check_odd_h` and before `pixel_rep` (`set_timings` multiplies
/// them itself, :1368-1383); the verticals are `crtc_v*`, which
/// `drm_mode_set_crtcinfo(…, CRTC_INTERLACE_HALVE_V | CRTC_STEREO_DOUBLE)`
/// (:1820) halved for an interlaced mode and doubled for a frame-packed one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimingInputs {
    /// Horizontal display width in pixels.
    pub hdisplay: u32,
    /// Horizontal total (including blanking) in pixels.
    pub htotal: u32,
    /// Horizontal sync start in pixels.
    pub hsync_start: u32,
    /// Horizontal sync end in pixels.
    pub hsync_end: u32,
    /// Vertical display height in lines.
    pub vdisplay: u32,
    /// Vertical total (including blanking) in lines.
    pub vtotal: u32,
    /// Vertical sync start in lines.
    pub vsync_start: u32,
    /// Vertical sync end in lines.
    pub vsync_end: u32,
    /// True if hsync is positive polarity.
    pub hsync_pos: bool,
    /// True if vsync is positive polarity.
    pub vsync_pos: bool,
    /// True for interlaced modes.
    pub interlaced: bool,
    /// Pixel repetition mode.
    pub pixel_rep: PixelRep,
    /// Output bit depth.
    pub output_bpc: OutputBpc,
    /// Output color format.
    pub output_format: HdmiOutputFormat,
}

/// The horizontal timings of `crtc_state->adjusted_mode` that
/// `vc4_hdmi_encoder_atomic_check` checks and fixes up (vc4_hdmi.c:1783-1803):
/// the plain `h*` members (`u16` in `struct drm_display_mode`), not `crtc_h*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HTimings {
    pub hdisplay: u16,
    pub hsync_start: u16,
    pub hsync_end: u16,
    pub htotal: u16,
}

/// The odd-horizontal-timing block of `vc4_hdmi_encoder_atomic_check`
/// (vc4_hdmi.c:1783-1803): on a variant that cannot output odd
/// horizontals (BCM2712: interlaced modes only, `unsupported_odd_h_timings =
/// false`, `unsupported_int_odd_h_timings = true`, :3500-3501, :3528-3529), a
/// DBLCLK mode gets `hsync_start` and then `hsync_end` pulled one pixel in to
/// make the porch and the sync even (:1793-1796, the 480i / 576i fixup), and a
/// mode that still has an odd value is refused (:1799-1802). `flags` is
/// `mode->flags`.
///
/// Fixes `h` in place, as upstream fixes `adjusted_mode`, also on the refusal
/// path. Idempotent: on a fixed mode both differences are even. Upstream
/// returns `-EINVAL` without a log line, and so does the caller.
pub fn encoder_check_odd_h(
    variant: &HdmiVariant,
    h: &mut HTimings,
    flags: u32,
) -> Result<(), HdmiError> {
    // vc4_hdmi.c:1783-1785.
    if !(variant.unsupported_odd_h_timings
        || (variant.unsupported_int_odd_h_timings && flags & mode_flags::INTERLACE != 0))
    {
        return Ok(());
    }
    if flags & mode_flags::DBLCLK != 0 {
        // :1793-1796. Upstream's `u16` fields promote to `int`, so a wrapped
        // difference has the parity of the true one, and `--` wraps a `u16`
        // at 0: `wrapping_sub` is both.
        if h.hsync_start.wrapping_sub(h.hdisplay) & 1 != 0 {
            h.hsync_start = h.hsync_start.wrapping_sub(1);
        }
        if h.hsync_end.wrapping_sub(h.hsync_start) & 1 != 0 {
            h.hsync_end = h.hsync_end.wrapping_sub(1);
        }
    }
    // :1799-1802.
    if (h.hdisplay | h.hsync_start | h.hsync_end | h.htotal) & 1 != 0 {
        return Err(HdmiError::OddHTimingInterlaced);
    }
    Ok(())
}

/// Program the HDMI timing registers and the GCP deep-colour packets.
///
/// Mirrors `vc5_hdmi_set_timings` (vc4_hdmi.c:1335–1440). Ten writes to `hdmi_core`, in upstream's
/// order: `HORZA`, `HORZB`, `VERTA0`, `VERTA1`, `VERTB0`, `VERTB1`, then the read-modify-writes of
/// `DEEP_COLOR_CONFIG_1`, `GCP_WORD_1`, `GCP_CONFIG` and `MISC_CONTROL` (vc4_hdmi.c:1412–1433).
/// The last write is `CLOCK_STOP = 0` to `dvp` (:1435).
///
/// For YCbCr 4:2:2, `gcp = 0` whatever `output_bpc` is (vc4_hdmi.c:1404–1410).
pub fn set_timings<C: MmioBank, D: MmioBank>(hdmi_core: &C, dvp: &D, inputs: &TimingInputs) {
    let pixel_rep = inputs.pixel_rep.as_u32();

    // Horizontal front porch = hsync_start - hdisplay
    let hfp = (inputs.hsync_start - inputs.hdisplay) * pixel_rep;
    // Horizontal active pixels
    let hap = inputs.hdisplay * pixel_rep;
    // Horizontal back porch = htotal - hsync_end
    let hbp = (inputs.htotal - inputs.hsync_end) * pixel_rep;
    // Horizontal sync pulse
    let hsp = (inputs.hsync_end - inputs.hsync_start) * pixel_rep;

    // HORZA: [VPOS | HPOS | HAP | HFP]  (vc4_hdmi.c:1368–1375)
    let horza_val = (if inputs.vsync_pos { horza::VPOS } else { 0 })
        | (if inputs.hsync_pos { horza::HPOS } else { 0 })
        | ((hap << horza::HAP_SHIFT) & horza::HAP_MASK)
        | ((hfp << horza::HFP_SHIFT) & horza::HFP_MASK);
    hdmi_core.write32(HORZA, horza_val);

    // HORZB: [HBP | HSP]  (vc4_hdmi.c:1377–1383)
    let horzb_val = ((hbp << horzb::HBP_SHIFT) & horzb::HBP_MASK)
        | ((hsp << horzb::HSP_SHIFT) & horzb::HSP_MASK);
    hdmi_core.write32(HORZB, horzb_val);

    // VERTA: VSP | VFP | VAL  (vc4_hdmi.c:1344–1348)
    let vsp = inputs.vsync_end - inputs.vsync_start;
    let vfp = inputs.vsync_start - inputs.vdisplay;
    let val = inputs.vdisplay;
    let verta_val = ((vsp << verta::VSP_SHIFT) & verta::VSP_MASK)
        | ((vfp << verta::VFP_SHIFT) & verta::VFP_MASK)
        | ((val << verta::VAL_SHIFT) & verta::VAL_MASK);

    // VERTB (field 1 / odd): VSPO = htotal >> (2 - pixel_rep), VBP = vtotal - vsync_end + interlaced
    // vc4_hdmi.c:1349–1353
    let vspo_field1 = inputs.htotal >> (2 - pixel_rep);
    let vbp_field1 = inputs.vtotal - inputs.vsync_end + (if inputs.interlaced { 1 } else { 0 });
    let vertb_val = ((vspo_field1 << vertb::VSPO_SHIFT) & vertb::VSPO_MASK)
        | ((vbp_field1 << vertb::VBP_SHIFT) & vertb::VBP_MASK);

    // VERTB0 (even field): VSPO = 0, VBP = vtotal - vsync_end
    // vc4_hdmi.c:1354–1357. The VSPO field is 0, so only VBP is packed.
    let vbp_even = inputs.vtotal - inputs.vsync_end;
    let vertb_even_val = (vbp_even << vertb::VBP_SHIFT) & vertb::VBP_MASK;

    // VERTA0 = VERTA1 = verta_val
    hdmi_core.write32(VERTA0, verta_val);
    hdmi_core.write32(VERTA1, verta_val);

    // VERTB0 = vertb_even (even/progressive field), VERTB1 = vertb (odd field)
    hdmi_core.write32(VERTB0, vertb_even_val);
    hdmi_core.write32(VERTB1, vertb_val);

    // GCP color depth code (vc4_hdmi.c:1391–1410)
    let mut gcp = inputs.output_bpc.gcp_code();
    // YCC422 is always 36-bit and not considered deep colour, so gcp = 0
    if inputs.output_format == HdmiOutputFormat::Yuv422 {
        gcp = GCP_CD_NOT_INDICATED;
    }

    // DEEP_COLOR_CONFIG_1: INIT_PACK_PHASE=2, COLOR_DEPTH=gcp  (vc4_hdmi.c:1412–1417)
    let mut reg = hdmi_core.read32(DEEP_COLOR_CONFIG_1);
    reg &= !(deep_color_config_1::INIT_PACK_PHASE_MASK | deep_color_config_1::COLOR_DEPTH_MASK);
    reg |= (deep_color_config_1::INIT_PACK_PHASE << deep_color_config_1::INIT_PACK_PHASE_SHIFT)
        & deep_color_config_1::INIT_PACK_PHASE_MASK;
    reg |= (gcp << deep_color_config_1::COLOR_DEPTH_SHIFT) & deep_color_config_1::COLOR_DEPTH_MASK;
    hdmi_core.write32(DEEP_COLOR_CONFIG_1, reg);

    // GCP_WORD_1: set GCP_SUBPACKET_BYTE_1=gcp, clear BYTE_0 field, set CLEAR_AVMUTE
    // (vc4_hdmi.c:1419–1424)
    let mut reg = hdmi_core.read32(GCP_WORD_1);
    reg &= !gcp_word_1::GCP_SUBPACKET_BYTE_1_MASK;
    reg |= (gcp << gcp_word_1::GCP_SUBPACKET_BYTE_1_SHIFT) & gcp_word_1::GCP_SUBPACKET_BYTE_1_MASK;
    reg &= !gcp_word_1::GCP_SUBPACKET_BYTE_0_MASK;
    reg |= gcp_word_1::GCP_SUBPACKET_BYTE_0_CLEAR_AVMUTE;
    hdmi_core.write32(GCP_WORD_1, reg);

    // GCP_CONFIG: set GCP_ENABLE  (vc4_hdmi.c:1426–1428)
    let mut reg = hdmi_core.read32(GCP_CONFIG);
    reg |= gcp_config::GCP_ENABLE;
    hdmi_core.write32(GCP_CONFIG, reg);

    // MISC_CONTROL: pixel_rep - 1 in PIXEL_REP field  (vc4_hdmi.c:1430–1433)
    // Written after GCP_CONFIG, as in the C.
    let mut reg = hdmi_core.read32(MISC_CONTROL);
    reg &= !misc_control::PIXEL_REP_MASK;
    reg |= ((pixel_rep - 1) << misc_control::PIXEL_REP_SHIFT) & misc_control::PIXEL_REP_MASK;
    hdmi_core.write32(MISC_CONTROL, reg);

    // CLOCK_STOP = 0 in DVP region, the last write  (vc4_hdmi.c:1435)
    dvp.write32(CLOCK_STOP, 0);
}

/// Recenter the HDMI FIFO to eliminate drift.
///
/// Mirrors `vc4_hdmi_recenter_fifo` (vc4_hdmi.c:1442–1482). Performs two
/// double-pulse sequences on `FIFO_CTL` (clear RECENTER, then set RECENTER),
/// then waits for `FIFO_CTL & RECENTER_DONE`.
///
/// `settle` runs once, between the two pulse pairs, where the C sleeps
/// `usleep_range(1000, 1100)` (vc4_hdmi.c:1465). A sleep needs a kernel primitive this `no_std`
/// crate does not have, so the caller supplies it.
///
/// `wait` is upstream's `wait_for(cond, 1)` (:1476), the caller's for the same reason: it calls
/// the condition until that is true or the time is up and returns whether it was true.
///
/// Returns `Err(TimeoutWaitingForRecenter)` if the DONE bit is not set when `wait` gives up.
pub fn recenter_fifo<C: MmioBank, W: FnOnce()>(
    hdmi_core: &C,
    settle: W,
    wait: impl FnOnce(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), HdmiError> {
    // Read current FIFO_CTL and mask to valid-write bits (vc4_hdmi.c:1455–1456)
    let drift = hdmi_core.read32(FIFO_CTL) & fifo_ctl::VALID_WRITE_MASK;

    // First pulse: clear RECENTER then set RECENTER (vc4_hdmi.c:1458–1461)
    hdmi_core.write32(FIFO_CTL, drift & !fifo_ctl::RECENTER);
    hdmi_core.write32(FIFO_CTL, drift | fifo_ctl::RECENTER);

    // usleep_range(1000, 1100) between the pulse pairs  (vc4_hdmi.c:1465)
    settle();

    // Second pulse: clear then set again (vc4_hdmi.c:1469–1472)
    hdmi_core.write32(FIFO_CTL, drift & !fifo_ctl::RECENTER);
    hdmi_core.write32(FIFO_CTL, drift | fifo_ctl::RECENTER);

    // Wait for RECENTER_DONE (vc4_hdmi.c:1476–1477)
    if wait(&mut || hdmi_core.read32(FIFO_CTL) & fifo_ctl::RECENTER_DONE != 0) {
        Ok(())
    } else {
        Err(HdmiError::TimeoutWaitingForRecenter)
    }
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use crate::{
        BCM2712_HDMI0_VARIANT, BCM2712_HDMI1_VARIANT, HdmiError, HdmiVariant,
        csc::HdmiOutputFormat,
        mode_set::{
            HTimings, OutputBpc, PixelRep, TimingInputs, encoder_check_odd_h, recenter_fifo,
            set_timings,
        },
    };
    use pigra_regs::hdmi::core::{FIFO_CTL, fifo_ctl};
    use pigra_regs::hdmi::core::{HORZA, HORZB, MISC_CONTROL, VERTA0, VERTA1, VERTB0, VERTB1};
    use pigra_regs::hdmi::dvp::CLOCK_STOP;
    use pigra_regs::hdmi::mode_flags::{DBLCLK, INTERLACE};
    extern crate std;
    use pigra_test_bank::{RecordingBank, StatefulBank};
    use std::collections::HashMap;

    /// Construct a simple `StatefulBank` with all registers zero and a pass-through hook.
    fn stateful_zero() -> StatefulBank {
        StatefulBank::new(HashMap::new(), |_, _, cur, _| cur)
    }

    /// Construct a `StatefulBank` with one register pre-set to a given value.
    fn stateful_with(offset: usize, value: u32) -> StatefulBank {
        let mut m = HashMap::new();
        m.insert(offset, value);
        StatefulBank::new(m, |_, _, cur, _| cur)
    }

    // Helper: build a 720p60 progressive mode
    fn timing_720p() -> TimingInputs {
        // CEA-861 720p60: 1280x720@60Hz, pixel clock 74.25 MHz, positive sync
        TimingInputs {
            hdisplay: 1280,
            htotal: 1650,
            hsync_start: 1390,
            hsync_end: 1430,
            vdisplay: 720,
            vtotal: 750,
            vsync_start: 725,
            vsync_end: 730,
            hsync_pos: true,
            vsync_pos: true,
            interlaced: false,
            pixel_rep: PixelRep::Single,
            output_bpc: OutputBpc::Bpc8,
            output_format: HdmiOutputFormat::Rgb,
        }
    }

    // Helper: build a 1080p60 progressive mode
    fn timing_1080p() -> TimingInputs {
        // CEA-861 1080p60: 1920x1080@60Hz, pixel clock 148.5 MHz
        TimingInputs {
            hdisplay: 1920,
            htotal: 2200,
            hsync_start: 2008,
            hsync_end: 2052,
            vdisplay: 1080,
            vtotal: 1125,
            vsync_start: 1084,
            vsync_end: 1089,
            hsync_pos: true,
            vsync_pos: true,
            interlaced: false,
            pixel_rep: PixelRep::Single,
            output_bpc: OutputBpc::Bpc8,
            output_format: HdmiOutputFormat::Rgb,
        }
    }

    // Helper: build a 1080i60 interlaced mode
    fn timing_1080i() -> TimingInputs {
        // CEA-861 1080i60: 1920x1080i@60Hz
        TimingInputs {
            hdisplay: 1920,
            htotal: 2200,
            hsync_start: 2008,
            hsync_end: 2052,
            vdisplay: 540,
            vtotal: 562,
            vsync_start: 542,
            vsync_end: 547,
            hsync_pos: true,
            vsync_pos: true,
            interlaced: true,
            pixel_rep: PixelRep::Single,
            output_bpc: OutputBpc::Bpc8,
            output_format: HdmiOutputFormat::Rgb,
        }
    }

    #[test]
    fn set_timings_720p_writes_verta0_and_verta1() {
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        set_timings(&core_bank, &dvp_bank, &timing_720p());

        let writes = core_bank.writes.borrow();
        // Find VERTA0 (0x0f4) and VERTA1 (0x100) writes
        let verta0 = writes.iter().find(|(off, _)| *off == 0x0f4);
        let verta1 = writes.iter().find(|(off, _)| *off == 0x100);
        assert!(verta0.is_some(), "VERTA0 must be written");
        assert!(verta1.is_some(), "VERTA1 must be written");
        // Both should have the same value (verta is the same for both fields)
        assert_eq!(verta0.unwrap().1, verta1.unwrap().1);
    }

    #[test]
    fn set_timings_720p_writes_vertb0_and_vertb1() {
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        set_timings(&core_bank, &dvp_bank, &timing_720p());

        let writes = core_bank.writes.borrow();
        let vertb0 = writes.iter().find(|(off, _)| *off == 0x0f8);
        let vertb1 = writes.iter().find(|(off, _)| *off == 0x104);
        assert!(vertb0.is_some(), "VERTB0 must be written");
        assert!(vertb1.is_some(), "VERTB1 must be written");
    }

    #[test]
    fn set_timings_720p_clock_stop_is_last_dvp_write() {
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        set_timings(&core_bank, &dvp_bank, &timing_720p());

        let dvp_writes = dvp_bank.writes.borrow();
        assert_eq!(dvp_writes.len(), 1, "exactly one DVP write");
        assert_eq!(
            dvp_writes[0],
            (CLOCK_STOP, 0),
            "CLOCK_STOP = 0 is the only DVP write"
        );
    }

    #[test]
    fn set_timings_1080p_writes_correct_horza() {
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        let t = timing_1080p();
        set_timings(&core_bank, &dvp_bank, &t);

        let writes = core_bank.writes.borrow();
        let horza = writes
            .iter()
            .find(|(off, _)| *off == 0x0ec)
            .expect("HORZA must be written");
        // HORZA = VPOS | HPOS | HAP=1920 | HFP=(2008-1920)=88
        let hap = 1920u32;
        let hfp = 88u32;
        let expected = (1 << 15) | (1 << 14) | (hap & 0x3fff) | ((hfp << 16) & 0x1fff_0000);
        assert_eq!(horza.1, expected);
    }

    #[test]
    fn set_timings_yuv422_forces_gcp_zero() {
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        let mut t = timing_1080p();
        t.output_bpc = OutputBpc::Bpc12; // would normally give gcp=6
        t.output_format = HdmiOutputFormat::Yuv422; // forces gcp=0

        set_timings(&core_bank, &dvp_bank, &t);

        let writes = core_bank.writes.borrow();
        // GCP_WORD_1 (0x198): gcp subpacket byte 1 field (bits [15:8]) should be 0
        let gcp_word = writes
            .iter()
            .find(|(off, _)| *off == 0x198)
            .expect("GCP_WORD_1 must be written");
        assert_eq!((gcp_word.1 >> 8) & 0xff, 0, "gcp must be 0 for YUV422");
    }

    /// The whole DEEP_COLOR_CONFIG_1 and GCP_WORD_1 words for every depth, from upstream's
    /// expressions with literals, not from this crate's constants: INIT_PACK_PHASE 2 at bits 10:8
    /// (vc4_hdmi.c:1415), COLOR_DEPTH = gcp at 3:0 (:1416); GCP byte 1 = gcp at 15:8 (:1421), byte
    /// 0 = CLEAR_AVMUTE BIT(4) (:1423); gcp 6/5/0 (:1391-1402), 0 for YCC422 (:1408-1409).
    #[test]
    fn set_timings_deep_color_and_gcp_words_match_upstream() {
        use pigra_regs::hdmi::core::{DEEP_COLOR_CONFIG_1, GCP_WORD_1};
        let cases = [
            (OutputBpc::Bpc8, HdmiOutputFormat::Rgb, 0u32),
            (OutputBpc::Bpc10, HdmiOutputFormat::Rgb, 5),
            (OutputBpc::Bpc12, HdmiOutputFormat::Rgb, 6),
            (OutputBpc::Bpc10, HdmiOutputFormat::Yuv444, 5),
            (OutputBpc::Bpc12, HdmiOutputFormat::Yuv422, 0),
        ];
        for (bpc, fmt, gcp) in cases {
            let core_bank = stateful_zero();
            let dvp_bank = RecordingBank::new();
            let mut t = timing_1080p();
            t.output_bpc = bpc;
            t.output_format = fmt;
            set_timings(&core_bank, &dvp_bank, &t);
            let writes = core_bank.writes.borrow();
            let word = |off: usize| {
                writes
                    .iter()
                    .find(|(o, _)| *o == off)
                    .map(|w| w.1)
                    .expect("register written")
            };
            assert_eq!(word(DEEP_COLOR_CONFIG_1), (2 << 8) | gcp, "{bpc:?} {fmt:?}");
            assert_eq!(word(GCP_WORD_1), (gcp << 8) | (1 << 4), "{bpc:?} {fmt:?}");
        }
    }

    #[test]
    fn set_timings_1080i_interlaced_vertb1_has_extra_line() {
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        let t = timing_1080i();
        set_timings(&core_bank, &dvp_bank, &t);

        let writes = core_bank.writes.borrow();
        let vertb0 = writes
            .iter()
            .find(|(off, _)| *off == 0x0f8)
            .expect("VERTB0");
        let vertb1 = writes
            .iter()
            .find(|(off, _)| *off == 0x104)
            .expect("VERTB1");

        // VERTB0 VBP = vtotal - vsync_end; VERTB1 VBP = vtotal - vsync_end + 1 (interlaced)
        let vbp0 = vertb0.1 & 0x1ff;
        let vbp1 = vertb1.1 & 0x1ff;
        assert_eq!(
            vbp1,
            vbp0 + 1,
            "interlaced VERTB1 VBP must be VERTB0 VBP + 1"
        );
    }

    #[test]
    fn set_timings_gcp_group_write_order_matches_c() {
        // vc4_hdmi.c:1412–1433 order:
        //   DEEP_COLOR_CONFIG_1, GCP_WORD_1, GCP_CONFIG, MISC_CONTROL.
        // Register offsets (`pigra_regs::hdmi::core`):
        //   DEEP_COLOR_CONFIG_1 = 0x170, GCP_WORD_1 = 0x198,
        //   GCP_CONFIG = 0x194, MISC_CONTROL = 0x148.
        use pigra_regs::hdmi::core::{DEEP_COLOR_CONFIG_1, GCP_CONFIG, GCP_WORD_1, MISC_CONTROL};

        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        set_timings(&core_bank, &dvp_bank, &timing_1080p());

        let writes = core_bank.writes.borrow();
        let idx = |off: usize| -> usize {
            writes
                .iter()
                .position(|(o, _)| *o == off)
                .unwrap_or_else(|| panic!("no write to offset 0x{off:x}"))
        };
        let i_dcc = idx(DEEP_COLOR_CONFIG_1);
        let i_gw1 = idx(GCP_WORD_1);
        let i_gcp = idx(GCP_CONFIG);
        let i_msc = idx(MISC_CONTROL);

        assert!(i_dcc < i_gw1, "DEEP_COLOR_CONFIG_1 before GCP_WORD_1");
        assert!(i_gw1 < i_gcp, "GCP_WORD_1 before GCP_CONFIG");
        assert!(
            i_gcp < i_msc,
            "GCP_CONFIG before MISC_CONTROL (matches vc4_hdmi.c:1430–1433)"
        );
    }

    // ── recenter_fifo tests ───────────────────────────────────────────────────

    /// A `wait` that tests the condition at most `n` times.
    fn reads(n: u32) -> impl Fn(&mut dyn FnMut() -> bool) -> bool {
        move |cond| (0..n).any(|_| cond())
    }

    #[test]
    fn recenter_fifo_golden_write_sequence() {
        // FIFO_CTL initial = RECENTER_DONE so drift after masking has RECENTER_DONE set,
        // and the poll succeeds on first read.
        let bank = stateful_with(FIFO_CTL, fifo_ctl::RECENTER_DONE);
        let result = recenter_fifo(&bank, || {}, reads(10));
        assert!(result.is_ok());

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4, "exactly 4 FIFO_CTL writes");
        // drift = RECENTER_DONE (0x4000) & VALID_WRITE_MASK (0xefff) = 0x4000
        let drift = fifo_ctl::RECENTER_DONE & fifo_ctl::VALID_WRITE_MASK;
        assert_eq!(writes[0], (FIFO_CTL, drift & !fifo_ctl::RECENTER));
        assert_eq!(writes[1], (FIFO_CTL, drift | fifo_ctl::RECENTER));
        assert_eq!(writes[2], (FIFO_CTL, drift & !fifo_ctl::RECENTER));
        assert_eq!(writes[3], (FIFO_CTL, drift | fifo_ctl::RECENTER));
    }

    #[test]
    fn recenter_fifo_settles_once_between_pulse_pairs() {
        // vc4_hdmi.c:1465: the usleep_range sits after the first pulse pair
        // (writes 0,1) and before the second (writes 2,3); it runs once.
        let bank = stateful_with(FIFO_CTL, fifo_ctl::RECENTER_DONE);
        let settled_after = core::cell::Cell::new(None);
        let calls = core::cell::Cell::new(0u32);
        let result = recenter_fifo(
            &bank,
            || {
                calls.set(calls.get() + 1);
                settled_after.set(Some(bank.writes.borrow().len()));
            },
            reads(10),
        );
        assert!(result.is_ok());
        assert_eq!(calls.get(), 1, "settle runs exactly once");
        assert_eq!(settled_after.get(), Some(2), "settle between pulse pairs");
        assert_eq!(bank.writes.borrow().len(), 4);
    }

    #[test]
    fn recenter_fifo_success_after_k_iters() {
        // RECENTER_DONE is set in the initial state and VALID_WRITE_MASK keeps bit 14, so every
        // write carries it and the first poll read sees it.
        let bank = stateful_with(FIFO_CTL, fifo_ctl::RECENTER_DONE);
        let result = recenter_fifo(&bank, || {}, reads(100));
        assert!(result.is_ok());
    }

    #[test]
    fn recenter_fifo_timeout() {
        // FIFO_CTL = 0: RECENTER_DONE never rises.
        let bank = stateful_zero();
        let result = recenter_fifo(&bank, || {}, reads(5));
        assert_eq!(result, Err(HdmiError::TimeoutWaitingForRecenter));
    }

    // ── OutputBpc::from_bpc ────────────────────────────────────────

    #[test]
    fn output_bpc_from_bpc_maps_8_10_12() {
        assert_eq!(OutputBpc::from_bpc(8), Ok(OutputBpc::Bpc8));
        assert_eq!(OutputBpc::from_bpc(10), Ok(OutputBpc::Bpc10));
        assert_eq!(OutputBpc::from_bpc(12), Ok(OutputBpc::Bpc12));
    }

    #[test]
    fn output_bpc_from_bpc_rejects_other_depths() {
        // 0 = a connector state the HDMI helper never filled; 6/16 are depths
        // hdmi_compute_format_bpc never picks under max_bpc = 12.
        for bpc in [0u32, 6, 9, 16] {
            assert_eq!(
                OutputBpc::from_bpc(bpc),
                Err(HdmiError::UnsupportedOutputBpc { bpc })
            );
        }
    }

    // ── pixel repetition of DBLCLK modes ────────────────────

    /// `drm_display_mode::flags` bits used below (include/uapi/drm/drm_mode.h:57-69, :77).
    const FLAG_PHSYNC: u32 = 1 << 0;
    const FLAG_NHSYNC: u32 = 1 << 1;
    const FLAG_PVSYNC: u32 = 1 << 2;
    const FLAG_NVSYNC: u32 = 1 << 3;
    const FLAG_INTERLACE: u32 = 1 << 4;
    const FLAG_DBLSCAN: u32 = 1 << 5;
    const FLAG_DBLCLK: u32 = 1 << 12;
    const FLAG_3D_FRAME_PACKING: u32 = 1 << 14;

    /// vc4_hdmi.c:1343 `pixel_rep = (mode->flags & DRM_MODE_FLAG_DBLCLK) ? 2 : 1`:
    /// the DBLCLK bit alone decides, whatever else the mode carries.
    #[test]
    fn pixel_rep_from_mode_flags_follows_dblclk_only() {
        assert_eq!(pigra_regs::hdmi::mode_flags::DBLCLK, FLAG_DBLCLK);
        for flags in [
            0,
            FLAG_PHSYNC | FLAG_PVSYNC,
            FLAG_NHSYNC | FLAG_NVSYNC | FLAG_INTERLACE,
            FLAG_DBLSCAN,
            FLAG_3D_FRAME_PACKING,
            !FLAG_DBLCLK,
        ] {
            assert_eq!(
                PixelRep::from_mode_flags(flags),
                PixelRep::Single,
                "flags {flags:#x}"
            );
        }
        for flags in [
            FLAG_DBLCLK,
            FLAG_NHSYNC | FLAG_NVSYNC | FLAG_DBLCLK,
            FLAG_NHSYNC | FLAG_NVSYNC | FLAG_INTERLACE | FLAG_DBLCLK,
            u32::MAX,
        ] {
            assert_eq!(
                PixelRep::from_mode_flags(flags),
                PixelRep::Double,
                "flags {flags:#x}"
            );
        }
    }

    /// CEA VIC 8, 720(1440)x240@60 (drm_edid.c:855-859): clock 13500, h 720
    /// 739 801 858, v 240 244 247 262, NHSYNC | NVSYNC | DBLCLK. Its crtc_h* equal h*:
    /// drm_mode_set_crtcinfo never scales the horizontal (drm_modes.c:1354-1357).
    fn timing_720x240_vic8() -> TimingInputs {
        let flags = FLAG_NHSYNC | FLAG_NVSYNC | FLAG_DBLCLK;
        TimingInputs {
            hdisplay: 720,
            htotal: 858,
            hsync_start: 739,
            hsync_end: 801,
            vdisplay: 240,
            vtotal: 262,
            vsync_start: 244,
            vsync_end: 247,
            hsync_pos: flags & FLAG_PHSYNC != 0,
            vsync_pos: flags & FLAG_PVSYNC != 0,
            interlaced: flags & FLAG_INTERLACE != 0,
            pixel_rep: PixelRep::from_mode_flags(flags),
            output_bpc: OutputBpc::Bpc8,
            output_format: HdmiOutputFormat::Rgb,
        }
    }

    /// Last value written to `offset` (the core bank starts all-zero, so an
    /// RMW's result is its field value alone).
    fn written(writes: &[(usize, u32)], offset: usize) -> u32 {
        writes
            .iter()
            .rev()
            .find(|(o, _)| *o == offset)
            .map(|(_, v)| *v)
            .unwrap_or_else(|| panic!("no write to offset {offset:#x}"))
    }

    /// The words `vc5_hdmi_set_timings` writes for VIC 8 with pixel_rep = 2, from upstream's
    /// expressions, not from this crate's constants:
    ///   HORZA  :1368-1375  HAP = 720·2 = 1440, HFP = (739−720)·2 = 38, no VPOS/HPOS
    ///   HORZB  :1377-1383  HBP = (858−801)·2 = 114, HSP = (801−739)·2 = 124
    ///   VERTA  :1344-1348  VSP = 247−244 = 3, VFP = 244−240 = 4, VAL = 240
    ///   VERTB0 :1354-1357  VSPO 0, VBP = 262−247 = 15
    ///   VERTB1 :1349-1353  VSPO = htotal >> (2 − 2) = 858, VBP = 15 + 0
    ///   MISC_CONTROL :1430-1433  PIXEL_REP field = pixel_rep − 1 = 1
    #[test]
    fn set_timings_720x240_dblclk_vic8_matches_upstream_words() {
        use pigra_regs::hdmi::core::{
            HORZA, HORZB, MISC_CONTROL, VERTA0, VERTA1, VERTB0, VERTB1, misc_control,
        };
        let t = timing_720x240_vic8();
        assert_eq!(t.pixel_rep, PixelRep::Double);
        let core_bank = stateful_zero();
        let dvp_bank = RecordingBank::new();
        set_timings(&core_bank, &dvp_bank, &t);
        let writes = core_bank.writes.borrow();

        assert_eq!(written(&writes, HORZA), (38 << 16) | 1440, "HORZA");
        assert_eq!(
            written(&writes, HORZA) & 0x3fff,
            1440,
            "HORZA.HAP = hdisplay * 2"
        );
        assert_eq!(written(&writes, HORZB), (114 << 16) | 124, "HORZB");
        assert_eq!(
            written(&writes, VERTA0),
            (3 << 24) | (4 << 16) | 240,
            "VERTA0"
        );
        assert_eq!(
            written(&writes, VERTA1),
            (3 << 24) | (4 << 16) | 240,
            "VERTA1"
        );
        assert_eq!(written(&writes, VERTB0), 15, "VERTB0");
        assert_eq!(written(&writes, VERTB1), (858 << 16) | 15, "VERTB1");
        let misc = written(&writes, MISC_CONTROL);
        assert_eq!(
            (misc & misc_control::PIXEL_REP_MASK) >> misc_control::PIXEL_REP_SHIFT,
            1,
            "MISC_CONTROL.PIXEL_REP = pixel_rep - 1"
        );
    }

    /// pixel_rep enters exactly four words (HORZA, HORZB, VERTB1, MISC_CONTROL): with
    /// `PixelRep::Single` every other write (VERTA0/1, VERTB0, the GCP group, CLOCK_STOP) and the
    /// write order are the same.
    #[test]
    fn pixel_rep_changes_exactly_the_four_upstream_words() {
        use pigra_regs::hdmi::core::{HORZA, HORZB, MISC_CONTROL, VERTB1};
        let fixed = timing_720x240_vic8();
        let single = TimingInputs {
            pixel_rep: PixelRep::Single,
            ..fixed
        };
        let (c2, c1) = (stateful_zero(), stateful_zero());
        let (d2, d1) = (RecordingBank::new(), RecordingBank::new());
        set_timings(&c2, &d2, &fixed);
        set_timings(&c1, &d1, &single);
        let (w2, w1) = (c2.writes.borrow(), c1.writes.borrow());
        assert_eq!(w2.len(), w1.len());
        assert_eq!(*d2.writes.borrow(), *d1.writes.borrow());
        // pixel_rep = 1: HAP 720 / HFP 19, HBP 57 / HSP 62, VSPO 858 >> 1 = 429, field 0.
        let single_words = [
            (HORZA, (19 << 16) | 720),
            (HORZB, (57 << 16) | 62),
            (VERTB1, (429 << 16) | 15),
            (MISC_CONTROL, 0),
        ];
        for (a, b) in w2.iter().zip(w1.iter()) {
            assert_eq!(a.0, b.0, "write order");
            match single_words.iter().find(|(o, _)| *o == a.0) {
                Some((_, want)) => {
                    assert_eq!(b.1, *want, "single-rep word at {:#x}", a.0);
                    assert_ne!(a.1, b.1, "offset {:#x} must depend on pixel_rep", a.0);
                }
                None => assert_eq!(a.1, b.1, "offset {:#x} must not depend on pixel_rep", a.0),
            }
        }
    }

    /// `vc5_hdmi_set_timings` takes the vertical fields from crtc_v* (vc4_hdmi.c:1344-1356), which
    /// the encoder atomic_check rebuilds with CRTC_STEREO_DOUBLE (:1820). For a frame-packed
    /// 1080p24 (drm_modes.c:1395-1400 adds vtotal to vdisplay, vsync_* and vtotal) VERTA0/1.VAL is
    /// 2205; every other word, including the VFP/VSP/VBP fields, equals the 2D mode's.
    #[test]
    fn set_timings_frame_packed_1080p24_only_val_doubles() {
        use pigra_regs::hdmi::core::{VERTA0, VERTA1, verta};
        let t2d = TimingInputs {
            hdisplay: 1920,
            htotal: 2750,
            hsync_start: 2558,
            hsync_end: 2602,
            vdisplay: 1080,
            vtotal: 1125,
            vsync_start: 1084,
            vsync_end: 1089,
            hsync_pos: true,
            vsync_pos: true,
            interlaced: false,
            pixel_rep: PixelRep::Single,
            output_bpc: OutputBpc::Bpc8,
            output_format: HdmiOutputFormat::Rgb,
        };
        let tfp = TimingInputs {
            vdisplay: 2205,
            vsync_start: 2209,
            vsync_end: 2214,
            vtotal: 2250,
            ..t2d
        };
        let (c2d, cfp) = (stateful_zero(), stateful_zero());
        let (d2d, dfp) = (RecordingBank::new(), RecordingBank::new());
        set_timings(&c2d, &d2d, &t2d);
        set_timings(&cfp, &dfp, &tfp);
        let (w2d, wfp) = (c2d.writes.borrow(), cfp.writes.borrow());
        assert_eq!(w2d.len(), wfp.len());
        assert_eq!(*d2d.writes.borrow(), *dfp.writes.borrow());
        let verta_fp =
            (5 << verta::VSP_SHIFT) | (4 << verta::VFP_SHIFT) | (2205 << verta::VAL_SHIFT);
        for (a, b) in w2d.iter().zip(wfp.iter()) {
            assert_eq!(a.0, b.0);
            if a.0 == VERTA0 || a.0 == VERTA1 {
                assert_eq!(b.1, verta_fp);
            } else {
                assert_eq!(a.1, b.1, "offset {:#x} must not change", a.0);
            }
        }
    }

    // ── The odd horizontal-timing fixup ───────────

    const fn h(hdisplay: u16, hsync_start: u16, hsync_end: u16, htotal: u16) -> HTimings {
        HTimings {
            hdisplay,
            hsync_start,
            hsync_end,
            htotal,
        }
    }

    /// VIC 6 720(1440)x480i raw (drm_edid.c:842-846).
    const VIC6_RAW: HTimings = h(720, 739, 801, 858);
    /// VIC 21 720(1440)x576i raw (drm_edid.c:924-928).
    const VIC21_RAW: HTimings = h(720, 732, 795, 864);

    #[test]
    fn odd_h_vic6_raw_is_fixed_to_738_800() {
        // :1793-1794: 739 - 720 = 19 is odd, so 738; :1795-1796, with the new hsync_start:
        // 801 - 738 = 63 is odd, so 800.
        for v in [&BCM2712_HDMI0_VARIANT, &BCM2712_HDMI1_VARIANT] {
            let mut t = VIC6_RAW;
            assert_eq!(encoder_check_odd_h(v, &mut t, INTERLACE | DBLCLK), Ok(()));
            assert_eq!(t, h(720, 738, 800, 858));
        }
    }

    #[test]
    fn odd_h_vic21_raw_is_fixed_to_732_794() {
        // 732 - 720 = 12 even (kept); 795 - 732 = 63 odd, so 794.
        let mut t = VIC21_RAW;
        assert_eq!(
            encoder_check_odd_h(&BCM2712_HDMI1_VARIANT, &mut t, INTERLACE | DBLCLK),
            Ok(())
        );
        assert_eq!(t, h(720, 732, 794, 864));
    }

    #[test]
    fn odd_h_fixup_is_idempotent() {
        // A second atomic_check on the fixed mode changes nothing (both differences are even).
        for raw in [VIC6_RAW, VIC21_RAW] {
            let mut once = raw;
            assert_eq!(
                encoder_check_odd_h(&BCM2712_HDMI0_VARIANT, &mut once, INTERLACE | DBLCLK),
                Ok(())
            );
            let mut twice = once;
            assert_eq!(
                encoder_check_odd_h(&BCM2712_HDMI0_VARIANT, &mut twice, INTERLACE | DBLCLK),
                Ok(())
            );
            assert_eq!(twice, once);
            assert_ne!(once, raw, "the raw mode needed a fixup");
        }
    }

    #[test]
    fn odd_h_interlaced_non_dblclk_odd_hsync_is_err() {
        // Only DBLCLK modes are fixed (:1786-1797); an interlaced mode without
        // it and with an odd hsync_start is refused (:1799-1802).
        let mut t = h(1920, 2009, 2053, 2200);
        assert_eq!(
            encoder_check_odd_h(&BCM2712_HDMI0_VARIANT, &mut t, INTERLACE),
            Err(HdmiError::OddHTimingInterlaced)
        );
        assert_eq!(t, h(1920, 2009, 2053, 2200), "no fixup without DBLCLK");
    }

    #[test]
    fn odd_h_interlaced_odd_hdisplay_is_err() {
        // The fixup moves only the syncs; an odd hdisplay (or htotal) stays odd.
        let mut t = h(721, 739, 801, 858);
        assert_eq!(
            encoder_check_odd_h(&BCM2712_HDMI0_VARIANT, &mut t, INTERLACE | DBLCLK),
            Err(HdmiError::OddHTimingInterlaced)
        );
        let mut t = h(720, 738, 800, 857);
        assert_eq!(
            encoder_check_odd_h(&BCM2712_HDMI1_VARIANT, &mut t, INTERLACE | DBLCLK),
            Err(HdmiError::OddHTimingInterlaced)
        );
    }

    #[test]
    fn odd_h_progressive_odd_is_untouched() {
        // BCM2712: unsupported_odd_h_timings = false (vc4_hdmi.c:3500, :3528),
        // so a progressive mode is never checked, even with DBLCLK and odd
        // values (a 1366-wide panel mode, odd syncs).
        for flags in [0, DBLCLK] {
            let mut t = h(1366, 1437, 1579, 1793);
            assert_eq!(
                encoder_check_odd_h(&BCM2712_HDMI0_VARIANT, &mut t, flags),
                Ok(())
            );
            assert_eq!(t, h(1366, 1437, 1579, 1793));
        }
    }

    #[test]
    fn odd_h_variant_with_unsupported_odd_h_checks_progressive() {
        // The first operand of :1783 (a BCM2711-shaped variant): progressive
        // modes go through the same fixup and check.
        let v = HdmiVariant {
            unsupported_odd_h_timings: true,
            ..BCM2712_HDMI0_VARIANT
        };
        let mut t = h(1366, 1437, 1579, 1793);
        assert_eq!(
            encoder_check_odd_h(&v, &mut t, 0),
            Err(HdmiError::OddHTimingInterlaced)
        );
        let mut t = VIC6_RAW;
        assert_eq!(encoder_check_odd_h(&v, &mut t, DBLCLK), Ok(()));
        assert_eq!(t, h(720, 738, 800, 858));
    }

    // ── set_timings goldens for VIC 5 / VIC 6 ─────────────────────────────────

    /// The last value `set_timings` wrote to `off`.
    fn last_write(bank: &StatefulBank, off: usize) -> u32 {
        bank.writes
            .borrow()
            .iter()
            .rev()
            .find(|w| w.0 == off)
            .unwrap()
            .1
    }

    /// `w` = [HORZA, HORZB, VERTA0 (= VERTA1), VERTB0, VERTB1, MISC_CONTROL.PIXEL_REP].
    fn assert_hdmi_golden(t: &TimingInputs, w: [u32; 6]) {
        let core_bank = stateful_zero();
        set_timings(&core_bank, &RecordingBank::new(), t);
        assert_eq!(last_write(&core_bank, HORZA), w[0], "HORZA");
        assert_eq!(last_write(&core_bank, HORZB), w[1], "HORZB");
        assert_eq!(last_write(&core_bank, VERTA0), w[2], "VERTA0");
        assert_eq!(last_write(&core_bank, VERTA1), w[2], "VERTA1");
        assert_eq!(last_write(&core_bank, VERTB0), w[3], "VERTB0");
        assert_eq!(last_write(&core_bank, VERTB1), w[4], "VERTB1");
        assert_eq!(
            (last_write(&core_bank, MISC_CONTROL)
                & pigra_regs::hdmi::core::misc_control::PIXEL_REP_MASK)
                >> pigra_regs::hdmi::core::misc_control::PIXEL_REP_SHIFT,
            w[5],
            "MISC_CONTROL.PIXEL_REP"
        );
    }

    #[test]
    fn set_timings_golden_vic5_1080i60() {
        // The words the in-tree vc4 driver programs for VIC 5.
        assert_hdmi_golden(
            &timing_1080i(),
            [
                0x0058_c780,
                0x0094_002c,
                0x0502_021c,
                0x0000_000f,
                0x044c_0010,
                0,
            ],
        );
    }

    #[test]
    fn set_timings_golden_vic6_480i_fixed() {
        // VIC 6 with the fixed horizontals and crtc_v* halved; NHSYNC | NVSYNC; DBLCLK gives
        // pixel_rep 2 (vc4_hdmi.c:1343).
        let t = TimingInputs {
            hdisplay: 720,
            htotal: 858,
            hsync_start: 738,
            hsync_end: 800,
            vdisplay: 240,
            vtotal: 262,
            vsync_start: 244,
            vsync_end: 247,
            hsync_pos: false,
            vsync_pos: false,
            interlaced: true,
            pixel_rep: PixelRep::from_mode_flags(INTERLACE | DBLCLK),
            output_bpc: OutputBpc::Bpc8,
            output_format: HdmiOutputFormat::Rgb,
        };
        assert_hdmi_golden(
            &t,
            [
                0x0024_05a0,
                0x0074_007c,
                0x0304_00f0,
                0x0000_000f,
                0x035a_0010,
                1,
            ],
        );
    }
}
