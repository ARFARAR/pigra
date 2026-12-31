// SPDX-License-Identifier: GPL-2.0-only
//! Programs the timing of a mode, progressive or interlaced, for an HDMI
//! encoder on the Pi 5. Mirrors `vc4_crtc_config_pv` (vc4_crtc.c:360-504).
//!
//! What upstream does only for a DSI or VEC encoder (:420-430, :448, :461,
//! :472-473) is not mirrored. What it does only from `VC4_GEN_5` or
//! `VC4_GEN_6_C` on (:475, :480) is done always.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::pv::{
    BCM2712_PV_PIXELS_PER_CLOCK, BCM2712_PV_PIXELS_PER_CLOCK_INT, PV_CONTROL, PV_HORZA, PV_HORZB,
    PV_MUX_CFG, PV_PIPE_INIT_CTRL, PV_V_CONTROL, PV_VERTA, PV_VERTA_EVEN, PV_VERTB, PV_VERTB_EVEN,
    PV_VSYNCD_EVEN, control, horza, horzb, mux_cfg, pipe_init_ctrl, v_control, verta, vertb,
};

use super::error::PvError;
use super::fifo::PvFormat;

/// Pixels per clock of the pixelvalve. This depends on the pixelvalve and on
/// interlace (vc4_crtc.c:379-381), not on the pixel rate: those of BCM2712 run
/// every progressive mode at 1, 4K at 60 Hz too, and every interlaced one at 2
/// (:1339-1340, :1353-1354).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum PvPpc {
    One = 1,
    Two = 2,
}

/// `pixels_per_clock` of both BCM2712 pixelvalves (vc4_crtc.c:1339, :1353).
pub const BCM2712_PV_PPC: PvPpc = PvPpc::One;
/// `pixels_per_clock_int` of both BCM2712 pixelvalves (vc4_crtc.c:1340, :1354).
pub const BCM2712_PV_PPC_INT: PvPpc = PvPpc::Two;
// The same values as in pigra-regs.
const _: () = assert!(BCM2712_PV_PPC as u32 == BCM2712_PV_PIXELS_PER_CLOCK);
const _: () = assert!(BCM2712_PV_PPC_INT as u32 == BCM2712_PV_PIXELS_PER_CLOCK_INT);

/// The clock select field, upstream's `vc4_encoder->clock_select`.
///
/// Its value is the index of the encoder in `pv_data->encoder_types`
/// (vc4_crtc.c:1390-1392). The `PV_CONTROL_CLK_SELECT_*` names (vc4_regs.h:163-165)
/// fit the table of BCM2835. On BCM2712 the HDMI encoder is the first and only
/// one of each pixelvalve (:1341-1343, :1355-1357), so the value is 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum ClockSelect {
    /// `PV_CONTROL_CLK_SELECT_DSI`, and the value for HDMI on BCM2712.
    Dsi = 0,
    /// `PV_CONTROL_CLK_SELECT_DPI_SMI_HDMI`, not used on BCM2712.
    DpiSmiHdmi = 1,
}

/// What `config_pv` needs of the adjusted mode and of `pv_data`.
///
/// The horizontal values are the plain ones (`mode->htotal`, vc4_crtc.c:402-412)
/// and the vertical ones those for the CRTC (`mode->crtc_vtotal`, :383-385), which
/// for an interlaced mode are the ones of a field (drm_modes.c:1364-1371).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvMode {
    pub hdisplay: u16,
    pub htotal: u16,
    pub hsync_start: u16,
    pub hsync_end: u16,
    pub vdisplay: u16,
    pub vtotal: u16,
    pub vsync_start: u16,
    pub vsync_end: u16,
    /// `DRM_MODE_FLAG_INTERLACE` is set (vc4_crtc.c:370).
    pub interlace: bool,
    /// 1, or 2 if each pixel is sent twice.
    pub pixel_rep: u8,
    /// `pv_data->pixels_per_clock`, for progressive modes.
    pub ppc: PvPpc,
    /// `pv_data->pixels_per_clock_int`, for interlaced modes.
    pub ppc_int: PvPpc,
}

/// The inputs of `config_pv`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvTimingInputs {
    pub mode: PvMode,
    pub format: PvFormat,
    pub clock_select: ClockSelect,
    /// `pv_data->fifo_depth` in bytes, 64 on BCM2712.
    pub fifo_depth: u32,
}

/// `later - earlier`, or an error if that is negative.
fn span(later: u16, earlier: u16) -> Result<u16, PvError> {
    later.checked_sub(earlier).ok_or(PvError::TimingInvalid)
}

pub fn config_pv<H: MmioBank>(bank: &H, inputs: &PvTimingInputs) -> Result<(), PvError> {
    // The field holds pixel_rep - 1. Upstream computes 1 or 2 itself (:373).
    let pixel_rep: u32 = match inputs.mode.pixel_rep {
        1 | 2 => inputs.mode.pixel_rep as u32,
        other => return Err(PvError::PixelRepInvalid { pixel_rep: other }),
    };
    let m = &inputs.mode;
    // vc4_crtc.c:379-381
    let ppc = if m.interlace { m.ppc_int } else { m.ppc } as u32;

    // vc4_crtc.c:383-385 and :403-411. A negative value is an error before the
    // first write, where upstream wraps (deviation DEV-87).
    let mut vert_bp = u32::from(span(m.vtotal, m.vsync_end)?);
    let vert_sync = u32::from(span(m.vsync_end, m.vsync_start)?);
    let vert_fp = u32::from(span(m.vsync_start, m.vdisplay)?);
    let h_bp = u32::from(span(m.htotal, m.hsync_end)?);
    let h_sync = u32::from(span(m.hsync_end, m.hsync_start)?);
    let h_fp = u32::from(span(m.hsync_start, m.hdisplay)?);

    // vc4_crtc.c:400
    super::reset::pixelvalve_reset(bank);

    // vc4_crtc.c:402-406. The products fit: 16 bits times at most 2.
    let hbp = h_bp * pixel_rep / ppc;
    let hsync = h_sync * pixel_rep / ppc;
    bank.write32(
        PV_HORZA,
        ((hbp << horza::HBP_SHIFT) & horza::HBP_MASK)
            | ((hsync << horza::HSYNC_SHIFT) & horza::HSYNC_MASK),
    );

    // vc4_crtc.c:408-412
    let hfp = h_fp * pixel_rep / ppc;
    let hactive = m.hdisplay as u32 * pixel_rep / ppc;
    bank.write32(
        PV_HORZB,
        ((hfp << horzb::HFP_SHIFT) & horzb::HFP_MASK)
            | ((hactive << horzb::HACTIVE_SHIFT) & horzb::HACTIVE_MASK),
    );

    // vc4_crtc.c:446-447, :459-460
    let odd_timing = if ppc == 1 { v_control::ODD_TIMING } else { 0 };
    if m.interlace {
        // vc4_crtc.c:414-455, with `odd_field_first` false as always for HDMI.
        let field_delay = u32::from(m.htotal) * pixel_rep / (2 * ppc); // :416
        let vert_bp_even = vert_bp; // :417
        let vert_fp_even = vert_fp; // :418
        // :432. The odd field has one more line in the back porch. Upstream's
        // u16 would wrap at 0xffff; here the mask drops bit 16, with the same
        // result.
        vert_bp += 1;
        // vc4_crtc.c:434-436
        bank.write32(
            PV_VERTA_EVEN,
            ((vert_bp_even << verta::VBP_SHIFT) & verta::VBP_MASK)
                | ((vert_sync << verta::VSYNC_SHIFT) & verta::VSYNC_MASK),
        );
        // vc4_crtc.c:437-439
        bank.write32(
            PV_VERTB_EVEN,
            ((vert_fp_even << vertb::VFP_SHIFT) & vertb::VFP_MASK)
                | ((m.vdisplay as u32) << vertb::VACTIVE_SHIFT & vertb::VACTIVE_MASK),
        );
        // vc4_crtc.c:444-453
        bank.write32(
            PV_V_CONTROL,
            v_control::CONTINUOUS
                | odd_timing
                | v_control::INTERLACE
                | ((field_delay << v_control::ODD_DELAY_SHIFT) & v_control::ODD_DELAY_MASK),
        );
        // vc4_crtc.c:454-455
        bank.write32(PV_VSYNCD_EVEN, 0);
    } else {
        // vc4_crtc.c:457-461
        bank.write32(PV_V_CONTROL, v_control::CONTINUOUS | odd_timing);

        // vc4_crtc.c:462
        bank.write32(PV_VSYNCD_EVEN, 0);
    }

    // vc4_crtc.c:465-470
    bank.write32(
        PV_VERTA,
        ((vert_bp << verta::VBP_SHIFT) & verta::VBP_MASK)
            | ((vert_sync << verta::VSYNC_SHIFT) & verta::VSYNC_MASK),
    );
    bank.write32(
        PV_VERTB,
        ((vert_fp << vertb::VFP_SHIFT) & vertb::VFP_MASK)
            | ((m.vdisplay as u32) << vertb::VACTIVE_SHIFT & vertb::VACTIVE_MASK),
    );

    // vc4_crtc.c:475-478
    bank.write32(
        PV_MUX_CFG,
        (mux_cfg::RGB_PIXEL_MUX_MODE_NO_SWAP << mux_cfg::RGB_PIXEL_MUX_MODE_SHIFT)
            & mux_cfg::RGB_PIXEL_MUX_MODE_MASK,
    );

    // vc4_crtc.c:480-484
    bank.write32(
        PV_PIPE_INIT_CTRL,
        ((pipe_init_ctrl::PV_INIT_WIDTH_DEFAULT << pipe_init_ctrl::PV_INIT_WIDTH_SHIFT)
            & pipe_init_ctrl::PV_INIT_WIDTH_MASK)
            | ((pipe_init_ctrl::PV_INIT_IDLE_DEFAULT << pipe_init_ctrl::PV_INIT_IDLE_SHIFT)
                & pipe_init_ctrl::PV_INIT_IDLE_MASK)
            | pipe_init_ctrl::PV_INIT_EN,
    );

    // vc4_crtc.c:486-494. This is a plain write, so bits 24 to 26, which the
    // firmware leaves at 7, become 0. Two of them are the high field of the FIFO
    // level: if they are kept, the level is 3 * 64 + 46 and not 46. EN comes
    // later, from `runtime::enable_output`.
    let format_bits = ((inputs.format as u32) << control::FORMAT_SHIFT) & control::FORMAT_MASK;
    let pixel_rep_bits = ((pixel_rep - 1) << control::PIXEL_REP_SHIFT) & control::PIXEL_REP_MASK;
    let clk_select_bits =
        ((inputs.clock_select as u32) << control::CLK_SELECT_SHIFT) & control::CLK_SELECT_MASK;
    bank.write32(
        PV_CONTROL,
        control::FIFO_CLR
            | super::fifo::fifo_full_level_bits(inputs.format, inputs.fifo_depth)
            | format_bits
            | pixel_rep_bits
            | control::CLR_AT_START
            | control::TRIGGER_UNDERFLOW
            | control::WAIT_HSTART
            | clk_select_bits,
    );

    Ok(())
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::pv::{
        PV_CONTROL, PV_HORZA, PV_HORZB, PV_MUX_CFG, PV_PIPE_INIT_CTRL, PV_V_CONTROL, PV_VERTA,
        PV_VERTA_EVEN, PV_VERTB, PV_VERTB_EVEN, PV_VSYNCD_EVEN, control, horza, horzb, mux_cfg,
        pipe_init_ctrl, v_control, verta, vertb,
    };
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use crate::error::PvError;
    use crate::fifo::PvFormat;
    use crate::timing::{
        BCM2712_PV_PPC, BCM2712_PV_PPC_INT, ClockSelect, PvMode, PvPpc, PvTimingInputs, config_pv,
    };

    // ── Modes ─────────────────────────────────────────────────────────────────

    /// 1280x720 at 60 Hz.
    const MODE_720P60: PvMode = PvMode {
        hdisplay: 1280,
        htotal: 1650,
        hsync_start: 1390,
        hsync_end: 1430,
        vdisplay: 720,
        vtotal: 750,
        vsync_start: 725,
        vsync_end: 730,
        interlace: false,
        pixel_rep: 1,
        ppc: PvPpc::One,
        ppc_int: PvPpc::Two,
    };

    /// 1920x1080 at 60 Hz.
    const MODE_1080P60: PvMode = PvMode {
        hdisplay: 1920,
        htotal: 2200,
        hsync_start: 2008,
        hsync_end: 2052,
        vdisplay: 1080,
        vtotal: 1125,
        vsync_start: 1084,
        vsync_end: 1089,
        interlace: false,
        pixel_rep: 1,
        ppc: PvPpc::One,
        ppc_int: PvPpc::Two,
    };

    /// 3840x2160 at 30 Hz.
    const MODE_4KP30: PvMode = PvMode {
        hdisplay: 3840,
        htotal: 4400,
        hsync_start: 4016,
        hsync_end: 4104,
        vdisplay: 2160,
        vtotal: 2250,
        vsync_start: 2168,
        vsync_end: 2178,
        interlace: false,
        pixel_rep: 1,
        ppc: PvPpc::One,
        ppc_int: PvPpc::Two,
    };

    /// 3840x2160 at 60 Hz with 2 pixels per clock, as on BCM2711; BCM2712 uses 1.
    const MODE_4KP60: PvMode = PvMode {
        hdisplay: 3840,
        htotal: 4400,
        hsync_start: 4016,
        hsync_end: 4104,
        vdisplay: 2160,
        vtotal: 2250,
        vsync_start: 2168,
        vsync_end: 2178,
        interlace: false,
        pixel_rep: 1,
        ppc: PvPpc::Two,
        ppc_int: PvPpc::Two,
    };

    fn inputs_for(mode: PvMode) -> PvTimingInputs {
        PvTimingInputs {
            mode,
            format: PvFormat::Format24,
            clock_select: ClockSelect::Dsi,
            fifo_depth: 64,
        }
    }

    // ── Expected register values ──────────────────────────────────────────────

    fn expected_horza(m: &PvMode, pixel_rep: u32, ppc: u32) -> u32 {
        let hbp = (m.htotal as u32 - m.hsync_end as u32) * pixel_rep / ppc;
        let hsync = (m.hsync_end as u32 - m.hsync_start as u32) * pixel_rep / ppc;
        ((hbp << horza::HBP_SHIFT) & horza::HBP_MASK)
            | ((hsync << horza::HSYNC_SHIFT) & horza::HSYNC_MASK)
    }

    fn expected_horzb(m: &PvMode, pixel_rep: u32, ppc: u32) -> u32 {
        let hfp = (m.hsync_start as u32 - m.hdisplay as u32) * pixel_rep / ppc;
        let hactive = m.hdisplay as u32 * pixel_rep / ppc;
        ((hfp << horzb::HFP_SHIFT) & horzb::HFP_MASK)
            | ((hactive << horzb::HACTIVE_SHIFT) & horzb::HACTIVE_MASK)
    }

    fn expected_v_control(ppc: u32) -> u32 {
        let odd_timing = if ppc == 1 { v_control::ODD_TIMING } else { 0 };
        v_control::CONTINUOUS | odd_timing
    }

    fn expected_verta(m: &PvMode) -> u32 {
        let vert_bp = (m.vtotal - m.vsync_end) as u32;
        let vert_sync = (m.vsync_end - m.vsync_start) as u32;
        ((vert_bp << verta::VBP_SHIFT) & verta::VBP_MASK)
            | ((vert_sync << verta::VSYNC_SHIFT) & verta::VSYNC_MASK)
    }

    fn expected_vertb(m: &PvMode) -> u32 {
        let vert_fp = (m.vsync_start - m.vdisplay) as u32;
        ((vert_fp << vertb::VFP_SHIFT) & vertb::VFP_MASK)
            | ((m.vdisplay as u32) << vertb::VACTIVE_SHIFT & vertb::VACTIVE_MASK)
    }

    fn expected_mux_cfg() -> u32 {
        (mux_cfg::RGB_PIXEL_MUX_MODE_NO_SWAP << mux_cfg::RGB_PIXEL_MUX_MODE_SHIFT)
            & mux_cfg::RGB_PIXEL_MUX_MODE_MASK
    }

    fn expected_pipe_init_ctrl() -> u32 {
        ((pipe_init_ctrl::PV_INIT_WIDTH_DEFAULT << pipe_init_ctrl::PV_INIT_WIDTH_SHIFT)
            & pipe_init_ctrl::PV_INIT_WIDTH_MASK)
            | ((pipe_init_ctrl::PV_INIT_IDLE_DEFAULT << pipe_init_ctrl::PV_INIT_IDLE_SHIFT)
                & pipe_init_ctrl::PV_INIT_IDLE_MASK)
            | pipe_init_ctrl::PV_INIT_EN
    }

    /// `PV_CONTROL` for HDMI on the Pi 5, the same for every mode: FIFO_CLR,
    /// level 46 at bit 15, and CLR_AT_START, TRIGGER_UNDERFLOW and WAIT_HSTART at
    /// bits 14 to 12. A running pixelvalve under vc4 reads as 0x0017_7001, with
    /// EN set and FIFO_CLR cleared by the hardware.
    const EXPECTED_PV_CONTROL_PI5_HDMI: u32 = 0x0017_7002;

    fn expected_control(inputs: &PvTimingInputs) -> u32 {
        let pixel_rep = inputs.mode.pixel_rep as u32;
        let format_bits = ((inputs.format as u32) << control::FORMAT_SHIFT) & control::FORMAT_MASK;
        let pixel_rep_bits =
            ((pixel_rep - 1) << control::PIXEL_REP_SHIFT) & control::PIXEL_REP_MASK;
        let clk_select_bits =
            ((inputs.clock_select as u32) << control::CLK_SELECT_SHIFT) & control::CLK_SELECT_MASK;
        control::FIFO_CLR
            | crate::fifo::fifo_full_level_bits(inputs.format, inputs.fifo_depth)
            | format_bits
            | pixel_rep_bits
            | control::CLR_AT_START
            | control::TRIGGER_UNDERFLOW
            | control::WAIT_HSTART
            | clk_select_bits
    }

    // ── The writes of progressive modes ───────────────────────────────────────
    //
    // The first two are from pixelvalve_reset. RecordingBank reads as 0.

    fn assert_golden(writes: &[(usize, u32)], inputs: &PvTimingInputs) {
        let m = &inputs.mode;
        let pixel_rep = inputs.mode.pixel_rep as u32;
        let ppc = inputs.mode.ppc as u32;

        assert_eq!(writes[0], (PV_CONTROL, 0), "reset: clear EN");
        assert_eq!(
            writes[1],
            (PV_CONTROL, control::FIFO_CLR),
            "reset: set FIFO_CLR"
        );
        assert_eq!(
            writes[2],
            (PV_HORZA, expected_horza(m, pixel_rep, ppc)),
            "PV_HORZA"
        );
        assert_eq!(
            writes[3],
            (PV_HORZB, expected_horzb(m, pixel_rep, ppc)),
            "PV_HORZB"
        );
        assert_eq!(
            writes[4],
            (PV_V_CONTROL, expected_v_control(ppc)),
            "PV_V_CONTROL"
        );
        assert_eq!(writes[5], (PV_VSYNCD_EVEN, 0), "PV_VSYNCD_EVEN");
        assert_eq!(writes[6], (PV_VERTA, expected_verta(m)), "PV_VERTA");
        assert_eq!(writes[7], (PV_VERTB, expected_vertb(m)), "PV_VERTB");
        assert_eq!(writes[8], (PV_MUX_CFG, expected_mux_cfg()), "PV_MUX_CFG");
        assert_eq!(
            writes[9],
            (PV_PIPE_INIT_CTRL, expected_pipe_init_ctrl()),
            "PV_PIPE_INIT_CTRL"
        );
        assert_eq!(
            writes[10],
            (PV_CONTROL, expected_control(inputs)),
            "PV_CONTROL final"
        );
    }

    #[test]
    fn golden_720p60() {
        let inputs = inputs_for(MODE_720P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 11, "expected 11 writes (2 reset + 9 timing)");
        assert_golden(&writes, &inputs);
    }

    #[test]
    fn golden_1080p60() {
        let inputs = inputs_for(MODE_1080P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 11);
        assert_golden(&writes, &inputs);
    }

    #[test]
    fn golden_4kp30_ppc1() {
        let inputs = inputs_for(MODE_4KP30);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 11);
        assert_golden(&writes, &inputs);
    }

    #[test]
    fn golden_4kp60_ppc2() {
        let inputs = inputs_for(MODE_4KP60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 11);
        assert_golden(&writes, &inputs);
    }

    // ── PV_CONTROL ────────────────────────────────────────────────────────────

    #[test]
    fn control_word_equals_measured_in_tree_value() {
        // Compares with a number, not with the same formula as in config_pv.
        let inputs = inputs_for(MODE_1080P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let ctl = bank.writes.borrow().last().unwrap().1;
        assert_eq!(
            ctl, EXPECTED_PV_CONTROL_PI5_HDMI,
            "PV_CONTROL must be the plain upstream word (vc4_crtc.c:486-494)"
        );
        assert_eq!(
            ctl & control::EN,
            0,
            "EN is set by pv::enable, not config_pv"
        );
    }

    #[test]
    fn control_word_sets_trigger_underflow_and_wait_hstart() {
        let inputs = inputs_for(MODE_1080P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let ctl = bank.writes.borrow().last().unwrap().1;
        assert_ne!(ctl & control::TRIGGER_UNDERFLOW, 0, "vc4_crtc.c:491");
        assert_ne!(ctl & control::WAIT_HSTART, 0, "vc4_crtc.c:492");
        assert_ne!(ctl & control::CLR_AT_START, 0, "vc4_crtc.c:490");
    }

    #[test]
    fn control_word_carries_computed_fifo_level_high() {
        // The high field is computed, not kept from the firmware, which leaves 3.
        let inputs = inputs_for(MODE_1080P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let ctl = bank.writes.borrow().last().unwrap().1;
        assert_eq!(
            (ctl & control::FIFO_LEVEL_HIGH_MASK) >> control::FIFO_LEVEL_HIGH_SHIFT,
            0,
            "level 46 >> 6 == 0 (vc4_crtc.c:316-317)"
        );
        assert_eq!(
            (ctl & control::FIFO_LEVEL_MASK) >> control::FIFO_LEVEL_SHIFT,
            46,
            "level 46 & 0x3f (vc4_crtc.c:319-320)"
        );
    }

    #[test]
    fn control_word_ignores_firmware_boot_state() {
        // A pixelvalve without a driver reads as 0x0717_4000; here EN is set as
        // well. The last write is not a read-modify-write and keeps none of it.
        const FIRMWARE_PV_CONTROL: u32 = 0x0717_4001;
        let mut state = HashMap::new();
        state.insert(PV_CONTROL, FIRMWARE_PV_CONTROL);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        config_pv(&bank, &inputs_for(MODE_1080P60)).unwrap();
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.last().unwrap(),
            &(PV_CONTROL, EXPECTED_PV_CONTROL_PI5_HDMI),
            "firmware bits [26:24] must not survive config_pv"
        );
        // The two writes of the reset are read-modify-writes
        // (vc4_crtc.c:354-355) and keep the bits.
        assert_eq!(writes[0], (PV_CONTROL, FIRMWARE_PV_CONTROL & !control::EN));
        assert_eq!(
            writes[1],
            (
                PV_CONTROL,
                (FIRMWARE_PV_CONTROL & !control::EN) | control::FIFO_CLR
            )
        );
    }

    #[test]
    fn clock_select_slot0_writes_zero_field() {
        let inputs = inputs_for(MODE_1080P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let ctl = bank.writes.borrow().last().unwrap().1;
        assert_eq!(
            (ctl & control::CLK_SELECT_MASK) >> control::CLK_SELECT_SHIFT,
            0,
            "BCM2712 HDMI is encoder_types[0] ⇒ clock_select = 0"
        );
    }

    #[test]
    fn clock_select_slot1_writes_one_field() {
        let mut inputs = inputs_for(MODE_1080P60);
        inputs.clock_select = ClockSelect::DpiSmiHdmi;
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let ctl = bank.writes.borrow().last().unwrap().1;
        assert_eq!(
            (ctl & control::CLK_SELECT_MASK) >> control::CLK_SELECT_SHIFT,
            1
        );
    }

    // ── ODD_TIMING is set at 1 pixel per clock only ───────────────────────────

    #[test]
    fn ppc2_v_control_no_odd_timing() {
        let inputs = inputs_for(MODE_4KP60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        let v_ctl_val = writes[4].1;
        assert_eq!(
            v_ctl_val & v_control::ODD_TIMING,
            0,
            "ppc=2: ODD_TIMING must be clear"
        );
        assert_ne!(
            v_ctl_val & v_control::CONTINUOUS,
            0,
            "CONTINUOUS must be set"
        );
    }

    #[test]
    fn ppc1_v_control_has_odd_timing() {
        let inputs = inputs_for(MODE_720P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        let v_ctl_val = writes[4].1;
        assert_ne!(
            v_ctl_val & v_control::ODD_TIMING,
            0,
            "ppc=1: ODD_TIMING must be set"
        );
    }

    // ── Order of the writes ───────────────────────────────────────────────────

    #[test]
    fn write_order_horza_first_after_reset_control_last() {
        let inputs = inputs_for(MODE_1080P60);
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        // Writes 0 and 1 are the reset.
        assert_eq!(
            writes[2].0, PV_HORZA,
            "first post-reset write must be PV_HORZA"
        );
        assert_eq!(
            writes.last().unwrap().0,
            PV_CONTROL,
            "last write must be PV_CONTROL"
        );
    }

    // ── Invalid pixel_rep ─────────────────────────────────────────────────────

    #[test]
    fn pixel_rep_zero_returns_invalid() {
        let mut inputs = inputs_for(MODE_720P60);
        inputs.mode.pixel_rep = 0;
        let bank = RecordingBank::new();
        let result = config_pv(&bank, &inputs);
        assert_eq!(result, Err(PvError::PixelRepInvalid { pixel_rep: 0 }));
        assert!(bank.writes.borrow().is_empty());
    }

    #[test]
    fn pixel_rep_three_returns_invalid() {
        let mut inputs = inputs_for(MODE_720P60);
        inputs.mode.pixel_rep = 3;
        let bank = RecordingBank::new();
        let result = config_pv(&bank, &inputs);
        assert_eq!(result, Err(PvError::PixelRepInvalid { pixel_rep: 3 }));
        assert!(bank.writes.borrow().is_empty());
    }

    // ── Timings in the wrong order ────────────────────────────────────────────

    #[test]
    fn negative_span_returns_timing_invalid_with_no_writes() {
        // One case for each subtraction in vc4_crtc.c:383-385 and :403-411, with
        // a result of -1.
        type Edit = fn(&mut PvMode);
        let cases: [(&str, Edit); 6] = [
            ("vtotal < vsync_end", |m| m.vtotal = m.vsync_end - 1),
            ("vsync_end < vsync_start", |m| {
                m.vsync_end = m.vsync_start - 1
            }),
            ("vsync_start < vdisplay", |m| m.vsync_start = m.vdisplay - 1),
            ("htotal < hsync_end", |m| m.htotal = m.hsync_end - 1),
            ("hsync_end < hsync_start", |m| {
                m.hsync_end = m.hsync_start - 1
            }),
            ("hsync_start < hdisplay", |m| m.hsync_start = m.hdisplay - 1),
        ];
        for (name, edit) in cases {
            let mut inputs = inputs_for(MODE_1080P60);
            edit(&mut inputs.mode);
            let bank = RecordingBank::new();
            assert_eq!(
                config_pv(&bank, &inputs),
                Err(PvError::TimingInvalid),
                "{name}"
            );
            // Not even the reset has run: the pixelvalve keeps its last mode.
            assert!(bank.writes.borrow().is_empty(), "{name}: wrote");
        }
    }

    #[test]
    fn zero_spans_are_accepted() {
        // A porch or sync of 0 is valid.
        let mut inputs = inputs_for(MODE_1080P60);
        inputs.mode.vsync_start = inputs.mode.vdisplay;
        inputs.mode.hsync_end = inputs.mode.hsync_start;
        let bank = RecordingBank::new();
        assert_eq!(config_pv(&bank, &inputs), Ok(()));
    }

    // ── The PIXEL_REP field holds pixel_rep - 1 ───────────────────────────────

    #[test]
    fn pixel_rep_two_encodes_as_one_in_field() {
        let mut inputs = inputs_for(MODE_720P60);
        inputs.mode.pixel_rep = 2;
        let bank = RecordingBank::new();
        config_pv(&bank, &inputs).unwrap();
        let writes = bank.writes.borrow();
        let ctl = writes.last().unwrap().1;
        let field_val = (ctl & control::PIXEL_REP_MASK) >> control::PIXEL_REP_SHIFT;
        assert_eq!(field_val, 1, "pixel_rep=2 must encode as field value 1");
    }

    // ── Frame-packed stereo ───────────────────────────────────────────────────

    /// 1920x1080 at 24 Hz, CEA-861 VIC 32.
    const MODE_1080P24: PvMode = PvMode {
        hdisplay: 1920,
        htotal: 2750,
        hsync_start: 2558,
        hsync_end: 2602,
        vdisplay: 1080,
        vtotal: 1125,
        vsync_start: 1084,
        vsync_end: 1089,
        interlace: false,
        pixel_rep: 1,
        ppc: PvPpc::One,
        ppc_int: PvPpc::Two,
    };

    /// What `drm_mode_set_crtcinfo` does to the vertical timings of a
    /// frame-packed mode (drm_modes.c:1395-1400). Upstream calls it in the
    /// encoder's atomic_check (vc4_hdmi.c:1820).
    fn frame_packing_double(m: PvMode) -> PvMode {
        PvMode {
            vdisplay: m.vdisplay + m.vtotal,
            vsync_start: m.vsync_start + m.vtotal,
            vsync_end: m.vsync_end + m.vtotal,
            vtotal: m.vtotal + m.vtotal,
            ..m
        }
    }

    /// Only the number of active lines changes, from 1080 to 1080 + 1125: both
    /// pictures and the gap between them. The porches and sync stay the same.
    #[test]
    fn frame_packed_1080p24_only_vactive_doubles() {
        let fp = frame_packing_double(MODE_1080P24);
        assert_eq!(
            (fp.vdisplay, fp.vsync_start, fp.vsync_end, fp.vtotal),
            (2205, 2209, 2214, 2250)
        );

        let bank_2d = RecordingBank::new();
        config_pv(&bank_2d, &inputs_for(MODE_1080P24)).unwrap();
        let bank_fp = RecordingBank::new();
        config_pv(&bank_fp, &inputs_for(fp)).unwrap();
        let (w2d, wfp) = (bank_2d.writes.borrow(), bank_fp.writes.borrow());
        assert_eq!(wfp.len(), w2d.len());
        assert_golden(&wfp, &inputs_for(fp));
        for (a, b) in w2d.iter().zip(wfp.iter()) {
            if a.0 == PV_VERTB {
                assert_eq!(
                    b.1,
                    (4 << vertb::VFP_SHIFT) | (2205 << vertb::VACTIVE_SHIFT)
                );
            } else {
                assert_eq!(a, b, "only PV_VERTB may differ");
            }
        }
    }

    // ── The writes of interlaced modes ────────────────────────────────────────
    //
    // The expected values are computed by hand from upstream's expressions and
    // are what the registers hold under vc4.

    /// An interlaced mode as the caller passes it: horizontal timings after the
    /// fixup of odd values (vc4_hdmi.c:1786-1797), vertical ones halved
    /// (drm_modes.c:1364-1371).
    const fn interlaced(h: [u16; 4], crtc_v: [u16; 4]) -> PvMode {
        PvMode {
            hdisplay: h[0],
            hsync_start: h[1],
            hsync_end: h[2],
            htotal: h[3],
            vdisplay: crtc_v[0],
            vsync_start: crtc_v[1],
            vsync_end: crtc_v[2],
            vtotal: crtc_v[3],
            interlace: true,
            pixel_rep: 1,
            ppc: BCM2712_PV_PPC,
            ppc_int: BCM2712_PV_PPC_INT,
        }
    }

    /// VIC 5, 1920x1080i at 60 Hz (drm_edid.c:836-840).
    const MODE_VIC5: PvMode = interlaced([1920, 2008, 2052, 2200], [540, 542, 547, 562]);
    /// VIC 20, 1920x1080i at 50 Hz (drm_edid.c:918-922).
    const MODE_VIC20: PvMode = interlaced([1920, 2448, 2492, 2640], [540, 542, 547, 562]);
    /// VIC 6, 720(1440)x480i (drm_edid.c:842-846). The fixup makes the hsync
    /// start 738 from 739 and the end 800 from 801.
    const MODE_VIC6_FIXED: PvMode = interlaced([720, 738, 800, 858], [240, 244, 247, 262]);
    /// VIC 21, 720(1440)x576i (drm_edid.c:924-928). The fixup makes the hsync end
    /// 794 from 795.
    const MODE_VIC21_FIXED: PvMode = interlaced([720, 732, 794, 864], [288, 290, 293, 312]);

    /// Compares all 13 writes, in upstream's order. `w` has the values that
    /// depend on the mode: HORZA, HORZB, VERTA_EVEN, VERTB_EVEN, V_CONTROL, VERTA
    /// and VERTB.
    fn assert_interlace_golden(mode: PvMode, w: [u32; 7]) {
        let bank = RecordingBank::new();
        assert_eq!(config_pv(&bank, &inputs_for(mode)), Ok(()));
        let expected = [
            (PV_CONTROL, 0x0000_0000),
            (PV_CONTROL, 0x0000_0002),
            (PV_HORZA, w[0]),
            (PV_HORZB, w[1]),
            (PV_VERTA_EVEN, w[2]),
            (PV_VERTB_EVEN, w[3]),
            (PV_V_CONTROL, w[4]),
            (PV_VSYNCD_EVEN, 0x0000_0000),
            (PV_VERTA, w[5]),
            (PV_VERTB, w[6]),
            (PV_MUX_CFG, 0x0000_0020),
            (PV_PIPE_INIT_CTRL, 0x0000_0111),
            (PV_CONTROL, 0x0017_7002),
        ];
        assert_eq!(bank.writes.borrow().as_slice(), &expected);
    }

    #[test]
    fn golden_1080i60_vic5() {
        assert_interlace_golden(
            MODE_VIC5,
            [
                0x004a_0016,
                0x002c_03c0,
                0x000f_0005,
                0x0002_021c,
                0x0000_8992,
                0x0010_0005,
                0x0002_021c,
            ],
        );
    }

    #[test]
    fn golden_1080i50_vic20() {
        assert_interlace_golden(
            MODE_VIC20,
            [
                0x004a_0016,
                0x0108_03c0,
                0x000f_0005,
                0x0002_021c,
                0x0000_a512,
                0x0010_0005,
                0x0002_021c,
            ],
        );
    }

    #[test]
    fn golden_480i_vic6_fixed() {
        assert_interlace_golden(
            MODE_VIC6_FIXED,
            [
                0x001d_001f,
                0x0009_0168,
                0x000f_0003,
                0x0004_00f0,
                0x0000_3592,
                0x0010_0003,
                0x0004_00f0,
            ],
        );
    }

    #[test]
    fn golden_576i_vic21_fixed() {
        assert_interlace_golden(
            MODE_VIC21_FIXED,
            [
                0x0023_001f,
                0x0006_0168,
                0x0013_0003,
                0x0002_0120,
                0x0000_3612,
                0x0014_0003,
                0x0002_0120,
            ],
        );
    }

    #[test]
    fn interlace_uses_pixels_per_clock_int() {
        // The same timings, interlaced and progressive: at 2 pixels per clock the
        // horizontal ones are halved and ODD_TIMING is not set (vc4_crtc.c:446).
        let bank_i = RecordingBank::new();
        assert_eq!(config_pv(&bank_i, &inputs_for(MODE_VIC5)), Ok(()));
        let bank_p = RecordingBank::new();
        let progressive = PvMode {
            interlace: false,
            ..MODE_VIC5
        };
        assert_eq!(config_pv(&bank_p, &inputs_for(progressive)), Ok(()));
        let word = |w: &[(usize, u32)], off: usize| w.iter().find(|x| x.0 == off).unwrap().1;
        let (wi, wp) = (bank_i.writes.borrow(), bank_p.writes.borrow());
        assert_eq!(word(&wi, PV_HORZB), 0x002c_03c0, "1920 / 2 = 960 active");
        assert_eq!(word(&wp, PV_HORZB), 0x0058_0780, "1920 active");
        assert_eq!(word(&wi, PV_V_CONTROL) & v_control::ODD_TIMING, 0);
        assert_ne!(word(&wp, PV_V_CONTROL) & v_control::ODD_TIMING, 0);
        assert_ne!(word(&wi, PV_V_CONTROL) & v_control::INTERLACE, 0);
        assert_eq!(word(&wp, PV_V_CONTROL) & v_control::INTERLACE, 0);
    }

    #[test]
    fn progressive_never_writes_even_registers() {
        // They keep the values of an earlier interlaced mode, as upstream
        // (vc4_crtc.c:456-463).
        for mode in [
            MODE_720P60,
            MODE_1080P60,
            MODE_4KP30,
            MODE_4KP60,
            MODE_1080P24,
        ] {
            let bank = RecordingBank::new();
            assert_eq!(config_pv(&bank, &inputs_for(mode)), Ok(()));
            let writes = bank.writes.borrow();
            assert!(
                writes
                    .iter()
                    .all(|w| w.0 != PV_VERTA_EVEN && w.0 != PV_VERTB_EVEN),
                "{mode:?}"
            );
        }
    }
}
