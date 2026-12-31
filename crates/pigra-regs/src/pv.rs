// SPDX-License-Identifier: GPL-2.0-only
//! PixelValve (PV) register definitions for BCM2712 (Pi 5).
//! Mirrors the `PV_*` block of vc4_regs.h (:145-236).
//! All offsets are relative to the PV instance's MMIO base address.

// ── Top-level register offsets ────────────────────────────────────────────────

pub const PV_CONTROL: usize = 0x00;
pub const PV_V_CONTROL: usize = 0x04;
pub const PV_VSYNCD_EVEN: usize = 0x08;
pub const PV_HORZA: usize = 0x0c;
pub const PV_HORZB: usize = 0x10;
/// Vertical timing A (VBP | VSYNC). `#define PV_VERTA 0x14`, vc4_regs.h:196.
pub const PV_VERTA: usize = 0x14;
/// Vertical timing B (VFP | VACTIVE). `#define PV_VERTB 0x18`, vc4_regs.h:202.
pub const PV_VERTB: usize = 0x18;
pub const PV_VERTA_EVEN: usize = 0x1c;
pub const PV_VERTB_EVEN: usize = 0x20;
pub const PV_INTEN: usize = 0x24;
pub const PV_INTSTAT: usize = 0x28;
pub const PV_STAT: usize = 0x2c;
pub const PV_HACT_ACT: usize = 0x30;
pub const PV_MUX_CFG: usize = 0x34;
pub const PV_PIPE_INIT_CTRL: usize = 0x94;

/// BCM2712 `pv_data->pixels_per_clock` of both pixelvalves
/// (`bcm2712_pv0_data` / `bcm2712_pv1_data`, vc4_crtc.c:1339, :1353): the
/// progressive arm of `vc4_crtc_config_pv` (:379-381).
pub const BCM2712_PV_PIXELS_PER_CLOCK: u32 = 1;
/// BCM2712 `pv_data->pixels_per_clock_int` (vc4_crtc.c:1340, :1354): the
/// interlace arm (:379-381) divides the horizontals and the field delay by it.
pub const BCM2712_PV_PIXELS_PER_CLOCK_INT: u32 = 2;

/// Latency of the pixel-fetch mechanism in pixels.
/// Used by FIFO-level calculations; mirrors `HVS_FIFO_LATENCY_PIX` in
/// `vc4_crtc.c:53`.
pub const HVS_FIFO_LATENCY_PIX: u32 = 6;

// ── PV_CONTROL (0x00) field layout ───────────────────────────────────────────
//
// Source: vc4_regs.h:145–169.
//
// VC4_MASK(hi, lo) == ((1u32 << (hi - lo + 1)) - 1) << lo
//   PV5_CONTROL_FIFO_LEVEL_HIGH : VC4_MASK(26, 25) bits [26:25] = 0x0600_0000
//   PV_CONTROL_FORMAT           : VC4_MASK(23, 21) bits [23:21] = 0x00E0_0000
//   PV_CONTROL_FIFO_LEVEL       : VC4_MASK(20, 15) bits [20:15] = 0x001F_8000
//   PV_CONTROL_PIXEL_REP        : VC4_MASK(5, 4)   bits [5:4]   = 0x0000_0030
//   PV_CONTROL_CLK_SELECT       : VC4_MASK(3, 2)   bits [3:2]   = 0x0000_000C

pub mod control {
    /// PV5 FIFO level high bits (bits [26:25]). Pi 5 extension beyond the
    /// 6-bit `PV_CONTROL_FIFO_LEVEL` field. Mirrors
    /// `PV5_CONTROL_FIFO_LEVEL_HIGH_{MASK,SHIFT}`.
    pub const FIFO_LEVEL_HIGH_SHIFT: u32 = 25;
    pub const FIFO_LEVEL_HIGH_MASK: u32 = 0x0600_0000; // VC4_MASK(26,25)

    /// PV output format (bits [23:21]). Mirrors `PV_CONTROL_FORMAT_{MASK,SHIFT}`.
    pub const FORMAT_SHIFT: u32 = 21;
    pub const FORMAT_MASK: u32 = 0x00E0_0000; // VC4_MASK(23,21)

    /// Format value: 24-bit RGB. `PV_CONTROL_FORMAT_24 = 0`.
    pub const FORMAT_24: u32 = 0;
    /// Format value: DSI video 16-bit. `PV_CONTROL_FORMAT_DSIV_16 = 1`.
    pub const FORMAT_DSIV_16: u32 = 1;
    /// Format value: DSI command 16-bit. `PV_CONTROL_FORMAT_DSIC_16 = 2`.
    pub const FORMAT_DSIC_16: u32 = 2;
    /// Format value: DSI video 18-bit. `PV_CONTROL_FORMAT_DSIV_18 = 3`.
    pub const FORMAT_DSIV_18: u32 = 3;
    /// Format value: DSI video 24-bit. `PV_CONTROL_FORMAT_DSIV_24 = 4`.
    pub const FORMAT_DSIV_24: u32 = 4;

    /// FIFO full level (bits [20:15]). Lower 6 bits of the level value.
    /// Mirrors `PV_CONTROL_FIFO_LEVEL_{MASK,SHIFT}`.
    pub const FIFO_LEVEL_SHIFT: u32 = 15;
    pub const FIFO_LEVEL_MASK: u32 = 0x001F_8000; // VC4_MASK(20,15)

    /// Clear FIFO at start of next scanline. `PV_CONTROL_CLR_AT_START = BIT(14)`.
    pub const CLR_AT_START: u32 = 1 << 14;
    /// Trigger underflow (debug). `PV_CONTROL_TRIGGER_UNDERFLOW = BIT(13)`.
    pub const TRIGGER_UNDERFLOW: u32 = 1 << 13;
    /// Wait for HSTART before starting. `PV_CONTROL_WAIT_HSTART = BIT(12)`.
    pub const WAIT_HSTART: u32 = 1 << 12;

    /// Pixel repetition (bits [5:4]). Mirrors `PV_CONTROL_PIXEL_REP_{MASK,SHIFT}`.
    pub const PIXEL_REP_SHIFT: u32 = 4;
    pub const PIXEL_REP_MASK: u32 = 0x0000_0030; // VC4_MASK(5,4)

    /// Clock select value: DSI clock. `PV_CONTROL_CLK_SELECT_DSI = 0`.
    pub const CLK_SELECT_DSI: u32 = 0;
    /// Clock select value: DPI/SMI/HDMI clock. `PV_CONTROL_CLK_SELECT_DPI_SMI_HDMI = 1`.
    pub const CLK_SELECT_DPI_SMI_HDMI: u32 = 1;
    /// Clock select value: VEC clock. `PV_CONTROL_CLK_SELECT_VEC = 2`.
    pub const CLK_SELECT_VEC: u32 = 2;
    /// Clock select (bits [3:2]). Mirrors `PV_CONTROL_CLK_SELECT_{MASK,SHIFT}`.
    pub const CLK_SELECT_SHIFT: u32 = 2;
    pub const CLK_SELECT_MASK: u32 = 0x0000_000C; // VC4_MASK(3,2)

    /// Clear the FIFO (self-clearing). `PV_CONTROL_FIFO_CLR = BIT(1)`.
    pub const FIFO_CLR: u32 = 1 << 1;
    /// Enable the PixelValve. `PV_CONTROL_EN = BIT(0)`.
    pub const EN: u32 = 1 << 0;
}

// ── PV_V_CONTROL (0x04) field layout ─────────────────────────────────────────
//
// Source: vc4_regs.h:171–180.
//
//   PV_VCONTROL_ODD_TIMING  : BIT(29)
//   PV_VCONTROL_ODD_DELAY   : VC4_MASK(22, 6) bits [22:6] = 0x007F_FFC0
//   PV_VCONTROL_ODD_FIRST   : BIT(5)
//   PV_VCONTROL_INTERLACE   : BIT(4)
//   PV_VCONTROL_DSI         : BIT(3)
//   PV_VCONTROL_COMMAND     : BIT(2)
//   PV_VCONTROL_CONTINUOUS  : BIT(1)
//   PV_VCONTROL_VIDEN       : BIT(0)

pub mod v_control {
    /// Enable odd-field timing (Pi 5 ppc=1 path).
    /// `PV_VCONTROL_ODD_TIMING = BIT(29)`.
    pub const ODD_TIMING: u32 = 1 << 29;

    /// Odd-field delay (bits [22:6]). Mirrors `PV_VCONTROL_ODD_DELAY_{MASK,SHIFT}`.
    pub const ODD_DELAY_SHIFT: u32 = 6;
    pub const ODD_DELAY_MASK: u32 = 0x007F_FFC0; // VC4_MASK(22,6)

    /// Odd field first. `PV_VCONTROL_ODD_FIRST = BIT(5)`.
    pub const ODD_FIRST: u32 = 1 << 5;
    /// Interlaced output. `PV_VCONTROL_INTERLACE = BIT(4)`.
    pub const INTERLACE: u32 = 1 << 4;
    /// DSI command mode. `PV_VCONTROL_DSI = BIT(3)`.
    pub const DSI: u32 = 1 << 3;
    /// Command mode (vs video mode). `PV_VCONTROL_COMMAND = BIT(2)`.
    pub const COMMAND: u32 = 1 << 2;
    /// Continuous scanning. `PV_VCONTROL_CONTINUOUS = BIT(1)`.
    pub const CONTINUOUS: u32 = 1 << 1;
    /// Video enable (VIDEN). `PV_VCONTROL_VIDEN = BIT(0)`.
    pub const VIDEN: u32 = 1 << 0;
}

// ── PV_HORZA (0x0c) field layout ─────────────────────────────────────────────
//
// Source: vc4_regs.h:184–188.
//
//   PV_HORZA_HBP   : VC4_MASK(31, 16) bits [31:16] = 0xFFFF_0000
//   PV_HORZA_HSYNC : VC4_MASK(15,  0) bits [15:0]  = 0x0000_FFFF

pub mod horza {
    /// Horizontal back porch (bits [31:16]).
    pub const HBP_SHIFT: u32 = 16;
    pub const HBP_MASK: u32 = 0xFFFF_0000; // VC4_MASK(31,16)
    /// Horizontal sync width (bits [15:0]).
    pub const HSYNC_SHIFT: u32 = 0;
    pub const HSYNC_MASK: u32 = 0x0000_FFFF; // VC4_MASK(15,0)
}

// ── PV_HORZB (0x10) field layout ─────────────────────────────────────────────
//
// Source: vc4_regs.h:190–194.

pub mod horzb {
    /// Horizontal front porch (bits [31:16]).
    pub const HFP_SHIFT: u32 = 16;
    pub const HFP_MASK: u32 = 0xFFFF_0000; // VC4_MASK(31,16)
    /// Horizontal active pixels (bits [15:0]).
    pub const HACTIVE_SHIFT: u32 = 0;
    pub const HACTIVE_MASK: u32 = 0x0000_FFFF; // VC4_MASK(15,0)
}

// ── PV_VERTA (0x14) field layout ─────────────────────────────────────────────
//
// Source: vc4_regs.h:196–200.

pub mod verta {
    /// Vertical back porch (bits [31:16]).
    pub const VBP_SHIFT: u32 = 16;
    pub const VBP_MASK: u32 = 0xFFFF_0000; // VC4_MASK(31,16)
    /// Vertical sync height (bits [15:0]).
    pub const VSYNC_SHIFT: u32 = 0;
    pub const VSYNC_MASK: u32 = 0x0000_FFFF; // VC4_MASK(15,0)
}

// ── PV_VERTB (0x18) field layout ─────────────────────────────────────────────
//
// Source: vc4_regs.h:202–206.

pub mod vertb {
    /// Vertical front porch (bits [31:16]).
    pub const VFP_SHIFT: u32 = 16;
    pub const VFP_MASK: u32 = 0xFFFF_0000; // VC4_MASK(31,16)
    /// Vertical active lines (bits [15:0]).
    pub const VACTIVE_SHIFT: u32 = 0;
    pub const VACTIVE_MASK: u32 = 0x0000_FFFF; // VC4_MASK(15,0)
}

// ── PV_INTEN / PV_INTSTAT (0x24 / 0x28) bit positions ───────────────────────
//
// Source: vc4_regs.h:211–222.

pub mod int {
    /// Video-idle interrupt. `PV_INT_VID_IDLE = BIT(9)`.
    pub const VID_IDLE: u32 = 1 << 9;
    /// VFP-end interrupt. `PV_INT_VFP_END = BIT(8)`.
    pub const VFP_END: u32 = 1 << 8;
    /// VFP-start interrupt (vblank). `PV_INT_VFP_START = BIT(7)`.
    pub const VFP_START: u32 = 1 << 7;
    /// VACT-start interrupt. `PV_INT_VACT_START = BIT(6)`.
    pub const VACT_START: u32 = 1 << 6;
    /// VBP-start interrupt. `PV_INT_VBP_START = BIT(5)`.
    pub const VBP_START: u32 = 1 << 5;
    /// VSYNC-start interrupt. `PV_INT_VSYNC_START = BIT(4)`.
    pub const VSYNC_START: u32 = 1 << 4;
    /// HFP-start interrupt. `PV_INT_HFP_START = BIT(3)`.
    pub const HFP_START: u32 = 1 << 3;
    /// HACT-start interrupt. `PV_INT_HACT_START = BIT(2)`.
    pub const HACT_START: u32 = 1 << 2;
    /// HBP-start interrupt. `PV_INT_HBP_START = BIT(1)`.
    pub const HBP_START: u32 = 1 << 1;
    /// HSYNC-start interrupt. `PV_INT_HSYNC_START = BIT(0)`.
    pub const HSYNC_START: u32 = 1 << 0;
}

// ── PV_MUX_CFG (0x34) field layout ───────────────────────────────────────────
//
// Source: vc4_regs.h:228–231.
//
//   PV_MUX_CFG_RGB_PIXEL_MUX_MODE : VC4_MASK(5, 2) bits [5:2] = 0x0000_003C

pub mod mux_cfg {
    /// RGB pixel mux mode (bits [5:2]).
    pub const RGB_PIXEL_MUX_MODE_SHIFT: u32 = 2;
    pub const RGB_PIXEL_MUX_MODE_MASK: u32 = 0x0000_003C; // VC4_MASK(5,2)
    /// "No swap" mux mode value. `PV_MUX_CFG_RGB_PIXEL_MUX_MODE_NO_SWAP = 8`.
    pub const RGB_PIXEL_MUX_MODE_NO_SWAP: u32 = 8;
}

// ── PV_PIPE_INIT_CTRL (0x94) field layout ────────────────────────────────────
//
// Source: vc4_regs.h:233–236. Only on gen >= VC4_GEN_6_C.
//
//   PV_PIPE_INIT_CTRL_PV_INIT_WIDTH : VC4_MASK(11, 8) bits [11:8] = 0x0000_0F00
//   PV_PIPE_INIT_CTRL_PV_INIT_IDLE  : VC4_MASK(7, 4)  bits [7:4]  = 0x0000_00F0
//   PV_PIPE_INIT_CTRL_PV_INIT_EN    : BIT(0)

pub mod pipe_init_ctrl {
    /// Pipe init width (bits [11:8]).
    pub const PV_INIT_WIDTH_SHIFT: u32 = 8;
    pub const PV_INIT_WIDTH_MASK: u32 = 0x0000_0F00; // VC4_MASK(11,8)
    /// The only value upstream writes to PV_INIT_WIDTH: the literal `1` at `vc4_crtc.c:481`.
    pub const PV_INIT_WIDTH_DEFAULT: u32 = 1;
    /// Pipe init idle (bits [7:4]).
    pub const PV_INIT_IDLE_SHIFT: u32 = 4;
    pub const PV_INIT_IDLE_MASK: u32 = 0x0000_00F0; // VC4_MASK(7,4)
    /// The only value upstream writes to PV_INIT_IDLE: the literal `1` at `vc4_crtc.c:482`.
    pub const PV_INIT_IDLE_DEFAULT: u32 = 1;
    /// Pipe init enable. `PV_PIPE_INIT_CTRL_PV_INIT_EN = BIT(0)`.
    pub const PV_INIT_EN: u32 = 1 << 0;
}
