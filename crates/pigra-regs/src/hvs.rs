// SPDX-License-Identifier: GPL-2.0-only
//! HVS (Hardware Video Scaler / display compositor) registers, bank "hvs".
//! Mirrors `drivers/gpu/drm/vc4/vc4_regs.h` `SCALER6_*` defines (Pi 5 / VC6 path).
//! Pi 4 SCALER5 and Pi 0–3 SCALER paths are not mirrored.

/// Number of HVS display channels on Pi 5 (VC6). Mirrors `HVS_NUM_CHANNELS = 3`
/// in vc4_drv.h:341.
pub const HVS_NUM_CHANNELS: usize = 3;

/// UBM (Unified Buffer Memory) word size in bytes. Mirrors `HVS_UBM_WORD_SIZE = 256`
/// in vc4_drv.h:417. Used for UPM allocation alignment.
pub const HVS_UBM_WORD_SIZE: usize = 256;

/// `vc6_upm_size` SAND128 stride: the framebuffer width rounded up to one
/// 128-byte column, `ALIGN(state->fb->width, 128)` (vc4_plane.c:964).
pub const UPM_SAND128_WIDTH_ALIGN: usize = 128;

/// `vc6_upm_size` P030 stride alignment: 96 pixels = one 128-byte SAND column
/// of 10-bit samples packed three per 32-bit word,
/// `ALIGN(state->fb->width, 96)` (vc4_plane.c:962). Not a power of two, so
/// the kernel's mask-based `ALIGN` does not round to a multiple of it.
pub const UPM_P030_WIDTH_ALIGN: usize = 96;

/// `vc6_upm_size` P030 bytes-per-pixel ratio numerator: `(… * 4) / 3`:
/// 4 bytes carry 3 samples (vc4_plane.c:962).
pub const UPM_P030_STRIDE_NUM: usize = 4;

/// Denominator of [`UPM_P030_STRIDE_NUM`] (vc4_plane.c:962).
pub const UPM_P030_STRIDE_DEN: usize = 3;

/// Fully-opaque value of the DRM per-plane alpha property. Mirrors
/// `include/drm/drm_blend.h:45` `#define DRM_BLEND_ALPHA_OPAQUE 0xffff`.
/// The property is 16-bit; the HVS `SCALER5_CTL2_ALPHA` field takes
/// `alpha >> 4` (vc4_plane.c:2273), and `mix_plane_alpha` / `needs_bg_fill` /
/// `vc4_lbm_components` test against this full 16-bit value
/// (vc4_plane.c:2246, :2421, :878).
pub const DRM_BLEND_ALPHA_OPAQUE: u16 = 0xFFFF;

/// SAND tile-height field mask. Mirrors `SCALER_TILE_HEIGHT_MASK = VC4_MASK(15, 0)`
/// in vc4_regs.h:1424. The SAND tile height is carried in the upper bits of
/// the pitch field (via `VC4_SET_FIELD(param, SCALER_TILE_HEIGHT)`).
pub const SCALER_TILE_HEIGHT_MASK: u32 = 0x0000_FFFF;
/// LSB of the SAND tile-height field. vc4_regs.h:1425.
pub const SCALER_TILE_HEIGHT_SHIFT: u32 = 0;

/// The DRM format modifiers (uapi `include/uapi/drm/drm_fourcc.h`, 7.4) a vc4
/// plane advertises (`vc4_plane_init` `modifiers[]`, vc4_plane.c:2852-2859) and
/// the two Broadcom accessors `vc6_plane_mode_set` reads `fb->modifier` with
/// (vc4_plane.c:2022, :2128).
pub mod drm_mod {
    /// `DRM_FORMAT_MOD_VENDOR_BROADCOM` (drm_fourcc.h:484).
    pub const VENDOR_BROADCOM: u64 = 0x07;
    /// The vendor byte's place in `fourcc_mod_code(vendor, val)`
    /// (drm_fourcc.h:501-502).
    pub const VENDOR_SHIFT: u32 = 56;
    /// `__fourcc_mod_broadcom_param_shift` (drm_fourcc.h:1089).
    pub const BROADCOM_PARAM_SHIFT: u32 = 8;
    /// `__fourcc_mod_broadcom_param_bits` (drm_fourcc.h:1090).
    pub const BROADCOM_PARAM_BITS: u32 = 48;
    /// The param field, before its shift (`fourcc_mod_broadcom_param`,
    /// drm_fourcc.h:1093-1095).
    pub const BROADCOM_PARAM_MASK: u64 = (1u64 << BROADCOM_PARAM_BITS) - 1;

    /// `fourcc_mod_broadcom_code(val, 0)` = `fourcc_mod_code(BROADCOM, val)`
    /// (drm_fourcc.h:1091-1092, :501-502).
    const fn broadcom(val: u64) -> u64 {
        (VENDOR_BROADCOM << VENDOR_SHIFT) | val
    }

    /// `DRM_FORMAT_MOD_LINEAR` = `fourcc_mod_code(NONE, 0)` (drm_fourcc.h:554).
    pub const LINEAR: u64 = 0;
    /// `DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED` (drm_fourcc.h:1119).
    pub const BROADCOM_VC4_T_TILED: u64 = broadcom(1);
    /// `DRM_FORMAT_MOD_BROADCOM_SAND64` = `SAND64_COL_HEIGHT(0)`, `val` 3
    /// (drm_fourcc.h:1151-1152, :1160-1161).
    pub const BROADCOM_SAND64: u64 = broadcom(3);
    /// `DRM_FORMAT_MOD_BROADCOM_SAND128` = `SAND128_COL_HEIGHT(0)`, `val` 4
    /// (drm_fourcc.h:1153-1154, :1162-1163).
    pub const BROADCOM_SAND128: u64 = broadcom(4);
    /// `DRM_FORMAT_MOD_BROADCOM_SAND256` = `SAND256_COL_HEIGHT(0)`, `val` 5
    /// (drm_fourcc.h:1155-1156, :1164-1165).
    pub const BROADCOM_SAND256: u64 = broadcom(5);

    /// `fourcc_mod_broadcom_mod(m)` (drm_fourcc.h:1096-1098): `m` with the
    /// param field cleared, whatever the vendor.
    pub const fn broadcom_mod(m: u64) -> u64 {
        m & !(BROADCOM_PARAM_MASK << BROADCOM_PARAM_SHIFT)
    }

    /// `uint32_t param = fourcc_mod_broadcom_param(fb->modifier)`
    /// (vc4_plane.c:2128): the macro's `(int)` cast (drm_fourcc.h:1093-1095)
    /// then the `uint32_t` keep the low 32 of the 48 param bits.
    pub const fn broadcom_param(m: u64) -> u32 {
        ((m >> BROADCOM_PARAM_SHIFT) & BROADCOM_PARAM_MASK) as u32
    }
}

pub const SCALER6_VERSION: usize = 0x0000;
pub const SCALER6_CXM_SIZE: usize = 0x0004;
pub const SCALER6_LBM_SIZE: usize = 0x0008;
pub const SCALER6_UBM_SIZE: usize = 0x000c;
pub const SCALER6_COBA_SIZE: usize = 0x0010;
pub const SCALER6_COB_SIZE: usize = 0x0014;
pub const SCALER6_CONTROL: usize = 0x0020;
pub const SCALER6_FETCHER_STATUS: usize = 0x0024;
/// Fetch-engine detailed status word. Mirrors vc4_regs.h:577:
/// `#define SCALER6_FETCH_STATUS  0x00000028`.
pub const SCALER6_FETCH_STATUS: usize = 0x0028;
pub const SCALER6_HANDLE_ERROR: usize = 0x002c;

/// Bad-address register: COB. Mirrors vc4_regs.h:695:
/// `#define SCALER6_BAD_COB  0x00000224`.
pub const SCALER6_BAD_COB: usize = 0x0224;
/// Bad-address register: LBM. Mirrors vc4_regs.h:696:
/// `#define SCALER6_BAD_LBM  0x00000228`.
pub const SCALER6_BAD_LBM: usize = 0x0228;
/// Bad-address register: UPM. Mirrors vc4_regs.h:697:
/// `#define SCALER6_BAD_UPM  0x0000022c`.
pub const SCALER6_BAD_UPM: usize = 0x022c;
/// Bad-address register: AXI bus. Mirrors vc4_regs.h:698:
/// `#define SCALER6_BAD_AXI  0x00000230`.
pub const SCALER6_BAD_AXI: usize = 0x0230;
pub const SCALER6_DISP0_CTRL0: usize = 0x0030;
pub const SCALER6_DISP1_CTRL0: usize = 0x0050;
pub const SCALER6_DISP2_CTRL0: usize = 0x0070;
pub const SCALER6_EOLN: usize = 0x0090;

// -----------------------------------------------------------------------
// Per-channel DISP base offsets (C0 stepping, VC4_GEN_6_C), vc4_regs.h:580-660.
// C0 stride = DISP1_CTRL0 - DISP0_CTRL0 = 0x50 - 0x30 = 0x20.
// -----------------------------------------------------------------------

/// CTRL1 base for channel 0, C0 stepping. vc4_regs.h:591.
pub const SCALER6_DISP0_CTRL1: usize = 0x0034;
/// LPTRS base for channel 0, C0 stepping. vc4_regs.h:611.
pub const SCALER6_DISP0_LPTRS: usize = 0x003c;
/// STATUS base for channel 0, C0 stepping. vc4_regs.h:624.
pub const SCALER6_DISP0_STATUS: usize = 0x0044;
/// DL base for channel 0, C0 stepping. vc4_regs.h:638.
pub const SCALER6_DISP0_DL: usize = 0x0048;

// D0 stepping (VC4_GEN_6_D) per-channel bases.
// DISP0 base = 0x100, DISP1 base = 0x140 so the D0 stride is 0x40 (vc4_regs.h:725, 740).
/// CTRL0 base for channel 0, D0 stepping. vc4_regs.h:725.
pub const SCALER6D_DISP0_CTRL0: usize = 0x0100;
/// CTRL1 base for channel 0, D0 stepping. vc4_regs.h:726.
pub const SCALER6D_DISP0_CTRL1: usize = 0x0104;
/// LPTRS base for channel 0, D0 stepping. vc4_regs.h:741.
pub const SCALER6D_DISP0_LPTRS: usize = 0x0110;
/// STATUS base for channel 0, D0 stepping. vc4_regs.h:743.
pub const SCALER6D_DISP0_STATUS: usize = 0x0118;
/// DL base for channel 0, D0 stepping. vc4_regs.h:744.
pub const SCALER6D_DISP0_DL: usize = 0x011c;
/// CTRL0 base for channel 1, D0 stepping. vc4_regs.h:748.
pub const SCALER6D_DISP1_CTRL0: usize = 0x0140;
/// COB base for channel 0, D0 stepping. vc4_regs.h:742.
pub const SCALER6D_DISP0_COB: usize = 0x0114;
/// COB base for channel 1, D0 stepping. vc4_regs.h:753.
pub const SCALER6D_DISP1_COB: usize = 0x0154;
/// COB base for channel 2, D0 stepping. vc4_regs.h:764.
pub const SCALER6D_DISP2_COB: usize = 0x0194;
/// COB base for channel 1, C0 stepping. vc4_regs.h:650.
pub const SCALER6_DISP1_COB: usize = 0x0060;
/// COB base for channel 2, C0 stepping. vc4_regs.h:658.
pub const SCALER6_DISP2_COB: usize = 0x0080;
/// COB base for channel 0, C0 stepping. vc4_regs.h:617.
pub const SCALER6_DISP0_COB: usize = 0x0040;

/// Per-channel stride for C0 stepping. Derived from
/// `SCALER6_DISP1_CTRL0 - SCALER6_DISP0_CTRL0 = 0x50 - 0x30 = 0x20`
/// (vc4_regs.h:580, 638).
pub const SCALER6_DISP_C0_STRIDE: usize = 0x0020;

/// Per-channel stride for D0 stepping. Derived from
/// `SCALER6D_DISP1_CTRL0 - SCALER6D_DISP0_CTRL0 = 0x140 - 0x100 = 0x40`
/// (vc4_regs.h:725, 740).
pub const SCALER6_DISP_D0_STRIDE: usize = 0x0040;

/// Compute `SCALER6_DISPX_CTRL0(ch)` for C0 stepping. vc4_regs.h:581.
pub const fn scaler6_dispx_ctrl0_c0(ch: usize) -> usize {
    SCALER6_DISP0_CTRL0 + ch * SCALER6_DISP_C0_STRIDE
}
/// Compute `SCALER6_DISPX_CTRL1(ch)` for C0 stepping. vc4_regs.h:592.
pub const fn scaler6_dispx_ctrl1_c0(ch: usize) -> usize {
    SCALER6_DISP0_CTRL1 + ch * SCALER6_DISP_C0_STRIDE
}
/// Compute `SCALER6_DISPX_STATUS(ch)` for C0 stepping. vc4_regs.h:625.
pub const fn scaler6_dispx_status_c0(ch: usize) -> usize {
    SCALER6_DISP0_STATUS + ch * SCALER6_DISP_C0_STRIDE
}
/// Compute `SCALER6_DISPX_LPTRS(ch)` for C0 stepping. vc4_regs.h:612.
pub const fn scaler6_dispx_lptrs_c0(ch: usize) -> usize {
    SCALER6_DISP0_LPTRS + ch * SCALER6_DISP_C0_STRIDE
}
/// Compute `SCALER6_DISPX_DL(ch)` for C0 stepping. vc4_regs.h:640.
pub const fn scaler6_dispx_dl_c0(ch: usize) -> usize {
    SCALER6_DISP0_DL + ch * SCALER6_DISP_C0_STRIDE
}

/// Compute `SCALER6D_DISPX_CTRL0(ch)` for D0 stepping. vc4_regs.h:583.
pub const fn scaler6_dispx_ctrl0_d0(ch: usize) -> usize {
    SCALER6D_DISP0_CTRL0 + ch * SCALER6_DISP_D0_STRIDE
}
/// Compute `SCALER6D_DISPX_CTRL1(ch)` for D0 stepping. vc4_regs.h:594.
pub const fn scaler6_dispx_ctrl1_d0(ch: usize) -> usize {
    SCALER6D_DISP0_CTRL1 + ch * SCALER6_DISP_D0_STRIDE
}
/// Compute `SCALER6D_DISPX_STATUS(ch)` for D0 stepping. vc4_regs.h:627.
pub const fn scaler6_dispx_status_d0(ch: usize) -> usize {
    SCALER6D_DISP0_STATUS + ch * SCALER6_DISP_D0_STRIDE
}
/// Compute `SCALER6D_DISPX_LPTRS(ch)` for D0 stepping. vc4_regs.h:614.
pub const fn scaler6_dispx_lptrs_d0(ch: usize) -> usize {
    SCALER6D_DISP0_LPTRS + ch * SCALER6_DISP_D0_STRIDE
}
/// Compute `SCALER6D_DISPX_DL(ch)` for D0 stepping. vc4_regs.h:642.
pub const fn scaler6_dispx_dl_d0(ch: usize) -> usize {
    SCALER6D_DISP0_DL + ch * SCALER6_DISP_D0_STRIDE
}

/// CTRL0 field layout. From vc4_regs.h:584-589.
pub mod dispx_ctrl0 {
    /// Enable bit. vc4_regs.h:584: `SCALER6_DISPX_CTRL0_ENB = BIT(31)`.
    pub const ENB: u32 = 1 << 31;
    /// Reset bit. vc4_regs.h:585: `SCALER6_DISPX_CTRL0_RESET = BIT(30)`.
    pub const RESET: u32 = 1 << 30;
    /// FWIDTH field shift. vc4_regs.h:586: `VC4_MASK(28, 16)`.
    pub const FWIDTH_SHIFT: u32 = 16;
    /// FWIDTH field mask (13 bits, bits 28:16).
    pub const FWIDTH_MASK: u32 = 0x1fff << FWIDTH_SHIFT;
    /// One-shot mode. vc4_regs.h:587: `SCALER6_DISPX_CTRL0_ONESHOT = BIT(15)`.
    pub const ONESHOT: u32 = 1 << 15;
    /// LINES field shift. vc4_regs.h:589: `VC4_MASK(12, 0)`.
    pub const LINES_SHIFT: u32 = 0;
    /// LINES field mask (13 bits, bits 12:0).
    pub const LINES_MASK: u32 = 0x1fff;

    /// Pack CTRL0: enable + hdisplay-1 as FWIDTH + vdisplay-1 as LINES.
    pub const fn pack(fwidth: u32, lines: u32, oneshot: bool) -> u32 {
        ENB | ((fwidth << FWIDTH_SHIFT) & FWIDTH_MASK)
            | ((lines << LINES_SHIFT) & LINES_MASK)
            | if oneshot { ONESHOT } else { 0 }
    }
}

/// CTRL1 field layout. From vc4_regs.h:595-597.
pub mod dispx_ctrl1 {
    /// Background enable. vc4_regs.h:595: `SCALER6_DISPX_CTRL1_BGENB = BIT(8)`.
    pub const BGENB: u32 = 1 << 8;
    /// Gamma and colour matrix not bypassed. vc4_regs.h:596:
    /// `SCALER6_DISPX_CTRL1_CSC_EN = BIT(2)`.
    pub const CSC_EN: u32 = 1 << 2;
    /// Interlace mode. vc4_regs.h:597: `SCALER6_DISPX_CTRL1_INTLACE = BIT(0)`.
    pub const INTLACE: u32 = 1 << 0;
}

/// Per-channel display colour: gamma and colour matrix of the composed
/// picture (not the per-plane matrices of [`csc`]). vc4_regs.h.
pub mod colour {
    /// D0 gamma / matrix enables, one register for every channel. vc4_regs.h:771.
    pub const SCALER6D_DITHERGAMMA: usize = 0x0500;
    /// Bits between two channels' enables. vc4_regs.h:772-773: `(chan) * 8`.
    const DITHERGAMMA_CHAN_SHIFT: usize = 8;

    /// `SCALER6D_DITHERGAMMA_GAMMA(chan)`. vc4_regs.h:772.
    pub const fn dithergamma_gamma(chan: usize) -> u32 {
        1 << (7 + chan * DITHERGAMMA_CHAN_SHIFT)
    }
    /// `SCALER6D_DITHERGAMMA_CSC(chan)`. vc4_regs.h:773.
    pub const fn dithergamma_csc(chan: usize) -> u32 {
        1 << (6 + chan * DITHERGAMMA_CHAN_SHIFT)
    }

    /// `SCALER6D_DISPX_CSC(x)`. vc4_regs.h:775.
    const fn scaler6d_dispx_csc(chan: usize) -> usize {
        0x0400 + chan * 0x40
    }
    /// `SCALER6D_DISPX_CSC_MAT0(x, row)`. vc4_regs.h:776.
    pub const fn scaler6d_csc_mat0(chan: usize, row: usize) -> usize {
        scaler6d_dispx_csc(chan) + row * 0x10
    }
    /// `SCALER6D_DISPX_CSC_MAT1(x, row)`. vc4_regs.h:781.
    pub const fn scaler6d_csc_mat1(chan: usize, row: usize) -> usize {
        scaler6d_csc_mat0(chan, row) + 0x4
    }
    /// `SCALER6D_DISPX_CSC_CLAMP(x, row)`. vc4_regs.h:786.
    pub const fn scaler6d_csc_clamp(chan: usize, row: usize) -> usize {
        scaler6d_csc_mat0(chan, row) + 0x8
    }
    /// `SCALER6D_DISPX_CSC_CFG(x)`. vc4_regs.h:791.
    pub const fn scaler6d_csc_cfg(chan: usize) -> usize {
        scaler6d_dispx_csc(chan) + 0xc
    }
    /// `SCALER6D_CSC_MAT1_GU` shift (bits 31:16); `BV` and `MAT0.RY` are bits
    /// 15:0. vc4_regs.h:780, :783-785.
    pub const CSC_MAT1_GU_SHIFT: u32 = 16;
    /// `SCALER6D_CSC_CLAMP_HIGH` (bits 31:20) = 0xfff, `_LOW` = 0: the whole
    /// 12-bit range. vc4_regs.h:787-790, vc4_hvs.c:882-884.
    pub const CSC_CLAMP_FULL_RANGE: u32 = 0xfff << 20;

    /// `SCALER6C_CFC2(x)`, the C0 display colour conversion. vc4_regs.h:794.
    const fn scaler6c_cfc2(chan: usize) -> usize {
        0x8000 + chan * 0x200
    }
    /// `SCALER6C_CFC2_NL_CSC_CTRL(x)`. vc4_regs.h:795.
    pub const fn scaler6c_cfc2_nl_csc_ctrl(chan: usize) -> usize {
        scaler6c_cfc2(chan)
    }
    /// `SCALER6C_CFC2_NL_CSC_CTRL_MA_EN = BIT(15)`. vc4_regs.h:796.
    pub const CFC2_NL_CSC_CTRL_MA_EN: u32 = 1 << 15;
    /// `SCALER6C_CFC2_MA_LSHF(x)`. vc4_regs.h:797.
    pub const fn scaler6c_cfc2_ma_lshf(chan: usize) -> usize {
        scaler6c_cfc2(chan) + 0x4
    }
    /// `SCALER6C_CFC2_MA_COEFF(x, row, col)`. vc4_regs.h:798.
    pub const fn scaler6c_cfc2_ma_coeff(chan: usize, row: usize, col: usize) -> usize {
        scaler6c_cfc2(chan) + 0x8 + (row * 4 + col) * 4
    }
    /// The fourth, additive, column of a CFC2 matrix row. vc4_hvs.c:922.
    pub const CFC2_MA_OFFSET_COL: usize = 3;

    /// Points of one gamma curve. vc4_regs.h:812.
    pub const DSPGAMMA_NUM_POINTS: usize = 16;
    /// Bytes of one point: the X/C word, then the gradient word. vc4_regs.h:801-803.
    pub const DSPGAMMA_ENTRY_BYTES: usize = 8;
    /// Offset of the gradient word in a point. vc4_hvs.c:699.
    pub const DSPGAMMA_GRAD_OFFSET: usize = 4;
    /// The one channel with a gamma curve for alpha. vc4_hvs.c:725-726.
    pub const DSPGAMMA_ALPHA_CHANNEL: usize = 2;
    /// `SCALER6D_DSPGAMMA_START + chan * SCALER6D_DSPGAMMA_CHAN_OFFSET`.
    /// vc4_regs.h:815-816.
    pub const fn scaler6d_dspgamma(chan: usize) -> usize {
        0x8800 + chan * 0x200
    }
    /// `SCALER6D_DSPGAMMA_OFF_X` shift (bits 31:20). vc4_regs.h:817-818.
    pub const DSPGAMMA_OFF_X_SHIFT: u32 = 20;
    /// `SCALER6D_DSPGAMMA_OFF_C` mask (bits 15:0). vc4_regs.h:819-820.
    pub const DSPGAMMA_OFF_C_MASK: u32 = 0xffff;

    /// GAMMA_LUT length on D0. vc4_crtc.c:1484.
    pub const GAMMA_LUT_SIZE: usize = 256;
    /// Largest matrix coefficient magnitude, S31.32: two integer bits.
    /// vc4_hvs.c:1621.
    pub const CTM_MAX: u64 = (1 << 34) - 1;
}

/// STATUS field layout. From vc4_regs.h:628-636.
pub mod dispx_status {
    /// EMPTY flag. vc4_regs.h:628: `SCALER6_DISPX_STATUS_EMPTY = BIT(22)`.
    pub const EMPTY: u32 = 1 << 22;
    /// FRCNT field shift. vc4_regs.h:629: `VC4_MASK(21, 16)`.
    pub const FRCNT_SHIFT: u32 = 16;
    /// FRCNT field mask (6 bits, bits 21:16).
    pub const FRCNT_MASK: u32 = 0x3f << FRCNT_SHIFT;
    /// OFIELD (odd field) flag. vc4_regs.h:630: `SCALER6_DISPX_STATUS_OFIELD = BIT(15)`.
    pub const OFIELD: u32 = 1 << 15;
    /// MODE field shift. vc4_regs.h:631: `VC4_MASK(14, 13)`.
    pub const MODE_SHIFT: u32 = 13;
    /// MODE field mask (2 bits, bits 14:13).
    pub const MODE_MASK: u32 = 0x3 << MODE_SHIFT;
    /// YLINE field shift. vc4_regs.h:636: `VC4_MASK(12, 0)`.
    pub const YLINE_SHIFT: u32 = 0;
    /// YLINE field mask (13 bits, bits 12:0).
    pub const YLINE_MASK: u32 = 0x1fff;

    /// Channel is disabled. vc4_regs.h:632.
    pub const MODE_DISABLED: u32 = 0;
    /// Channel is in init. vc4_regs.h:633.
    pub const MODE_INIT: u32 = 1;
    /// Channel is running. vc4_regs.h:634.
    pub const MODE_RUN: u32 = 2;
    /// Channel is at end of frame. vc4_regs.h:635.
    pub const MODE_EOF: u32 = 3;
}

/// DISPX_DL field layout. From vc4_regs.h:643
/// (`SCALER6_DISPX_DL_LACT_MASK = VC4_MASK(11, 0)`).
///
/// LACT is the dlist head offset (in dwords) most recently latched by the HVS
/// from LPTRS at end-of-frame. Compared against the offset the driver just
/// committed at `atomic_flush` time to gate flip-done event delivery, see
/// `vc4_crtc.c:848-884` (`vc4_crtc_handle_page_flip`).
pub mod dispx_dl {
    /// LACT field shift. vc4_regs.h:643.
    pub const LACT_SHIFT: u32 = 0;
    /// LACT field mask (12 bits, bits 11:0).
    pub const LACT_MASK: u32 = 0xfff;
}

/// LPTRS field layout. From vc4_regs.h:615.
pub mod dispx_lptrs {
    /// HEADE field shift. vc4_regs.h:615: `VC4_MASK(11, 0)`.
    pub const HEADE_SHIFT: u32 = 0;
    /// HEADE field mask (12 bits, bits 11:0).
    pub const HEADE_MASK: u32 = 0xfff;
}

/// Pack a dlist head pointer into the LPTRS register value.
/// Masks to 12 bits per `SCALER6_DISPX_LPTRS_HEADE_MASK` (vc4_regs.h:615).
pub const fn pack_lptrs(headp_offset: u32) -> u32 {
    (headp_offset & dispx_lptrs::HEADE_MASK) << dispx_lptrs::HEADE_SHIFT
}
/// Mirrors `#define SCALER6_PRI_MAP0 0x000000b8` (vc4_regs.h:671). C0 stepping only: the register
/// is at another offset on D0 ([`SCALER6D_PRI_MAP0`]).
pub const SCALER6_PRI_MAP0: usize = 0x00b8;
/// Mirrors `#define SCALER6_PRI_MAP1 0x000000bc` (vc4_regs.h:672). C0 stepping only: the register
/// is at another offset on D0 ([`SCALER6D_PRI_MAP1`]).
pub const SCALER6_PRI_MAP1: usize = 0x00bc;
/// Mirrors `#define SCALER6D_PRI_MAP0 0x00000038` (vc4_regs.h:712). Upstream's `SCALER6(PRI_MAP0)`
/// macro (vc4_regs.h:824) picks the offset of the running stepping; on D0 the C0 offset is an
/// undocumented register and must not be written.
pub const SCALER6D_PRI_MAP0: usize = 0x0038;
/// Mirrors `#define SCALER6D_PRI_MAP1 0x0000003c` (vc4_regs.h:713).
pub const SCALER6D_PRI_MAP1: usize = 0x003c;
pub const SCALER6_HVS_ID: usize = 0x00fc;

/// Stride between consecutive `SCALER6_DISP*_CTRL0` registers. Derived from
/// `SCALER6_DISP1_CTRL0 - SCALER6_DISP0_CTRL0 = 0x50 - 0x30 = 0x20`.
pub const SCALER6_DISP_STRIDE: usize = SCALER6_DISP1_CTRL0 - SCALER6_DISP0_CTRL0;

/// Compute the `SCALER6_DISPX_COB(x)` offset for channel `x` (0..3) on C0 stepping.
/// Mirrors `SCALER6_DISP0_COB + x * (SCALER6_DISP1_COB - SCALER6_DISP0_COB)` from
/// vc4_regs.h:617-620, where the C0 stride is `0x60 - 0x40 = 0x20`.
pub const fn scaler6_dispx_cob_c0(channel: usize) -> usize {
    SCALER6_DISP0_COB + channel * (SCALER6_DISP1_COB - SCALER6_DISP0_COB)
}

/// Compute the `SCALER6_DISPX_COB(x)` offset for channel `x` (0..3) on D0 stepping.
/// Mirrors `SCALER6D_DISP0_COB + x * (SCALER6D_DISP1_COB - SCALER6D_DISP0_COB)` from
/// vc4_regs.h:617-620 / 734–756, where the D0 stride is `0x154 - 0x114 = 0x40`.
pub const fn scaler6_dispx_cob_d0(channel: usize) -> usize {
    SCALER6D_DISP0_COB + channel * (SCALER6D_DISP1_COB - SCALER6D_DISP0_COB)
}

/// `SCALER6_VERSION` field layout. The low byte distinguishes BCM2712
/// steppings: 0x53 = C0 (initial), 0x54 = D0.
pub mod version {
    /// D0 stepping version byte. Mirrors `SCALER6_VERSION_D0 = 0x00000054` (vc4_regs.h:562).
    pub const D0: u32 = 0x54;
    /// Mask of the version field within `SCALER6_VERSION`. Mirrors
    /// `SCALER6_VERSION_MASK = VC4_MASK(7, 0)` (vc4_regs.h:560).
    pub const FIELD_MASK: u32 = 0x000000ff;
}

/// `SCALER6_CONTROL` field layout.
pub mod control {
    /// Enable bit. Mirrors `SCALER6_CONTROL_HVS_EN = BIT(31)` (vc4_regs.h:570).
    pub const HVS_EN: u32 = 1 << 31;
    /// Abort on empty. Mirrors `SCALER6_CONTROL_ABORT_ON_EMPTY = BIT(16)` (vc4_regs.h:572).
    pub const ABORT_ON_EMPTY: u32 = 1 << 16;

    /// PF_LINES field shift. Mirrors `SCALER6_CONTROL_PF_LINES_MASK = VC4_MASK(22, 18)` (vc4_regs.h:571).
    pub const PF_LINES_SHIFT: u32 = 18;
    /// PF_LINES field mask.
    pub const PF_LINES_MASK: u32 = 0x1f << PF_LINES_SHIFT;

    /// DSP1_TARGET field shift. Mirrors `SCALER6_CONTROL_DSP1_TARGET_MASK = VC4_MASK(13, 12)` (vc4_regs.h:573).
    pub const DSP1_TARGET_SHIFT: u32 = 12;
    /// DSP1_TARGET field mask.
    pub const DSP1_TARGET_MASK: u32 = 0x3 << DSP1_TARGET_SHIFT;
    /// `DSP1_TARGET` selector routing HVS channel 1 to HDMI1. Mirrors
    /// `case VC4_ENCODER_TYPE_HDMI1: mux = 0;` in `vc6_hvs_pv_muxing_commit`
    /// (vc4_kms.c:376-378); the same function uses `2` for
    /// `VC4_ENCODER_TYPE_TXP1` (:380-382), for which this driver has no CRTC.
    pub const DSP1_TARGET_HDMI1: u32 = 0;

    /// MAX_REQS field shift. Mirrors `SCALER6_CONTROL_MAX_REQS_MASK = VC4_MASK(7, 4)` (vc4_regs.h:574).
    pub const MAX_REQS_SHIFT: u32 = 4;
    /// MAX_REQS field mask.
    pub const MAX_REQS_MASK: u32 = 0xf << MAX_REQS_SHIFT;

    /// Helper: compose `PF_LINES` value into the field.
    pub const fn pf_lines(n: u32) -> u32 {
        (n << PF_LINES_SHIFT) & PF_LINES_MASK
    }
    /// Helper: compose `MAX_REQS` value into the field.
    pub const fn max_reqs(n: u32) -> u32 {
        (n << MAX_REQS_SHIFT) & MAX_REQS_MASK
    }
    /// Helper: compose `DSP1_TARGET` value into the field. Mirrors
    /// `VC4_SET_FIELD(mux, SCALER6_CONTROL_DSP1_TARGET)` (vc4_kms.c:394).
    pub const fn dsp1_target(n: u32) -> u32 {
        (n << DSP1_TARGET_SHIFT) & DSP1_TARGET_MASK
    }
}

/// CSC-matrix data tables and register-offset helpers for BCM2712 C0 and D0
/// steppings. All hex coefficients are mirrored verbatim from
/// `drivers/gpu/drm/vc4/vc4_hvs.c`:2392-2500.
pub mod csc {
    // -----------------------------------------------------------------------
    // C0 stepping (GEN_6_C): CFC1 matrix bank
    // -----------------------------------------------------------------------

    /// One CSC entry for the C0 stepping: 3 rows by 5 cols of S2.22 fixed-point
    /// values (the comment in vc4_hvs.c:2394-2396 says "4 S2.22 multiplication
    /// factors, and 1 S9.15 additive element for each of 3 output components").
    /// Mirrored from `struct vc6_csc_coeff_entry` (vc4_hvs.c:2396–2398).
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct Vc6CCscEntry {
        /// `csc[row][col]`, row in 0..3, col in 0..5.
        pub csc: [[u32; 5]; 3],
    }

    /// C0 CSC coefficient table. Indexed `[range][encoding]`:
    /// - range 0 = `DRM_COLOR_YCBCR_LIMITED_RANGE` (= 0 in the C enum)
    /// - range 1 = `DRM_COLOR_YCBCR_FULL_RANGE`    (= 1)
    /// - encoding 0 = BT601, 1 = BT709, 2 = BT2020
    ///
    /// The C loop (`vc4_hvs.c:2527-2528`) uses `csc_coeffs[i/3][i%3]` for `i` in
    /// 0..6, which traverses range-major, encoding-minor, as in this layout.
    ///
    /// Values mirrored verbatim from `vc4_hvs.c`:2392-2439.
    pub const VC6_C_CSC_COEFFS: [[Vc6CCscEntry; 3]; 2] = [
        // [DRM_COLOR_YCBCR_LIMITED_RANGE]  (vc4_hvs.c:2402)
        [
            // [DRM_COLOR_YCBCR_BT601]  (vc4_hvs.c:2402)
            Vc6CCscEntry {
                csc: [
                    [0x004A8542, 0x0, 0x0066254A, 0x0, 0xFF908A0D],
                    [0x004A8542, 0xFFE6ED5D, 0xFFCBF856, 0x0, 0x0043C9A3],
                    [0x004A8542, 0x00811A54, 0x0, 0x0, 0xFF759502],
                ],
            },
            // [DRM_COLOR_YCBCR_BT709]  (vc4_hvs.c:2410)
            Vc6CCscEntry {
                csc: [
                    [0x004A8542, 0x0, 0x0072BC44, 0x0, 0xFF83F312],
                    [0x004A8542, 0xFFF25A22, 0xFFDDE4D0, 0x0, 0x00267064],
                    [0x004A8542, 0x00873197, 0x0, 0x0, 0xFF6F7DC0],
                ],
            },
            // [DRM_COLOR_YCBCR_BT2020]  (vc4_hvs.c:2417)
            Vc6CCscEntry {
                csc: [
                    [0x004A8542, 0x0, 0x006B4A17, 0x0, 0xFF8B653F],
                    [0x004A8542, 0xFFF402D9, 0xFFDDE4D0, 0x0, 0x0024C7AE],
                    [0x004A8542, 0x008912CC, 0x0, 0x0, 0xFF6D9C8B],
                ],
            },
        ],
        // [DRM_COLOR_YCBCR_FULL_RANGE]  (vc4_hvs.c:2425)
        [
            // [DRM_COLOR_YCBCR_BT601]  (vc4_hvs.c:2425)
            Vc6CCscEntry {
                csc: [
                    [0x00400000, 0x0, 0x0059BA5E, 0x0, 0xFFA645A1],
                    [0x00400000, 0xFFE9F9AC, 0xFFD24B97, 0x0, 0x0043BABB],
                    [0x00400000, 0x00716872, 0x0, 0x0, 0xFF8E978D],
                ],
            },
            // [DRM_COLOR_YCBCR_BT709]  (vc4_hvs.c:2433)
            Vc6CCscEntry {
                csc: [
                    [0x00400000, 0x0, 0x0064C985, 0x0, 0xFF9B367A],
                    [0x00400000, 0xFFF402E1, 0xFFE20A40, 0x0, 0x0029F2DE],
                    [0x00400000, 0x0076C226, 0x0, 0x0, 0xFF893DD9],
                ],
            },
            // [DRM_COLOR_YCBCR_BT2020]  (vc4_hvs.c:2440)
            Vc6CCscEntry {
                csc: [
                    [0x00400000, 0x0, 0x005E3F14, 0x0, 0xFFA1C0EB],
                    [0x00400000, 0xFFF577F6, 0xFFDB580F, 0x0, 0x002F2FFA],
                    [0x00400000, 0x007868DB, 0x0, 0x0, 0xFF879724],
                ],
            },
        ],
    ];

    // -----------------------------------------------------------------------
    // D0 stepping (GEN_6_D): PI_CMP CSC bank
    // -----------------------------------------------------------------------

    /// One CSC entry for the D0 stepping: 3 rows by 2 cols. The comment in
    /// vc4_hvs.c:2451-2452 describes a "3×3 matrix of signed 3p12 fixed-point
    /// values, signed 13-bit offset, and high/low clamp values".
    /// Mirrored from `struct vc6_d0_csc_coeff_entry` (vc4_hvs.c:2457–2459).
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct Vc6DCscEntry {
        /// `csc[row][col]`, row in 0..3, col in 0..2.
        /// row 0 = Red channel coefficients, row 1 = Green, row 2 = Blue.
        pub csc: [[u32; 2]; 3],
    }

    /// D0 CSC coefficient table. Same `[range][encoding]` layout as
    /// `VC6_C_CSC_COEFFS`. Mirrored verbatim from `vc4_hvs.c`:2453-2500.
    pub const VC6_D_CSC_COEFFS: [[Vc6DCscEntry; 3]; 2] = [
        // [DRM_COLOR_YCBCR_LIMITED_RANGE]  (vc4_hvs.c:2463)
        [
            // [DRM_COLOR_YCBCR_BT601]  (vc4_hvs.c:2463)
            Vc6DCscEntry {
                csc: [
                    [0x1f002543, 0x00003313],
                    [0x18002543, 0xf377e5fc],
                    [0x18002543, 0x408d0000],
                ],
            },
            // [DRM_COLOR_YCBCR_BT709]  (vc4_hvs.c:2471)
            Vc6DCscEntry {
                csc: [
                    [0x1f002543, 0x0000395e],
                    [0x18002543, 0xf92deef2],
                    [0x18002543, 0x43990000],
                ],
            },
            // [DRM_COLOR_YCBCR_BT2020]  (vc4_hvs.c:2478)
            Vc6DCscEntry {
                csc: [
                    [0x1f002543, 0x000035a0],
                    [0x18002543, 0xfa00eb20],
                    [0x18002543, 0x44800000],
                ],
            },
        ],
        // [DRM_COLOR_YCBCR_FULL_RANGE]  (vc4_hvs.c:2486)
        [
            // [DRM_COLOR_YCBCR_BT601]  (vc4_hvs.c:2486)
            Vc6DCscEntry {
                csc: [
                    [0x00002000, 0x00002cdd],
                    [0x18002000, 0xf4fde926],
                    [0x18002000, 0x38b40000],
                ],
            },
            // [DRM_COLOR_YCBCR_BT709]  (vc4_hvs.c:2494)
            Vc6DCscEntry {
                csc: [
                    [0x00002000, 0x00003265],
                    [0x18002000, 0xfa01f105],
                    [0x18002000, 0x3b610000],
                ],
            },
            // [DRM_COLOR_YCBCR_BT2020]  (vc4_hvs.c:2501)
            Vc6DCscEntry {
                csc: [
                    [0x00002000, 0x00002f30],
                    [0x18002000, 0xfabcedb7],
                    [0x18002000, 0x3c340000],
                ],
            },
        ],
    ];

    // -----------------------------------------------------------------------
    // C0: CFC1 per-matrix register offsets
    //
    // C macros (vc4_hvs.c:2365–2380):
    //   CFC1_N_NL_CSC_CTRL(x) = 0xa000 + x * 0x3000
    //   CFC1_N_MA_CSC_COEFF_C{row}{col}(x):
    //     row=0: C00=0xa008, C01=0xa00c, C02=0xa010, C03=0xa014, C04=0xa018
    //     row=1: C10=0xa01c, C11=0xa020, C12=0xa024, C13=0xa028, C14=0xa02c
    //     row=2: C20=0xa030, C21=0xa034, C22=0xa038, C23=0xa03c, C24=0xa040
    //   All with stride x * 0x3000.
    // -----------------------------------------------------------------------

    /// Base offset for slot 0, row 0, col 0 of the CFC1 coefficient bank.
    /// Mirrors `CFC1_N_MA_CSC_COEFF_C00(0) = 0xa008` (vc4_hvs.c:2367).
    pub const CFC1_MA_CSC_BASE: usize = 0xa008;

    /// Stride between consecutive `col` registers within one row.
    /// `C01 - C00 = 0xa00c - 0xa008 = 4` bytes.
    pub const CFC1_MA_CSC_COL_STRIDE: usize = 0x4;

    /// Stride between consecutive `row` groups (within one slot).
    /// `C10 - C00 = 0xa01c - 0xa008 = 0x14` bytes (5 cols of 4 bytes).
    pub const CFC1_MA_CSC_ROW_STRIDE: usize = 0x14;

    /// Stride between consecutive matrix slots (one slot = one `i` in 0..6).
    /// `CFC1_N_MA_CSC_COEFF_C00(1) - CFC1_N_MA_CSC_COEFF_C00(0) = 0x3000`.
    pub const CFC1_MA_CSC_SLOT_STRIDE: usize = 0x3000;

    /// Offset of `CFC1_N_NL_CSC_CTRL(x)`, the "nonlinear CSC control"
    /// register written with `BIT(15)` after each matrix. Base 0xa000,
    /// stride 0x3000 (vc4_hvs.c:2366).
    pub const CFC1_NL_CSC_CTRL_BASE: usize = 0xa000;

    /// Per-slot, per-row, per-col offset for `CFC1_N_MA_CSC_COEFF_C{row}{col}(idx)`.
    /// Mirrors the C macro family at vc4_hvs.c:2367–2381.
    /// `idx` selects the CSC slot (0..6), `row` in 0..3, `col` in 0..5.
    pub const fn cfc1_n_ma_csc_coeff_c(row: usize, col: usize, idx: usize) -> usize {
        CFC1_MA_CSC_BASE
            + idx * CFC1_MA_CSC_SLOT_STRIDE
            + row * CFC1_MA_CSC_ROW_STRIDE
            + col * CFC1_MA_CSC_COL_STRIDE
    }

    /// Offset of `CFC1_N_NL_CSC_CTRL(idx)` for slot `idx` (0..6).
    pub const fn cfc1_n_nl_csc_ctrl(idx: usize) -> usize {
        CFC1_NL_CSC_CTRL_BASE + idx * CFC1_MA_CSC_SLOT_STRIDE
    }

    /// Bit written to `CFC1_N_NL_CSC_CTRL` after each C0 matrix.
    /// Mirrors `BIT(15)` in vc4_hvs.c:2548.
    pub const CFC1_N_NL_CSC_CTRL_BIT15: u32 = 1 << 15;

    // -----------------------------------------------------------------------
    // D0: PI_CMP per-matrix register offsets
    //
    // C macros (vc4_hvs.c:2382–2391):
    //   SCALER_PI_CMP_CSC_RED0(x)        = 0x200 + x*0x40
    //   SCALER_PI_CMP_CSC_RED1(x)        = 0x204 + x*0x40
    //   SCALER_PI_CMP_CSC_RED_CLAMP(x)   = 0x208 + x*0x40
    //   SCALER_PI_CMP_CSC_CFG(x)         = 0x20c + x*0x40
    //   SCALER_PI_CMP_CSC_GREEN0(x)      = 0x210 + x*0x40
    //   SCALER_PI_CMP_CSC_GREEN1(x)      = 0x214 + x*0x40
    //   SCALER_PI_CMP_CSC_GREEN_CLAMP(x) = 0x218 + x*0x40
    //   SCALER_PI_CMP_CSC_BLUE0(x)       = 0x220 + x*0x40
    //   SCALER_PI_CMP_CSC_BLUE1(x)       = 0x224 + x*0x40
    //   SCALER_PI_CMP_CSC_BLUE_CLAMP(x)  = 0x228 + x*0x40
    // -----------------------------------------------------------------------

    /// Stride between consecutive D0 CSC slots. `0x40` per vc4_hvs.c:2383.
    pub const PI_CMP_CSC_SLOT_STRIDE: usize = 0x40;

    /// Base offset for `SCALER_PI_CMP_CSC_RED0(0)`.  vc4_hvs.c:2383.
    pub const PI_CMP_CSC_RED0_BASE: usize = 0x200;
    /// Base offset for `SCALER_PI_CMP_CSC_RED1(0)`.  vc4_hvs.c:2384.
    pub const PI_CMP_CSC_RED1_BASE: usize = 0x204;
    /// Base offset for `SCALER_PI_CMP_CSC_RED_CLAMP(0)`.  vc4_hvs.c:2385.
    pub const PI_CMP_CSC_RED_CLAMP_BASE: usize = 0x208;
    /// Base offset for `SCALER_PI_CMP_CSC_CFG(0)`.  vc4_hvs.c:2386.
    pub const PI_CMP_CSC_CFG_BASE: usize = 0x20c;
    /// Base offset for `SCALER_PI_CMP_CSC_GREEN0(0)`.  vc4_hvs.c:2387.
    pub const PI_CMP_CSC_GREEN0_BASE: usize = 0x210;
    /// Base offset for `SCALER_PI_CMP_CSC_GREEN1(0)`.  vc4_hvs.c:2387.
    pub const PI_CMP_CSC_GREEN1_BASE: usize = 0x214;
    /// Base offset for `SCALER_PI_CMP_CSC_GREEN_CLAMP(0)`.  vc4_hvs.c:2388.
    pub const PI_CMP_CSC_GREEN_CLAMP_BASE: usize = 0x218;
    /// Base offset for `SCALER_PI_CMP_CSC_BLUE0(0)`.  vc4_hvs.c:2390.
    pub const PI_CMP_CSC_BLUE0_BASE: usize = 0x220;
    /// Base offset for `SCALER_PI_CMP_CSC_BLUE1(0)`.  vc4_hvs.c:2390.
    pub const PI_CMP_CSC_BLUE1_BASE: usize = 0x224;
    /// Base offset for `SCALER_PI_CMP_CSC_BLUE_CLAMP(0)`.  vc4_hvs.c:2391.
    pub const PI_CMP_CSC_BLUE_CLAMP_BASE: usize = 0x228;

    /// Default value written to every `SCALER_PI_CMP_CSC_*_CLAMP` register.
    /// Mirrors literal `0xfff00000` in vc4_hvs.c:2555, :2559, :2562.
    pub const PI_CMP_CSC_CLAMP_DEFAULT: u32 = 0xfff00000;

    /// Default value written to every `SCALER_PI_CMP_CSC_CFG` register.
    /// Mirrors literal `1` in vc4_hvs.c:2556.
    pub const PI_CMP_CSC_CFG_DEFAULT: u32 = 0x1;
}

/// MMIO offset of the HVS display-list RAM within the HVS MMIO bank.
/// Mirrors `#define SCALER5_DLIST_START 0x00004000` (vc4_regs.h:557).
/// The flush writes the staged words there.
pub const SCALER5_DLIST_START: usize = 0x4000;

/// Scaling filter kernel constants and the coefficient packers.
///
/// The HVS PPF is a 4-tap filter with 64 phases, of which 8 key phases are
/// stored: 32 signed-9-bit coefficients packed 3 per dword (at bits 0, 9, 18)
/// into `VC4_KERNEL_DWORDS = 11` dwords (`vc4_hvs.c:510-543`). The table holds all 11 words and the
/// upload copies them verbatim (`:486-487`).
pub mod filter {
    /// Dwords one kernel occupies in dlist RAM. Mirrors
    /// `#define VC4_KERNEL_DWORDS 11` (`vc4_hvs.c:543`).
    pub const KERNEL_DWORDS: usize = 11;

    /// Coefficients in one kernel: 4 taps x 8 key phases
    /// (`vc4_hvs.c:510-513`, the 32 arguments of `VC4_KERNEL`, `:519-521`).
    pub const KERNEL_COEFFS: usize = 32;

    /// Coefficients given for a linear-phase kernel: the first half of the
    /// symmetric 32 (`VC4_LINEAR_PHASE_KERNEL(c0..c15)`, `vc4_hvs.c:537-538`).
    pub const LINEAR_PHASE_KERNEL_COEFFS: usize = KERNEL_COEFFS / 2;

    /// Width mask of one packed coefficient: `& 0x1ff` in
    /// `VC4_PPF_FILTER_WORD` (`vc4_hvs.c:505-508`), 9-bit two's complement.
    pub const COEFF_MASK: u32 = 0x1ff;

    /// Bit position of the second coefficient in a filter word (`<< 9`,
    /// `vc4_hvs.c:507`).
    pub const COEFF1_SHIFT: u32 = 9;

    /// Bit position of the third coefficient in a filter word (`<< 18`,
    /// `vc4_hvs.c:508`).
    pub const COEFF2_SHIFT: u32 = 18;

    /// Mitchell-Netravali (B=1/3, C=1/3), tabulated at the key phases the
    /// hardware uses, so not linear phase. Mirrors
    /// `mitchell_netravali_1_3_1_3_kernel` (`vc4_hvs.c:552-556`).
    pub const KERNEL_MITCHELL_NETRAVALI: [u32; KERNEL_DWORDS] = pack_kernel([
        0, -1, -4, -7, -9, -9, -6, 1, 14, 36, 66, 101, 137, 171, 200, 220, 228, 220, 200, 171, 137,
        101, 66, 36, 14, 1, -6, -9, -9, -7, -4, -1,
    ]);

    /// Nearest-neighbour filter kernel: picks the closest pixel without
    /// interpolation. Mirrors `nearest_neighbour_kernel` (`vc4_hvs.c:557-559`).
    pub const KERNEL_NEAREST_NEIGHBOUR: [u32; KERNEL_DWORDS] =
        pack_linear_phase_kernel([0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 255, 255, 255, 255]);

    /// `VC4_PPF_FILTER_WORD(c0, c1, c2)` (`vc4_hvs.c:505-508`).
    pub const fn filter_word(c0: i16, c1: i16, c2: i16) -> u32 {
        ((c0 as u32) & COEFF_MASK)
            | (((c1 as u32) & COEFF_MASK) << COEFF1_SHIFT)
            | (((c2 as u32) & COEFF_MASK) << COEFF2_SHIFT)
    }

    /// Pack 32 coefficients into the 11-dword kernel. Mirrors
    /// `VC4_KERNEL(c0..c31)` (`vc4_hvs.c:519-532`): coefficients 0-16
    /// going up, a pad, then 17-31 going down and reversed within the dwords.
    pub const fn pack_kernel(c: [i16; KERNEL_COEFFS]) -> [u32; KERNEL_DWORDS] {
        [
            filter_word(c[0], c[1], c[2]),
            filter_word(c[3], c[4], c[5]),
            filter_word(c[6], c[7], c[8]),
            filter_word(c[9], c[10], c[11]),
            filter_word(c[12], c[13], c[14]),
            filter_word(c[15], c[16], 0),
            filter_word(c[19], c[18], c[17]),
            filter_word(c[22], c[21], c[20]),
            filter_word(c[25], c[24], c[23]),
            filter_word(c[28], c[27], c[26]),
            filter_word(c[31], c[30], c[29]),
        ]
    }

    /// Pack a linear-phase kernel from its first 16 coefficients. Mirrors
    /// `VC4_LINEAR_PHASE_KERNEL(c0..c15)` (`vc4_hvs.c:537-541`), which is
    /// `VC4_KERNEL(c0..c15, c15, c14, …, c0)`: symmetric at the 15/16 boundary.
    pub const fn pack_linear_phase_kernel(
        h: [i16; LINEAR_PHASE_KERNEL_COEFFS],
    ) -> [u32; KERNEL_DWORDS] {
        let mut c = [0i16; KERNEL_COEFFS];
        let mut i = 0;
        while i < LINEAR_PHASE_KERNEL_COEFFS {
            c[i] = h[i];
            c[KERNEL_COEFFS - 1 - i] = h[i];
            i += 1;
        }
        pack_kernel(c)
    }
}

/// HVS6 dlist word field layout: mirrors the SCALER6_CTL0/POS0/CTL2/POS1/
/// POS2/PTR0/PTR2 #defines in vc4_regs.h:1442-1499, plus TPZ/PPF
/// scaler register fields (vc4_regs.h:1392-1414).
///
/// Each sub-module holds `*_MASK` (the full bitmask at position), `*_SHIFT`
/// (LSB position for field packing), and named values where the C source
/// defines them. All numeric literals are derived from `VC4_MASK(high, low)`
/// i.e. `GENMASK(high, low)`.
pub mod dlist {
    /// CTL0: dlist Control Word 0 (vc4_regs.h:1442-1460).
    pub mod ctl0 {
        /// END sentinel (bit 31). vc4_regs.h:1442.
        /// `SCALER6_CTL0_END = BIT(31)`.
        pub const END: u32 = 1 << 31;
        /// VALID bit (bit 30). vc4_regs.h:1443.
        /// `SCALER6_CTL0_VALID = BIT(30)`.
        pub const VALID: u32 = 1 << 30;
        /// NEXT field mask (bits 29:24). vc4_regs.h:1444.
        /// `SCALER6_CTL0_NEXT_MASK = VC4_MASK(29, 24) = 0x3F000000`.
        pub const NEXT_MASK: u32 = 0x3F00_0000;
        /// LSB of the NEXT field. vc4_regs.h:1444.
        pub const NEXT_SHIFT: u32 = 24;
        /// RGB_TRANS bit (bit 23). vc4_regs.h:1445.
        pub const RGB_TRANS: u32 = 1 << 23;
        /// ADDR_MODE field mask (bits 22:20). vc4_regs.h:1446.
        /// `SCALER6_CTL0_ADDR_MODE_MASK = VC4_MASK(22, 20) = 0x00700000`.
        pub const ADDR_MODE_MASK: u32 = 0x0070_0000;
        /// LSB of the ADDR_MODE field. vc4_regs.h:1446.
        pub const ADDR_MODE_SHIFT: u32 = 20;
        /// Linear tiling mode. vc4_regs.h:1447. `SCALER6_CTL0_ADDR_MODE_LINEAR = 0`.
        pub const ADDR_MODE_LINEAR: u32 = 0;
        /// 128-byte tiled mode. vc4_regs.h:1448.
        pub const ADDR_MODE_128B: u32 = 1;
        /// 256-byte tiled mode. vc4_regs.h:1449.
        pub const ADDR_MODE_256B: u32 = 2;
        /// Map-8 mode. vc4_regs.h:1450.
        pub const ADDR_MODE_MAP8: u32 = 3;
        /// UIF tiled mode. vc4_regs.h:1451.
        pub const ADDR_MODE_UIF: u32 = 4;
        /// ALPHA_MASK field mask (bits 19:18). vc4_regs.h:1453.
        /// `SCALER6_CTL0_ALPHA_MASK_MASK = VC4_MASK(19, 18) = 0x000C0000`.
        pub const ALPHA_MASK_MASK: u32 = 0x000C_0000;
        /// LSB of the ALPHA_MASK field. vc4_regs.h:1453.
        pub const ALPHA_MASK_SHIFT: u32 = 18;
        /// No alpha mask (use per-pixel alpha). vc4_regs.h:1454.
        /// `SCALER6_CTL0_ALPHA_MASK_NONE = 0`.
        pub const ALPHA_MASK_NONE: u32 = 0;
        /// Fixed-alpha mask for D0 stepping (ignore per-pixel alpha channel).
        /// vc4_regs.h:1455. `SCALER6D_CTL0_ALPHA_MASK_FIXED = 3`.
        pub const ALPHA_MASK_FIXED_D: u32 = 3;
        /// UNITY bit (bit 15): unity-scaled plane, no scaling words follow.
        /// vc4_regs.h:1456. `SCALER6_CTL0_UNITY = BIT(15)`.
        pub const UNITY: u32 = 1 << 15;
        /// ORDERRGBA field mask (bits 14:13). vc4_regs.h:1457.
        /// `SCALER6_CTL0_ORDERRGBA_MASK = VC4_MASK(14, 13) = 0x00006000`.
        pub const ORDERRGBA_MASK: u32 = 0x0000_6000;
        /// LSB of the ORDERRGBA field. vc4_regs.h:1457.
        pub const ORDERRGBA_SHIFT: u32 = 13;
        /// SCL1_MODE field mask (bits 10:8). vc4_regs.h:1458.
        /// `SCALER6_CTL0_SCL1_MODE_MASK = VC4_MASK(10, 8) = 0x00000700`.
        pub const SCL1_MODE_MASK: u32 = 0x0000_0700;
        /// LSB of the SCL1_MODE field. vc4_regs.h:1458.
        pub const SCL1_MODE_SHIFT: u32 = 8;
        /// SCL0_MODE field mask (bits 7:5). vc4_regs.h:1459.
        /// `SCALER6_CTL0_SCL0_MODE_MASK = VC4_MASK(7, 5) = 0x000000E0`.
        pub const SCL0_MODE_MASK: u32 = 0x0000_00E0;
        /// LSB of the SCL0_MODE field. vc4_regs.h:1459.
        pub const SCL0_MODE_SHIFT: u32 = 5;
        /// PIXEL_FORMAT field mask (bits 4:0). vc4_regs.h:1460.
        /// `SCALER6_CTL0_PIXEL_FORMAT_MASK = VC4_MASK(4, 0) = 0x0000001F`.
        pub const PIXEL_FORMAT_MASK: u32 = 0x0000_001F;
        /// LSB of the PIXEL_FORMAT field. vc4_regs.h:1460.
        pub const PIXEL_FORMAT_SHIFT: u32 = 0;
        /// SCL_MODE value for no scaling (unity). Used by `vc4_get_scl_field`
        /// default arm (vc4_plane.c:517-522).
        pub const SCL_MODE_NONE: u32 = 0;
    }

    /// POS0: Position Word 0 (vc4_regs.h:1462-1464).
    pub mod pos0 {
        /// START_Y field mask (bits 28:16). vc4_regs.h:1462.
        /// `SCALER6_POS0_START_Y_MASK = VC4_MASK(28, 16) = 0x1FFF0000`.
        pub const START_Y_MASK: u32 = 0x1FFF_0000;
        /// LSB of the START_Y field. vc4_regs.h:1462.
        pub const START_Y_SHIFT: u32 = 16;
        /// HFLIP bit (bit 15). vc4_regs.h:1463. `SCALER6_POS0_HFLIP = BIT(15)`.
        pub const HFLIP: u32 = 1 << 15;
        /// START_X field mask (bits 12:0). vc4_regs.h:1464.
        /// `SCALER6_POS0_START_X_MASK = VC4_MASK(12, 0) = 0x00001FFF`.
        pub const START_X_MASK: u32 = 0x0000_1FFF;
        /// LSB of the START_X field. vc4_regs.h:1464.
        pub const START_X_SHIFT: u32 = 0;
    }

    /// CTL2: Control Word 2, alpha and CSC (vc4_regs.h:1466-1472 and the `SCALER5_CTL2_*` values at
    /// :1277-1296; VC6 reuses the SCALER5 alpha constants).
    pub mod ctl2 {
        /// ALPHA_MODE field mask (bits 31:30). vc4_regs.h:1466, :1277.
        /// `VC4_MASK(31, 30) = 0xC0000000`.
        pub const ALPHA_MODE_MASK: u32 = 0xC000_0000;
        /// LSB of the ALPHA_MODE field. vc4_regs.h:1466.
        pub const ALPHA_MODE_SHIFT: u32 = 30;
        /// Pipeline alpha mode (per-pixel). vc4_regs.h:1279.
        pub const ALPHA_MODE_PIPELINE: u32 = 0;
        /// Fixed alpha mode. vc4_regs.h:1280.
        pub const ALPHA_MODE_FIXED: u32 = 1;
        /// ALPHA_PREMULT bit (bit 29). vc4_regs.h:1467, :1284.
        /// `SCALER6_CTL2_ALPHA_PREMULT = BIT(29)`.
        pub const ALPHA_PREMULT: u32 = 1 << 29;
        /// ALPHA_MIX bit (bit 28). vc4_regs.h:1468.
        /// Mix per-pixel alpha with global plane alpha.
        pub const ALPHA_MIX: u32 = 1 << 28;
        /// BFG bit (bit 26). vc4_regs.h:1469.
        pub const BFG: u32 = 1 << 26;
        /// CSC enable bit for C0 stepping (bit 25). vc4_regs.h:1470.
        /// `SCALER6C_CTL2_CSC_ENABLE = BIT(25)`.
        pub const CSC_ENABLE_C: u32 = 1 << 25;
        /// BRCM_CFC_CONTROL field mask for C0 stepping (bits 18:16). vc4_regs.h:1471.
        /// `SCALER6C_CTL2_BRCM_CFC_CONTROL_MASK = VC4_MASK(18, 16) = 0x00070000`.
        pub const CFC_CONTROL_C_MASK: u32 = 0x0007_0000;
        /// LSB of the BRCM_CFC_CONTROL field for C0 stepping. vc4_regs.h:1471.
        pub const CFC_CONTROL_C_SHIFT: u32 = 16;
        /// CSC enable bit for D0 stepping (bit 19). vc4_regs.h:1298.
        /// `SCALER6D_CTL2_CSC_ENABLE = BIT(19)`.
        pub const CSC_ENABLE_D: u32 = 1 << 19;
        /// BRCM_CFC_CONTROL field mask for D0 stepping (bits 22:20). vc4_regs.h:1299.
        /// `SCALER6D_CTL2_BRCM_CFC_CONTROL_MASK = VC4_MASK(22, 20) = 0x00700000`.
        pub const CFC_CONTROL_D_MASK: u32 = 0x0070_0000;
        /// LSB of the BRCM_CFC_CONTROL field for D0 stepping. vc4_regs.h:1299.
        pub const CFC_CONTROL_D_SHIFT: u32 = 20;
        /// ALPHA field mask (bits 15:4). vc4_regs.h:1472, :1295.
        /// `SCALER6_CTL2_ALPHA_MASK = VC4_MASK(15, 4) = 0x0000FFF0`.
        pub const ALPHA_MASK: u32 = 0x0000_FFF0;
        /// LSB of the ALPHA field. vc4_regs.h:1472, :1296.
        pub const ALPHA_SHIFT: u32 = 4;
    }

    /// POS1: Scaled Destination Dimensions (vc4_regs.h:1474-1475).
    /// Written only when `is_unity == false`.
    pub mod pos1 {
        /// SCL_LINES field mask (bits 28:16). vc4_regs.h:1474.
        /// `SCALER6_POS1_SCL_LINES_MASK = VC4_MASK(28, 16) = 0x1FFF0000`.
        pub const SCL_LINES_MASK: u32 = 0x1FFF_0000;
        /// LSB of the SCL_LINES field. vc4_regs.h:1474.
        pub const SCL_LINES_SHIFT: u32 = 16;
        /// SCL_WIDTH field mask (bits 12:0). vc4_regs.h:1475.
        /// `SCALER6_POS1_SCL_WIDTH_MASK = VC4_MASK(12, 0) = 0x00001FFF`.
        pub const SCL_WIDTH_MASK: u32 = 0x0000_1FFF;
        /// LSB of the SCL_WIDTH field. vc4_regs.h:1475.
        pub const SCL_WIDTH_SHIFT: u32 = 0;
    }

    /// POS2: Source Image Size (vc4_regs.h:1477-1478).
    pub mod pos2 {
        /// SRC_LINES field mask (bits 28:16). vc4_regs.h:1477.
        /// `SCALER6_POS2_SRC_LINES_MASK = VC4_MASK(28, 16) = 0x1FFF0000`.
        pub const SRC_LINES_MASK: u32 = 0x1FFF_0000;
        /// LSB of the SRC_LINES field. vc4_regs.h:1477.
        pub const SRC_LINES_SHIFT: u32 = 16;
        /// SRC_WIDTH field mask (bits 12:0). vc4_regs.h:1478.
        /// `SCALER6_POS2_SRC_WIDTH_MASK = VC4_MASK(12, 0) = 0x00001FFF`.
        pub const SRC_WIDTH_MASK: u32 = 0x0000_1FFF;
        /// LSB of the SRC_WIDTH field. vc4_regs.h:1478.
        pub const SRC_WIDTH_SHIFT: u32 = 0;
    }

    /// PTR0: Pointer Word 0 (vc4_regs.h:1480-1488).
    pub mod ptr0 {
        /// VFLIP bit (bit 31). vc4_regs.h:1480. `SCALER6_PTR0_VFLIP = BIT(31)`.
        pub const VFLIP: u32 = 1 << 31;
        /// UPM_BASE field mask (bits 28:16). vc4_regs.h:1481.
        /// `SCALER6_PTR0_UPM_BASE_MASK = VC4_MASK(28, 16) = 0x1FFF0000`.
        pub const UPM_BASE_MASK: u32 = 0x1FFF_0000;
        /// LSB of the UPM_BASE field. vc4_regs.h:1481.
        pub const UPM_BASE_SHIFT: u32 = 16;
        /// UPM_HANDLE field mask (bits 14:10). vc4_regs.h:1482.
        /// `SCALER6_PTR0_UPM_HANDLE_MASK = VC4_MASK(14, 10) = 0x00007C00`.
        pub const UPM_HANDLE_MASK: u32 = 0x0000_7C00;
        /// LSB of the UPM_HANDLE field. vc4_regs.h:1482.
        pub const UPM_HANDLE_SHIFT: u32 = 10;
        /// UPM_BUFF_SIZE field mask (bits 9:8). vc4_regs.h:1483.
        /// `SCALER6_PTR0_UPM_BUFF_SIZE_MASK = VC4_MASK(9, 8) = 0x00000300`.
        pub const UPM_BUFF_SIZE_MASK: u32 = 0x0000_0300;
        /// LSB of the UPM_BUFF_SIZE field. vc4_regs.h:1483.
        pub const UPM_BUFF_SIZE_SHIFT: u32 = 8;
        /// UPM_BUFF_SIZE field value for the 2-line buffer size. vc4_regs.h:1487.
        /// `SCALER6_PTR0_UPM_BUFF_SIZE_2_LINES = 0`.
        pub const UPM_BUFF_SIZE_2_LINES: u32 = 0;
        /// UPPER_ADDR field mask (bits 7:0). vc4_regs.h:1488.
        /// `SCALER6_PTR0_UPPER_ADDR_MASK = VC4_MASK(7, 0) = 0x000000FF`.
        pub const UPPER_ADDR_MASK: u32 = 0x0000_00FF;
        /// LSB of the UPPER_ADDR field. vc4_regs.h:1488.
        pub const UPPER_ADDR_SHIFT: u32 = 0;
    }

    /// PTR2: Pointer Word 2 / pitch (vc4_regs.h:1490-1499).
    pub mod ptr2 {
        /// PITCH field mask (bits 16:0). vc4_regs.h:1498.
        /// `SCALER6_PTR2_PITCH_MASK = VC4_MASK(16, 0) = 0x0001FFFF`.
        pub const PITCH_MASK: u32 = 0x0001_FFFF;
        /// LSB of the PITCH field. vc4_regs.h:1498.
        pub const PITCH_SHIFT: u32 = 0;
        /// FETCH_COUNT field mask (bits 26:16). vc4_regs.h:1499.
        /// `SCALER6_PTR2_FETCH_COUNT_MASK = VC4_MASK(26, 16) = 0x07FF0000`.
        /// Used by SAND tiling: fetch_count - 1 packed into this field.
        pub const FETCH_COUNT_MASK: u32 = 0x07FF_0000;
        /// LSB of the FETCH_COUNT field. vc4_regs.h:1499.
        pub const FETCH_COUNT_SHIFT: u32 = 16;
        /// LSKIP field mask (bits 26:24). vc4_regs.h:1497.
        /// `SCALER6_PTR2_LSKIP_MASK = VC4_MASK(26, 24) = 0x07000000`.
        pub const LSKIP_MASK: u32 = 0x0700_0000;
        /// Tiled-layout LSKIP field mask (bits 31:29). vc4_regs.h:1501.
        /// `SCALER6_PTR2_TILE_LSKIP_MASK = VC4_MASK(31, 29) = 0xE0000000`.
        /// A SAND word lays out differently from a raster one: this field,
        /// not [`LSKIP_MASK`], carries `vdownsample - 1` (vc4_plane.c:2223-2224).
        pub const TILE_LSKIP_MASK: u32 = 0xE000_0000;
        /// LSB of the tiled LSKIP field. vc4_regs.h:1501.
        pub const TILE_LSKIP_SHIFT: u32 = 29;
        /// ALPHA_OFFS field mask (bits 29:27). vc4_regs.h:1496.
        pub const ALPHA_OFFS_MASK: u32 = 0x3800_0000;
        /// ALPHA_ORDER field mask (bit 30). vc4_regs.h:1493.
        pub const ALPHA_ORDER_MASK: u32 = 0x4000_0000;
        /// ALPHA_BPP field mask (bit 31). vc4_regs.h:1490.
        pub const ALPHA_BPP_MASK: u32 = 0x8000_0000;
    }

    /// The SAND arm of `vc6_plane_mode_set` (vc4_plane.c:2126-2227).
    pub mod sand {
        /// `tile_width` of a 128-byte SAND column: SAND128 and every P030
        /// source (vc4_plane.c:2143, :2150).
        pub const TILE_WIDTH_128B: u32 = 128;
        /// `tile_width` of a 256-byte SAND column (vc4_plane.c:2154).
        pub const TILE_WIDTH_256B: u32 = 256;
        /// `components_per_word` of an 8-bit SAND source (vc4_plane.c:2161).
        pub const COMPONENTS_PER_WORD: u32 = 32;
        /// `components_per_word` of P030 (vc4_plane.c:2161).
        pub const COMPONENTS_PER_WORD_P030: u32 = 24;
    }

    /// Hardcoded value of Position Word 3 (context word). Mirrors literal
    /// `0xc0c0c0c0` at vc4_plane.c:2292. Its meaning is not documented.
    pub const POS3_CONTEXT: u32 = 0xc0c0c0c0;

    /// Minimum number of dlist words for a unity-scaled single-plane RGB entry.
    /// Words: CTL0 + POS0 + CTL2 + POS2 + POS3 + PTR0 + PTR1 + PTR2 + END = 9.
    /// Derived from vc4_plane.c:2146–2299 skipping POS1 (unity) and LBM/scaling
    /// block (unity and not YUV).
    pub const MIN_WORDS_UNITY_RGB: usize = 9;

    /// Binary point of the DRM 16.16 source rectangle (`drm_plane_state.src`,
    /// include/drm/drm_plane.h). Upstream writes it as the literal `16` in
    /// `fb->width << 16` / `fb->height << 16` (vc4_plane.c:2029-2043).
    pub const SRC_FIXED_POINT_SHIFT: u32 = 16;

    /// Sub-pixel half of a 16.16 source coordinate. Upstream's literal
    /// `& 0xffff` in the fractional-edge tests (vc4_plane.c:2029-2043).
    pub const SRC_FRACTION_MASK: u32 = (1 << SRC_FIXED_POINT_SHIFT) - 1;

    // ─── Scaling field layouts ──────────────────────────────────

    /// SCL_MODE encoding for the `SCALER6_CTL0_SCL{0,1}_MODE` fields.
    /// Values mirror `SCALER_CTL0_SCL_H_*` from vc4_regs.h:1241–1248.
    pub mod scl {
        /// H=PPF, V=PPF. vc4_regs.h:1241.
        pub const H_PPF_V_PPF: u32 = 0;
        /// H=TPZ, V=PPF. vc4_regs.h:1242.
        pub const H_TPZ_V_PPF: u32 = 1;
        /// H=PPF, V=TPZ. vc4_regs.h:1243.
        pub const H_PPF_V_TPZ: u32 = 2;
        /// H=TPZ, V=TPZ. vc4_regs.h:1244.
        pub const H_TPZ_V_TPZ: u32 = 3;
        /// H=PPF, V=None. vc4_regs.h:1245.
        pub const H_PPF_V_NONE: u32 = 4;
        /// H=None, V=PPF. vc4_regs.h:1246.
        pub const H_NONE_V_PPF: u32 = 5;
        /// H=None, V=TPZ. vc4_regs.h:1247.
        pub const H_NONE_V_TPZ: u32 = 6;
        /// H=TPZ, V=None. vc4_regs.h:1248.
        pub const H_TPZ_V_NONE: u32 = 7;
    }

    /// TPZ: Trapezoidal scaler words 0 and 1 (vc4_regs.h:1392-1398).
    pub mod tpz {
        /// SCALE field mask (bits 28:8).
        /// `SCALER_TPZ0_SCALE_MASK = VC4_MASK(28, 8) = 0x1FFFFF00`.
        pub const SCALE_MASK: u32 = 0x1FFF_FF00;
        /// LSB of the SCALE field. vc4_regs.h:1394.
        pub const SCALE_SHIFT: u32 = 8;
        /// IPHASE field mask (bits 7:0).
        /// `SCALER_TPZ0_IPHASE_MASK = VC4_MASK(7, 0) = 0x000000FF`.
        pub const IPHASE_MASK: u32 = 0x0000_00FF;
        /// LSB of the IPHASE field. vc4_regs.h:1396.
        pub const IPHASE_SHIFT: u32 = 0;
        /// RECIP field mask for TPZ word 1 (bits 15:0).
        /// `SCALER_TPZ1_RECIP_MASK = VC4_MASK(15, 0) = 0x0000FFFF`.
        pub const RECIP_MASK: u32 = 0x0000_FFFF;
        /// LSB of the RECIP field. vc4_regs.h:1398.
        pub const RECIP_SHIFT: u32 = 0;
    }

    /// PPF: Polyphase filter word (vc4_regs.h:1403-1414).
    pub mod ppf {
        /// NOINTERP bit (bit 31): skip interpolating coefficients to 64 phases.
        /// Required for nearest neighbour. vc4_regs.h:1403.
        pub const NOINTERP: u32 = 1 << 31;
        /// AGC bit (bit 30): replace highest coefficient to make all 4 sum to unity.
        /// vc4_regs.h:1407.
        pub const AGC: u32 = 1 << 30;
        /// SCALE field mask (bits 24:8).
        /// `SCALER_PPF_SCALE_MASK = VC4_MASK(24, 8) = 0x01FFFF00`.
        pub const SCALE_MASK: u32 = 0x01FF_FF00;
        /// LSB of the SCALE field. vc4_regs.h:1409.
        pub const SCALE_SHIFT: u32 = 8;
        /// IPHASE field mask (bits 6:0).
        /// `SCALER_PPF_IPHASE_MASK = VC4_MASK(6, 0) = 0x0000007F`.
        pub const IPHASE_MASK: u32 = 0x0000_007F;
        /// LSB of the IPHASE field. vc4_regs.h:1411.
        pub const IPHASE_SHIFT: u32 = 0;
        /// KERNEL_OFFSET field mask (bits 13:0).
        /// `SCALER_PPF_KERNEL_OFFSET_MASK = VC4_MASK(13, 0) = 0x00003FFF`.
        pub const KERNEL_OFFSET_MASK: u32 = 0x0000_3FFF;
        /// LSB of the KERNEL_OFFSET field. vc4_regs.h:1414.
        pub const KERNEL_OFFSET_SHIFT: u32 = 0;
        /// Phase magnitude bits. Mirrors `#define PHASE_BITS 6` at vc4_plane.c:723.
        pub const PHASE_BITS: u32 = 6;
        /// Fraction bits of the 16.16 sizes and offsets `vc4_write_ppf` reads: the `16` of
        /// `>> (16 - PHASE_BITS)` and of `0x10000` (vc4_plane.c:753-754, :770); `17 - PHASE_BITS`
        /// (:763) is one more.
        pub const SRC_FRAC_BITS: u32 = 16;
        /// The subsampling factor `vc4_write_ppf` shifts for:
        /// `sub_shift = subsample == 2 ? 1 : 0` (vc4_plane.c:730).
        pub const SUBSAMPLE_HALVED: u32 = 2;
    }
}

// -----------------------------------------------------------------------
// Per-channel BGND register addresses, C0 stepping (VC4_GEN_6_C)
//
// vc4_regs.h:599: SCALER6_DISP0_BGND = 0x38
// vc4_regs.h:648: SCALER6_DISP1_BGND = 0x58
// vc4_regs.h:656: SCALER6_DISP2_BGND = 0x78
// Stride = 0x20 (same as SCALER6_DISP_C0_STRIDE).
// -----------------------------------------------------------------------

/// BGND base for channel 0, C0 stepping. vc4_regs.h:599.
pub const SCALER6_DISP0_BGND: usize = 0x0038;

/// Compute `SCALER6_DISPX_BGND(ch)` for C0 stepping.
/// vc4_regs.h:600: `SCALER6_DISP0_BGND + x * (SCALER6_DISP1_BGND - SCALER6_DISP0_BGND)`.
pub const fn scaler6_dispx_bgnd_c0(ch: usize) -> usize {
    SCALER6_DISP0_BGND + ch * SCALER6_DISP_C0_STRIDE
}

/// C0 single-register background-fill field layout.
/// vc4_regs.h:602-609.
pub mod bgnd_c {
    /// FILL_ALPHA field mask (bits 31:24). vc4_regs.h:602.
    /// `SCALER6_DISPX_BGND_FILL_ALPHA_MASK = VC4_MASK(31, 24) = 0xFF000000`.
    pub const FILL_ALPHA_MASK: u32 = 0xFF00_0000;
    /// FILL_ALPHA field shift. vc4_regs.h:603.
    pub const FILL_ALPHA_SHIFT: u32 = 24;
    /// FILL_RED field mask (bits 23:16). vc4_regs.h:604.
    /// `SCALER6_DISPX_BGND_FILL_RED_MASK = VC4_MASK(23, 16) = 0x00FF0000`.
    pub const FILL_RED_MASK: u32 = 0x00FF_0000;
    /// FILL_RED field shift. vc4_regs.h:605.
    pub const FILL_RED_SHIFT: u32 = 16;
    /// FILL_GREEN field mask (bits 15:8). vc4_regs.h:606.
    /// `SCALER6_DISPX_BGND_FILL_GREEN_MASK = VC4_MASK(15, 8) = 0x0000FF00`.
    pub const FILL_GREEN_MASK: u32 = 0x0000_FF00;
    /// FILL_GREEN field shift. vc4_regs.h:607.
    pub const FILL_GREEN_SHIFT: u32 = 8;
    /// FILL_BLUE field mask (bits 7:0). vc4_regs.h:608.
    /// `SCALER6_DISPX_BGND_FILL_BLUE_MASK = VC4_MASK(7, 0) = 0x000000FF`.
    pub const FILL_BLUE_MASK: u32 = 0x0000_00FF;
    /// FILL_BLUE field shift. vc4_regs.h:609.
    pub const FILL_BLUE_SHIFT: u32 = 0;
}

// -----------------------------------------------------------------------
// Per-channel BGND register addresses, D0 stepping (VC4_GEN_6_D)
//
// vc4_regs.h:727: SCALER6D_DISP0_BGND0 = 0x108
// vc4_regs.h:734: SCALER6D_DISP0_BGND1 = 0x10c
// vc4_regs.h:750: SCALER6D_DISP1_BGND0 = 0x148
// vc4_regs.h:751: SCALER6D_DISP1_BGND1 = 0x14c
// Stride = 0x40 (same as SCALER6_DISP_D0_STRIDE).
// -----------------------------------------------------------------------

/// BGND0 base for channel 0, D0 stepping. vc4_regs.h:727.
pub const SCALER6D_DISP0_BGND0: usize = 0x0108;
/// BGND1 base for channel 0, D0 stepping. vc4_regs.h:734.
pub const SCALER6D_DISP0_BGND1: usize = 0x010c;

/// Compute `SCALER6D_DISPX_BGND0(ch)` for D0 stepping.
/// vc4_regs.h:728: `SCALER6D_DISP0_BGND0 + x * (SCALER6D_DISP1_BGND0 - SCALER6D_DISP0_BGND0)`.
pub const fn scaler6_dispx_bgnd0_d0(ch: usize) -> usize {
    SCALER6D_DISP0_BGND0 + ch * SCALER6_DISP_D0_STRIDE
}

/// Compute `SCALER6D_DISPX_BGND1(ch)` for D0 stepping.
/// vc4_regs.h:735: `SCALER6D_DISP0_BGND1 + x * (SCALER6D_DISP1_BGND1 - SCALER6D_DISP0_BGND1)`.
pub const fn scaler6_dispx_bgnd1_d0(ch: usize) -> usize {
    SCALER6D_DISP0_BGND1 + ch * SCALER6_DISP_D0_STRIDE
}

/// D0 background-fill field layout: two registers (BGND0 and BGND1).
/// vc4_regs.h:730-740.
pub mod bgnd_d {
    /// BGND0 FILL_GREEN field mask (bits 31:20). vc4_regs.h:730.
    /// `SCALER6D_DISPX_BGND0_FILL_GREEN_MASK = VC4_MASK(31, 20) = 0xFFF00000`.
    pub const BGND0_GREEN_MASK: u32 = 0xFFF0_0000;
    /// BGND0 FILL_GREEN field shift. vc4_regs.h:731.
    pub const BGND0_GREEN_SHIFT: u32 = 20;
    /// BGND0 FILL_BLUE field mask (bits 15:4). vc4_regs.h:732.
    /// `SCALER6D_DISPX_BGND0_FILL_BLUE_MASK = VC4_MASK(15, 4) = 0x0000FFF0`.
    pub const BGND0_BLUE_MASK: u32 = 0x0000_FFF0;
    /// BGND0 FILL_BLUE field shift. vc4_regs.h:733.
    pub const BGND0_BLUE_SHIFT: u32 = 4;
    /// BGND1 FILL_ALPHA field mask (bits 31:20). vc4_regs.h:737.
    /// `SCALER6D_DISPX_BGND1_FILL_ALPHA_MASK = VC4_MASK(31, 20) = 0xFFF00000`.
    pub const BGND1_ALPHA_MASK: u32 = 0xFFF0_0000;
    /// BGND1 FILL_ALPHA field shift. vc4_regs.h:738.
    pub const BGND1_ALPHA_SHIFT: u32 = 20;
    /// BGND1 FILL_RED field mask (bits 15:4). vc4_regs.h:739.
    /// `SCALER6D_DISPX_BGND1_FILL_RED_MASK = VC4_MASK(15, 4) = 0x0000FFF0`.
    pub const BGND1_RED_MASK: u32 = 0x0000_FFF0;
    /// BGND1 FILL_RED field shift. vc4_regs.h:740.
    pub const BGND1_RED_SHIFT: u32 = 4;
}

/// `SCALER6_DISPX_COB` field layout: TOP in bits 31:16, BASE in bits 15:0.
/// Mirrors `SCALER6_DISPX_COB_TOP_MASK = VC4_MASK(31, 16)` and
/// `SCALER6_DISPX_COB_BASE_MASK = VC4_MASK(15, 0)` (vc4_regs.h:621-622).
pub mod cob {
    /// Top field shift.
    pub const TOP_SHIFT: u32 = 16;
    /// Top field mask.
    pub const TOP_MASK: u32 = 0xffff << TOP_SHIFT;
    /// Base field shift.
    pub const BASE_SHIFT: u32 = 0;
    /// Base field mask.
    pub const BASE_MASK: u32 = 0xffff;

    /// Pack top and base pixel offsets into a `SCALER6_DISPX_COB` register value.
    pub const fn pack(top: u32, base: u32) -> u32 {
        ((top << TOP_SHIFT) & TOP_MASK) | (base & BASE_MASK)
    }
}
