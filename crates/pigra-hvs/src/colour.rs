// SPDX-License-Identifier: GPL-2.0-only
//! CRTC colour management: the gamma table (GAMMA_LUT) and the colour matrix
//! (CTM) applied to a channel's composed picture. Mirrors the GEN_6 arms of
//! `vc4_hvs_update_colour` and its helpers (vc4_hvs.c:422-497,
//! :698-1019), the refusals of `vc4_hvs_atomic_check` (:1656-1668,
//! :1617-1637) and the gamma size of `__vc4_crtc_init` (vc4_crtc.c:1476-1487).
//!
//! D0 has a 16-point piecewise linear gamma curve per component and a 3x3
//! matrix, applied in that order, so both at once cannot give what DRM defines
//! (matrix, then gamma) and are refused. C0 has the matrix only.
//!
//! An update is two calls. [`load_colour`] writes the channel's own registers.
//! [`enable_colour`] read-modify-writes `DITHERGAMMA`, which all channels
//! share, and `DISPX_CTRL1`, which the end-of-frame interrupt also rewrites
//! (`irq::handle_eof_irq`): the caller holds one lock over it and over every
//! other read-modify-write of the two.

use core::fmt;

use crate::pigra_asm::{MmioBank, MmioBankRead};
use crate::pigra_regs::hvs::colour::{
    CFC2_MA_OFFSET_COL, CFC2_NL_CSC_CTRL_MA_EN, CSC_CLAMP_FULL_RANGE, CSC_MAT1_GU_SHIFT, CTM_MAX,
    DSPGAMMA_ALPHA_CHANNEL, DSPGAMMA_ENTRY_BYTES, DSPGAMMA_GRAD_OFFSET, DSPGAMMA_NUM_POINTS,
    DSPGAMMA_OFF_C_MASK, DSPGAMMA_OFF_X_SHIFT, GAMMA_LUT_SIZE, SCALER6D_DITHERGAMMA,
    dithergamma_csc, dithergamma_gamma, scaler6c_cfc2_ma_coeff, scaler6c_cfc2_ma_lshf,
    scaler6c_cfc2_nl_csc_ctrl, scaler6d_csc_cfg, scaler6d_csc_clamp, scaler6d_csc_mat0,
    scaler6d_csc_mat1, scaler6d_dspgamma,
};
use crate::pigra_regs::hvs::{HVS_NUM_CHANNELS, dispx_ctrl1, dispx_status};

use super::channel::{ctrl1, status_reg, validate_channel};
use super::error::ChannelError;
use super::probe::Stepping;

/// `struct drm_color_lut` (include/uapi/drm/drm_mode.h:856-865).
#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ColorLut {
    pub red: u16,
    pub green: u16,
    pub blue: u16,
    pub reserved: u16,
}

/// `struct drm_color_ctm` (include/uapi/drm/drm_mode.h:829-840): row-major
/// S31.32, sign and magnitude.
pub type Ctm = [u64; CTM_ROWS * CTM_COLS];
const CTM_ROWS: usize = 3;
const CTM_COLS: usize = 3;
/// The sign of a [`Ctm`] coefficient.
const CTM_SIGN: u64 = 1 << 63;
/// Fractional bits of a [`Ctm`] coefficient.
const CTM_FRAC_BITS: u32 = 32;

/// The colour part of a CRTC state that [`check`] accepted.
#[derive(Debug, Clone, Copy)]
pub struct Colour<'a> {
    pub gamma_lut: Option<&'a [ColorLut; GAMMA_LUT_SIZE]>,
    pub ctm: Option<&'a Ctm>,
}

/// A colour state the channel cannot show; upstream's `-EINVAL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColourError {
    /// The table's length is not the CRTC's gamma size (vc4_hvs.c:1657-1659).
    GammaLutSize { len: usize },
    /// A coefficient outside two integer bits (vc4_hvs.c:1627-1629).
    CtmRange { coefficient: u64 },
    /// D0 applies gamma before the matrix (vc4_hvs.c:1632-1634).
    GammaWithCtm,
}

/// The CRTC's gamma size: 256 on D0, 0 (no gamma block, no gamma property) on
/// C0 (vc4_crtc.c:1476-1487).
pub const fn gamma_size(stepping: Stepping) -> usize {
    match stepping {
        Stepping::C0 => 0,
        Stepping::D0 => GAMMA_LUT_SIZE,
    }
}

/// The colour tests of `vc4_hvs_atomic_check`, in its order.
pub fn check(
    stepping: Stepping,
    gamma_lut_len: Option<usize>,
    gamma_size: usize,
    ctm: Option<&Ctm>,
) -> Result<(), ColourError> {
    // vc4_hvs.c:1657-1659
    if let Some(len) = gamma_lut_len {
        if len != gamma_size {
            return Err(ColourError::GammaLutSize { len });
        }
    }
    let Some(ctm) = ctm else { return Ok(()) };
    // vc4_hvs.c:1627-1629
    for &coefficient in ctm {
        if coefficient & !CTM_SIGN > CTM_MAX {
            return Err(ColourError::CtmRange { coefficient });
        }
    }
    // vc4_hvs.c:1633-1634
    if stepping == Stepping::D0 && gamma_lut_len.is_some() {
        return Err(ColourError::GammaWithCtm);
    }
    Ok(())
}

/// One point of a gamma curve: the register words `X | C` and gradient.
#[derive(Clone, Copy)]
struct GammaEntry {
    x_c: u32,
    grad: u32,
}

impl GammaEntry {
    /// `vc6d_hvs_gamma_entry` (vc4_drv.h:630-638). `x` is 12 bits, `c` U12.4,
    /// `g` U4.8, written as computed.
    const fn new(x: u32, c: u32, g: u32) -> Self {
        Self {
            x_c: (x << DSPGAMMA_OFF_X_SHIFT) | (c & DSPGAMMA_OFF_C_MASK),
            grad: g,
        }
    }

    /// `vc6_hvs_gamma_entry_from_lut` (vc4_hvs.c:800-821). A falling segment is
    /// flattened: the hardware takes no negative gradient.
    fn from_lut(start: u16, end: u16, x: u32) -> Self {
        let start = lut_extract_12(start);
        let rise = lut_extract_12(end).saturating_sub(start);
        Self::new(x, start << 4, (rise << 4) / (LUT_STEP as u32 - 1))
    }

    /// Point `i` of the identity curve (`vc6_hvs_reset_gamma_pwl`,
    /// vc4_hvs.c:703-717).
    const fn linear(x: u32) -> Self {
        Self::new(x, x << 4, 1 << 8)
    }
}

/// Table entries per curve point (vc4_hvs.c:835).
const LUT_STEP: usize = GAMMA_LUT_SIZE / DSPGAMMA_NUM_POINTS;

/// X distance between two points of a curve, 12-bit pipeline (vc4_hvs.c:819).
const POINT_X_STEP: u32 = 1 << 8;

/// `drm_color_lut_extract(value, 12)` (drm_color_mgmt.h:43-51).
fn lut_extract_12(value: u16) -> u32 {
    const MAX_12: u32 = (1 << 12) - 1;
    const MAX_16: u32 = (1 << 16) - 1;
    (u32::from(value) * MAX_12 + MAX_16 / 2) / MAX_16
}

/// `vc5_ctm_to_fixed` (vc4_hvs.c:854-864): sign-magnitude S31.32 to two's
/// complement with `frac_bits` fractional bits, saturating to `width` bits.
fn ctm_to_fixed(coefficient: u64, frac_bits: u32, width: u32) -> u32 {
    let max = (1u32 << (width - 1)) - 1;
    let magnitude = (coefficient & !CTM_SIGN) >> (CTM_FRAC_BITS - frac_bits);
    let val = magnitude.min(u64::from(max)) as u32;
    let val = if coefficient & CTM_SIGN != 0 {
        val.wrapping_neg()
    } else {
        val
    };
    val & ((1 << width) - 1)
}

/// Write one component's curve at `offset` (vc4_hvs.c:739-744, :698-699);
/// returns the offset after it.
fn write_curve<H: MmioBank>(
    bank: &H,
    mut offset: usize,
    points: impl Iterator<Item = GammaEntry>,
) -> usize {
    for entry in points {
        bank.write32(offset, entry.x_c); // vc4_hvs.c:698
        bank.write32(offset + DSPGAMMA_GRAD_OFFSET, entry.grad); // vc4_hvs.c:699
        offset += DSPGAMMA_ENTRY_BYTES;
    }
    offset
}

/// `vc6_hvs_update_gamma_lut` + `vc6_hvs_pwl_write` (vc4_hvs.c:823-849,
/// :719-748): blue, green, red, and a linear alpha on the one channel that has
/// it.
fn write_gamma_pwl<H: MmioBank>(bank: &H, channel: usize, lut: &[ColorLut; GAMMA_LUT_SIZE]) {
    let xs = || (0u32..).step_by(POINT_X_STEP as usize);
    let curve = |component: fn(&ColorLut) -> u16| {
        let segments = lut.as_chunks::<LUT_STEP>().0.iter();
        segments.zip(xs()).map(move |([start, .., end], x)| {
            GammaEntry::from_lut(component(start), component(end), x)
        })
    };
    let offset = write_curve(bank, scaler6d_dspgamma(channel), curve(|e| e.blue));
    let offset = write_curve(bank, offset, curve(|e| e.green));
    let offset = write_curve(bank, offset, curve(|e| e.red));
    if channel == DSPGAMMA_ALPHA_CHANNEL {
        let linear = xs().take(DSPGAMMA_NUM_POINTS).map(GammaEntry::linear);
        write_curve(bank, offset, linear);
    }
}

/// `vc6d_hvs_load_ctm` (vc4_hvs.c:866-886): S2.13 coefficients, no offset,
/// output clamped to the full range.
fn write_ctm_d0<H: MmioBank>(bank: &H, channel: usize, ctm: &Ctm) {
    let fixed = |coefficient| ctm_to_fixed(coefficient, 13, 16);
    for (row, &[r, g, b]) in ctm.as_chunks::<CTM_COLS>().0.iter().enumerate() {
        // vc4_hvs.c:873-883
        bank.write32(scaler6d_csc_mat0(channel, row), fixed(r));
        bank.write32(
            scaler6d_csc_mat1(channel, row),
            (fixed(g) << CSC_MAT1_GU_SHIFT) | fixed(b),
        );
        bank.write32(scaler6d_csc_clamp(channel, row), CSC_CLAMP_FULL_RANGE);
    }
    bank.write32(scaler6d_csc_cfg(channel), 0); // vc4_hvs.c:885
}

/// `vc6c_hvs_load_ctm` (vc4_hvs.c:911-924): S2.22 coefficients, no shift, no
/// offset.
fn write_ctm_c0<H: MmioBank>(bank: &H, channel: usize, ctm: &Ctm) {
    bank.write32(scaler6c_cfc2_ma_lshf(channel), 0); // vc4_hvs.c:916
    for (row, m) in ctm.as_chunks::<CTM_COLS>().0.iter().enumerate() {
        for (col, &coefficient) in m.iter().enumerate() {
            // vc4_hvs.c:919-921
            bank.write32(
                scaler6c_cfc2_ma_coeff(channel, row, col),
                ctm_to_fixed(coefficient, 22, 25),
            );
        }
        // vc4_hvs.c:922
        bank.write32(scaler6c_cfc2_ma_coeff(channel, row, CFC2_MA_OFFSET_COL), 0);
    }
}

/// First half of `vc4_hvs_update_colour`: the registers only `channel` uses.
/// A block without a table or a matrix is not written, only disabled.
pub fn load_colour<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    colour: &Colour<'_>,
) -> Result<(), ChannelError> {
    validate_channel(channel)?;
    match stepping {
        Stepping::C0 => {
            if let Some(ctm) = colour.ctm {
                write_ctm_c0(bank, channel, ctm);
            }
            // vc4_hvs.c:998-999
            let ctrl = if colour.ctm.is_some() {
                CFC2_NL_CSC_CTRL_MA_EN
            } else {
                0
            };
            bank.write32(scaler6c_cfc2_nl_csc_ctrl(channel), ctrl);
        }
        Stepping::D0 => {
            // vc4_hvs.c:1009-1012
            if let Some(lut) = colour.gamma_lut {
                write_gamma_pwl(bank, channel, lut);
            }
            if let Some(ctm) = colour.ctm {
                write_ctm_d0(bank, channel, ctm);
            }
        }
    }
    Ok(())
}

/// Second half of `vc4_hvs_update_colour`: the enables. D0: `DITHERGAMMA`, then
/// `CTRL1.CSC_EN`, without which both blocks are bypassed
/// (`vc6d_hvs_enable_colour`, vc4_hvs.c:927-949); C0: `CTRL1.CSC_EN`
/// (:1001-1005). The caller holds the lock the module header names.
pub fn enable_colour<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    colour: &Colour<'_>,
) -> Result<(), ChannelError> {
    validate_channel(channel)?;
    let ctm = colour.ctm.is_some();
    let gamma = match stepping {
        Stepping::C0 => false,
        Stepping::D0 => {
            let gamma = colour.gamma_lut.is_some();
            // vc4_hvs.c:934-941
            let mut reg = bank.read32(SCALER6D_DITHERGAMMA);
            reg &= !(dithergamma_gamma(channel) | dithergamma_csc(channel));
            if gamma {
                reg |= dithergamma_gamma(channel);
            }
            if ctm {
                reg |= dithergamma_csc(channel);
            }
            bank.write32(SCALER6D_DITHERGAMMA, reg);
            gamma
        }
    };
    // vc4_hvs.c:944-948 (D0), :1001-1005 (C0)
    let mut reg = bank.read32(ctrl1(stepping, channel)) & !dispx_ctrl1::CSC_EN;
    if gamma || ctm {
        reg |= dispx_ctrl1::CSC_EN;
    }
    bank.write32(ctrl1(stepping, channel), reg);
    Ok(())
}

/// The text of the D0 `gamma` debugfs file (`vc6_hvs_debugfs_gamma`,
/// vc4_hvs.c:422-497): the curves read back from the hardware, for the
/// channels that scan out with gamma enabled.
pub fn write_gamma_text<H: MmioBankRead, W: fmt::Write>(bank: &H, w: &mut W) -> fmt::Result {
    for channel in 0..HVS_NUM_CHANNELS {
        let status = bank.read32(status_reg(Stepping::D0, channel));
        let mode = (status & dispx_status::MODE_MASK) >> dispx_status::MODE_SHIFT;
        if mode == dispx_status::MODE_DISABLED || mode == dispx_status::MODE_EOF {
            writeln!(w, "HVS channel {channel}: disabled")?;
            continue;
        }
        if bank.read32(SCALER6D_DITHERGAMMA) & dithergamma_gamma(channel) == 0 {
            writeln!(w, "HVS channel {channel}: Gamma disabled")?;
            continue;
        }
        writeln!(w, "HVS channel {channel}:")?;
        let mut offset = scaler6d_dspgamma(channel);
        for component in ["blue", "green", "red", "alpha"] {
            if component == "alpha" && channel != DSPGAMMA_ALPHA_CHANNEL {
                continue;
            }
            writeln!(w, "  {component}:")?;
            for _ in 0..DSPGAMMA_NUM_POINTS {
                let x_c = bank.read32(offset);
                let grad = bank.read32(offset + DSPGAMMA_GRAD_OFFSET);
                writeln!(
                    w,
                    "  {x_c:08x} {grad:08x} - x {}, c {}, grad {grad}",
                    x_c >> DSPGAMMA_OFF_X_SHIFT,
                    x_c & DSPGAMMA_OFF_C_MASK,
                )?;
                offset += DSPGAMMA_ENTRY_BYTES;
            }
        }
    }
    Ok(())
}
