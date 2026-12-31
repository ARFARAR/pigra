// SPDX-License-Identifier: GPL-2.0-only
//! V3D 7.1+ TFU (Texture Format Unit) register block.
//!
//! Mirrors the `ver >= 71` branch of the `V3D_TFU_*` macros (v3d_regs.h:99-147, base 0x00700).
//! BCM2712 is V3D 7.1, so the older 0x00400 base is not mirrored.

pub const V3D_TFU_CS: usize = 0x00700;
pub const V3D_TFU_SU: usize = 0x00704;
pub const V3D_TFU_ICFG: usize = 0x00708;
pub const V3D_TFU_IIA: usize = 0x0070c;
pub const V3D_TFU_ICA: usize = 0x00710;
pub const V3D_TFU_IIS: usize = 0x00714;
pub const V3D_TFU_IUA: usize = 0x00718;
pub const V3D_TFU_IOC: usize = 0x0071c;
pub const V3D_TFU_IOA: usize = 0x00720;
pub const V3D_TFU_IOS: usize = 0x00724;
pub const V3D_TFU_COEF0: usize = 0x00728;
pub const V3D_TFU_COEF1: usize = 0x0072c;
pub const V3D_TFU_COEF2: usize = 0x00730;
pub const V3D_TFU_COEF3: usize = 0x00734;

/// `ICFG.IOC`: writing this bit starts the TFU job (upstream
/// `v3d_regs.h:122` `V3D_TFU_ICFG_IOC = BIT(0)`).
pub const ICFG_IOC: u32 = 1 << 0;

/// `COEF0.USECOEF`: when set, coef1/2/3 are valid (pre-7.1 only; V3D 7.1+
/// always writes all four). Upstream `v3d_regs.h:141`.
pub const COEF0_USECOEF: u32 = 1 << 31;
