// SPDX-License-Identifier: GPL-2.0-only
//! V3D 7.x probe HW logic — mirror of the HW-identification block in
//! `v3d_drv.c::v3d_platform_drm_probe` (7.2 lines 399–421: `MMU_DEBUG_INFO`,
//! `HUB_IDENT1`, `HUB_IDENT3` reads). This file only reads registers; the
//! core init that upstream runs from `v3d_power_resume` (7.2
//! `v3d_power.c:93`) is [`super::reset::init_core`].
//!
//! Kernel-side concerns (devm_drm_dev_alloc, ioremap, IRQ request, DMA alloc,
//! runtime PM, DRM/sysfs registration) live in the kernel-module wrapper, not
//! here. This module is pure logic over an `MmioBank` and is fully testable on
//! the host with a mock bank.

use super::HubIdent1;
use super::error::ProbeError;
use crate::pigra_asm::MmioBankRead;
use crate::pigra_regs::{hub, mmu};

/// HW-derived identification for one V3D device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct V3dInfo {
    /// Tech version, encoded as `tver * 10 + rev` (e.g. 71 for V3D 7.1).
    pub ver: u32,
    /// IP revision from `V3D_HUB_IDENT3`.
    pub rev: u32,
    /// Number of V3D cores.
    pub cores: u32,
    /// MMU virtual address width in bits (30 + VA_WIDTH field).
    pub va_width: u32,
    /// MMU physical address width in bits (30 + PA_WIDTH field).
    pub pa_width: u32,
    /// MMU revision from `V3D_MMU_DEBUG_INFO.VERSION`.
    pub mmu_version: u32,
    /// Decoded HUB_IDENT1 view.
    pub ident1: HubIdent1,
}

/// Mirror of `v3d->rev = V3D_GET_FIELD(ident3, V3D_HUB_IDENT3_IPREV)`
/// (v3d_drv.c:436-437). This, not `HUB_IDENT1.REV`, is the `rev` half of
/// the `(ver, rev)` pair every "V3D 7.1.6 and later" gate compares against
/// (e.g. v3d_sched.c:426). On Pi 5 the two differ: `HUB_IDENT1.REV` is 1
/// (it is the `.1` of `ver = tver * 10 + rev = 71`), while `IDENT3.IPREV` is
/// the IP revision (10, reported by v3dv as `V3D 7.1.10.2`).
/// Mesa reads the same field: `devinfo->rev = (hub_ident3.value >> 8) & 0xff`
/// (Mesa `src/broadcom/common/v3d_device_info.c:103`).
pub const fn ip_rev_from_ident3(ident3_raw: u32) -> u32 {
    (ident3_raw & hub::ident3::IPREV_MASK) >> hub::ident3::IPREV_SHIFT
}

/// Mirror of 7.2 `v3d_drv.c` probe lines 399–421 (HW-read block). Reads
/// identification registers, validates against the device-tree-supplied
/// generation, and returns a fully-decoded `V3dInfo`.
///
/// `dt_gen` is the value `of_device_get_match_data` would return on Linux —
/// e.g. 71 for `compatible = "brcm,2712-v3d"`.
pub fn probe<H: MmioBankRead>(hub_bank: &H, dt_gen: u32) -> Result<V3dInfo, ProbeError> {
    let mmu_debug = hub_bank.read32(mmu::V3D_MMU_DEBUG_INFO);
    let pa_field = (mmu_debug & mmu::debug_info::PA_WIDTH_MASK) >> mmu::debug_info::PA_WIDTH_SHIFT;
    let va_field = (mmu_debug & mmu::debug_info::VA_WIDTH_MASK) >> mmu::debug_info::VA_WIDTH_SHIFT;
    // No C counterpart: v3d_drv.c:403-411 computes the widths
    // unconditionally. This check guarantees `va_width >= 32`, so
    // `irq::read_mmu_violation`'s `vio_addr << (va_width - 32)` cannot wrap.
    if va_field < mmu::debug_info::MIN_ADDR_WIDTH_FIELD
        || pa_field < mmu::debug_info::MIN_ADDR_WIDTH_FIELD
    {
        return Err(ProbeError::AddressWidthTooSmall {
            va_field,
            pa_field,
            min: mmu::debug_info::MIN_ADDR_WIDTH_FIELD,
        });
    }
    let pa_width = pa_field + mmu::debug_info::ADDR_WIDTH_BIAS;
    let va_width = va_field + mmu::debug_info::ADDR_WIDTH_BIAS;
    let mmu_version = (mmu_debug & mmu::debug_info::VERSION_MASK) >> mmu::debug_info::VERSION_SHIFT;

    let ident1_raw = hub_bank.read32(hub::V3D_HUB_IDENT1);
    let ident1 = HubIdent1::from_raw(ident1_raw);
    let hw_ver = ident1.tech_version * 10 + ident1.revision;
    if hw_ver != dt_gen {
        return Err(ProbeError::VersionMismatch {
            device_tree: dt_gen,
            hardware: hw_ver,
        });
    }
    if ident1.n_cores > 1 {
        return Err(ProbeError::MultiCoreNotSupported {
            cores: ident1.n_cores,
        });
    }

    let ident3_raw = hub_bank.read32(hub::V3D_HUB_IDENT3);
    let rev = ip_rev_from_ident3(ident3_raw);

    Ok(V3dInfo {
        ver: hw_ver,
        rev,
        cores: ident1.n_cores,
        va_width,
        pa_width,
        mmu_version,
        ident1,
    })
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use pigra_test_bank::ReadOnlyBank;
    use std::collections::HashMap;

    /// Builds a Pi 5 IDENT1 word: ncores=1, nhosts=1, rev=1, tver=7, WITH_TFU set.
    fn pi5_ident1() -> u32 {
        use crate::pigra_regs::hub::ident1;
        ident1::WITH_TFU
            | (1 << ident1::NHOSTS_SHIFT)
            | (1 << ident1::NCORES_SHIFT)
            | (1 << ident1::REV_SHIFT)
            | 7
    }

    /// Builds a MMU_DEBUG_INFO word: PA_WIDTH=2, VA_WIDTH=2, VERSION=1
    /// -> pa_width=32, va_width=32, mmu_version=1.
    fn pi5_mmu_debug() -> u32 {
        use crate::pigra_regs::mmu::debug_info;
        (2 << debug_info::PA_WIDTH_SHIFT) | (2 << debug_info::VA_WIDTH_SHIFT) | 1
    }

    /// Builds a HUB_IDENT3 word: IPREV=5.
    fn pi5_ident3() -> u32 {
        use crate::pigra_regs::hub::ident3;
        5 << ident3::IPREV_SHIFT
    }

    fn pi5_bank() -> ReadOnlyBank {
        let mut regs = HashMap::new();
        regs.insert(mmu::V3D_MMU_DEBUG_INFO, pi5_mmu_debug());
        regs.insert(hub::V3D_HUB_IDENT1, pi5_ident1());
        regs.insert(hub::V3D_HUB_IDENT3, pi5_ident3());
        ReadOnlyBank::new(regs)
    }

    #[test]
    fn probe_pi5_happy_path() {
        let bank = pi5_bank();
        let info = probe(&bank, 71).unwrap();
        assert_eq!(info.ver, 71);
        assert_eq!(info.rev, 5);
        assert_eq!(info.cores, 1);
        assert_eq!(info.va_width, 32);
        assert_eq!(info.pa_width, 32);
        assert_eq!(info.mmu_version, 1);
        assert!(info.ident1.with_tfu);
    }

    #[test]
    fn probe_version_mismatch() {
        let bank = pi5_bank();
        let err = probe(&bank, 42).unwrap_err();
        assert_eq!(
            err,
            ProbeError::VersionMismatch {
                device_tree: 42,
                hardware: 71
            }
        );
    }

    #[test]
    fn probe_multicore_rejected() {
        use crate::pigra_regs::hub::ident1;
        // ncores=2, tver=7, rev=1 -> hw_ver=71 matches dt_gen=71 so version check passes.
        let ident1_val = (2 << ident1::NCORES_SHIFT) | (1 << ident1::REV_SHIFT) | 7;
        let mut regs = HashMap::new();
        regs.insert(mmu::V3D_MMU_DEBUG_INFO, pi5_mmu_debug());
        regs.insert(hub::V3D_HUB_IDENT1, ident1_val);
        regs.insert(hub::V3D_HUB_IDENT3, pi5_ident3());
        let bank = ReadOnlyBank::new(regs);
        let err = probe(&bank, 71).unwrap_err();
        assert_eq!(err, ProbeError::MultiCoreNotSupported { cores: 2 });
    }
}
