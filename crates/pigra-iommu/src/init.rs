// SPDX-License-Identifier: GPL-2.0-only
//! Mirror of the register layer of `drivers/iommu/bcm2712-iommu.c`
//! (rpi-7.4.y `29a1ac82`): the `MMMU_DEBUG_INFO` decode and the probe-time
//! writes of `bcm2712_iommu_init` (:157-190), the aperture block of
//! `bcm2712_iommu_probe` (:612-630), the register programming of
//! `bcm2712_iommu_attach_dev` (:250-292) and the `MMMU_CTRL = 0` disable of the
//! identity attach, the failed attach and `domain_free` (:199, :296, :445).
//!
//! Probe only disables the MMU and clears its sticky flags; translation is
//! programmed and enabled per attach of a paging domain, whose page table
//! (generic_pt `bcm2712` format) and default page the kernel wrapper allocates
//! through the C generic_pt core. The TLB half of
//! `bcm2712_iommu_clear_and_enable` is `sync::tlb_clear`; the shared-cache
//! flush that precedes it is another driver's call (`bcm2712_iommu_cache_flush`,
//! :217) and stays the caller's step.

use super::error::IommuError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::iommu::{
    APERTURE_BASE_ALIGN, APERTURE_SIZE_GRANULE, DEFAULT_APERTURE_SIZE, IOMMU_HUGEPAGE_SHIFT,
    IOMMU_PAGE_SHIFT, L1_AP_BASE_SHIFT, addr_cap, bypass_end, ctrl, debug_info, illegal_adr, misc,
    mmmu,
};

/// The aperture fields of `struct bcm2712_iommu` (bcm2712-iommu.c:118-125):
/// the translated window in IOMMU input address space is
/// `[aperture_base, aperture_base + aperture_size)`; DMA addresses are
/// `dma_iova_offset` above it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IommuConfig {
    /// DT `aperture-base` masked to 4 GiB, default 0 (:636-637). Zero
    /// disables the pass-through window below the aperture (:626-627, :276-283).
    pub aperture_base: u64,
    /// DT `aperture-size` masked to 256 MiB and clamped to [256 MiB, 4 GiB],
    /// default 4 GiB (:622, :625-628).
    pub aperture_size: u64,
    /// DT `dma-iova-offset`, default 0 (:629-630). Kept apart from
    /// `aperture_base` since bb64c8b5363e (7.2 folded it in).
    pub dma_iova_offset: u64,
}

impl IommuConfig {
    /// `bcm2712_iommu_va_base` (:226-230): the DMA address of page-table VA 0,
    /// the start of the domain's aperture (:497-499). C `u64` addition, so it
    /// wraps as C does.
    pub const fn va_base(&self) -> u64 {
        self.aperture_base.wrapping_add(self.dma_iova_offset)
    }
}

/// The three optional DT properties `bcm2712_iommu_probe` reads (:623-630).
/// `None` = property absent (`of_property_read_u64` failed and left the field
/// alone).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DtAperture {
    pub aperture_base: Option<u64>,
    pub aperture_size: Option<u64>,
    pub dma_iova_offset: Option<u64>,
}

/// Mirror of the aperture block of `bcm2712_iommu_probe` (:612-630).
///
/// - size: `SZ_4G` first (:622); a DT value is masked to 256 MiB and clamped
///   to `[SZ_256M, SZ_4G]` (:625-628).
/// - base: 0 unless the DT sets it, then masked to a 4 GiB multiple (:623-624).
/// - offset: 0 unless the DT sets it (:629-630); not added to the base.
pub fn config_from_dt(dt: DtAperture) -> IommuConfig {
    let aperture_base = dt.aperture_base.unwrap_or(0) & !(APERTURE_BASE_ALIGN - 1);
    // `clamp_t(u64, v, SZ_256M, SZ_4G)` (:627-628). `u64::clamp` asserts
    // lo <= hi; both bounds are constants with lo < hi, so the check folds away.
    let aperture_size = match dt.aperture_size {
        Some(sz) => {
            (sz & !(APERTURE_SIZE_GRANULE - 1)).clamp(APERTURE_SIZE_GRANULE, DEFAULT_APERTURE_SIZE)
        }
        None => DEFAULT_APERTURE_SIZE,
    };
    IommuConfig {
        aperture_base,
        aperture_size,
        dma_iova_offset: dt.dma_iova_offset.unwrap_or(0),
    }
}

/// `MMMU_DEBUG_INFO` decoded as `bcm2712_iommu_init` uses it (:160-178).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IommuInfo {
    /// Physical address width in bits, `pa_width + 30` (:161, :168): the DMA
    /// mask of the IOMMU device.
    pub pa_width: u32,
    /// `mmu->bypass_4m` (:170): `BYPASS_END` counts 4 MiB units, not 256 MiB.
    pub bypass_4m: bool,
    /// `ilog2(mmu->bigpage_size)` = `IOMMU_PAGE_SHIFT + width`, 0 when the
    /// width field is 0 (no bigpage, :172-174), as `domain_alloc` passes it to
    /// generic_pt (:481-482).
    pub bigpage_lg2: u8,
    /// `ilog2(mmu->superpage_size)`, likewise (:176-178, :483-484).
    pub superpage_lg2: u8,
}

/// The one `MMMU_DEBUG_INFO` read of `bcm2712_iommu_init` (:160). Read-only;
/// the caller prints the word (:163) and decodes it with [`decode_info`].
pub fn read_debug_info<I: MmioBank>(iommu_bank: &I) -> u32 {
    iommu_bank.read32(mmmu::DEBUG_INFO)
}

/// Decode of `MMMU_DEBUG_INFO` (:161-178).
///
/// Deviation DEV-69: upstream `WARN_ON`s the
/// version / VA / PA / BYPASS checks (:164-166) and carries on; we return
/// `Err` and the caller writes nothing. The same entry refuses a
/// page-width field whose `IOMMU_PAGE_SIZE << width` (:174, :178) no longer
/// fits the 64-bit `size_t`. Unreachable on BCM2712 silicon
/// (`MMMU_DEBUG_INFO = 0x20804774`: VERSION 4, VA/PA fields 7, BYPASS=1,
/// BYPASS_4M=0, BIGPAGE 4, SUPERPAGE 8).
pub fn decode_info(dbg: u32) -> Result<IommuInfo, IommuError> {
    let version = dbg & debug_info::VERSION_MASK;
    if version < debug_info::MIN_VERSION {
        return Err(IommuError::UnsupportedVersion {
            found: version,
            min: debug_info::MIN_VERSION,
        });
    }
    let va_field = (dbg & debug_info::VA_WIDTH_MASK) >> debug_info::VA_WIDTH_SHIFT;
    let pa_field = (dbg & debug_info::PA_WIDTH_MASK) >> debug_info::PA_WIDTH_SHIFT;
    if va_field < debug_info::MIN_ADDR_WIDTH_FIELD || pa_field < debug_info::MIN_ADDR_WIDTH_FIELD {
        return Err(IommuError::AddressWidthTooSmall {
            va_field,
            pa_field,
            min: debug_info::MIN_ADDR_WIDTH_FIELD,
        });
    }
    if dbg & debug_info::BYPASS == 0 {
        return Err(IommuError::BypassNotSupported);
    }

    let bigpage_field = (dbg & debug_info::BIGPAGE_WIDTH_MASK) >> debug_info::BIGPAGE_WIDTH_SHIFT;
    let superpage_field =
        (dbg & debug_info::SUPERPAGE_WIDTH_MASK) >> debug_info::SUPERPAGE_WIDTH_SHIFT;
    let (Some(bigpage_lg2), Some(superpage_lg2)) =
        (page_lg2(bigpage_field), page_lg2(superpage_field))
    else {
        return Err(IommuError::UnsupportedPageWidth {
            bigpage_field,
            superpage_field,
        });
    };
    Ok(IommuInfo {
        pa_width: pa_field + debug_info::ADDR_WIDTH_BIAS,
        bypass_4m: dbg & debug_info::BYPASS_4M != 0,
        bigpage_lg2,
        superpage_lg2,
    })
}

/// `ilog2(IOMMU_PAGE_SIZE << width)` for a non-zero width (:172-178,
/// :481-484), 0 for width 0 (the size stays 0 and `domain_alloc` passes no
/// `*_lg2`). `None` where the size would not fit the 64-bit `size_t`.
fn page_lg2(width: u32) -> Option<u8> {
    if width == 0 {
        return Some(0);
    }
    let lg2 = IOMMU_PAGE_SHIFT + width;
    if lg2 >= u64::BITS {
        return None;
    }
    u8::try_from(lg2).ok()
}

/// The register writes of `bcm2712_iommu_init` (:180-189): disable the MMU and
/// clear its sticky flags, then put it into 2-level mode. Probe enables
/// nothing; translation is enabled per attach ([`attach_program`] +
/// `sync::tlb_clear`).
pub fn probe_init<I: MmioBank>(iommu_bank: &I) {
    // :180-184
    iommu_bank.write32(mmmu::CTRL, ctrl::DISABLE_CLEAR_STICKY);
    // :186-189: clear MISC.SINGLE_TABLE, keep the other bits.
    let misc_cur = iommu_bank.read32(mmmu::MISC);
    iommu_bank.write32(mmmu::MISC, misc_cur & !misc::SINGLE_TABLE);
}

/// The register programming of `bcm2712_iommu_attach_dev` (:250-292), made
/// when a paging domain becomes the live one. `pt_base_pa` is
/// `pt_iommu_bcm2712_hw_info(...).pt_base` (:266), the physical address of the
/// domain's top table; `default_page_pa` is `virt_to_phys` of the domain's
/// default page (:288). The caller then runs the cache flush and
/// `sync::tlb_clear` (`bcm2712_iommu_clear_and_enable`, :294).
///
/// C builds each word as `ENABLE | (u64 expression)` and `writel` keeps the low
/// 32 bits; `ENABLE | (x as u32)` is the same word.
pub fn attach_program<I: MmioBank>(
    iommu_bank: &I,
    cfg: &IommuConfig,
    bypass_4m: bool,
    pt_base_pa: u64,
    default_page_pa: u64,
) {
    // :250-255: translation aperture, last byte in 256 MiB units.
    let last = cfg
        .aperture_base
        .wrapping_add(cfg.aperture_size)
        .wrapping_sub(1);
    iommu_bank.write32(
        mmmu::ADDR_CAP,
        addr_cap::ENABLE | (last >> addr_cap::SHIFT) as u32,
    );

    // :266-269: PFN of the top table minus `aperture_base >> 32` — the
    // hardware adds `IOVA >> 32` to find the L1 page (:257-265).
    let pt_pa_base =
        (pt_base_pa >> IOMMU_PAGE_SHIFT).wrapping_sub(cfg.aperture_base >> L1_AP_BASE_SHIFT) as u32;
    iommu_bank.write32(mmmu::PT_PA_BASE, pt_pa_base);

    // :271-283: pass through below the aperture, for masters that are not
    // IOMMU-aware; no window when the aperture starts at 0.
    iommu_bank.write32(mmmu::BYPASS_START, 0);
    if cfg.aperture_base != 0 {
        let shift = if bypass_4m {
            IOMMU_HUGEPAGE_SHIFT
        } else {
            addr_cap::SHIFT
        };
        iommu_bank.write32(
            mmmu::BYPASS_END,
            bypass_end::ENABLE | (cfg.aperture_base >> shift) as u32,
        );
    } else {
        iommu_bank.write32(mmmu::BYPASS_END, 0);
    }

    // :285-292: the default (error) page catches illegal reads and writes.
    let default_page_pfn = (default_page_pa >> IOMMU_PAGE_SHIFT) as u32;
    iommu_bank.write32(mmmu::ILLEGAL_ADR, illegal_adr::ENABLE | default_page_pfn);
}

/// `MMMU_CTRL = 0`: the identity attach (:199), a failed attach (:296) and
/// `domain_free` of the live domain (:445) disable the MMU.
pub fn disable<I: MmioBank>(iommu_bank: &I) {
    iommu_bank.write32(mmmu::CTRL, 0);
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::iommu::{ctrl, mmmu};
    use pigra_test_bank::StatefulBank;
    use std::collections::HashMap;

    /// `MMMU_DEBUG_INFO` read on BCM2712 silicon, all three IOMMUs:
    /// VERSION=4, VA_WIDTH=7, PA_WIDTH=7,
    /// BIGPAGE_WIDTH=4, SUPERPAGE_WIDTH=8, BYPASS=1, BYPASS_4M=0.
    const PI5_DBG: u32 = 0x2080_4774;

    fn bank_with(dbg: u32) -> StatefulBank {
        let mut initial = HashMap::new();
        initial.insert(mmmu::DEBUG_INFO, dbg);
        initial.insert(mmmu::MISC, 0x0000_3ffc | misc::SINGLE_TABLE);
        StatefulBank::new(initial, |state, offset, _, _| {
            *state.get(&offset).unwrap_or(&0)
        })
    }

    fn find(bank: &StatefulBank, off: usize) -> u32 {
        bank.writes
            .borrow()
            .iter()
            .find(|(o, _)| *o == off)
            .unwrap()
            .1
    }

    /// The Pi 5 DT of 7.4 (`bcm2712-ds.dtsi:27-45`, `:131-134`).
    fn pi5_node(node: &str) -> IommuConfig {
        let base = Some(40u64 << 30);
        config_from_dt(match node {
            // iommu2: aperture-base 40 GiB, aperture-size 4 GiB.
            "5100" => DtAperture {
                aperture_base: base,
                aperture_size: Some(4 << 30),
                dma_iova_offset: None,
            },
            // iommu4: aperture-base 40 GiB only.
            "5200" => DtAperture {
                aperture_base: base,
                ..DtAperture::default()
            },
            // iommu5: aperture-base 40 GiB, dma-iova-offset 64 GiB.
            "5280" => DtAperture {
                aperture_base: base,
                aperture_size: None,
                dma_iova_offset: Some(64 << 30),
            },
            _ => unreachable!(),
        })
    }

    #[test]
    fn decode_info_pi5_silicon() {
        assert_eq!(
            decode_info(PI5_DBG),
            Ok(IommuInfo {
                pa_width: 37,
                bypass_4m: false,
                bigpage_lg2: 16,
                superpage_lg2: 20,
            })
        );
        // The 64 KiB / 1 MiB page sizes the 7.4 driver passes to generic_pt
        // (bcm2712-iommu.c:493-497; the generic_pt kunit config uses the same,
        // generic_pt/fmt/bcm2712.h:280-281).
        let bank = bank_with(PI5_DBG);
        assert_eq!(read_debug_info(&bank), PI5_DBG);
        assert!(bank.writes.borrow().is_empty(), "the read must not write");
    }

    #[test]
    fn decode_info_page_widths() {
        let with = |big: u32, sup: u32| {
            (PI5_DBG & !(debug_info::BIGPAGE_WIDTH_MASK | debug_info::SUPERPAGE_WIDTH_MASK))
                | (big << debug_info::BIGPAGE_WIDTH_SHIFT)
                | (sup << debug_info::SUPERPAGE_WIDTH_SHIFT)
        };
        // Width 0: no page size, lg2 0 (:173, :177, :481, :483).
        let i = decode_info(with(0, 0)).unwrap();
        assert_eq!((i.bigpage_lg2, i.superpage_lg2), (0, 0));
        // Largest width whose 4 KiB << width fits 64 bits: 51 -> lg2 63.
        assert_eq!(decode_info(with(51, 8)).unwrap().bigpage_lg2, 63);
        // 52 and above: refused (DEV-69).
        for (big, sup) in [(52, 8), (4, 52), (0xff, 0xff)] {
            assert_eq!(
                decode_info(with(big, sup)),
                Err(IommuError::UnsupportedPageWidth {
                    bigpage_field: big,
                    superpage_field: sup
                })
            );
        }
    }

    #[test]
    fn decode_info_refusals() {
        // VERSION=3.
        let dbg = (1 << 29) | (6 << 8) | (6 << 4) | 3u32;
        assert_eq!(
            decode_info(dbg),
            Err(IommuError::UnsupportedVersion { found: 3, min: 4 })
        );
        // VA_WIDTH field 5, PA_WIDTH 0.
        let dbg = (1 << 29) | (5 << 4) | 4u32;
        assert_eq!(
            decode_info(dbg),
            Err(IommuError::AddressWidthTooSmall {
                va_field: 5,
                pa_field: 0,
                min: 6
            })
        );
        // No BYPASS.
        assert_eq!(
            decode_info((6 << 8) | (6 << 4) | 4u32),
            Err(IommuError::BypassNotSupported)
        );
        // BYPASS_4M decodes.
        assert!(
            decode_info(PI5_DBG | debug_info::BYPASS_4M)
                .unwrap()
                .bypass_4m
        );
    }

    #[test]
    fn probe_init_disables_and_sets_two_level() {
        let bank = bank_with(PI5_DBG);
        probe_init(&bank);
        assert_eq!(
            *bank.writes.borrow(),
            std::vec![
                (mmmu::CTRL, ctrl::DISABLE_CLEAR_STICKY),
                (mmmu::MISC, 0x0000_3ffc),
            ]
        );
        // 7.4 writes no TLB_CLEAR and no ENABLE at probe (:181-184).
        assert_eq!(ctrl::DISABLE_CLEAR_STICKY, 0x0810_1008);
    }

    #[test]
    fn config_from_dt_pi5_nodes() {
        let c = pi5_node("5100");
        assert_eq!((c.aperture_base, c.aperture_size), (40 << 30, 4 << 30));
        assert_eq!(c.va_base(), 0xa_0000_0000);
        // iommu4 grows from 7.2's 2 GiB default to 4 GiB (:622).
        let c = pi5_node("5200");
        assert_eq!((c.aperture_base, c.aperture_size), (40 << 30, 4 << 30));
        // iommu5: the offset stays apart from the base.
        let c = pi5_node("5280");
        assert_eq!(c.aperture_base, 40 << 30);
        assert_eq!(c.dma_iova_offset, 64 << 30);
        assert_eq!(c.va_base(), 104 << 30);
        // No property at all: base 0, size 4 GiB (:622-623).
        let c = config_from_dt(DtAperture::default());
        assert_eq!(
            (c.aperture_base, c.aperture_size, c.va_base()),
            (0, 4 << 30, 0)
        );
    }

    #[test]
    fn config_from_dt_masks_and_clamps() {
        let dt = |base, size| DtAperture {
            aperture_base: Some(base),
            aperture_size: Some(size),
            dma_iova_offset: None,
        };
        // Base masked to 4 GiB (:624), size to 256 MiB (:627).
        let c = config_from_dt(dt((40 << 30) + 0x1234, (1 << 30) + 0x1000));
        assert_eq!((c.aperture_base, c.aperture_size), (40 << 30, 1 << 30));
        // A base not on 4 GiB: 41 GiB -> 40 GiB.
        assert_eq!(
            config_from_dt(dt(41 << 30, 1 << 30)).aperture_base,
            40 << 30
        );
        // Too small -> 256 MiB; too large -> 4 GiB (:627-628), whatever the
        // page size (7.2 clamped to PAGE_SIZE << 20).
        assert_eq!(config_from_dt(dt(0, 0x1000)).aperture_size, 1 << 28);
        assert_eq!(config_from_dt(dt(0, 1 << 40)).aperture_size, 4 << 30);
    }

    /// The words the attach programs with the Pi 5 DT:
    /// ADDR_CAP `0x800000af` on all three, BYPASS_END `0x800000a0`.
    #[test]
    fn attach_program_pi5_words() {
        let top: u64 = 0x4_4000_0000;
        let dflt: u64 = 0x4_4001_0000;
        for node in ["5100", "5200", "5280"] {
            let bank = bank_with(PI5_DBG);
            let cfg = pi5_node(node);
            attach_program(&bank, &cfg, false, top, dflt);
            let w = bank.writes.borrow().clone();
            assert_eq!(
                w.iter().map(|(o, _)| *o).collect::<std::vec::Vec<_>>(),
                std::vec![
                    mmmu::ADDR_CAP,
                    mmmu::PT_PA_BASE,
                    mmmu::BYPASS_START,
                    mmmu::BYPASS_END,
                    mmmu::ILLEGAL_ADR
                ],
                "write order of :251-292 ({node})"
            );
            assert_eq!(find(&bank, mmmu::ADDR_CAP), 0x8000_00af, "{node}");
            assert_eq!(find(&bank, mmmu::BYPASS_START), 0);
            assert_eq!(find(&bank, mmmu::BYPASS_END), 0x8000_00a0, "{node}");
            // (top >> 12) - (40 GiB >> 32) = 0x440000 - 10.
            assert_eq!(find(&bank, mmmu::PT_PA_BASE), 0x0044_0000 - 10);
            // 0x4_4001_0000 >> 12 = 0x440010.
            assert_eq!(find(&bank, mmmu::ILLEGAL_ADR), 0x8000_0000 | 0x0044_0010);
        }
    }

    #[test]
    fn attach_program_zero_base_and_bypass_4m() {
        // Aperture at 0 (mainline bcm2712.dtsi default): no bypass window.
        let bank = bank_with(PI5_DBG);
        let cfg = config_from_dt(DtAperture::default());
        attach_program(&bank, &cfg, false, 0x4_4000_0000, 0x4_4001_0000);
        assert_eq!(find(&bank, mmmu::BYPASS_END), 0);
        assert_eq!(find(&bank, mmmu::ADDR_CAP), 0x8000_000f);
        assert_eq!(find(&bank, mmmu::PT_PA_BASE), 0x0044_0000);
        // BYPASS_4M: 40 GiB >> 22 = 10240 (:280).
        let bank = bank_with(PI5_DBG);
        attach_program(&bank, &pi5_node("5200"), true, 0x4_4000_0000, 0x4_4001_0000);
        assert_eq!(
            find(&bank, mmmu::BYPASS_END),
            bypass_end::ENABLE | ((40u64 << 30) >> 22) as u32
        );
    }

    #[test]
    fn disable_writes_ctrl_zero() {
        let bank = bank_with(PI5_DBG);
        disable(&bank);
        assert_eq!(*bank.writes.borrow(), std::vec![(mmmu::CTRL, 0)]);
    }
}
