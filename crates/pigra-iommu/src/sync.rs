// SPDX-License-Identifier: GPL-2.0-only
//! Mirror of the TLB side of `bcm2712_iommu_sync_range` (rpi-7.4.y
//! bcm2712-iommu.c:349-377): a full `TLB_CLEAR` from 1 MiB
//! (`bcm2712_iommu_clear_and_enable`, :218-229), otherwise a per-4-page
//! `SHOOT_DOWN` (`bcm2712_iommu_shootdown_range`, :324-347). Every poll is
//! bounded like upstream's `readl_poll_timeout_atomic(…, 0, 50)` and its
//! timeout is returned, as 7.4 returns it.
//!
//! Both arms start with a flush of the shared MMU cache (:223, :367), which is
//! another driver's call under that driver's lock; the kernel wrapper makes it
//! right before calling into this module (M5b).

use super::error::IommuError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::iommu::{IOMMU_PAGE_SHIFT, ctrl, mmmu, shoot_down};

/// `SZ_1M`: "If invalidating more than 1MB, just do a full TLB clear"
/// (:350-351). 7.2 switched at 16 MiB, or whenever nothing was mapped.
pub const BULK_CLEAR_THRESHOLD_BYTES: u64 = 1 << 20;

/// "Shootdown register deals with 4 pages at a time" (:322-323): the loop
/// starts at `round_down(start_pfn, 4)` and steps by 4.
const SHOOT_DOWN_PAGES: u64 = 4;

/// Which invalidation [`sync_tlb`] performed. Surfaced so the kernel wrapper
/// can count both branches (measurement-gates G1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncKind {
    /// Full `MMMU_CTRL.TLB_CLEAR` (:351-352).
    Bulk,
    /// Per-line `MMMU_SHOOT_DOWN` (:353-355).
    Lines,
}

/// Poll `off` until `busy` reads clear, at most `max_iters` reads.
fn poll_clear<I: MmioBank>(bank: &I, off: usize, busy: u32, max_iters: u32) -> bool {
    for _ in 0..max_iters {
        if bank.read32(off) & busy == 0 {
            return true;
        }
        core::hint::spin_loop();
    }
    false
}

/// The register half of `bcm2712_iommu_clear_and_enable` (:218-222): write
/// `OPERATING_FLAGS | TLB_CLEAR` (which also enables translation) and poll
/// `TLB_CLEARING`. The caller has flushed the shared cache first (:217).
pub fn tlb_clear<I: MmioBank>(iommu_bank: &I, max_iters: u32) -> Result<(), IommuError> {
    iommu_bank.write32(mmmu::CTRL, ctrl::OPERATING_FLAGS | ctrl::TLB_CLEAR);
    if poll_clear(iommu_bank, mmmu::CTRL, ctrl::TLB_CLEARING, max_iters) {
        Ok(())
    } else {
        Err(IommuError::TlbClearTimeout)
    }
}

/// `bcm2712_iommu_shootdown_range` (:311-334). `iova` is a page-table VA (the
/// DMA address minus `va_base`, :379-380), so the IOMMU input address is
/// `aperture_base + iova` (:315): `dma_iova_offset` is not part of it. C
/// `u64` / `unsigned long` arithmetic, so it wraps as C does.
pub fn shootdown_range<I: MmioBank>(
    iommu_bank: &I,
    aperture_base: u64,
    iova: u64,
    size: u64,
    max_iters: u32,
) -> Result<(), IommuError> {
    let addr = aperture_base.wrapping_add(iova);
    let start_pfn = addr >> IOMMU_PAGE_SHIFT;
    let end_pfn = addr.wrapping_add(size).wrapping_sub(1) >> IOMMU_PAGE_SHIFT;
    let mut pfn = start_pfn & !(SHOOT_DOWN_PAGES - 1);
    // `pfn <= end_pfn <= u64::MAX >> 12`, so `pfn += 4` cannot overflow.
    while pfn <= end_pfn {
        // :324-325; `writel` keeps the low 32 bits of `SHOOT | pfn`.
        iommu_bank.write32(mmmu::SHOOT_DOWN, shoot_down::SHOOT | pfn as u32);
        // :326-330
        if !poll_clear(
            iommu_bank,
            mmmu::SHOOT_DOWN,
            shoot_down::SHOOTING,
            max_iters,
        ) {
            return Err(IommuError::ShootDownTimeout);
        }
        pfn += SHOOT_DOWN_PAGES;
    }
    Ok(())
}

/// The invalidation of `bcm2712_iommu_sync_range` once the domain is known to
/// be live and `size != 0` (the caller's checks, :343-348, under `hw_lock`):
/// [`tlb_clear`] for `size >= 1 MiB`, else [`shootdown_range`] (:350-356).
pub fn sync_tlb<I: MmioBank>(
    iommu_bank: &I,
    aperture_base: u64,
    iova: u64,
    size: u64,
    max_iters: u32,
) -> Result<SyncKind, IommuError> {
    if size >= BULK_CLEAR_THRESHOLD_BYTES {
        tlb_clear(iommu_bank, max_iters)?;
        Ok(SyncKind::Bulk)
    } else {
        shootdown_range(iommu_bank, aperture_base, iova, size, max_iters)?;
        Ok(SyncKind::Lines)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::iommu::{HW_POLL_ITERS, ctrl, mmmu, shoot_down};
    use pigra_test_bank::StatefulBank;
    use std::collections::HashMap;
    use std::vec::Vec;

    const APERTURE_BASE: u64 = 40u64 << 30;

    /// Busy bit `bit` of `off` reads set for the bank's first `n` reads (each
    /// test polls one register).
    fn busy_for(off: usize, bit: u32, n: u32) -> StatefulBank {
        StatefulBank::new(
            HashMap::new(),
            move |_, o, _, idx| {
                if o == off && idx < n { bit } else { 0 }
            },
        )
    }

    #[test]
    fn bulk_from_one_mib() {
        let bank = busy_for(mmmu::CTRL, ctrl::TLB_CLEARING, 1);
        let r = sync_tlb(&bank, APERTURE_BASE, 0, 1 << 20, 16);
        assert_eq!(r, Ok(SyncKind::Bulk));
        assert_eq!(
            *bank.writes.borrow(),
            std::vec![(mmmu::CTRL, 0x0409_0803 | ctrl::TLB_CLEAR)]
        );
    }

    /// 7.2 shot down up to 16 MiB; 7.4 clears from 1 MiB, and below it always
    /// shoots down (no `nmapped_pages == 0` bulk branch).
    #[test]
    fn lines_below_one_mib() {
        let bank = busy_for(mmmu::SHOOT_DOWN, shoot_down::SHOOTING, 1);
        let r = sync_tlb(&bank, APERTURE_BASE, 0, (1 << 20) - 1, 16);
        assert_eq!(r, Ok(SyncKind::Lines));
        // 256 pages, 4 per write: 64 writes, the first at 40 GiB >> 12.
        let w = bank.writes.borrow();
        assert_eq!(w.len(), 64);
        assert_eq!(w[0], (mmmu::SHOOT_DOWN, shoot_down::SHOOT | 0xa0_0000));
        assert_eq!(
            w[63],
            (mmmu::SHOOT_DOWN, shoot_down::SHOOT | (0xa0_0000 + 252))
        );
    }

    /// `round_down(start_pfn, 4)` (:323) and the inclusive last page (:317).
    #[test]
    fn shootdown_lines_cover_the_range() {
        let pfns = |iova: u64, size: u64| -> Vec<u32> {
            let bank = busy_for(mmmu::SHOOT_DOWN, 0, 0);
            shootdown_range(&bank, APERTURE_BASE, iova, size, 1).unwrap();
            bank.writes
                .borrow()
                .iter()
                .map(|(_, v)| (v & !shoot_down::SHOOT) - 0xa0_0000)
                .collect()
        };
        // One page in the middle of a line: that line only.
        assert_eq!(pfns(5 << 12, 4096), std::vec![4]);
        // Page 3 to page 4: two lines.
        assert_eq!(pfns(3 << 12, 2 << 12), std::vec![0, 4]);
        // A single byte at the end of page 7.
        assert_eq!(pfns((8 << 12) - 1, 1), std::vec![4]);
        // The IOMMU input address excludes dma_iova_offset: page-table VA 0
        // of iommu5 (va_base 104 GiB) is still aperture_base 40 GiB.
        assert_eq!(pfns(0, 4096), std::vec![0]);
    }

    #[test]
    fn timeouts_are_errors() {
        let bank = busy_for(mmmu::CTRL, ctrl::TLB_CLEARING, u32::MAX);
        assert_eq!(tlb_clear(&bank, 8), Err(IommuError::TlbClearTimeout));
        assert_eq!(bank.read_count(), 8);
        let bank = busy_for(mmmu::SHOOT_DOWN, shoot_down::SHOOTING, u32::MAX);
        assert_eq!(
            shootdown_range(&bank, APERTURE_BASE, 0, 64 << 12, 8),
            Err(IommuError::ShootDownTimeout)
        );
        // The first line timed out; nothing after it was written (:329-330).
        assert_eq!(bank.writes.borrow().len(), 1);
    }

    /// The bound is upstream's read count (pigra-regs `HW_POLL_ITERS`): a
    /// busy bit that clears on the last allowed read still passes.
    #[test]
    fn poll_bound_is_the_iopoll_read_count() {
        assert_eq!(HW_POLL_ITERS, 50_002);
        let last = HW_POLL_ITERS - 1;
        let bank = busy_for(mmmu::CTRL, ctrl::TLB_CLEARING, last);
        assert_eq!(tlb_clear(&bank, HW_POLL_ITERS), Ok(()));
        let bank = busy_for(mmmu::CTRL, ctrl::TLB_CLEARING, last + 1);
        assert_eq!(
            tlb_clear(&bank, HW_POLL_ITERS),
            Err(IommuError::TlbClearTimeout)
        );
    }
}
