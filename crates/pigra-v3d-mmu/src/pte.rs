// SPDX-License-Identifier: GPL-2.0-only
//! PTE construction. Mirrors 7.2 `v3d_mmu.c` lines 29-32 (PTE bits), 34-38
//! (`v3d_mmu_is_aligned`) and 117-137 (one run of `v3d_mmu_insert_ptes`).

use crate::pigra_regs::mmu::{
    V3D_MMU_PAGE_SHIFT, V3D_PAGE_FACTOR, V3D_PTE_PFN_MAX,
    page_size::{SZ_1M, SZ_4K, SZ_64K},
    pte::{BIGPAGE, SUPERPAGE, VALID, WRITEABLE},
};

use super::error::MmuError;

/// Build a base PTE word for a given physical frame + flags.
///
/// `pfn` is the physical frame number (paddr >> V3D_MMU_PAGE_SHIFT).
/// Returns `Err(PfnOutOfRange)` if `pfn + V3D_PAGE_FACTOR >= V3D_PTE_PFN_MAX`
/// (mirrors `BUG_ON(pfn + V3D_PAGE_FACTOR >= BIT(24))`, v3d_mmu.c:122 — a
/// `BUG_ON` becomes an `Err`, never a panic).
/// The addend uses `saturating_add` so a `pfn` near `u32::MAX` reports the
/// same `Err` instead of tripping the debug overflow check.
///
/// Returns `Err(UnsupportedPageSize)` for any `page_size` outside
/// {4 KiB, 64 KiB, 1 MiB}. Upstream cannot reach that case — its size comes
/// from a closed if/else ladder ending in `SZ_4K` (v3d_mmu.c:124-134) — but
/// this function is public, so the open arm is surfaced rather than aborted.
///
/// The returned word does not include a pfn increment for multi-entry pages —
/// callers must add `i` (the per-entry index) before storing, matching
/// upstream's `page_address + i` pattern (v3d_mmu.c:137).
pub fn build_base(pfn: u32, writeable: bool, page_size: usize) -> Result<u32, MmuError> {
    if pfn.saturating_add(V3D_PAGE_FACTOR) >= V3D_PTE_PFN_MAX {
        return Err(MmuError::PfnOutOfRange);
    }
    let mut pte = VALID | pfn;
    if writeable {
        pte |= WRITEABLE;
    }
    match page_size {
        SZ_1M => pte |= SUPERPAGE,
        SZ_64K => pte |= BIGPAGE,
        SZ_4K => {}
        _ => return Err(MmuError::UnsupportedPageSize),
    }
    Ok(pte)
}

/// Decide the largest page size usable for a given page-index + pfn + remaining.
/// Mirrors the 7.2 `v3d_mmu.c:124-134` alignment-check ladder
/// (`v3d_mmu_is_aligned`, `:34-38`).
///
/// `page` is the current V3D MMU page index (iova >> PAGE_SHIFT).
/// `pfn`  is the current physical frame number.
/// Returns the largest of {1 MiB, 64 KiB, 4 KiB} satisfying alignment + size.
pub fn pick_size(page: u32, pfn: u32, remaining: usize) -> usize {
    let sz1m_pages = SZ_1M >> V3D_MMU_PAGE_SHIFT;
    let sz64k_pages = SZ_64K >> V3D_MMU_PAGE_SHIFT;
    if remaining >= SZ_1M
        && page.is_multiple_of(sz1m_pages as u32)
        && pfn.is_multiple_of(sz1m_pages as u32)
    {
        SZ_1M
    } else if remaining >= SZ_64K
        && page.is_multiple_of(sz64k_pages as u32)
        && pfn.is_multiple_of(sz64k_pages as u32)
    {
        SZ_64K
    } else {
        SZ_4K
    }
}

/// Number of 4K-page PTE entries spanning a single page of the given size.
pub fn entries_for_size(page_size: usize) -> u32 {
    (page_size >> V3D_MMU_PAGE_SHIFT) as u32
}

#[cfg(test)]
mod tests {
    use super::*;
    use pigra_regs::mmu::pte::{BIGPAGE, SUPERPAGE, VALID, WRITEABLE};

    #[test]
    fn pte_4k_writeable() {
        let p = build_base(0x1234, true, SZ_4K).unwrap();
        assert_eq!(p & SUPERPAGE, 0);
        assert_eq!(p & BIGPAGE, 0);
        assert_ne!(p & WRITEABLE, 0);
        assert_ne!(p & VALID, 0);
        assert_eq!(p & 0x00ff_ffff, 0x1234);
    }

    #[test]
    fn pte_superpage_sets_bit() {
        let p = build_base(0x100, false, SZ_1M).unwrap();
        assert_ne!(p & SUPERPAGE, 0);
        assert_eq!(p & WRITEABLE, 0);
    }

    #[test]
    fn pte_bigpage_sets_bit() {
        let p = build_base(0x10, false, SZ_64K).unwrap();
        assert_ne!(p & BIGPAGE, 0);
        assert_eq!(p & SUPERPAGE, 0);
    }

    #[test]
    fn pte_pfn_overflow_rejected() {
        assert_eq!(
            build_base(V3D_PTE_PFN_MAX, true, SZ_4K),
            Err(MmuError::PfnOutOfRange)
        );
    }

    #[test]
    fn build_base_rejects_unsupported_page_size() {
        // 8 KiB is not one of the three V3D page sizes; upstream's ladder
        // cannot produce it, but the public API can be handed it.
        assert_eq!(
            build_base(0x1234, true, 8 * 1024),
            Err(MmuError::UnsupportedPageSize)
        );
    }

    #[test]
    fn build_base_rejects_pfn_add_overflow() {
        // `pfn + V3D_PAGE_FACTOR` would wrap u32; saturation keeps it an Err.
        assert_eq!(
            build_base(u32::MAX, true, SZ_4K),
            Err(MmuError::PfnOutOfRange)
        );
    }

    #[test]
    fn pick_aligned_1m() {
        let sz1m_pages = (SZ_1M >> V3D_MMU_PAGE_SHIFT) as u32;
        // page=0, pfn=0, remaining=1M → 1M
        assert_eq!(pick_size(0, 0, SZ_1M), SZ_1M);
        // page and pfn both aligned to 1M-in-pages
        assert_eq!(pick_size(sz1m_pages, sz1m_pages, SZ_1M), SZ_1M);
    }

    #[test]
    fn pick_misaligned_page_falls_to_4k() {
        // page=1 is not aligned to 256 (1M/4K), so can't use 1M or 64K
        assert_eq!(pick_size(1, 0, SZ_1M), SZ_4K);
    }

    #[test]
    fn pick_misaligned_pfn_falls_to_4k() {
        // pfn=1 is not aligned to 256
        assert_eq!(pick_size(0, 1, SZ_1M), SZ_4K);
    }

    #[test]
    fn pick_small_remaining_falls_to_64k() {
        // remaining=64K but aligned for 1M → 64K
        let sz64k_pages = (SZ_64K >> V3D_MMU_PAGE_SHIFT) as u32;
        assert_eq!(pick_size(0, 0, SZ_64K), SZ_64K);
        // remaining=2*64K but 1M-aligned addresses → 64K (not enough for 1M)
        assert_eq!(pick_size(sz64k_pages, sz64k_pages, SZ_64K * 2), SZ_64K);
    }

    #[test]
    fn entries_for_size_correct() {
        assert_eq!(entries_for_size(SZ_4K), 1);
        assert_eq!(entries_for_size(SZ_64K), 16);
        assert_eq!(entries_for_size(SZ_1M), 256);
    }
}
