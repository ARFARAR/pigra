// SPDX-License-Identifier: GPL-2.0-only
//! PTE insertion. Mirrors `v3d_mmu.c::v3d_mmu_insert_ptes` (7.2 lines 104-150).
//!
//! Upstream writes `page_address + i` per entry (not the same word N times),
//! meaning each 4K sub-entry of a superpage/bigpage has its own unique pfn —
//! the flag bits are shared but the pfn field increments by 1 per slot.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::pigra_regs::mmu::{
    V3D_MMU_PAGE_SHIFT, V3D_PAGE_FACTOR, V3D_PTE_PFN_MAX, page_size::SZ_4K,
};

use super::error::MmuError;
use super::pte;

/// One sg-table segment: a contiguous physical range.
#[derive(Clone, Copy)]
pub struct SgSegment {
    pub paddr: u64,
    pub len: usize,
}

/// Insert PTEs for segments starting at V3D MMU page index `iova_page`.
///
/// `pt` is the whole page table as a shared view; index `i` = V3D virtual
/// page `i`. Upstream writes `v3d->pt` with plain stores under no lock
/// (`v3d_mmu.c:137`; `v3d_bo_create_finish` drops `mm_lock` before the call,
/// `v3d_bo.c:127-145`), relying on `drm_mm` handing each BO its own range, so
/// every slot here is one `Relaxed` store and several callers may hold the
/// view at once.
/// `num_pages` is the BO's size in V3D MMU pages — upstream's
/// `shmem_obj->base.size >> V3D_MMU_PAGE_SHIFT`, i.e. the length of the
/// `drm_mm` node `[iova_page, iova_page + num_pages)` the caller reserved.
/// `segments` yields contiguous physical ranges that collectively cover the BO.
/// Each segment is broken into the largest aligned page-size run.
///
/// Mirrors upstream `v3d_mmu_insert_ptes` (7.2 `v3d_mmu.c:104-150`) including
/// the per-entry pfn increment (`page_address + i`, `:137`) so every 4K slot
/// has a unique pfn.
///
/// Returns the number of PTE runs written (one per iteration of upstream's
/// `while (len > 0)` loop, `:117-142` — a 4 KiB, 64 KiB or 1 MiB group). The
/// kernel wrapper sums it into `PTE_SEGMENTS_PER_BO`.
///
/// Errors, each an `Err` where upstream `BUG_ON`s, `WARN_ON_ONCE`s or wraps:
/// * `PtAddressOutOfRange` — `[iova_page, iova_page + num_pages)` overflows
///   `u32` or runs past `pt`.
/// * `PfnOutOfRange` — `BUG_ON(pfn + V3D_PAGE_FACTOR >= BIT(24))` (`:122`),
///   including a DMA address whose pfn does not even fit `u32`.
/// * `UnalignedSegment` — a segment length that is not a whole number of
///   4 KiB pages (upstream's `len -= page_size` at `:141` would wrap).
/// * `PageCountMismatch` — `WARN_ON_ONCE(page - bo->node.start != size >>
///   V3D_MMU_PAGE_SHIFT)` (`:145-146`). Checked per run before writing, so no
///   PTE outside `[iova_page, iova_page + num_pages)` is ever touched.
///
/// On `Err` some PTEs inside the range may already be written; the caller
/// unwinds with `remove_ptes(pt, iova_page, num_pages)` + a TLB flush, exactly
/// the range it reserved.
///
/// The bounds check is taken once per run — the run's PTEs are one sub-slice
/// `pt.get(cur_page..run_end)` — so the 1–256 stores of a run carry no
/// per-entry bounds check. Indexing `pt[cur_page + i]` per entry would keep a
/// `panic_bounds_check` branch inside the loop: LLVM cannot prove the index
/// against `pt.len()` through the `u32` arithmetic. A kernel built with
/// `CONFIG_RUST_OVERFLOW_CHECKS` keeps the add-overflow check on
/// `base_pte + i`, unreachable here: the pfn is aligned to `entries` and
/// `< 2^24` (`v3d_mmu.c:122` BUG_ON).
pub fn insert_ptes<I: IntoIterator<Item = SgSegment>>(
    pt: &[AtomicU32],
    iova_page: u32,
    num_pages: u32,
    segments: I,
    writeable: bool,
) -> Result<u32, MmuError> {
    let end = iova_page
        .checked_add(num_pages)
        .ok_or(MmuError::PtAddressOutOfRange)?;
    if (end as usize) > pt.len() {
        return Err(MmuError::PtAddressOutOfRange);
    }
    let mut cur_page = iova_page;
    let mut runs: u32 = 0;
    for seg in segments {
        if !seg.len.is_multiple_of(SZ_4K) {
            return Err(MmuError::UnalignedSegment);
        }
        // `dma_addr >> V3D_MMU_PAGE_SHIFT` into a `u32` (`:114`) silently
        // truncates an address at or above 2^44; refuse it as the out-of-range
        // pfn it is instead.
        let mut pfn =
            u32::try_from(seg.paddr >> V3D_MMU_PAGE_SHIFT).map_err(|_| MmuError::PfnOutOfRange)?;
        let mut remaining = seg.len;
        while remaining > 0 {
            // `BUG_ON(pfn + V3D_PAGE_FACTOR >= BIT(24))` (`:122`); saturating
            // so a pfn near `u32::MAX` is the same `Err`, never a wrap.
            if pfn.saturating_add(V3D_PAGE_FACTOR) >= V3D_PTE_PFN_MAX {
                return Err(MmuError::PfnOutOfRange);
            }
            let page_size = pte::pick_size(cur_page, pfn, remaining);
            // Build the base PTE word (flags | pfn); each slot then adds its
            // sub-index i, mirroring upstream `page_address + i`.
            let base_pte = pte::build_base(pfn, writeable, page_size)?;
            let entries = pte::entries_for_size(page_size);
            // Hoisted bounds check against the BO's own range, not just the
            // table: a run that would cross `end` is the `WARN_ON_ONCE` case
            // (`:145-146`) and must not overwrite the next BO's PTEs.
            let run_end = cur_page
                .checked_add(entries)
                .ok_or(MmuError::PtAddressOutOfRange)?;
            if run_end > end {
                return Err(MmuError::PageCountMismatch {
                    expected: num_pages,
                    actual: run_end - iova_page,
                });
            }
            // `run_end <= end <= pt.len()` (both checked above), so `get`
            // cannot refuse; the `Err` keeps the function panic-free
            // rather than relying on that proof.
            let run = pt
                .get(cur_page as usize..run_end as usize)
                .ok_or(MmuError::PtAddressOutOfRange)?;
            for (slot, i) in run.iter().zip(0..entries) {
                // Upstream: `v3d->pt[page++] = page_address + i; pfn++;`
                // (`v3d_mmu.c:137`). `page_address` already contains pfn;
                // adding i adjusts to the next 4K physical frame within the
                // superpage/bigpage. One `Relaxed` store = one plain `str`.
                slot.store(base_pte + i, Ordering::Relaxed);
            }
            cur_page = run_end;
            // Cannot wrap: `pfn + V3D_PAGE_FACTOR < 2^24` above and
            // `entries <= 256`.
            pfn += entries;
            // `pick_size` never returns more than `remaining`, and both are
            // 4 KiB multiples (checked at segment entry), so this cannot
            // underflow — `checked_sub` keeps it an `Err` if that ever changes.
            remaining = remaining
                .checked_sub(page_size)
                .ok_or(MmuError::UnalignedSegment)?;
            runs += 1;
        }
    }
    if cur_page != end {
        return Err(MmuError::PageCountMismatch {
            expected: num_pages,
            actual: cur_page - iova_page,
        });
    }
    Ok(runs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_pt::{table, words};
    use pigra_regs::mmu::page_size::{SZ_1M, SZ_4K, SZ_64K};
    use pigra_regs::mmu::pte::{BIGPAGE, SUPERPAGE, VALID, WRITEABLE};

    #[test]
    fn single_4k_segment_writes_one_pte() {
        let pt = table(16, 0);
        insert_ptes(
            &pt,
            2,
            1,
            [SgSegment {
                paddr: 0x10_0000,
                len: SZ_4K,
            }],
            true,
        )
        .unwrap();
        let pt = words(&pt);
        assert_ne!(pt[2] & VALID, 0);
        assert_ne!(pt[2] & WRITEABLE, 0);
        assert_eq!(pt[1], 0);
        assert_eq!(pt[3], 0);
    }

    #[test]
    fn one_meg_aligned_segment_uses_superpage_with_incrementing_pfn() {
        let pt = table(256, 0);
        insert_ptes(
            &pt,
            0,
            256,
            [SgSegment {
                paddr: 0,
                len: SZ_1M,
            }],
            true,
        )
        .unwrap();
        let pt = words(&pt);
        // 256 entries each with SUPERPAGE bit set and unique pfn.
        for i in 0..256u32 {
            assert_ne!(
                pt[i as usize] & SUPERPAGE,
                0,
                "entry {} missing superpage",
                i
            );
            // pfn field (lower 28 bits below VALID) should equal i
            let pfn_field = pt[i as usize] & 0x00ff_ffff;
            assert_eq!(pfn_field, i, "entry {} has wrong pfn", i);
        }
    }

    #[test]
    fn out_of_range_iova_returns_err() {
        let pt = table(4, 0);
        let r = insert_ptes(
            &pt,
            0,
            8,
            [SgSegment {
                paddr: 0,
                len: SZ_4K * 8,
            }],
            false,
        );
        assert_eq!(r, Err(MmuError::PtAddressOutOfRange));
    }

    #[test]
    fn two_segments_consecutive_pages() {
        let pt = table(8, 0);
        insert_ptes(
            &pt,
            0,
            2,
            [
                SgSegment {
                    paddr: 0x0000_1000,
                    len: SZ_4K,
                },
                SgSegment {
                    paddr: 0x0000_2000,
                    len: SZ_4K,
                },
            ],
            false,
        )
        .unwrap();
        let pt = words(&pt);
        assert_ne!(pt[0] & VALID, 0);
        assert_ne!(pt[1] & VALID, 0);
        assert_eq!(pt[2], 0);
        // pfn for slot 0 = 0x1000 >> 12 = 1; slot 1 = 2
        assert_eq!(pt[0] & 0x00ff_ffff, 1);
        assert_eq!(pt[1] & 0x00ff_ffff, 2);
    }

    // -- Page-count invariant (v3d_mmu.c:145-146) --------------------------

    #[test]
    fn segments_short_of_bo_size_is_page_count_mismatch() {
        // Segments cover 7 pages, the BO is declared as 8.
        let pt = table(16, 0);
        let r = insert_ptes(
            &pt,
            0,
            8,
            [SgSegment {
                paddr: 0x4000_0000,
                len: 7 * SZ_4K,
            }],
            true,
        );
        assert_eq!(
            r,
            Err(MmuError::PageCountMismatch {
                expected: 8,
                actual: 7
            })
        );
    }

    #[test]
    fn segments_past_bo_size_never_touch_the_next_bo() {
        // Segments cover 9 pages, the BO is declared as 8; slot 8 belongs to
        // the neighbouring BO and must keep its PTE.
        let pt = table(16, 0);
        pt[8].store(0xdead_beef, Ordering::Relaxed);
        let r = insert_ptes(
            &pt,
            0,
            8,
            [SgSegment {
                paddr: 0x4000_1000,
                len: 9 * SZ_4K,
            }],
            true,
        );
        assert_eq!(
            r,
            Err(MmuError::PageCountMismatch {
                expected: 8,
                actual: 9
            })
        );
        let pt = words(&pt);
        assert_eq!(pt[8], 0xdead_beef);
    }

    #[test]
    fn exact_cover_returns_run_count() {
        // 1 MiB superpage run + one 4 KiB run = 2 runs over 257 pages
        // (upstream's `while (len > 0)` iterations, v3d_mmu.c:117).
        let pt = table(512, 0);
        let r = insert_ptes(
            &pt,
            0,
            257,
            [
                SgSegment {
                    paddr: 0x4000_0000,
                    len: SZ_1M,
                },
                SgSegment {
                    paddr: 0x4010_0000,
                    len: SZ_4K,
                },
            ],
            true,
        );
        assert_eq!(r, Ok(2));
        let pt = words(&pt);
        assert_ne!(pt[0] & SUPERPAGE, 0);
        assert_eq!(pt[256] & (SUPERPAGE | BIGPAGE), 0);
        assert_eq!(pt[256] & 0x00ff_ffff, 0x4010_0000 >> 12);
    }

    // -- Overflow of the pfn and length arithmetic -------------------------

    #[test]
    fn sub_page_segment_length_is_err_not_wrap() {
        // Upstream `len -= SZ_4K` on `len = 0x800` wraps an unsigned int.
        let pt = table(4, 0);
        let r = insert_ptes(
            &pt,
            0,
            1,
            [SgSegment {
                paddr: 0x4000_0000,
                len: 0x800,
            }],
            true,
        );
        assert_eq!(r, Err(MmuError::UnalignedSegment));
    }

    #[test]
    fn dma_address_beyond_u32_pfn_is_err_not_truncated() {
        // paddr >> 12 = 2^32 would truncate to pfn 0 under `as u32`.
        let pt = table(4, 0);
        let r = insert_ptes(
            &pt,
            0,
            1,
            [SgSegment {
                paddr: 1u64 << 44,
                len: SZ_4K,
            }],
            true,
        );
        assert_eq!(r, Err(MmuError::PfnOutOfRange));
        let pt = words(&pt);
        assert_eq!(pt[0], 0);
    }

    #[test]
    fn pfn_at_bug_on_limit_is_err() {
        // First pfn for which `pfn + V3D_PAGE_FACTOR >= BIT(24)` (v3d_mmu.c:122).
        let pfn = V3D_PTE_PFN_MAX - V3D_PAGE_FACTOR;
        let pt = table(4, 0);
        let r = insert_ptes(
            &pt,
            0,
            1,
            [SgSegment {
                paddr: (pfn as u64) << V3D_MMU_PAGE_SHIFT,
                len: SZ_4K,
            }],
            true,
        );
        assert_eq!(r, Err(MmuError::PfnOutOfRange));
    }

    #[test]
    fn range_end_overflowing_u32_is_err() {
        let pt = table(4, 0);
        let r = insert_ptes(&pt, u32::MAX, 2, [], true);
        assert_eq!(r, Err(MmuError::PtAddressOutOfRange));
    }

    #[test]
    fn aligned_64k_uses_bigpage() {
        let pt = table(32, 0);
        let r = insert_ptes(
            &pt,
            0,
            16,
            [SgSegment {
                paddr: 0x4001_0000,
                len: SZ_64K,
            }],
            true,
        );
        assert_eq!(r, Ok(1));
        let base = WRITEABLE | VALID | BIGPAGE | (0x4001_0000u32 >> 12);
        let pt = words(&pt);
        assert_eq!(pt[0], base);
        assert_eq!(pt[15], base + 15);
        assert_eq!(pt[16], 0);
    }

    #[test]
    fn misaligned_page_falls_back_to_4k() {
        // iova_page = 1 is not a multiple of 16, so the 64 KiB arm of the
        // ladder (v3d_mmu.c:128-129) is refused and 16 separate 4 KiB runs
        // are written.
        let pt = table(32, 0);
        let r = insert_ptes(
            &pt,
            1,
            16,
            [SgSegment {
                paddr: 0x4001_0000,
                len: SZ_64K,
            }],
            true,
        );
        assert_eq!(r, Ok(16));
        let pt = words(&pt);
        let pfn_base = 0x4001_0000u32 >> 12;
        for i in 0..16u32 {
            let e = pt[1 + i as usize];
            assert_eq!(e & (BIGPAGE | SUPERPAGE), 0, "slot {i}");
            assert_eq!(e, WRITEABLE | VALID | (pfn_base + i), "slot {i}");
        }
    }
}
