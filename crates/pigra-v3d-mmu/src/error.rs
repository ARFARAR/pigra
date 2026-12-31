// SPDX-License-Identifier: GPL-2.0-only
//! Error types returned by the MMU mirror.

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum MmuError {
    /// The MMUC flush never went idle within `max_iters`: the first wait of
    /// `v3d_mmu_flush_all_locked` (7.2 `v3d_mmu.c:52-53`), upstream's
    /// «MMUC flush wait idle failed» (`:55`).
    MmucFlushTimeout,
    /// The MMUC flush went idle but the TLB clear did not within `max_iters`:
    /// the second wait (`v3d_mmu.c:62-63`), upstream's «MMU TLB clear wait
    /// idle failed» (`:65`).
    TlbClearTimeout,
    /// A PTE index would exceed the page-table slice length.
    /// Mirrors the implicit bounds in `v3d_mmu_insert_ptes` / `v3d_mmu_remove_ptes`.
    PtAddressOutOfRange,
    /// The PFN of an attempted PTE write would exceed `V3D_PTE_PFN_MAX`.
    /// Mirrors `BUG_ON(pfn + V3D_PAGE_FACTOR >= BIT(24))` in `v3d_mmu_insert_ptes`.
    PfnOutOfRange,
    /// IOVA allocator exhausted (free-list could not satisfy the request).
    IovaExhausted,
    /// `build_base` was handed a page size outside {4 KiB, 64 KiB, 1 MiB}.
    /// Upstream has no such case — `v3d_mmu_insert_ptes` picks the size from
    /// a closed if/else ladder whose final arm is `SZ_4K` (v3d_mmu.c:124-134),
    /// so the size is structurally one of the three. Our mirror splits that
    /// ladder into `pick_size` + `build_base`, which makes the open case
    /// reachable through the public API; it is an `Err`, never a panic.
    UnsupportedPageSize,
    /// `IovaAllocator::free` was handed a range that is not inside
    /// `[start_page, end_page)`, or whose `page + num_pages` overflows `u32`.
    /// Upstream's equivalent is `drm_mm_remove_node` on a node the allocator
    /// never handed out — a `BUG_ON`-class corruption, surfaced as `Err`.
    IovaOutOfRange,
    /// `IovaAllocator::free` was handed a range that overlaps an already-free
    /// range (double free).
    IovaOverlap,
    /// `IovaAllocator::free` needed a new free-list slot and the fixed-capacity
    /// array is full. The range is not inserted; the caller must surface this
    /// rather than assume the pages came back.
    FreeListFull,
    /// `insert_ptes` wrote a different number of PTEs than the BO spans.
    /// Mirrors the page-count `WARN_ON_ONCE` of 7.2 `v3d_mmu.c:145-146`
    /// (`page - bo->node.start != shmem_obj->base.size >> V3D_MMU_PAGE_SHIFT`).
    /// `actual < expected`: the
    /// segments ran out early and the tail of the range has no PTEs (V3D
    /// faults on first access). `actual > expected`: the next run would cross
    /// the end of the BO's range — it is refused before it is written, so a
    /// neighbouring BO's PTEs are never overwritten; `actual` is then the page
    /// count that run would have reached.
    PageCountMismatch { expected: u32, actual: u32 },
    /// An sg segment's length is not a multiple of the 4 KiB
    /// V3D MMU page. Upstream's walk (`v3d_mmu.c:115-141`) would subtract
    /// `SZ_4K` from an `unsigned int len` smaller than it and wrap; the mirror
    /// refuses instead of wrapping.
    UnalignedSegment,
}
