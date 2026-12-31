// SPDX-License-Identifier: GPL-2.0-only
//! IOVA allocator for V3D virtual address space.
//!
//! Pi 5 has a single V3D instance whose 4 GiB virtual address space backs
//! every V3D BO. Mesa's BO cache and per-job overflow chunks rapidly recycle
//! ranges. This module implements a best-fit range allocator with
//! coalesce-on-free, mirroring how upstream v3d drives `drm_mm` (cites in this
//! paragraph and the next are 7.4): `drm_mm_init` (`v3d_gem.c:337`),
//! `drm_mm_insert_node_generic(…, align, 0, 0)` (`v3d_bo.c:132-134`) and
//! `drm_mm_remove_node` (`v3d_bo.c:57`).
//!
//! Placement is that call's mode 0, `DRM_MM_INSERT_BEST` (`drm_mm.h:79`), as
//! `drm_mm_insert_node_in_range` runs it over the whole pool (`drm_mm.h:434-442`,
//! `drm_mm.c:515-612`; v3d sets no `color_adjust`, `drm_mm.c:933`):
//!  * drm_mm keeps its holes in a tree by size, largest first, an equal size
//!    going right of the holes already there (`insert_hole_size`,
//!    `drm_mm.c:221-240`): in order, descending size, ties oldest first.
//!  * The walk starts at `best_hole` (`drm_mm.c:306-324`), the last hole the
//!    size fits — the smallest, the newest among equals — and steps to
//!    `rb_prev` (`drm_mm.c:422-423`): the next older hole of that size, then the
//!    newest of the next larger size. When no hole is as large as the
//!    request, -ENOSPC at once (`drm_mm.c:531-532`).
//!  * In a hole the node starts at the hole's start rounded up to the
//!    alignment, and a hole it then no longer fits is skipped
//!    (`drm_mm.c:569-589`).
//!  * A hole takes its place among equals when `add_hole` inserts it
//!    (`drm_mm.c:267-280`): a placement re-adds the head piece, then the tail
//!    (`drm_mm.c:601-605`); a remove re-adds the one merged hole
//!    (`drm_mm.c:644-646`); `drm_mm_init` adds the whole range (`drm_mm.c:946`).
//!
//! Here each free range carries a `stamp`, the order of that `add_hole`
//! (larger = newer), and `alloc` makes one pass over the address-sorted array:
//! of the ranges the node fits in, it takes the least by (`len`, newest
//! `stamp`). The order is total, so that is the first hole the walk above
//! accepts. The pass is `O(live ranges)` with no early stop.
//!
//! Design choices forced by surrounding constraints:
//!  * `IovaAllocator::new` must stay `const fn` — it backs the module-static
//!    `V3D_IOVA_ALLOC` in `kernel/v3d/driver.rs`. That rules out `Vec`-backed
//!    storage (no `Vec::new` in `const`-friendly form here) and any std/spin
//!    mutex with a non-`const` constructor.
//!  * The crate is strict `no_std` with no `alloc` dependency anywhere in
//!    the workspace mirror crates; introducing one for a single allocator
//!    would change the build surface. Instead we use a fixed-capacity slot
//!    array sized to absorb worst-case fragmentation under Mesa's churn
//!    patterns (per-job overflow chunks free out-of-order).
//!  * Interior mutability uses an `AtomicBool` test-and-set spin guard. The
//!    critical section is `O(live ranges)` (their peak is
//!    `IovaAllocator::free_ranges_peak`, deviation DEV-131) and contention is
//!    bounded by the IRQ-thread + ioctl-thread pair, so a 1-cache-line spin
//!    is cheaper than a real mutex.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use super::error::MmuError;
use crate::pigra_regs::mmu::{
    V3D_MMU_PAGE_SHIFT,
    page_size::{SZ_1M, SZ_4K, SZ_64K},
};

/// Maximum number of disjoint free ranges held simultaneously (deviation
/// DEV-131: drm_mm keeps each hole in its node and has no such limit).
///
/// Each free range collapses with both neighbours on free, so the live count
/// equals `1 + holes_caused_by_out_of_order_frees`. Mesa's BO cache + V3D
/// overflow workqueue produce O(active_BOs) holes in pathological cases.
/// Each entry is 16 bytes (`FreeRange`: start, len, stamp): 256 KiB per static
/// allocator, in `.data` (not `.bss`) when `start_page` is not 0. What a run
/// used of it is `IovaAllocator::free_ranges_peak`. The value leaves room for
/// the fragmentation of glmark2 `terrain` at 4K.
const MAX_FREE_RANGES: usize = 16384;

/// A single contiguous free range, expressed in pages.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct FreeRange {
    start: u32,
    len: u32,
    /// When drm_mm would have `add_hole`d this hole (module doc): larger =
    /// newer. Orders equal-size holes as `insert_hole_size` does
    /// (`drm_mm.c:221-240`).
    stamp: u64,
}

/// The inner state guarded by the spin lock. Kept out of the public surface.
struct Inner {
    /// Sorted ascending by `start`. The `valid_len` prefix is the live data.
    ranges: [FreeRange; MAX_FREE_RANGES],
    valid_len: usize,
    /// The `stamp` the next hole gets. An `alloc` takes at most two, a `free`
    /// one, so at a billion allocs a second `u64` lasts ~290 years: it does not
    /// wrap in practice (`wrapping_add` keeps a panic path out of the build).
    next_stamp: u64,
    /// Set on first `alloc` / `free` to seed the pool with a single full-range
    /// entry. Allows `IovaAllocator::new` to stay `const fn` without paying
    /// for a per-call branch in `alloc` once initialised.
    initialised: bool,
}

impl Inner {
    /// The stamp of a hole `add_hole` inserts now (`drm_mm.c:267-280`).
    fn fresh_stamp(&mut self) -> u64 {
        let stamp = self.next_stamp;
        self.next_stamp = stamp.wrapping_add(1);
        stamp
    }

    /// Where `alloc_aligned(num_pages, align)` puts the node: the index of
    /// the range it takes and the node's first page, or `None` for -ENOSPC.
    /// Of the ranges the node fits in once its start is rounded up to `align`
    /// (`align >= 1`), the smallest, the newest among equals — the first the
    /// `DRM_MM_INSERT_BEST` walk accepts (module doc).
    ///
    /// A range that would keep both a head and a tail needs one more slot;
    /// while the list is full it is skipped, not corrupted, and the search
    /// goes on (drm_mm keeps each hole in a node and has no such limit). So a
    /// range this returns needs a new slot only if one is free.
    fn best_fit(&self, num_pages: u32, align: u32) -> Option<(usize, u32)> {
        let mut best: Option<(usize, FreeRange, u32)> = None;
        for (i, r) in self.ranges[..self.valid_len].iter().enumerate() {
            let Some(aligned) = r.start.checked_next_multiple_of(align) else {
                continue;
            };
            let head = aligned - r.start;
            let Some(need) = head.checked_add(num_pages) else {
                continue;
            };
            if r.len < need {
                continue;
            }
            if head > 0 && r.len > need && self.valid_len >= MAX_FREE_RANGES {
                continue;
            }
            let wins = match best {
                None => true,
                Some((_, b, _)) => r.len < b.len || (r.len == b.len && r.stamp > b.stamp),
            };
            if wins {
                best = Some((i, *r, aligned));
            }
        }
        best.map(|(i, _, aligned)| (i, aligned))
    }
}

/// Best-fit (`DRM_MM_INSERT_BEST`) range allocator with coalesce-on-free.
///
/// `start_page` and `end_page` define the IOVA range in MMU pages (not bytes).
/// Mirrors upstream `drm_mm_init(&v3d->mm, 1, pt_size / sizeof(u32) - 1)` —
/// page 0 is reserved for invalid-fault trap redirection.
pub struct IovaAllocator {
    start_page: u32,
    end_page: u32,
    inner: UnsafeCell<Inner>,
    /// Spin guard for `inner`. `false` = unlocked.
    lock: AtomicBool,
    /// Highest `start + num_pages` ever returned from `alloc`, for diagnostic
    /// high-water-mark reporting. Updated lock-free (no `inner` access needed).
    high_water: AtomicU32,
    /// Largest `valid_len` seen (`free_ranges_peak`); updated under `lock`.
    ranges_peak: AtomicU32,
}

// SAFETY: All access to `inner` is gated by `lock` (AtomicBool spin). The
// spin guard serialises &-shared producers and consumers across threads.
unsafe impl Sync for IovaAllocator {}

impl IovaAllocator {
    /// Create a new allocator spanning `[start_page, end_page)`.
    pub const fn new(start_page: u32, end_page: u32) -> Self {
        Self {
            start_page,
            end_page,
            inner: UnsafeCell::new(Inner {
                ranges: [FreeRange {
                    start: 0,
                    len: 0,
                    stamp: 0,
                }; MAX_FREE_RANGES],
                valid_len: 0,
                next_stamp: 0,
                initialised: false,
            }),
            lock: AtomicBool::new(false),
            high_water: AtomicU32::new(0),
            ranges_peak: AtomicU32::new(0),
        }
    }

    /// Acquire the spin lock around `inner` and run `f`.
    #[inline]
    fn with_inner<R>(&self, f: impl FnOnce(&mut Inner) -> R) -> R {
        while self
            .lock
            .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            core::hint::spin_loop();
        }
        // SAFETY: lock acquired; we are the sole writer until release below.
        let inner = unsafe { &mut *self.inner.get() };
        if !inner.initialised {
            // A fresh drm_mm: `drm_mm_init` adds the whole range (drm_mm.c:946).
            inner.next_stamp = 0;
            let total = self.end_page.saturating_sub(self.start_page);
            if total > 0 {
                let stamp = inner.fresh_stamp();
                inner.ranges[0] = FreeRange {
                    start: self.start_page,
                    len: total,
                    stamp,
                };
                inner.valid_len = 1;
            }
            inner.initialised = true;
        }
        let r = f(inner);
        // `valid_len <= MAX_FREE_RANGES` fits `u32`.
        self.ranges_peak
            .fetch_max(inner.valid_len as u32, Ordering::Relaxed);
        self.lock.store(false, Ordering::Release);
        r
    }

    /// Allocate `num_pages` contiguous V3D pages from the bottom of the
    /// smallest free range they fit, the newest among equals
    /// (`DRM_MM_INSERT_BEST`, module doc).
    ///
    /// Returns `Ok(first_page)` on success, `Err(IovaExhausted)` if no free
    /// range is large enough. Same as [`Self::alloc_aligned`] with no
    /// alignment constraint.
    pub fn alloc(&self, num_pages: u32) -> Result<u32, MmuError> {
        self.alloc_aligned(num_pages, 1)
    }

    /// Allocate `num_pages` contiguous V3D pages whose first page is a
    /// multiple of `align_pages`, placed as `DRM_MM_INSERT_BEST` places them
    /// (module doc): the smallest free range the aligned node fits, the
    /// newest among equals, the node at its first aligned page.
    ///
    /// Mirrors upstream's `drm_mm_insert_node_generic(&v3d->mm, &bo->node,
    /// size >> SHIFT, align >> SHIFT, 0, 0)` (7.4 `v3d_bo.c:132-134`);
    /// `align_pages` of 0 or 1 means "no constraint", as in `drm_mm`
    /// (`drm_mm.c:534-535`). The pages skipped to reach alignment stay in the
    /// free list as their own range. A candidate range that would need a new
    /// free-list slot for that head while the list is full is skipped, not
    /// corrupted — the search continues and ends in `Err(IovaExhausted)` if
    /// nothing else fits.
    pub fn alloc_aligned(&self, num_pages: u32, align_pages: u32) -> Result<u32, MmuError> {
        if num_pages == 0 {
            return Err(MmuError::IovaExhausted);
        }
        let align = align_pages.max(1);
        let start = self.with_inner(|inner| -> Result<u32, MmuError> {
            let (i, aligned) = inner
                .best_fit(num_pages, align)
                .ok_or(MmuError::IovaExhausted)?;
            // `best_fit` proved `aligned - r.start + num_pages <= r.len`.
            let r = inner.ranges[i];
            let head = aligned - r.start;
            let tail_start = aligned + num_pages;
            let tail_len = r.len - head - num_pages;
            // `rm_hole`, then `add_hole` of the head piece, then of the tail
            // (drm_mm.c:601-605): the tail is the newer.
            match (head, tail_len) {
                (0, 0) => {
                    // Exact fit — remove the slot.
                    for j in i..inner.valid_len - 1 {
                        inner.ranges[j] = inner.ranges[j + 1];
                    }
                    inner.valid_len -= 1;
                }
                (0, _) => {
                    let stamp = inner.fresh_stamp();
                    inner.ranges[i] = FreeRange {
                        start: tail_start,
                        len: tail_len,
                        stamp,
                    };
                }
                (_, 0) => {
                    let stamp = inner.fresh_stamp();
                    inner.ranges[i] = FreeRange {
                        len: head,
                        stamp,
                        ..r
                    };
                }
                (_, _) => {
                    // Head and tail both survive: one extra slot, which
                    // `best_fit` only offers while one is free.
                    for j in (i + 1..inner.valid_len).rev() {
                        inner.ranges[j + 1] = inner.ranges[j];
                    }
                    let head_stamp = inner.fresh_stamp();
                    let tail_stamp = inner.fresh_stamp();
                    inner.ranges[i] = FreeRange {
                        len: head,
                        stamp: head_stamp,
                        ..r
                    };
                    inner.ranges[i + 1] = FreeRange {
                        start: tail_start,
                        len: tail_len,
                        stamp: tail_stamp,
                    };
                    inner.valid_len += 1;
                }
            }
            Ok(aligned)
        })?;
        // Track high-water mark outside the lock (monotonic max).
        let end = start.saturating_add(num_pages);
        let mut prev = self.high_water.load(Ordering::Relaxed);
        while end > prev {
            match self.high_water.compare_exchange_weak(
                prev,
                end,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => break,
                Err(observed) => prev = observed,
            }
        }
        Ok(start)
    }

    /// Free a previously-allocated `[page, page + num_pages)` range.
    ///
    /// Inserts the range into the sorted free list and coalesces with
    /// adjacent neighbours.
    ///
    /// Every way this can go wrong is an `Err`, never a panic: the mirror runs
    /// under `panic = "abort"`, where a panic is a kernel panic. Upstream's
    /// counterpart is `drm_mm_remove_node` on a node the allocator never handed
    /// out, a `BUG_ON`-class corruption.
    ///
    /// * `IovaOutOfRange` — `page + num_pages` overflows `u32`, or the range
    ///   is not inside `[start_page, end_page)`.
    /// * `IovaOverlap` — the range intersects an already-free range (double
    ///   free).
    /// * `FreeListFull` — a new slot was needed and the fixed-capacity array
    ///   is full; the range is not returned to the pool.
    ///
    /// On `Err` the free list is left exactly as it was, so a caller that
    /// surfaces the error does not also corrupt the allocator.
    pub fn free(&self, page: u32, num_pages: u32) -> Result<(), MmuError> {
        if num_pages == 0 {
            return Ok(());
        }
        let end = page
            .checked_add(num_pages)
            .ok_or(MmuError::IovaOutOfRange)?;
        if page < self.start_page || end > self.end_page {
            return Err(MmuError::IovaOutOfRange);
        }
        self.with_inner(|inner| -> Result<(), MmuError> {
            // Find insertion index by binary search on `start`.
            let mut lo = 0usize;
            let mut hi = inner.valid_len;
            while lo < hi {
                let mid = (lo + hi) / 2;
                if inner.ranges[mid].start < page {
                    lo = mid + 1;
                } else {
                    hi = mid;
                }
            }
            let idx = lo;
            // Overlap check vs neighbours. `saturating_add` because a
            // corrupted neighbour must still yield `Err`, not an overflow
            // panic in a debug build.
            if idx > 0 {
                let prev = inner.ranges[idx - 1];
                if prev.start.saturating_add(prev.len) > page {
                    return Err(MmuError::IovaOverlap);
                }
            }
            if idx < inner.valid_len && end > inner.ranges[idx].start {
                return Err(MmuError::IovaOverlap);
            }
            // Try left-coalesce.
            let coalesce_left = idx > 0 && {
                let prev = inner.ranges[idx - 1];
                prev.start.saturating_add(prev.len) == page
            };
            // Try right-coalesce.
            let coalesce_right = idx < inner.valid_len && inner.ranges[idx].start == end;
            // The merged (or new) range is the newest hole: `drm_mm_remove_node`
            // re-adds it (drm_mm.c:644-646). Stamped only once nothing can fail.
            match (coalesce_left, coalesce_right) {
                (true, true) => {
                    // Merge prev + new + next into prev; drop next slot.
                    let next = inner.ranges[idx];
                    inner.ranges[idx - 1].len = inner.ranges[idx - 1]
                        .len
                        .saturating_add(num_pages)
                        .saturating_add(next.len);
                    inner.ranges[idx - 1].stamp = inner.fresh_stamp();
                    for j in idx..inner.valid_len - 1 {
                        inner.ranges[j] = inner.ranges[j + 1];
                    }
                    inner.valid_len -= 1;
                }
                (true, false) => {
                    inner.ranges[idx - 1].len = inner.ranges[idx - 1].len.saturating_add(num_pages);
                    inner.ranges[idx - 1].stamp = inner.fresh_stamp();
                }
                (false, true) => {
                    inner.ranges[idx].start = page;
                    inner.ranges[idx].len = inner.ranges[idx].len.saturating_add(num_pages);
                    inner.ranges[idx].stamp = inner.fresh_stamp();
                }
                (false, false) => {
                    if inner.valid_len >= MAX_FREE_RANGES {
                        return Err(MmuError::FreeListFull);
                    }
                    for j in (idx..inner.valid_len).rev() {
                        inner.ranges[j + 1] = inner.ranges[j];
                    }
                    let stamp = inner.fresh_stamp();
                    inner.ranges[idx] = FreeRange {
                        start: page,
                        len: num_pages,
                        stamp,
                    };
                    inner.valid_len += 1;
                }
            }
            Ok(())
        })
    }

    /// Reset the allocator: discard the free list and re-seed with a single
    /// full-range entry. Used by PinnedDrop on module unload as a safety net
    /// (ELF `.data` is re-mapped fresh on each insmod, but resetting here
    /// makes the contract explicit and protects against any hypothetical
    /// `.ko` relocation quirk that might preserve state across rmmod).
    pub fn reset(&self) {
        self.with_inner(|inner| {
            inner.valid_len = 0;
            inner.initialised = false;
        });
        self.high_water.store(0, Ordering::Release);
        self.ranges_peak.store(0, Ordering::Release);
    }

    /// The most free ranges the list ever held at once, of
    /// `MAX_FREE_RANGES`: what a run used of the capacity drm_mm does not
    /// have (deviation DEV-131). Monotonic; zero after `reset`.
    pub fn free_ranges_peak(&self) -> u32 {
        self.ranges_peak.load(Ordering::Relaxed)
    }

    /// Returns the page `alloc(1)` would return now — the start of the
    /// smallest free range, the newest among equals (`DRM_MM_INSERT_BEST`) —
    /// or `end_page` if the pool is completely exhausted. Diagnostic only.
    pub fn snapshot_next(&self) -> u32 {
        self.with_inner(|inner| inner.best_fit(1, 1).map_or(self.end_page, |(_, page)| page))
    }

    /// Total pool capacity (`end_page - start_page`). Constant across the
    /// allocator's lifetime; useful as the denominator for high-water-mark
    /// reporting.
    pub fn pool_capacity_pages(&self) -> u32 {
        self.end_page.saturating_sub(self.start_page)
    }

    /// Highest `start + num_pages` ever returned from a successful `alloc`.
    /// Monotonic; never decreases except on `reset`.
    pub fn high_water_mark(&self) -> u32 {
        self.high_water.load(Ordering::Relaxed)
    }
}

/// Mirror of the alignment ladder in `v3d_bo_create_finish` (7.2
/// `v3d_bo.c:118-125`), in V3D MMU pages (`align >> V3D_MMU_PAGE_SHIFT`,
/// `:134`) — the value to hand [`IovaAllocator::alloc_aligned`].
///
/// `huge_mnt` is upstream's `drm_gem_get_huge_mnt(obj->dev) != NULL`: only a
/// device whose shmem is mounted on a huge-page tmpfs (`v3d_huge_mnt_init`,
/// 7.2 `v3d_gem.c:283-298`, needs `CONFIG_TRANSPARENT_HUGEPAGE` + the
/// `super_pages` modparam) aligns above 4 KiB, because only then can the
/// backing pages be physically contiguous at 64 KiB / 1 MiB and let
/// `v3d_mmu_insert_ptes` pick a bigpage / superpage.
pub fn bo_align_pages(size_bytes: usize, huge_mnt: bool) -> u32 {
    let align = if !huge_mnt {
        SZ_4K
    } else if size_bytes >= SZ_1M {
        SZ_1M
    } else if size_bytes >= SZ_64K {
        SZ_64K
    } else {
        SZ_4K
    };
    (align >> V3D_MMU_PAGE_SHIFT) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Read the live free-list contents under the lock for inspection.
    fn ranges(a: &IovaAllocator) -> std::vec::Vec<(u32, u32)> {
        a.with_inner(|inner| {
            let mut v = std::vec::Vec::new();
            for r in &inner.ranges[..inner.valid_len] {
                v.push((r.start, r.len));
            }
            v
        })
    }

    /// Deviation DEV-131: the free list has a capacity drm_mm does not have;
    /// `free_ranges_peak` is what a run used of it.
    #[test]
    fn free_ranges_peak_is_the_most_ranges_ever_held() {
        let a = IovaAllocator::new(1, 100);
        assert_eq!(a.free_ranges_peak(), 0);
        for want in 1..=5 {
            assert_eq!(a.alloc(1), Ok(want));
        }
        // Pages 1..=5 taken: one range, the tail.
        assert_eq!(a.free_ranges_peak(), 1);
        a.free(2, 1).unwrap();
        a.free(4, 1).unwrap();
        // Holes at 2 and 4 and the tail.
        assert_eq!(ranges(&a).len(), 3);
        assert_eq!(a.free_ranges_peak(), 3);
        a.free(3, 1).unwrap();
        // 2..=4 is one hole again: the peak does not come down.
        assert_eq!(ranges(&a).len(), 2);
        assert_eq!(a.free_ranges_peak(), 3);
        a.reset();
        assert_eq!(a.free_ranges_peak(), 0);
    }

    // -- Basic allocation -------------------------------------------------

    #[test]
    fn alloc_in_order() {
        let a = IovaAllocator::new(1, 100);
        assert_eq!(a.alloc(10), Ok(1));
        assert_eq!(a.alloc(20), Ok(11));
        assert_eq!(a.alloc(5), Ok(31));
    }

    #[test]
    fn alloc_exhausted() {
        let a = IovaAllocator::new(1, 10);
        assert_eq!(a.alloc(5), Ok(1));
        assert_eq!(a.alloc(4), Ok(6));
        assert_eq!(a.alloc(2), Err(MmuError::IovaExhausted));
    }

    #[test]
    fn alloc_exactly_fits() {
        let a = IovaAllocator::new(0, 10);
        assert_eq!(a.alloc(10), Ok(0));
        assert_eq!(a.alloc(1), Err(MmuError::IovaExhausted));
    }

    #[test]
    fn free_lifo_succeeds_and_realloc_returns_same() {
        let a = IovaAllocator::new(0, 100);
        let p = a.alloc(10).unwrap();
        assert!(a.free(p, 10).is_ok());
        assert_eq!(a.alloc(10), Ok(p));
    }

    #[test]
    fn reset_returns_cursor_to_start_page() {
        let a = IovaAllocator::new(1, 100);
        let _ = a.alloc(7).unwrap();
        let _ = a.alloc(13).unwrap();
        a.reset();
        assert_eq!(a.alloc(50).unwrap(), 1);
    }

    // -- Free and coalesce ------------------------------------------------

    #[test]
    fn alloc_basic() {
        let a = IovaAllocator::new(1, 100);
        assert_eq!(a.alloc(10), Ok(1));
        assert_eq!(a.alloc(5), Ok(11));
    }

    #[test]
    fn alloc_until_exhausted() {
        let a = IovaAllocator::new(1, 11);
        assert_eq!(a.alloc(5), Ok(1));
        assert_eq!(a.alloc(5), Ok(6));
        assert_eq!(a.alloc(1), Err(MmuError::IovaExhausted));
    }

    #[test]
    fn free_returns_range() {
        let a = IovaAllocator::new(1, 100);
        let p = a.alloc(10).unwrap();
        assert_eq!(p, 1);
        a.free(p, 10).unwrap();
        assert_eq!(a.alloc(10), Ok(1));
    }

    #[test]
    fn free_coalesce_left() {
        // alloc a=10 @1, b=10 @11; free b then a → one block (1, 99).
        let a = IovaAllocator::new(1, 100);
        let pa = a.alloc(10).unwrap();
        let pb = a.alloc(10).unwrap();
        a.free(pb, 10).unwrap();
        a.free(pa, 10).unwrap();
        assert_eq!(ranges(&a), std::vec![(1, 99)]);
    }

    #[test]
    fn free_coalesce_right() {
        // alloc a=10 @1, b=10 @11; free a then b → one block (1, 99).
        let a = IovaAllocator::new(1, 100);
        let pa = a.alloc(10).unwrap();
        let pb = a.alloc(10).unwrap();
        a.free(pa, 10).unwrap();
        a.free(pb, 10).unwrap();
        assert_eq!(ranges(&a), std::vec![(1, 99)]);
    }

    #[test]
    fn free_coalesce_both() {
        // a/b/c contiguous; free a, free c (no coalesce yet), then free b → one block.
        let a = IovaAllocator::new(1, 100);
        let pa = a.alloc(10).unwrap();
        let pb = a.alloc(10).unwrap();
        let pc = a.alloc(10).unwrap();
        a.free(pa, 10).unwrap();
        a.free(pc, 10).unwrap();
        // Now the free-list has 3 entries: [pa..pa+10), [pc..pc+10), [pc+10..end).
        a.free(pb, 10).unwrap();
        assert_eq!(ranges(&a), std::vec![(1, 99)]);
    }

    #[test]
    fn free_no_coalesce_when_gap() {
        // a/b/c contiguous; free a and c, leaving b allocated as a hole.
        let a = IovaAllocator::new(1, 100);
        let pa = a.alloc(10).unwrap();
        let _pb = a.alloc(10).unwrap();
        let pc = a.alloc(10).unwrap();
        a.free(pa, 10).unwrap();
        a.free(pc, 10).unwrap();
        // Expect three free chunks: [1..11), [21..31), [31..100) — last two
        // auto-coalesce on c's free since they are adjacent.
        assert_eq!(ranges(&a), std::vec![(1, 10), (21, 79)]);
    }

    #[test]
    fn alloc_best_fit_picks_the_small_front_hole() {
        // Build pool with two holes: a small one at the front, a big one at the back.
        let a = IovaAllocator::new(1, 100);
        let p1 = a.alloc(5).unwrap(); // [1..6)
        let p2 = a.alloc(50).unwrap(); // [6..56)
        a.free(p1, 5).unwrap(); // hole [1..6) (size 5)
        // remaining free list: [(1,5), (56, 44)]
        let got = a.alloc(4).unwrap();
        assert_eq!(got, 1, "best-fit should pick the smaller hole");
        let _ = p2;
    }

    #[test]
    fn alloc_best_fit_skips_too_small() {
        let a = IovaAllocator::new(1, 100);
        let p1 = a.alloc(3).unwrap(); // [1..4)
        let _p2 = a.alloc(10).unwrap(); // [4..14)
        let p3 = a.alloc(20).unwrap(); // [14..34)
        a.free(p1, 3).unwrap(); // small hole 3
        a.free(p3, 20).unwrap(); // larger hole 20 + tail collapse
        // free list: [(1, 3), (14, 86)]
        let got = a.alloc(5).unwrap();
        assert_eq!(got, 14, "best-fit should skip the size-3 hole");
    }

    #[test]
    fn high_water_mark_tracks_max() {
        let a = IovaAllocator::new(1, 100);
        assert_eq!(a.high_water_mark(), 0);
        let p1 = a.alloc(10).unwrap(); // hw = 11
        assert_eq!(a.high_water_mark(), 11);
        let p2 = a.alloc(20).unwrap(); // hw = 31
        assert_eq!(a.high_water_mark(), 31);
        a.free(p2, 20).unwrap();
        // hw stays at the maximum-ever, not the current top.
        assert_eq!(a.high_water_mark(), 31);
        a.free(p1, 10).unwrap();
        assert_eq!(a.high_water_mark(), 31);
        // A smaller subsequent alloc must NOT shrink the high-water mark.
        let _ = a.alloc(5).unwrap();
        assert_eq!(a.high_water_mark(), 31);
    }

    // -- Err branches of `free` -------------------------------------------

    #[test]
    fn free_rejects_range_below_pool() {
        let a = IovaAllocator::new(10, 100);
        assert_eq!(a.free(5, 3), Err(MmuError::IovaOutOfRange));
    }

    #[test]
    fn free_rejects_range_above_pool() {
        let a = IovaAllocator::new(10, 100);
        assert_eq!(a.free(95, 10), Err(MmuError::IovaOutOfRange));
    }

    #[test]
    fn free_rejects_page_count_overflow() {
        let a = IovaAllocator::new(1, 100);
        // page + num_pages wraps u32.
        assert_eq!(a.free(u32::MAX, 2), Err(MmuError::IovaOutOfRange));
    }

    #[test]
    fn free_rejects_overlap_with_prior_range() {
        // [1..11) allocated then freed twice: the second free overlaps the
        // free range that starts BELOW it.
        let a = IovaAllocator::new(1, 100);
        let p = a.alloc(10).unwrap();
        a.free(p, 10).unwrap();
        assert_eq!(a.free(p + 5, 3), Err(MmuError::IovaOverlap));
    }

    #[test]
    fn free_rejects_overlap_with_next_range() {
        // Free the tail hole first, then free a range that runs into it.
        let a = IovaAllocator::new(1, 100);
        let pa = a.alloc(10).unwrap(); // [1..11)
        let pb = a.alloc(10).unwrap(); // [11..21)
        a.free(pb, 10).unwrap(); // free list: [(11, 89)]
        assert_eq!(a.free(pa, 15), Err(MmuError::IovaOverlap));
    }

    #[test]
    fn free_rejects_when_free_list_full() {
        // Seed a maximally fragmented free list directly — building it
        // through 2 * MAX_FREE_RANGES alloc/free pairs would dominate the
        // test suite runtime without testing anything extra.
        let a = IovaAllocator::new(0, 2 * MAX_FREE_RANGES as u32 + 2);
        a.with_inner(|inner| {
            for (i, r) in inner.ranges.iter_mut().enumerate() {
                *r = FreeRange {
                    start: 2 * i as u32,
                    len: 1,
                    stamp: 0,
                };
            }
            inner.valid_len = MAX_FREE_RANGES;
        });
        // Disjoint from every seeded range and from their neighbours, so
        // neither coalesce arm applies and a new slot is required.
        assert_eq!(
            a.free(2 * MAX_FREE_RANGES as u32, 1),
            Err(MmuError::FreeListFull)
        );
    }

    #[test]
    fn free_error_leaves_free_list_unchanged() {
        let a = IovaAllocator::new(1, 100);
        let p = a.alloc(10).unwrap();
        a.free(p, 10).unwrap();
        let before = ranges(&a);
        assert_eq!(a.free(p + 5, 3), Err(MmuError::IovaOverlap));
        assert_eq!(ranges(&a), before);
    }

    #[test]
    fn pool_capacity_pages_constant() {
        let a = IovaAllocator::new(1, 101);
        assert_eq!(a.pool_capacity_pages(), 100);
        let p = a.alloc(10).unwrap();
        assert_eq!(a.pool_capacity_pages(), 100);
        a.free(p, 10).unwrap();
        assert_eq!(a.pool_capacity_pages(), 100);
    }

    // -- Aligned allocation (v3d_bo.c:118-134) -----------------------------

    #[test]
    fn alloc_aligned_skips_to_alignment_and_keeps_head_free() {
        let a = IovaAllocator::new(1, 1000);
        assert_eq!(a.alloc_aligned(10, 256), Ok(256));
        // Head [1, 256) and tail [266, 1000) both stay free.
        assert_eq!(ranges(&a), std::vec![(1, 255), (266, 734)]);
        // An unaligned request is served from the head, the smaller hole.
        assert_eq!(a.alloc(5), Ok(1));
    }

    #[test]
    fn alloc_aligned_one_is_plain_alloc() {
        let a = IovaAllocator::new(1, 100);
        assert_eq!(a.alloc_aligned(10, 1), Ok(1));
        assert_eq!(a.alloc_aligned(10, 0), Ok(11));
        assert_eq!(ranges(&a), std::vec![(21, 79)]);
    }

    #[test]
    fn alloc_aligned_exact_head_fit_leaves_only_head() {
        // Range [1, 32): aligned start 16, 16 pages → tail empty.
        let a = IovaAllocator::new(1, 32);
        assert_eq!(a.alloc_aligned(16, 16), Ok(16));
        assert_eq!(ranges(&a), std::vec![(1, 15)]);
    }

    #[test]
    fn alloc_aligned_exhausted_when_alignment_does_not_fit() {
        // [1, 300) holds 299 pages but no 256-aligned run of 64.
        let a = IovaAllocator::new(1, 300);
        assert_eq!(a.alloc_aligned(64, 256), Err(MmuError::IovaExhausted));
        assert_eq!(ranges(&a), std::vec![(1, 299)]);
    }

    #[test]
    fn alloc_aligned_frees_back_into_one_range() {
        let a = IovaAllocator::new(1, 1000);
        let p = a.alloc_aligned(10, 256).unwrap();
        a.free(p, 10).unwrap();
        assert_eq!(ranges(&a), std::vec![(1, 999)]);
    }

    #[test]
    fn alloc_skips_a_range_needing_a_slot_while_the_list_is_full() {
        // Seeded directly, as in `free_rejects_when_free_list_full`: two ranges of 10, the one at 1
        // the newer, and single pages filling the list. Aligned to 4 the newer would keep a head
        // [1, 4) and a tail [8, 11), a slot the full list does not have, so the one at 16 is taken.
        let a = IovaAllocator::new(0, 2 * MAX_FREE_RANGES as u32 + 32);
        a.with_inner(|inner| {
            for (i, r) in inner.ranges.iter_mut().enumerate() {
                *r = FreeRange {
                    start: 2 * i as u32 + 28,
                    len: 1,
                    stamp: 0,
                };
            }
            inner.ranges[0] = FreeRange {
                start: 1,
                len: 10,
                stamp: 2,
            };
            inner.ranges[1] = FreeRange {
                start: 16,
                len: 10,
                stamp: 1,
            };
            inner.valid_len = MAX_FREE_RANGES;
        });
        assert_eq!(a.alloc_aligned(4, 4), Ok(16));
        let after = ranges(&a);
        assert_eq!(after.len(), MAX_FREE_RANGES);
        assert_eq!(after[..2], [(1, 10), (20, 6)]);
    }

    #[test]
    fn snapshot_next_is_the_page_alloc_one_returns() {
        let a = IovaAllocator::new(1, 101);
        assert_eq!(a.snapshot_next(), 1);
        let pa = a.alloc(10).unwrap(); // [1, 11)
        let _pb = a.alloc(3).unwrap(); // [11, 14)
        let pc = a.alloc(5).unwrap(); // [14, 19)
        let _pd = a.alloc(1).unwrap(); // [19, 20), the rest [20, 101)
        a.free(pa, 10).unwrap(); // hole of 10 at 1, the lowest
        a.free(pc, 5).unwrap(); // hole of 5 at 14, the smallest
        assert_eq!(a.snapshot_next(), 14);
        assert_eq!(a.alloc(1), Ok(14));
        // Exhausted: `end_page`.
        let full = IovaAllocator::new(1, 3);
        assert_eq!(full.alloc(2), Ok(1));
        assert_eq!(full.snapshot_next(), 3);
    }

    #[test]
    fn bo_align_pages_mirrors_v3d_bo_ladder() {
        // No huge mount (this driver, and upstream without THP): always 4 KiB.
        assert_eq!(bo_align_pages(8 << 20, false), 1);
        assert_eq!(bo_align_pages(SZ_64K, false), 1);
        // With a huge mount: 1 MiB / 64 KiB / 4 KiB by size.
        assert_eq!(bo_align_pages(SZ_1M, true), 256);
        assert_eq!(bo_align_pages(SZ_1M - 1, true), 16);
        assert_eq!(bo_align_pages(SZ_64K, true), 16);
        assert_eq!(bo_align_pages(SZ_64K - 1, true), 1);
    }

    // -- DRM_MM_INSERT_BEST against a model of drm_mm's size tree -----------------------------------

    /// xorshift64* — deterministic, dependency-free test randomness (as `pigra-hvs` `range_alloc.rs`).
    struct Rng(u64);

    impl Rng {
        fn below(&mut self, n: u64) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) % n
        }
    }

    /// drm_mm in `DRM_MM_INSERT_BEST`, literally and without stamps: the size tree as its in-order
    /// list of `(start, len)`, a hole going after every hole at least as large (`insert_hole_size`,
    /// drm_mm.c:221-240), walked from the last hole the size fits back to the first (`best_hole`,
    /// drm_mm.c:306-324; `next_hole` = `rb_prev`, drm_mm.c:422-423).
    struct DrmMmModel(std::vec::Vec<(u32, u32)>);

    impl DrmMmModel {
        fn add_hole(&mut self, start: u32, len: u32) {
            let at = self
                .0
                .iter()
                .position(|&(_, l)| len > l)
                .unwrap_or(self.0.len());
            self.0.insert(at, (start, len));
        }

        fn rm_hole(&mut self, hit: impl Fn(u32, u32) -> bool) -> Option<(u32, u32)> {
            let at = self.0.iter().position(|&(s, l)| hit(s, l))?;
            Some(self.0.remove(at))
        }

        /// `drm_mm_insert_node_in_range` (drm_mm.c:528-611), range = the whole pool.
        fn insert(&mut self, size: u32, align: u32) -> Option<u32> {
            let last = self.0.iter().rposition(|&(_, l)| l >= size)?;
            for i in (0..=last).rev() {
                let (start, len) = self.0[i];
                let mut adj = start;
                if align > 1 && adj % align != 0 {
                    adj += align - adj % align;
                }
                if adj + size > start + len {
                    continue;
                }
                self.0.remove(i);
                if adj > start {
                    self.add_hole(start, adj - start);
                }
                if adj + size < start + len {
                    self.add_hole(adj + size, start + len - adj - size);
                }
                return Some(adj);
            }
            None
        }

        /// `drm_mm_remove_node` (drm_mm.c:628-649): both neighbouring holes out, the merged one in.
        fn remove(&mut self, start: u32, size: u32) {
            let mut lo = start;
            let mut hi = start + size;
            if let Some((s, _)) = self.rm_hole(|s, l| s + l == start) {
                lo = s;
            }
            if let Some((s, l)) = self.rm_hole(|s, _| s == start + size) {
                hi = s + l;
            }
            self.add_hole(lo, hi - lo);
        }
    }

    #[test]
    fn placement_equals_a_drm_mm_best_model() {
        // The alignments of `bo_align_pages` (1, 16, 256) plus 0 and 4; frees in random order, so
        // every coalesce arm and every split shape runs, and the pool runs dry (-ENOSPC) often.
        const START: u32 = 1;
        const END: u32 = 1025;
        const ALIGNS: [u32; 5] = [0, 1, 4, 16, 256];
        for seed in 1..=64u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let a = IovaAllocator::new(START, END);
            let mut model = DrmMmModel(std::vec::Vec::new());
            model.add_hole(START, END - START);
            let mut live = std::vec::Vec::new();
            for step in 0..400 {
                if live.is_empty() || rng.below(5) < 3 {
                    let size = 1 + rng.below(48) as u32;
                    let align = ALIGNS[rng.below(ALIGNS.len() as u64) as usize];
                    let got = a.alloc_aligned(size, align).ok();
                    let want = model.insert(size, align);
                    assert_eq!(
                        got, want,
                        "seed {seed} step {step}: alloc_aligned({size}, {align})"
                    );
                    if let Some(p) = got {
                        live.push((p, size));
                    }
                } else {
                    let (p, size) = live.swap_remove(rng.below(live.len() as u64) as usize);
                    a.free(p, size).unwrap();
                    model.remove(p, size);
                }
                let mut holes = model.0.clone();
                holes.sort_unstable();
                assert_eq!(ranges(&a), holes, "seed {seed} step {step}: free list");
                // `alloc(1)` takes the last hole of the in-order list.
                let next = model.0.last().map_or(END, |&(s, _)| s);
                assert_eq!(
                    a.snapshot_next(),
                    next,
                    "seed {seed} step {step}: snapshot_next"
                );
            }
        }
    }

    // -- DRM_MM_INSERT_BEST, the mode of v3d_bo.c:132-134 (drm_mm.h:79) -----------------------------
    // drm_mm keeps holes in a tree sorted by size, largest first, an equal size going right of the
    // holes already there (insert_hole_size, drm_mm.c:221-240); best_hole takes the rightmost hole the
    // size fits (:306-324) — the smallest, the newest of equals — and next_hole steps to rb_prev
    // (:422-423): older equals, then larger holes. A hole is (re)inserted wherever drm_mm.c calls
    // add_hole: both pieces of a split (the head first, :601-605 of drm_mm_insert_node_in_range) and
    // the merged hole of a remove. These tests use the public API only.

    #[test]
    fn best_fit_takes_the_smallest_hole_not_the_lowest() {
        let a = IovaAllocator::new(1, 101);
        let pa = a.alloc(10).unwrap(); // [1, 11)
        let _pb = a.alloc(5).unwrap(); // [11, 16)
        let pc = a.alloc(3).unwrap(); // [16, 19)
        let _pd = a.alloc(5).unwrap(); // [19, 24), the rest [24, 101)
        a.free(pa, 10).unwrap(); // hole of 10 at 1
        a.free(pc, 3).unwrap(); // hole of 3 at 16
        assert_eq!(a.alloc(3), Ok(16));
    }

    #[test]
    fn best_fit_takes_the_newest_of_equal_holes() {
        let a = IovaAllocator::new(1, 101);
        let pa = a.alloc(4).unwrap(); // [1, 5)
        let _pb = a.alloc(1).unwrap(); // [5, 6)
        let pc = a.alloc(4).unwrap(); // [6, 10)
        let _pd = a.alloc(1).unwrap(); // [10, 11)
        a.free(pa, 4).unwrap(); // hole of 4 at 1 (older)
        a.free(pc, 4).unwrap(); // hole of 4 at 6 (newer)
        assert_eq!(a.alloc(4), Ok(6));
    }

    #[test]
    fn best_fit_goes_to_the_next_larger_hole_when_alignment_refuses() {
        let a = IovaAllocator::new(1, 201);
        let pa = a.alloc(40).unwrap(); // [1, 41)
        let _pb = a.alloc(4).unwrap(); // [41, 45)
        let pc = a.alloc(4).unwrap(); // [45, 49)
        let _pd = a.alloc(3).unwrap(); // [49, 52)
        let pe = a.alloc(8).unwrap(); // [52, 60)
        let _pf = a.alloc(2).unwrap(); // [60, 62), the rest [62, 201)
        a.free(pa, 40).unwrap(); // hole of 40 at 1
        a.free(pc, 4).unwrap(); // hole of 4 at 45: 48 + 4 > 49 with alignment 4
        a.free(pe, 8).unwrap(); // hole of 8 at 52
        assert_eq!(a.alloc_aligned(4, 4), Ok(52));
    }

    #[test]
    fn best_fit_split_reinserts_head_then_tail() {
        // One hole [1, 11); aligned to 4 the node goes to [4, 8), leaving a head [1, 4) and a tail
        // [8, 11) of 3 pages each, the tail inserted after the head, so the tail is the newer.
        let a = IovaAllocator::new(1, 11);
        assert_eq!(a.alloc_aligned(4, 4), Ok(4));
        assert_eq!(a.alloc(3), Ok(8));
    }

    #[test]
    fn best_fit_a_merged_hole_is_new_at_its_merge() {
        // The merged hole takes its place in the order when it is merged (drm_mm_remove_node's add_hole), not when its first piece was freed.
        let a = IovaAllocator::new(1, 101);
        let pa = a.alloc(2).unwrap(); // [1, 3)
        let pb = a.alloc(2).unwrap(); // [3, 5)
        let _pc = a.alloc(1).unwrap(); // [5, 6)
        let pd = a.alloc(4).unwrap(); // [6, 10)
        let _pe = a.alloc(1).unwrap(); // [10, 11)
        a.free(pb, 2).unwrap(); // hole of 2 at 3, the oldest piece
        a.free(pd, 4).unwrap(); // hole of 4 at 6
        a.free(pa, 2).unwrap(); // merges with [3, 5): hole of 4 at 1, the newest
        assert_eq!(a.alloc(4), Ok(1));
    }
}
