// SPDX-License-Identifier: GPL-2.0-only
//! Refcounted range allocator with the placement of `DRM_MM_INSERT_BEST` (`drm_mm`).
//!
//! One engine for the three HVS pools upstream manages with `drm_mm`, `ida` and a refcount array
//! (vc4_drv.h:315-390): UPM (`upm_mm`, 32 handles), LBM (`lbm_mm`, 64 handles) and the dlist RAM
//! (`dlist_mm`). The three instances live in kernel/drm/plane_alloc.rs.
//!
//! # Semantics mirrored
//!
//! * Placement: `DRM_MM_INSERT_BEST` (drm_mm.h:79; every vc4 insert uses mode 0:
//!   vc4_plane.c:1146-1149, :1235-1238, vc4_hvs.c:583, :1112). It takes the smallest hole that fits
//!   (`best_hole`, drm_mm.c:306-324), on equal size the hole (re)inserted most recently (equal keys
//!   go right in `insert_hole_size`, drm_mm.c:221-240, and `best_hole` keeps walking right), and
//!   allocates from the bottom of the hole (drm_mm.c:566-608: `adj_start = hole_start` for every
//!   mode but HIGH). A hole is re-inserted, and so gets a fresh [`Hole::stamp`] here, whenever it
//!   is created, shrunk or merged: `add_hole` at drm_mm.c:602-605 (insert) and drm_mm.c:644-646 (remove,
//!   which always re-adds the merged predecessor hole).
//! * Handles: `ida_alloc_range(ida, 1, N)`, the lowest free id from 1 (vc4_plane.c:1132-1134,
//!   :1221-1223). Handle 0 means "none".
//! * Refcount: `refcount_set(…, 1)` on allocation, `refcount_inc` on state duplication
//!   (vc4_plane.c:361-366), `refcount_dec_and_test` and release on destroy (vc4_plane.c:425-444).
//!   Release is immediate: the lifetime of the state covers the hardware's use of the range.
//! * Keep or replace: `vc4_plane_allocate_lbm` / `vc6_plane_allocate_upm` (vc4_plane.c:1118-1159,
//!   :1206-1247), without one double put of upstream. There, when the old reference was not the
//!   last one and the `ida` allocation then fails, the state still names the old handle and
//!   `vc4_plane_destroy_state` puts it again. [`RangeCore::keep_or_replace`] consumes the caller's
//!   owned [`Handle`], so no stale copy is left.
//!
//! # Invariants (checked by the tests at the bottom of this file)
//!
//! * I1: live ranges are pairwise disjoint and lie inside the seed holes, and the holes plus the
//!   live ranges are exactly the seed (no word is lost or duplicated).
//! * I2: for every alloc/free sequence the offsets equal those of a reference model of `drm_mm`
//!   BEST (a size-ordered list with the insertion rule of `drm_mm`, no stamps).
//! * I3: for every handle, `refcount` is the number of owned Handle values naming it; `0` means
//!   free. No path decrements a reference twice.
//! * Hole bound: `holes ≤ live + seed.len()`. Holes are coalesced, so between two consecutive holes
//!   lies a live range or a seed gap. Hence `HOLES ≥ HANDLES + seed.len()` ([`hole_capacity_ok`])
//!   makes [`RangeError::HoleTableFull`] unreachable. The error still exists, so that an
//!   under-sized instance fails instead of leaking a range.
//!
//! `no_std`, no `alloc`. The kernel module mounts this file as edition 2021, so it uses no
//! let-chains.

use core::cell::UnsafeCell;
use core::num::NonZeroU16;
use core::sync::atomic::{AtomicBool, Ordering};

/// Lowest handle id `ida_alloc_range` hands out (vc4_plane.c:1132-1134, :1221-1223:
/// `ida_alloc_range(…, 1, VC4_NUM_*_HANDLES, …)`); 0 = no handle.
pub const FIRST_HANDLE: u16 = 1;

/// A contiguous `[start, start + len)` range of pool units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    pub start: u32,
    pub len: u32,
}

/// Read-only view of a live allocation (`drm_mm_node.start/size` plus the
/// `refcount` of `vc4_*_refcounts`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Alloc {
    /// Raw handle id, `FIRST_HANDLE..=HANDLES`.
    pub handle: u16,
    pub start: u32,
    pub len: u32,
    pub refcount: u32,
}

/// Allocator failures. Each maps to the upstream errno named per variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeError {
    /// Size 0 requested: upstream `vc6_plane_allocate_upm` returns -EINVAL
    /// (`vc4_plane.c:1204-1205`).
    ZeroSize,
    /// Handle table full: `ida_alloc_range` -ENOSPC (vc4_plane.c:1135-1138, :1224-1227).
    OutOfHandles,
    /// No hole fits: `drm_mm_insert_node_generic` -ENOSPC (vc4_plane.c:1152-1158, :1240-1246).
    NoSpace,
    /// Handle 0, out of range, or not live.
    InvalidHandle,
    /// Releasing would need more hole slots than `HOLES`. Unreachable when
    /// [`hole_capacity_ok`] holds; the operation is refused atomically.
    HoleTableFull,
    /// Refcount would overflow `u32` (upstream `refcount_inc` saturates and
    /// WARNs).
    RefOverflow,
}

/// `true` iff an allocator with `handles` handles, `holes` hole slots and a
/// `seed_len`-hole seed can never hit [`RangeError::HoleTableFull`] (module
/// doc, "Hole bound"). Instances assert it in a `const _` block.
pub const fn hole_capacity_ok(handles: usize, holes: usize, seed_len: usize) -> bool {
    holes >= handles + seed_len
}

/// One owned reference to a live allocation (one `refcount` unit).
/// Neither `Copy` nor `Clone`: the only ways to obtain a second reference are [`RangeCore::alloc`]
/// and [`RangeCore::get`], and the only ways to give one up are [`RangeCore::put`] and
/// [`RangeCore::keep_or_replace`], which take it by value. So the number of `Handle` values alive
/// equals the refcount (I3). Dropping one without a put leaks a reference, as a forgotten
/// `refcount_dec` would.
#[derive(Debug, PartialEq, Eq)]
pub struct Handle(NonZeroU16);

impl Handle {
    /// Raw id as stored in plane state (`vc4_plane_state.*_handle`).
    pub fn raw(&self) -> u16 {
        self.0.get()
    }

    /// Re-adopt a raw id stored across an FFI boundary. The caller asserts it
    /// owns one reference; `None` for 0.
    pub fn from_raw(raw: u16) -> Option<Self> {
        NonZeroU16::new(raw).map(Handle)
    }

    /// Give up the typed wrapper, keeping the reference, to store it across
    /// an FFI boundary (inverse of [`Handle::from_raw`]).
    pub fn into_raw(self) -> u16 {
        self.0.get()
    }
}

#[derive(Debug, Clone, Copy)]
struct Hole {
    start: u32,
    len: u32,
    /// Order of (re)insertion: larger = newer. Mirrors the position a hole
    /// takes among equal-size holes in `drm_mm`'s size tree. `u64` so it
    /// cannot wrap within the lifetime of a module load.
    stamp: u64,
}

#[derive(Debug, Clone, Copy)]
struct Slot {
    start: u32,
    len: u32,
    /// 0 = free handle.
    refs: u32,
}

const EMPTY_HOLE: Hole = Hole {
    start: 0,
    len: 0,
    stamp: 0,
};
const EMPTY_SLOT: Slot = Slot {
    start: 0,
    len: 0,
    refs: 0,
};

/// Unlocked allocator state machine. Wrap it in a [`SpinCell`] (see
/// [`RangeAllocator`]) for shared use.
pub struct RangeCore<const HANDLES: usize, const HOLES: usize> {
    /// Address-sorted, coalesced; the `n_holes` prefix is live.
    holes: [Hole; HOLES],
    n_holes: usize,
    /// Indexed by `handle - FIRST_HANDLE`.
    slots: [Slot; HANDLES],
    next_stamp: u64,
    /// Pool geometry: sorted, disjoint, non-adjacent spans.
    seed: &'static [Span],
}

impl<const HANDLES: usize, const HOLES: usize> RangeCore<HANDLES, HOLES> {
    /// Empty allocator over `seed` (sorted, disjoint, non-adjacent spans;
    /// seeded holes get stamps in address order). `const` so it can back a
    /// `static`. Seed entries beyond `HOLES` are ignored; instances check
    /// `hole_capacity_ok` at compile time.
    pub const fn new(seed: &'static [Span]) -> Self {
        let mut holes = [EMPTY_HOLE; HOLES];
        let mut n = 0;
        let mut stamp = 0u64;
        while n < seed.len() && n < HOLES {
            stamp += 1;
            holes[n] = Hole {
                start: seed[n].start,
                len: seed[n].len,
                stamp,
            };
            n += 1;
        }
        Self {
            holes,
            n_holes: n,
            slots: [EMPTY_SLOT; HANDLES],
            next_stamp: stamp,
            seed,
        }
    }

    /// Discard every allocation and re-seed (used at module unload).
    pub fn reset(&mut self) {
        *self = Self::new(self.seed);
    }

    fn fresh_stamp(&mut self) -> u64 {
        self.next_stamp += 1;
        self.next_stamp
    }

    fn index(raw: u16) -> Result<usize, RangeError> {
        let i = usize::from(
            raw.checked_sub(FIRST_HANDLE)
                .ok_or(RangeError::InvalidHandle)?,
        );
        if i < HANDLES {
            Ok(i)
        } else {
            Err(RangeError::InvalidHandle)
        }
    }

    fn live_index(&self, raw: u16) -> Result<usize, RangeError> {
        let i = Self::index(raw)?;
        if self.slots[i].refs == 0 {
            return Err(RangeError::InvalidHandle);
        }
        Ok(i)
    }

    /// `best_hole` (drm_mm.c:306-324): smallest fitting hole, newest on
    /// ties. O(HOLES).
    fn best_hole(&self, size: u32) -> Option<usize> {
        let mut best: Option<usize> = None;
        for i in 0..self.n_holes {
            let h = self.holes[i];
            if h.len < size {
                continue;
            }
            let better = match best {
                None => true,
                Some(b) => {
                    let bh = self.holes[b];
                    h.len < bh.len || (h.len == bh.len && h.stamp > bh.stamp)
                }
            };
            if better {
                best = Some(i);
            }
        }
        best
    }

    fn remove_hole(&mut self, idx: usize) {
        for j in idx..self.n_holes - 1 {
            self.holes[j] = self.holes[j + 1];
        }
        self.n_holes -= 1;
    }

    /// Return `[start, start + len)` to the hole list, coalescing with both
    /// neighbours; the resulting hole gets a fresh stamp (`add_hole` in
    /// `drm_mm_remove_node`, drm_mm.c:646). Refused atomically, before
    /// any mutation, if it needs a slot the table does not have.
    fn release(&mut self, start: u32, len: u32) -> Result<(), RangeError> {
        let end = start + len;
        let idx = self.holes[..self.n_holes].partition_point(|h| h.start < start);
        let left = idx > 0 && {
            let p = self.holes[idx - 1];
            p.start + p.len == start
        };
        let right = idx < self.n_holes && self.holes[idx].start == end;
        if !left && !right && self.n_holes >= HOLES {
            return Err(RangeError::HoleTableFull);
        }
        let stamp = self.fresh_stamp();
        match (left, right) {
            (true, true) => {
                let r = self.holes[idx].len;
                self.holes[idx - 1].len += len + r;
                self.holes[idx - 1].stamp = stamp;
                self.remove_hole(idx);
            }
            (true, false) => {
                self.holes[idx - 1].len += len;
                self.holes[idx - 1].stamp = stamp;
            }
            (false, true) => {
                self.holes[idx] = Hole {
                    start,
                    len: len + self.holes[idx].len,
                    stamp,
                };
            }
            (false, false) => {
                for j in (idx..self.n_holes).rev() {
                    self.holes[j + 1] = self.holes[j];
                }
                self.holes[idx] = Hole { start, len, stamp };
                self.n_holes += 1;
            }
        }
        Ok(())
    }

    /// Allocate `size` units: a new handle with refcount 1.
    ///
    /// Order as upstream: the handle first (`ida_alloc_range`), then the
    /// range (`drm_mm_insert_node_generic`); a range failure releases the
    /// handle (`vc4_plane.c:1153-1158`), so nothing is mutated on `Err`.
    pub fn alloc(&mut self, size: u32) -> Result<Handle, RangeError> {
        if size == 0 {
            return Err(RangeError::ZeroSize);
        }
        let i = self
            .slots
            .iter()
            .position(|s| s.refs == 0)
            .ok_or(RangeError::OutOfHandles)?;
        let raw = u16::try_from(i)
            .ok()
            .and_then(|i| i.checked_add(FIRST_HANDLE))
            .ok_or(RangeError::OutOfHandles)?;
        let handle = Handle::from_raw(raw).ok_or(RangeError::OutOfHandles)?;
        let h_idx = self.best_hole(size).ok_or(RangeError::NoSpace)?;
        let hole = self.holes[h_idx];
        if hole.len == size {
            self.remove_hole(h_idx);
        } else {
            // `add_hole(node)` for the remainder (drm_mm.c:604-605).
            let stamp = self.fresh_stamp();
            self.holes[h_idx] = Hole {
                start: hole.start + size,
                len: hole.len - size,
                stamp,
            };
        }
        self.slots[i] = Slot {
            start: hole.start,
            len: size,
            refs: 1,
        };
        Ok(handle)
    }

    /// One more reference to `h`'s allocation (`refcount_inc` in
    /// `vc4_plane_duplicate_state`, `vc4_plane.c:361-366`).
    pub fn get(&mut self, h: &Handle) -> Result<Handle, RangeError> {
        let i = self.live_index(h.raw())?;
        self.slots[i].refs = self.slots[i]
            .refs
            .checked_add(1)
            .ok_or(RangeError::RefOverflow)?;
        Ok(Handle(h.0))
    }

    /// Drop one reference; at 0 the range is released immediately
    /// (`refcount_dec_and_test`, then `vc4_plane_release_*_ida`,
    /// `vc4_plane.c:387-415`). On `Err` nothing changed and the reference is
    /// handed back.
    pub fn put(&mut self, h: Handle) -> Result<(), (RangeError, Handle)> {
        let i = match self.live_index(h.raw()) {
            Ok(i) => i,
            Err(e) => return Err((e, h)),
        };
        let s = self.slots[i];
        if s.refs == 1 {
            if let Err(e) = self.release(s.start, s.len) {
                return Err((e, h));
            }
            self.slots[i] = EMPTY_SLOT;
        } else {
            self.slots[i].refs -= 1;
        }
        Ok(())
    }

    /// `vc4_plane_allocate_lbm` / `vc6_plane_allocate_upm` for one handle field, without the double
    /// put described in the module doc.
    ///
    /// * `old` live with `len == size`: returned unchanged (keep).
    /// * otherwise `old` is put (its range released if that was the last reference, before the new
    ///   placement, as upstream), then a fresh allocation is made.
    ///
    /// On `Err((e, kept))`, `kept` is the reference the caller still owns: `old` for
    /// [`RangeError::ZeroSize`] (upstream returns -EINVAL before touching the handle,
    /// vc4_plane.c:1204-1205) and for a refused put ([`RangeError::HoleTableFull`]). It is `None`
    /// otherwise: the old reference has been dropped exactly once and the caller's field becomes 0.
    pub fn keep_or_replace(
        &mut self,
        old: Option<Handle>,
        size: u32,
    ) -> Result<Handle, (RangeError, Option<Handle>)> {
        if size == 0 {
            return Err((RangeError::ZeroSize, old));
        }
        if let Some(h) = old {
            let same = match self.live_index(h.raw()) {
                Ok(i) => self.slots[i].len == size,
                Err(e) => return Err((e, Some(h))),
            };
            if same {
                return Ok(h);
            }
            if let Err((e, h)) = self.put(h) {
                return Err((e, Some(h)));
            }
        }
        self.alloc(size).map_err(|e| (e, None))
    }

    /// Snapshot of a live raw handle, `None` if free or out of range.
    pub fn snapshot(&self, raw: u16) -> Option<Alloc> {
        let i = self.live_index(raw).ok()?;
        let s = self.slots[i];
        Some(Alloc {
            handle: raw,
            start: s.start,
            len: s.len,
            refcount: s.refs,
        })
    }

    /// Diagnostic: copy the hole list (address order) into `buf`; returns
    /// the number copied.
    pub fn holes(&self, buf: &mut [Span]) -> usize {
        let n = core::cmp::min(self.n_holes, buf.len());
        for (dst, src) in buf.iter_mut().zip(self.holes.iter()).take(n) {
            *dst = Span {
                start: src.start,
                len: src.len,
            };
        }
        n
    }
}

/// Spin-guarded cell (`AtomicBool` + `UnsafeCell`), so that an allocator can live in a `static`.
pub struct SpinCell<T> {
    inner: UnsafeCell<T>,
    lock: AtomicBool,
}

// SAFETY: every access to `inner` goes through `with`, which holds `lock`.
unsafe impl<T: Send> Sync for SpinCell<T> {}

impl<T> SpinCell<T> {
    pub const fn new(v: T) -> Self {
        Self {
            inner: UnsafeCell::new(v),
            lock: AtomicBool::new(false),
        }
    }

    /// Run `f` with exclusive access.
    #[inline]
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        while self
            .lock
            .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            core::hint::spin_loop();
        }
        // SAFETY: lock acquired; sole accessor until the release below.
        let r = f(unsafe { &mut *self.inner.get() });
        self.lock.store(false, Ordering::Release);
        r
    }
}

/// Shareable allocator: `static X: RangeAllocator<H, HO> =
/// SpinCell::new(RangeCore::new(&SEED));`, used as `X.with(|a| a.alloc(n))`.
pub type RangeAllocator<const HANDLES: usize, const HOLES: usize> =
    SpinCell<RangeCore<HANDLES, HOLES>>;

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    // ---- fixtures -------------------------------------------------------

    /// xorshift64*: deterministic test randomness.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }
        fn below(&mut self, n: u64) -> u64 {
            self.next() % n
        }
    }

    const UPM_SEED: [Span; 1] = [Span {
        start: 0,
        len: 1024,
    }];
    /// A dlist pool with three separated holes.
    const DLIST_SEED: [Span; 3] = [
        Span {
            start: 1280,
            len: 1280,
        },
        Span {
            start: 2582,
            len: 106,
        },
        Span {
            start: 2720,
            len: 1376,
        },
    ];

    type Upm = RangeCore<32, 34>;

    const _: () = assert!(hole_capacity_ok(32, 34, UPM_SEED.len()));
    const _: () = assert!(hole_capacity_ok(64, 66, UPM_SEED.len()));
    const _: () = assert!(hole_capacity_ok(16, 19, DLIST_SEED.len()));

    fn live<const H: usize, const HO: usize>(a: &RangeCore<H, HO>) -> Vec<Alloc> {
        (1..=H as u16).filter_map(|r| a.snapshot(r)).collect()
    }

    fn holes_of<const H: usize, const HO: usize>(a: &RangeCore<H, HO>) -> Vec<Span> {
        let mut buf = [Span { start: 0, len: 0 }; 128];
        let n = a.holes(&mut buf);
        buf[..n].to_vec()
    }

    /// I1 + hole bound, checked after every operation.
    fn check_i1<const H: usize, const HO: usize>(a: &RangeCore<H, HO>, seed: &[Span]) {
        let l = live(a);
        let hs = holes_of(a);
        let inside = |s: u32, n: u32| {
            seed.iter()
                .any(|p| s >= p.start && s + n <= p.start + p.len)
        };
        for x in &l {
            assert!(
                x.len > 0 && inside(x.start, x.len),
                "live out of pool {x:?}"
            );
        }
        for (i, x) in l.iter().enumerate() {
            for y in &l[i + 1..] {
                assert!(
                    x.start + x.len <= y.start || y.start + y.len <= x.start,
                    "overlap {x:?} {y:?}"
                );
            }
        }
        // Holes sorted, coalesced, inside, disjoint from live.
        for w in hs.windows(2) {
            assert!(
                w[0].start + w[0].len < w[1].start,
                "holes not coalesced {hs:?}"
            );
        }
        for h in &hs {
            assert!(h.len > 0 && inside(h.start, h.len));
            for x in &l {
                assert!(h.start + h.len <= x.start || x.start + x.len <= h.start);
            }
        }
        // Conservation: holes and live ranges together are the seed.
        let total: u64 = seed.iter().map(|s| s.len as u64).sum();
        let used: u64 = l.iter().map(|x| x.len as u64).sum::<u64>()
            + hs.iter().map(|h| h.len as u64).sum::<u64>();
        assert_eq!(used, total, "words lost or duplicated");
        assert!(hs.len() <= l.len() + seed.len(), "hole bound");
    }

    // ---- reference model of drm_mm BEST (I2) -----------------------------

    /// `drm_mm`'s size tree as an in-order list, with the insertion rule of `insert_hole_size`
    /// (drm_mm.c:221-240: go left only if strictly larger, so land after every hole of size ≥ x)
    /// and `best_hole` (:306-324: the last in-order hole with size ≥ request). No stamps: recency
    /// is the list position, independently of the implementation.
    struct DrmMmModel {
        by_size: Vec<Span>,
    }
    impl DrmMmModel {
        fn new(seed: &[Span]) -> Self {
            let mut m = DrmMmModel {
                by_size: Vec::new(),
            };
            for s in seed {
                m.add_hole(*s);
            }
            m
        }
        fn add_hole(&mut self, h: Span) {
            let pos = self.by_size.iter().take_while(|x| x.len >= h.len).count();
            self.by_size.insert(pos, h);
        }
        fn rm_hole_at(&mut self, start: u32) -> Option<Span> {
            let i = self.by_size.iter().position(|x| x.start == start)?;
            Some(self.by_size.remove(i))
        }
        fn insert(&mut self, size: u32) -> Option<u32> {
            let i = self.by_size.iter().rposition(|x| x.len >= size)?;
            let h = self.by_size.remove(i);
            if h.len > size {
                self.add_hole(Span {
                    start: h.start + size,
                    len: h.len - size,
                });
            }
            Some(h.start)
        }
        fn remove(&mut self, start: u32, len: u32) {
            let mut s = Span { start, len };
            let left = self
                .by_size
                .iter()
                .find(|x| x.start + x.len == start)
                .map(|x| x.start);
            if let Some(ls) = left {
                let l = self.rm_hole_at(ls).unwrap();
                s = Span {
                    start: l.start,
                    len: l.len + s.len,
                };
            }
            if let Some(r) = self.rm_hole_at(start + len) {
                s.len += r.len;
            }
            self.add_hole(s);
        }
    }

    /// Minimal first-fit allocator, to compare with.
    fn first_fit(holes: &mut Vec<Span>, size: u32) -> Option<u32> {
        let i = holes.iter().position(|h| h.len >= size)?;
        let s = holes[i].start;
        holes[i].start += size;
        holes[i].len -= size;
        if holes[i].len == 0 {
            holes.remove(i);
        }
        Some(s)
    }

    static CE1: [Span; 2] = [Span { start: 0, len: 2 }, Span { start: 3, len: 1 }];
    static CE2: [Span; 2] = [Span { start: 0, len: 4 }, Span { start: 5, len: 3 }];

    // ---- first fit against best fit ----------------------------------

    #[test]
    fn counterexample_first_fit_fails_best_fit_succeeds() {
        let mut ff = CE1.to_vec();
        assert_eq!(first_fit(&mut ff, 1), Some(0));
        assert_eq!(first_fit(&mut ff, 2), None, "first-fit leaves two 1-holes");

        let mut a: RangeCore<4, 6> = RangeCore::new(&CE1);
        let one = a.alloc(1).unwrap();
        assert_eq!(a.snapshot(one.raw()).unwrap().start, 3);
        let two = a.alloc(2).unwrap();
        assert_eq!(a.snapshot(two.raw()).unwrap().start, 0);

        let mut m = DrmMmModel::new(&CE1);
        assert_eq!((m.insert(1), m.insert(2)), (Some(3), Some(0)));
    }

    #[test]
    fn counterexample_best_fit_fails_first_fit_succeeds() {
        let mut ff = CE2.to_vec();
        assert_eq!(
            (
                first_fit(&mut ff, 2),
                first_fit(&mut ff, 2),
                first_fit(&mut ff, 3)
            ),
            (Some(0), Some(2), Some(5))
        );

        let mut a: RangeCore<4, 6> = RangeCore::new(&CE2);
        let x = a.alloc(2).unwrap();
        let y = a.alloc(2).unwrap();
        assert_eq!(a.snapshot(x.raw()).unwrap().start, 5);
        assert_eq!(a.snapshot(y.raw()).unwrap().start, 0);
        assert_eq!(a.alloc(3), Err(RangeError::NoSpace), "holes {{2,1}} left");

        let mut m = DrmMmModel::new(&CE2);
        assert_eq!(
            (m.insert(2), m.insert(2), m.insert(3)),
            (Some(5), Some(0), None)
        );
    }

    // ---- placement details ----------------------------------------------

    #[test]
    fn equal_size_tie_goes_to_most_recently_inserted_hole() {
        // Two 10-holes: [0,10) freed first, [20,30) freed second: the newest wins.
        let mut a: Upm = RangeCore::new(&UPM_SEED);
        let h0 = a.alloc(10).unwrap();
        let _sep1 = a.alloc(10).unwrap();
        let h2 = a.alloc(10).unwrap();
        let _sep3 = a.alloc(994).unwrap();
        a.put(h0).unwrap();
        a.put(h2).unwrap();
        let got = a.alloc(5).unwrap();
        assert_eq!(a.snapshot(got.raw()).unwrap().start, 20);
        // The [25,30) remainder is now the newest 5-hole; a freed [0,10) is
        // bigger, so a 5 goes to the remainder, not to 0.
        let got2 = a.alloc(5).unwrap();
        assert_eq!(a.snapshot(got2.raw()).unwrap().start, 25);
    }

    #[test]
    fn fresh_pool_is_bottom_up_like_first_fit() {
        // A pool that never freed places from the bottom up.
        let mut a: Upm = RangeCore::new(&UPM_SEED);
        let mut ff = UPM_SEED.to_vec();
        for n in [121u32, 41, 41, 3, 121, 3, 121] {
            let h = a.alloc(n).unwrap();
            assert_eq!(
                Some(a.snapshot(h.raw()).unwrap().start),
                first_fit(&mut ff, n)
            );
        }
    }

    #[test]
    fn handles_are_lowest_free_id_from_one() {
        let mut a: Upm = RangeCore::new(&UPM_SEED);
        let h1 = a.alloc(1).unwrap();
        let h2 = a.alloc(1).unwrap();
        assert_eq!((h1.raw(), h2.raw()), (1, 2));
        a.put(h1).unwrap();
        assert_eq!(a.alloc(1).unwrap().raw(), 1);
    }

    #[test]
    fn errors_mutate_nothing() {
        let mut a: RangeCore<2, 3> = RangeCore::new(&UPM_SEED);
        assert_eq!(a.alloc(0), Err(RangeError::ZeroSize));
        assert_eq!(a.alloc(1025), Err(RangeError::NoSpace));
        let _x = a.alloc(1).unwrap();
        let _y = a.alloc(1).unwrap();
        assert_eq!(a.alloc(1), Err(RangeError::OutOfHandles));
        check_i1(&a, &UPM_SEED);
        assert_eq!(
            holes_of(&a),
            [Span {
                start: 2,
                len: 1022
            }]
        );
    }

    #[test]
    fn under_sized_hole_table_refuses_put_atomically_never_leaks() {
        // HOLES = 2 < HANDLES + seed = 5: the put must be refused, not leak the range.
        assert!(!hole_capacity_ok(4, 2, 1));
        let mut a: RangeCore<4, 2> = RangeCore::new(&UPM_SEED);
        let h0 = a.alloc(1).unwrap();
        let _h1 = a.alloc(1).unwrap();
        let h2 = a.alloc(1).unwrap();
        let _h3 = a.alloc(1).unwrap();
        a.put(h0).unwrap(); // holes [0,1) [4,1024)
        let (e, back) = a.put(h2).unwrap_err(); // would need a third hole
        assert_eq!(e, RangeError::HoleTableFull);
        assert_eq!(back.raw(), 3, "reference handed back");
        let s = a.snapshot(3).unwrap();
        assert_eq!((s.start, s.len, s.refcount), (2, 1, 1), "still live");
        check_i1(&a, &UPM_SEED);
    }

    // ---- I1 + I2: randomized, against the drm_mm model --------------------

    fn random_i1_i2<const H: usize, const HO: usize>(
        seed: &'static [Span],
        rng_seed: u64,
        ops: usize,
        max: u32,
    ) {
        let mut a: RangeCore<H, HO> = RangeCore::new(seed);
        let mut m = DrmMmModel::new(seed);
        let mut owned: Vec<Handle> = Vec::new();
        let mut rng = Rng(rng_seed);
        let (mut n_alloc, mut n_free, mut n_nospace) = (0u32, 0u32, 0u32);
        for _ in 0..ops {
            if owned.is_empty() || rng.below(100) < 55 {
                let size = 1 + rng.below(max as u64) as u32;
                let got = a.alloc(size);
                match got {
                    Ok(h) => {
                        let s = a.snapshot(h.raw()).unwrap().start;
                        assert_eq!(m.insert(size), Some(s), "I2: placement differs");
                        owned.push(h);
                        n_alloc += 1;
                    }
                    Err(RangeError::NoSpace) => {
                        assert_eq!(m.insert(size), None, "I2: rejection differs");
                        n_nospace += 1;
                    }
                    Err(RangeError::OutOfHandles) => {}
                    Err(e) => panic!("unexpected {e:?}"),
                }
            } else {
                let h = owned.swap_remove(rng.below(owned.len() as u64) as usize);
                let s = a.snapshot(h.raw()).unwrap();
                a.put(h).unwrap();
                m.remove(s.start, s.len);
                n_free += 1;
            }
            check_i1(&a, seed);
        }
        // The sequence exercised every branch.
        assert!(
            n_alloc > 0 && n_free > 0 && n_nospace > 0,
            "{n_alloc} {n_free} {n_nospace}"
        );
    }

    #[test]
    fn i1_i2_random_upm_pool() {
        random_i1_i2::<32, 34>(&UPM_SEED, 0x5145A1, 100_000, 121);
    }

    #[test]
    fn i1_i2_random_lbm_pool() {
        random_i1_i2::<64, 66>(&UPM_SEED, 0x0B11A1, 50_000, 60);
    }

    #[test]
    fn i1_i2_random_multi_hole_dlist_pool() {
        random_i1_i2::<16, 19>(&DLIST_SEED, 0xD115A1, 50_000, 400);
    }

    // ---- I3: refcount conservation over plane-state lifecycles ------------

    /// One plane state's handle fields (`vc4_plane_state.lbm_handle`,
    /// `upm_handle[2]`).
    #[derive(Default)]
    struct St {
        h: [Option<Handle>; 3],
    }

    fn dup<const H: usize, const HO: usize>(a: &mut RangeCore<H, HO>, s: &St) -> St {
        let mut n = St::default();
        for (d, src) in n.h.iter_mut().zip(s.h.iter()) {
            if let Some(h) = src {
                *d = Some(a.get(h).unwrap());
            }
        }
        n
    }

    fn destroy<const H: usize, const HO: usize>(a: &mut RangeCore<H, HO>, s: St) {
        for h in s.h.into_iter().flatten() {
            a.put(h).unwrap();
        }
    }

    /// `atomic_check` on a dup'd state; `sizes[k] = 0` models the upstream
    /// size-0 -EINVAL. Stops at the first failing field, as upstream returns.
    fn check<const H: usize, const HO: usize>(
        a: &mut RangeCore<H, HO>,
        s: &mut St,
        sizes: [u32; 3],
    ) -> bool {
        for (k, size) in sizes.iter().enumerate() {
            match a.keep_or_replace(s.h[k].take(), *size) {
                Ok(h) => s.h[k] = Some(h),
                Err((_, kept)) => {
                    s.h[k] = kept;
                    return false;
                }
            }
        }
        true
    }

    fn assert_i3<const H: usize, const HO: usize>(a: &RangeCore<H, HO>, states: &[&St]) {
        for raw in 1..=H as u16 {
            let named = states
                .iter()
                .flat_map(|s| s.h.iter())
                .filter(|h| h.as_ref().map(|h| h.raw()) == Some(raw))
                .count() as u32;
            let rc = a.snapshot(raw).map_or(0, |s| s.refcount);
            assert_eq!(rc, named, "I3 refcount != owners for handle {raw}");
        }
    }

    #[test]
    fn u1_ida_exhaustion_after_decrement_does_not_put_twice() {
        // vc4_plane.c:1126-1138: the size change of the duplicated state decrements the old handle
        // (from 2 to 1), then ida fails. Upstream leaves the field naming the old handle, and
        // destroy_state would put it again and free the live range of the current state.
        let mut a: RangeCore<2, 3> = RangeCore::new(&UPM_SEED);
        let mut cur = St::default();
        cur.h[0] = Some(a.alloc(10).unwrap());
        let mut other = St::default();
        other.h[0] = Some(a.alloc(10).unwrap()); // ida now full
        let mut new = dup(&mut a, &cur);
        assert_eq!(a.snapshot(1).unwrap().refcount, 2);
        assert!(!check(&mut a, &mut new, [20, 0, 0]));
        assert!(new.h[0].is_none(), "field cleared after the failed alloc");
        assert_eq!(a.snapshot(1).unwrap().refcount, 1, "dropped exactly once");
        destroy(&mut a, new);
        let s = a.snapshot(1).unwrap();
        assert_eq!(
            (s.start, s.refcount),
            (0, 1),
            "current state's range still live"
        );
        assert_i3(&a, &[&cur, &other]);
    }

    #[test]
    fn size_zero_keeps_the_reference_for_destroy() {
        let mut a: Upm = RangeCore::new(&UPM_SEED);
        let mut cur = St::default();
        cur.h[0] = Some(a.alloc(10).unwrap());
        let mut new = dup(&mut a, &cur);
        assert!(!check(&mut a, &mut new, [0, 0, 0]));
        assert_i3(&a, &[&cur, &new]);
        destroy(&mut a, new);
        assert_i3(&a, &[&cur]);
    }

    #[test]
    fn i3_random_plane_state_machine() {
        // Ops: dup+check (ok or failing at field k, incl. handle/pool
        // exhaustion), commit (swap, destroy old), TEST_ONLY (destroy new),
        // async (dup, no check, destroy new), plane disable (put all).
        const PLANES: usize = 20;
        let mut a: Upm = RangeCore::new(&UPM_SEED);
        let mut cur: Vec<St> = (0..PLANES).map(|_| St::default()).collect();
        let mut rng = Rng(0x13A1);
        let (mut fails, mut commits, mut test_only) = (0u32, 0u32, 0u32);
        let sizes = [0u32, 3, 41, 121, 242];
        for _ in 0..100_000 {
            let p = rng.below(PLANES as u64) as usize;
            match rng.below(10) {
                0 => {
                    let old = core::mem::take(&mut cur[p]);
                    destroy(&mut a, old);
                }
                1 => {
                    let n = dup(&mut a, &cur[p]);
                    destroy(&mut a, n);
                }
                _ => {
                    let mut n = dup(&mut a, &cur[p]);
                    let mut req = [0u32; 3];
                    for r in req.iter_mut() {
                        *r = sizes[rng.below(sizes.len() as u64) as usize];
                    }
                    if req[0] == 0 {
                        req[0] = 3;
                    }
                    let ok = check(&mut a, &mut n, req);
                    {
                        let mut all: Vec<&St> = cur.iter().collect();
                        all.push(&n);
                        assert_i3(&a, &all);
                    }
                    if ok && rng.below(3) != 0 {
                        let old = core::mem::replace(&mut cur[p], n);
                        destroy(&mut a, old);
                        commits += 1;
                    } else {
                        destroy(&mut a, n);
                        if ok {
                            test_only += 1;
                        } else {
                            fails += 1;
                        }
                    }
                }
            }
            let all: Vec<&St> = cur.iter().collect();
            assert_i3(&a, &all);
            check_i1(&a, &UPM_SEED);
        }
        assert!(
            fails > 0 && commits > 0 && test_only > 0,
            "{fails} {commits} {test_only}"
        );
        for s in cur {
            destroy(&mut a, s);
        }
        assert!(live(&a).is_empty());
        assert_eq!(holes_of(&a), UPM_SEED, "pool fully recovered");
    }

    #[test]
    fn spin_cell_allocator_in_a_static() {
        static A: RangeAllocator<32, 34> = SpinCell::new(RangeCore::new(&UPM_SEED));
        let h = A.with(|a| a.alloc(121)).unwrap();
        assert_eq!(A.with(|a| a.snapshot(h.raw())).unwrap().start, 0);
        A.with(|a| a.put(h)).unwrap();
        A.with(|a| a.reset());
        assert_eq!(A.with(|a| holes_of(a)), UPM_SEED);
    }
}
