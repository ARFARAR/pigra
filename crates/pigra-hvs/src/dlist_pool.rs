// SPDX-License-Identifier: GPL-2.0-only
//! The display-list pool: `hvs->dlist_mm` and `hvs->stale_dlist_entries` as one state machine.
//!
//! A list is allocated at the CRTC check ([`DlistPool::alloc`]), marked when the hardware is pointed
//! at it ([`DlistPool::mark_programmed`]) and retired when its CRTC state is destroyed
//! ([`DlistPool::retire`]). A programmed list then waits as stale until [`DlistPool::sweep`] finds
//! that its channel is off or its frame count has passed.
//!
//! The frame count has 6 bits and the compare is right for 32 frames only (`channel::frcnt_lte`), so
//! the sweep must run while stale lists exist, not when the next list is allocated: the caller asks
//! [`DlistPool::stale_pending`] at every end-of-frame interrupt, as `vc4_hvs_schedule_dlist_sweep`
//! does (vc4_hvs.c:1196-1210).
//!
//! No lock and no register access here: the kernel wrapper holds its lock and samples the counters.

use crate::pigra_regs::hvs::HVS_NUM_CHANNELS;

use super::dlist_ram::{
    DLIST_POOL, DLIST_POOL_HOLES, DlistEntry, Region, Retired, StaleDlistEntry,
};
use super::range_alloc::{Handle, RangeCore, RangeError, Span, hole_capacity_ok};

/// Lists held at once by both channels: per channel the installed one, one checked but not yet
/// committed, and the stale ones that wait for their frame. Since 7.4 the legacy cursor ioctls do not
/// wait for the frame (drm_atomic_helper.c:2560-2564), so a frame can retire many: 128 is a mouse at
/// 1000 Hz on both outputs at 60 Hz, three times over. Upstream allocates its records without a limit;
/// running out of them takes the same exit as a full `dlist_mm` (deviation DEV-97).
pub const DLIST_HANDLES: usize = 128;

/// `DLIST_POOL` as `Span`s: the dlist RAM left over by the fixed regions, lowest first.
const DLIST_SEED: [Span; DLIST_POOL_HOLES] = {
    let mut s = [Span { start: 0, len: 0 }; DLIST_POOL_HOLES];
    let mut i = 0;
    while i < DLIST_POOL_HOLES {
        s[i] = Span {
            start: DLIST_POOL[i].start,
            len: DLIST_POOL[i].len,
        };
        i += 1;
    }
    s
};
const DLIST_HOLES: usize = DLIST_HANDLES + DLIST_SEED.len();
const _: () = assert!(hole_capacity_ok(
    DLIST_HANDLES,
    DLIST_HOLES,
    DLIST_SEED.len()
));

/// What a handle currently is (upstream: a `vc4_hvs_dlist_allocation` owned by a CRTC state, or on
/// `hvs->stale_dlist_entries`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DlistSlot {
    /// No list.
    Free,
    /// Owned by a CRTC state.
    Live(DlistEntry),
    /// Retired, its range still held.
    Stale(StaleDlistEntry),
}

/// Lists a sweep or a forced free released, and slots the allocator refused to release (must be 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Freed {
    pub freed: u32,
    pub refused: u32,
}

/// The pool. A list's id is its handle, `1..=DLIST_HANDLES`; 0 is "no list".
pub struct DlistPool {
    core: RangeCore<DLIST_HANDLES, DLIST_HOLES>,
    /// Indexed by `id - 1`.
    slots: [DlistSlot; DLIST_HANDLES],
}

impl Default for DlistPool {
    fn default() -> Self {
        Self::new()
    }
}

impl DlistPool {
    /// An empty pool over [`DLIST_POOL`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            core: RangeCore::new(&DLIST_SEED),
            slots: [DlistSlot::Free; DLIST_HANDLES],
        }
    }

    fn slot_index(id: u32) -> Result<usize, RangeError> {
        match usize::try_from(id).ok().and_then(|i| i.checked_sub(1)) {
            Some(i) if i < DLIST_HANDLES => Ok(i),
            _ => Err(RangeError::InvalidHandle),
        }
    }

    /// Return slot `i`'s range to the pool (`vc4_hvs_free_dlist_entry_locked`,
    /// vc4_hvs.c:1144-1154). On a refusal the slot is left as it was.
    fn release(&mut self, i: usize) -> Result<(), RangeError> {
        let h = u16::try_from(i + 1)
            .ok()
            .and_then(Handle::from_raw)
            .ok_or(RangeError::InvalidHandle)?;
        if let Err((e, still_owned)) = self.core.put(h) {
            let _kept_in_slot: u16 = still_owned.into_raw();
            return Err(e);
        }
        self.slots[i] = DlistSlot::Free;
        Ok(())
    }

    /// Free every stale list `release_it` accepts.
    fn free_stale_if(&mut self, release_it: impl Fn(&StaleDlistEntry) -> bool) -> Freed {
        let mut out = Freed::default();
        for i in 0..DLIST_HANDLES {
            if let DlistSlot::Stale(s) = self.slots[i] {
                if release_it(&s) {
                    match self.release(i) {
                        Ok(()) => out.freed += 1,
                        Err(_) => out.refused += 1,
                    }
                }
            }
        }
        out
    }

    /// `vc4_hvs_dlist_free_work` (vc4_hvs.c:1264-1286): free every stale list whose channel is off or
    /// whose stamp has passed, from one sample of every channel's FRCNT and ENB.
    pub fn sweep(
        &mut self,
        frcnt: &[u8; HVS_NUM_CHANNELS],
        active: &[bool; HVS_NUM_CHANNELS],
    ) -> Freed {
        self.free_stale_if(|s| s.releasable(frcnt, active) == Ok(true))
    }

    /// Free every stale list whatever its stamp: the exhaustion exit (vc4_hvs.c:1126-1129) and the
    /// unbind (vc4_hvs.c:2843-2844).
    pub fn force_free_stale(&mut self) -> Freed {
        self.free_stale_if(|_| true)
    }

    /// `!list_empty(&hvs->stale_dlist_entries)`: the end-of-frame interrupt starts a sweep
    /// (vc4_hvs.c:1203-1204).
    #[must_use]
    pub fn stale_pending(&self) -> bool {
        self.slots.iter().any(|s| matches!(s, DlistSlot::Stale(_)))
    }

    /// Lists held, live and stale.
    #[must_use]
    pub fn held(&self) -> usize {
        self.slots
            .iter()
            .filter(|s| !matches!(s, DlistSlot::Free))
            .count()
    }

    /// The insert of `vc4_hvs_alloc_dlist_entry` (vc4_hvs.c:1111-1114): a list of `dwords` for
    /// `channel`, not yet programmed. Returns its id.
    ///
    /// # Errors
    ///
    /// `NoSpace` / `OutOfHandles`: the caller reports it, frees the stale lists
    /// ([`Self::force_free_stale`]) and tries once more (vc4_hvs.c:1116-1137). Anything else is a bad
    /// argument.
    pub fn alloc(&mut self, channel: usize, dwords: u32) -> Result<u32, RangeError> {
        let raw = self.core.alloc(dwords)?.into_raw();
        let id = u32::from(raw);
        let i = Self::slot_index(id)?;
        let entry = self.core.snapshot(raw).and_then(|a| {
            let region = Region {
                start: a.start,
                len: a.len,
            };
            DlistEntry::new(region, channel).ok()
        });
        match entry {
            Some(e) => {
                self.slots[i] = DlistSlot::Live(e);
                Ok(id)
            }
            None => {
                self.release(i)?;
                Err(RangeError::InvalidHandle)
            }
        }
    }

    /// The live list `id`, `None` for any other slot state.
    #[must_use]
    pub fn live(&self, id: u32) -> Option<DlistEntry> {
        match self.slots[Self::slot_index(id).ok()?] {
            DlistSlot::Live(e) => Some(e),
            _ => None,
        }
    }

    /// `vc4_state->mm->dlist_programmed = true` (vc4_hvs.c:1705) for live list `id`.
    ///
    /// # Errors
    ///
    /// `InvalidHandle` when `id` is not a live list.
    pub fn mark_programmed(&mut self, id: u32) -> Result<(), RangeError> {
        match &mut self.slots[Self::slot_index(id)?] {
            DlistSlot::Live(e) => {
                e.mark_programmed();
                Ok(())
            }
            _ => Err(RangeError::InvalidHandle),
        }
    }

    /// `vc4_hvs_mark_dlist_entry_stale` (vc4_hvs.c:1156-1194): a list the hardware never saw is freed
    /// at once, a programmed one becomes stale, stamped from `read_frcnt(channel)`. That is called
    /// for a programmed list only; its `None` means that the hardware is gone and scans nothing, so
    /// the list is freed at once too. Returns the retired entry.
    ///
    /// # Errors
    ///
    /// `InvalidHandle` when `id` is not a live list.
    pub fn retire(
        &mut self,
        id: u32,
        programmed: bool,
        read_frcnt: impl FnOnce(usize) -> Option<u8>,
    ) -> Result<DlistEntry, RangeError> {
        let i = Self::slot_index(id)?;
        let DlistSlot::Live(mut e) = self.slots[i] else {
            return Err(RangeError::InvalidHandle);
        };
        if programmed {
            e.mark_programmed();
        }
        let retired = if e.programmed() {
            read_frcnt(e.channel()).map_or(Retired::FreeNow(e.region()), |f| e.retire(f))
        } else {
            Retired::FreeNow(e.region())
        };
        match retired {
            Retired::FreeNow(_) => self.release(i)?,
            Retired::Stale(s) => self.slots[i] = DlistSlot::Stale(s),
        }
        Ok(e)
    }

    /// Every slot, for the debugfs listing (a stale list is still in `drm_mm_nodes`,
    /// vc4_hvs.c:372-374).
    #[must_use]
    pub fn slots(&self) -> &[DlistSlot; DLIST_HANDLES] {
        &self.slots
    }
}

#[cfg(test)]
mod tests {
    use super::super::channel::FRCNT_FIELD_MASK;
    use super::*;

    /// A plane of 18 words and END.
    const DWORDS: u32 = 19;

    /// Who runs the sweep.
    #[derive(Clone, Copy, PartialEq)]
    enum Policy {
        /// vc4: the end-of-frame interrupt, while stale lists exist.
        EndOfFrame,
        /// Only the next allocation.
        NextAlloc,
    }

    /// One HVS channel with a client that flips every `period` frames.
    struct Head {
        channel: usize,
        period: u32,
        installed: Option<u32>,
    }

    /// The pool, the frame counters and the counts of a run.
    struct Sim {
        pool: DlistPool,
        policy: Policy,
        frcnt: [u8; HVS_NUM_CHANNELS],
        active: [bool; HVS_NUM_CHANNELS],
        forced: u32,
        max_held: usize,
    }

    impl Sim {
        fn new(policy: Policy) -> Self {
            Self {
                pool: DlistPool::new(),
                policy,
                frcnt: [0; HVS_NUM_CHANNELS],
                active: [false; HVS_NUM_CHANNELS],
                forced: 0,
                max_held: 0,
            }
        }

        fn alloc(&mut self, ch: usize) -> u32 {
            if self.policy == Policy::NextAlloc {
                self.pool.sweep(&self.frcnt, &self.active);
            }
            let id = self.pool.alloc(ch, DWORDS).unwrap_or_else(|e| {
                assert_eq!(e, RangeError::OutOfHandles);
                self.forced += self.pool.force_free_stale().freed;
                self.pool.alloc(ch, DWORDS).unwrap()
            });
            self.max_held = self.max_held.max(self.pool.held());
            id
        }

        fn retire(&mut self, id: u32) {
            let frcnt = self.frcnt;
            self.pool.retire(id, true, |ch| Some(frcnt[ch])).unwrap();
        }

        /// Run `frames` frames: at the end of each the counter moves and the end-of-frame interrupt
        /// comes, then the clients flip. A flip's old list is retired in the frame that latches it.
        fn run(&mut self, heads: &mut [Head], frames: u32) {
            for h in heads.iter() {
                self.active[h.channel] = true;
            }
            for n in 0..frames {
                for h in heads.iter_mut() {
                    self.frcnt[h.channel] =
                        self.frcnt[h.channel].wrapping_add(1) & FRCNT_FIELD_MASK;
                    if self.policy == Policy::EndOfFrame && self.pool.stale_pending() {
                        self.pool.sweep(&self.frcnt, &self.active);
                    }
                    if n % h.period == 0 {
                        let new = self.alloc(h.channel);
                        self.pool.mark_programmed(new).unwrap();
                        if let Some(old) = h.installed.replace(new) {
                            self.retire(old);
                        }
                    }
                }
            }
        }
    }

    fn head(channel: usize, period: u32) -> Head {
        Head {
            channel,
            period,
            installed: None,
        }
    }

    /// Frames for `flips` flips of the slowest client.
    fn frames(period: u32, flips: u32) -> u32 {
        period * flips
    }

    /// One output: the installed list, the new one and one stale list are all that is ever held, at
    /// any flip period, those that alias in the 6-bit counter included.
    #[test]
    fn one_output_holds_three_lists_at_any_flip_period() {
        for period in 1..=200 {
            let mut sim = Sim::new(Policy::EndOfFrame);
            sim.run(&mut [head(0, period)], frames(period, 40));
            assert_eq!(sim.forced, 0, "period {period}");
            assert!(sim.max_held <= 3, "period {period}: {}", sim.max_held);
        }
    }

    /// Two outputs with independent periods share the pool and stay within three lists each.
    #[test]
    fn two_outputs_hold_three_lists_each() {
        for a in [1, 2, 31, 32, 33, 60, 63, 64, 126] {
            for b in [1, 7, 48, 63, 100] {
                let mut sim = Sim::new(Policy::EndOfFrame);
                sim.run(&mut [head(0, a), head(1, b)], frames(a.max(b), 40));
                assert_eq!(sim.forced, 0, "periods {a}, {b}");
                assert!(sim.max_held <= 6, "periods {a}, {b}: {}", sim.max_held);
            }
        }
    }

    /// The legacy cursor since 7.4: a commit does not wait for the frame. A mouse at 1000 Hz on each of
    /// two outputs at 60 Hz retires 17 lists a frame and output, and none is taken from the hardware.
    #[test]
    fn a_fast_legacy_cursor_on_two_outputs_fits() {
        const COMMITS_PER_FRAME: u32 = 1000_u32.div_ceil(60);
        let mut sim = Sim::new(Policy::EndOfFrame);
        sim.active = [true, true, false];
        let mut installed = [None; 2];
        for _ in 0..200 {
            for ch in 0..2 {
                sim.frcnt[ch] = sim.frcnt[ch].wrapping_add(1) & FRCNT_FIELD_MASK;
                sim.pool.sweep(&sim.frcnt, &sim.active);
                for _ in 0..COMMITS_PER_FRAME {
                    let new = sim.alloc(ch);
                    sim.pool.mark_programmed(new).unwrap();
                    if let Some(old) = installed[ch].replace(new) {
                        sim.retire(old);
                    }
                }
            }
        }
        assert_eq!(sim.forced, 0);
        assert!(
            sim.max_held > 2 * COMMITS_PER_FRAME as usize,
            "{}",
            sim.max_held
        );
    }

    /// The contrast that proves that the flip tests above see the defect: with a sweep only at the next
    /// allocation, a flip every 63 frames finds every stamp one step ahead of the counter, and the
    /// lists pile up until the oldest stamp is half a counter ahead and reads as passed.
    #[test]
    fn a_sweep_only_at_the_next_allocation_piles_lists_up() {
        let mut sim = Sim::new(Policy::NextAlloc);
        sim.run(&mut [head(0, 63)], frames(63, 200));
        assert!(sim.max_held > 30, "{}", sim.max_held);
    }

    /// A list retired as its channel goes off stays until the next sweep, which any channel's
    /// end-of-frame interrupt starts, and that sweep frees it although its stamp never comes.
    #[test]
    fn a_list_of_a_channel_that_went_off_goes_with_the_next_sweep() {
        let mut p = DlistPool::new();
        let id = p.alloc(1, DWORDS).unwrap();
        p.retire(id, true, |_| Some(17)).unwrap();
        assert!(p.stale_pending());
        assert_eq!((p.held(), p.live(id)), (1, None));
        let frcnt = [0, 17, 0];
        assert_eq!(p.sweep(&frcnt, &[true, true, false]), Freed::default());
        let one = Freed {
            freed: 1,
            refused: 0,
        };
        assert_eq!(p.sweep(&frcnt, &[true, false, false]), one);
        assert!(!p.stale_pending());
        assert_eq!(p.held(), 0);
    }

    /// A checked list that was never programmed, and any list once the hardware is gone, are freed at
    /// once; the frame counter is read for a programmed list only.
    #[test]
    fn unprogrammed_and_torn_down_lists_are_freed_at_once() {
        let mut p = DlistPool::new();
        let id = p.alloc(0, DWORDS).unwrap();
        let e = p
            .retire(id, false, |_| {
                panic!("no register read for a list never programmed")
            })
            .unwrap();
        assert!(!e.programmed());
        assert_eq!(p.held(), 0);

        let id = p.alloc(0, DWORDS).unwrap();
        p.mark_programmed(id).unwrap();
        assert!(p.retire(id, false, |_| None).unwrap().programmed());
        assert_eq!(p.held(), 0);
    }

    /// Running out of ids and running out of dlist RAM both end in the forced free, which takes stale
    /// lists only.
    #[test]
    fn exhaustion_frees_stale_lists_only() {
        let mut p = DlistPool::new();
        let live = p.alloc(0, DWORDS).unwrap();
        for _ in 1..DLIST_HANDLES {
            let id = p.alloc(1, DWORDS).unwrap();
            p.retire(id, true, |_| Some(0)).unwrap();
        }
        assert_eq!(p.alloc(0, DWORDS), Err(RangeError::OutOfHandles));
        let all = Freed {
            freed: DLIST_HANDLES as u32 - 1,
            refused: 0,
        };
        assert_eq!(p.force_free_stale(), all);
        assert!(p.live(live).is_some());
        assert!(p.alloc(0, DWORDS).is_ok());

        let mut p = DlistPool::new();
        let whole = p.alloc(0, DLIST_POOL[0].len).unwrap();
        assert_eq!(p.alloc(0, DWORDS), Err(RangeError::NoSpace));
        p.retire(whole, true, |_| Some(0)).unwrap();
        p.force_free_stale();
        assert!(p.alloc(0, DWORDS).is_ok());
    }

    /// An id that names no live list is refused and changes nothing.
    #[test]
    fn a_wrong_id_is_refused() {
        let mut p = DlistPool::new();
        let id = p.alloc(0, DWORDS).unwrap();
        p.retire(id, true, |_| Some(0)).unwrap();
        for bad in [0, id, id + 1, DLIST_HANDLES as u32 + 1, u32::MAX] {
            assert_eq!(p.mark_programmed(bad), Err(RangeError::InvalidHandle));
            assert_eq!(
                p.retire(bad, true, |_| Some(0)),
                Err(RangeError::InvalidHandle)
            );
            assert_eq!(p.live(bad), None);
        }
        assert_eq!(p.held(), 1);
        // A channel the HVS does not have gets no list, and its range goes back.
        assert_eq!(
            p.alloc(HVS_NUM_CHANNELS, DWORDS),
            Err(RangeError::InvalidHandle)
        );
        assert_eq!(p.held(), 1);
    }
}
