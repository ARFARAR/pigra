// SPDX-License-Identifier: GPL-2.0-only
//! Layout of the HVS6 display-list RAM: every static offset this driver places there.
//!
//! Upstream has no layout: `__vc4_hvs_alloc` puts the RAM under a `drm_mm` (vc4_hvs.c:2184-2193),
//! and the per-commit dlists (`vc4_hvs_alloc_dlist_entry`, vc4_hvs.c:1091) and the two PPF filter
//! kernels (`vc4_hvs_upload_linear_kernel`, vc4_hvs.c:572, called at :2778-2785) are allocated from
//! it. Here the kernels are at fixed offsets, so a `const` assertion replaces what `drm_mm`
//! guarantees: every region is in [`LAYOUT`], and a layout in which two regions overlap or one
//! leaves the RAM does not compile. [`validate`] is the same check as a `const fn`, so that the
//! unit tests can prove that it rejects a shifted base.
//!
//! All values are in dwords (the unit of `SCALER_DISPX_LPTRS` and of upstream's
//! `drm_mm`), relative to `SCALER5_DLIST_START`.

use crate::pigra_regs::hvs::HVS_NUM_CHANNELS;
use crate::pigra_regs::hvs::filter::KERNEL_DWORDS;

use super::channel::{dlist_entry_in_use, retire_target_frame_count, validate_channel};
use super::error::ChannelError;

/// Dlist-RAM size the layout must fit, in dwords. Upstream sizes its allocator
/// from `HVS_READ(SCALER6_CXM_SIZE)` at runtime and falls back to exactly this
/// "plausible size" when the register is unreadable (vc4_hvs.c:2190-2193). The
/// probe checks the live `SCALER6_CXM_SIZE` against
/// `max_end(&POOL_LAYOUT)` (read-only), so a smaller RAM fails the load
/// instead of these writes landing past its end.
pub const CAPACITY_DWORDS: u32 = 4096;

/// One static tenant of the dlist RAM: `start..start + len` dwords.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// First dword of the region.
    pub start: u32,
    /// Length in dwords.
    pub len: u32,
}

impl Region {
    /// One past the last dword (`start + len`). Saturates: a wrapping end is
    /// reported by [`validate`] as out of RAM, never folded back into range.
    #[must_use]
    pub const fn end(self) -> u32 {
        self.start.saturating_add(self.len)
    }
}

/// Dwords below the allocator, left to the bootloader: upstream's `HVS_BOOTLOADER_DLIST_END`
/// (vc4_regs.h:1139), the start of its `dlist_mm` on GEN_6 (vc4_hvs.c:2184, :2219-2221).
///
/// The firmware's boot list lies above the two kernels placed below (LPTRS = 672 was measured), and
/// no per-commit list is written before the driver has stopped every firmware raster at bind, as in
/// vc4.
pub const FIRMWARE_RESERVED_DWORDS: u32 = 32;

/// Everything below our lowest tenant is left to the firmware.
pub const FIRMWARE: Region = Region {
    start: 0,
    len: FIRMWARE_RESERVED_DWORDS,
};

/// First dword of the two PPF filter kernels: the start of the pool, where upstream's two bind-time
/// `drm_mm_insert_node` calls (vc4_hvs.c:583, from :2778-2780 and :2783-2785, before any dlist)
/// land in an empty `dlist_mm`: mode 0 places a node at the start of the hole (drm_mm.h:458-462,
/// drm_mm.c:566-567). No list can still be scanned from there at that time: an unbind stops the
/// channels it lit, and the bind stops a firmware raster.
pub const PPF_KERNELS_BASE_DWORDS: u32 = FIRMWARE.end();

/// Mitchell-Netravali PPF kernel (`mitchell_netravali_filter`, uploaded at
/// vc4_hvs.c:2778-2781), at [`PPF_KERNELS_BASE_DWORDS`].
pub const LINEAR_KERNEL: Region = Region {
    start: PPF_KERNELS_BASE_DWORDS,
    len: KERNEL_DWORDS as u32,
};

/// Nearest-neighbour PPF kernel (`nearest_neighbour_filter`, uploaded at
/// vc4_hvs.c:2783-2785), directly above the first kernel.
pub const NEAREST_KERNEL: Region = Region {
    start: LINEAR_KERNEL.start + LINEAR_KERNEL.len,
    len: KERNEL_DWORDS as u32,
};

/// Every static tenant, for [`validate`]. Per-commit dlists come from [`DLIST_POOL`], the
/// complement of this list. The order does not matter.
pub const LAYOUT: [Region; 3] = [FIRMWARE, LINEAR_KERNEL, NEAREST_KERNEL];

/// Highest dword any tenant touches, plus one: what the live
/// `SCALER6_CXM_SIZE` must be at least.
pub const LAYOUT_END_DWORDS: u32 = max_end(&LAYOUT);

/// Why a layout was rejected. Indexes are positions in the slice passed to
/// [`validate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LayoutError {
    /// Region `index` has zero length.
    Empty { index: usize },
    /// Region `index` ends past the RAM capacity (or its end overflows `u32`).
    OutOfRam { index: usize },
    /// Regions `a` and `b` share at least one dword.
    Overlap { a: usize, b: usize },
}

/// Check that every region is non-empty, inside `capacity_dwords`, and
/// disjoint from every other. `const` so the production layout is checked at
/// compile time (see the assertion below) and a unit test can hand it a
/// deliberately broken one.
pub const fn validate(regions: &[Region], capacity_dwords: u32) -> Result<(), LayoutError> {
    let mut i = 0;
    while i < regions.len() {
        let r = regions[i];
        if r.len == 0 {
            return Err(LayoutError::Empty { index: i });
        }
        if r.start.checked_add(r.len).is_none() || r.end() > capacity_dwords {
            return Err(LayoutError::OutOfRam { index: i });
        }
        let mut j = i + 1;
        while j < regions.len() {
            let o = regions[j];
            if r.start < o.end() && o.start < r.end() {
                return Err(LayoutError::Overlap { a: i, b: j });
            }
            j += 1;
        }
        i += 1;
    }
    Ok(())
}

/// Largest `end()` in `regions` (0 for an empty slice).
pub const fn max_end(regions: &[Region]) -> u32 {
    let mut i = 0;
    let mut end = 0;
    while i < regions.len() {
        if regions[i].end() > end {
            end = regions[i].end();
        }
        i += 1;
    }
    end
}

// The production layout: a base shift that makes two tenants overlap, or one
// leave the RAM, does not compile.
const _: () = assert!(validate(&LAYOUT, CAPACITY_DWORDS).is_ok());

// -----------------------------------------------------------------------
// Dynamic dlist pool
// -----------------------------------------------------------------------

/// Number of holes [`LAYOUT`] leaves in the RAM. [`complement`] must
/// find exactly this many, or [`DLIST_POOL`] does not compile.
pub const DLIST_POOL_HOLES: usize = 1;

/// The dlist-RAM range per-commit dlists are allocated from: the complement
/// of [`LAYOUT`] in `[0, CAPACITY_DWORDS)`, lowest hole first.
///
/// Upstream's pool is `[HVS_BOOTLOADER_DLIST_END, SCALER_DLIST_SIZE >> 2)`
/// (`drm_mm_init(&hvs->dlist_mm, …)`, vc4_hvs.c:2219-2221), 4064 dwords, with the filter kernels
/// allocated out of it first (vc4_hvs.c:583). This one is what the kernels leave above
/// [`FIRMWARE`]: `[54, 4096)`, 4042 dwords, that is 4064 less two 11-dword kernels.
pub const DLIST_POOL: [Region; DLIST_POOL_HOLES] =
    match complement::<DLIST_POOL_HOLES>(&LAYOUT, CAPACITY_DWORDS) {
        Some(holes) => holes,
        None => panic!("dlist_ram: LAYOUT leaves a hole count != DLIST_POOL_HOLES"),
    };

/// Total dwords in [`DLIST_POOL`].
pub const DLIST_POOL_DWORDS: u32 = total_len(&DLIST_POOL);

/// [`LAYOUT`] together with every [`DLIST_POOL`] hole, for [`validate`]: the pool is disjoint from
/// every static tenant and lies inside the RAM.
pub const POOL_LAYOUT: [Region; 4] = [LAYOUT[0], LAYOUT[1], LAYOUT[2], DLIST_POOL[0]];

// The pool overlaps no tenant, and together they tile
// the whole RAM (no dword is owned twice, none is owned by nobody).
const _: () = assert!(validate(&POOL_LAYOUT, CAPACITY_DWORDS).is_ok());
const _: () = assert!(total_len(&POOL_LAYOUT) == CAPACITY_DWORDS);

/// The maximal runs of `[0, capacity_dwords)` that no region in `tenants` covers, lowest first;
/// `Some` only when there are exactly `N` of them.
///
/// `tenants` must already satisfy [`validate`] (disjoint, inside the RAM);
/// the walk takes the lowest tenant above a cursor each step, so it needs no
/// sorted input and no allocation.
pub const fn complement<const N: usize>(
    tenants: &[Region],
    capacity_dwords: u32,
) -> Option<[Region; N]> {
    let mut holes = [Region { start: 0, len: 0 }; N];
    let mut count = 0;
    let mut cursor = 0;
    loop {
        // Lowest tenant that ends above the cursor.
        let mut next: Option<Region> = None;
        let mut i = 0;
        while i < tenants.len() {
            let t = tenants[i];
            if t.end() > cursor {
                next = match next {
                    Some(n) if n.start <= t.start => Some(n),
                    _ => Some(t),
                };
            }
            i += 1;
        }
        let hole_end = match next {
            Some(t) if t.start < capacity_dwords => t.start,
            _ => capacity_dwords,
        };
        if hole_end > cursor {
            if count == N {
                return None;
            }
            holes[count] = Region {
                start: cursor,
                len: hole_end - cursor,
            };
            count += 1;
        }
        match next {
            Some(t) if t.start < capacity_dwords => {
                if t.end() > cursor {
                    cursor = t.end();
                }
            }
            _ => break,
        }
    }
    if count == N { Some(holes) } else { None }
}

/// Sum of `len` over `regions`.
pub const fn total_len(regions: &[Region]) -> u32 {
    let mut i = 0;
    let mut sum = 0;
    while i < regions.len() {
        sum += regions[i].len;
        i += 1;
    }
    sum
}

/// One CRTC state's dlist allocation, as
/// `struct vc4_hvs_dlist_allocation` before it is
/// retired: a pool range, its channel, and whether the hardware was ever
/// pointed at it.
///
/// Fields are private so the channel is always a real HVS channel: upstream
/// allocates nothing for `VC4_HVS_CHANNEL_DISABLED` (vc4_hvs.c:1102-1103), and
/// [`DlistEntry::new`] refuses any index `>= HVS_NUM_CHANNELS`. An entry that
/// does not exist (upstream `!alloc` / `!drm_mm_node_allocated`,
/// vc4_hvs.c:1162-1166) is the caller's `None`, not a state of this type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DlistEntry {
    region: Region,
    channel: usize,
    programmed: bool,
}

/// What [`DlistEntry::retire`] decided: the two exits of
/// `vc4_hvs_mark_dlist_entry_stale` (vc4_hvs.c:1156-1194).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Retired {
    /// Never programmed: release the range now (vc4_hvs.c:1176-1181).
    FreeNow(Region),
    /// Programmed: keep the range until [`StaleDlistEntry::releasable`]
    /// (vc4_hvs.c:1183-1193).
    Stale(StaleDlistEntry),
}

/// A retired, programmed dlist awaiting its frame count: an entry on
/// upstream's `stale_dlist_entries` list (vc4_hvs.c:1188). Only this type
/// carries a target frame count, so a stamp can never be read off an entry
/// that was not stamped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaleDlistEntry {
    region: Region,
    channel: usize,
    target_frame_count: u8,
}

impl DlistEntry {
    /// A fresh, not-yet-programmed allocation of `region` for `channel`
    /// (`alloc->channel = channel`, vc4_hvs.c:1139; kzalloc leaves
    /// `dlist_programmed` false, :1105).
    ///
    /// # Errors
    ///
    /// `ChannelError::InvalidChannel` for `channel >= HVS_NUM_CHANNELS`.
    pub fn new(region: Region, channel: usize) -> Result<Self, ChannelError> {
        validate_channel(channel)?;
        Ok(Self {
            region,
            channel,
            programmed: false,
        })
    }

    /// The pool range this entry owns.
    #[must_use]
    pub const fn region(&self) -> Region {
        self.region
    }

    /// The HVS channel this entry was allocated for.
    #[must_use]
    pub const fn channel(&self) -> usize {
        self.channel
    }

    /// Whether the hardware was ever pointed at this entry.
    #[must_use]
    pub const fn programmed(&self) -> bool {
        self.programmed
    }

    /// The list was installed in `SCALER6_DISPX_LPTRS`:
    /// `vc4_state->mm->dlist_programmed = true` (vc4_hvs.c:1705).
    pub fn mark_programmed(&mut self) {
        self.programmed = true;
    }

    /// The owning CRTC state is destroyed: `vc4_hvs_mark_dlist_entry_stale`
    /// (vc4_hvs.c:1156-1194). A list the hardware never saw is freed at once
    /// (:1176-1181); a programmed one is stamped with
    /// [`retire_target_frame_count`]`(frcnt_now)` (:1183-1184), where
    /// `frcnt_now` is this entry's channel's FRCNT read at retire time.
    ///
    /// Upstream also clears and enables the channel's EOF interrupt here (:1190-1191) to drive its
    /// sweep worker. This driver sweeps at the next allocation (deviation DEV-95), so retiring
    /// writes no register.
    #[must_use]
    pub fn retire(self, frcnt_now: u8) -> Retired {
        if !self.programmed {
            return Retired::FreeNow(self.region);
        }
        Retired::Stale(StaleDlistEntry {
            region: self.region,
            channel: self.channel,
            target_frame_count: retire_target_frame_count(frcnt_now),
        })
    }
}

impl StaleDlistEntry {
    /// The pool range still held.
    #[must_use]
    pub const fn region(&self) -> Region {
        self.region
    }

    /// The HVS channel whose FRCNT the stamp is against.
    #[must_use]
    pub const fn channel(&self) -> usize {
        self.channel
    }

    /// The stamp taken at retire time (vc4_hvs.c:1184).
    #[must_use]
    pub const fn target_frame_count(&self) -> u8 {
        self.target_frame_count
    }

    /// May the sweep release this range? The negation of the `continue`
    /// in `vc4_hvs_dlist_free_work` (vc4_hvs.c:1278-1284) over one sample of
    /// every channel's FRCNT and ENB (`frcnt[i]`, `active[i]`, :1274-1277):
    /// released when the channel is inactive or its counter has reached the
    /// stamp ([`dlist_entry_in_use`]).
    ///
    /// The exhaustion path (vc4_hvs.c:1123-1133) frees every stale entry
    /// without asking this predicate.
    ///
    /// # Errors
    ///
    /// `ChannelError::InvalidChannel` if the channel does not index the samples. Unreachable, since
    /// [`DlistEntry::new`] validated it, but returned instead of an unchecked index that would
    /// panic.
    pub fn releasable(
        &self,
        frcnt: &[u8; HVS_NUM_CHANNELS],
        active: &[bool; HVS_NUM_CHANNELS],
    ) -> Result<bool, ChannelError> {
        match (frcnt.get(self.channel), active.get(self.channel)) {
            (Some(&f), Some(&a)) => Ok(!dlist_entry_in_use(self.target_frame_count, f, a)),
            _ => Err(ChannelError::InvalidChannel { ch: self.channel }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Position of `r` in [`LAYOUT`], for readable expected errors.
    fn idx(r: Region) -> usize {
        LAYOUT.iter().position(|&x| x == r).unwrap()
    }

    #[test]
    fn production_layout_is_valid() {
        assert_eq!(validate(&LAYOUT, CAPACITY_DWORDS), Ok(()));
    }

    /// The offsets the kernel module programs: the allocator starts at `HVS_BOOTLOADER_DLIST_END` =
    /// 32 (vc4_regs.h:1139) and the two kernels take the first 2 * 11 dwords, as upstream's two
    /// bind-time inserts do (vc4_hvs.c:583).
    #[test]
    fn offsets_from_the_bootloader_end() {
        assert_eq!(FIRMWARE.end(), 32);
        assert_eq!((LINEAR_KERNEL.start, LINEAR_KERNEL.end()), (32, 43));
        assert_eq!((NEAREST_KERNEL.start, NEAREST_KERNEL.end()), (43, 54));
        assert_eq!(LAYOUT_END_DWORDS, 54);
    }

    /// There is no unowned dword between the firmware reservation and the pool: firmware, both
    /// kernels, then the pool, back to back.
    #[test]
    fn layout_has_no_hole_below_pool() {
        let chain = [FIRMWARE, LINEAR_KERNEL, NEAREST_KERNEL, DLIST_POOL[0]];
        for w in chain.windows(2) {
            assert_eq!(
                w[0].end(),
                w[1].start,
                "hole between {:?} and {:?}",
                w[0],
                w[1]
            );
        }
    }

    /// A static tenant moved into the pool is refused.
    #[test]
    fn kernel_inside_pool_is_rejected() {
        let mut bad = POOL_LAYOUT;
        bad[idx(NEAREST_KERNEL)].start = 2048;
        assert_eq!(
            validate(&bad, CAPACITY_DWORDS),
            Err(LayoutError::Overlap {
                a: idx(NEAREST_KERNEL),
                b: LAYOUT.len()
            })
        );
    }

    #[test]
    fn region_past_capacity_is_rejected() {
        let mut bad = LAYOUT;
        bad[idx(NEAREST_KERNEL)].start = CAPACITY_DWORDS - 1;
        assert_eq!(
            validate(&bad, CAPACITY_DWORDS),
            Err(LayoutError::OutOfRam {
                index: idx(NEAREST_KERNEL)
            })
        );
        // A capacity below the layout's top is the probe-time CXM failure.
        assert_eq!(
            validate(&LAYOUT, LAYOUT_END_DWORDS - 1),
            Err(LayoutError::OutOfRam {
                index: idx(NEAREST_KERNEL)
            })
        );
    }

    #[test]
    fn overflowing_or_empty_region_is_rejected() {
        let wraps = [Region {
            start: u32::MAX,
            len: 2,
        }];
        assert_eq!(
            validate(&wraps, u32::MAX),
            Err(LayoutError::OutOfRam { index: 0 })
        );
        let empty = [Region { start: 0, len: 0 }];
        assert_eq!(
            validate(&empty, CAPACITY_DWORDS),
            Err(LayoutError::Empty { index: 0 })
        );
    }

    // --- DLIST_POOL ---

    #[test]
    fn pool_layout_is_valid() {
        assert_eq!(validate(&POOL_LAYOUT, CAPACITY_DWORDS), Ok(()));
    }

    /// One hole: upstream's `dlist_mm` (vc4_hvs.c:2219-2221, 4064 dwords)
    /// less its two kernel nodes.
    #[test]
    fn pool_is_the_declared_complement() {
        assert_eq!(
            DLIST_POOL,
            [Region {
                start: 54,
                len: 4042
            }]
        );
        assert_eq!(DLIST_POOL_DWORDS, 4042);
        assert_eq!(
            DLIST_POOL_DWORDS + LINEAR_KERNEL.len + NEAREST_KERNEL.len,
            CAPACITY_DWORDS - FIRMWARE_RESERVED_DWORDS
        );
    }

    /// Every dword of the RAM is owned by exactly one of a static tenant or
    /// a pool hole.
    #[test]
    fn tenants_and_pool_tile_the_ram() {
        for dw in 0..CAPACITY_DWORDS {
            let owners = POOL_LAYOUT
                .iter()
                .filter(|r| r.start <= dw && dw < r.end())
                .count();
            assert_eq!(owners, 1, "dword {dw}");
        }
    }

    /// A pool hole shifted onto a tenant is refused by the same `validate`.
    #[test]
    fn shifted_pool_hole_is_rejected() {
        let pool = LAYOUT.len();
        let mut bad = POOL_LAYOUT;
        bad[pool].start -= 1;
        assert_eq!(
            validate(&bad, CAPACITY_DWORDS),
            Err(LayoutError::Overlap {
                a: idx(NEAREST_KERNEL),
                b: pool
            })
        );
    }

    #[test]
    fn complement_demands_the_exact_hole_count() {
        assert_eq!(complement::<2>(&LAYOUT, CAPACITY_DWORDS), None);
        // Unsorted input gives the same holes.
        let mut rev = LAYOUT;
        rev.reverse();
        assert_eq!(complement::<1>(&rev, CAPACITY_DWORDS), Some(DLIST_POOL));
        // No tenants: one hole, the whole RAM; a tenant flush with the top
        // leaves no trailing hole.
        assert_eq!(
            complement::<1>(&[], CAPACITY_DWORDS),
            Some([Region {
                start: 0,
                len: CAPACITY_DWORDS
            }])
        );
        let top = [Region {
            start: 4000,
            len: 96,
        }];
        assert_eq!(
            complement::<1>(&top, CAPACITY_DWORDS),
            Some([Region {
                start: 0,
                len: 4000
            }])
        );
        // A tenant in the middle leaves two holes, not one.
        let mid = [Region {
            start: 2000,
            len: 96,
        }];
        assert_eq!(complement::<1>(&mid, CAPACITY_DWORDS), None);
        assert!(complement::<2>(&mid, CAPACITY_DWORDS).is_some());
    }

    // --- DlistEntry retire / sweep (vc4_hvs.c:1156-1194, :1264-1286) ---

    const POOL0: Region = DLIST_POOL[0];

    fn stale(ch: usize, frcnt_now: u8) -> StaleDlistEntry {
        let mut e = DlistEntry::new(POOL0, ch).unwrap();
        e.mark_programmed();
        match e.retire(frcnt_now) {
            Retired::Stale(s) => s,
            other => panic!("programmed entry retired as {other:?}"),
        }
    }

    #[test]
    fn entry_refuses_a_channel_the_hvs_does_not_have() {
        assert_eq!(
            DlistEntry::new(POOL0, HVS_NUM_CHANNELS),
            Err(ChannelError::InvalidChannel {
                ch: HVS_NUM_CHANNELS
            })
        );
        assert!(DlistEntry::new(POOL0, HVS_NUM_CHANNELS - 1).is_ok());
    }

    /// Checked but never programmed (TEST_ONLY, failed commit): freed at once
    /// whatever the counter reads (vc4_hvs.c:1176-1181).
    #[test]
    fn unprogrammed_entry_is_freed_now() {
        let e = DlistEntry::new(POOL0, 1).unwrap();
        assert!(!e.programmed());
        assert_eq!(e.retire(17), Retired::FreeNow(POOL0));
    }

    #[test]
    fn programmed_entry_is_stamped_frcnt_plus_one() {
        let s = stale(1, 17);
        assert_eq!(
            (s.region(), s.channel(), s.target_frame_count()),
            (POOL0, 1, 18)
        );
    }

    /// Inactive channel: released even though its counter never reached the
    /// stamp (a disabled channel's FRCNT is frozen, vc4_hvs.c:1279).
    #[test]
    fn inactive_channel_releases_regardless_of_frcnt() {
        let s = stale(1, 17); // target 18
        let frcnt = [0, 17, 0];
        assert_eq!(s.releasable(&frcnt, &[true, false, true]), Ok(true));
        assert_eq!(s.releasable(&frcnt, &[true, true, true]), Ok(false));
    }

    #[test]
    fn active_channel_releases_once_frcnt_reaches_the_stamp() {
        let s = stale(0, 40); // target 41
        let on = [true; HVS_NUM_CHANNELS];
        assert_eq!(s.releasable(&[40, 0, 0], &on), Ok(false));
        assert_eq!(s.releasable(&[41, 0, 0], &on), Ok(true));
        assert_eq!(s.releasable(&[42, 0, 0], &on), Ok(true));
    }

    /// 6-bit wrap: retired at FRCNT 63 the stamp is 0; the entry is still in
    /// use while the counter reads 63 and released once it wraps to 0 or 1.
    #[test]
    fn stamp_across_the_six_bit_wrap() {
        let s = stale(0, 63);
        assert_eq!(s.target_frame_count(), 0);
        let on = [true; HVS_NUM_CHANNELS];
        assert_eq!(s.releasable(&[63, 0, 0], &on), Ok(false));
        assert_eq!(s.releasable(&[0, 0, 0], &on), Ok(true));
        assert_eq!(s.releasable(&[1, 0, 0], &on), Ok(true));
        // Half a period behind the stamp still reads as "not yet" (RFC1982).
        assert_eq!(s.releasable(&[33, 0, 0], &on), Ok(false));
    }

    /// The predicate reads only the entry's own channel's samples.
    #[test]
    fn sweep_reads_only_the_entrys_channel() {
        let s = stale(2, 5); // target 6
        assert_eq!(s.releasable(&[63, 63, 5], &[false, false, true]), Ok(false));
        assert_eq!(s.releasable(&[0, 0, 6], &[true, true, true]), Ok(true));
    }
}
