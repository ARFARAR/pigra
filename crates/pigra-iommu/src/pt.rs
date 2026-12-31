// SPDX-License-Identifier: GPL-2.0-only
//! BCM2712 IOMMU page-table walker — mirror of `bcm2712_iommu_map` /
//! `bcm2712_iommu_unmap` / `bcm2712_iommu_iova_to_phys` from
//! drivers/iommu/bcm2712-iommu.c (7.2). Operates on plain `&mut [u32]` slices.
//!
//! Table geometry. Upstream keeps two page shifts apart:
//! the IOMMU page is always 4 KiB (`IOMMU_PAGE_SHIFT`, :105), but page tables
//! are allocated in whole *Linux* pages, so an L2 table holds
//! `1 << LX_PAGEWORDS_SHIFT` PTEs with `LX_PAGEWORDS_SHIFT = PAGE_SHIFT - 2`
//! (:108) — 4096 on the 16 KiB Pi 5 kernel, 1024 on a 4 KiB kernel. Every
//! L2 index below uses `PtConfig::lx_pagewords_shift`, never the IOMMU-page
//! shift.
//!
//! Allocation of new L2 pages and the `dma_sync_single_for_{cpu,device}`
//! bracketing are the caller's (kernel-side) responsibility. The per-L2-page
//! API (`map_begin` + `map_l2`, `unmap_begin` + `unmap_l2`) exists so the
//! caller can bracket each Linux page exactly where upstream does
//! (:334-343 map, :381-390 unmap) with one call per L2 page, not per PTE.
//! `map`/`unmap` are the whole-range convenience forms over the same per-page
//! steps.

use core::num::NonZeroU32;

use super::error::PtError;
use crate::pigra_regs::iommu::{
    IOMMU_HUGEPAGE_SHIFT, IOMMU_PAGE_SHIFT, IOMMU_PAGEWORDS_SHIFT, PTE_WORD_SHIFT, pte,
};

/// IOMMU page-table walker configuration. Aperture from `IommuConfig`,
/// page-size masks from `MMMU_DEBUG_INFO`, `lx_pagewords_shift` from the
/// kernel's `PAGE_SHIFT` via [`lx_pagewords_shift`].
#[derive(Debug, Clone, Copy)]
pub struct PtConfig {
    pub aperture_base: u64,
    pub aperture_end: u64,
    pub bigpage_mask: u32,
    pub superpage_mask: u32,
    /// C `LX_PAGEWORDS_SHIFT = PAGE_SHIFT - 2` (bcm2712-iommu.c:109): log2 of
    /// the number of PTEs in one L2 table (= one Linux page).
    pub lx_pagewords_shift: u32,
}

/// `LX_PAGEWORDS_SHIFT = PAGE_SHIFT - 2` (bcm2712-iommu.c:109). Upstream
/// requires `PAGE_SIZE >= IOMMU_PAGE_SIZE` (:90); a smaller page is rejected.
pub fn lx_pagewords_shift(page_shift: u32) -> Result<u32, PtError> {
    if page_shift < IOMMU_PAGE_SHIFT {
        return Err(PtError::PageShiftTooSmall { page_shift });
    }
    Ok(page_shift - PTE_WORD_SHIFT)
}

impl PtConfig {
    /// `LX_PAGEWORDS_MASK = (1 << LX_PAGEWORDS_SHIFT) - 1` (bcm2712-iommu.c:110).
    #[inline(always)]
    fn lx_mask(&self) -> u32 {
        (1u32 << self.lx_pagewords_shift) - 1
    }

    /// Number of PTE words in one L2 table (= one Linux page).
    #[inline(always)]
    pub fn l2_words(&self) -> usize {
        1usize << self.lx_pagewords_shift
    }

    /// Top-table entries written per L2 Linux page:
    /// `1 << (PAGE_SHIFT - IOMMU_PAGE_SHIFT)` (bcm2712-iommu.c:315-316) — 4 on
    /// the 16 KiB kernel. `PAGE_SHIFT - IOMMU_PAGE_SHIFT` equals
    /// `LX_PAGEWORDS_SHIFT - IOMMU_PAGEWORDS_SHIFT`.
    #[inline(always)]
    pub fn top_entries_per_l2(&self) -> usize {
        1usize << (self.lx_pagewords_shift - IOMMU_PAGEWORDS_SHIFT)
    }
}

/// One mapping operation request.
#[derive(Debug, Clone, Copy)]
pub struct MapRequest {
    /// Target IOVA — must fall within `[aperture_base, aperture_end)`.
    pub iova: u64,
    /// Source physical address.
    pub pa: u64,
    /// Per-chunk byte count. This is the size used for the page-size
    /// alignment selection — mirrors the `bytes` argument of
    /// `bcm2712_iommu_map` before `bytes *= count` (see
    /// bcm2712-iommu.c:264 vs :270). The actual byte range mapped is
    /// `bytes * count`; both `bytes` and the product must be multiples of
    /// `IOMMU_PAGE_SIZE` (4 KB).
    pub bytes: u64,
    /// Number of contiguous chunks of `bytes` each — mirrors the `count`
    /// argument of `bcm2712_iommu_map`; `bytes` is the per-chunk size used
    /// for page-size alignment selection.
    pub count: u64,
    /// Whether the mapping is writeable (`MMMU_PTE_WRITEABLE`).
    pub writeable: bool,
}

/// Result of `map`/`unmap`: bytes actually mapped/unmapped, and net change in
/// the count of valid PTEs (positive for map, negative for unmap as `i32`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MapResult {
    pub bytes: u64,
    pub nmapped_delta: i32,
}

/// Walk state of one map/unmap call, carried across per-L2-page steps. The
/// fields are the C locals of `bcm2712_iommu_map` (:263, :266) — `p`,
/// `p_last` (IOMMU page indices relative to the aperture base) and `entry`
/// (the next PTE value; 0 for unmap). `#[repr(C)]` because the kernel
/// wrapper keeps it in a C stack frame between the per-page FFI calls.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PtCursor {
    pub p: u32,
    pub p_last: u32,
    pub entry: u32,
}

impl PtCursor {
    /// `p > p_last` — the C `while (p <= p_last)` loop condition (:331, :377).
    #[inline(always)]
    pub fn is_done(&self) -> bool {
        self.p > self.p_last
    }

    /// L2 table index of the next PTE: `p >> LX_PAGEWORDS_SHIFT` (:332, :378).
    #[inline(always)]
    pub fn lxp(&self, cfg: &PtConfig) -> usize {
        (self.p >> cfg.lx_pagewords_shift) as usize
    }
}

/// Returns the value to OR into PTE bits 31:30 based on `(iova|pa|bytes)`
/// alignment. Mirrors lines 318–323 of `bcm2712_iommu_map`. Argument is the
/// 32-bit truncated alignment word.
pub fn page_size_bits(align: u32, bigpage_mask: u32, superpage_mask: u32) -> u32 {
    let huge_mask = (1u32 << IOMMU_HUGEPAGE_SHIFT) - 1;
    if align & huge_mask == 0 {
        pte::SIZE_4M << pte::PAGESIZE_SHIFT
    } else if superpage_mask != 0 && align & superpage_mask == 0 {
        pte::SIZE_1M << pte::PAGESIZE_SHIFT
    } else if bigpage_mask != 0 && align & bigpage_mask == 0 {
        pte::SIZE_64K << pte::PAGESIZE_SHIFT
    } else {
        pte::SIZE_4K << pte::PAGESIZE_SHIFT
    }
}

/// Link a freshly allocated L2 Linux page into the top-level table. Mirrors
/// bcm2712-iommu.c:296 + :315-318:
///
/// ```c
/// u |= MMMU_PTE_VALID;
/// for (i = lxp << (PAGE_SHIFT - IOMMU_PAGE_SHIFT);
///      i < (lxp + 1) << (PAGE_SHIFT - IOMMU_PAGE_SHIFT); i++)
///         mmu->top_table[i] = u++;
/// ```
///
/// One Linux page holds `cfg.top_entries_per_l2()` IOMMU pages, each of which
/// gets its own top-table entry with an incrementing PFN (4 entries on the
/// 16 KiB kernel). `l2_pfn` is the IOMMU page number of the
/// start of the L2 table (`dma >> IOMMU_PAGE_SHIFT`, :133). Nothing is
/// written on error.
///
/// Deliberate defensive deviation: upstream has no PFN-range check; an
/// oversized PFN would carry into `MMMU_PTE_VALID`. On Pi 5 (35-bit PA) the
/// check cannot fire.
pub fn link_l2_in_top(
    top_table: &mut [u32],
    cfg: &PtConfig,
    lxp: usize,
    l2_pfn: u32,
) -> Result<(), PtError> {
    let n = cfg.top_entries_per_l2();
    let first = lxp.saturating_mul(n);
    let len = top_table.len() / n;
    let slots = top_table
        .get_mut(first..first.saturating_add(n))
        .ok_or(PtError::L2IndexOutOfRange { lxp, len })?;
    // Last PFN written is `l2_pfn + n - 1`; it must still fit the field.
    let last_pfn = l2_pfn.saturating_add(n as u32 - 1);
    if l2_pfn & !pte::PFN_MASK != 0 || last_pfn & !pte::PFN_MASK != 0 {
        return Err(PtError::PfnOverflow { pfn: l2_pfn });
    }
    // `mmu->top_table[i] = u++` with `u = pfn | VALID`.
    for (u, slot) in (pte::VALID | l2_pfn..).zip(slots.iter_mut()) {
        *slot = u;
    }
    Ok(())
}

/// First half of `bcm2712_iommu_map`: aperture check (:269-274), page
/// indices (:277-279) and the first PTE value (:263-264, :317-325). Returns
/// the cursor the per-L2-page steps advance. No table is touched.
///
/// `bytes * count == 0` is refused: C would underflow `p_last`
/// (`bytes - 1` wraps); we surface `OutsideAperture` with `end == iova`.
pub fn map_begin(cfg: &PtConfig, req: MapRequest) -> Result<PtCursor, PtError> {
    // Page-size bits (4M / 1M / 64K / 4K) from joint alignment. Mirrors
    // bcm2712-iommu.c:264: `align = (u32)(iova | pa | bytes)` — computed
    // from the PER-CHUNK `bytes` BEFORE `bytes *= count` (bcm2712-iommu.c:270).
    let align = (req.iova as u32) | (req.pa as u32) | (req.bytes as u32);

    let total = req.bytes.saturating_mul(req.count);
    let (p, p_last) = page_range(cfg, req.iova, total)?;

    // Build base PTE: VALID + PFN of pa.
    // Deliberate defensive deviation from C (bcm2712-iommu.c:263): C has no
    // `& PFN_MASK` — an oversized PFN there would corrupt the VALID /
    // WRITEABLE / PAGESIZE fields. On Pi 5 (35-bit PA space, pfn < 2^23)
    // the mask can never fire, so we keep the defensive `& PFN_MASK` at
    // zero runtime cost.
    let mut entry = pte::VALID | ((req.pa >> IOMMU_PAGE_SHIFT) as u32 & pte::PFN_MASK);
    entry |= page_size_bits(align, cfg.bigpage_mask, cfg.superpage_mask);
    if req.writeable {
        entry |= pte::WRITEABLE;
    }
    Ok(PtCursor { p, p_last, entry })
}

/// `[p, p_last]` for `[iova, iova + bytes)`, after the aperture check shared
/// by map (:271) and unmap (:361).
fn page_range(cfg: &PtConfig, iova: u64, bytes: u64) -> Result<(u32, u32), PtError> {
    if bytes == 0 || iova < cfg.aperture_base || iova.saturating_add(bytes) > cfg.aperture_end {
        return Err(PtError::OutsideAperture {
            iova,
            end: iova.saturating_add(bytes),
            aperture_base: cfg.aperture_base,
            aperture_end: cfg.aperture_end,
        });
    }
    let iova_off = iova - cfg.aperture_base;
    Ok((
        (iova_off >> IOMMU_PAGE_SHIFT) as u32,
        ((iova_off + bytes - 1) >> IOMMU_PAGE_SHIFT) as u32,
    ))
}

/// The L2-table fill of `bcm2712_iommu_map` (bcm2712-iommu.c:281-315) as a pure automaton.
///
/// Upstream allocates every missing L2 page with `GFP_KERNEL` while holding
/// `hw_lock` (:287, :293, :127). Here the caller drops the lock around the one
/// allocation and uses the map's gfp; every decision of that loop is made
/// here, the caller only carries it out:
///
/// | [`L2Fill::next`] says | the caller, `hw_lock` held unless stated |
/// |---|---|
/// | [`L2Step::Walk`]    | the PTE walk, in the same critical section (:340-357) |
/// | [`L2Step::Alloc`]   | unlock, allocate one page with its gfp (:293), relock, [`L2Fill::allocated`] |
/// | [`L2Step::Install`] | `dma_sync` bracket around [`L2Fill::link`] (:297-310), then publish `tables[lxp]` |
///
/// After `Walk` a page still in `spare_pfn` lost the race: the caller frees it
/// after unlocking. On any `Err` it unlocks, frees the
/// held page if any and returns `-ENOMEM` (:324-328).
///
/// The race exists because the core takes no per-domain lock around
/// `map_pages` (`iommu_map_nosync`, `iommu.c:2676-2705`): while one mapper
/// allocates, another can install the same index. Invariants (unit tests
/// `l2fill_*` below; every interleaving of two mappers in
/// `tests/l2fill_race.rs`):
/// - *Safety.* `lxp` only moves past an index `present` reported populated,
///   and a populated index stays populated (`tables[]` goes NULL → non-NULL
///   only under `hw_lock` and is freed only in `remove()`, unreachable while a
///   client holds the module, `iommu.c:506`). So `Walk` ⇒ every table of the
///   span exists, i.e. the walk never meets a NULL table
///   (`l2_span_equals_pages_touched_by_map_walk`).
/// - *No hidden page.* Only `link` writes the top table, for the index the
///   caller publishes next; a page still held at `Walk` was never linked,
///   hence never visible to the hardware.
/// - *Bounded.* `Alloc` only with nothing held, and only `link` releases a
///   held page: allocations ≤ installs + 1, and the +1 (a surplus) means a
///   racer filled an index of the span, so then installs ≤ `K − 1`. A span
///   of `K` indices takes ≤ `2K + 1` calls of `next`.
///
/// `#[repr(C)]`: three `u32`, so a C caller can keep it in its stack frame
/// between calls. `Option<NonZeroU32>` is
/// ABI-compatible with `u32` (core `NonZero` docs, "Layout"), `None` being 0:
/// the failure value of `bcm2712_iommu_get_page` (bcm2712-iommu.c:133-136) is "no page".
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct L2Fill {
    /// First index not yet seen populated — the C `lxp` (bcm2712-iommu.c:288).
    pub lxp: u32,
    /// Last index of the span: `p_last >> LX_PAGEWORDS_SHIFT` (:289).
    pub lxp_last: u32,
    /// IOMMU page number of the allocated, not yet installed page.
    pub spare_pfn: Option<NonZeroU32>,
}

// The C mirror is three `u32` (iommu_shim.h); the niche keeps it that size.
const _: () = assert!(core::mem::size_of::<L2Fill>() == 3 * core::mem::size_of::<u32>());

/// What [`L2Fill::next`] asks of the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum L2Step {
    /// Every index of the span has been seen populated. Those passed before
    /// the last relock were seen in an earlier critical section and are still
    /// populated: `tables[]` only goes NULL → non-NULL (*Safety* of [`L2Fill`]).
    Walk,
    /// `lxp` is missing and no page is held: allocate one outside the lock.
    Alloc,
    /// `lxp` is missing and page `pfn` is held: link and publish it there.
    Install { lxp: u32, pfn: NonZeroU32 },
}

impl L2Fill {
    /// The L2 span the walk of `cur` touches (:288-289); nothing held.
    pub fn new(cfg: &PtConfig, cur: &PtCursor) -> Self {
        Self {
            lxp: cur.p >> cfg.lx_pagewords_shift,
            lxp_last: cur.p_last >> cfg.lx_pagewords_shift,
            spare_pfn: None,
        }
    }

    /// One scan under `hw_lock` (:288-290): skip the indices `present`
    /// reports populated, then decide. `len` is the length of `tables[]`;
    /// `present(i)` is asked only for `i < len`. A span past `tables[]` is
    /// refused (upstream indexes unchecked; the aperture check keeps it in
    /// range, so this cannot fire on a sane configuration).
    pub fn next<F>(&mut self, len: usize, mut present: F) -> Result<L2Step, PtError>
    where
        F: FnMut(usize) -> bool,
    {
        if self.lxp_last as usize >= len {
            return Err(PtError::L2IndexOutOfRange {
                lxp: self.lxp_last as usize,
                len,
            });
        }
        while self.lxp <= self.lxp_last {
            if !present(self.lxp as usize) {
                return Ok(match self.spare_pfn {
                    None => L2Step::Alloc,
                    Some(pfn) => L2Step::Install { lxp: self.lxp, pfn },
                });
            }
            // `u32::MAX` as the last index: nothing past it to scan.
            match self.lxp.checked_add(1) {
                Some(n) => self.lxp = n,
                None => break,
            }
        }
        Ok(L2Step::Walk)
    }

    /// Record the page allocated after [`L2Step::Alloc`] (lock retaken).
    /// Page number 0 is the allocator's failure (bcm2712-iommu.c:133-136, :294-295): `Err`,
    /// the map fails with `-ENOMEM` and nothing is held.
    pub fn allocated(&mut self, pfn: u32) -> Result<(), PtError> {
        let lxp = self.lxp as usize;
        self.spare_pfn = Some(NonZeroU32::new(pfn).ok_or(PtError::MissingL2Table { lxp })?);
        Ok(())
    }

    /// After [`L2Step::Install`]: write the held page's top-table entries
    /// (:296, :302-305 via [`link_l2_in_top`]). On success the page is no
    /// longer held — the caller publishes `tables[lxp]` before it drops the
    /// lock, and the next scan moves past it. On `Err` nothing is written
    /// and the page stays held for the caller to free.
    pub fn link(&mut self, top_table: &mut [u32], cfg: &PtConfig) -> Result<(), PtError> {
        let lxp = self.lxp as usize;
        let pfn = self.spare_pfn.ok_or(PtError::MissingL2Table { lxp })?;
        link_l2_in_top(top_table, cfg, lxp, pfn.get())?;
        self.spare_pfn = None;
        Ok(())
    }
}

/// Inner loop of bcm2712-iommu.c:349-354 over ONE L2 Linux page: writes
/// `entry++` from `cur.p` up to the end of that page or `p_last`, whichever
/// comes first. `write_pte(slot, val)` stores and reports whether the slot
/// was zero. Returns the number of PTEs that flipped from zero
/// (`nmapped_pages += !tbl[...]`, :350).
fn map_step<F>(cfg: &PtConfig, cur: &mut PtCursor, mut write_pte: F) -> Result<u32, PtError>
where
    F: FnMut(usize, u32) -> Result<bool, PtError>,
{
    let mask = cfg.lx_mask();
    let mut newly = 0u32;
    while !cur.is_done() {
        if write_pte((cur.p & mask) as usize, cur.entry)? {
            newly += 1;
        }
        // The C code does `entry++` because PFN occupies the low bits and
        // PFN+1 does not collide with the higher fields as long as PFN stays
        // under the 28-bit mask. Mirror exactly.
        cur.entry = cur.entry.wrapping_add(1);
        cur.p += 1;
        // `if (IS_ALIGNED(++p, (1u << LX_PAGEWORDS_SHIFT))) break;` (:339).
        if cur.p & mask == 0 {
            break;
        }
    }
    Ok(newly)
}

/// One L2 Linux page of the map PTE loop (bcm2712-iommu.c:345-356 minus the
/// `dma_sync_*` pair, which the caller issues around this call). `tbl` is
/// the L2 table for `cur.lxp(cfg)`; it must be exactly `cfg.l2_words()` long.
/// Returns the number of PTEs that went from zero to valid.
pub fn map_l2(cfg: &PtConfig, cur: &mut PtCursor, tbl: &mut [u32]) -> Result<u32, PtError> {
    check_l2_len(cfg, cur, tbl.len())?;
    let lxp = cur.lxp(cfg);
    let expected = cfg.l2_words();
    map_step(cfg, cur, |slot, val| {
        let len = tbl.len();
        let cell = tbl
            .get_mut(slot)
            .ok_or(PtError::L2TableSizeMismatch { lxp, len, expected })?;
        let was_zero = *cell == 0;
        *cell = val;
        Ok(was_zero)
    })
}

/// A table that is not exactly one Linux page would make `p & LX_PAGEWORDS_MASK`
/// index past its end (or silently alias); refuse it.
fn check_l2_len(cfg: &PtConfig, cur: &PtCursor, len: usize) -> Result<(), PtError> {
    if len != cfg.l2_words() {
        return Err(PtError::L2TableSizeMismatch {
            lxp: cur.lxp(cfg),
            len,
            expected: cfg.l2_words(),
        });
    }
    Ok(())
}

/// Per-PTE form of the map walk: `write_pte(lxp, slot, val)` is invoked for
/// every PTE in upstream order. Used by the cref write-order parity tests and
/// the asm canary; production code uses [`map_begin`] + [`map_l2`].
pub fn map_with<F>(cfg: &PtConfig, req: MapRequest, mut write_pte: F) -> Result<MapResult, PtError>
where
    F: FnMut(usize, usize, u32) -> Result<bool, PtError>,
{
    let mut cur = map_begin(cfg, req)?;
    let mut delta: i32 = 0;
    while !cur.is_done() {
        let lxp = cur.lxp(cfg);
        delta += map_step(cfg, &mut cur, |slot, val| write_pte(lxp, slot, val))? as i32;
    }
    Ok(MapResult {
        bytes: req.bytes.saturating_mul(req.count),
        nmapped_delta: delta,
    })
}

/// Mirror of `bcm2712_iommu_map` over a whole range. Caller has
/// pre-populated `l2_tables[lxp] = Some(slice_for_that_table)` for every
/// `lxp` that this mapping touches AND has called `link_l2_in_top` for each
/// of those `lxp`. If any required L2 is `None`, returns
/// `Err(PtError::MissingL2Table { lxp })` — mirrors the C `-ENOMEM` after a
/// failed `bcm2712_iommu_get_page` (:311-315).
///
/// Returns `MapResult.bytes = req.bytes * req.count` on success (mirrors
/// C `*mapped = bytes` after `bytes *= count`); `nmapped_delta` is the
/// number of PTEs that flipped from 0 to non-zero (mirrors the C
/// `mmu->nmapped_pages += !tbl[...]` increments).
pub fn map(
    l2_tables: &mut [Option<&mut [u32]>],
    cfg: &PtConfig,
    req: MapRequest,
) -> Result<MapResult, PtError> {
    let mut cur = map_begin(cfg, req)?;
    let len = l2_tables.len();
    let mut delta: i32 = 0;
    while !cur.is_done() {
        let lxp = cur.lxp(cfg);
        let tbl = l2_tables
            .get_mut(lxp)
            .ok_or(PtError::L2IndexOutOfRange { lxp, len })?
            .as_deref_mut()
            .ok_or(PtError::MissingL2Table { lxp })?;
        delta += map_l2(cfg, &mut cur, tbl)? as i32;
    }
    Ok(MapResult {
        bytes: req.bytes.saturating_mul(req.count),
        nmapped_delta: delta,
    })
}

/// First half of `bcm2712_iommu_unmap`: aperture check (:359-362) and page
/// indices (:369-371). Divergence: upstream returns 0 bytes on an aperture
/// violation; we return `Err(OutsideAperture)` (the kernel wrapper maps it
/// back to upstream's `return 0`).
pub fn unmap_begin(cfg: &PtConfig, iova: u64, bytes: u64) -> Result<PtCursor, PtError> {
    let (p, p_last) = page_range(cfg, iova, bytes)?;
    Ok(PtCursor {
        p,
        p_last,
        entry: 0,
    })
}

/// One L2 Linux page of the unmap loop (bcm2712-iommu.c:391-404 minus the
/// `dma_sync_*` pair). `tbl` is the L2 table for `cur.lxp(cfg)`, or `None`
/// when that table was never allocated. Returns the number of PTEs that
/// went from non-zero to zero (`nmapped_pages -= !!tbl[...]`, :397).
///
/// Fix of an upstream bug: when `tbl == NULL` the C loop never advances `p`
/// (:393-404) and spins forever; we skip to the next L2 boundary instead.
pub fn unmap_l2(
    cfg: &PtConfig,
    cur: &mut PtCursor,
    tbl: Option<&mut [u32]>,
) -> Result<u32, PtError> {
    let Some(tbl) = tbl else {
        let next_l2_start = ((cur.p >> cfg.lx_pagewords_shift) + 1) << cfg.lx_pagewords_shift;
        cur.p = next_l2_start.min(cur.p_last + 1);
        return Ok(0);
    };
    check_l2_len(cfg, cur, tbl.len())?;
    let mask = cfg.lx_mask();
    let mut cleared = 0u32;
    let (lxp, len, expected) = (cur.lxp(cfg), tbl.len(), cfg.l2_words());
    while !cur.is_done() {
        let cell = tbl
            .get_mut((cur.p & mask) as usize)
            .ok_or(PtError::L2TableSizeMismatch { lxp, len, expected })?;
        if *cell != 0 {
            cleared += 1;
        }
        *cell = 0;
        cur.p += 1;
        if cur.p & mask == 0 {
            break;
        }
    }
    Ok(cleared)
}

/// Mirror of `bcm2712_iommu_unmap` over a whole range. Zeros PTEs over the
/// requested range. Missing L2 tables are skipped (see [`unmap_l2`]).
/// Returns the number of bytes nominally unmapped and the negated count of
/// previously-non-zero PTEs (so caller can update `nmapped_pages`).
pub fn unmap(
    l2_tables: &mut [Option<&mut [u32]>],
    cfg: &PtConfig,
    iova: u64,
    bytes: u64,
) -> Result<MapResult, PtError> {
    let mut cur = unmap_begin(cfg, iova, bytes)?;
    let len = l2_tables.len();
    let mut delta: i32 = 0;
    while !cur.is_done() {
        let lxp = cur.lxp(cfg);
        let tbl = l2_tables
            .get_mut(lxp)
            .ok_or(PtError::L2IndexOutOfRange { lxp, len })?
            .as_deref_mut();
        delta -= unmap_l2(cfg, &mut cur, tbl)? as i32;
    }
    Ok(MapResult {
        bytes,
        nmapped_delta: delta,
    })
}

/// Mirror of `bcm2712_iommu_iova_to_phys` (:475-497) with the L2-table
/// lookup supplied by the caller: `lookup(lxp)` returns the table for that
/// index or `None` if it is not allocated (C `mmu->tables[lxp] == NULL`,
/// :487-488). Returns `None` when:
/// - `iova` is outside the aperture
/// - the L2 table for the IOVA is missing
/// - the L2 entry is zero (unmapped)
///
/// Divergence: for a zero PTE inside an allocated table upstream returns
/// `0 + (iova & 0xfff)`; we return `None` (the kernel wrapper returns 0).
///
/// The PFN is masked with `pte::PFN_MASK` (low 28 bits) per the C code's
/// `& 0x0FFFFFFFu`. The page offset within the IOMMU page is preserved.
pub fn iova_to_phys_with<'a, F>(cfg: &PtConfig, iova: u64, lookup: F) -> Option<u64>
where
    F: FnOnce(usize) -> Option<&'a [u32]>,
{
    if iova < cfg.aperture_base || iova >= cfg.aperture_end {
        return None;
    }
    let p = ((iova - cfg.aperture_base) >> IOMMU_PAGE_SHIFT) as u32;
    let tbl = lookup((p >> cfg.lx_pagewords_shift) as usize)?;
    let raw = *tbl.get((p & cfg.lx_mask()) as usize)?;
    if raw == 0 {
        return None;
    }
    let pfn = (raw & pte::PFN_MASK) as u64;
    Some((pfn << IOMMU_PAGE_SHIFT) | (iova & ((1u64 << IOMMU_PAGE_SHIFT) - 1)))
}

/// Slice-array form of [`iova_to_phys_with`].
pub fn iova_to_phys(l2_tables: &[Option<&mut [u32]>], cfg: &PtConfig, iova: u64) -> Option<u64> {
    iova_to_phys_with(cfg, iova, |lxp| l2_tables.get(lxp)?.as_deref())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::iommu::pte;
    use std::vec;
    use std::vec::Vec;

    /// PTEs per L2 table on the 16 KiB Pi 5 kernel (`1 << LX_PAGEWORDS_SHIFT`).
    const L2_WORDS: usize = 4096;

    fn make_tables(num_l2: usize) -> (Vec<u32>, Vec<Option<Vec<u32>>>) {
        let top = vec![0u32; L2_WORDS];
        let mut l2s = Vec::with_capacity(num_l2);
        for _ in 0..num_l2 {
            l2s.push(None);
        }
        (top, l2s)
    }

    fn view_mut(l2s: &mut [Option<Vec<u32>>]) -> Vec<Option<&mut [u32]>> {
        l2s.iter_mut()
            .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
            .collect()
    }

    fn pi5_cfg() -> PtConfig {
        PtConfig {
            aperture_base: 40u64 << 30,
            aperture_end: 44u64 << 30,
            bigpage_mask: 0xf000,
            superpage_mask: 0xff000,
            // 16 KiB kernel: PAGE_SHIFT 14 - 2 (bcm2712-iommu.c:109).
            lx_pagewords_shift: 12,
        }
    }

    // ── a) page_size_bits table ──────────────────────────────────────────────

    #[test]
    fn page_size_bits_zero_is_4m() {
        // zero is aligned to everything; huge_mask = (1<<22)-1; 0 & mask == 0
        let got = page_size_bits(0, 0xf000, 0xff000);
        assert_eq!(got, pte::SIZE_4M << pte::PAGESIZE_SHIFT);
    }

    #[test]
    fn page_size_bits_4k_aligned_only() {
        // 0x1000 & 0xf000 = 0x1000 != 0 (not bigpage); not superpage → 4K
        let got = page_size_bits(0x1000, 0xf000, 0xff000);
        assert_eq!(got, pte::SIZE_4K << pte::PAGESIZE_SHIFT);
    }

    #[test]
    fn page_size_bits_64k_bigpage() {
        // 0x10000 & 0xf000 == 0 → bigpage (64K)
        let got = page_size_bits(0x10000, 0xf000, 0xff000);
        assert_eq!(got, pte::SIZE_64K << pte::PAGESIZE_SHIFT);
    }

    #[test]
    fn page_size_bits_1m_superpage() {
        // 0x100000 & 0xff000 == 0 → superpage (1M)
        // but 0x100000 & 0xf000 == 0 too — superpage is checked before bigpage? No:
        // the C checks huge_mask first, then superpage, then bigpage.
        // 0x100000 & (1<<22)-1 = 0x100000 != 0 → not huge
        // superpage_mask=0xff000: 0x100000 & 0xff000 = 0 → superpage
        let got = page_size_bits(0x100000, 0xf000, 0xff000);
        assert_eq!(got, pte::SIZE_1M << pte::PAGESIZE_SHIFT);
    }

    #[test]
    fn page_size_bits_4m_huge() {
        // 0x400000 & (1<<22)-1 = 0x400000 & 0x3fffff = 0 → 4M
        let got = page_size_bits(0x400000, 0xf000, 0xff000);
        assert_eq!(got, pte::SIZE_4M << pte::PAGESIZE_SHIFT);
    }

    #[test]
    fn page_size_bits_bigpage_mask_zero_disables_bigpage() {
        // bigpage_mask=0: the `bigpage_mask != 0` guard skips 64K; 0x10000 not huge, not super
        // superpage_mask=0xff000: 0x10000 & 0xff000 = 0x10000 != 0 → not superpage
        // → 4K
        let got = page_size_bits(0x10000, 0, 0xff000);
        assert_eq!(got, pte::SIZE_4K << pte::PAGESIZE_SHIFT);
    }

    // ── b) link_l2_in_top happy path ─────────────────────────────────────────

    /// On the 16 KiB kernel one L2 Linux page is four IOMMU pages, so
    /// four top-table entries with an incrementing PFN (bcm2712-iommu.c:315-317).
    #[test]
    fn link_l2_happy_16k_writes_four() {
        let mut top = vec![0u32; L2_WORDS];
        link_l2_in_top(&mut top, &pi5_cfg(), 5, 0x4_2000).unwrap();
        for i in 0..4 {
            assert_eq!(top[20 + i], pte::VALID | (0x4_2000 + i as u32));
        }
        assert_eq!(top.iter().filter(|&&v| v != 0).count(), 4);
    }

    #[test]
    fn link_l2_happy_4k_writes_one() {
        let mut top = vec![0u32; 1024];
        let cfg = PtConfig {
            lx_pagewords_shift: 10,
            ..pi5_cfg()
        };
        link_l2_in_top(&mut top, &cfg, 5, 0x4_2000).unwrap();
        assert_eq!(top[5], pte::VALID | 0x4_2000);
        assert_eq!(top.iter().filter(|&&v| v != 0).count(), 1);
    }

    // ── c) link_l2_in_top rejects out-of-range lxp ──────────────────────────

    #[test]
    fn link_l2_out_of_range() {
        // 16 top entries = 4 L2 pages of 4 entries each.
        let mut top = vec![0u32; 16];
        let err = link_l2_in_top(&mut top, &pi5_cfg(), 4, 0).unwrap_err();
        assert_eq!(err, PtError::L2IndexOutOfRange { lxp: 4, len: 4 });
        assert!(top.iter().all(|&v| v == 0));
    }

    // ── d) link_l2_in_top rejects pfn overflow ───────────────────────────────

    #[test]
    fn link_l2_pfn_overflow() {
        let mut top = vec![0u32; 16];
        let err = link_l2_in_top(&mut top, &pi5_cfg(), 0, 0xff00_0000).unwrap_err();
        assert_eq!(err, PtError::PfnOverflow { pfn: 0xff00_0000 });
        // Last of the four PFNs would carry into VALID.
        let err = link_l2_in_top(&mut top, &pi5_cfg(), 0, pte::PFN_MASK - 1).unwrap_err();
        assert_eq!(
            err,
            PtError::PfnOverflow {
                pfn: pte::PFN_MASK - 1
            }
        );
        assert!(top.iter().all(|&v| v == 0));
    }

    // ── per-L2-page walk ─────────────────────────────────────────────────────

    /// A map across an L2 boundary is two `map_l2` steps; the cursor reports
    /// both `lxp`s, the first step stops exactly at the boundary.
    #[test]
    fn map_cursor_crosses_l2_boundary() {
        let cfg = pi5_cfg();
        // Last 2 pages of L2 #0 and first 3 of L2 #1 (16 MiB per L2 on 16 K).
        let iova = cfg.aperture_base + (16 << 20) - 0x2000;
        let req = MapRequest {
            iova,
            pa: 0x10_0000,
            bytes: 0x5000,
            count: 1,
            writeable: false,
        };
        let mut cur = map_begin(&cfg, req).unwrap();
        assert_eq!(cur.lxp(&cfg), 0);
        assert_eq!(cur.p_last >> cfg.lx_pagewords_shift, 1);
        let mut t0 = vec![0u32; L2_WORDS];
        let mut t1 = vec![0u32; L2_WORDS];
        assert_eq!(map_l2(&cfg, &mut cur, &mut t0).unwrap(), 2);
        assert_eq!(cur.lxp(&cfg), 1);
        assert!(!cur.is_done());
        assert_eq!(map_l2(&cfg, &mut cur, &mut t1).unwrap(), 3);
        assert!(cur.is_done());
        assert_eq!(t0[L2_WORDS - 2] & pte::PFN_MASK, 0x100);
        assert_eq!(t1[0] & pte::PFN_MASK, 0x102);
        assert_eq!(t1[2] & pte::PFN_MASK, 0x104);
    }

    /// Closed form of the L2 pages a map of `[iova, iova + size)` needs —
    /// the set the L2 fill populates before the PTE walk. With `off = iova - aperture_base` and
    /// `S = IOMMU_PAGE_SHIFT + lx_pagewords_shift` (one L2 page maps `2^S`
    /// bytes): `first = floor(off / 2^S)`, `last = floor((off + size - 1) / 2^S)`,
    /// `K = last - first + 1`.
    fn needed_l2_indices(cfg: &PtConfig, iova: u64, size: u64) -> core::ops::RangeInclusive<usize> {
        let s = IOMMU_PAGE_SHIFT + cfg.lx_pagewords_shift;
        let off = iova - cfg.aperture_base;
        ((off >> s) as usize)..=(((off + size - 1) >> s) as usize)
    }

    /// What the L2 fill rests on: the L2 span computed from the
    /// cursor (`p >> LX_PAGEWORDS_SHIFT ..= p_last >> LX_PAGEWORDS_SHIFT`,
    /// :288-289) equals the closed form AND equals the sequence of tables the
    /// per-L2 PTE walk (`map_l2`, :331-344) indexes — each exactly once, in
    /// order. So "every index in the span is populated" is exactly
    /// "the walk never meets a NULL table". Both page shifts, boundary grid,
    /// single-chunk and `bytes * count` forms.
    #[test]
    fn l2_span_equals_pages_touched_by_map_walk() {
        const PG: u64 = 1 << IOMMU_PAGE_SHIFT;
        for shift in [10u32, 12] {
            let cfg = PtConfig {
                lx_pagewords_shift: shift,
                ..pi5_cfg()
            };
            let span = PG << shift; // bytes mapped by one L2 page
            let offsets = [0, PG, span - PG, span, span + PG, 5 * span - 2 * PG];
            let sizes = [PG, 2 * PG, span - PG, span, span + PG, 3 * span + 5 * PG];
            for &off in &offsets {
                for &size in &sizes {
                    for (bytes, count) in [(size, 1), (PG, size / PG)] {
                        let iova = cfg.aperture_base + off;
                        let req = MapRequest {
                            iova,
                            pa: 0x10_0000,
                            bytes,
                            count,
                            writeable: true,
                        };
                        let mut cur = map_begin(&cfg, req).unwrap();
                        let want = needed_l2_indices(&cfg, iova, size);
                        let fill = L2Fill::new(&cfg, &cur);
                        assert_eq!(fill.spare_pfn, None);
                        let shim_span = fill.lxp as usize..=fill.lxp_last as usize;
                        assert_eq!(shim_span, want, "shift {shift} off {off:#x} size {size:#x}");
                        // K <= ceil(size / span) + 1: at most one extra page
                        // for a range that straddles an L2 boundary.
                        let k = want.end() - want.start() + 1;
                        assert!(k as u64 <= size.div_ceil(span) + 1);

                        let mut walked = Vec::new();
                        while !cur.is_done() {
                            walked.push(cur.lxp(&cfg));
                            let mut tbl = vec![0u32; cfg.l2_words()];
                            map_l2(&cfg, &mut cur, &mut tbl).unwrap();
                        }
                        assert_eq!(walked, want.collect::<Vec<_>>());
                    }
                }
            }
        }
    }

    #[test]
    fn map_l2_rejects_wrong_table_size() {
        let cfg = pi5_cfg();
        let req = MapRequest {
            iova: cfg.aperture_base,
            pa: 0x1000,
            bytes: 0x1000,
            count: 1,
            writeable: false,
        };
        let mut cur = map_begin(&cfg, req).unwrap();
        let mut small = vec![0u32; 1024];
        assert_eq!(
            map_l2(&cfg, &mut cur, &mut small),
            Err(PtError::L2TableSizeMismatch {
                lxp: 0,
                len: 1024,
                expected: L2_WORDS
            })
        );
        assert!(small.iter().all(|&v| v == 0));
    }

    #[test]
    fn unmap_cursor_skips_missing_l2() {
        let cfg = pi5_cfg();
        let mut cur = unmap_begin(&cfg, cfg.aperture_base + (16 << 20) - 0x1000, 0x2000).unwrap();
        assert_eq!(unmap_l2(&cfg, &mut cur, None).unwrap(), 0);
        assert_eq!(cur.lxp(&cfg), 1, "skip lands on the next L2 boundary");
        let mut t1 = vec![0u32; L2_WORDS];
        t1[0] = pte::VALID;
        assert_eq!(unmap_l2(&cfg, &mut cur, Some(&mut t1)).unwrap(), 1);
        assert!(cur.is_done());
    }

    #[test]
    fn lx_pagewords_shift_from_page_shift() {
        assert_eq!(lx_pagewords_shift(12), Ok(10));
        assert_eq!(lx_pagewords_shift(14), Ok(12));
        assert_eq!(lx_pagewords_shift(16), Ok(14));
        assert_eq!(
            lx_pagewords_shift(11),
            Err(PtError::PageShiftTooSmall { page_shift: 11 })
        );
    }

    // ── e) map single 4K page ────────────────────────────────────────────────

    #[test]
    fn map_single_4k_page() {
        let (_top, mut l2s) = make_tables(1);
        l2s[0] = Some(vec![0u32; L2_WORDS]);
        let cfg = pi5_cfg();
        let req = MapRequest {
            iova: 40u64 << 30,
            pa: 0x4_5000,
            bytes: 0x1000,
            count: 1,
            writeable: true,
        };
        let mut view = view_mut(&mut l2s);
        let result = map(&mut view, &cfg, req).unwrap();
        assert_eq!(
            result,
            MapResult {
                bytes: 0x1000,
                nmapped_delta: 1
            }
        );
        // PFN = 0x4_5000 >> 12 = 0x45; size=4K (align=0x4_5000|0x40_0000_0000|0x1000 — low bits)
        // SIZE_4K=0, WRITEABLE=bit29, VALID=bit28
        let expected_pte =
            pte::VALID | pte::WRITEABLE | (pte::SIZE_4K << pte::PAGESIZE_SHIFT) | 0x45;
        assert_eq!(view[0].as_ref().unwrap()[0], expected_pte);
        // All other L2 entries should be zero.
        for i in 1..L2_WORDS {
            assert_eq!(view[0].as_ref().unwrap()[i], 0);
        }
    }

    // ── f) map 16-page (64K) bigpage-aligned ─────────────────────────────────

    #[test]
    fn map_16_pages_bigpage() {
        let (_top, mut l2s) = make_tables(1);
        l2s[0] = Some(vec![0u32; L2_WORDS]);
        let cfg = pi5_cfg();
        // 64 KiB: the alignment word needs bits 12..15 clear (bigpage mask
        // 0xf000) and a bit of 16..19 set (so not superpage, mask 0xff000).
        // pa = bytes = 0x1_0000 gives exactly bit 16.
        let iova_base = 40u64 << 30;
        let pa: u64 = 0x1_0000;
        let bytes: u64 = 0x1_0000;
        let req = MapRequest {
            iova: iova_base,
            pa,
            bytes,
            count: 1,
            writeable: false,
        };
        let mut view = view_mut(&mut l2s);
        let result = map(&mut view, &cfg, req).unwrap();
        assert_eq!(
            result,
            MapResult {
                bytes: 0x1_0000,
                nmapped_delta: 16
            }
        );
        // Base entry: VALID | SIZE_64K<<30 | PFN(0x1_0000>>12=0x10)
        let base_pfn = (pa >> 12) as u32;
        let size_bits = pte::SIZE_64K << pte::PAGESIZE_SHIFT;
        let tbl = view[0].as_ref().unwrap();
        for i in 0..16usize {
            let expected = pte::VALID | size_bits | (base_pfn + i as u32);
            assert_eq!(tbl[i], expected, "entry {i} mismatch");
        }
    }

    // ── g) map rejects iova outside aperture ─────────────────────────────────

    #[test]
    fn map_rejects_outside_aperture() {
        let (_top, mut l2s) = make_tables(1);
        l2s[0] = Some(vec![0u32; L2_WORDS]);
        let cfg = pi5_cfg();
        let req = MapRequest {
            iova: 30u64 << 30,
            pa: 0x1000,
            bytes: 0x1000,
            count: 1,
            writeable: false,
        };
        let mut view = view_mut(&mut l2s);
        let err = map(&mut view, &cfg, req).unwrap_err();
        assert!(matches!(err, PtError::OutsideAperture { .. }));
    }

    // ── h) map rejects missing L2 ────────────────────────────────────────────

    #[test]
    fn map_rejects_missing_l2() {
        let (_top, mut l2s) = make_tables(2);
        // leave l2s[0] = None
        let cfg = pi5_cfg();
        let req = MapRequest {
            iova: 40u64 << 30,
            pa: 0x1000,
            bytes: 0x1000,
            count: 1,
            writeable: false,
        };
        let mut view = view_mut(&mut l2s);
        let err = map(&mut view, &cfg, req).unwrap_err();
        assert_eq!(err, PtError::MissingL2Table { lxp: 0 });
    }

    // ── i) unmap zeros entries ───────────────────────────────────────────────

    #[test]
    fn unmap_zeros_entries() {
        let (_top, mut l2s) = make_tables(1);
        l2s[0] = Some(vec![0u32; L2_WORDS]);
        let cfg = pi5_cfg();
        let iova_base = 40u64 << 30;
        // Map 16 pages first.
        {
            let mut view = view_mut(&mut l2s);
            let req = MapRequest {
                iova: iova_base,
                pa: 0x2_0000,
                bytes: 0x1_0000,
                count: 1,
                writeable: false,
            };
            let r = map(&mut view, &cfg, req).unwrap();
            assert_eq!(r.nmapped_delta, 16);
        }
        // Unmap the same range.
        {
            let mut view = view_mut(&mut l2s);
            let r = unmap(&mut view, &cfg, iova_base, 0x1_0000).unwrap();
            assert_eq!(
                r,
                MapResult {
                    bytes: 0x1_0000,
                    nmapped_delta: -16
                }
            );
        }
        // All entries should be zero now.
        let tbl = l2s[0].as_ref().unwrap();
        for (i, &e) in tbl[..L2_WORDS].iter().enumerate() {
            assert_eq!(e, 0, "entry {i} not zero after unmap");
        }
    }

    // ── j) unmap skips missing L2 silently ───────────────────────────────────

    #[test]
    fn unmap_skips_missing_l2() {
        let (_top, mut l2s) = make_tables(1);
        // l2s[0] = None
        let cfg = pi5_cfg();
        let mut view = view_mut(&mut l2s);
        let r = unmap(&mut view, &cfg, 40u64 << 30, 0x1000).unwrap();
        assert_eq!(
            r,
            MapResult {
                bytes: 0x1000,
                nmapped_delta: 0
            }
        );
    }

    // ── k) iova_to_phys round-trip ───────────────────────────────────────────

    #[test]
    fn iova_to_phys_roundtrip() {
        let (_top, mut l2s) = make_tables(1);
        l2s[0] = Some(vec![0u32; L2_WORDS]);
        let cfg = pi5_cfg();
        let iova: u64 = 40u64 << 30;
        let pa: u64 = 0x5_6000;
        {
            let mut view = view_mut(&mut l2s);
            let req = MapRequest {
                iova,
                pa,
                bytes: 0x1000,
                count: 1,
                writeable: false,
            };
            map(&mut view, &cfg, req).unwrap();
        }
        // Build immutable view for iova_to_phys.
        let view: Vec<Option<&mut [u32]>> = l2s
            .iter_mut()
            .map(|o| o.as_mut().map(|v| v.as_mut_slice()))
            .collect();
        // Mapped iova → should recover pa.
        let got = iova_to_phys(&view, &cfg, iova);
        assert_eq!(got, Some(pa));
        // Unmapped iova inside aperture → None.
        let got2 = iova_to_phys(&view, &cfg, iova + 0x1000);
        assert_eq!(got2, None);
        // iova outside aperture → None.
        let got3 = iova_to_phys(&view, &cfg, 30u64 << 30);
        assert_eq!(got3, None);
    }

    // ── L2Fill, the fill automaton ──────────────────────────────────────────

    /// Top-table words per L2 page on the 16 KiB kernel (`top_entries_per_l2`).
    const TOP_PER_L2: usize = 4;

    fn nz(pfn: u32) -> NonZeroU32 {
        NonZeroU32::new(pfn).unwrap()
    }

    /// One mapper: every missing index is allocated and installed in scan
    /// order, populated ones are skipped, nothing is held at `Walk`.
    #[test]
    fn l2fill_single_mapper_installs_each_missing_index() {
        let cfg = pi5_cfg();
        let mut top = vec![0u32; L2_WORDS];
        let mut tables = [true, false, true, false];
        let mut fill = L2Fill {
            lxp: 0,
            lxp_last: 3,
            spare_pfn: None,
        };
        for (want, pfn) in [(1u32, 0x100u32), (3, 0x200)] {
            assert_eq!(fill.next(4, |i| tables[i]), Ok(L2Step::Alloc));
            fill.allocated(pfn).unwrap();
            assert_eq!(
                fill.next(4, |i| tables[i]),
                Ok(L2Step::Install {
                    lxp: want,
                    pfn: nz(pfn)
                })
            );
            fill.link(&mut top, &cfg).unwrap();
            tables[want as usize] = true;
            let first = want as usize * TOP_PER_L2;
            assert_eq!(top[first], pte::VALID | pfn);
        }
        assert_eq!(fill.next(4, |i| tables[i]), Ok(L2Step::Walk));
        assert_eq!(fill.spare_pfn, None);
        assert_eq!(top.iter().filter(|&&v| v != 0).count(), 2 * TOP_PER_L2);
    }

    /// The race branch, loser frees: A and B both miss index 1 and allocate
    /// outside the lock; B relocks first and installs; A's rescan finds the
    /// index populated, its page was never linked and is surplus at `Walk`.
    #[test]
    fn l2fill_race_loser_frees_surplus() {
        let cfg = pi5_cfg();
        let mut top = vec![0u32; L2_WORDS];
        let mut tables = [true, false];
        let mut a = L2Fill {
            lxp: 1,
            lxp_last: 1,
            spare_pfn: None,
        };
        let mut b = a;
        assert_eq!(a.next(2, |i| tables[i]), Ok(L2Step::Alloc));
        assert_eq!(b.next(2, |i| tables[i]), Ok(L2Step::Alloc));
        b.allocated(0x200).unwrap();
        assert_eq!(
            b.next(2, |i| tables[i]),
            Ok(L2Step::Install {
                lxp: 1,
                pfn: nz(0x200)
            })
        );
        b.link(&mut top, &cfg).unwrap();
        tables[1] = true;
        assert_eq!(b.next(2, |i| tables[i]), Ok(L2Step::Walk));
        a.allocated(0x100).unwrap();
        assert_eq!(a.next(2, |i| tables[i]), Ok(L2Step::Walk));
        assert_eq!(a.spare_pfn, Some(nz(0x100)), "surplus: the caller frees it");
        assert_eq!(top[TOP_PER_L2], pte::VALID | 0x200);
        assert!(
            !top.contains(&(pte::VALID | 0x100)),
            "the surplus page was never linked"
        );
    }

    /// The race branch, loser keeps: A (span 1..=2) loses index 1 to B and
    /// installs the same page at the next missing index, 2.
    #[test]
    fn l2fill_race_loser_keeps_spare_for_next_index() {
        let cfg = pi5_cfg();
        let mut top = vec![0u32; L2_WORDS];
        let mut tables = [true, false, false];
        let mut a = L2Fill {
            lxp: 1,
            lxp_last: 2,
            spare_pfn: None,
        };
        let mut b = L2Fill {
            lxp: 1,
            lxp_last: 1,
            spare_pfn: None,
        };
        assert_eq!(a.next(3, |i| tables[i]), Ok(L2Step::Alloc));
        assert_eq!(b.next(3, |i| tables[i]), Ok(L2Step::Alloc));
        b.allocated(0x200).unwrap();
        assert_eq!(
            b.next(3, |i| tables[i]),
            Ok(L2Step::Install {
                lxp: 1,
                pfn: nz(0x200)
            })
        );
        b.link(&mut top, &cfg).unwrap();
        tables[1] = true;
        a.allocated(0x100).unwrap();
        assert_eq!(
            a.next(3, |i| tables[i]),
            Ok(L2Step::Install {
                lxp: 2,
                pfn: nz(0x100)
            })
        );
        a.link(&mut top, &cfg).unwrap();
        tables[2] = true;
        assert_eq!(a.next(3, |i| tables[i]), Ok(L2Step::Walk));
        assert_eq!(a.spare_pfn, None);
        assert_eq!(top[2 * TOP_PER_L2], pte::VALID | 0x100);
    }

    /// :294-295 + :311-315: a failed allocation is `MissingL2Table` (the caller
    /// returns -ENOMEM); indices installed before it stay, nothing is held.
    #[test]
    fn l2fill_alloc_failure_is_missing_table() {
        let mut fill = L2Fill {
            lxp: 2,
            lxp_last: 3,
            spare_pfn: None,
        };
        assert_eq!(fill.next(4, |i| i < 2), Ok(L2Step::Alloc));
        assert_eq!(fill.allocated(0), Err(PtError::MissingL2Table { lxp: 2 }));
        assert_eq!(fill.spare_pfn, None);
    }

    /// A link that fails writes nothing and leaves the page held (the caller
    /// frees it); linking with nothing held is refused, not a VALID|0 entry.
    #[test]
    fn l2fill_link_failure_keeps_page_held() {
        let cfg = pi5_cfg();
        let mut top = vec![0u32; L2_WORDS];
        let mut fill = L2Fill {
            lxp: 0,
            lxp_last: 0,
            spare_pfn: None,
        };
        assert_eq!(
            fill.link(&mut top, &cfg),
            Err(PtError::MissingL2Table { lxp: 0 })
        );
        // The last of the four PFNs would carry into VALID.
        let pfn = pte::PFN_MASK - 1;
        fill.allocated(pfn).unwrap();
        assert_eq!(fill.link(&mut top, &cfg), Err(PtError::PfnOverflow { pfn }));
        assert_eq!(fill.spare_pfn, Some(nz(pfn)));
        assert!(top.iter().all(|&v| v == 0));
    }

    #[test]
    fn l2fill_rejects_span_past_tables() {
        let mut fill = L2Fill {
            lxp: 2,
            lxp_last: 4,
            spare_pfn: None,
        };
        let mut asked = false;
        assert_eq!(
            fill.next(4, |_| {
                asked = true;
                true
            }),
            Err(PtError::L2IndexOutOfRange { lxp: 4, len: 4 })
        );
        assert!(!asked, "no index is read before the span is checked");
    }

    /// `u32::MAX` as the last index ends the scan instead of overflowing
    /// (with `-Coverflow-checks=y` that would panic).
    #[test]
    fn l2fill_last_index_u32_max_does_not_overflow() {
        let mut fill = L2Fill {
            lxp: u32::MAX - 1,
            lxp_last: u32::MAX,
            spare_pfn: None,
        };
        assert_eq!(fill.next(usize::MAX, |_| true), Ok(L2Step::Walk));
        assert_eq!(fill.lxp, u32::MAX);
        assert_eq!(fill.next(usize::MAX, |_| true), Ok(L2Step::Walk));
    }

    // ── What the caller reports when a PTE walk fails ────────────────────────
    // A map reports `*mapped = (cur.p - p0) << IOMMU_PAGE_SHIFT` and an unmap
    // returns the same quantity. Exact iff the cursor moves
    // past exactly the PTEs a step changed, the failing step included.

    /// Map: the walk fails on the second L2 page (wrong table size). The
    /// cursor stops at the boundary; the PTEs before it are the reported
    /// progress, and the core's rollback over that many bytes
    /// (`iommu_unmap(domain, iova, mapped)`) clears exactly them.
    #[test]
    fn map_walk_error_progress_is_the_written_ptes() {
        let cfg = pi5_cfg();
        let iova = cfg.aperture_base + (16 << 20) - 3 * 0x1000;
        let req = MapRequest {
            iova,
            pa: 0x10_0000,
            bytes: 0x1000,
            count: 8,
            writeable: true,
        };
        let mut cur = map_begin(&cfg, req).unwrap();
        let p0 = cur.p;
        let mut t0 = vec![0u32; L2_WORDS];
        let mut bad = vec![0u32; L2_WORDS / 2];
        let newly = map_l2(&cfg, &mut cur, &mut t0).unwrap();
        assert!(map_l2(&cfg, &mut cur, &mut bad).is_err());
        let done = cur.p - p0;
        assert_eq!(done, 3);
        assert_eq!(done, newly);
        assert_eq!(t0.iter().filter(|&&v| v != 0).count() as u32, done);
        assert!(bad.iter().all(|&v| v == 0));

        let mapped = u64::from(done) << IOMMU_PAGE_SHIFT;
        let mut back = unmap_begin(&cfg, iova, mapped).unwrap();
        assert_eq!(unmap_l2(&cfg, &mut back, Some(&mut t0)).unwrap(), done);
        assert!(back.is_done());
        assert!(t0.iter().all(|&v| v == 0));
    }

    /// A failure in the middle of an L2 page (not reachable through `map_l2`,
    /// whose only error precedes the first write) still leaves the cursor on
    /// the first PTE not written.
    #[test]
    fn map_step_midpage_error_progress_is_the_written_ptes() {
        let cfg = pi5_cfg();
        let req = MapRequest {
            iova: cfg.aperture_base,
            pa: 0x10_0000,
            bytes: 0x1000,
            count: 6,
            writeable: false,
        };
        let mut cur = map_begin(&cfg, req).unwrap();
        let p0 = cur.p;
        let mut written = 0u32;
        let res = map_step(&cfg, &mut cur, |slot, _| {
            if slot == 2 {
                return Err(PtError::MissingL2Table { lxp: 0 });
            }
            written += 1;
            Ok(true)
        });
        assert!(res.is_err());
        assert_eq!(cur.p - p0, written);
        assert_eq!(written, 2);
    }

    /// Unmap: the walk fails on the second L2 page. Progress = the PTEs
    /// cleared before it; the failing table keeps every entry. With the
    /// failure on the first page the progress is 0.
    #[test]
    fn unmap_walk_error_progress_is_the_cleared_ptes() {
        let cfg = pi5_cfg();
        let iova = cfg.aperture_base + (16 << 20) - 2 * 0x1000;
        let span = (16u64 << 20) + 4 * 0x1000;
        let mut cur = unmap_begin(&cfg, iova, span).unwrap();
        let p0 = cur.p;
        let mut t0 = vec![pte::VALID; L2_WORDS];
        let mut bad = vec![pte::VALID; 8];
        let cleared = unmap_l2(&cfg, &mut cur, Some(&mut t0)).unwrap();
        assert!(unmap_l2(&cfg, &mut cur, Some(&mut bad)).is_err());
        assert_eq!(cur.p - p0, 2);
        assert_eq!(cleared, 2);
        assert!(bad.iter().all(|&v| v == pte::VALID));

        let mut cur = unmap_begin(&cfg, iova, span).unwrap();
        let p0 = cur.p;
        assert!(unmap_l2(&cfg, &mut cur, Some(&mut bad)).is_err());
        assert_eq!(cur.p - p0, 0);
    }
}
