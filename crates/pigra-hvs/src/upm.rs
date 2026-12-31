// SPDX-License-Identifier: GPL-2.0-only
//! UPM (Unified Pixel Memory) pool geometry and prefetch policy.
//!
//! The allocator is [`super::range_alloc::RangeCore`]; its UPM instance is `UPM_ALLOC` in
//! `kernel/drm/plane_alloc.rs`, where plane states own refcounted handles as in upstream's
//! `vc6_plane_allocate_upm` (`vc4_plane.c:1183-1259`). This module holds the numbers both sides
//! share and the compile-time budget.
//!
//! What upstream does:
//!   * One global pool: `drm_mm_init(&hvs->upm_mm, 0, 1024 * HVS_UBM_WORD_SIZE)`
//!     (`vc4_hvs.c:2267`), without per-channel budgets.
//!   * Handles: `ida_alloc_range(1, VC4_NUM_UPM_HANDLES=32)` (`vc4_drv.h:328`). Index 0 is
//!     reserved, so a zero PTR0.UPM_HANDLE field never matches a live handle.
//!   * PTR0 encoding: `UPM_HANDLE = handle - 1` (`vc4_plane.c:1253-1254`).
//!   * Placement: `drm_mm` `DRM_MM_INSERT_BEST` (`drm_mm.h:79`): the smallest hole that fits, the
//!     newest on ties, from the bottom of the hole. This is best fit, not first fit.

// ---------------------------------------------------------------------------
// Public constants: pool geometry and prefetch depth.
// ---------------------------------------------------------------------------

/// Total UPM pool size in HVS UBM words (`HVS_UBM_WORD_SIZE = 256 B`).
/// Matches upstream `drm_mm_init(&hvs->upm_mm, 0, 1024 * HVS_UBM_WORD_SIZE)`
/// (`vc4_hvs.c:2267`).
pub const UPM_POOL_WORDS: u32 = 1024;

/// Maximum concurrently-live UPM handles. Matches
/// `ida_alloc_range(1, VC4_NUM_UPM_HANDLES=32)` (`vc4_drv.h:328`). Handle 0
/// is reserved: a zero-valued plane-state handle means "no allocation".
pub const MAX_UPM_HANDLES: u16 = 32;

/// UPM prefetch depth, as the raw `SCALER6_PTR0_UPM_BUFF_SIZE` field value: the fetcher reads
/// `2 << UPM_BUFF_LINES_LOG2` lines ahead (0 = 2, 1 = 4, 2 = 8, 3 = 16 lines;
/// vc4_regs.h:1484–1487).
///
/// Upstream's `vc6_plane_allocate_upm`, run from the plane's atomic_check (vc4_plane.c:2485), sets
/// `upm_buffer_lines = SCALER6_PTR0_UPM_BUFF_SIZE_2_LINES` (vc4_plane.c:1195), sizes every memory
/// plane with `vc6_upm_size` =
/// `ALIGN(fetch_region_size * (2 << upm_buffer_lines), HVS_UBM_WORD_SIZE)` (vc4_plane.c:973–978)
/// and ORs the same field into that plane's PTR0 word beside UPM_BASE and UPM_HANDLE
/// (vc4_plane.c:1250–1256). This driver does the same: `kernel/drm/plane_alloc.rs` sizes each
/// request with [`super::scaling::upm_size`] at this depth and takes it from `UPM_ALLOC`, and the
/// dlist writer puts this value in PTR0, so the allocation and the field always agree. The handles
/// belong to the plane state: kept while the size is unchanged (vc4_plane.c:1208–1213), refcounted
/// across duplicate and destroy (vc4_plane.c:361–364, :434–444), released when the plane stops
/// being enabled (`vc6_plane_free_upm`, vc4_plane.c:1262–1283, called at :2463).
///
/// Only this field changes how far ahead the HVS prefetches. A larger allocation gains nothing,
/// because the fetcher still reads exactly `2 << field` lines.
///
/// Upstream hardcodes 2 lines (vc4_plane.c:1195). A depth of 4 lines was tried on a BCM2712 against
/// HVS underruns and did not change their rate. A deeper setting also costs pool space: the
/// assertion on [`UPM_DESIGN_POINT_WORDS`] fails when it no longer fits `UPM_POOL_WORDS`.
pub const UPM_BUFF_LINES_LOG2: u32 = 0;

/// Lines the fetcher prefetches at [`UPM_BUFF_LINES_LOG2`]; the hardware field holds the log2 form.
pub const UPM_BUFF_LINES: u32 = 2 << UPM_BUFF_LINES_LOG2;

/// The largest configuration this driver commits to support, as byte strides per memory plane.
/// [`UPM_DESIGN_POINT_WORDS`] turns "it fits the pool" into a compile-time check.
///
/// Two outputs:
/// * 2 primary planes of 4K XR24: `3840 * 4`
/// * 1 overlay of 4K P030 SAND128, luma and chroma: `ALIGN(3840, 96) * 4 / 3` (vc4_plane.c:964)
/// * 2 AR24 cursors of 64x64, one per CRTC (vc4_plane.c:2980-2994): `64 * 4`
///
/// 121 + 121 + 41 + 41 + 3 + 3 = 330 of the 1024-word pool. Each further 4K XR24 overlay costs 121
/// words, so 5 more fit; the test `upm_design_point_allocates_in_commit_order_under_best` in
/// scaling.rs checks this with the real allocator.
const UPM_DESIGN_POINT_STRIDES: [usize; 6] = [3840 * 4, 3840 * 4, 5120, 5120, 64 * 4, 64 * 4];

/// Total UPM words the design point needs at the current prefetch depth. The assertion below turns
/// an over-subscribed pool into a build error; at run time it would refuse commits.
pub const UPM_DESIGN_POINT_WORDS: u32 = {
    let mut total = 0u32;
    let mut i = 0;
    while i < UPM_DESIGN_POINT_STRIDES.len() {
        total +=
            super::scaling::upm_words_for_stride(UPM_DESIGN_POINT_STRIDES[i], UPM_BUFF_LINES_LOG2);
        i += 1;
    }
    total
};

const _: () = {
    assert!(
        UPM_DESIGN_POINT_WORDS <= UPM_POOL_WORDS,
        "UPM prefetch depth too deep: the worst-case supported display \
         configuration no longer fits the UPM pool. Lower UPM_BUFF_LINES_LOG2 \
         or narrow UPM_DESIGN_POINT_STRIDES.",
    );
};
