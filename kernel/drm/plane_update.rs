// SPDX-License-Identifier: GPL-2.0

//! The dlist composition path: what a CRTC flush, a plane check and an async update
//! of `modeset_shim.c` call.
//!
//! * `pigra_drm_flush_planes`, called by `.atomic_flush` on every commit, composes the
//!   CRTC's planes in `normalized_zpos` order into the dlist range its CRTC state
//!   allocated at check time, through the mirror's `atomic_flush` (mirrors
//!   `vc4_hvs_atomic_flush`). It allocates nothing: UPM, LBM and dlist ranges come
//!   from `plane_alloc.rs` at atomic_check.
//! * `pigra_drm_async_check` / `pigra_drm_async_update` and `pigra_drm_async_flip_*`
//!   are the cursor and page-flip fast paths, keyed by the plane's DRM index.
//!
//! The HVS MMIO is reached through the module static `HVS_BANK_BASE`, published by
//! probe and nulled by `PinnedDrop` before the bank is unmapped; every entry point
//! checks it.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::mirror::pigra_hvs::{
    BlendMode, ColorEncoding, ColorRange, DlistError, PlaneHwInputs, PlaneModifier,
    RefusalLevel, Rotation, Stepping, async_set_fb_live, compute_plane_dlist, page_flip_to,
    ptr_paddr,
};
use crate::pigra_asm::MmioBank;
use crate::plane_alloc::PigraHwHandles;

// ---------------------------------------------------------------------------
// The stepping index, stored by probe and cleared on drop. u32::MAX = unset (never a
// valid stepping index).
// ---------------------------------------------------------------------------
pub(crate) static HVS_STEPPING_RAW: AtomicU32 = AtomicU32::new(u32::MAX);

/// Counters of the rate-limited flush diagnostic line. `FRESH`: a plane check's UPM
/// `keep_or_replace` took a new allocation; `REUSE`: it kept the duplicated handle
/// (`plane_alloc.rs`; steady playback is all `REUSE`); `GATE_DEFER`: flip-done
/// deliveries the LACT gate pushed to a later vblank.
pub(crate) static UPM_DIAG_FRESH: AtomicU32 = AtomicU32::new(0);
pub(crate) static UPM_DIAG_REUSE: AtomicU32 = AtomicU32::new(0);
pub(crate) static GATE_DIAG_DEFER: AtomicU32 = AtomicU32::new(0);

/// Diagnostic, not in vc4: histogram of the composed plane count `n`, indexed by `n`
/// (`0..=PIGRA_MAX_PLANES_PER_CRTC`; `n` is checked against that bound before). It
/// counts every commit, where the diagnostic line shows only a sample of them
/// (`FLUSH_DIAG_COUNT` below), so a single frame composed with fewer planes than
/// expected is visible.
static PLANE_COUNT_HIST: [AtomicU64; PIGRA_MAX_PLANES_PER_CRTC + 1] =
    [const { AtomicU64::new(0) }; PIGRA_MAX_PLANES_PER_CRTC + 1];

/// Diagnostic, not in vc4: the largest plane count seen on each channel, the baseline
/// of the low-plane-count event ring below. The steady count depends on the workload
/// (2 with a player that drives KMS directly, 3 behind a compositor), so it is tracked
/// instead of fixed.
static PLANE_COUNT_MAX_SEEN: [AtomicU32; NUM_CHANNELS] =
    [const { AtomicU32::new(0) }; NUM_CHANNELS];

/// Slots of the diagnostic event rings `PLANE_COUNT_EVENT_*` and
/// `DLIST_STALE_LATCH_EVENT_*` below: only the most recent events are kept.
const PLANE_COUNT_EVENT_RING: usize = 8;

/// Diagnostic, not in vc4: one record per commit composed with fewer planes than
/// `PLANE_COUNT_MAX_SEEN[ch]`. Parallel arrays indexed by ring slot. `PLANE` and
/// `FOURCC` name each plane still present on that commit: `plane` is
/// `PigraPlaneDesc::plane_idx`, the DRM plane index, which is stable across commits
/// (the position in `descs[]` is not); `fourcc` tells video (NV12, P030) from UI
/// (XR24, AR24). Entries at index >= the event's `n` are `u32::MAX`.
static PLANE_COUNT_EVENT_COMMIT: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];
static PLANE_COUNT_EVENT_CHANNEL: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];
static PLANE_COUNT_EVENT_N: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];
static PLANE_COUNT_EVENT_PLANE: [[AtomicU32; PIGRA_MAX_PLANES_PER_CRTC]; PLANE_COUNT_EVENT_RING] =
    [const { [const { AtomicU32::new(u32::MAX) }; PIGRA_MAX_PLANES_PER_CRTC] };
        PLANE_COUNT_EVENT_RING];
static PLANE_COUNT_EVENT_FOURCC: [[AtomicU32; PIGRA_MAX_PLANES_PER_CRTC]; PLANE_COUNT_EVENT_RING] =
    [const { [const { AtomicU32::new(u32::MAX) }; PIGRA_MAX_PLANES_PER_CRTC] };
        PLANE_COUNT_EVENT_RING];
/// Ring write cursor (the next event takes the slot `HEAD % PLANE_COUNT_EVENT_RING`,
/// read before the `fetch_add` at the write site) and the number of events ever
/// recorded. `TOTAL` lets the diagnostic skip printing on a clean run and, once it
/// exceeds the ring capacity, locates the oldest live entry.
static PLANE_COUNT_EVENT_HEAD: AtomicU32 = AtomicU32::new(0);
static PLANE_COUNT_EVENT_TOTAL: AtomicU32 = AtomicU32::new(0);
/// `PLANE_COUNT_EVENT_TOTAL` as the periodic diagnostic last printed it: the next one
/// prints only the events after it.
static PLANE_COUNT_EVENT_PRINTED: AtomicU32 = AtomicU32::new(0);

/// Diagnostic, not in vc4: commits where LPTRS, read right after the flush installed
/// `pack_lptrs(swap_dlist_off)`, differs from the value just written. LPTRS
/// (`pigra_regs::hvs::dispx_lptrs`) is a plain read/write register, unlike the `LACT`
/// field of `SCALER6_DISPX_DL`, which the HVS updates only at end of frame, and
/// commits on one CRTC are serialised by DRM, so the two must agree.
static LPTRS_MISMATCH_COUNT: AtomicU64 = AtomicU64::new(0);
/// The last mismatching LPTRS pair, not packed into one word: a readback that is no
/// `pack_lptrs` output at all needs its high half shown. The pair is only printed, so
/// the two stores need not be atomic together.
static LPTRS_LAST_MISMATCH_EXPECTED: AtomicU32 = AtomicU32::new(0);
static LPTRS_LAST_MISMATCH_ACTUAL: AtomicU32 = AtomicU32::new(0);

/// Per-channel dlist head offset (in dwords) the driver last committed to LPTRS at
/// `atomic_flush`. Mirrors `vc4_crtc->current_dlist` (vc4_hvs.c:1743). The flip-done
/// gate (`pigra_drm_should_deliver_flip_done`) compares it with the HVS's
/// `SCALER6_DISPX_DL.LACT` on every vblank to decide whether the pending flip event
/// may leave now or waits for a later vblank (vc4_crtc.c:867-868).
///
/// u32::MAX = no commit since insmod: the gate always defers. Commits on one CRTC are
/// serialised by DRM, so `pigra_drm_flush_planes` is the single writer per channel;
/// the reader runs in hard IRQ. Acquire/Release is sufficient.
pub(crate) static COMMITTED_DLIST_DWORDS: [AtomicU32; NUM_CHANNELS] =
    [AtomicU32::new(u32::MAX), AtomicU32::new(u32::MAX)];

/// Diagnostic, not in vc4: per-channel dlist head offset (in dwords) the previous
/// successful `pigra_drm_flush_planes` installed, which `SCALER6_DISPX_DL.LACT` should
/// have reached by the next commit (`DLIST_STALE_LATCH_COUNT` below). u32::MAX = no
/// commit on this channel since insmod, and the check is skipped. `Relaxed` is
/// sufficient: only `pigra_drm_flush_planes` reads and writes it, and commits on one
/// CRTC are serialised.
static LAST_INSTALLED_DLIST_OFF: [AtomicU32; NUM_CHANNELS] =
    [const { AtomicU32::new(u32::MAX) }; NUM_CHANNELS];

/// Diagnostic, not in vc4: commits where `SCALER6_DISPX_DL.LACT`
/// (`pigra_regs::hvs::dispx_dl`, vc4_regs.h:643), the dlist head the HVS latched from
/// LPTRS at end of frame, was not `LAST_INSTALLED_DLIST_OFF[ch]`, the offset the
/// previous commit on the channel installed. LACT is latched once per frame, so a
/// mismatch means that the previous LPTRS write missed the latch and the HVS composed
/// a stale dlist for at least one frame.
///
/// One mismatch is no proof of a defect: two commits inside one frame period leave
/// LACT at the older offset legitimately. The signal is a steady rate over a long run.
static DLIST_STALE_LATCH_COUNT: AtomicU64 = AtomicU64::new(0);
/// Ring write cursor + running total for `DLIST_STALE_LATCH_EVENT_*` below.
/// Same split as `PLANE_COUNT_EVENT_HEAD` / `_TOTAL` above.
static DLIST_STALE_LATCH_EVENT_HEAD: AtomicU32 = AtomicU32::new(0);
static DLIST_STALE_LATCH_EVENT_TOTAL: AtomicU32 = AtomicU32::new(0);
/// `DLIST_STALE_LATCH_EVENT_TOTAL` as the periodic diagnostic last printed it, as
/// `PLANE_COUNT_EVENT_PRINTED`.
static DLIST_STALE_LATCH_EVENT_PRINTED: AtomicU32 = AtomicU32::new(0);
/// The records of `DLIST_STALE_LATCH_COUNT`, in a ring of `PLANE_COUNT_EVENT_RING`
/// slots.
static DLIST_STALE_LATCH_EVENT_COMMIT: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];
static DLIST_STALE_LATCH_EVENT_CHANNEL: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];
static DLIST_STALE_LATCH_EVENT_EXPECTED: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];
static DLIST_STALE_LATCH_EVENT_ACTUAL: [AtomicU32; PLANE_COUNT_EVENT_RING] =
    [const { AtomicU32::new(0) }; PLANE_COUNT_EVENT_RING];

/// The event sequence numbers `first..end` a periodic diagnostic prints from a ring of
/// `PLANE_COUNT_EVENT_RING` slots: those recorded since `printed`, the `total` the last
/// one printed up to, and still in the ring (event `seq` sits in slot
/// `seq % PLANE_COUNT_EVENT_RING`, its `HEAD` value at the write site). `fetch_max`
/// claims the range, so the diagnostics of two channels never print one event twice;
/// an empty range prints nothing.
fn unprinted_events(total: &AtomicU32, printed: &AtomicU32) -> (u32, u32) {
    let end = total.load(Ordering::Relaxed);
    let prev = printed.fetch_max(end, Ordering::Relaxed);
    if prev >= end {
        return (end, end);
    }
    // A ring capacity of a handful of slots: the cast cannot truncate.
    let oldest_live = end.saturating_sub(PLANE_COUNT_EVENT_RING as u32);
    (prev.max(oldest_live), end)
}

// ---------------------------------------------------------------------------
// The HVS MMIO is reached through `mmio_adapter::RawPtrBank`, a raw base (from
// HVS_BANK_BASE) with a bounds check at run time, and not through `&IoMem<N>`:
// `KernelBank`'s `build_assert!` rejects the runtime-computed dlist-RAM offsets of
// this file. The size is `banks::HVS_IOMEM_SIZE`, that of the
// `IoMem<HVS_IOMEM_SIZE>` mapping.
// ---------------------------------------------------------------------------
use crate::mmio_adapter::RawPtrBank;

/// Build the HVS bank for a base pointer loaded from `HVS_BANK_BASE`.
#[inline]
fn hvs_bank(base: *mut u8) -> RawPtrBank {
    RawPtrBank::new(base, crate::banks::HVS_IOMEM_SIZE)
}

// ---------------------------------------------------------------------------
// Public extern "C" entry point.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// PigraPlaneDesc: the C descriptor `pigra_crtc_atomic_flush` and the plane
// .atomic_check hooks (modeset_shim.c) pass. Its layout is that of
// `struct pigra_plane_desc` in modeset_shim.h; the const-assert below and a
// BUILD_BUG_ON on the C side pin the size.
// ---------------------------------------------------------------------------

/// Byte size of `struct pigra_plane_desc` (modeset_shim.h): 128, the 8-byte
/// `struct pigra_hw_handles` and the 8-byte `words` pointer. A layout change updates
/// both files.
pub const PIGRA_PLANE_DESC_SIZEOF: usize = 144;

/// Byte size of `struct pigra_plane_words` (modeset_shim.h): two `u64`, ten `u32` and
/// `DLIST_BUF_WORDS` dlist words, no padding.
pub(crate) const PIGRA_PLANE_WORDS_SIZEOF: usize = 312;

/// One plane state's dlist words and what the flush needs besides them, built once at
/// the plane check ([`build_plane_words`]) as `vc6_plane_mode_set` builds
/// `vc4_state->dlist` (vc4_plane.c:2250-2408), copied by every flush that composes the
/// plane (`vc4_plane_write_dlist`, vc4_plane.c:2503-2522) and rewritten in place only
/// by the async paths. Lives in `struct pigra_plane_state` (modeset_shim.c); field
/// semantics: `struct pigra_plane_words` (modeset_shim.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PigraPlaneWords {
    pub hvs_px: u64,
    pub membus_bytes: u64,
    /// The build that wrote these words ([`next_words_seq`]); 0 = none.
    pub seq: u32,
    pub count: u32,
    pub pos0: u32,
    pub pos2: u32,
    pub ptr0: [u32; 3],
    pub hvs_load_shift: u32,
    /// The mirror's half of `needs_bg_fill` (`PlaneDlistState::needs_bg_fill`);
    /// the flush adds the size half from the CRTC mode.
    pub needs_bg_fill: u32,
    pub reserved: u32,
    pub dlist: [u32; DLIST_BUF_WORDS],
}
const _: () = assert!(core::mem::size_of::<PigraPlaneWords>() == PIGRA_PLANE_WORDS_SIZEOF);

/// Cap of the descriptor slice a flush passes: the planes vc4 can bind to one display
/// CRTC, i.e. its primary, the 16 shared overlays (`VC4_NUM_OVERLAY_PLANES`,
/// vc4_plane.c:2950-2963) and its cursor (vc4_plane.c:2985-2994). The same value as
/// `PIGRA_MAX_PLANES_PER_CRTC` in modeset_shim.h; it sizes the per-channel flush
/// scratch below.
pub const PIGRA_MAX_PLANES_PER_CRTC: usize = 18;

/// Number of `drm_plane` objects the driver registers: 2 primaries, 16 overlays and 2
/// cursors, so `drm_plane_index()` is below it. Keys every `LIVE_*` record below
/// (`PigraPlaneDesc::plane_idx`).
pub const PIGRA_NUM_PLANE_OBJS: usize = 20;
// `published` in the flush is a `u32` bitmask over plane indices.
const _: () = assert!(PIGRA_NUM_PLANE_OBJS <= u32::BITS as usize);

/// The C descriptor of one plane at a CRTC flush or a plane check. Field semantics
/// and the paddr convention (base = bo->dma_addr + fb->offsets[i]; the source crop is
/// applied on the Rust side): `struct pigra_plane_desc` in modeset_shim.h.
#[repr(C)]
pub struct PigraPlaneDesc {
    pub paddrs: [u64; 3],
    pub modifier: u64,
    pub pitches: [u32; 3],
    pub fourcc: u32,
    pub src_x: u32,
    pub src_y: u32,
    pub src_w: u32,
    pub src_h: u32,
    pub crtc_x: i32,
    pub crtc_y: i32,
    pub crtc_w: u32,
    pub crtc_h: u32,
    pub alpha_16: u32,
    pub pixel_blend_mode: u32,
    pub color_encoding: u32,
    pub color_range: u32,
    /// `drm_plane_index(plane)` (< `PIGRA_NUM_PLANE_OBJS`): keys the `LIVE_*`
    /// records. Not the desc's position in `descs[]`.
    pub plane_idx: u32,
    /// `plane->state->normalized_zpos` (drm_blend.c:485-494); the flush refuses a
    /// slice that is not strictly increasing in it (vc4_hvs.c:1835-1862).
    pub normalized_zpos: u32,
    /// DRM `state->rotation` bitmask (`include/uapi/drm/drm_mode.h:182-209`).
    /// `DRM_MODE_ROTATE_0 = BIT(0)`, `ROTATE_180 = BIT(2)`, `REFLECT_X = BIT(4)`,
    /// `REFLECT_Y = BIT(5)`; the property is that of vc4_plane.c:2890-2894.
    pub rotation: u32,
    /// DRM `state->scaling_filter` enum (`include/drm/drm_plane.h:264`).
    /// 0 = `DRM_SCALING_FILTER_DEFAULT`, 1 = `DRM_SCALING_FILTER_NEAREST_NEIGHBOR`; the
    /// property is that of vc4_plane.c:2905-2907.
    pub scaling_filter: u32,
    /// DRM `state->chroma_siting_h` (`include/drm/drm_plane.h:195`), 16.16 fixed-point,
    /// signed. Property defaults (0, 0x8000), as vc4_plane.c:2910.
    pub chroma_siting_h: i32,
    /// DRM `state->chroma_siting_v` (`include/drm/drm_plane.h:204`).
    pub chroma_siting_v: i32,
    /// `fb->width` in pixels, which sizes a SAND source's UPM (vc4_plane.c:960-964).
    pub fb_width: u32,
    /// `state->crtc_w`: the unclipped destination width (drm_plane.h:107), which
    /// `vc4_lbm_channel_size` sizes the LBM from (vc4_plane.c:903, :905). No TV-margin
    /// scaling: that applies to the clipped rectangle only (vc4_plane.c:559).
    pub unclipped_crtc_w: u32,
    /// The plane state's owned UPM / LBM references (`to_pigra_plane_state
    /// (plane->state)->hw`), taken by `pigra_drm_plane_alloc` at check time.
    /// The flush and the async path only read them.
    pub hw: PigraHwHandles,
    /// The plane state's words (`to_pigra_plane_state(state)->words`). Built at check,
    /// copied by the flush, rewritten by the async paths under the channel's
    /// `FLUSH_SCRATCH`. Never null from `pigra_fill_plane_desc`; checked all the same.
    pub words: *mut PigraPlaneWords,
}

/// Diagnostic knob, `false` in a normal build: `true` compiles out the flush-path
/// additions vc4 does not have (the `LIVE_*` publish, the error-register and
/// diagnostic readbacks, the HANDLE_ERROR gate) and the EOF interrupt's BGENB write,
/// to measure their cost. Such a build must not be used otherwise: the async paths
/// fail closed, the error gate is gone and the background fill does not follow the
/// commits. It has no "flush_planes #" string, which identifies the module.
const ABLATE_FLUSH_ADDITIONS: bool = false;

// The size of `struct pigra_plane_desc` in modeset_shim.h.
const _: () = assert!(core::mem::size_of::<PigraPlaneDesc>() == PIGRA_PLANE_DESC_SIZEOF);

/// Memory planes one async page flip can repoint: the length of a plane
/// dlist's `ptr0_offset` (`PIGRA_ASYNC_FLIP_PTR_PLANES` in modeset_shim.h).
pub(crate) const ASYNC_FLIP_PTR_PLANES: usize = 3;

/// Byte size of `struct pigra_async_flip_patch` (modeset_shim.h): four `u32` and three
/// `[u32; ASYNC_FLIP_PTR_PLANES]`. Pinned by the const-assert below and by the
/// `BUILD_BUG_ON` in `pigra_drm_modeset_init`.
pub(crate) const PIGRA_ASYNC_FLIP_PATCH_SIZEOF: usize = 52;

/// The words one async page flip writes, built at the ioctl by
/// [`pigra_drm_async_flip_prepare`] and written by [`pigra_drm_async_flip_commit`]
/// once the flip's producer fence has signalled: into the primary's stored words and,
/// where it holds them, the live list. Field semantics:
/// `struct pigra_async_flip_patch` (modeset_shim.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct PigraAsyncFlipPatch {
    pub(crate) plane_idx: u32,
    pub(crate) channel: u32,
    pub(crate) seq: u32,
    pub(crate) n: u32,
    pub(crate) offset: [u32; ASYNC_FLIP_PTR_PLANES],
    pub(crate) ptr0: [u32; ASYNC_FLIP_PTR_PLANES],
    pub(crate) ptr1: [u32; ASYNC_FLIP_PTR_PLANES],
}
const _: () =
    assert!(core::mem::size_of::<PigraAsyncFlipPatch>() == PIGRA_ASYNC_FLIP_PATCH_SIZEOF);

/// Number of HVS channels the flush path drives: `PIGRA_NUM_CHANNELS` in
/// modeset_shim.h and the outer dimension of the per-channel arrays below. Each flush
/// writes its CRTC state's own dlist range (`plane_alloc::pigra_drm_crtc_dlist_alloc`,
/// a fresh allocation per check as in `vc4_hvs_atomic_check`, vc4_hvs.c:1639-1690), so
/// two consecutive commits always program different LPTRS values.
pub(crate) const NUM_CHANNELS: usize = 2;

// ---------------------------------------------------------------------------
// Live layout: per-plane state recorded by the most recent successful
// `pigra_drm_flush_planes`, keyed by the DRM plane index. An async patch (cursor
// move, fb flip) needs the place of the plane's words in the live dlist RAM to
// overwrite only pos0, pos2 and ptr0[0].
//
// Concurrency: DRM serialises the commits that touch one CRTC (the helper waits for
// the previous commit of every CRTC in the state), and a plane that moves between
// CRTCs pulls both CRTCs into the moving commit, so each record has one writer at a
// time. Acquire/Release publishes the layout to a later async_check on any thread.
// `LIVE_CH == LIVE_CH_NONE` = not present.
// ---------------------------------------------------------------------------

/// Per-channel start (in dwords) of the list most recently installed;
/// u32::MAX when unset or when that list was retired without a successor
/// (`live_retire_region`). Indexed by HVS channel.
static LIVE_REGION_BASE_DWORDS: [AtomicU32; NUM_CHANNELS] =
    [AtomicU32::new(u32::MAX), AtomicU32::new(u32::MAX)];

/// The words build ([`PigraPlaneWords::seq`]) each plane's live record was composed
/// from, published with the other `LIVE_*` fields under the channel's
/// `FLUSH_SCRATCH`. An async page flip writes the live list only while it still holds
/// the build it rewrites ([`pigra_drm_async_flip_commit`]).
static LIVE_WORDS_SEQ: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// The last words build handed out ([`next_words_seq`]).
static PLANE_WORDS_SEQ: AtomicU32 = AtomicU32::new(0);

/// A fresh, non-zero words build number. A CRTC may have any number of async
/// flips between their ioctl and their completion (`struct pigra_async_queue`,
/// modeset_shim.c), each with the number of its ioctl; numbers are compared for
/// equality only, so a stale one passes for the current one only if exactly
/// 2^32 plane checks run while its flip waits.
fn next_words_seq() -> u32 {
    let s = PLANE_WORDS_SEQ.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    if s != 0 {
        s
    } else {
        PLANE_WORDS_SEQ.fetch_add(1, Ordering::Relaxed).wrapping_add(1)
    }
}

/// Per-channel `needs_bg_fill` of the last flush: `hvs->bg_fill[channel]`, stored in
/// atomic_flush (vc4_hvs.c:1897) and read by `vc6_hvs_eof_irq_handler`
/// (vc4_hvs.c:2076-2101) to set or clear `SCALER6_DISPX_CTRL1.BGENB`. Written by
/// `pigra_drm_flush_planes`, read by `pigra_drm_hvs_eof_irq`
/// (`pigra_hvs::handle_eof_irq`). `hvs_dump` prints it (`CTRL1_RACE bg_fill_wanted=`).
pub(crate) static BG_FILL_WANTED: [core::sync::atomic::AtomicBool; NUM_CHANNELS] = [
    core::sync::atomic::AtomicBool::new(false),
    core::sync::atomic::AtomicBool::new(false),
];

/// The new CRTC state's mode, as `pigra_crtc_atomic_flush` hands it to
/// [`pigra_drm_flush_planes`].
///
/// - `hdisplay` / `vdisplay`: `crtc->state->mode`, the size half of upstream's
///   `covers_screen` (`needs_bg_fill = has_alpha || !covers_screen || alpha !=
///   OPAQUE`, vc4_plane.c:2410-2421). The plane mirror evaluates the origin half only,
///   so without this one any plane anchored at (0,0) would count as covering the
///   screen. vc4 reads the legacy `crtc->mode` here, which atomic drivers should not
///   use (drm_crtc.h:1054-1057) and which still holds the previous mode at
///   atomic_check: deviation DEV-85 (upstream defect). Zero (no mode) counts as not
///   covered, so the background is filled and nothing stale in the COB is shown.
/// - `vrefresh`: `drm_mode_vrefresh(&crtc_state->adjusted_mode)` in Hz, the one input
///   of `vc4_plane_calc_load` that is not a plane field (vc4_plane.c:1037-1038).
#[derive(Clone, Copy)]
struct CrtcMode {
    hdisplay: u32,
    vdisplay: u32,
    vrefresh: u32,
}

/// Summed `hvs_load` / `membus_load` of the plane set of each channel's last flush, in
/// the units of `vc4_plane_calc_load` (Hz and bytes/s). Indexed by HVS channel;
/// `hvs_dump` prints both and their sum, upstream's global `load_state` quantity
/// (vc4_kms.c:725-748).
///
/// Upstream computes them on every `vc6_plane_mode_set` (vc4_plane.c:2431) and, on
/// `VC4_GEN_6_*`, uses them nowhere (see `pigra_hvs::load`). Nothing in this driver
/// may branch on them either.
pub(crate) static COMMITTED_HVS_LOAD: [AtomicU64; NUM_CHANNELS] =
    [const { AtomicU64::new(0) }; NUM_CHANNELS];
pub(crate) static COMMITTED_MEMBUS_LOAD: [AtomicU64; NUM_CHANNELS] =
    [const { AtomicU64::new(0) }; NUM_CHANNELS];

/// A head going dark carries no load: zero channel `ch`'s two cells. vc4's sum is
/// recomputed from the plane states of the commit (`vc4_load_tracker_atomic_check`,
/// vc4_kms.c:725-748), where a disabled CRTC's planes add nothing; ours is written per
/// flush, and a disabling commit runs no flush (`DRM_PLANE_COMMIT_ACTIVE_ONLY`), so
/// the CRTC disable clears it. A modeset of a lit CRTC fills it again: its flush runs
/// after the disable (`pigra_atomic_commit_tail`). Diagnostic only.
pub(crate) fn clear_committed_load(ch: usize) {
    if let (Some(h), Some(m)) = (COMMITTED_HVS_LOAD.get(ch), COMMITTED_MEMBUS_LOAD.get(ch)) {
        h.store(0, Ordering::Relaxed);
        m.store(0, Ordering::Relaxed);
    }
}

// ---------------------------------------------------------------------------
// `SCALER6_DISPX_CTRL1` race detector.
//
// CTRL1 has three read-modify-write writers: the EOF hard IRQ (`BGENB`, on every
// frame because our EOF line is never disabled), the channel init (`INTLACE`) and the
// colour update (`CSC_EN`). Upstream leaves them unlocked and keeps the EOF line off
// almost always; here an EOF that read CTRL1 before a flush set `CSC_EN` would write
// it back cleared, with nothing to set it again, so all three take the HVS register
// lock (`crtc_colour::hvs_rmw_locked`, deviation DEV-133). Two counters, printed by
// `hvs_dump` as `CTRL1_RACE`, show that it holds.
// ---------------------------------------------------------------------------

/// `BGENB` value the EOF handler last wrote per channel; `CTRL1_BGENB_UNKNOWN`
/// until the first EOF. Sole writer: that channel's EOF handler.
static CTRL1_BGENB_LAST_WRITTEN: [core::sync::atomic::AtomicU8; NUM_CHANNELS] =
    [const { core::sync::atomic::AtomicU8::new(CTRL1_BGENB_UNKNOWN) }; NUM_CHANNELS];
/// "No EOF has written `BGENB` on this channel yet" sentinel for the cell above.
const CTRL1_BGENB_UNKNOWN: u8 = u8::MAX;

/// Counter A: EOFs that found `CTRL1.BGENB` different from what the previous EOF on
/// the channel wrote, i.e. another writer changed CTRL1 between two frames: a lost EOF
/// update, or a channel reset that clears the register.
pub(crate) static CTRL1_BGENB_CLOBBERED: [AtomicU32; NUM_CHANNELS] =
    [const { AtomicU32::new(0) }; NUM_CHANNELS];

/// Set by `mode_configure` for exactly the span of `init_channel` (whose
/// CTRL1 RMW is the modeset writer), per channel.
pub(crate) static CTRL1_MODESET_RMW_OPEN: [core::sync::atomic::AtomicBool; NUM_CHANNELS] =
    [const { core::sync::atomic::AtomicBool::new(false) }; NUM_CHANNELS];

/// Counter B: EOFs that ran while that window was open. The window and the EOF's test
/// of it are both inside the HVS register lock, so any value but 0 means that the lock
/// does not hold. With A > 0 and B = 0 the `BGENB` change came from something else,
/// e.g. the channel reset.
pub(crate) static CTRL1_RMW_OVERLAP: [AtomicU32; NUM_CHANNELS] =
    [const { AtomicU32::new(0) }; NUM_CHANNELS];

/// `LIVE_CH` value of a plane no flush currently composes.
pub(crate) const LIVE_CH_NONE: u32 = u32::MAX;

/// Per-plane present flag (0 = absent, 1 = present). Set last on publish,
/// cleared first on withdrawal, so a reader that sees 1 sees the fields.
pub(crate) static LIVE_PRESENT: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// Channel whose last flush composed the plane; `LIVE_CH_NONE` otherwise. At most one
/// channel per record.
pub(crate) static LIVE_CH: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(LIVE_CH_NONE) }; PIGRA_NUM_PLANE_OBJS];

/// Channel that composed the plane most recently, kept while the plane is disabled
/// (never cleared). A publish on another channel is a move: `PLANE_CHANNEL_MOVES`. DRM
/// refuses a direct CRTC switch (drm_atomic.c:895-900), so a plane moves by A on, off,
/// B on, and this record spans the "off".
static LIVE_LAST_CH: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(LIVE_CH_NONE) }; PIGRA_NUM_PLANE_OBJS];

/// Per-plane start dword within its channel's live list (prefix sum).
static LIVE_START_DWORDS: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// Per-plane dlist_count.
static LIVE_DLIST_COUNT: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// Per-plane pos0 offset (word index within the plane's dlist).
static LIVE_POS0_OFFSET: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// Per-plane pos2 offset.
static LIVE_POS2_OFFSET: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// Per-plane ptr0[0] offset.
static LIVE_PTR0_OFFSET: [AtomicU32; PIGRA_NUM_PLANE_OBJS] =
    [const { AtomicU32::new(0) }; PIGRA_NUM_PLANE_OBJS];

/// Publishes of a plane on a channel other than the one that composed it last
/// (`LIVE_LAST_CH`). Rises when a plane moves between CRTCs, not when it only changes
/// zpos or buffers. Printed by `hvs_dump`.
pub(crate) static PLANE_CHANNEL_MOVES: AtomicU32 = AtomicU32::new(0);

/// Flushes refused because the sum of the planes' `dlist_count` plus END differed from
/// the CRTC state's dlist allocation (vc4_hvs.c:1868, a `WARN_ON_ONCE` upstream; here
/// an `Err` before any word is written, so a list never overruns its range). Must read
/// 0; printed by `hvs_dump`.
pub(crate) static DLIST_WRITTEN_MISMATCH: AtomicU32 = AtomicU32::new(0);

/// Withdraw every plane record channel `ch` owns that is not in `keep` (a bitmask over
/// plane indices): present first, then the rest, so an async reader fails closed.
fn live_withdraw(ch: u32, keep: u32) {
    for p in 0..PIGRA_NUM_PLANE_OBJS {
        if keep & (1u32 << p) != 0 || LIVE_CH[p].load(Ordering::Acquire) != ch {
            continue;
        }
        LIVE_PRESENT[p].store(0, Ordering::Release);
        LIVE_CH[p].store(LIVE_CH_NONE, Ordering::Release);
    }
}

/// A programmed dlist starting at `start` on channel `ch` is being retired
/// (`plane_alloc::pigra_drm_dlist_retire`). If it is still the channel's live list (no
/// later flush replaced it: the CRTC went inactive), the async path must stop patching
/// it, because its range goes back to the pool once its FRCNT stamp passes and may
/// then hold another CRTC's list. The retire of a superseded list compares unequal and
/// changes nothing: the newer flush published its own base before the old state is
/// destroyed.
pub(crate) fn live_retire_region(ch: usize, start: u32) {
    let Some(cell) = LIVE_REGION_BASE_DWORDS.get(ch) else {
        return;
    };
    if cell
        .compare_exchange(start, u32::MAX, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
    {
        live_withdraw(ch as u32, 0);
    }
}

// Diagnostic: every installed plane DMA address goes to the ftrace ring buffer from
// the flush path, to be matched offline against other drivers' buffer events in the
// same trace.
//
// `make ... PIGRA_TRACE=1` links `trace_shim.o` and passes `--cfg=pigra_trace` (the
// Makefile says why the default module carries no `trace_printk`), so this declaration
// and its one caller exist exactly when the shim does. Plain `//`: a doc comment on an
// extern block is an `unused_doc_comments` warning.
#[cfg(pigra_trace)]
unsafe extern "C" {
    /// `trace_shim.c`: emits one scanout line.
    fn pigra_drm_trace_scanout(tag: u32, addr: u64);
}

/// Diagnostic knob: hold the flip-done event for this many extra vblanks after the
/// `LACT` gate first allows it. `0` = off. A client returns a frame to its producer
/// when the event arrives; holding the event tells whether a buffer is rewritten while
/// the HVS still fetches from it. It also lowers the commit rate, because the client
/// waits for the event.
const ABLATION_FLIP_DONE_EXTRA_FRAMES: u32 = 0;

/// Per-channel state of that knob: the committed head being held and how many vblanks
/// it has been held for.
static FLIP_HOLD_HEAD: [AtomicU32; NUM_CHANNELS] =
    [AtomicU32::new(u32::MAX), AtomicU32::new(u32::MAX)];
static FLIP_HOLD_COUNT: [AtomicU32; NUM_CHANNELS] =
    [AtomicU32::new(0), AtomicU32::new(0)];

/// Dlist-RAM place of the Mitchell-Netravali PPF kernel, in dwords: 11 dwords
/// (`filter::KERNEL_DWORDS`) at 32..43, just below `dlist_ram::DLIST_POOL`. Upstream
/// allocates its kernel from `dlist_mm` at bind (vc4_hvs.c:2778-2780); ours is static,
/// `pigra_hvs::dlist_ram::LINEAR_KERNEL`, whose `const` assertion proves it disjoint
/// from the pool.
pub(crate) const LINEAR_KERNEL_DLIST_OFFSET_DWORDS: u32 =
    crate::mirror::pigra_hvs::dlist_ram::LINEAR_KERNEL.start;

/// Dlist-RAM place of the second PPF kernel, nearest-neighbour: 11 dwords at 43..54,
/// directly above the Mitchell-Netravali one. Upstream uploads both at bind
/// (vc4_hvs.c:2778-2785) and points a plane's four kernel words at the one its
/// `scaling_filter` selects (vc4_plane.c:2377-2401); ours is
/// `pigra_hvs::dlist_ram::NEAREST_KERNEL`.
pub(crate) const NEAREST_KERNEL_DLIST_OFFSET_DWORDS: u32 =
    crate::mirror::pigra_hvs::dlist_ram::NEAREST_KERNEL.start;

/// Times the bind-time HVS init in probe (`driver.rs`) found `SCALER6_CONTROL.HVS_EN`
/// = 0 and ran `vc6_hvs_hw_init` (`pigra_hvs::hw_init_full`): 0 when the firmware left
/// the HVS running, 1 when it was off at insmod. Printed by `hvs_dump`.
pub(crate) static HVS_HW_INIT_RUNS: AtomicU32 = AtomicU32::new(0);

/// Diagnostic: dlist content comparison, channel 0. In steady fullscreen playback every
/// word but the buffer addresses is the same from commit to commit, so the set of
/// changed word indexes (a bitmask) has one dominant value, and a commit with another
/// mask is an anomaly. The sole writer is `pigra_drm_flush_planes`, serialised by DRM
/// per CRTC, so plain loads and stores on the rings are sound.
pub(crate) const DLIST_CONTENT_WORDS: usize = 64;
pub(crate) static DLIST_PREV_WORDS: [AtomicU32; DLIST_CONTENT_WORDS] =
    [const { AtomicU32::new(0) }; DLIST_CONTENT_WORDS];
/// Word count of the previous channel 0 commit; `u32::MAX` = no snapshot yet.
pub(crate) static DLIST_PREV_LEN: AtomicU32 = AtomicU32::new(u32::MAX);
/// Distinct change masks seen and how many commits produced each.
/// A slot is free while its count is 0.
pub(crate) static DLIST_CHANGE_MASKS: [core::sync::atomic::AtomicU64; 8] =
    [const { core::sync::atomic::AtomicU64::new(0) }; 8];
pub(crate) static DLIST_CHANGE_MASK_COUNTS: [AtomicU32; 8] =
    [const { AtomicU32::new(0) }; 8];
/// Commits whose mask did not fit the 8-slot ring.
pub(crate) static DLIST_MASK_OVERFLOW: AtomicU32 = AtomicU32::new(0);
/// Commits whose word count changed against the previous commit: legitimate at a mode
/// switch, an anomaly during playback.
pub(crate) static DLIST_LEN_CHANGE_COUNT: AtomicU32 = AtomicU32::new(0);

/// Diagnostic: HVS fetch and error status sampled from the channel 0 EOF interrupt.
/// `SCALER6[D]_{FETCHER_STATUS,FETCH_STATUS,HANDLE_ERROR}` (vc4_regs.h:576-578,
/// :707-709, the same offsets on both steppings). Upstream dumps them raw in debugfs
/// with no field decode, so this records the distinct values and a count for each.
/// Index: 0 = FETCHER_STATUS, 1 = FETCH_STATUS, 2 = HANDLE_ERROR. A slot is free while
/// its count is 0; a value that does not fit is counted in the overflow cell.
pub(crate) static EOF_STATUS_VALS: [[AtomicU32; 8]; 3] =
    [const { [const { AtomicU32::new(0) }; 8] }; 3];
pub(crate) static EOF_STATUS_COUNTS: [[AtomicU32; 8]; 3] =
    [const { [const { AtomicU32::new(0) }; 8] }; 3];
pub(crate) static EOF_STATUS_OVERFLOW: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];

/// Channel 0 frames by class, judged in the EOF interrupt from `SCALER6_DISPX_STATUS`
/// and `CTRL0.LINES` by `pigra_hvs::channel::classify_eof_frame`, whose doc gives the
/// signature of an aborted composition. Indexed by `EofFrameClass::index()` (Healthy,
/// LateIrq, FrcntSkip, Short, Duplicate, Resync).
pub(crate) static EOF_FRAME_CLASS_COUNTS: [AtomicU32;
    crate::mirror::pigra_hvs::channel::EOF_FRAME_CLASSES] =
    [const { AtomicU32::new(0) }; crate::mirror::pigra_hvs::channel::EOF_FRAME_CLASSES];
/// Raw STATUS words of the last 8 frames classed `Short` or `FrcntSkip`
/// (`EofFrameClass::is_anomaly`), at index `(SHORT + SKIP - 1) % 8`.
pub(crate) static EOF_ANOMALY_RING: [AtomicU32; 8] = [const { AtomicU32::new(0) }; 8];
/// FRCNT seen by the previous channel 0 EOF interrupt; `u32::MAX` until the first one.
static EOF_PREV_FRCNT: AtomicU32 = AtomicU32::new(u32::MAX);

/// Record `val` in the distinct-value ring `reg` of the status sampler. IRQ context, one
/// writer (one EOF line, one handler), so plain loads and stores are sound.
#[inline(always)]
fn eof_status_record(reg: usize, val: u32) {
    for k in 0..8 {
        if EOF_STATUS_COUNTS[reg][k].load(Ordering::Relaxed) == 0 {
            EOF_STATUS_VALS[reg][k].store(val, Ordering::Relaxed);
            EOF_STATUS_COUNTS[reg][k].store(1, Ordering::Relaxed);
            return;
        }
        if EOF_STATUS_VALS[reg][k].load(Ordering::Relaxed) == val {
            EOF_STATUS_COUNTS[reg][k].fetch_add(1, Ordering::Relaxed);
            return;
        }
    }
    EOF_STATUS_OVERFLOW[reg].fetch_add(1, Ordering::Relaxed);
}

/// `SCALER6_DISPX_STATUS` offset for the probed stepping; field layout in
/// `pigra_regs::hvs::dispx_status` (vc4_regs.h:628-636).
#[inline(always)]
fn dispx_status_off(stepping: Stepping, ch: usize) -> usize {
    match stepping {
        Stepping::C0 => crate::pigra_regs::hvs::scaler6_dispx_status_c0(ch),
        Stepping::D0 => crate::pigra_regs::hvs::scaler6_dispx_status_d0(ch),
    }
}

/// Read the channel's 6-bit hardware frame counter (`vc4_hvs_get_fifo_frame_count`,
/// vc4_hvs.c:1288-1305, the VC4_GEN_6 arm).
#[inline(always)]
pub(crate) fn read_frcnt(bank: &RawPtrBank, stepping: Stepping, ch: usize) -> u8 {
    ((bank.read32(dispx_status_off(stepping, ch))
        & crate::pigra_regs::hvs::dispx_status::FRCNT_MASK)
        >> crate::pigra_regs::hvs::dispx_status::FRCNT_SHIFT) as u8
}

/// Diagnostic knob, `false` in a normal build: `true` paints the HVS background fill a
/// colour no content produces and forces the fill on for every composition, to tell
/// whether a wrong frame shows the background. A full-screen plane covers it in a
/// healthy frame. It also asserts `CTRL1.BGENB` where upstream leaves the fill off
/// (vc4_plane.c:2420-2421), so such a build composes differently from vc4.
pub(crate) const ABLATION_BGND_MARKER: bool = false;

/// Opaque green in the HVS's ARGB64 background format (16 bits per channel):
/// A=0xffff, R=0x0000, G=0xffff, B=0x0000.
const ABLATION_BGND_MARKER_ARGB64: u64 = 0xffff_0000_ffff_0000;

/// Per-plane dlist buffer capacity (dwords). `compute_plane_dlist` returns `Overflow`
/// if it is exceeded, which rejects the plane at atomic_check
/// (`pigra_drm_plane_alloc`).
pub(crate) const DLIST_BUF_WORDS: usize = 64;

/// `-EINVAL` as the FFI entry points return it.
#[inline(always)]
pub(crate) fn einval() -> core::ffi::c_int {
    use kernel::error::code::EINVAL;
    EINVAL.to_errno()
}

/// `drm.debug` category bits (`enum drm_debug_category`, drm_print.h:104-113).
pub(crate) const DRM_UT_DRIVER: u32 = 1;
/// See [`DRM_UT_DRIVER`].
pub(crate) const DRM_UT_KMS: u32 = 2;

unsafe extern "C" {
    /// `unsigned long __drm_debug` (drm_print.c:43, `EXPORT_SYMBOL` :44): the
    /// `drm.debug` bitmask. Both `CONFIG_DRM_USE_DYNAMIC_DEBUG` builds keep
    /// it (the classmap param writes `.bits = &__drm_debug`, :75), and
    /// `drm_debug_enabled()` reads it in both (drm_print.h:144-147, :162-165).
    #[link_name = "__drm_debug"]
    static DRM_DEBUG_MASK: core::ffi::c_ulong;
}

/// `drm_debug_enabled(category)` (drm_print.h:144-147). The Rust side has no
/// `drm_dbg_*`: `pr_debug!` / `dev_dbg!` print only under `debug_assertions`
/// (rust/kernel/print.rs:396-402, rust/kernel/device.rs:376-381), so a line upstream
/// sends through `drm_dbg_kms` is printed here at info level behind the same
/// `drm.debug` bit.
pub(crate) fn drm_debug_enabled(category: u32) -> bool {
    // SAFETY: `__drm_debug` is an exported `unsigned long` that lives as long
    // as drm.ko, which this module links against. It is only ever stored
    // whole (module-param set); the volatile read is C's plain load of it.
    let mask = unsafe { core::ptr::read_volatile(&raw const DRM_DEBUG_MASK) };
    (mask >> category) & 1 != 0
}

/// `compute_plane_dlist` (or the plane check's LBM step) refused a plane:
/// report it as upstream reports the same condition
/// (`DlistError::report`, pinned per variant by the mirror tests) and
/// return `-EINVAL`. `modifier` is the plane's DRM modifier, printed by the
/// `DRM_DEBUG_KMS` line (vc4_plane.c:2231-2232).
///
/// `Warn` lines (upstream `WARN_ON`s, or refusals upstream never makes) are
/// rate-limited like the `HANDLE_ERROR` line: the first five, then every 300th.
/// `DbgKms` lines are not rate-limited, as upstream's are not; `drm.debug` is their
/// gate.
pub(crate) fn dlist_einval(e: DlistError, modifier: u64) -> core::ffi::c_int {
    /// Lines printed before falling back to one-in-`LOG_EVERY`.
    const LOG_FIRST: u32 = 5;
    /// Same cadence as the flush-path `HANDLE_ERROR` warning.
    const LOG_EVERY: u32 = 300;
    static WARNS: AtomicU32 = AtomicU32::new(0);
    let report = e.report();
    match report.level {
        RefusalLevel::Silent => {}
        RefusalLevel::DbgKms => {
            if drm_debug_enabled(DRM_UT_KMS) {
                kernel::pr_info!("pigra-drm: {} 0x{:16x}\n", report.message, modifier);
            }
        }
        RefusalLevel::Warn => {
            let n = WARNS.fetch_add(1, Ordering::Relaxed);
            if n < LOG_FIRST || n.is_multiple_of(LOG_EVERY) {
                match e {
                    DlistError::FieldOverflow { field, value } => kernel::pr_warn!(
                        "pigra-drm: {} #{}: {}=0x{:x} - plane rejected\n",
                        report.message,
                        n,
                        field,
                        value,
                    ),
                    DlistError::Overflow { needed, capacity } => kernel::pr_warn!(
                        "pigra-drm: {} #{}: needs {} words, holds {} - plane rejected\n",
                        report.message,
                        n,
                        needed,
                        capacity,
                    ),
                    _ => kernel::pr_warn!("pigra-drm: {} #{} - plane rejected\n", report.message, n),
                }
            }
        }
    }
    einval()
}

/// `desc_to_inputs` rejected a plane descriptor: a fourcc, modifier, blend or colour
/// enum, rotation or scaling filter the HVS path does not take. Every caller maps it to
/// `-EINVAL` (on the async paths DRM then falls back to a sync commit).
pub(crate) struct DescInvalid;

/// Convert a `PigraPlaneDesc` (C descriptor) to a `PlaneHwInputs` (mirror input): a pure
/// decode, no allocator touched.
///
/// The format is the FORMAT_TABLE row of `fb->format->format` (`lookup_fourcc`,
/// upstream `vc4_get_hvs_format`, vc4_plane.c:316-326) and the modifier is decoded as
/// `vc6_plane_mode_set` decodes it (`PlaneModifier::from_drm`, vc4_plane.c:2022,
/// :2112-2234). Which (format, modifier) pairs reach here is the DRM core's decision at
/// addfb and plane check, from `pigra_format_mod_supported` (modeset_shim.c), i.e.
/// `vc4_format_mod_supported` (vc4_plane.c:2755-2831). A modifier the tiling switch has
/// no arm for is refused there, and by `compute_plane_dlist` with upstream's
/// "Unsupported FB tiling flag" line.
///
/// The UPM fields stay `UpmAssign::default()`: the dlist length does not depend on
/// them, so `pigra_drm_plane_alloc` sizes the plane from this as it is, while the flush
/// and the async path fill them from the plane state's handles
/// (`plane_alloc::fill_upm`).
pub(crate) fn desc_to_inputs(
    desc: &PigraPlaneDesc,
    stepping: Stepping,
) -> Result<PlaneHwInputs, DescInvalid> {
    use crate::mirror::pigra_hvs::dlist::UpmAssign;

    // vc4_get_hvs_format (vc4_plane.c:316-326) over the mirror's copy of
    // hvs_formats[]; an unlisted fourcc never passes the DRM core's format check
    // (drm_atomic.c:828-835), so this means that the C and Rust sides disagree.
    let fmt_info = *crate::mirror::pigra_hvs::lookup_fourcc(desc.fourcc).ok_or(DescInvalid)?;
    // vc4_plane.c:2022 `fourcc_mod_broadcom_mod(fb->modifier)`, :2112-2234.
    let modifier = PlaneModifier::from_drm(desc.modifier);

    // Blend modes: DRM_MODE_BLEND_* values from drm_blend.h:30-32.
    let blend_mode = match desc.pixel_blend_mode {
        0 => BlendMode::Premultiplied, // DRM_MODE_BLEND_PREMULTI
        1 => BlendMode::Coverage,      // DRM_MODE_BLEND_COVERAGE
        2 => BlendMode::Replace,       // DRM_MODE_BLEND_PIXEL_NONE
        _ => return Err(DescInvalid),
    };

    // Colour encoding and range: enum values from drm_color_mgmt.h:103-114.
    let color_encoding = match desc.color_encoding {
        0 => ColorEncoding::Bt601,
        1 => ColorEncoding::Bt709,
        2 => ColorEncoding::Bt2020,
        _ => return Err(DescInvalid),
    };
    let color_range = match desc.color_range {
        0 => ColorRange::LimitedRange,
        1 => ColorRange::FullRange,
        _ => return Err(DescInvalid),
    };

    // `LIVE_*` records are indexed by the plane index; one the driver never registered
    // means that the C and Rust sides disagree.
    if desc.plane_idx as usize >= PIGRA_NUM_PLANE_OBJS {
        return Err(DescInvalid);
    }

    let upm = [UpmAssign::default(); 3];

    // DRM state uses i32/u32: clamp to the 16-bit fields of PlaneHwInputs. A zero
    // dimension is rejected by compute_plane_dlist (DlistError::ZeroDimension).
    let crtc_x = desc.crtc_x.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
    let crtc_y = desc.crtc_y.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
    let crtc_w = desc.crtc_w.min(u16::MAX as u32) as u16;
    let crtc_h = desc.crtc_h.min(u16::MAX as u32) as u16;

    // Rotation bitmask to the Rotation enum. The property allows `ROTATE_0 | ROTATE_180
    // | REFLECT_X | REFLECT_Y` (vc4_plane.c:2890-2894). vc4 calls
    // drm_rotation_simplify(state->rotation, ROTATE_0 | REFLECT_X | REFLECT_Y)
    // (vc4_plane.c:2100-2103), which folds ROTATE_180 into REFLECT_X | REFLECT_Y, and so
    // does this. ROTATE_90/270 are not in the property and must be rejected.
    //
    // Bit numbers of drm_mode.h:182-209.
    const DRM_ROT_0: u32 = 1 << 0;
    const DRM_ROT_90: u32 = 1 << 1;
    const DRM_ROT_180: u32 = 1 << 2;
    const DRM_ROT_270: u32 = 1 << 3;
    const DRM_REFLECT_X: u32 = 1 << 4;
    const DRM_REFLECT_Y: u32 = 1 << 5;
    if desc.rotation & (DRM_ROT_90 | DRM_ROT_270) != 0 {
        return Err(DescInvalid);
    }
    let has_180 = desc.rotation & DRM_ROT_180 != 0;
    let mut hflip = desc.rotation & DRM_REFLECT_X != 0;
    let mut vflip = desc.rotation & DRM_REFLECT_Y != 0;
    if has_180 {
        // drm_rotation_simplify (vc4_plane.c:2100-2103): ROTATE_180 toggles both
        // reflections.
        hflip ^= true;
        vflip ^= true;
    }
    // Reject any stray high bit too. ROTATE_0 is the identity flag and is always
    // accepted.
    let advertised =
        DRM_ROT_0 | DRM_ROT_180 | DRM_REFLECT_X | DRM_REFLECT_Y | DRM_ROT_90 | DRM_ROT_270;
    if desc.rotation & !advertised != 0 {
        return Err(DescInvalid);
    }
    let rotation = match (hflip, vflip) {
        (false, false) => Rotation::None,
        (true, false) => Rotation::FlipX,
        (false, true) => Rotation::FlipY,
        (true, true) => Rotation::FlipXY,
    };

    // The scaling-filter property allows DEFAULT | NEAREST_NEIGHBOR
    // (vc4_plane.c:2905-2907); anything else is refused. Enum values:
    // include/drm/drm_plane.h:42-45.
    let no_interpolate = match desc.scaling_filter {
        0 => false,
        1 => true,
        _ => return Err(DescInvalid),
    };

    Ok(PlaneHwInputs {
        format: fmt_info,
        src_x_16_16: desc.src_x,
        src_y_16_16: desc.src_y,
        src_w_16_16: desc.src_w,
        src_h_16_16: desc.src_h,
        fb_width: desc.fb_width,
        crtc_x,
        crtc_y,
        crtc_w,
        crtc_h,
        unclipped_crtc_w: desc.unclipped_crtc_w,
        // DRM `alpha` property verbatim (0..=DRM_BLEND_ALPHA_OPAQUE); the C
        // shim widens `state->alpha` to u32, the mirror takes it 16-bit.
        alpha_16: desc.alpha_16 as u16,
        blend_mode,
        color_encoding,
        color_range,
        rotation,
        no_interpolate,
        chroma_siting_h: desc.chroma_siting_h,
        chroma_siting_v: desc.chroma_siting_v,
        plane_paddrs: desc.paddrs,
        pitches: desc.pitches,
        modifier,
        stepping,
        linear_kernel_dlist_offset: LINEAR_KERNEL_DLIST_OFFSET_DWORDS,
        nearest_kernel_dlist_offset: NEAREST_KERNEL_DLIST_OFFSET_DWORDS,
        upm,
    })
}

/// Load and check the module static with the HVS stepping, detected once at probe by
/// `pigra_hvs::probe::detect_stepping` (vc4_hvs.c:2691-2696).
pub(crate) fn load_stepping() -> Result<Stepping, ()> {
    match HVS_STEPPING_RAW.load(Ordering::Acquire) {
        0 => Ok(Stepping::C0),
        1 => Ok(Stepping::D0),
        _ => Err(()),
    }
}

/// Per-plane layout the flush records while composing, for the `LIVE_*`
/// publish once the list is installed.
#[derive(Clone, Copy)]
struct PlaneLayout {
    count: u32,
    pos0: u32,
    pos2: u32,
    ptr0: u32,
    /// The words build composed (`PigraPlaneWords::seq`), for `LIVE_WORDS_SEQ`.
    seq: u32,
}

impl PlaneLayout {
    const ZERO: Self = Self {
        count: 0,
        pos0: 0,
        pos2: 0,
        ptr0: 0,
        seq: 0,
    };
}

/// One channel's flush scratch: the dlist words and layouts of up to
/// `PIGRA_MAX_PLANES_PER_CRTC` planes. 18 x 64 dwords = 4.5 KiB, which must not live on
/// the kernel stack (`FRAME_WARN` 2048).
struct FlushScratch {
    words: [[u32; DLIST_BUF_WORDS]; PIGRA_MAX_PLANES_PER_CRTC],
    layout: [PlaneLayout; PIGRA_MAX_PLANES_PER_CRTC],
}

unsafe extern "C" {
    /// modeset_shim.h: the flush mutex of an HVS channel (`< NUM_CHANNELS`).
    fn pigra_drm_flush_lock(channel: u32);
    fn pigra_drm_flush_unlock(channel: u32);
}

/// The channels' flush scratch, each under its channel's flush mutex.
struct FlushCells([UnsafeCell<FlushScratch>; NUM_CHANNELS]);

// SAFETY: every access to a cell goes through `with`, which holds its mutex.
unsafe impl Sync for FlushCells {}

impl FlushCells {
    /// Run `f` on channel `ch`'s scratch with the channel's flush mutex held. Process
    /// context; `ch < NUM_CHANNELS`, which every caller has checked.
    fn with<R>(&self, ch: usize, f: impl FnOnce(&mut FlushScratch) -> R) -> R {
        let cell = &self.0[ch];
        // SAFETY: a static mutex, `ch` in range (the index above); may sleep.
        unsafe { pigra_drm_flush_lock(ch as u32) };
        // SAFETY: the mutex is held, so this is the only reference to the scratch.
        let r = f(unsafe { &mut *cell.get() });
        // SAFETY: pairs the lock above, same task.
        unsafe { pigra_drm_flush_unlock(ch as u32) };
        r
    }
}

/// Per-channel flush scratch. DRM serialises the flushes of one CRTC, so another flush
/// never contends for the mutex; it makes the exclusivity checked instead of assumed.
/// The async writers of a plane's stored words take the same mutex, without the
/// scratch: the page flip's completion (`pigra_drm_async_flip_commit`) and the cursor
/// update (`pigra_drm_async_update`). So a flush never copies half-rewritten words and
/// never publishes the channel's next list between their live-record reads and their
/// writes. vc4 orders the two with no lock at all. Process context only (the flush, the
/// async commit, the flip ioctl and its completion work), never from an IRQ or under a
/// spinlock.
static FLUSH_SCRATCH: FlushCells = FlushCells(
    [const {
        UnsafeCell::new(FlushScratch {
            words: [[0; DLIST_BUF_WORDS]; PIGRA_MAX_PLANES_PER_CRTC],
            layout: [PlaneLayout::ZERO; PIGRA_MAX_PLANES_PER_CRTC],
        })
    }; NUM_CHANNELS],
);

/// Lines a flush-path refusal prints before falling back to one in
/// `FLUSH_LOG_EVERY` (the `HANDLE_ERROR` cadence below).
const FLUSH_LOG_FIRST: u32 = 5;
/// See `FLUSH_LOG_FIRST`.
const FLUSH_LOG_EVERY: u32 = 300;

/// The [`PigraPlaneWords`] of a built plane list under a fresh build number: its words,
/// layout and background half, and the half of `vc4_plane_calc_load` that does not
/// depend on the refresh rate, which upstream runs at the end of every
/// `vc6_plane_mode_set` (vc4_plane.c:2431). The chroma source rectangle upstream derives
/// in `vc4_plane_setup_clipping_and_scaling` (vc4_plane.c:632-633) is recomputed here
/// because `PlaneHwInputs` carries only the luma rectangle.
fn plane_words(
    inputs: &PlaneHwInputs,
    state: &crate::mirror::pigra_hvs::dlist::PlaneDlistState<'_>,
) -> PigraPlaneWords {
    use crate::mirror::pigra_hvs::load::{PlaneLoadInputs, plane_load_frame};
    let hsub = u32::from(inputs.format.hsub).max(1);
    let vsub = u32::from(inputs.format.vsub).max(1);
    // The only error is `ZeroDimension`, which `compute_plane_dlist` already refused for
    // this plane; the load is diagnostic and cannot change the commit.
    let frame = plane_load_frame(&PlaneLoadInputs {
        src_w_16_16: [inputs.src_w_16_16, inputs.src_w_16_16 / hsub],
        src_h_16_16: [inputs.src_h_16_16, inputs.src_h_16_16 / vsub],
        crtc_w: u32::from(inputs.crtc_w),
        crtc_h: u32::from(inputs.crtc_h),
        num_planes: inputs.format.num_planes,
        cpp: inputs.format.cpp,
        x_scaling: state.x_scaling,
        y_scaling: state.y_scaling,
        vrefresh: 0,
    })
    .unwrap_or_default();
    let mut dlist = [0u32; DLIST_BUF_WORDS];
    for (d, &s) in dlist.iter_mut().zip(state.dlist.iter()).take(state.dlist_count as usize) {
        *d = s;
    }
    PigraPlaneWords {
        hvs_px: frame.hvs_px,
        membus_bytes: frame.membus_bytes,
        seq: next_words_seq(),
        count: state.dlist_count,
        pos0: state.pos0_offset,
        pos2: state.pos2_offset,
        ptr0: state.ptr0_offset,
        hvs_load_shift: frame.hvs_load_shift,
        needs_bg_fill: u32::from(state.needs_bg_fill),
        reserved: 0,
        dlist,
    }
}

/// Build plane `d`'s words with the handles its check just kept or allocated:
/// `vc6_plane_mode_set`'s list (vc4_plane.c:2250-2408) with the UPM words
/// `vc6_plane_allocate_upm` ORs in (:1249-1256) and the LBM base
/// `vc4_plane_allocate_lbm` writes (:1161), into `*out`, which is left untouched on an
/// error. Called by `pigra_drm_plane_alloc` after the allocation; the flush only copies
/// the words.
///
/// `hw` is the plane state's handle block as the allocation left it, never `d.hw`: the
/// desc was filled before the allocation, so its copy holds the duplicated state's old
/// handles, i.e. zero at a plane's first check and a released handle after a size
/// change.
pub(crate) fn build_plane_words(
    d: &PigraPlaneDesc,
    hw: &PigraHwHandles,
    stepping: Stepping,
    out: &mut PigraPlaneWords,
) -> Result<(), core::ffi::c_int> {
    let mut inputs = desc_to_inputs(d, stepping).map_err(|DescInvalid| einval())?;
    crate::plane_alloc::fill_upm(&mut inputs, hw).map_err(|()| einval())?;
    let mut buf = [0u32; DLIST_BUF_WORDS];
    let mut state = compute_plane_dlist(&inputs, &mut buf).map_err(|e| dlist_einval(e, d.modifier))?;
    crate::plane_alloc::apply_lbm(&inputs, &mut state, hw).map_err(|()| einval())?;
    *out = plane_words(&inputs, &state);
    Ok(())
}

/// Compose and upload one channel's display list from the C plane descriptor slice: the
/// Rust half of `pigra_crtc_atomic_flush` (modeset_shim.c), a mirror of
/// `vc4_hvs_atomic_flush` (vc4_hvs.c:1795-1965). Returns 0, -ENODEV when the HVS bank is
/// unset, or -EINVAL.
///
/// Allocates nothing: the UPM and LBM ranges are the plane states' handles (`desc.hw`,
/// taken by `pigra_drm_plane_alloc` at check) and the list goes into `dlist_id`, the
/// CRTC state's allocation from `pigra_drm_crtc_dlist_alloc`. `channel` is the flushing
/// CRTC's, not a property of any plane (vc4_hvs.c:1805).
///
/// Call from the atomic-commit tail only: process context, with the CRTC's commits
/// serialised by DRM. The body writes the shared dlist RAM and publishes the `LIVE_*`
/// records of `channel`; it must never run from an IRQ handler.
///
/// # Safety
///
/// `descs` must point at `n` consecutive, fully initialised [`PigraPlaneDesc`] values
/// (`struct pigra_plane_desc`, modeset_shim.h), readable for the whole call: the body
/// dereferences `descs.add(i)` for every `i < n`. A null pointer or an `n` above
/// `PIGRA_MAX_PLANES_PER_CRTC` is rejected with -EINVAL, but a non-null pointer to a
/// shorter array is undefined behaviour that nothing here can detect.
///
/// Each descriptor's `paddr*` fields must name buffers that stay pinned
/// until the next flush retires them; the C caller owns that (its plane
/// states hold the `drm_framebuffer` references).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_flush_planes(
    descs: *const PigraPlaneDesc,
    n: u32,
    bg_argb64: u64,
    channel: u32,
    dlist_id: u32,
    mode_hdisplay: u32,
    mode_vdisplay: u32,
    vrefresh: u32,
) -> core::ffi::c_int {
    use kernel::error::code::ENODEV;

    // 1. Validate HVS MMIO base + stepping.
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return ENODEV.to_errno();
    }
    let stepping = match load_stepping() {
        Ok(s) => s,
        Err(_) => return einval(),
    };

    // 2. Validate the plane count and the channel (0 = HDMI0, 1 = HDMI1). `n == 0` is an
    //    active CRTC with no plane: it composes the END-only list upstream writes for it
    //    (vc4_hvs.c:1834-1865), so the channel never starts on a stale LPTRS.
    if (n as usize) > PIGRA_MAX_PLANES_PER_CRTC || descs.is_null() {
        return einval();
    }
    if (channel as usize) >= NUM_CHANNELS {
        return einval();
    }
    let ch = channel as usize;
    // 2b. The descs arrive in compose order, which must be strictly increasing
    //     `normalized_zpos`: vc4_hvs_atomic_flush writes the planes by it
    //     (vc4_hvs.c:1835-1862). Each plane index appears once and indexes the `LIVE_*`
    //     records. Refused before anything is written.
    {
        let mut prev_zpos: Option<u32> = None;
        let mut seen: u32 = 0;
        for i in 0..(n as usize) {
            // SAFETY: caller guarantees `descs..descs+n` is a valid slice of
            // PigraPlaneDesc for the lifetime of this call; n <= cap above.
            let d = unsafe { &*descs.add(i) };
            let p = d.plane_idx as usize;
            if p >= PIGRA_NUM_PLANE_OBJS || seen & (1u32 << p) != 0 {
                return einval();
            }
            seen |= 1u32 << p;
            if let Some(z) = prev_zpos {
                if d.normalized_zpos <= z {
                    return einval();
                }
            }
            prev_zpos = Some(d.normalized_zpos);
        }
    }
    // 2c. The CRTC state's list (`vc4_state->mm`, vc4_hvs.c:1831) must be live and
    //     belong to this channel.
    let region = match crate::plane_alloc::dlist_region(dlist_id, ch) {
        Some(r) => r,
        None => return einval(),
    };

    FLUSH_SCRATCH.with(ch, |sc| {
        // SAFETY: forwarded caller contract on `descs` / `n`, validated above.
        unsafe {
            flush_locked(
                sc,
                descs,
                n,
                bg_argb64,
                ch,
                dlist_id,
                region,
                base,
                stepping,
                CrtcMode {
                    hdisplay: mode_hdisplay,
                    vdisplay: mode_vdisplay,
                    vrefresh,
                },
            )
        }
    })
}

/// The body of [`pigra_drm_flush_planes`] once its arguments are validated,
/// run with the channel's [`FLUSH_SCRATCH`] held.
///
/// # Safety
///
/// As [`pigra_drm_flush_planes`] for `descs` / `n`; `ch < NUM_CHANNELS`,
/// every `descs[i].plane_idx < PIGRA_NUM_PLANE_OBJS`, `region` is the live
/// dlist allocation `dlist_id` of channel `ch`, `base` the non-null
/// `HVS_BANK_BASE`.
#[allow(clippy::too_many_arguments)]
unsafe fn flush_locked(
    sc: &mut FlushScratch,
    descs: *const PigraPlaneDesc,
    n: u32,
    bg_argb64: u64,
    ch: usize,
    dlist_id: u32,
    region: crate::mirror::pigra_hvs::dlist_ram::Region,
    base: *mut u8,
    stepping: Stepping,
    mode: CrtcMode,
) -> core::ffi::c_int {
    let n_planes = n as usize;
    // `enable_bg_fill = true` until the bottom-most plane decides (vc4_hvs.c:1810,
    // :1842-1854): a list without visible planes keeps the fill on, where
    // upstream also asks an off-screen plane (deviation DEV-143).
    let mut needs_bg_fill = true;

    // Diagnostic only (see `COMMITTED_HVS_LOAD`); nothing below branches on either sum.
    let mut hvs_load_sum: u64 = 0;
    let mut membus_load_sum: u64 = 0;

    // 3. Per-plane words into the channel scratch: `vc4_plane_write_dlist` copies the
    //    words `vc6_plane_mode_set` built at check (vc4_plane.c:2503-2522), and so does
    //    this (the plane state's `PigraPlaneWords`, `build_plane_words`).
    for i in 0..n_planes {
        // SAFETY: caller guarantees `descs..descs+n` is a valid slice of
        // PigraPlaneDesc for the lifetime of this call.
        let desc = unsafe { &*descs.add(i) };
        // SAFETY: `words` points into the plane state the desc describes,
        // which the commit keeps alive across the flush; its only writers,
        // the async paths, take this channel's `FLUSH_SCRATCH`, held here.
        let Some(w) = (unsafe { desc.words.as_ref() }) else {
            return einval();
        };
        let n_words = w.count as usize;
        let (Some(dst), Some(src)) = (sc.words[i].get_mut(..n_words), w.dlist.get(..n_words)) else {
            return einval();
        };
        // A visible plane's check built its words (`pigra_plane_atomic_check`);
        // none means the state was never checked: refuse, never compose zeros.
        if w.seq == 0 || n_words == 0 {
            return einval();
        }
        dst.copy_from_slice(src);
        // Upstream sums the per-plane `vc4_plane_calc_load` of the check
        // (vc4_plane.c:1037-1038, :2431); the words keep the half that does not depend
        // on the refresh rate, and the new CRTC state's refresh completes it here.
        let load = crate::mirror::pigra_hvs::PlaneLoadFrame {
            hvs_px: w.hvs_px,
            membus_bytes: w.membus_bytes,
            hvs_load_shift: w.hvs_load_shift,
        }
        .at(mode.vrefresh);
        hvs_load_sum = hvs_load_sum.saturating_add(load.hvs_load);
        membus_load_sum = membus_load_sum.saturating_add(load.membus_load);
        sc.layout[i] = PlaneLayout {
            count: w.count,
            pos0: w.pos0,
            pos2: w.pos2,
            ptr0: w.ptr0[0],
            seq: w.seq,
        };
        #[cfg(pigra_trace)]
        {
            // `PIGRA_TRACE=1` builds only: record the address this commit installs in
            // the ftrace timeline.
            // SAFETY: FFI to a shim that only formats two scalars into the trace
            // buffer; callable from any context.
            unsafe { pigra_drm_trace_scanout(desc.plane_idx, desc.paddrs[0]) };
        }
        if i == 0 {
            // The bottom-most plane decides the fill (vc4_hvs.c:1842-1854). The mirror
            // supplies `has_alpha || crtc_x != 0 || crtc_y != 0 || alpha != OPAQUE`; the
            // size half of upstream's `covers_screen` needs the CRTC mode, which only
            // this side knows: see [`CrtcMode`] (deviation DEV-85).
            let covers_size = mode.hdisplay != 0
                && mode.vdisplay != 0
                && desc.crtc_w == mode.hdisplay
                && desc.crtc_h == mode.vdisplay;
            needs_bg_fill = w.needs_bg_fill != 0 || !covers_size;
        }
    }

    COMMITTED_HVS_LOAD[ch].store(hvs_load_sum, Ordering::Relaxed);
    COMMITTED_MEMBUS_LOAD[ch].store(membus_load_sum, Ordering::Relaxed);

    // 4. The sum of the plane counts plus END must equal the allocation the CRTC check
    //    made from the same states (vc4_hvs.c:1679 sizes it, :1868 WARNs on a mismatch).
    //    Checked before any word is written, so a disagreement cannot overrun into a
    //    neighbouring list.
    let mut total: u32 = 1; // final END sentinel added by atomic_flush
    for l in &sc.layout[..n_planes] {
        total = total.saturating_add(l.count);
    }
    if total != region.len {
        let k = DLIST_WRITTEN_MISMATCH.fetch_add(1, Ordering::Relaxed);
        if k < FLUSH_LOG_FIRST || k.is_multiple_of(FLUSH_LOG_EVERY) {
            kernel::pr_warn!(
                "pigra-drm: flush_planes ch={}: dlist {} words != CRTC allocation {} (id {}) - frame dropped\n",
                ch,
                total,
                region.len,
                dlist_id,
            );
        }
        return einval();
    }
    let swap_dlist_off = region.start;

    // 5. The slice of slices for the mirror's flush. Each per-plane dlist carries its
    //    own trailing END (vc4_plane.c:2405, which compute_plane_dlist mirrors), so
    //    concatenation is safe; atomic_flush appends the list's END (vc4_hvs.c:1864).
    let bank = hvs_bank(base);

    // The bind-time HVS init (`PRI_MAP` or `hw_init_full`, both PPF kernels) runs in
    // probe before the device registers (`driver.rs`), as in `vc4_hvs_bind`: no flush
    // writes it, because two CRTCs flushing in parallel could scan PPF kernels that are
    // not uploaded yet.

    // The register reads vc4's flush does not have are made only under `verbose`.
    let diag_reads = crate::verbose::enabled();
    // Diagnostic: this LACT read must come before `atomic_flush` below, whose
    // `install_dlist_pointer` writes this commit's `swap_dlist_off` to LPTRS, so that it
    // is compared with the previous commit's install (`DLIST_STALE_LATCH_COUNT`).
    let lact = if diag_reads {
        crate::mirror::pigra_hvs::channel::read_dl(&bank, stepping, ch)
    } else {
        None
    };
    let last_installed = LAST_INSTALLED_DLIST_OFF[ch].load(Ordering::Relaxed);

    let mut slices: [&[u32]; PIGRA_MAX_PLANES_PER_CRTC] = [&[]; PIGRA_MAX_PLANES_PER_CRTC];
    for ((dst, words), l) in slices
        .iter_mut()
        .zip(sc.words.iter())
        .zip(sc.layout.iter())
        .take(n_planes)
    {
        // `compute_plane_dlist` never reports more words than its buffer holds (it
        // returns `Overflow` instead); the fallback keeps this panic-free, and the length
        // check after `atomic_flush` would catch a short slice.
        *dst = words.get(..l.count as usize).unwrap_or(&[]);
    }
    let inputs = crate::mirror::pigra_hvs::FlushInputs {
        plane_dlists: &slices[..n_planes],
        channel: ch,
        bg_color: crate::mirror::pigra_hvs::Argb64Color(if ABLATION_BGND_MARKER {
            ABLATION_BGND_MARKER_ARGB64
        } else {
            bg_argb64
        }),
        enable_bg_fill: needs_bg_fill || ABLATION_BGND_MARKER,
        stepping,
    };
    // `vc4_state->mm->dlist_programmed = true` (vc4_hvs.c:1705), set before the LPTRS
    // write below, so a retire can only over-estimate the hardware's use of the range
    // (stale instead of free now), never under-estimate it.
    crate::plane_alloc::dlist_mark_programmed(dlist_id);
    // `hvs->bg_fill[channel] = enable_bg_fill` (vc4_hvs.c:1897), before the LPTRS write
    // (:1921-1924), which `atomic_flush` ends with: an end-of-frame interrupt that
    // follows the latch of this list must find this list's value. `ABLATION_BGND_MARKER`
    // is part of it: the interrupt rewrites BGENB from this flag every frame.
    BG_FILL_WANTED[ch].store(inputs.enable_bg_fill, Ordering::Release);
    // The mirror rejects only what the checks above already exclude (bad channel, a dlist
    // over the HVS RAM capacity), so a failure here means that caller and mirror
    // disagree: report EIO, not the EINVAL of the argument validation.
    match crate::mirror::pigra_hvs::atomic_flush(&bank, &inputs, swap_dlist_off) {
        Ok(written) if written == region.len => {}
        Ok(_) => {
            // Unreachable: `total == region.len` was checked above from the same counts.
            // Counted all the same.
            DLIST_WRITTEN_MISMATCH.fetch_add(1, Ordering::Relaxed);
            use kernel::error::code::EIO;
            return EIO.to_errno();
        }
        Err(_) => {
            use kernel::error::code::EIO;
            return EIO.to_errno();
        }
    }

    // Diagnostic: compare this commit's words with the previous commit's (see
    // `DLIST_CONTENT_WORDS`). Channel 0 only, and only the first `DLIST_CONTENT_WORDS`
    // words.
    if ch == 0 {
        let prev_len = DLIST_PREV_LEN.load(Ordering::Relaxed);
        let mut total: usize = 0;
        let mut mask: u64 = 0;
        for plane in &slices[..n_planes] {
            for &w in plane.iter() {
                if total < DLIST_CONTENT_WORDS {
                    let p = DLIST_PREV_WORDS[total].swap(w, Ordering::Relaxed);
                    if p != w {
                        mask |= 1u64 << total;
                    }
                }
                total += 1;
            }
        }
        if prev_len == u32::MAX || prev_len != total as u32 {
            if prev_len != u32::MAX {
                DLIST_LEN_CHANGE_COUNT.fetch_add(1, Ordering::Relaxed);
            }
            DLIST_PREV_LEN.store(total as u32, Ordering::Relaxed);
        } else {
            let mut k = 0;
            loop {
                if k == DLIST_CHANGE_MASKS.len() {
                    DLIST_MASK_OVERFLOW.fetch_add(1, Ordering::Relaxed);
                    break;
                }
                if DLIST_CHANGE_MASK_COUNTS[k].load(Ordering::Relaxed) == 0 {
                    DLIST_CHANGE_MASKS[k].store(mask, Ordering::Relaxed);
                    DLIST_CHANGE_MASK_COUNTS[k].store(1, Ordering::Relaxed);
                    break;
                }
                if DLIST_CHANGE_MASKS[k].load(Ordering::Relaxed) == mask {
                    DLIST_CHANGE_MASK_COUNTS[k].fetch_add(1, Ordering::Relaxed);
                    break;
                }
                k += 1;
            }
        }
    }

    // Diagnostic: count this commit's plane count on every successful flush. It stands
    // before the `ABLATE_FLUSH_ADDITIONS` return below, so that build keeps the
    // histogram.
    PLANE_COUNT_HIST[n_planes].fetch_add(1, Ordering::Relaxed);

    // Diagnostic: record which planes were left when this commit's `n` is below the
    // channel's running maximum (`PLANE_COUNT_MAX_SEEN`). `fetch_max` returns the
    // previous maximum. The common path is this one `fetch_max` and a comparison; the
    // walk over `descs[]` runs only on an event.
    let prev_max_n = PLANE_COUNT_MAX_SEEN[ch].fetch_max(n, Ordering::Relaxed);
    if n < prev_max_n {
        // The commit number of the diagnostic line below: a nested `static` is in scope
        // in the whole enclosing block.
        let event_commit = FLUSH_DIAG_COUNT.load(Ordering::Relaxed);
        let ring_idx = (PLANE_COUNT_EVENT_HEAD.fetch_add(1, Ordering::Relaxed) as usize)
            % PLANE_COUNT_EVENT_RING;
        PLANE_COUNT_EVENT_TOTAL.fetch_add(1, Ordering::Relaxed);
        PLANE_COUNT_EVENT_COMMIT[ring_idx].store(event_commit, Ordering::Relaxed);
        PLANE_COUNT_EVENT_CHANNEL[ring_idx].store(ch as u32, Ordering::Relaxed);
        PLANE_COUNT_EVENT_N[ring_idx].store(n, Ordering::Relaxed);
        for p in 0..PIGRA_MAX_PLANES_PER_CRTC {
            let (plane_val, fourcc_val) = if p < n_planes {
                // SAFETY: p < n; caller contract on `descs`.
                let d = unsafe { &*descs.add(p) };
                (d.plane_idx, d.fourcc)
            } else {
                (u32::MAX, u32::MAX)
            };
            PLANE_COUNT_EVENT_PLANE[ring_idx][p].store(plane_val, Ordering::Relaxed);
            PLANE_COUNT_EVENT_FOURCC[ring_idx][p].store(fourcc_val, Ordering::Relaxed);
        }
    }

    // Publish the committed dlist head for the flip-done gate:
    // `vc4_crtc->current_dlist = vc4_state->mm->mm_node.start` (vc4_hvs.c:1743). The IRQ
    // handler compares it with `SCALER6_DISPX_DL.LACT` before it sends the pending flip
    // event (vc4_crtc.c:867-868).
    COMMITTED_DLIST_DWORDS[ch].store(swap_dlist_off, Ordering::Release);

    // Diagnostic: judge the LACT read taken above. `last_installed == u32::MAX` means no
    // earlier commit on this channel, so the first commit never counts as a mismatch.
    if let Some(lact) = lact.filter(|&l| last_installed != u32::MAX && l != last_installed) {
        DLIST_STALE_LATCH_COUNT.fetch_add(1, Ordering::Relaxed);
        // `FLUSH_DIAG_COUNT` as in the plane-count event above.
        let event_commit = FLUSH_DIAG_COUNT.load(Ordering::Relaxed);
        let ring_idx = (DLIST_STALE_LATCH_EVENT_HEAD.fetch_add(1, Ordering::Relaxed) as usize)
            % PLANE_COUNT_EVENT_RING;
        DLIST_STALE_LATCH_EVENT_TOTAL.fetch_add(1, Ordering::Relaxed);
        DLIST_STALE_LATCH_EVENT_COMMIT[ring_idx].store(event_commit, Ordering::Relaxed);
        DLIST_STALE_LATCH_EVENT_CHANNEL[ring_idx].store(ch as u32, Ordering::Relaxed);
        DLIST_STALE_LATCH_EVENT_EXPECTED[ring_idx].store(last_installed, Ordering::Relaxed);
        DLIST_STALE_LATCH_EVENT_ACTUAL[ring_idx].store(lact, Ordering::Relaxed);
    }
    // The list this one replaces is stamped `FRCNT + 1` when its CRTC state is destroyed
    // (`pigra_drm_dlist_retire`, vc4_hvs.c:1156-1194) and freed by the sweep, not here.
    LAST_INSTALLED_DLIST_OFF[ch].store(swap_dlist_off, Ordering::Relaxed);

    // Diagnostic knob: skip everything after the hardware flush.
    if ABLATE_FLUSH_ADDITIONS {
        return 0;
    }

    // 7b. Publish the LIVE_* records for async_check / async_update, keyed by plane
    //     index. The prefix sum of the counts gives each desc's start dword in the list.
    //     A plane's record names the channel of the last flush that composed it; this
    //     channel then withdraws every record it owns but did not publish, so the async
    //     paths fail closed for absent planes, whatever order the two CRTCs flush in.
    LIVE_REGION_BASE_DWORDS[ch].store(swap_dlist_off, Ordering::Release);
    let chv = ch as u32;
    let mut published: u32 = 0;
    let mut cursor: u32 = 0;
    for i in 0..n_planes {
        // SAFETY: i < n; caller contract on `descs`.
        let desc = unsafe { &*descs.add(i) };
        // Validated < PIGRA_NUM_PLANE_OBJS by `pigra_drm_flush_planes` 2b.
        let p = desc.plane_idx as usize;
        let l = sc.layout[i];
        LIVE_START_DWORDS[p].store(cursor, Ordering::Release);
        LIVE_DLIST_COUNT[p].store(l.count, Ordering::Release);
        LIVE_POS0_OFFSET[p].store(l.pos0, Ordering::Release);
        LIVE_POS2_OFFSET[p].store(l.pos2, Ordering::Release);
        LIVE_PTR0_OFFSET[p].store(l.ptr0, Ordering::Release);
        LIVE_WORDS_SEQ[p].store(l.seq, Ordering::Release);
        LIVE_CH[p].store(chv, Ordering::Release);
        let last = LIVE_LAST_CH[p].swap(chv, Ordering::AcqRel);
        if last != LIVE_CH_NONE && last != chv {
            PLANE_CHANNEL_MOVES.fetch_add(1, Ordering::Relaxed);
        }
        LIVE_PRESENT[p].store(1, Ordering::Release);
        published |= 1u32 << p;
        cursor = cursor.saturating_add(l.count);
    }
    live_withdraw(chv, published);

    // 7c. Rate-limited diagnostic lines under `verbose`, from one readback pass after
    //     the flush. Nothing outside the block reads the counters it updates.
    //
    //     Under `verbose` `read_error_regs` (the BAD_* registers exist on C0 only;
    //     HANDLE_ERROR, FETCH_STATUS and FETCHER_STATUS on both steppings) runs on every
    //     flush, so the HANDLE_ERROR check below does not depend on the rate limit.
    static FLUSH_DIAG_COUNT: core::sync::atomic::AtomicU32 =
        core::sync::atomic::AtomicU32::new(0);
    let diag_count = FLUSH_DIAG_COUNT.fetch_add(1, Ordering::AcqRel);
    if !diag_reads {
        return 0;
    }
    let errs = crate::mirror::pigra_hvs::read_error_regs(&bank, stepping);
    if diag_count < 5 || diag_count.is_multiple_of(60) {
        // Words 0 and 3 of the bottom plane's list; 0 when the list has no
        // plane or fewer words.
        let dlist_w0 = slices[0].first().copied().unwrap_or(0);
        let dlist_w3 = slices[0].get(3).copied().unwrap_or(0);
        let lptrs_off = match stepping {
            Stepping::C0 => crate::pigra_regs::hvs::scaler6_dispx_lptrs_c0(ch),
            Stepping::D0 => crate::pigra_regs::hvs::scaler6_dispx_lptrs_d0(ch),
        };
        let lptrs_readback = bank.read32(lptrs_off);
        // The value `install_dlist_pointer` wrote to this register earlier in this call
        // (`LPTRS_MISMATCH_COUNT`).
        let lptrs_expected = crate::pigra_regs::hvs::pack_lptrs(swap_dlist_off);
        if lptrs_readback != lptrs_expected {
            LPTRS_MISMATCH_COUNT.fetch_add(1, Ordering::Relaxed);
            LPTRS_LAST_MISMATCH_EXPECTED.store(lptrs_expected, Ordering::Relaxed);
            LPTRS_LAST_MISMATCH_ACTUAL.store(lptrs_readback, Ordering::Relaxed);
        }
        let cob_off = match stepping {
            Stepping::C0 => crate::pigra_regs::hvs::scaler6_dispx_cob_c0(ch),
            Stepping::D0 => crate::pigra_regs::hvs::scaler6_dispx_cob_d0(ch),
        };
        let cob_raw = bank.read32(cob_off);
        let cob_base = cob_raw & 0xFFFF;
        let cob_top = (cob_raw >> 16) & 0xFFFF;
        kernel::pr_info!(
            "pigra-drm: flush_planes #{} ch={}: n={} total_words={} swap_dlist_off={} lptrs_off=0x{:x} lptrs_readback=0x{:x} dlist_w0=0x{:x} dlist_w3=0x{:x} cob_base={} cob_top={} handle_error=0x{:x} upm_fresh={} upm_reuse={} gate_defer={} lptrs_mismatch={} lptrs_bad_exp=0x{:x} lptrs_bad_act=0x{:x} stale_latch={}\n",
            diag_count,
            ch,
            n,
            total,
            swap_dlist_off,
            lptrs_off,
            lptrs_readback,
            dlist_w0,
            dlist_w3,
            cob_base,
            cob_top,
            errs.handle_error,
            UPM_DIAG_FRESH.load(Ordering::Acquire),
            UPM_DIAG_REUSE.load(Ordering::Acquire),
            GATE_DIAG_DEFER.load(Ordering::Acquire),
            LPTRS_MISMATCH_COUNT.load(Ordering::Relaxed),
            LPTRS_LAST_MISMATCH_EXPECTED.load(Ordering::Relaxed),
            LPTRS_LAST_MISMATCH_ACTUAL.load(Ordering::Relaxed),
            DLIST_STALE_LATCH_COUNT.load(Ordering::Relaxed),
        );
        // The plane-count histogram, which counts every commit; only this report is
        // rate-limited.
        let plane_hist: [u64; PIGRA_MAX_PLANES_PER_CRTC + 1] =
            core::array::from_fn(|i| PLANE_COUNT_HIST[i].load(Ordering::Relaxed));
        kernel::pr_info!(
            "pigra-drm: flush_planes #{} ch={}: plane_hist={:?}\n",
            diag_count,
            ch,
            plane_hist,
        );

        // The low-plane-count events recorded since the last diagnostic printed; a clean
        // run prints nothing.
        let (first, end) = unprinted_events(&PLANE_COUNT_EVENT_TOTAL, &PLANE_COUNT_EVENT_PRINTED);
        for seq in first..end {
            let idx = seq as usize % PLANE_COUNT_EVENT_RING;
            let ev_commit = PLANE_COUNT_EVENT_COMMIT[idx].load(Ordering::Relaxed);
            let ev_ch = PLANE_COUNT_EVENT_CHANNEL[idx].load(Ordering::Relaxed);
            let ev_n = PLANE_COUNT_EVENT_N[idx].load(Ordering::Relaxed);
            let ev_planes: [u32; PIGRA_MAX_PLANES_PER_CRTC] = core::array::from_fn(|p| {
                PLANE_COUNT_EVENT_PLANE[idx][p].load(Ordering::Relaxed)
            });
            let ev_fourccs: [u32; PIGRA_MAX_PLANES_PER_CRTC] = core::array::from_fn(|p| {
                PLANE_COUNT_EVENT_FOURCC[idx][p].load(Ordering::Relaxed)
            });
            kernel::pr_info!(
                "pigra-drm: plane_count_event commit={} ch={} n={} planes={:?} fourccs={:x?}\n",
                ev_commit,
                ev_ch,
                ev_n,
                ev_planes,
                ev_fourccs,
            );
        }

        // The stale-latch events recorded since the last diagnostic printed.
        let (first, end) =
            unprinted_events(&DLIST_STALE_LATCH_EVENT_TOTAL, &DLIST_STALE_LATCH_EVENT_PRINTED);
        for seq in first..end {
            let idx = seq as usize % PLANE_COUNT_EVENT_RING;
            kernel::pr_info!(
                "pigra-drm: stale_latch_event commit={} ch={} expected=0x{:x} actual=0x{:x}\n",
                DLIST_STALE_LATCH_EVENT_COMMIT[idx].load(Ordering::Relaxed),
                DLIST_STALE_LATCH_EVENT_CHANNEL[idx].load(Ordering::Relaxed),
                DLIST_STALE_LATCH_EVENT_EXPECTED[idx].load(Ordering::Relaxed),
                DLIST_STALE_LATCH_EVENT_ACTUAL[idx].load(Ordering::Relaxed),
            );
        }
    }

    // 7d. HANDLE_ERROR must stay zero. Rate-limited apart from the diagnostic line, so a
    //     non-zero value is visible late in a run too: the first 5 occurrences, then every
    //     300th (about 5 s at 60 Hz).
    if errs.handle_error != 0 {
        static HANDLE_ERR_COUNT: core::sync::atomic::AtomicU32 =
            core::sync::atomic::AtomicU32::new(0);
        let ec = HANDLE_ERR_COUNT.fetch_add(1, Ordering::AcqRel);
        if ec < 5 || ec.is_multiple_of(300) {
            kernel::pr_warn!(
                "pigra-drm: flush_planes #{}: HANDLE_ERROR=0x{:x} fetcher_status=0x{:x} fetch_status=0x{:x} bad={:?}\n",
                diag_count,
                errs.handle_error,
                errs.fetcher_status,
                errs.fetch_status,
                errs.bad,
            );
        }
    }

    0
}

/// Why a plane `.atomic_check` (`plane_alloc::pigra_drm_plane_alloc`) refused a plane.
/// Upstream logs the matching points: plane dlist sizes (vc4_plane.c:2433,
/// vc4_hvs.c:1671-1682, `drm_dbg_driver`), format and tiling refusals in
/// `vc6_plane_mode_set` (vc4_plane.c:2135, :2231, `DRM_DEBUG_KMS`) and pool exhaustion
/// (vc4_plane.c:1136, :1153, :1225, :1241, logged by `plane_alloc`). The counts are on
/// the `hvs_dump` line `PLANE_CHECK_REJECTED`.
#[derive(Clone, Copy)]
pub(crate) enum CheckReject {
    NullDesc,
    DescInvalid,
    UpmExhausted,
    DlistOverflow,
    UnsupportedFormat,
    UnsupportedModifier,
    ZeroDimension,
    NoLbmSlot,
    LbmExhausted,
    FieldOverflow,
    SourceBelowChromaSample,
    TpzScaleTooLarge,
    HwRef,
}

/// Number of [`CheckReject`] variants; sizes [`PLANE_CHECK_REJECTS`].
pub(crate) const CHECK_REJECT_KINDS: usize = CheckReject::HwRef as usize + 1;

impl CheckReject {
    /// Every variant, in discriminant order, for `hvs_dump`.
    pub(crate) const ALL: [CheckReject; CHECK_REJECT_KINDS] = [
        CheckReject::NullDesc,
        CheckReject::DescInvalid,
        CheckReject::UpmExhausted,
        CheckReject::DlistOverflow,
        CheckReject::UnsupportedFormat,
        CheckReject::UnsupportedModifier,
        CheckReject::ZeroDimension,
        CheckReject::NoLbmSlot,
        CheckReject::LbmExhausted,
        CheckReject::FieldOverflow,
        CheckReject::SourceBelowChromaSample,
        CheckReject::TpzScaleTooLarge,
        CheckReject::HwRef,
    ];

    /// Reason text printed by `hvs_dump`.
    pub(crate) const fn name(self) -> &'static core::ffi::CStr {
        match self {
            CheckReject::NullDesc => c"null plane descriptor",
            CheckReject::DescInvalid => c"descriptor rejected (fourcc/modifier/plane index/geometry)",
            CheckReject::UpmExhausted => c"UPM handles or pool cannot place the prefetch buffer",
            CheckReject::DlistOverflow => c"plane dlist overflows the per-plane scratch buffer",
            CheckReject::UnsupportedFormat => c"format not in the HVS format table",
            CheckReject::UnsupportedModifier => c"modifier not supported for this format",
            CheckReject::ZeroDimension => c"zero source or CRTC dimension",
            CheckReject::NoLbmSlot => c"LBM needed on a plane without an LBM slot",
            CheckReject::LbmExhausted => c"LBM handles or pool cannot place the line buffer",
            CheckReject::FieldOverflow => c"dlist field overflow (value does not fit its bit field)",
            CheckReject::SourceBelowChromaSample => c"YUV source smaller than one chroma sample",
            CheckReject::TpzScaleTooLarge => c"downscale ratio exceeds the TPZ scale field",
            CheckReject::HwRef => c"plane state names a handle the allocator does not hold",
        }
    }
}

/// Per-reason count of plane-check refusals, printed by `hvs_dump`. Rises when a client
/// probes a configuration the plane cannot take, e.g. a TEST_ONLY commit with an
/// unsupported modifier or with more wide overlays than the UPM pool holds.
pub(crate) static PLANE_CHECK_REJECTS: [AtomicU32; CHECK_REJECT_KINDS] =
    [const { AtomicU32::new(0) }; CHECK_REJECT_KINDS];

// ---------------------------------------------------------------------------
// Async fast path.
//
// Mirrors vc4_plane_atomic_async_check / vc4_plane_atomic_async_update
// (vc4_plane.c:2587-2707). Called from the C plane helpers `.atomic_async_check` and
// `.atomic_async_update` (modeset_shim.c).
//
// The generic conditions (no modeset, a single plane in the commit, the same CRTC, no
// pending commit) are checked by `drm_atomic_helper_async_check`
// (drm_atomic_helper.c:2130-2179) before these entries run and are not repeated here.
// ---------------------------------------------------------------------------

/// Compute the old and the new plane dlist (with the UPM and LBM words of the states'
/// handles, so the comparison sees what the sync flush installed) and apply the
/// mirror's `async_compatible`.
///
/// Returns 0 to allow the update and -EINVAL otherwise, on which the DRM core falls back
/// to a sync commit, as in vc4 (vc4_plane.c:2661-2707).
///
/// The new state must name exactly the old state's handles. Upstream lets a `ptr0` with
/// a new UPM handle through and then frees the new state's UPM range while it is
/// scanned; here any handle change is a sync commit.
///
/// # Safety
///
/// Both `old_desc` and `new_desc` must be valid, non-null pointers to
/// `PigraPlaneDesc` for the duration of this call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_async_check(
    old_desc: *const PigraPlaneDesc,
    new_desc: *const PigraPlaneDesc,
) -> core::ffi::c_int {
    if old_desc.is_null() || new_desc.is_null() {
        return einval();
    }
    let stepping = match load_stepping() {
        Ok(s) => s,
        Err(_) => return einval(),
    };

    // SAFETY: caller guarantees both pointers reference live PigraPlaneDesc.
    let old_d = unsafe { &*old_desc };
    let new_d = unsafe { &*new_desc };

    // Same plane, same handles.
    if old_d.plane_idx != new_d.plane_idx || old_d.hw != new_d.hw {
        return einval();
    }
    let p = old_d.plane_idx as usize;
    if p >= PIGRA_NUM_PLANE_OBJS {
        return einval();
    }
    // The live record must be published, i.e. a flush must have composed the plane on some
    // channel; otherwise there is nothing to patch.
    if LIVE_PRESENT[p].load(Ordering::Acquire) == 0
        || LIVE_CH[p].load(Ordering::Acquire) as usize >= NUM_CHANNELS
    {
        return einval();
    }

    let mut old_inputs = match desc_to_inputs(old_d, stepping) {
        Ok(v) => v,
        Err(DescInvalid) => return einval(),
    };
    let mut new_inputs = match desc_to_inputs(new_d, stepping) {
        Ok(v) => v,
        Err(DescInvalid) => return einval(),
    };
    if crate::plane_alloc::fill_upm(&mut old_inputs, &old_d.hw).is_err()
        || crate::plane_alloc::fill_upm(&mut new_inputs, &new_d.hw).is_err()
    {
        return einval();
    }

    let mut old_buf = [0u32; DLIST_BUF_WORDS];
    let mut new_buf = [0u32; DLIST_BUF_WORDS];
    let mut old_state = match compute_plane_dlist(&old_inputs, &mut old_buf) {
        Ok(s) => s,
        Err(e) => return dlist_einval(e, old_d.modifier),
    };
    let mut new_state = match compute_plane_dlist(&new_inputs, &mut new_buf) {
        Ok(s) => s,
        Err(e) => return dlist_einval(e, new_d.modifier),
    };

    // The LBM base on both sides, so each dlist holds the LBM word the sync flush
    // installed. `async_compatible` compares the LBM sizes (`vc4_lbm_size`,
    // vc4_plane.c:2688) and skips the new state's LBM word (:2698-2699), as upstream; the
    // handle comparison above already keeps the LBM handle.
    if crate::plane_alloc::apply_lbm(&old_inputs, &mut old_state, &old_d.hw).is_err()
        || crate::plane_alloc::apply_lbm(&new_inputs, &mut new_state, &new_d.hw).is_err()
    {
        return einval();
    }

    // The recomputed old dlist must match the layout the last sync flush installed;
    // otherwise fall back to a sync commit.
    let live_count = LIVE_DLIST_COUNT[p].load(Ordering::Acquire);
    let live_pos0 = LIVE_POS0_OFFSET[p].load(Ordering::Acquire);
    let live_pos2 = LIVE_POS2_OFFSET[p].load(Ordering::Acquire);
    let live_ptr0 = LIVE_PTR0_OFFSET[p].load(Ordering::Acquire);
    if old_state.dlist_count != live_count
        || new_state.dlist_count != live_count
        || old_state.pos0_offset != live_pos0
        || old_state.pos2_offset != live_pos2
        || old_state.ptr0_offset[0] != live_ptr0
    {
        return einval();
    }

    if crate::mirror::pigra_hvs::async_compatible(
        &old_inputs,
        &old_state,
        &new_inputs,
        &new_state,
    ) {
        0
    } else {
        einval()
    }
}

/// `vc4_plane_atomic_async_update` (vc4_plane.c:2587-2659) after the C side copied the
/// async state's fields into `plane->state`. Copies the three async words (pos0, pos2,
/// ptr0[0], at `plane->state`'s offsets) and the background half from `new_words`, the
/// words the async state's full check built (`pigra_plane_atomic_check`, which
/// `drm_atomic_helper_check_planes` runs before `.atomic_async_check`), into `cur`,
/// `plane->state`'s words (:2637-2645). Then writes them into the live list (:2651-2656)
/// where it holds `cur`'s build (`LIVE_WORDS_SEQ`). As upstream it copies and rebuilds
/// nothing after the C side swapped the fb, so it cannot fail on a valid call and
/// `plane->state`'s words always follow its fields. A live list that holds another
/// build, or no live list, is left to the next flush, which copies `cur`.
///
/// Returns 0, or -EINVAL for arguments no C caller passes (null, an
/// out-of-range plane or channel); nothing is written then.
///
/// # Safety
///
/// `cur` must be `plane->state`'s words and `new_words` the async new state's,
/// both valid for the call, with the plane's modeset lock held (the async
/// commit); `plane_idx` = `drm_plane_index(plane)`, `channel` = the instance
/// of `plane->state->crtc`. Process context.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_async_update(
    plane_idx: u32,
    channel: u32,
    cur: *mut PigraPlaneWords,
    new_words: *const PigraPlaneWords,
) -> core::ffi::c_int {
    let p = plane_idx as usize;
    let ch = channel as usize;
    if cur.is_null() || new_words.is_null() || p >= PIGRA_NUM_PLANE_OBJS || ch >= NUM_CHANNELS {
        return einval();
    }
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);

    // The copy and the live write happen together under the channel's flush
    // mutex, so a flush never copies half of the words and never publishes a
    // list between the record reads and the writes.
    let patched = FLUSH_SCRATCH.with(ch, |_| {
        // SAFETY: caller contract; every other writer or reader of these
        // words takes this mutex, held here.
        let (w, new) = unsafe { (&mut *cur, &*new_words) };
        let offsets = [w.pos0, w.pos2, w.ptr0[0]];
        for &off in &offsets {
            if let (Some(d), Some(&s)) = (w.dlist.get_mut(off as usize), new.dlist.get(off as usize))
            {
                *d = s;
            }
        }
        w.needs_bg_fill = new.needs_bg_fill;

        let region = LIVE_REGION_BASE_DWORDS[ch].load(Ordering::Acquire);
        if base.is_null()
            || region == u32::MAX
            || LIVE_PRESENT[p].load(Ordering::Acquire) == 0
            || LIVE_CH[p].load(Ordering::Acquire) != channel
            || LIVE_WORDS_SEQ[p].load(Ordering::Acquire) != w.seq
        {
            return None;
        }
        let start = LIVE_START_DWORDS[p].load(Ordering::Acquire);
        let bank = hvs_bank(base);
        crate::mirror::pigra_hvs::async_patch_live(&bank, region, start, &w.dlist, offsets);
        Some((region, start, offsets))
    });

    // Rate-limited diagnostic under `verbose`: the first 3, then every 300th.
    static ASYNC_UPDATE_COUNT: core::sync::atomic::AtomicU32 =
        core::sync::atomic::AtomicU32::new(0);
    if let Some((region, start, offsets)) = patched {
        let c = ASYNC_UPDATE_COUNT.fetch_add(1, Ordering::AcqRel);
        if c < 3 || c.is_multiple_of(300) {
            pr_verbose!(
                "pigra-drm: async_update #{}: plane={} ch={} region={} start={} pos0={} pos2={} ptr0={}\n",
                c,
                p,
                ch,
                region,
                start,
                offsets[0],
                offsets[1],
                offsets[2],
            );
        }
    }

    0
}

// ---------------------------------------------------------------------------
// Async page flip, the words. vc4's `.page_flip` hook (`vc4_page_flip`,
// vc4_crtc.c:1108-1125) completes an async flip with `vc4_plane_async_set_fb`
// (vc4_crtc.c:940, vc4_plane.c:2534-2585), which rewrites PTR0/PTR1 of the primary's
// current list. The C side (modeset_shim.c `pigra_crtc_page_flip`) owns the flip state,
// the producer fence and the event; these two entries own the words, computed at the
// ioctl and written when the fence has signalled.
// ---------------------------------------------------------------------------

/// [`pigra_drm_async_flip_commit`]: the primary's words are no longer the build the
/// patch was computed against, because a commit checked the plane again since the ioctl
/// and built its words from `plane->state->fb`, which already names the flip's fb or a
/// later one. The stored words are left alone; the live list gets the pairs only while
/// it still scans the prepared build. Positive, so no errno collides with it;
/// `PIGRA_ASYNC_FLIP_SUPERSEDED` in modeset_shim.c.
pub(crate) const ASYNC_FLIP_SUPERSEDED: core::ffi::c_int = 1;

/// [`pigra_drm_async_flip_commit`]: the pairs went into the stored words only, because
/// the live list does not hold that build (the next flush that composes the plane copies
/// them). 0 means that the live list was written too. Counted apart
/// (`ASYNC_FLIPS_STORED`); `PIGRA_ASYNC_FLIP_STORED` in modeset_shim.c.
pub(crate) const ASYNC_FLIP_STORED: core::ffi::c_int = 2;

/// Build the words an async page flip of plane `old_desc.plane_idx` to the
/// framebuffer of `new_desc` writes, into `*patch`.
///
/// Both descriptors are the same plane state, `new_desc` with the new fb's fields. The
/// plane's current words are its stored words (`old_desc.words`), which every flush
/// composing it copies; the list recomputed from `old_desc` must equal them, or the
/// patch would rewrite words other than the ones on screen. `vc4_plane_async_set_fb`'s
/// rewrite ([`page_flip_to`]) must turn them into `new_desc`'s list word for word. That
/// holds for a buffer at another address with the same pitch, modifier and size;
/// anything else is refused, where upstream patches plane 0's address over the old
/// layout (vc4_plane.c:2552-2565). The patch holds the pointer pair of every memory
/// plane (upstream: plane 0 only).
///
/// Returns 0, or -EINVAL (not a pure pointer flip, no stored words, a bad
/// descriptor), with `*patch` untouched.
///
/// # Safety
///
/// `old_desc` and `new_desc` must be valid for reads and `patch` for a write of
/// one `PigraAsyncFlipPatch`, for the duration of the call; `old_desc.words`
/// must be the current primary state's words, with the primary's modeset
/// lock held (`drm_plane.c:1462`), so no async writer changes them meanwhile.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_drm_async_flip_prepare(
    old_desc: *const PigraPlaneDesc,
    new_desc: *const PigraPlaneDesc,
    channel: u32,
    patch: *mut PigraAsyncFlipPatch,
) -> core::ffi::c_int {
    if old_desc.is_null() || new_desc.is_null() || patch.is_null() {
        return einval();
    }
    if channel as usize >= NUM_CHANNELS {
        return einval();
    }
    let stepping = match load_stepping() {
        Ok(s) => s,
        Err(_) => return einval(),
    };
    // SAFETY: caller guarantees both pointers reference live PigraPlaneDesc.
    let (old_d, new_d) = unsafe { (&*old_desc, &*new_desc) };
    if old_d.plane_idx != new_d.plane_idx || old_d.hw != new_d.hw {
        return einval();
    }
    let p = old_d.plane_idx as usize;
    if p >= PIGRA_NUM_PLANE_OBJS {
        return einval();
    }
    // SAFETY: caller contract: the current state's words, stable under the primary's
    // lock.
    let Some(stored) = (unsafe { old_d.words.as_ref() }) else {
        return einval();
    };
    match async_flip_words(old_d, new_d, stored, channel, p, stepping) {
        Ok(out) => {
            // SAFETY: caller guarantees `patch` is valid for one write.
            unsafe { patch.write(out) };
            0
        }
        Err(rc) => rc,
    }
}

/// The body of [`pigra_drm_async_flip_prepare`].
fn async_flip_words(
    old_d: &PigraPlaneDesc,
    new_d: &PigraPlaneDesc,
    stored: &PigraPlaneWords,
    channel: u32,
    p: usize,
    stepping: Stepping,
) -> Result<PigraAsyncFlipPatch, core::ffi::c_int> {
    if stored.seq == 0 {
        return Err(einval());
    }
    let mut old_inputs = desc_to_inputs(old_d, stepping).map_err(|_| einval())?;
    let mut new_inputs = desc_to_inputs(new_d, stepping).map_err(|_| einval())?;
    if crate::plane_alloc::fill_upm(&mut old_inputs, &old_d.hw).is_err()
        || crate::plane_alloc::fill_upm(&mut new_inputs, &new_d.hw).is_err()
    {
        return Err(einval());
    }
    let mut old_buf = [0u32; DLIST_BUF_WORDS];
    let mut new_buf = [0u32; DLIST_BUF_WORDS];
    let mut cur = compute_plane_dlist(&old_inputs, &mut old_buf)
        .map_err(|e| dlist_einval(e, old_d.modifier))?;
    let mut next = compute_plane_dlist(&new_inputs, &mut new_buf)
        .map_err(|e| dlist_einval(e, new_d.modifier))?;
    if crate::plane_alloc::apply_lbm(&old_inputs, &mut cur, &old_d.hw).is_err()
        || crate::plane_alloc::apply_lbm(&new_inputs, &mut next, &new_d.hw).is_err()
    {
        return Err(einval());
    }
    // `cur` is the plane's list as the flush copies it from the stored words.
    let n = cur.dlist_count as usize;
    if cur.dlist_count != stored.count
        || cur.pos0_offset != stored.pos0
        || cur.pos2_offset != stored.pos2
        || cur.ptr0_offset != stored.ptr0
        || cur.dlist.get(..n) != stored.dlist.get(..n)
    {
        return Err(einval());
    }
    if !page_flip_to(&mut cur, &next) {
        return Err(einval());
    }

    let mut out = PigraAsyncFlipPatch {
        plane_idx: p as u32,
        channel,
        seq: stored.seq,
        n: 0,
        offset: [0; ASYNC_FLIP_PTR_PLANES],
        ptr0: [0; ASYNC_FLIP_PTR_PLANES],
        ptr1: [0; ASYNC_FLIP_PTR_PLANES],
    };
    for plane in 0..ASYNC_FLIP_PTR_PLANES {
        if ptr_paddr(&cur, plane).is_none() {
            continue;
        }
        let idx = cur.ptr0_offset[plane] as usize;
        let (Some(&w0), Some(&w1)) = (cur.dlist.get(idx), cur.dlist.get(idx + 1)) else {
            return Err(einval());
        };
        let k = out.n as usize;
        out.offset[k] = idx as u32;
        out.ptr0[k] = w0;
        out.ptr1[k] = w1;
        out.n += 1;
    }
    if out.n == 0 {
        return Err(einval());
    }
    Ok(out)
}

/// Complete an async page flip's words (deviation DEV-86): write its pointer pairs into
/// the primary's stored words, as `vc4_plane_async_set_fb`'s VC6 arm rewrites
/// `vc4_state->dlist` (vc4_plane.c:2561, :2565), and, where the channel's live list holds
/// those words (`LIVE_WORDS_SEQ`), into the list as well, its `writel`s (:2560, :2564),
/// one pair per memory plane.
///
/// If `words` were rebuilt since [`pigra_drm_async_flip_prepare`] (`seq`), the stored
/// words are left alone and [`ASYNC_FLIP_SUPERSEDED`] is returned. The live list still
/// gets the pairs while it scans the prepared build: the flush of the commit that
/// rebuilt them has not landed, and the event this flip sends lets the client reuse the
/// old buffer.
///
/// A flush since the ioctl that did not check the primary again composed its stored
/// words, i.e. the old buffer (vc4 reuses the plane's last words the same way), so the
/// pairs belong into that flush's list, which `LIVE_*` then names. Runs under the
/// channel's `FLUSH_SCRATCH`, so no flush copies the words or publishes a list between
/// the check and the writes.
///
/// Returns 0 (stored and live list written), [`ASYNC_FLIP_STORED`],
/// [`ASYNC_FLIP_SUPERSEDED`], -ENODEV (no HVS mapping) or -EINVAL (a
/// malformed patch).
///
/// # Safety
///
/// `patch` must be valid for one read of a `PigraAsyncFlipPatch` that
/// [`pigra_drm_async_flip_prepare`] filled; `words` must be the primary's
/// current state's words, with the primary's modeset lock held for the call
/// (`plane->state` cannot be swapped and freed meanwhile). Process context,
/// inside the C side's hardware gate (`pigra_drm_hw_enter`), which keeps
/// `HVS_BANK_BASE` mapped for the call.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_drm_async_flip_commit(
    patch: *const PigraAsyncFlipPatch,
    words: *mut PigraPlaneWords,
) -> core::ffi::c_int {
    use kernel::error::code::ENODEV;

    if patch.is_null() || words.is_null() {
        return einval();
    }
    // SAFETY: caller guarantees `patch` is valid for one read.
    let pt = unsafe { *patch };
    let ch = pt.channel as usize;
    let p = pt.plane_idx as usize;
    let n = pt.n as usize;
    if ch >= NUM_CHANNELS || p >= PIGRA_NUM_PLANE_OBJS || n > ASYNC_FLIP_PTR_PLANES {
        return einval();
    }
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return ENODEV.to_errno();
    }
    let pairs = || pt.offset.iter().zip(pt.ptr0.iter()).zip(pt.ptr1.iter()).take(n);
    FLUSH_SCRATCH.with(ch, |_| {
        // Write the pairs into the live list iff it holds build `seq` of this
        // plane on this channel, every pair inside the plane's live words.
        let write_live = |seq: u32| -> bool {
            let region = LIVE_REGION_BASE_DWORDS[ch].load(Ordering::Acquire);
            let count = LIVE_DLIST_COUNT[p].load(Ordering::Acquire) as usize;
            if region == u32::MAX
                || LIVE_PRESENT[p].load(Ordering::Acquire) == 0
                || LIVE_CH[p].load(Ordering::Acquire) != pt.channel
                || LIVE_WORDS_SEQ[p].load(Ordering::Acquire) != seq
                || pt.offset[..n].iter().any(|&off| off as usize + 1 >= count)
            {
                return false;
            }
            let start = LIVE_START_DWORDS[p].load(Ordering::Acquire);
            let bank = hvs_bank(base);
            for ((&off, &w0), &w1) in pairs() {
                async_set_fb_live(&bank, region, start, off, w0, w1);
            }
            true
        };
        // SAFETY: caller contract (current state, primary lock held); the
        // flush and the other async writer take this mutex, held here.
        let w = unsafe { &mut *words };
        if w.seq != pt.seq {
            write_live(pt.seq);
            return ASYNC_FLIP_SUPERSEDED;
        }
        // Every pair inside the stored list before the first write.
        if pt.offset[..n].iter().any(|&off| off as usize + 1 >= w.count as usize) {
            return einval();
        }
        for ((&off, &w0), &w1) in pairs() {
            if let Some(pair) = w.dlist.get_mut(off as usize..off as usize + 2) {
                pair[0] = w0;
                pair[1] = w1;
            }
        }
        if write_live(w.seq) {
            0
        } else {
            // The live list does not hold these words: the next flush
            // composing the plane copies the rewritten ones.
            ASYNC_FLIP_STORED
        }
    })
}

// ---------------------------------------------------------------------------
// HVS per-channel EOF interrupt.
//
// Called by the `pigra_drm_hvs_eof_ch{0,1}_thunk` handlers in `modeset_shim.c`, one line
// per channel (`platform_get_irq_byname(pdev, "chN-eof")` and `devm_request_irq`, as
// vc4_hvs.c:2801-2824). Upstream sets or clears `SCALER6_DISPX_CTRL1.BGENB` from the
// `bg_fill[channel]` flag of atomic_flush (vc4_hvs.c:2076-2101); here
// `pigra_hvs::handle_eof_irq` does it from the channel's `BG_FILL_WANTED` cell. Then, as
// upstream (:2099), it starts the sweep of the stale dlists
// (`plane_alloc::schedule_dlist_sweep`).
//
// deviation DEV-16: `vc4_hvs_irq_enable_eof` / `_clear_eof` (vc4_hvs.c:1021-1085) switch
// the line with `enable_irq` / `disable_irq_nosync` as dlist entries go stale and are
// freed, so upstream takes EOF interrupts only while it has stale entries. The C shim
// enables each channel's line once, at the first `enable_vblank` of its pipe
// (`pigra_drm_hvs_eof_arm`), and leaves it enabled for the bind: one interrupt per frame
// of a lit channel.
// ---------------------------------------------------------------------------

/// `enum irqreturn` values (`<linux/irqreturn.h>`), as in `irq_handler.rs`, but `c_int`,
/// the return type modeset_shim.c declares for the EOF handler.
const EOF_IRQ_NONE: core::ffi::c_int = 0;
const EOF_IRQ_HANDLED: core::ffi::c_int = 1;

/// SCALER6 per-channel EOF interrupt, called from `pigra_drm_hvs_eof_ch{0,1}_thunk` in
/// `modeset_shim.c`.
///
/// Returns `IRQ_NONE` (0) when the HVS bank or the stepping is unset or the channel is
/// out of range. Otherwise runs `pigra_hvs::handle_eof_irq` with the channel's
/// `BG_FILL_WANTED`, queues the dlist sweep if a list is stale and returns
/// `IRQ_HANDLED` (1).
///
/// # Safety
///
/// Not an `unsafe fn`: `channel` is bounds-checked and no pointer crosses the ABI. The
/// contract is the context. Call only from the `pigra_drm_hvs_eof_ch{0,1}_thunk` IRQ
/// handlers (modeset_shim.c), in hard-IRQ context, on the channel's EOF line; nothing
/// here may sleep. The body read-modify-writes `SCALER6_DISPX_CTRL1` through
/// `HVS_BANK_BASE`, which must name a live HVS mapping for the whole call. The EOF line
/// is requested with `devm_request_irq`, so devres frees it after `PinnedDrop` has
/// nulled `HVS_BANK_BASE`, unlike the PV vblank line, which is freed first. The null
/// check on that load therefore protects against a late interrupt and must stay.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hvs_eof_irq_ch(channel: u32) -> core::ffi::c_int {
    let ch = channel as usize;
    if ch >= NUM_CHANNELS {
        return EOF_IRQ_NONE;
    }
    // Diagnostic knob: acknowledge only, no BGENB write. HANDLED, so that the line does
    // not count as spurious.
    if ABLATE_FLUSH_ADDITIONS {
        crate::plane_alloc::schedule_dlist_sweep();
        return EOF_IRQ_HANDLED;
    }
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return EOF_IRQ_NONE;
    }
    let stepping = match load_stepping() {
        Ok(s) => s,
        Err(_) => return EOF_IRQ_NONE,
    };
    let bank = hvs_bank(base);
    // Diagnostic, under `verbose` only, as upstream's handler reads none of these: sample
    // the fetch and error status once per frame, channel 0 only. These registers are
    // global, with the same offsets on C0 and D0 (vc4_regs.h:576-578, :707-709).
    if ch == 0 && !crate::verbose::enabled() {
        // The next frame sampled must not be compared with a frame long past.
        EOF_PREV_FRCNT.store(u32::MAX, Ordering::Relaxed);
    } else if ch == 0 {
        eof_status_record(
            0,
            bank.read32(crate::pigra_regs::hvs::SCALER6_FETCHER_STATUS),
        );
        eof_status_record(1, bank.read32(crate::pigra_regs::hvs::SCALER6_FETCH_STATUS));
        eof_status_record(2, bank.read32(crate::pigra_regs::hvs::SCALER6_HANDLE_ERROR));
        // Diagnostic: classify the frame that just ended (two register reads).
        if let (Ok(status), Ok(ctrl0)) = (
            crate::mirror::pigra_hvs::channel::read_channel_status(&bank, stepping, 0),
            crate::mirror::pigra_hvs::channel::read_channel_ctrl0(&bank, stepping, 0),
        ) {
            let prev = EOF_PREV_FRCNT.swap(status.frame_count as u32, Ordering::Relaxed);
            let prev = if prev == u32::MAX { None } else { Some(prev as u8) };
            use crate::mirror::pigra_hvs::channel::{EofFrameClass, classify_eof_frame};
            let class = classify_eof_frame(&status, ctrl0.lines, prev);
            EOF_FRAME_CLASS_COUNTS[class.index()].fetch_add(1, Ordering::Relaxed);
            if class.is_anomaly() {
                let n = EOF_FRAME_CLASS_COUNTS[EofFrameClass::FrcntSkip.index()]
                    .load(Ordering::Relaxed)
                    + EOF_FRAME_CLASS_COUNTS[EofFrameClass::Short.index()].load(Ordering::Relaxed);
                let raw = bank.read32(crate::mirror::pigra_hvs::channel::status_reg(stepping, 0));
                EOF_ANOMALY_RING[(n.wrapping_sub(1) % 8) as usize].store(raw, Ordering::Relaxed);
            }
        }
    }
    let want = BG_FILL_WANTED[ch].load(Ordering::Acquire);
    // `EofResult` carries only `bg_fill_toggled`: there is no error to report, as in the
    // upstream handler (vc4_hvs.c:2090-2097).
    let eof = crate::crtc_colour::hvs_rmw_locked(|| {
        // Counter B: this EOF's update overlaps a modeset's `init_channel`.
        if CTRL1_MODESET_RMW_OPEN[ch].load(Ordering::Acquire) {
            CTRL1_RMW_OVERLAP[ch].fetch_add(1, Ordering::Relaxed);
        }
        crate::mirror::pigra_hvs::handle_eof_irq(&bank, stepping, ch, want)
    });
    // Counter A. The handler writes `BGENB = want`, so the value it read is `want`
    // flipped iff it toggled; no extra register read is needed.
    let found = want ^ eof.bg_fill_toggled;
    let last = CTRL1_BGENB_LAST_WRITTEN[ch].swap(want as u8, Ordering::Relaxed);
    if last != CTRL1_BGENB_UNKNOWN && last != found as u8 {
        CTRL1_BGENB_CLOBBERED[ch].fetch_add(1, Ordering::Relaxed);
    }
    crate::plane_alloc::schedule_dlist_sweep(); // vc4_hvs.c:2099
    EOF_IRQ_HANDLED
}

/// Point the output mux of HVS channel 1 at HDMI1: the body of
/// `vc6_hvs_pv_muxing_commit` for that encoder (vc4_kms.c:376-378, :391-394), run by the
/// commit tail when a commit enables the CRTC, before its planes. With the value the
/// firmware or another driver may have left (2, the transposer) HDMI1 shows nothing,
/// without an error. Commits of the one CRTC of channel 1 are the only writers of
/// `SCALER6_CONTROL` after probe, so it takes no lock, as upstream.
///
/// # Safety
///
/// Not an `unsafe fn`: no argument. Process context, inside `pigra_drm_hw_enter`, which
/// keeps `HVS_BANK_BASE` mapped and clocked; a null base is reported.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_drm_hvs_mux_dsp1_hdmi1() {
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        kernel::pr_err!("pigra-drm: ch1 output mux not written: no HVS\n");
        return;
    }
    if crate::verbose::enabled() {
        kernel::pr_info!("pigra-drm: commit_tail step R0m hvs DSP1_TARGET=HDMI1 (inst=1)\n");
    }
    crate::mirror::pigra_hvs::init::set_dsp1_target(
        &hvs_bank(base),
        crate::pigra_regs::hvs::control::DSP1_TARGET_HDMI1,
    );
}

// ---------------------------------------------------------------------------
// Flip-done gate, a mirror of vc4_crtc_handle_page_flip (vc4_crtc.c:848-884).
//
// Called from `pigra_drm_check_and_deliver_flip_done` in modeset_shim.c on every vblank
// interrupt, after `drm_crtc_handle_vblank`. Reads `SCALER6_DISPX_DL.LACT`, the dlist
// offset the HVS last latched from LPTRS at end of frame, through
// `pigra_hvs::should_deliver_flip_done` and compares it with
// `COMMITTED_DLIST_DWORDS[instance]` (vc4_crtc.c:861-868). On a mismatch the HVS still
// scans the previous list, and the caller keeps the pending event for a later vblank.
//
// `feeds_txp` is false: it marks a CRTC that feeds the TXP writeback controller
// (vc4_drv.h:676-678), and the CRTCs here drive HDMI0 and HDMI1 only. A writeback CRTC
// would need a per-instance flag beside `COMMITTED_DLIST_DWORDS`.
// ---------------------------------------------------------------------------

/// The flip-done gate modeset_shim.c calls in the vblank interrupt. Reads the latched
/// dlist head at every call, as vc4_crtc.c:861-863 does whether or not an event waits,
/// and returns non-zero when it is the committed one, so that a waiting flip event may be
/// sent on this vblank; 0 defers it. `event_waits` only decides whether a mismatch counts
/// as a deferral.
///
/// # Safety
///
/// Not an `unsafe fn`: `instance` is bounds-checked and no pointer crosses the ABI. The
/// contract is the context: this runs inside the PV vblank hard-IRQ handler, from
/// `pigra_drm_check_and_deliver_flip_done`, once per vblank under
/// `crtc->dev->event_lock`. It must not sleep and must change nothing but diagnostic
/// counters. `HVS_BANK_BASE` must name a live HVS mapping for the call: the PV IRQ is
/// freed before `PinnedDrop` nulls it and the mapping goes. A null bank, an unset
/// stepping or a `COMMITTED_DLIST_DWORDS` still at its sentinel returns 0, which defers
/// the event.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_should_deliver_flip_done(
    instance: u32,
    event_waits: bool,
) -> core::ffi::c_int {
    let ch = instance as usize;
    if ch >= NUM_CHANNELS {
        return 0;
    }
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return 0;
    }
    let stepping = match load_stepping() {
        Ok(s) => s,
        Err(_) => return 0,
    };
    let bank = hvs_bank(base);
    let committed = COMMITTED_DLIST_DWORDS[ch].load(Ordering::Acquire);
    // feeds_txp = false: no CRTC here feeds the TXP.
    let latched =
        crate::mirror::pigra_hvs::should_deliver_flip_done(&bank, stepping, ch, committed, false);
    // No commit since insmod: defer, because there is no committed offset to compare.
    if !event_waits || committed == u32::MAX {
        return 0;
    }
    if latched == Some(true) {
        if ABLATION_FLIP_DONE_EXTRA_FRAMES == 0 {
            return 1;
        }
        // Keep deferring for N more vblanks after the gate first says yes. The count is
        // keyed on the committed head, so a new commit restarts the hold.
        let prev = FLIP_HOLD_HEAD[ch].swap(committed, Ordering::AcqRel);
        let held = if prev == committed {
            FLIP_HOLD_COUNT[ch].fetch_add(1, Ordering::AcqRel) + 1
        } else {
            FLIP_HOLD_COUNT[ch].store(1, Ordering::Release);
            1
        };
        if held > ABLATION_FLIP_DONE_EXTRA_FRAMES {
            return 1;
        }
    }
    // See `GATE_DIAG_DEFER`.
    GATE_DIAG_DEFER.fetch_add(1, Ordering::AcqRel);
    0
}

/// Per channel: scanout-position queries on an interlaced mode since insmod, the
/// denominator of [`SCANOUT_ODD`]. Rises with every vblank timestamp of an interlaced
/// pipe.
pub(crate) static SCANOUT_INT: [AtomicU32; NUM_CHANNELS] =
    [const { AtomicU32::new(0) }; NUM_CHANNELS];

/// Of [`SCANOUT_INT`], the queries that found the field bit of `DISPX_STATUS` clear and
/// added `crtc_htotal / 2` to `hpos` (vc4_crtc.c:161-170): about half of them.
pub(crate) static SCANOUT_ODD: [AtomicU32; NUM_CHANNELS] =
    [const { AtomicU32::new(0) }; NUM_CHANNELS];

/// The scanout-position query. Mirrors `vc4_crtc_get_scanout_position`
/// (vc4_crtc.c:107-251) through `pigra_hvs::read_scanout_position`. Called from
/// `pigra_crtc_get_scanout_position` in `modeset_shim.c`, the
/// `drm_crtc_helper_funcs.get_scanout_position` hook, which the DRM core uses for the
/// precise vblank timestamp.
///
/// `instance` is the pipe and the HVS channel (0 = HDMI0, 1 = HDMI1). `crtc_hdisplay`,
/// `vdisplay`, `vtotal`, `crtc_htotal` and `interlace`
/// (`flags & DRM_MODE_FLAG_INTERLACE`) are the fields of the hook's `mode` that upstream
/// reads (vc4_crtc.c:155, :170, :175, :212).
///
/// The C caller takes `ktime_get()` before and after the whole call. That window covers
/// the COB read too, where upstream's ends right after the status read
/// (vc4_crtc.c:127-142): deviation DEV-124.
///
/// An interlaced query counts in [`SCANOUT_INT`], and in [`SCANOUT_ODD`] when it took
/// the half-line `hpos` correction.
///
/// Returns non-zero ("accurate") when the DRM core may use the timestamps with this
/// position, and zero otherwise. On an error (`HVS_BANK_BASE` null, stepping unset,
/// instance out of range) it returns 0 and writes neither output.
///
/// # Safety
///
/// `vpos_out` and `hpos_out` must each point at caller-owned, writable `i32` storage that
/// outlives the call: the body writes through both on every accepted path. Null is
/// checked and returns 0; any other invalid pointer is undefined behaviour. The C caller
/// (`pigra_crtc_get_scanout_position`) passes two values it has already zeroed, so an
/// error return leaves defined values behind.
///
/// Called from the DRM vblank-timestamp path with IRQs disabled (and from inside the PV
/// vblank hard-IRQ handler when `in_vblank_irq` is set), so nothing here may sleep.
/// `HVS_BANK_BASE` must name a live HVS mapping for the call: `PinnedDrop` nulls it only
/// after the device is unplugged and the PV IRQ is freed. A null bank or an unset
/// stepping returns 0 without touching MMIO.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_scanout_position(
    instance: u32,
    in_vblank_irq: core::ffi::c_int,
    crtc_hdisplay: u32,
    vdisplay: u32,
    vtotal: u32,
    crtc_htotal: u32,
    interlace: core::ffi::c_int,
    vpos_out: *mut i32,
    hpos_out: *mut i32,
) -> core::ffi::c_int {
    let ch = instance as usize;
    if ch >= NUM_CHANNELS {
        return 0;
    }
    if vpos_out.is_null() || hpos_out.is_null() {
        return 0;
    }
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    if base.is_null() {
        return 0;
    }
    let stepping = match load_stepping() {
        Ok(s) => s,
        Err(_) => return 0,
    };
    let bank = hvs_bank(base);
    let timings = crate::mirror::pigra_hvs::ScanoutModeTimings {
        crtc_hdisplay,
        vdisplay,
        vtotal,
        crtc_htotal,
        interlace: interlace != 0,
    };
    match crate::mirror::pigra_hvs::read_scanout_position(
        &bank,
        stepping,
        ch,
        timings,
        in_vblank_irq != 0,
    ) {
        Some(sp) => {
            if timings.interlace {
                SCANOUT_INT[ch].fetch_add(1, Ordering::Relaxed);
                if sp.odd_field {
                    SCANOUT_ODD[ch].fetch_add(1, Ordering::Relaxed);
                }
            }
            // SAFETY: pointers null-checked above; writes are word-aligned
            // per `#[repr(C)] i32` alignment on aarch64 (4 bytes).
            unsafe {
                *vpos_out = sp.vpos;
                *hpos_out = sp.hpos;
            }
            if sp.accurate { 1 } else { 0 }
        }
        None => 0,
    }
}
