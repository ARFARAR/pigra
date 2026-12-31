// SPDX-License-Identifier: GPL-2.0
//! The Phase 1 command list. Phase 1 is not programmed through MMIO: the
//! driver writes the register writes of a frame into a DMA buffer, and the
//! Argon performs them once `RPI_CFNUM` and `RPI_CFBASE` are written
//! (hevc_d_h265.c:2225-2232).
//!
//! [`CmdBufBank`] is an `MmioBank` whose `write32(addr, val)` appends one
//! entry, the `u64` `addr | (val << 32)`, as upstream's `p1_apb_write`
//! (hevc_d_h265.c:293-298). It is not `Sync`; one thread builds a frame's list.
//!
//! The emitters ask for room before every group of commands, as upstream does
//! (`cmds_check_space`, hevc_d_h265.c:266-291, called at :975, :1009, :1044,
//! :1073, :1105, :1158), with [`CmdFifo::check_space`]. A bank built with
//! [`CmdBufBank::with_grow`] then reallocates through its hook where upstream
//! calls `hwbuf_realloc_copy` (:105-120), so the list grows to the same size
//! as upstream's for the same frame.

use core::cell::Cell;

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::phase1::{
    CMD_BUFFER_SIZE_MAX, CMDS_NEW_ENTRY_POINT, CMDS_NEW_SLICE_SEGMENT_REGS, CMDS_PROGRAM_SLICECMDS,
    CMDS_STATUS, CMDS_TILE_ENTRY_FILL_1, CMDS_WPP_END_PREVIOUS_SLICE, CMDS_WPP_ENTRY_FILL_1,
    CMDS_WPP_LAST_SLICE_TAIL, CMDS_WRITE_BITSTREAM, CMDS_WRITE_PROB,
    CMDS_WRITE_SCALING_FACTORS_EMITTED, SLICE_PARAMS_MAX,
};
use crate::pigra_regs::argon::sps_limits::{LOG2_MIN_CB_SIZE_BIAS, MAX_PIC_DIM};

use super::v4l2_hevc::{MAX_TILE_COLUMNS, MAX_TILE_ROWS};

/// What the command count of one frame's Phase 1 list depends on.
///
/// Used only for the compile-time proof (the asserts below
/// [`CMD_BUFFER_ENTRIES`]) that growing the list never fails with "implausible"
/// for a frame the driver accepts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Phase1Shape {
    /// `PicHeightInCtbsY`: one WPP row fill per row after the first.
    pub(crate) ctb_height: usize,
    /// Tile count (`tile_width * tile_height`): one fill per tile after the
    /// first. Ignored for WPP (WPP with tiles is refused,
    /// hevc_d_h265.c:2496-2503).
    pub(crate) tiles: usize,
    /// Slices in the request (`slice_elems`).
    pub(crate) slices: usize,
    /// SPS `scaling_list_enabled_flag`.
    pub(crate) scaling: bool,
    /// PPS `entropy_coding_sync_enabled_flag` (WPP).
    pub(crate) wpp: bool,
}

/// Upper bound on the entries one frame appends to the cmd FIFO, from the
/// upstream `CMDS_*` counts (`pigra_regs::argon::phase1`):
///
/// * once per frame: the scaling upload, first slice only
///   (hevc_d_h265.c:685-688);
/// * per slice: bitstream, prob, slice commands, slice segment and entry point,
///   the `cmds_check_space` reservation of `wpp_decode_slice`/`decode_slice`
///   (hevc_d_h265.c:1044-1049, :1158-1163) without the scaling part;
/// * per slice after the first: the end of the previous slice (WPP :1009,
///   tiles :1138-1139);
/// * per frame: every row (WPP, :975) or tile (:1105) entry fill. The entry
///   position only moves forward within a frame, so each row or tile is filled
///   at most once however the slices divide it;
/// * the last slice's tail (WPP :1073, tiles :1195-1197).
pub(crate) const fn phase1_cmd_entries_upper_bound(f: Phase1Shape) -> usize {
    let per_slice = CMDS_WRITE_BITSTREAM
        + CMDS_WRITE_PROB
        + CMDS_PROGRAM_SLICECMDS
        + CMDS_NEW_SLICE_SEGMENT_REGS
        + CMDS_NEW_ENTRY_POINT;
    let scaling = if f.scaling {
        CMDS_WRITE_SCALING_FACTORS_EMITTED
    } else {
        0
    };
    let later_slices = f.slices.saturating_sub(1);
    let (fills, ends, tail) = if f.wpp {
        (
            f.ctb_height.saturating_sub(1) * CMDS_WPP_ENTRY_FILL_1,
            later_slices * CMDS_WPP_END_PREVIOUS_SLICE,
            CMDS_WPP_LAST_SLICE_TAIL,
        )
    } else {
        (
            f.tiles.saturating_sub(1) * CMDS_TILE_ENTRY_FILL_1,
            later_slices * CMDS_STATUS,
            CMDS_STATUS,
        )
    };
    scaling + f.slices * per_slice + fills + ends + tail
}

/// The largest frame the driver accepts: 4096 luma rows (`HEVC_D_MAX_HEIGHT`,
/// checked at hevc_d_h265.c:2450) of the smallest CTB `validate_sps` admits
/// (both CB fields 0, so `CtbLog2SizeY` = 3, :2416-2418; upstream does not
/// enforce the specification's minimum of 4), the full slice array, scaling
/// lists on, in both entry modes (tiles at the uAPI grid maximum).
const fn worst_case_frame_entries() -> usize {
    let ctb_height = MAX_PIC_DIM as usize >> LOG2_MIN_CB_SIZE_BIAS;
    let wpp = phase1_cmd_entries_upper_bound(Phase1Shape {
        ctb_height,
        tiles: 1,
        slices: SLICE_PARAMS_MAX,
        scaling: true,
        wpp: true,
    });
    let tiles = phase1_cmd_entries_upper_bound(Phase1Shape {
        ctb_height,
        tiles: MAX_TILE_COLUMNS * MAX_TILE_ROWS,
        slices: SLICE_PARAMS_MAX,
        scaling: true,
        wpp: false,
    });
    if wpp > tiles { wpp } else { tiles }
}

/// The largest command list a frame the driver accepts can fill, rounded as a
/// grown buffer is, in entries.
///
/// Each buffer starts at `CMD_BUFFER_SIZE_INIT` = 8192 entries and grows on
/// demand to `roundup_pow_of_two(cmd_len + n)`; anything past
/// `CMD_BUFFER_SIZE_MAX` is refused (hevc_d_h265.c:266-291). A check asks for
/// at most what is already emitted plus the largest single reservation
/// (`MAX_CMDS_RESERVATION`); the asserts below prove that this never reaches
/// the "implausible" leg for an accepted SPS/PPS.
pub const CMD_BUFFER_ENTRIES: usize = worst_case_frame_entries().next_power_of_two();

/// `cmds_check_space` reservation of `wpp_decode_slice` / `decode_slice`
/// (hevc_d_h265.c:1044-1049, :1158-1163): `CMDS_WRITE_BITSTREAM` (:585) +
/// `CMDS_WRITE_PROB` (:525) + `CMDS_PROGRAM_SLICECMDS` (:708) +
/// `CMDS_NEW_SLICE_SEGMENT` (:623, `4 + CMDS_WRITE_SCALING_FACTORS`) +
/// `CMDS_NEW_ENTRY_POINT` (:904). Reserved for every slice, with scaling lists
/// or without. The list grows by what is reserved, not by what is written, so
/// this must equal upstream's number for the buffers to have equal sizes.
pub const CMDS_SLICE_RESERVATION: u32 = (CMDS_WRITE_BITSTREAM
    + CMDS_WRITE_PROB
    + CMDS_PROGRAM_SLICECMDS
    + CMDS_NEW_SLICE_SEGMENT_REGS
    + CMDS_WRITE_SCALING_FACTORS_EMITTED
    + CMDS_NEW_ENTRY_POINT) as u32;

/// `tile_entry_fill`'s reservation per tile, `CMDS_NEW_ENTRY_POINT + 3`
/// (hevc_d_h265.c:1104-1105, "One more than needed here"): STATUS, TRANSFER and
/// `new_entry_point`, plus the one STATUS its callers write after the fill
/// ("Guarantees 1 cmd entry free on exit", :1089).
pub const CMDS_TILE_ENTRY_FILL_RESERVATION: u32 = (CMDS_TILE_ENTRY_FILL_1 + CMDS_STATUS) as u32;
const _: () = assert!(CMDS_TILE_ENTRY_FILL_RESERVATION as usize == CMDS_NEW_ENTRY_POINT + 3);

/// The largest `n` any single check of an accepted frame asks for: a slice
/// reservation, or a WPP fill over every row of the tallest frame (:975).
const MAX_CMDS_RESERVATION: usize = {
    let fill_all_rows = (MAX_PIC_DIM as usize >> LOG2_MIN_CB_SIZE_BIAS) * CMDS_WPP_ENTRY_FILL_1;
    let slice = CMDS_SLICE_RESERVATION as usize;
    if fill_all_rows > slice {
        fill_all_rows
    } else {
        slice
    }
};

// The worst frame fits its rounded size, and no check of an accepted frame
// (emitted so far + one reservation) can pass upstream's own ceiling.
const _: () = assert!(worst_case_frame_entries() <= CMD_BUFFER_ENTRIES);
const _: () = assert!(CMD_BUFFER_ENTRIES <= CMD_BUFFER_SIZE_MAX);
const _: () = assert!(worst_case_frame_entries() + MAX_CMDS_RESERVATION <= CMD_BUFFER_SIZE_MAX);

/// The size computation of `cmds_check_space` (hevc_d_h265.c:266-291): the
/// capacity, in entries, a buffer of `cmd_max` entries that holds `cmd_len`
/// must have before `n` more are appended.
///
/// * fits: `cmd_len + n <= cmd_max` returns `cmd_max` unchanged (:270-271);
/// * grows: `roundup_pow_of_two(cmd_len + n)` (:273);
/// * refuses: a new size past `CMD_BUFFER_SIZE_MAX` is
///   [`CmdBufError::Implausible`] (:274-278, "n %u implausible", -ENOMEM).
///
/// The arithmetic is `unsigned int` as upstream's, so the sum wraps. A
/// `wpp_entry_fill` whose `last_y` is behind `entry_ctb_y` (slice segments out
/// of order, which neither driver refuses) asks for a wrapped `n` (:975-976):
///
/// * the wrapped sum is `<= cmd_max`: it fits, as upstream (:270-271), and
///   nothing grows;
/// * the wrapped sum is above `cmd_max`, and so close to 2^32 that its next
///   power of two is 2^32. Upstream's `roundup_pow_of_two` computes that in
///   `unsigned long` (`include/linux/log2.h:54-58`) and stores it in the
///   `unsigned int newmax`, which becomes 0: the `> CMD_BUFFER_SIZE_MAX` test
///   passes, `hwbuf_realloc_copy(..., 0)` returns 0 without allocating
///   (hevc_d_h265.c:109-110), `cmd_max` becomes 0 and the frame goes on. Here
///   the result is [`CmdBufError::Implausible`] and the frame completes with
///   an error (deviation DEV-81).
///
/// The caller does the reallocation (upstream `hwbuf_realloc_copy`,
/// hevc_d_h265.c:280-285) when the result differs from `cmd_max`.
pub const fn cmds_check_space(cmd_max: u32, cmd_len: u32, n: u32) -> Result<u32, CmdBufError> {
    let need = cmd_len.wrapping_add(n);
    if need <= cmd_max {
        return Ok(cmd_max);
    }
    match need.checked_next_power_of_two() {
        Some(newmax) if newmax as usize <= CMD_BUFFER_SIZE_MAX => Ok(newmax),
        _ => Err(CmdBufError::Implausible),
    }
}

/// Where the Phase 1 emitters write. They ask for room before each group of
/// commands, at upstream's `cmds_check_space` calls, and stop on `Err`, as
/// upstream returns `rv` up to `hevc_d_h265_setup`'s `goto fail`.
pub trait CmdFifo: MmioBank {
    /// Make room for `n` more entries after the current length.
    fn check_space(&self, n: u32) -> Result<(), CmdBufError>;
}

/// Grow hook of a [`CmdBufBank`]: upstream `hwbuf_realloc_copy`
/// (hevc_d_h265.c:105-120). Called with the new capacity in entries; must
/// return a buffer of at least that many entries that already holds a copy
/// of every entry of the old one (the old one may be freed by the call).
pub type CmdGrow<'a> = dyn Fn(u32) -> Result<&'a [Cell<u64>], CmdBufError> + 'a;

/// Errors from the cmd-buf path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmdBufError {
    /// Buffer capacity exhausted; no more entries fit.
    Overflow,
    /// [`cmds_check_space`] would have to grow past `CMD_BUFFER_SIZE_MAX`
    /// (upstream "n %u implausible", hevc_d_h265.c:274-278).
    Implausible,
    /// The grow hook could not reallocate (upstream "Failed cmd buffer
    /// realloc from %u to %u", hevc_d_h265.c:280-284, -ENOMEM).
    NoMemory,
    /// A Phase 1 encoder read from the list (`read32` of a [`CmdBufBank`],
    /// which answers 0). That is a defect of the encoder: the list is only
    /// appended to. Reported by [`CmdBufBank::check`].
    ReadBack,
}

/// An `MmioBank` that appends every write to a command list. The capacity is in
/// `u64` entries, not bytes. For a list the Argon is to read, the memory must be
/// a DMA buffer of the decoder.
pub struct CmdBufBank<'a> {
    buf: Cell<&'a [Cell<u64>]>,
    len: Cell<usize>,
    overflow_seen: Cell<bool>,
    read_back_seen: Cell<bool>,
    grow: Option<&'a CmdGrow<'a>>,
}

impl<'a> CmdBufBank<'a> {
    /// An empty list of fixed size in `buf`. A [`CmdFifo::check_space`] that
    /// would have to grow it fails with [`CmdBufError::Overflow`].
    pub fn new(buf: &'a [Cell<u64>]) -> Self {
        Self {
            buf: Cell::new(buf),
            len: Cell::new(0),
            overflow_seen: Cell::new(false),
            read_back_seen: Cell::new(false),
            grow: None,
        }
    }

    /// An empty list in `buf` that [`CmdFifo::check_space`] grows through
    /// `grow` (upstream's `de->cmd` and `hwbuf_realloc_copy`).
    pub fn with_grow(buf: &'a [Cell<u64>], grow: &'a CmdGrow<'a>) -> Self {
        Self {
            grow: Some(grow),
            ..Self::new(buf)
        }
    }

    /// The entries appended so far, in the buffer that backs the list now. A
    /// grow replaces the buffer, so do not keep a slice across one.
    pub fn entries(&self) -> &'a [Cell<u64>] {
        let buf = self.buf.get();
        &buf[..self.len.get().min(buf.len())]
    }

    /// Number of entries appended so far.
    pub fn len(&self) -> usize {
        self.len.get()
    }

    /// Whether nothing has been appended yet.
    pub fn is_empty(&self) -> bool {
        self.len.get() == 0
    }

    /// Max number of entries the underlying slice can hold.
    pub fn capacity(&self) -> usize {
        self.buf.get().len()
    }

    /// Whether the list written since the last [`reset`](Self::reset) may be
    /// started: [`CmdBufError::Overflow`] once a `write32` was dropped because
    /// the buffer was full, [`CmdBufError::ReadBack`] once a `read32` ran (an
    /// encoder used a 0 that is no register's value). When both happened the
    /// read-back is reported, because it can cause an overflow and never the
    /// reverse. Call this after the last encoder, and do not start the hardware
    /// on `Err`.
    pub fn check(&self) -> Result<(), CmdBufError> {
        if self.read_back_seen.get() {
            Err(CmdBufError::ReadBack)
        } else if self.overflow_seen.get() {
            Err(CmdBufError::Overflow)
        } else {
            Ok(())
        }
    }

    /// Reset for a new frame: length 0, both [`check`](Self::check) marks
    /// cleared. The buffer is not zeroed, because the hardware reads only `len`
    /// entries.
    pub fn reset(&self) {
        self.len.set(0);
        self.overflow_seen.set(false);
        self.read_back_seen.set(false);
    }
}

impl<'a> MmioBank for CmdBufBank<'a> {
    /// A command list has nothing to read: only the hardware reads it. No
    /// encoder calls this; one that did would use the 0 returned here as a
    /// register value. So the read sets a mark that [`CmdBufBank::check`]
    /// reports as [`CmdBufError::ReadBack`], and the caller refuses the frame.
    fn read32(&self, _offset: usize) -> u32 {
        self.read_back_seen.set(true);
        0
    }
    /// Append one entry, `data << 32 | addr` (upstream `p1_apb_write`,
    /// hevc_d_h265.c:293-298, whose `addr` is a `u16`).
    fn write32(&self, offset: usize, val: u32) {
        let i = self.len.get();
        let buf = self.buf.get();
        if i >= buf.len() {
            // Dropped; `check()` reports it before the hardware is started.
            self.overflow_seen.set(true);
            return;
        }
        let entry = (offset as u64 & 0xFFFF_FFFF) | ((val as u64) << 32);
        buf[i].set(entry);
        self.len.set(i + 1);
    }
}

impl CmdFifo for CmdBufBank<'_> {
    /// `cmds_check_space` (hevc_d_h265.c:266-291) on this list: unchanged
    /// when `len + n` fits, else grown through the hook to
    /// `roundup_pow_of_two(len + n)`.
    fn check_space(&self, n: u32) -> Result<(), CmdBufError> {
        let buf = self.buf.get();
        let cmd_max = u32::try_from(buf.len()).map_err(|_| CmdBufError::Implausible)?;
        let cmd_len = u32::try_from(self.len.get()).map_err(|_| CmdBufError::Implausible)?;
        let new_max = cmds_check_space(cmd_max, cmd_len, n)?;
        if new_max == cmd_max {
            return Ok(());
        }
        // A fixed-size list: upstream would have grown here.
        let grow = self.grow.ok_or(CmdBufError::Overflow)?;
        let grown = grow(new_max)?;
        // The hook may have freed the old buffer: switch before anything else.
        self.buf.set(grown);
        if grown.len() < new_max as usize {
            return Err(CmdBufError::NoMemory);
        }
        Ok(())
    }
}

/// An unbounded recorder never runs out of room.
#[cfg(test)]
impl CmdFifo for pigra_test_bank::RecordingBank {
    fn check_space(&self, _n: u32) -> Result<(), CmdBufError> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_buf(n: usize) -> alloc::vec::Vec<Cell<u64>> {
        (0..n).map(|_| Cell::new(0)).collect()
    }

    extern crate alloc;

    #[test]
    fn write32_packs_addr_low_val_high() {
        let buf = make_buf(4);
        let bank = CmdBufBank::new(&buf);
        bank.write32(0x42, 0xDEADBEEF);
        assert_eq!(bank.len(), 1);
        assert_eq!(buf[0].get(), 0xDEAD_BEEF_0000_0042);
        assert_eq!(bank.check(), Ok(()));
    }

    #[test]
    fn multiple_writes_append_in_order() {
        let buf = make_buf(4);
        let bank = CmdBufBank::new(&buf);
        bank.write32(0x10, 0xAAAA_AAAA);
        bank.write32(0x20, 0xBBBB_BBBB);
        bank.write32(0x30, 0xCCCC_CCCC);
        assert_eq!(bank.len(), 3);
        assert_eq!(buf[0].get(), 0xAAAA_AAAA_0000_0010);
        assert_eq!(buf[1].get(), 0xBBBB_BBBB_0000_0020);
        assert_eq!(buf[2].get(), 0xCCCC_CCCC_0000_0030);
    }

    #[test]
    fn overflow_is_sticky_and_silent() {
        let buf = make_buf(2);
        let bank = CmdBufBank::new(&buf);
        bank.write32(0x10, 1);
        bank.write32(0x20, 2);
        assert_eq!(bank.check(), Ok(()));
        bank.write32(0x30, 3);
        assert_eq!(bank.check(), Err(CmdBufError::Overflow));
        // len stays at capacity.
        assert_eq!(bank.len(), 2);
        // The mark stays after another write, which is dropped too.
        bank.write32(0x40, 4);
        assert_eq!(bank.check(), Err(CmdBufError::Overflow));
    }

    // A panic in this crate would stop the kernel, so a read-back is an `Err` from `check` in every
    // build.
    #[test]
    fn read32_is_an_error_not_a_panic() {
        let buf = make_buf(2);
        let bank = CmdBufBank::new(&buf);
        assert_eq!(bank.check(), Ok(()));
        assert_eq!(bank.read32(0x10), 0);
        assert_eq!(bank.check(), Err(CmdBufError::ReadBack));
        bank.reset();
        assert_eq!(bank.check(), Ok(()));
    }

    #[test]
    fn check_reports_an_overflow() {
        let buf = make_buf(1);
        let bank = CmdBufBank::new(&buf);
        bank.write32(0x10, 1);
        assert_eq!(bank.check(), Ok(()));
        bank.write32(0x20, 2);
        assert_eq!(bank.check(), Err(CmdBufError::Overflow));
    }

    /// Both marks set, in either order: the read-back is reported (it can
    /// cause an overflow, never the reverse); `reset` clears both.
    #[test]
    fn check_reports_a_read_back_over_an_overflow() {
        let buf = make_buf(1);
        let bank = CmdBufBank::new(&buf);
        bank.write32(0x10, 1);
        bank.write32(0x20, 2);
        assert_eq!(bank.read32(0x10), 0);
        assert_eq!(bank.check(), Err(CmdBufError::ReadBack));
        bank.reset();
        assert_eq!(bank.read32(0x10), 0);
        bank.write32(0x10, 1);
        bank.write32(0x20, 2);
        assert_eq!(bank.check(), Err(CmdBufError::ReadBack));
        bank.reset();
        assert_eq!(bank.check(), Ok(()));
    }

    #[test]
    fn reset_clears_len_and_overflow() {
        let buf = make_buf(1);
        let bank = CmdBufBank::new(&buf);
        bank.write32(0x10, 1);
        bank.write32(0x20, 2); // overflow
        assert_eq!(bank.check(), Err(CmdBufError::Overflow));
        bank.reset();
        assert_eq!(bank.len(), 0);
        assert_eq!(bank.check(), Ok(()));
        bank.write32(0x10, 3);
        assert_eq!(buf[0].get(), 0x0000_0003_0000_0010);
    }

    /// `CMD_BUFFER_ENTRIES` holds the worst frame the driver accepts; the
    /// initial 8192 entries do not, so the list has to grow.
    #[test]
    fn worst_case_frame_fits_slot_capacity() {
        use crate::pigra_regs::argon::phase1::CMD_BUFFER_SIZE_INIT;
        let buf = make_buf(CMD_BUFFER_ENTRIES);
        let bank = CmdBufBank::new(&buf);
        let worst = worst_case_frame_entries();
        // 4096 rows / CTB 8 = 512 rows; WPP dominates tiles.
        // 1016 scaling + 600 * 299 per slice (SLICE_MSGS_MAX 243) + 511 * 13 row fills
        // + 599 * 6 slice ends + 5 tail.
        assert_eq!(worst, 1016 + 600 * 299 + 511 * 13 + 599 * 6 + 5);
        assert!(bank.capacity() >= worst);
        assert!(worst > CMD_BUFFER_SIZE_INIT);
        assert_eq!(CMD_BUFFER_ENTRIES, 262_144);
    }

    /// An ordinary heavy frame (3840x2160, CTB 16, WPP, scaling lists, one
    /// slice) fits in the initial 8192 entries.
    #[test]
    fn single_slice_4k_wpp_scaling_frame_is_small() {
        let n = phase1_cmd_entries_upper_bound(Phase1Shape {
            ctb_height: 2160usize.div_ceil(16),
            tiles: 1,
            slices: 1,
            scaling: true,
            wpp: true,
        });
        assert_eq!(n, 1016 + 299 + 134 * 13 + 5);
        assert!(n < crate::pigra_regs::argon::phase1::CMD_BUFFER_SIZE_INIT);
    }

    #[test]
    fn tile_mode_bound_counts_tile_fills_and_status_ends() {
        let n = phase1_cmd_entries_upper_bound(Phase1Shape {
            ctb_height: 100,
            tiles: 4,
            slices: 2,
            scaling: false,
            wpp: false,
        });
        assert_eq!(n, 2 * 299 + 3 * 9 + 1 + 1);
    }

    /// `cmds_check_space` keeps a buffer that fits, grows to the next power of
    /// two of `cmd_len + n` otherwise, and refuses a size past
    /// `CMD_BUFFER_SIZE_MAX` (hevc_d_h265.c:266-278).
    #[test]
    fn cmds_check_space_mirrors_upstream_grow_rule() {
        const INIT: u32 = crate::pigra_regs::argon::phase1::CMD_BUFFER_SIZE_INIT as u32;
        const MAX: u32 = CMD_BUFFER_SIZE_MAX as u32;
        // Fits exactly / with room: unchanged.
        assert_eq!(cmds_check_space(INIT, 0, 8192), Ok(8192));
        assert_eq!(cmds_check_space(INIT, 100, 315), Ok(8192));
        // One past: next power of two of the total.
        assert_eq!(cmds_check_space(INIT, 8000, 193), Ok(16384));
        // Already-grown buffers stay grown.
        assert_eq!(cmds_check_space(65536, 0, 100), Ok(65536));
        // The ceiling itself is allowed, one entry more is not.
        assert_eq!(cmds_check_space(INIT, 0, MAX), Ok(MAX));
        assert_eq!(
            cmds_check_space(INIT, 0, MAX + 1),
            Err(CmdBufError::Implausible)
        );
        assert_eq!(
            cmds_check_space(INIT, 1 << 31, 1),
            Err(CmdBufError::Implausible)
        );
        // The `unsigned int` sum wraps, as upstream's: a wrapped `n` fits.
        assert_eq!(cmds_check_space(INIT, 100, u32::MAX - 50), Ok(INIT));
    }

    /// The two wrapped cases of [`cmds_check_space`]: A, the sum lands at or
    /// below `cmd_max` and fits, as upstream; B, its next power of two is 2^32
    /// and it is refused (deviation DEV-81).
    #[test]
    fn cmds_check_space_wrapped_sum_case_a_fits_case_b_refused() {
        const INIT: u32 = crate::pigra_regs::argon::phase1::CMD_BUFFER_SIZE_INIT as u32;
        // `n` = 13 * d for a backward wavefront step of d rows, wrapped.
        let backward = |d: u32| 0u32.wrapping_sub(13 * d);
        // Case A: cmd_len >= 13 * d, so the wrapped sum is small and fits.
        assert_eq!(cmds_check_space(INIT, 13 * 3, backward(3)), Ok(INIT));
        assert_eq!(cmds_check_space(INIT, 13 * 3 + 7, backward(3)), Ok(INIT));
        // Case B: cmd_len < 13 * d, so the wrapped sum is just under 2^32.
        let need = (13 * 3 - 1u32).wrapping_add(backward(3));
        assert_eq!(need, u32::MAX);
        assert_eq!(
            cmds_check_space(INIT, 13 * 3 - 1, backward(3)),
            Err(CmdBufError::Implausible)
        );
        // Upstream's value for the same sum: the next power of two is 2^32,
        // which an `unsigned int` holds as 0.
        assert_eq!(u64::from(need).next_power_of_two() as u32, 0);
    }

    /// A bank with a grow hook reallocates only when a check does not fit, to
    /// upstream's size, and keeps what was emitted.
    #[test]
    fn check_space_grows_through_hook_and_keeps_entries() {
        use std::boxed::Box;
        extern crate std;
        let calls = Cell::new(0u32);
        let last: Cell<&'static [Cell<u64>]> = Cell::new(&[]);
        let first: &'static [Cell<u64>] = Box::leak(make_buf(4).into_boxed_slice());
        last.set(first);
        let grow: &CmdGrow<'_> = &|new_max: u32| {
            calls.set(calls.get() + 1);
            let b: &'static [Cell<u64>] = Box::leak(make_buf(new_max as usize).into_boxed_slice());
            for (d, s) in b.iter().zip(last.get()) {
                d.set(s.get());
            }
            last.set(b);
            Ok(b)
        };
        let bank = CmdBufBank::with_grow(first, grow);
        bank.write32(0x10, 1);
        bank.write32(0x20, 2);
        assert_eq!(bank.check_space(2), Ok(()));
        assert_eq!((calls.get(), bank.capacity()), (0, 4));
        assert_eq!(bank.check_space(3), Ok(()));
        assert_eq!((calls.get(), bank.capacity()), (1, 8));
        bank.write32(0x30, 3);
        let e: alloc::vec::Vec<u64> = bank.entries().iter().map(Cell::get).collect();
        assert_eq!(e, [0x1_0000_0010, 0x2_0000_0020, 0x3_0000_0030]);
        // A fixed bank refuses instead of overflowing later.
        let buf = make_buf(2);
        let fixed = CmdBufBank::new(&buf);
        assert_eq!(fixed.check_space(3), Err(CmdBufError::Overflow));
        // A hook failure surfaces as-is.
        let fail: &CmdGrow<'_> = &|_| Err(CmdBufError::NoMemory);
        let buf = make_buf(2);
        let failing = CmdBufBank::with_grow(&buf, fail);
        assert_eq!(failing.check_space(3), Err(CmdBufError::NoMemory));
    }

    #[test]
    fn capacity_reflects_underlying_slice() {
        let buf = make_buf(7);
        let bank = CmdBufBank::new(&buf);
        assert_eq!(bank.capacity(), 7);
        assert!(bank.is_empty());
    }
}
