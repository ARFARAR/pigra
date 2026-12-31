// SPDX-License-Identifier: GPL-2.0-only
//! The Phase 1 commands of one slice, in wavefront (WPP) and in tile mode:
//! mirror of hevc_d_h265.c:878-1200 and of `ctb_to_tile_x/y` (:300-320).
//!
//! `cmds_check_space` (:266-291) is called where upstream calls it, as
//! [`CmdFifo::check_space`] with upstream's reservation. An `Err` stops the
//! frame, as upstream's `return rv` does. The kernel's list grows in that call,
//! to the size upstream's reaches.
//!
//! Nothing is logged here; the kernel module reports the errors.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::phase1::{
    CMDS_WPP_END_PREVIOUS_SLICE, CMDS_WPP_ENTRY_FILL_1, CMDS_WPP_LAST_SLICE_TAIL, CTB_COL_SHIFT,
    CTB_ROW_SHIFT, MODE_LAST_COL_BIT, MODE_LAST_ROW_BIT, PAUSE_MODE_TILE, PAUSE_MODE_WPP,
    PROB_BACKUP, PROB_RELOAD, QP_BD_OFFSET_PER_BIT, QP_Y_MAX, RPI_BEGINTILEEND, RPI_CONTROL,
    RPI_MODE, RPI_QP, RPI_SLICE, RPI_STATUS, RPI_TILEEND, RPI_TILESTART, RPI_TRANSFER,
    STATUS_SLICE_END, STATUS_TILE_START, WPP_MODE_LAST_ROW, WPP_MODE_PAUSE, WPP_STATUS_ROW_DONE,
};

use super::cmd_buf::{
    CMDS_SLICE_RESERVATION, CMDS_TILE_ENTRY_FILL_RESERVATION, CmdBufError, CmdFifo,
};
use super::phase1::{DecState, new_slice_segment, slice_reg_const};
use super::phase1_writers::{program_slicecmds, write_bitstream, write_prob};
use super::pre_slice::{PreSliceError, SliceMsgs, pre_slice_decode};
use super::v4l2_hevc::DecodeParams;

// ─────────────────────────────────────────────────────────────────────────────
// Public types
// ─────────────────────────────────────────────────────────────────────────────

/// Mutable state of one frame: the last entry point and what the row and tile
/// fills after it repeat. The part of `struct hevc_d_dec_env`
/// (hevc_d_h265.c:155-209) that the functions below use.
#[derive(Debug, Clone, Copy, Default)]
pub struct DecEnv {
    /// X-coordinate of the last entry-point CTB (column). Written by `new_entry_point`.
    pub entry_ctb_x: u32,
    /// Y-coordinate of the last entry-point CTB (row). Written by `new_entry_point`.
    pub entry_ctb_y: u32,
    /// Tile column index of the last entry-point. Written by `new_entry_point`.
    pub entry_tile_x: u32,
    /// Tile row index of the last entry-point. Written by `new_entry_point`.
    pub entry_tile_y: u32,
    /// QP at the last entry point. Written by `new_entry_point`. Signed, as
    /// `de->entry_qp` (hevc_d_h265.c:181): SliceQpY can be negative (down to
    /// -QpBdOffsetY), and the row and tile fills use it again (:995, :1121).
    pub entry_qp: i32,
    /// The slice-constant part of `RPI_SLICE` at the last entry point.
    /// Written by `new_entry_point`; the fills use it again.
    pub entry_slice: u32,
    /// Frame height in CTBs, `de->pic_height_in_ctbs_y` (hevc_d_h265.c:168).
    /// `wpp_pause` finds the last CTB row with it.
    pub pic_height_in_ctbs_y: u32,
    /// `de->reg_slicestart` (hevc_d_h265.c:170): the value of the last
    /// independent slice segment (:695), which the dependent ones after it
    /// write again (:698). The caller passes it to the next slice as
    /// `DecState::prev_reg_slicestart`.
    pub reg_slicestart: u32,
    /// `de->dpbno_col` (hevc_d_h265.c:169): the collocated picture's DPB index,
    /// `None` for upstream's `~0U`. It is unset at frame start (:1651), and
    /// `pre_slice_decode` of every P/B slice overwrites it while the frame's
    /// `slice_temporal_mvp` is set (:801-808). So the last such slice of the
    /// frame decides, not the first; it is read once, after the slice loop
    /// (:1957-1982).
    pub dpbno_col: Option<u8>,
}

/// Errors returned by [`decode_slice`] and [`wpp_decode_slice`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeSliceError {
    /// `pre_slice_decode` returned an error (too many messages or bad ref idx).
    PreSlice(PreSliceError),
    /// `new_slice_segment` failed (scaling factors missing or wrong length).
    NewSliceSegment(super::phase1::NewSliceSegmentError),
    /// `program_slicecmds` failed (too many slice messages).
    SliceCmds(super::phase1_writers::Phase1WriteError),
    /// `write_prob` failed: `sh.slice_type` is not B, P or I, so there is no
    /// `init_type` row of `PROB_INIT` for it (hevc_d_h265.c:530-536).
    Prob(super::phase1_writers::Phase1WriteError),
    /// `cmds_check_space` failed (hevc_d_h265.c:266-291): the list could not
    /// grow ("n %u implausible" or "Failed cmd buffer realloc").
    CmdSpace(CmdBufError),
}

impl From<CmdBufError> for DecodeSliceError {
    fn from(e: CmdBufError) -> Self {
        DecodeSliceError::CmdSpace(e)
    }
}

impl From<PreSliceError> for DecodeSliceError {
    fn from(e: PreSliceError) -> Self {
        DecodeSliceError::PreSlice(e)
    }
}

impl From<super::phase1::NewSliceSegmentError> for DecodeSliceError {
    fn from(e: super::phase1::NewSliceSegmentError) -> Self {
        DecodeSliceError::NewSliceSegment(e)
    }
}

impl From<super::phase1_writers::Phase1WriteError> for DecodeSliceError {
    fn from(e: super::phase1_writers::Phase1WriteError) -> Self {
        DecodeSliceError::SliceCmds(e)
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Private helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Mirror of `ctb_to_tile` (hevc_d_h265.c:300-308): the index of the tile that
/// contains `ctb`.
///
/// `bd` has `num + 1` entries; `bd[0] = 0` and `bd[num]` is one past the last
/// CTB. Upstream has no `num` and stops at `bd[num]`; a `ctb` at or past that
/// gives the last tile here, not a read past the array.
fn ctb_to_tile_inner(ctb: u32, bd: &[u32], num: u32) -> u32 {
    // C: for (i = 1; ctb >= bd[i]; i++); return i - 1;
    #[allow(clippy::needless_range_loop)]
    for i in 1..=(num as usize) {
        if ctb < bd[i] {
            return (i - 1) as u32;
        }
    }
    // ctb >= bd[num]: clamp to last valid tile index.
    num.saturating_sub(1)
}

/// `col_bd` length: the uAPI's maximum of tile columns, plus the end.
pub const COL_BD_LEN: usize = super::v4l2_hevc::MAX_TILE_COLUMNS + 1;
/// `row_bd` length: the uAPI's maximum of tile rows, plus the end.
pub const ROW_BD_LEN: usize = super::v4l2_hevc::MAX_TILE_ROWS + 1;

/// PPS tile geometry that cannot be programmed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TileConfigError {
    /// More tiles than the uAPI arrays have sizes for (20 columns / 22 rows,
    /// v4l2-controls.h:2328-2329). `try_ctrl_pps` and the V4L2 core refuse such
    /// a PPS earlier.
    TooManyTiles,
    /// The tile sizes add up to the frame size or more before the last tile
    /// (`fail_inval`, hevc_d_h265.c:1396-1397, :1405-1406). They would put
    /// TILEEND past the frame, and the Argon would then stop without an
    /// interrupt.
    BoundsExceedFrame,
}

/// Mirror of the tile section of `updated_ps` (hevc_d_h265.c:1376-1408).
/// Fills `col_bd[0..=tile_width]` / `row_bd[0..=tile_height]`, returns
/// `(tile_width, tile_height)`: 1x1 when `TILES_ENABLED` is unset (:1376-1378).
/// The width/height arrays are read whether or not `UNIFORM_SPACING` is set, as
/// upstream does; userspace has to fill them in.
pub fn tile_bounds(
    pps: &super::v4l2_hevc::Pps,
    ctb_width: u32,
    ctb_height: u32,
    col_bd: &mut [u32; COL_BD_LEN],
    row_bd: &mut [u32; ROW_BD_LEN],
) -> Result<(u32, u32), TileConfigError> {
    use super::v4l2_hevc::pps_flags::FLAG_TILES_ENABLED;
    let (tile_width, tile_height) = if pps.flags & FLAG_TILES_ENABLED == 0 {
        (1u32, 1u32) // hevc_d_h265.c:1377-1378
    } else {
        (
            u32::from(pps.num_tile_columns_minus1) + 1, // :1380
            u32::from(pps.num_tile_rows_minus1) + 1,    // :1381
        )
    };
    if tile_width as usize > super::v4l2_hevc::MAX_TILE_COLUMNS
        || tile_height as usize > super::v4l2_hevc::MAX_TILE_ROWS
    {
        return Err(TileConfigError::TooManyTiles);
    }
    col_bd[0] = 0; // hevc_d_h265.c:1392
    for i in 1..tile_width as usize {
        // :1393-1398
        col_bd[i] = col_bd[i - 1] + u32::from(pps.column_width_minus1[i - 1]) + 1;
        if col_bd[i] >= ctb_width {
            return Err(TileConfigError::BoundsExceedFrame);
        }
    }
    col_bd[tile_width as usize] = ctb_width; // :1399
    row_bd[0] = 0; // :1401
    for i in 1..tile_height as usize {
        // :1402-1407
        row_bd[i] = row_bd[i - 1] + u32::from(pps.row_height_minus1[i - 1]) + 1;
        if row_bd[i] >= ctb_height {
            return Err(TileConfigError::BoundsExceedFrame);
        }
    }
    row_bd[tile_height as usize] = ctb_height; // :1408
    Ok((tile_width, tile_height))
}

/// `ctb_addr_ts_to_rs[ctb_addr_rs_to_ts[rs] - 1]`: the raster address of the
/// CTB before `rs` in tile-scan order. Upstream looks it up in two tables of
/// `ctb_size` entries (`fill_rs_to_ts`, hevc_d_h265.c:1316-1346; lookups :1863,
/// :1867); here it is computed from the tile bounds. Within a tile the scan is
/// raster, so the CTB before is (x-1, y), or the end of the row above in the
/// same tile when x is the tile's first column. Before the first CTB of a tile
/// comes the last CTB (bottom right) of the previous tile. The tests compare
/// this with the tables.
///
/// `rs` must not be 0 (upstream takes `prev_rs` = 0 for `start_ts` = 0 without a
/// lookup, :1867); with 0 the saturating operations below still do not panic.
pub fn prev_rs_in_tile_scan(
    col_bd: &[u32],
    row_bd: &[u32],
    tile_width: u32,
    tile_height: u32,
    ctb_width: u32,
    rs: u32,
) -> u32 {
    let x = rs % ctb_width;
    let y = rs / ctb_width;
    let tx = ctb_to_tile_inner(x, col_bd, tile_width) as usize;
    let ty = ctb_to_tile_inner(y, row_bd, tile_height) as usize;
    let (px, py) = if x > col_bd[tx] {
        // Predecessor in the same in-tile row.
        (x - 1, y)
    } else if y > row_bd[ty] {
        // First column of the tile: end of the previous in-tile row.
        (col_bd[tx + 1] - 1, y - 1)
    } else {
        // First CTB of the tile: last CTB of the previous tile in tile order.
        let (ptx, pty) = if tx > 0 {
            (tx - 1, ty)
        } else {
            (
                (tile_width.saturating_sub(1)) as usize,
                ty.saturating_sub(1),
            )
        };
        (col_bd[ptx + 1] - 1, row_bd[pty + 1] - 1)
    };
    px + py * ctb_width
}

/// Mirror of `ctb_to_tile_x` (hevc_d_h265.c:310-314): the tile column of CTB
/// column `ctb_x`, the last one for a `ctb_x` past the frame.
pub fn ctb_to_tile_x(s: &DecState<'_>, ctb_x: u32) -> u32 {
    ctb_to_tile_inner(ctb_x, s.col_bd, s.tile_width)
}

/// Mirror of `ctb_to_tile_y` (hevc_d_h265.c:316-320): the tile row of CTB row
/// `ctb_y`, the last one for a `ctb_y` past the frame.
pub fn ctb_to_tile_y(s: &DecState<'_>, ctb_y: u32) -> u32 {
    ctb_to_tile_inner(ctb_y, s.row_bd, s.tile_height)
}

/// Mirror of `write_slice` (hevc_d_h265.c:879-895): `RPI_SLICE`, the
/// slice-constant bits with the width and height of the last CTB of the area.
///
/// `ctb_col` and `ctb_row` are the end of the tile or row, not its start. A
/// remainder `w_last` / `h_last` of 0 means that the last CTB is a full one.
fn write_slice<B: MmioBank>(
    bank: &B,
    s: &DecState<'_>,
    slice_const: u32,
    ctb_col: u32,
    ctb_row: u32,
) {
    let cs = 1u32 << (s.log2_ctb_size as u32); // CTB size in pixels
    let w_last = u32::from(s.sps.pic_width_in_luma_samples) & (cs - 1); // right-edge remainder
    let h_last = u32::from(s.sps.pic_height_in_luma_samples) & (cs - 1); // bottom-edge remainder

    // Bits 17+: right-edge CTB width; bits 24+: bottom-edge CTB height.
    // Full edge: use `cs`; partial last edge: use the remainder.
    let w = if ctb_col + 1 < s.ctb_width || w_last == 0 {
        cs
    } else {
        w_last
    };
    let h = if ctb_row + 1 < s.ctb_height || h_last == 0 {
        cs
    } else {
        h_last
    };
    bank.write32(RPI_SLICE, slice_const | (w << 17) | (h << 24));
}

// ─────────────────────────────────────────────────────────────────────────────
// Slice functions
// ─────────────────────────────────────────────────────────────────────────────

/// Mirror of `new_entry_point` (hevc_d_h265.c:906-952), with its parameters.
///
/// Writes TILESTART, TILEEND, BEGINTILEEND (if `do_bte`), SLICE, QP (if
/// `reset_qp_y`), MODE and CONTROL, and records the entry point in `env`. It is
/// also called to fill in entry points of the previous slice, so it must not
/// use state that changes from slice to slice other than its arguments
/// (:900-903).
#[allow(clippy::too_many_arguments)]
pub fn new_entry_point<B: MmioBank>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
    do_bte: bool,
    reset_qp_y: bool,
    pause_mode: u32,
    tile_x: u32,
    tile_y: u32,
    ctb_col: u32,
    ctb_row: u32,
    slice_qp: i32,
    slice_const: u32,
) {
    // endx is one less than the right boundary of tile_x (hevc_d_h265.c:918).
    let endx = s.col_bd[tile_x as usize + 1] - 1;
    // endy: WPP pauses at the current row; tile mode runs to tile bottom (hevc_d_h265.c:919-920).
    let endy = if pause_mode == PAUSE_MODE_WPP {
        ctb_row
    } else {
        s.row_bd[tile_y as usize + 1] - 1
    };

    bank.write32(
        RPI_TILESTART,
        s.col_bd[tile_x as usize] | (s.row_bd[tile_y as usize] << 16),
    );
    bank.write32(RPI_TILEEND, endx | (endy << 16));

    if do_bte {
        bank.write32(RPI_BEGINTILEEND, endx | (endy << 16));
    }

    write_slice(bank, s, slice_const, endx, endy);

    if reset_qp_y {
        // hevc_d_h265.c:931-936: clamp(QpBdOffsetY + SliceQpY, 0,
        // QpBdOffsetY + 51), signed because SliceQpY can be negative. The
        // result is in [0, 6*255 + 51], so `as u32` is exact.
        let sps_qp_bd_offset = QP_BD_OFFSET_PER_BIT * i32::from(s.sps.bit_depth_luma_minus8);
        bank.write32(
            RPI_QP,
            (sps_qp_bd_offset + slice_qp).clamp(0, sps_qp_bd_offset + QP_Y_MAX) as u32,
        );
    }

    // RPI_MODE: pause_mode | last-col flag at bit 17 | last-row flag at bit 18.
    let last_col = endx == s.ctb_width - 1;
    let last_row = endy == s.ctb_height - 1;
    bank.write32(
        RPI_MODE,
        pause_mode
            | (if last_col { MODE_LAST_COL_BIT } else { 0 })
            | (if last_row { MODE_LAST_ROW_BIT } else { 0 }),
    );

    // RPI_CONTROL: ctb_col in bits 0+, ctb_row in bits 16+ (hevc_d_h265.c:944).
    bank.write32(RPI_CONTROL, ctb_col | (ctb_row << 16));

    // hevc_d_h265.c:946-951.
    env.entry_tile_x = tile_x;
    env.entry_tile_y = tile_y;
    env.entry_ctb_x = ctb_col;
    env.entry_ctb_y = ctb_row;
    env.entry_qp = slice_qp;
    env.entry_slice = slice_const;
}

/// Mirror of `wpp_pause` (hevc_d_h265.c:957-965): the pause of a WPP row, which
/// saves the probability state for the next row.
pub fn wpp_pause<B: MmioBank>(bank: &B, env: &DecEnv, ctb_row: u32) {
    // RPI_STATUS: row at bits 18+, WPP-done flags at low byte (hevc_d_h265.c:959).
    bank.write32(RPI_STATUS, (ctb_row << CTB_ROW_SHIFT) | WPP_STATUS_ROW_DONE);
    bank.write32(RPI_TRANSFER, PROB_BACKUP);
    // Last row gets 0x70000; all others get 0x30000 (hevc_d_h265.c:961-963).
    bank.write32(
        RPI_MODE,
        if ctb_row == env.pic_height_in_ctbs_y - 1 {
            WPP_MODE_LAST_ROW
        } else {
            WPP_MODE_PAUSE
        },
    );
    // CONTROL: row in bits 16+, value 2 = next-row-start (hevc_d_h265.c:964).
    bank.write32(RPI_CONTROL, (ctb_row << 16) + 2);
}

/// Mirror of `wpp_entry_fill` (hevc_d_h265.c:968-998): the end of every row
/// from `env.entry_ctb_y` up to (but not including) `last_y`, and the entry
/// point of the row after it.
///
/// Reserves `CMDS_WPP_ENTRY_FILL_1 * (last_y - entry_ctb_y)` first
/// (:975-978), in wrapping `u32` arithmetic as upstream's `unsigned int`.
pub fn wpp_entry_fill<B: CmdFifo>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
    last_y: u32,
) -> Result<(), DecodeSliceError> {
    bank.check_space(
        (CMDS_WPP_ENTRY_FILL_1 as u32).wrapping_mul(last_y.wrapping_sub(env.entry_ctb_y)),
    )?;
    let last_x = s.ctb_width - 1;

    while env.entry_ctb_y < last_y {
        // Emit wpp_pause only when ctb_width > 2 (hevc_d_h265.c:982-983).
        if s.ctb_width > 2 {
            wpp_pause(bank, env, env.entry_ctb_y);
        }
        // STATUS: row at bits 18+, last-column at bits 5+, tile-start marker 2 (hevc_d_h265.c:984-985).
        bank.write32(
            RPI_STATUS,
            (env.entry_ctb_y << CTB_ROW_SHIFT) | (last_x << CTB_COL_SHIFT) | STATUS_TILE_START,
        );

        // TRANSFER is written for every width: PROB_BACKUP for 2, otherwise
        // PROB_RELOAD. For width 1 the saved state is the initial one, and the
        // reload restores it (hevc_d_h265.c:987-991).
        if s.ctb_width == 2 {
            bank.write32(RPI_TRANSFER, PROB_BACKUP);
        } else {
            bank.write32(RPI_TRANSFER, PROB_RELOAD);
        }

        new_entry_point(
            bank,
            env,
            s,
            false, // do_bte
            true,  // reset_qp_y
            PAUSE_MODE_WPP,
            0,                   // tile_x (WPP always uses tile 0,0)
            0,                   // tile_y
            0,                   // ctb_col
            env.entry_ctb_y + 1, // ctb_row: next row
            env.entry_qp,
            env.entry_slice,
        );
    }
    Ok(())
}

/// Mirror of `wpp_end_previous_slice` (hevc_d_h265.c:1000-1023): the row
/// entries up to `s.prev_ctb_y`, then the STATUS that ends the previous slice.
///
/// Reserves `CMDS_WPP_PAUSE + 2` after the fill (:1009-1011).
pub fn wpp_end_previous_slice<B: CmdFifo>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
) -> Result<(), DecodeSliceError> {
    wpp_entry_fill(bank, env, s, s.prev_ctb_y)?;
    bank.check_space(CMDS_WPP_END_PREVIOUS_SLICE as u32)?;

    // hevc_d_h265.c:1013-1016.
    if env.entry_ctb_x < 2
        && (env.entry_ctb_y < s.start_ctb_y || s.start_ctb_x > 2)
        && s.ctb_width > 2
    {
        wpp_pause(bank, env, s.prev_ctb_y);
    }

    // STATUS: slice-end=1, prev_ctb_x at bits 5+, prev_ctb_y at bits 18+ (hevc_d_h265.c:1017-1018).
    bank.write32(
        RPI_STATUS,
        STATUS_SLICE_END | (s.prev_ctb_x << CTB_COL_SHIFT) | (s.prev_ctb_y << CTB_ROW_SHIFT),
    );

    // hevc_d_h265.c:1019-1021.
    if s.start_ctb_x == 2 || (s.ctb_width == 2 && env.entry_ctb_y < s.start_ctb_y) {
        bank.write32(RPI_TRANSFER, PROB_BACKUP);
    }
    Ok(())
}

/// Mirror of `wpp_decode_slice` (hevc_d_h265.c:1029-1085): one slice of a WPP
/// frame.
///
/// Ends the previous slice, if there is one, then writes the bitstream
/// address, the probabilities, the slice commands, the slice segment and the
/// entry point. For the last slice it also fills the remaining rows and writes
/// the final STATUS.
///
/// `cmds_check_space` at :1044-1051 and :1073-1075.
pub fn wpp_decode_slice<B: CmdFifo>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
    dec: &DecodeParams,
    msgs: &mut SliceMsgs,
    scaling_factors: Option<&[u8]>,
    last_slice: bool,
) -> Result<(), DecodeSliceError> {
    let mut reset_qp_y = true;
    let indep = !s.dependent_slice_segment_flag;

    if s.start_ts {
        wpp_end_previous_slice(bank, env, s)?;
    }

    // `de->dpbno_col` side effect of `pre_slice_decode` (hevc_d_h265.c:801-808).
    if let Some(col) = pre_slice_decode(s, dec, msgs)? {
        env.dpbno_col = Some(col);
    }
    bank.check_space(CMDS_SLICE_RESERVATION)?;

    write_bitstream(bank, s.src_addr, s.data_len, s.sh);

    // hevc_d_h265.c:1055-1060.
    if !s.start_ts || indep || s.ctb_width == 1 {
        write_prob(bank, s).map_err(DecodeSliceError::Prob)?;
    } else if s.start_ctb_x == 0 {
        bank.write32(RPI_TRANSFER, PROB_RELOAD);
    } else {
        reset_qp_y = false;
    }

    program_slicecmds(bank, s.slice_idx, msgs.as_slice())?;
    // `de->reg_slicestart` (hevc_d_h265.c:695), for a dependent slice after this.
    env.reg_slicestart = new_slice_segment(bank, s, scaling_factors)?;
    new_entry_point(
        bank,
        env,
        s,
        indep,
        reset_qp_y,
        PAUSE_MODE_WPP,
        0,
        0,
        s.start_ctb_x,
        s.start_ctb_y,
        s.slice_qp,
        slice_reg_const(s),
    );

    if last_slice {
        wpp_entry_fill(bank, env, s, s.ctb_height - 1)?;
        bank.check_space(CMDS_WPP_LAST_SLICE_TAIL as u32)?;

        if env.entry_ctb_x < 2 && s.ctb_width > 2 {
            wpp_pause(bank, env, s.ctb_height - 1);
        }
        // Final STATUS: slice-end=1, last column and last row (hevc_d_h265.c:1080-1082).
        bank.write32(
            RPI_STATUS,
            STATUS_SLICE_END
                | ((s.ctb_width - 1) << CTB_COL_SHIFT)
                | ((s.ctb_height - 1) << CTB_ROW_SHIFT),
        );
    }

    Ok(())
}

/// Mirror of `tile_entry_fill` (hevc_d_h265.c:1090-1124): the end of every tile
/// from `env.entry_tile_*` up to (but not including) tile (`last_tile_x`,
/// `last_tile_y`), and the entry point of the tile after it.
///
/// Reserves `CMDS_NEW_ENTRY_POINT + 3` per tile (:1104-1107).
pub fn tile_entry_fill<B: CmdFifo>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
    last_tile_x: u32,
    last_tile_y: u32,
) -> Result<(), DecodeSliceError> {
    while env.entry_tile_y < last_tile_y
        || (env.entry_tile_y == last_tile_y && env.entry_tile_x < last_tile_x)
    {
        bank.check_space(CMDS_TILE_ENTRY_FILL_RESERVATION)?;
        let t_x = env.entry_tile_x;
        let t_y = env.entry_tile_y;
        let last_x = s.col_bd[t_x as usize + 1] - 1; // last CTB col of this tile
        let last_y = s.row_bd[t_y as usize + 1] - 1; // last CTB row of this tile

        // STATUS: tile-start=2, last_x at bits 5+, last_y at bits 18+ (hevc_d_h265.c:1109-1110).
        bank.write32(
            RPI_STATUS,
            STATUS_TILE_START | (last_x << CTB_COL_SHIFT) | (last_y << CTB_ROW_SHIFT),
        );
        bank.write32(RPI_TRANSFER, PROB_RELOAD);

        // Advance to next tile (hevc_d_h265.c:1113-1117).
        let (next_tx, next_ty) = if t_x + 1 >= s.tile_width {
            (0, t_y + 1)
        } else {
            (t_x + 1, t_y)
        };

        new_entry_point(
            bank,
            env,
            s,
            false, // do_bte
            true,  // reset_qp_y
            PAUSE_MODE_TILE,
            next_tx,
            next_ty,
            s.col_bd[next_tx as usize], // CTB start col of next tile
            s.row_bd[next_ty as usize], // CTB start row of next tile
            env.entry_qp,
            env.entry_slice,
        );
    }
    Ok(())
}

/// Mirror of `end_previous_slice` (hevc_d_h265.c:1127-1141): the tile entries up
/// to the tile of `s.prev_ctb_x/y`, then the STATUS that ends the previous
/// slice.
///
/// No reservation of its own: `tile_entry_fill` leaves room for the STATUS.
pub fn end_previous_slice<B: CmdFifo>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
) -> Result<(), DecodeSliceError> {
    let tx = ctb_to_tile_x(s, s.prev_ctb_x);
    let ty = ctb_to_tile_y(s, s.prev_ctb_y);
    tile_entry_fill(bank, env, s, tx, ty)?;

    // STATUS: slice-end=1, prev_ctb_x at bits 5+, prev_ctb_y at bits 18+ (hevc_d_h265.c:1138-1139).
    bank.write32(
        RPI_STATUS,
        STATUS_SLICE_END | (s.prev_ctb_x << CTB_COL_SHIFT) | (s.prev_ctb_y << CTB_ROW_SHIFT),
    );
    Ok(())
}

/// Mirror of `decode_slice` (hevc_d_h265.c:1143-1200): one slice of a frame
/// without WPP, with one tile or more.
///
/// Ends the previous slice, if there is one, then writes the bitstream
/// address, the probabilities (if they must be reset), the slice commands, the
/// slice segment and the entry point. For the last slice it also fills the
/// remaining tiles and writes the final STATUS.
///
/// `cmds_check_space` at :1158-1165; the final STATUS uses the entry
/// `tile_entry_fill` leaves free.
pub fn decode_slice<B: CmdFifo>(
    bank: &B,
    env: &mut DecEnv,
    s: &DecState<'_>,
    dec: &DecodeParams,
    msgs: &mut SliceMsgs,
    scaling_factors: Option<&[u8]>,
    last_slice: bool,
) -> Result<(), DecodeSliceError> {
    let tile_x = ctb_to_tile_x(s, s.start_ctb_x);
    let tile_y = ctb_to_tile_y(s, s.start_ctb_y);

    if s.start_ts {
        end_previous_slice(bank, env, s)?;
    }
    bank.check_space(CMDS_SLICE_RESERVATION)?;

    // `de->dpbno_col` side effect of `pre_slice_decode` (hevc_d_h265.c:801-808).
    if let Some(col) = pre_slice_decode(s, dec, msgs)? {
        env.dpbno_col = Some(col);
    }
    write_bitstream(bank, s.src_addr, s.data_len, s.sh);

    // False only for a dependent slice in the tile of the previous one (hevc_d_h265.c:1170-1173).
    let reset_qp_y = !s.start_ts
        || !s.dependent_slice_segment_flag
        || tile_x != ctb_to_tile_x(s, s.prev_ctb_x)
        || tile_y != ctb_to_tile_y(s, s.prev_ctb_y);
    if reset_qp_y {
        write_prob(bank, s).map_err(DecodeSliceError::Prob)?;
    }

    program_slicecmds(bank, s.slice_idx, msgs.as_slice())?;
    // `de->reg_slicestart` (hevc_d_h265.c:695), for a dependent slice after this.
    env.reg_slicestart = new_slice_segment(bank, s, scaling_factors)?;
    new_entry_point(
        bank,
        env,
        s,
        !s.dependent_slice_segment_flag, // do_bte
        reset_qp_y,
        PAUSE_MODE_TILE,
        tile_x,
        tile_y,
        s.start_ctb_x,
        s.start_ctb_y,
        s.slice_qp,
        slice_reg_const(s),
    );

    if last_slice {
        tile_entry_fill(bank, env, s, s.tile_width - 1, s.tile_height - 1)?;
        // Final STATUS (hevc_d_h265.c:1195-1197).
        bank.write32(
            RPI_STATUS,
            STATUS_SLICE_END
                | ((s.ctb_width - 1) << CTB_COL_SHIFT)
                | ((s.ctb_height - 1) << CTB_ROW_SHIFT),
        );
    }

    Ok(())
}

// ─────────────────────────────────────────────────────────────────────────────
// Tests
// ─────────────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::phase1::DecState;
    use crate::pigra_regs::argon::phase1::{
        CTB_COL_SHIFT, CTB_ROW_SHIFT, MODE_LAST_COL_BIT, MODE_LAST_ROW_BIT, PAUSE_MODE_TILE,
        PAUSE_MODE_WPP, PROB_BACKUP, PROB_RELOAD, RPI_BEGINTILEEND, RPI_CONTROL, RPI_MODE, RPI_QP,
        RPI_SLICE, RPI_SLICESTART, RPI_STATUS, RPI_TILEEND, RPI_TILESTART, RPI_TRANSFER,
        STATUS_SLICE_END, STATUS_TILE_START, WPP_MODE_LAST_ROW, WPP_MODE_PAUSE,
        WPP_STATUS_ROW_DONE,
    };
    use crate::pre_slice::SliceMsgs;
    use crate::v4l2_hevc::{DecodeParams, Pps, SliceParams, Sps};
    use pigra_test_bank::RecordingBank;

    // ── Shared inputs ────────────────────────────────────────────────────────

    /// One-tile (1×1) frame: 4 CTBs wide, 3 CTBs tall, 64-px CTB size (log2=6).
    /// `pic_width_in_luma_samples=256` (= 4×64), `pic_height_in_luma_samples=192` (= 3×64).
    /// Exactly aligned → `w_last = h_last = 0`.
    fn make_sps_aligned() -> Sps {
        Sps {
            log2_min_luma_coding_block_size_minus3: 3, // min CB = 64 (unused in write_slice)
            pic_width_in_luma_samples: 256,            // 4 × 64
            pic_height_in_luma_samples: 192,           // 3 × 64
            ..Sps::default()
        }
    }

    /// One-tile (1×1) boundary arrays: col_bd=[0,4], row_bd=[0,3].
    static COL_BD_1TILE: [u32; 2] = [0, 4]; // tile 0: CTB cols 0..4
    static ROW_BD_1TILE: [u32; 2] = [0, 3]; // tile 0: CTB rows 0..3

    /// Two-tile column: col_bd=[0,2,4], row_bd=[0,3].
    static COL_BD_2TILE: [u32; 3] = [0, 2, 4];
    static ROW_BD_2TILE: [u32; 2] = [0, 3];

    /// An all-zero PPS. Written out because `Default::default()` is not a
    /// `const fn`.
    static PPS_DEFAULT: Pps = Pps {
        pic_parameter_set_id: 0,
        num_extra_slice_header_bits: 0,
        num_ref_idx_l0_default_active_minus1: 0,
        num_ref_idx_l1_default_active_minus1: 0,
        init_qp_minus26: 0,
        diff_cu_qp_delta_depth: 0,
        pps_cb_qp_offset: 0,
        pps_cr_qp_offset: 0,
        num_tile_columns_minus1: 0,
        num_tile_rows_minus1: 0,
        column_width_minus1: [0; 20],
        row_height_minus1: [0; 22],
        pps_beta_offset_div2: 0,
        pps_tc_offset_div2: 0,
        log2_parallel_merge_level_minus2: 0,
        _reserved: 0,
        flags: 0,
    };

    fn make_dec_state_1tile<'a>(sps: &'a Sps, sh: &'a SliceParams) -> DecState<'a> {
        DecState {
            sps,
            pps: &PPS_DEFAULT,
            sh,
            log2_ctb_size: 6, // 64-px CTB
            max_num_merge_cand: 5,
            nb_refs_l0: 0,
            nb_refs_l1: 0,
            pic_width_in_ctbs_y: 4,
            mk_aux: false,
            slice_temporal_mvp: false,
            dependent_slice_segment_flag: false,
            prev_reg_slicestart: 0,
            slice_qp: 28,
            start_ts: false,
            col_bd: &COL_BD_1TILE,
            row_bd: &ROW_BD_1TILE,
            tile_width: 1,
            tile_height: 1,
            ctb_width: 4,
            ctb_height: 3,
            start_ctb_x: 0,
            start_ctb_y: 0,
            prev_ctb_x: 0,
            prev_ctb_y: 0,
            slice_idx: 0,
            data_len: 1024,
            src_addr: 0x4000_0000,
        }
    }

    fn make_env(pic_height_in_ctbs_y: u32) -> DecEnv {
        DecEnv {
            pic_height_in_ctbs_y,
            ..DecEnv::default()
        }
    }

    // ── ctb_to_tile tests ────────────────────────────────────────────────────

    /// ctb_to_tile_x with two tile columns: col_bd=[0,2,4].
    /// CTB 0→tile 0, CTB 1→tile 0, CTB 2→tile 1, CTB 3→tile 1.
    #[test]
    fn ctb_to_tile_x_two_cols() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            col_bd: &COL_BD_2TILE,
            row_bd: &ROW_BD_2TILE,
            tile_width: 2,
            tile_height: 1,
            ..make_dec_state_1tile(&sps, &sh)
        };
        assert_eq!(ctb_to_tile_x(&s, 0), 0, "CTB 0 → tile col 0");
        assert_eq!(ctb_to_tile_x(&s, 1), 0, "CTB 1 → tile col 0");
        assert_eq!(ctb_to_tile_x(&s, 2), 1, "CTB 2 → tile col 1");
        assert_eq!(ctb_to_tile_x(&s, 3), 1, "CTB 3 → tile col 1");
    }

    /// ctb_to_tile_y saturation: ctb_y beyond bd[tile_height] saturates at tile_height-1.
    #[test]
    fn ctb_to_tile_y_saturates_on_oob() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = make_dec_state_1tile(&sps, &sh);
        // tile_height=1, row_bd=[0,3]. ctb_y=5 >= bd[1]=3 → saturate at 0 (last tile idx).
        assert_eq!(
            ctb_to_tile_y(&s, 5),
            0,
            "OOB ctb_y must saturate at last tile idx"
        );
    }

    // ── new_entry_point tests ────────────────────────────────────────────────

    /// RPI_QP = clamp(QpBdOffsetY + SliceQpY, 0, QpBdOffsetY + 51)
    /// (hevc_d_h265.c:931-936), and a negative SliceQpY is kept in `entry_qp`
    /// for the row and tile fills (:950, :995). 8-bit and 10-bit.
    #[test]
    fn new_entry_point_rpi_qp_clamped() {
        for (bd, qp, want) in [
            (0u8, -9i32, 0u32),
            (0, 51, 51),
            (0, 60, 51),
            (2, -9, 3),
            (2, -12, 0),
            (2, -40, 0),
            (2, 51, 63),
            (2, 70, 63),
        ] {
            let sps = Sps {
                bit_depth_luma_minus8: bd,
                ..make_sps_aligned()
            };
            let sh = SliceParams::default();
            let s = make_dec_state_1tile(&sps, &sh);
            let mut env = make_env(3);
            let bank = RecordingBank::new();
            new_entry_point(
                &bank,
                &mut env,
                &s,
                false,
                true,
                PAUSE_MODE_WPP,
                0,
                0,
                0,
                1,
                qp,
                0,
            );
            let writes = bank.writes.borrow();
            assert_eq!(writes[3].0, RPI_QP);
            assert_eq!(writes[3].1, want, "bd={bd} qp={qp}");
            assert_eq!(env.entry_qp, qp);
        }
    }

    /// new_entry_point in WPP mode: endy is ctb_row, not the tile bottom
    /// (hevc_d_h265.c:918-951).
    #[test]
    fn new_entry_point_wpp_mode_basic() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = make_dec_state_1tile(&sps, &sh);
        let mut env = make_env(3);
        let bank = RecordingBank::new();

        // tile_x=0, tile_y=0; col_bd=[0,4], row_bd=[0,3].
        // endx = col_bd[1]-1 = 3; endy = ctb_row = 1 (WPP mode).
        new_entry_point(
            &bank,
            &mut env,
            &s,
            false,
            true,
            PAUSE_MODE_WPP,
            0,
            0,
            0,
            1,
            28,
            0,
        );

        let writes = bank.writes.borrow();
        // Write order: TILESTART, TILEEND, SLICE, QP (reset_qp_y=true), MODE, CONTROL
        assert_eq!(writes[0].0, RPI_TILESTART, "first write: TILESTART");
        assert_eq!(writes[0].1, 0, "TILESTART: col_bd[0]=0, row_bd[0]=0 → 0");
        assert_eq!(writes[1].0, RPI_TILEEND, "second write: TILEEND");
        assert_eq!(
            writes[1].1,
            3 | (1 << 16),
            "TILEEND: endx=3, endy=ctb_row=1 (WPP)"
        );
        assert_eq!(writes[2].0, RPI_SLICE, "third write: SLICE");
        // write_slice: ctb_col=endx=3, ctb_row=endy=1.
        // ctb_col+1=4 == ctb_width=4, so we're at last col. w_last=0 (aligned) → w=cs=64.
        // ctb_row+1=2 < ctb_height=3 → h=cs=64. slice_const=0.
        // SLICE = 0 | (64<<17) | (64<<24) = (64<<17)|(64<<24).
        let cs = 64u32;
        let expected_slice = (cs << 17) | (cs << 24);
        assert_eq!(
            writes[2].1, expected_slice,
            "SLICE value (write_slice, aligned frame)"
        );
        // QP write (reset_qp_y=true): sps_qp_bd_offset=0, slice_qp=28 → 28.
        assert_eq!(writes[3].0, RPI_QP, "fourth write: QP");
        assert_eq!(writes[3].1, 28, "QP = 0 + 28");
        // MODE: endy=1, ctb_height=3 → not last row. endx=3, ctb_width=4 → last col!
        // MODE = PAUSE_MODE_WPP | MODE_LAST_COL_BIT = 1 | (1<<17).
        assert_eq!(writes[4].0, RPI_MODE, "fifth write: MODE");
        assert_eq!(
            writes[4].1,
            PAUSE_MODE_WPP | MODE_LAST_COL_BIT,
            "MODE: WPP + last col"
        );
        // CONTROL: ctb_col=0, ctb_row=1 → 0 | (1<<16).
        assert_eq!(writes[5].0, RPI_CONTROL, "sixth write: CONTROL");
        assert_eq!(writes[5].1, 1 << 16, "CONTROL: col=0, row=1");

        // hevc_d_h265.c:946-951
        assert_eq!(env.entry_tile_x, 0);
        assert_eq!(env.entry_tile_y, 0);
        assert_eq!(env.entry_ctb_x, 0);
        assert_eq!(env.entry_ctb_y, 1);
        assert_eq!(env.entry_qp, 28);
        assert_eq!(env.entry_slice, 0);
    }

    /// new_entry_point with TILE mode: endy = row_bd[tile_y+1]-1 (tile bottom, not ctb_row).
    /// Also tests that do_bte=true emits BEGINTILEEND (hevc_d_h265.c:919-927).
    #[test]
    fn new_entry_point_tile_mode_with_bte() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = make_dec_state_1tile(&sps, &sh);
        let mut env = make_env(3);
        let bank = RecordingBank::new();

        // tile_x=0, tile_y=0; endx=3, endy=row_bd[1]-1=2 (tile bottom, not ctb_row).
        new_entry_point(
            &bank,
            &mut env,
            &s,
            true,
            false,
            PAUSE_MODE_TILE,
            0,
            0,
            0,
            0,
            28,
            0,
        );

        let writes = bank.writes.borrow();
        // do_bte=true inserts BEGINTILEEND after TILEEND; reset_qp_y=false skips QP.
        // Order: TILESTART, TILEEND, BEGINTILEEND, SLICE, MODE, CONTROL (no QP)
        assert_eq!(writes[0].0, RPI_TILESTART);
        assert_eq!(writes[1].0, RPI_TILEEND);
        assert_eq!(
            writes[1].1,
            3 | (2 << 16),
            "TILEEND: endx=3, endy=row_bd[1]-1=2 (tile)"
        );
        assert_eq!(
            writes[2].0, RPI_BEGINTILEEND,
            "BEGINTILEEND emitted when do_bte=true"
        );
        assert_eq!(writes[2].1, writes[1].1, "BEGINTILEEND == TILEEND value");
        assert_eq!(writes[3].0, RPI_SLICE, "SLICE after BEGINTILEEND");
        // Next write is MODE (no QP because reset_qp_y=false).
        assert_eq!(
            writes[4].0, RPI_MODE,
            "MODE (no QP write because reset_qp_y=false)"
        );
        // endy=2, ctb_height=3 → last row. endx=3, ctb_width=4 → last col.
        // MODE = PAUSE_MODE_TILE | last_col | last_row.
        assert_eq!(
            writes[4].1,
            PAUSE_MODE_TILE | MODE_LAST_COL_BIT | MODE_LAST_ROW_BIT,
            "TILE mode, last col + last row"
        );
    }

    // ── wpp_pause tests ──────────────────────────────────────────────────────

    /// wpp_pause at non-last row emits 0x30000 in RPI_MODE (hevc_d_h265.c:957-965).
    #[test]
    fn wpp_pause_non_last_row() {
        let env = make_env(4); // pic_height_in_ctbs_y=4
        let bank = RecordingBank::new();
        wpp_pause(&bank, &env, 1); // row 1 < 4-1=3 → non-last

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4, "wpp_pause must emit exactly 4 writes");
        // STATUS: (1 << 18) | 0x25 (hevc_d_h265.c:959).
        assert_eq!(
            writes[0],
            (RPI_STATUS, (1u32 << CTB_ROW_SHIFT) | WPP_STATUS_ROW_DONE)
        );
        assert_eq!(writes[1], (RPI_TRANSFER, PROB_BACKUP));
        assert_eq!(
            writes[2],
            (RPI_MODE, WPP_MODE_PAUSE),
            "non-last row → 0x30000"
        );
        assert_eq!(
            writes[3],
            (RPI_CONTROL, (1u32 << 16) + 2),
            "CONTROL: row in bits 16+, +2"
        );
    }

    /// wpp_pause at last row emits 0x70000 in RPI_MODE (hevc_d_h265.c:961-963).
    #[test]
    fn wpp_pause_last_row() {
        let env = make_env(4); // pic_height_in_ctbs_y=4
        let bank = RecordingBank::new();
        wpp_pause(&bank, &env, 3); // row 3 == 4-1 → last

        let writes = bank.writes.borrow();
        assert_eq!(
            writes[2],
            (RPI_MODE, WPP_MODE_LAST_ROW),
            "last row → 0x70000"
        );
    }

    // ── wpp_entry_fill tests ─────────────────────────────────────────────────

    /// wpp_entry_fill with ctb_width=1 skips wpp_pause but still writes
    /// TRANSFER = PROB_RELOAD once per row (hevc_d_h265.c:987-991: only the
    /// value of the write depends on the width).
    #[test]
    fn wpp_entry_fill_width_1_skips_pause_but_reloads() {
        let sps = Sps {
            pic_width_in_luma_samples: 64,   // 1 CTB wide
            pic_height_in_luma_samples: 192, // 3 CTBs tall
            ..Sps::default()
        };
        let sh = SliceParams::default();
        static COL_BD: [u32; 2] = [0, 1];
        static ROW_BD: [u32; 2] = [0, 3];
        let s = DecState {
            sps: &sps,
            pps: &PPS_DEFAULT,
            sh: &sh,
            log2_ctb_size: 6,
            max_num_merge_cand: 0,
            nb_refs_l0: 0,
            nb_refs_l1: 0,
            pic_width_in_ctbs_y: 1,
            mk_aux: false,
            slice_temporal_mvp: false,
            dependent_slice_segment_flag: false,
            prev_reg_slicestart: 0,
            slice_qp: 28,
            start_ts: false,
            col_bd: &COL_BD,
            row_bd: &ROW_BD,
            tile_width: 1,
            tile_height: 1,
            ctb_width: 1, // key: width == 1
            ctb_height: 3,
            start_ctb_x: 0,
            start_ctb_y: 0,
            prev_ctb_x: 0,
            prev_ctb_y: 0,
            slice_idx: 0,
            data_len: 0,
            src_addr: 0,
        };
        let mut env = DecEnv {
            entry_ctb_y: 0,
            entry_qp: 28,
            pic_height_in_ctbs_y: 3,
            ..DecEnv::default()
        };
        let bank = RecordingBank::new();
        wpp_entry_fill(&bank, &mut env, &s, 2).unwrap(); // fill rows 0→2

        let writes = bank.writes.borrow();
        // For each iteration: STATUS + TRANSFER(PROB_RELOAD) + new_entry_point
        // writes. No wpp_pause (width=1). Two rows → two RELOADs, zero BACKUPs.
        let reloads = writes
            .iter()
            .filter(|&&(a, v)| a == RPI_TRANSFER && v == PROB_RELOAD)
            .count();
        let backups = writes
            .iter()
            .filter(|&&(a, v)| a == RPI_TRANSFER && v == PROB_BACKUP)
            .count();
        assert_eq!(
            (reloads, backups),
            (2, 0),
            "width=1 must write TRANSFER=PROB_RELOAD once per row, never BACKUP (hevc_d_h265.c:987-991)"
        );
        // Verify no duplicate wpp_pause STATUS pattern (0x25 low byte).
        let pause_status_writes: usize = writes
            .iter()
            .filter(|&&(a, v)| a == RPI_STATUS && v & 0xff == WPP_STATUS_ROW_DONE)
            .count();
        assert_eq!(pause_status_writes, 0, "width=1 must not emit wpp_pause");
    }

    /// wpp_entry_fill with ctb_width=2 uses PROB_BACKUP, not PROB_RELOAD
    /// (hevc_d_h265.c:988-989).
    #[test]
    fn wpp_entry_fill_width_2_uses_prob_backup() {
        let sps = Sps {
            pic_width_in_luma_samples: 128, // 2 CTBs wide
            pic_height_in_luma_samples: 192,
            ..Sps::default()
        };
        let sh = SliceParams::default();
        static COL_BD: [u32; 2] = [0, 2];
        static ROW_BD: [u32; 2] = [0, 3];
        let s = DecState {
            sps: &sps,
            pps: &PPS_DEFAULT,
            sh: &sh,
            log2_ctb_size: 6,
            max_num_merge_cand: 0,
            nb_refs_l0: 0,
            nb_refs_l1: 0,
            pic_width_in_ctbs_y: 2,
            mk_aux: false,
            slice_temporal_mvp: false,
            dependent_slice_segment_flag: false,
            prev_reg_slicestart: 0,
            slice_qp: 28,
            start_ts: false,
            col_bd: &COL_BD,
            row_bd: &ROW_BD,
            tile_width: 1,
            tile_height: 1,
            ctb_width: 2, // key: width == 2
            ctb_height: 3,
            start_ctb_x: 0,
            start_ctb_y: 0,
            prev_ctb_x: 0,
            prev_ctb_y: 0,
            slice_idx: 0,
            data_len: 0,
            src_addr: 0,
        };
        let mut env = DecEnv {
            entry_ctb_y: 0,
            entry_qp: 28,
            pic_height_in_ctbs_y: 3,
            ..DecEnv::default()
        };
        let bank = RecordingBank::new();
        wpp_entry_fill(&bank, &mut env, &s, 1).unwrap(); // one iteration

        let writes = bank.writes.borrow();
        // Find the TRANSFER write (should be PROB_BACKUP, not PROB_RELOAD).
        let transfer_count = writes.iter().filter(|&&(a, _)| a == RPI_TRANSFER).count();
        assert_eq!(transfer_count, 1, "width=2 must write exactly one TRANSFER");
        let transfer_val = writes.iter().find(|&&(a, _)| a == RPI_TRANSFER).unwrap().1;
        assert_eq!(
            transfer_val, PROB_BACKUP,
            "width=2 must write PROB_BACKUP (hevc_d_h265.c:989)"
        );
    }

    // ── wpp_decode_slice tests ───────────────────────────────────────────────

    /// wpp_decode_slice with start_ts=false skips wpp_end_previous_slice
    /// (hevc_d_h265.c:1037-1041).
    #[test]
    fn wpp_decode_slice_start_ts_false_skips_end_previous() {
        let sps = make_sps_aligned();
        let sh = SliceParams {
            ..SliceParams::default()
        };
        let s = DecState {
            start_ts: false,
            ..make_dec_state_1tile(&sps, &sh)
        };
        let mut env = make_env(3);
        let mut msgs = SliceMsgs::new();
        let dec = DecodeParams::default();
        let bank = RecordingBank::new();

        let result = wpp_decode_slice(&bank, &mut env, &s, &dec, &mut msgs, None, false);
        assert!(result.is_ok(), "expected Ok, got {:?}", result);
        let writes = bank.writes.borrow();
        // Must not contain any STATUS write with WPP-done low byte (which would be from wpp_pause).
        let prev_slice_status: usize = writes
            .iter()
            .filter(|&&(a, v)| a == RPI_STATUS && v & 1 == STATUS_SLICE_END)
            .count();
        assert_eq!(
            prev_slice_status, 0,
            "start_ts=false must not emit end-of-previous-slice STATUS"
        );
    }

    /// wpp_decode_slice with dependent_slice_segment_flag=true and start_ctb_x != 0
    /// must set reset_qp_y = false (hevc_d_h265.c:1060), so no write_prob and no QP write.
    #[test]
    fn wpp_decode_slice_dependent_nonzero_start_ctb_x_skips_prob() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            start_ts: true,
            dependent_slice_segment_flag: true,
            start_ctb_x: 2, // non-zero → reset_qp_y = false
            start_ctb_y: 1,
            prev_ctb_x: 1,
            prev_ctb_y: 0,
            ..make_dec_state_1tile(&sps, &sh)
        };
        let mut env = make_env(3);
        let mut msgs = SliceMsgs::new();
        let dec = DecodeParams::default();
        let bank = RecordingBank::new();

        let result = wpp_decode_slice(&bank, &mut env, &s, &dec, &mut msgs, None, false);
        assert!(result.is_ok(), "expected Ok, got {:?}", result);
        let writes = bank.writes.borrow();
        // No write to prob-base range [0x1000..0x1000+156) — write_prob skipped.
        let prob_writes: usize = writes
            .iter()
            .filter(|&&(a, _)| (0x1000..0x1000 + 156).contains(&a))
            .count();
        assert_eq!(prob_writes, 0, "reset_qp_y=false must skip write_prob");
        // No QP write from new_entry_point either (reset_qp_y=false).
        let qp_writes: usize = writes.iter().filter(|&&(a, _)| a == RPI_QP).count();
        assert_eq!(
            qp_writes, 0,
            "reset_qp_y=false must skip QP write in new_entry_point"
        );
    }

    /// Emit the largest WPP frame, 4096x4096 in CTB 8 (512x512 CTBs) with
    /// scaling lists and 600 slices spread over it, and check the number of
    /// entries against the computed bound (`cmd_buf::CMD_BUFFER_ENTRIES`).
    #[test]
    fn worst_geometry_wpp_frame_stays_within_cmd_budget() {
        use crate::cmd_buf::{
            CMD_BUFFER_ENTRIES, CmdBufBank, Phase1Shape, phase1_cmd_entries_upper_bound,
        };
        use crate::pigra_regs::argon::phase1::{NUM_SCALING_FACTORS, SLICE_PARAMS_MAX};
        use crate::v4l2_hevc::{HEVC_SLICE_TYPE_I, sps_flags};
        use core::cell::Cell;

        const CTBS: u32 = 512;
        static COL_BD: [u32; 2] = [0, CTBS];
        static ROW_BD: [u32; 2] = [0, CTBS];
        let sps = Sps {
            pic_width_in_luma_samples: 4096,
            pic_height_in_luma_samples: 4096,
            flags: sps_flags::FLAG_SCALING_LIST_ENABLED,
            ..Sps::default()
        };
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let scaling = [0u8; NUM_SCALING_FACTORS];
        let dec = DecodeParams::default();
        let buf: std::vec::Vec<Cell<u64>> = (0..CMD_BUFFER_ENTRIES).map(|_| Cell::new(0)).collect();
        let bank = CmdBufBank::new(&buf);
        let mut env = make_env(CTBS);
        let mut msgs = SliceMsgs::new();

        let total_ctbs = CTBS * CTBS;
        let slices = SLICE_PARAMS_MAX as u32;
        for i in 0..slices {
            let addr = i * (total_ctbs / slices);
            let prev = addr.saturating_sub(1);
            let s = DecState {
                log2_ctb_size: 3,
                pic_width_in_ctbs_y: CTBS,
                col_bd: &COL_BD,
                row_bd: &ROW_BD,
                ctb_width: CTBS,
                ctb_height: CTBS,
                start_ts: addr != 0,
                start_ctb_x: addr % CTBS,
                start_ctb_y: addr / CTBS,
                prev_ctb_x: prev % CTBS,
                prev_ctb_y: prev / CTBS,
                slice_idx: i,
                prev_reg_slicestart: env.reg_slicestart,
                ..make_dec_state_1tile(&sps, &sh)
            };
            wpp_decode_slice(
                &bank,
                &mut env,
                &s,
                &dec,
                &mut msgs,
                Some(&scaling),
                i + 1 == slices,
            )
            .expect("worst-geometry slice must emit");
        }

        let bound = phase1_cmd_entries_upper_bound(Phase1Shape {
            ctb_height: CTBS as usize,
            tiles: 1,
            slices: SLICE_PARAMS_MAX,
            scaling: true,
            wpp: true,
        });
        assert_eq!(bank.check(), Ok(()));
        assert!(
            bank.len() <= bound,
            "emitted {} > bound {}",
            bank.len(),
            bound
        );
        assert!(bound <= bank.capacity());
        // Every row after the first is entered exactly once: by a fill
        // (`STATUS = (row << 18) | (last_x << 5) | 2`, hevc_d_h265.c:984-985)
        // unless a slice itself starts at column 0 of that row.
        let fills = buf[..bank.len()]
            .iter()
            .map(|c| c.get())
            .filter(|&e| {
                (e & 0xffff) as usize == RPI_STATUS
                    && ((e >> 32) as u32) & 0x1f == STATUS_TILE_START
            })
            .count();
        let rows_opened_by_slices = (1..slices)
            .filter(|i| (i * (total_ctbs / slices)).is_multiple_of(CTBS))
            .count();
        assert_eq!(fills + rows_opened_by_slices, CTBS as usize - 1);
        std::println!(
            "worst WPP frame: emitted {} / bound {} / slot {}",
            bank.len(),
            bound,
            CMD_BUFFER_ENTRIES
        );
    }

    // ── tile_entry_fill tests ────────────────────────────────────────────────

    /// tile_entry_fill with no entries to fill (already at or past target)
    /// writes nothing (hevc_d_h265.c:1095-1097).
    #[test]
    fn tile_entry_fill_no_op_when_already_at_target() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            col_bd: &COL_BD_2TILE,
            row_bd: &ROW_BD_2TILE,
            tile_width: 2,
            tile_height: 1,
            ..make_dec_state_1tile(&sps, &sh)
        };
        // Set env already at tile (1, 0), the target: no fill needed.
        let mut env = DecEnv {
            entry_tile_x: 1,
            entry_tile_y: 0,
            entry_qp: 28,
            pic_height_in_ctbs_y: 3,
            ..DecEnv::default()
        };
        let bank = RecordingBank::new();
        tile_entry_fill(&bank, &mut env, &s, 1, 0).unwrap(); // last_tile=(1,0) == entry → no-op

        assert_eq!(
            bank.writes.borrow().len(),
            0,
            "no writes when already at target"
        );
    }

    /// tile_entry_fill with one entry to fill: emits STATUS, TRANSFER, then new_entry_point
    /// (hevc_d_h265.c:1109-1121).
    #[test]
    fn tile_entry_fill_one_entry() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            col_bd: &COL_BD_2TILE,
            row_bd: &ROW_BD_2TILE,
            tile_width: 2,
            tile_height: 1,
            ctb_width: 4,
            ctb_height: 3,
            ..make_dec_state_1tile(&sps, &sh)
        };
        // Start at tile (0,0); fill up to tile (1,0).
        let mut env = DecEnv {
            entry_tile_x: 0,
            entry_tile_y: 0,
            entry_qp: 28,
            pic_height_in_ctbs_y: 3,
            ..DecEnv::default()
        };
        let bank = RecordingBank::new();
        tile_entry_fill(&bank, &mut env, &s, 1, 0).unwrap();

        let writes = bank.writes.borrow();
        // First two writes: STATUS and TRANSFER (hevc_d_h265.c:1109-1111).
        // t_x=0, t_y=0: last_x = col_bd[1]-1 = 1, last_y = row_bd[1]-1 = 2.
        // STATUS = STATUS_TILE_START | (1 << CTB_COL_SHIFT) | (2 << CTB_ROW_SHIFT).
        let expected_status = STATUS_TILE_START | (1u32 << CTB_COL_SHIFT) | (2u32 << CTB_ROW_SHIFT);
        assert_eq!(
            writes[0],
            (RPI_STATUS, expected_status),
            "STATUS before fill"
        );
        assert_eq!(
            writes[1],
            (RPI_TRANSFER, PROB_RELOAD),
            "TRANSFER = PROB_RELOAD"
        );
        // After fill, env should be at tile (1,0), ctb col=col_bd[1]=2, ctb row=row_bd[0]=0.
        assert_eq!(env.entry_tile_x, 1, "entry_tile_x advanced to 1");
        assert_eq!(env.entry_tile_y, 0, "entry_tile_y still 0");
    }

    // ── decode_slice tests ───────────────────────────────────────────────────

    /// decode_slice with last_slice=true emits tile fills + final STATUS
    /// (hevc_d_h265.c:1189-1198).
    #[test]
    fn decode_slice_last_slice_emits_final_status() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            start_ts: false,
            ..make_dec_state_1tile(&sps, &sh)
        };
        let mut env = make_env(3);
        let mut msgs = SliceMsgs::new();
        let dec = DecodeParams::default();
        let bank = RecordingBank::new();

        let result = decode_slice(&bank, &mut env, &s, &dec, &mut msgs, None, true);
        assert!(result.is_ok(), "expected Ok, got {:?}", result);
        let writes = bank.writes.borrow();
        // Last write must be STATUS_SLICE_END | (ctb_width-1 << 5) | (ctb_height-1 << 18).
        // ctb_width=4, ctb_height=3 → (3 << 5) | (2 << 18).
        let expected_last = STATUS_SLICE_END | (3u32 << CTB_COL_SHIFT) | (2u32 << CTB_ROW_SHIFT);
        let last = writes.last().expect("must have writes");
        assert_eq!(
            last,
            &(RPI_STATUS, expected_last),
            "last write: final STATUS"
        );
    }

    /// decode_slice with last_slice=false does not emit the final STATUS.
    #[test]
    fn decode_slice_non_last_slice_no_final_status() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            start_ts: false,
            ..make_dec_state_1tile(&sps, &sh)
        };
        let mut env = make_env(3);
        let mut msgs = SliceMsgs::new();
        let dec = DecodeParams::default();
        let bank = RecordingBank::new();

        let result = decode_slice(&bank, &mut env, &s, &dec, &mut msgs, None, false);
        assert!(result.is_ok(), "expected Ok, got {:?}", result);
        let writes = bank.writes.borrow();
        // Must not end with a STATUS_SLICE_END write.
        if let Some(&(a, v)) = writes.last() {
            let is_final = a == RPI_STATUS && v & STATUS_SLICE_END != 0 && v & 0xfe != 0;
            assert!(
                !is_final,
                "non-last slice must not emit final STATUS with end-of-slice marker and column/row fields"
            );
        }
    }

    /// A dependent slice writes the `RPI_SLICESTART` of the independent slice
    /// before it (hevc_d_h265.c:689-698): slice 0 leaves its value in
    /// `env.reg_slicestart`, and slice 1 gets it as `prev_reg_slicestart`.
    #[test]
    fn decode_slice_dependent_reuses_prev_reg_slicestart() {
        let sps = make_sps_aligned();
        // slice_segment_addr chosen so independent-slice reg_slicestart is
        // non-trivial (row=4). pic_width_in_ctbs_y=30 makes 120 % 30 = 0 (col),
        // 120 / 30 = 4 (row), so reg_slicestart = 0 | (4 << 16) = 0x0004_0000.
        let sh_indep = SliceParams {
            slice_segment_addr: 120,
            ..SliceParams::default()
        };
        let sh_dep = SliceParams {
            // Another address, which must not reach the register.
            slice_segment_addr: 240,
            ..SliceParams::default()
        };
        let mut env = make_env(3);
        let mut msgs = SliceMsgs::new();
        let dec = DecodeParams::default();
        let bank = RecordingBank::new();

        // Slice 0, independent.
        let s0 = DecState {
            pic_width_in_ctbs_y: 30,
            dependent_slice_segment_flag: false,
            prev_reg_slicestart: 0,
            start_ts: false,
            ..make_dec_state_1tile(&sps, &sh_indep)
        };
        decode_slice(&bank, &mut env, &s0, &dec, &mut msgs, None, false)
            .expect("independent slice must succeed");
        const EXPECTED_SLICESTART: u32 = 0x0004_0000;
        assert_eq!(
            env.reg_slicestart, EXPECTED_SLICESTART,
            "env.reg_slicestart must reflect independent slice's computed value"
        );

        // Slice 1, dependent.
        let writes_before = bank.writes.borrow().len();
        drop(bank.writes.borrow());
        let s1 = DecState {
            pic_width_in_ctbs_y: 30,
            dependent_slice_segment_flag: true,
            prev_reg_slicestart: env.reg_slicestart,
            start_ts: false,
            ..make_dec_state_1tile(&sps, &sh_dep)
        };
        decode_slice(&bank, &mut env, &s1, &dec, &mut msgs, None, false)
            .expect("dependent slice must succeed");

        // The RPI_SLICESTART write of slice 1.
        let writes = bank.writes.borrow();
        let slice1_slicestart = writes[writes_before..]
            .iter()
            .find(|(a, _)| *a == RPI_SLICESTART)
            .expect("dependent slice must emit RPI_SLICESTART");
        assert_eq!(
            slice1_slicestart.1, EXPECTED_SLICESTART,
            "dependent slice's RPI_SLICESTART must equal independent slice's value"
        );
        assert_eq!(
            env.reg_slicestart, EXPECTED_SLICESTART,
            "env.reg_slicestart must remain unchanged across dependent slice"
        );
    }

    /// `env.dpbno_col` is unset at frame start (hevc_d_h265.c:1651), every P/B
    /// slice sets it while the frame's temporal MVP is on (:801-808), and I
    /// slices leave it alone, so the last P/B slice decides. In both modes, for
    /// the slices I, P (collocated index 1), I, P (index 0); without temporal
    /// MVP the same frame never sets it.
    #[test]
    fn dpbno_col_is_the_last_pb_slice_of_the_frame() {
        use crate::v4l2_hevc::{HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P};
        let sps = make_sps_aligned();
        let p_slice = |col: u8| {
            let mut sh = SliceParams {
                slice_type: HEVC_SLICE_TYPE_P,
                num_ref_idx_l0_active_minus1: 1,
                collocated_ref_idx: col,
                ..SliceParams::default()
            };
            sh.ref_idx_l0[..2].copy_from_slice(&[3, 5]);
            sh
        };
        let i_slice = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let frame = [i_slice, p_slice(1), i_slice, p_slice(0)];
        let dec = DecodeParams::default();
        for wpp in [false, true] {
            for (tmvp, want) in [
                (true, [None, Some(5), Some(5), Some(3)]),
                (false, [None; 4]),
            ] {
                let mut env = make_env(3);
                let mut msgs = SliceMsgs::new();
                let bank = RecordingBank::new();
                for (sh, want) in frame.iter().zip(want) {
                    let p = sh.slice_type == HEVC_SLICE_TYPE_P;
                    let s = DecState {
                        nb_refs_l0: if p { 2 } else { 0 },
                        max_num_merge_cand: if p { 5 } else { 0 },
                        slice_temporal_mvp: tmvp,
                        ..make_dec_state_1tile(&sps, sh)
                    };
                    let r = if wpp {
                        wpp_decode_slice(&bank, &mut env, &s, &dec, &mut msgs, None, false)
                    } else {
                        decode_slice(&bank, &mut env, &s, &dec, &mut msgs, None, false)
                    };
                    r.expect("slice decodes");
                    assert_eq!(
                        env.dpbno_col, want,
                        "wpp={wpp} tmvp={tmvp} type={}",
                        sh.slice_type
                    );
                }
            }
        }
    }

    /// end_previous_slice emits STATUS with prev_ctb coords (hevc_d_h265.c:1127-1141).
    #[test]
    fn end_previous_slice_emits_status_with_prev_coords() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = DecState {
            prev_ctb_x: 3,
            prev_ctb_y: 2,
            ..make_dec_state_1tile(&sps, &sh)
        };
        // env already at the right tile → tile_entry_fill is a no-op.
        let mut env = DecEnv {
            entry_tile_x: 0, // ctb_to_tile_x(s, 3) = 0 (only 1 tile col)
            entry_tile_y: 0, // ctb_to_tile_y(s, 2) = 0 (only 1 tile row)
            pic_height_in_ctbs_y: 3,
            ..DecEnv::default()
        };
        let bank = RecordingBank::new();
        end_previous_slice(&bank, &mut env, &s).unwrap();

        let writes = bank.writes.borrow();
        // Last write: STATUS = 1 | (3 << 5) | (2 << 18) (hevc_d_h265.c:1138-1139).
        let expected = STATUS_SLICE_END | (3u32 << CTB_COL_SHIFT) | (2u32 << CTB_ROW_SHIFT);
        assert_eq!(
            writes.last(),
            Some(&(RPI_STATUS, expected)),
            "end_previous_slice last write: STATUS with prev coords"
        );
    }

    /// ctb_to_tile_x with one tile column (1×1 frame): all CTBs map to tile 0.
    #[test]
    fn ctb_to_tile_x_one_tile() {
        let sps = make_sps_aligned();
        let sh = SliceParams::default();
        let s = make_dec_state_1tile(&sps, &sh);
        // col_bd=[0,4]; all CTBs 0–3 should map to tile 0.
        for x in 0..4u32 {
            assert_eq!(ctb_to_tile_x(&s, x), 0, "CTB {x} → tile 0 in 1-tile frame");
        }
    }

    // ── tile_bounds tests ────────────────────────────────────────────────────

    /// Build a PPS with the given tile geometry. Widths / heights are the raw
    /// `column_width_minus1` / `row_height_minus1` uAPI values (i.e. CTBs - 1).
    fn make_pps_tiles(
        tiles_enabled: bool,
        num_cols_m1: u8,
        num_rows_m1: u8,
        col_widths_m1: &[u8],
        row_heights_m1: &[u8],
    ) -> Pps {
        let mut pps = Pps::default();
        if tiles_enabled {
            pps.flags |= crate::v4l2_hevc::pps_flags::FLAG_TILES_ENABLED;
        }
        pps.num_tile_columns_minus1 = num_cols_m1;
        pps.num_tile_rows_minus1 = num_rows_m1;
        for (i, w) in col_widths_m1.iter().enumerate() {
            pps.column_width_minus1[i] = *w;
        }
        for (i, h) in row_heights_m1.iter().enumerate() {
            pps.row_height_minus1[i] = *h;
        }
        pps
    }

    /// TILES_ENABLED unset: a 1x1 grid; col_bd/row_bd hold only the frame
    /// bounds (hevc_d_h265.c:1376-1378).
    #[test]
    fn tile_bounds_tiles_disabled_returns_1x1() {
        let pps = make_pps_tiles(false, 0, 0, &[], &[]);
        let mut col_bd = [0u32; COL_BD_LEN];
        let mut row_bd = [0u32; ROW_BD_LEN];
        let (tw, th) = tile_bounds(&pps, 60, 34, &mut col_bd, &mut row_bd).expect("Ok");
        assert_eq!((tw, th), (1, 1));
        assert_eq!(col_bd[0], 0);
        assert_eq!(col_bd[1], 60);
        assert_eq!(row_bd[0], 0);
        assert_eq!(row_bd[1], 34);
    }

    /// A 2x2 grid on a 1080p frame of 32-pixel CTBs, 60x34 CTBs:
    /// column_width_minus1=[29], row_height_minus1=[16] give col_bd=[0,30,60],
    /// row_bd=[0,17,34] (hevc_d_h265.c:1392-1408).
    #[test]
    fn tile_bounds_2x2_uneven_1080p_ctb32() {
        let pps = make_pps_tiles(true, 1, 1, &[29], &[16]);
        let mut col_bd = [0u32; COL_BD_LEN];
        let mut row_bd = [0u32; ROW_BD_LEN];
        let (tw, th) = tile_bounds(&pps, 60, 34, &mut col_bd, &mut row_bd).expect("Ok");
        assert_eq!((tw, th), (2, 2));
        assert_eq!(&col_bd[..3], &[0u32, 30, 60]);
        assert_eq!(&row_bd[..3], &[0u32, 17, 34]);
    }

    /// num_tile_columns_minus1=20 is 21 columns, more than MAX_TILE_COLUMNS=20.
    #[test]
    fn tile_bounds_too_many_tiles_columns() {
        let pps = make_pps_tiles(true, 20, 0, &[], &[]);
        let mut col_bd = [0u32; COL_BD_LEN];
        let mut row_bd = [0u32; ROW_BD_LEN];
        assert_eq!(
            tile_bounds(&pps, 60, 34, &mut col_bd, &mut row_bd),
            Err(TileConfigError::TooManyTiles)
        );
    }

    /// Two columns, the first as wide as the frame: col_bd[1]=60 == ctb_width.
    #[test]
    fn tile_bounds_widths_exceed_frame() {
        let pps = make_pps_tiles(true, 1, 0, &[59], &[]);
        let mut col_bd = [0u32; COL_BD_LEN];
        let mut row_bd = [0u32; ROW_BD_LEN];
        assert_eq!(
            tile_bounds(&pps, 60, 34, &mut col_bd, &mut row_bd),
            Err(TileConfigError::BoundsExceedFrame)
        );
    }

    /// Userspace that leaves the size arrays empty for uniform spacing gets
    /// tiles of one CTB (a `minus1` of 0), and the last tile takes the rest.
    #[test]
    fn tile_bounds_zero_widths_2x2_documents_hazard() {
        let pps = make_pps_tiles(true, 1, 1, &[], &[]);
        let mut col_bd = [0u32; COL_BD_LEN];
        let mut row_bd = [0u32; ROW_BD_LEN];
        let (tw, th) = tile_bounds(&pps, 60, 34, &mut col_bd, &mut row_bd).expect("Ok");
        assert_eq!((tw, th), (2, 2));
        assert_eq!(&col_bd[..3], &[0u32, 1, 60]);
        assert_eq!(&row_bd[..3], &[0u32, 1, 34]);
    }

    // ── prev_rs_in_tile_scan oracle ──────────────────────────────────────────

    /// Upstream's tables, built as `fill_rs_to_ts` does
    /// (hevc_d_h265.c:1316-1346). Returns `(rs_to_ts, ts_to_rs)`.
    fn oracle_rs_ts_tables(
        col_bd: &[u32],
        row_bd: &[u32],
        tile_width: u32,
        tile_height: u32,
        ctb_width: u32,
        ctb_height: u32,
    ) -> (std::vec::Vec<u32>, std::vec::Vec<u32>) {
        let n = (ctb_width * ctb_height) as usize;
        let mut rs_to_ts = std::vec![0u32; n];
        let mut ts_to_rs = std::vec![0u32; n];
        let mut ts: u32 = 0;
        for ty in 0..tile_height {
            for tx in 0..tile_width {
                let x0 = col_bd[tx as usize];
                let x1 = col_bd[tx as usize + 1];
                let y0 = row_bd[ty as usize];
                let y1 = row_bd[ty as usize + 1];
                for y in y0..y1 {
                    for x in x0..x1 {
                        let rs = y * ctb_width + x;
                        rs_to_ts[rs as usize] = ts;
                        ts_to_rs[ts as usize] = rs;
                        ts += 1;
                    }
                }
            }
        }
        (rs_to_ts, ts_to_rs)
    }

    fn assert_oracle_matches(col_bd: &[u32], row_bd: &[u32], tw: u32, th: u32, cw: u32, ch: u32) {
        let (rs_to_ts, ts_to_rs) = oracle_rs_ts_tables(col_bd, row_bd, tw, th, cw, ch);
        let n = cw * ch;
        for rs in 1..n {
            let ts = rs_to_ts[rs as usize];
            let expected = if ts == 0 {
                0
            } else {
                ts_to_rs[(ts - 1) as usize]
            };
            let got = prev_rs_in_tile_scan(col_bd, row_bd, tw, th, cw, rs);
            assert_eq!(
                got, expected,
                "rs={rs} tw={tw} th={th} cw={cw} ch={ch}: got={got} expected={expected}"
            );
        }
    }

    /// With one tile the CTB before is rs-1. That is every WPP frame, because
    /// WPP with tiles is refused (hevc_d_h265.c:2496-2503).
    #[test]
    fn prev_rs_in_tile_scan_1x1_is_rs_minus_1() {
        let col_bd = [0u32, 8];
        let row_bd = [0u32, 4];
        for rs in 1..32u32 {
            let got = prev_rs_in_tile_scan(&col_bd, &row_bd, 1, 1, 8, rs);
            assert_eq!(got, rs - 1, "1x1 degenerate: rs={rs}");
        }
    }

    /// Equal to upstream's tables for four tile shapes.
    #[test]
    fn prev_rs_in_tile_scan_matches_oracle_2x2_uneven() {
        // ctb 8x4, col_bd=[0,4,8], row_bd=[0,2,4].
        let col_bd = [0u32, 4, 8];
        let row_bd = [0u32, 2, 4];
        assert_oracle_matches(&col_bd, &row_bd, 2, 2, 8, 4);
    }

    #[test]
    fn prev_rs_in_tile_scan_matches_oracle_3x1() {
        // ctb 9x3, col_bd=[0,3,6,9], row_bd=[0,3].
        let col_bd = [0u32, 3, 6, 9];
        let row_bd = [0u32, 3];
        assert_oracle_matches(&col_bd, &row_bd, 3, 1, 9, 3);
    }

    #[test]
    fn prev_rs_in_tile_scan_matches_oracle_1x3() {
        // ctb 4x9, col_bd=[0,4], row_bd=[0,3,6,9].
        let col_bd = [0u32, 4];
        let row_bd = [0u32, 3, 6, 9];
        assert_oracle_matches(&col_bd, &row_bd, 1, 3, 4, 9);
    }

    #[test]
    fn prev_rs_in_tile_scan_matches_oracle_4x4() {
        // ctb 8x8 evenly divided.
        let col_bd = [0u32, 2, 4, 6, 8];
        let row_bd = [0u32, 2, 4, 6, 8];
        assert_oracle_matches(&col_bd, &row_bd, 4, 4, 8, 8);
    }
}
