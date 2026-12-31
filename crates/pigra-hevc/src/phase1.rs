// SPDX-License-Identifier: GPL-2.0-only
//! The state of one slice and its Phase 1 registers: [`build_dec_state`]
//! mirrors the slice loop of `hevc_d_h265_setup` (hevc_d_h265.c:1787-1869), the
//! encoders mirror `slice_reg_const` (:605-621) and `new_slice_segment`
//! (:625-699).
//!
//! The encoders only compute register values; `program_slice_segment`,
//! `program_slice_const` and `new_slice_segment` write them.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::phase1::{RPI_PPS, RPI_SLICE, RPI_SLICESTART, RPI_SPS0, RPI_SPS1};

use super::v4l2_hevc::{HEVC_SLICE_TYPE_B, pps_flags, slice_flags, sps_flags};

/// The part of `struct hevc_d_dec_state` (hevc_d_h265.c:216-263) that the
/// decode functions of this crate read, for one slice. [`build_dec_state`]
/// fills it.
#[derive(Debug, Clone, Copy)]
pub struct DecState<'a> {
    pub sps: &'a super::v4l2_hevc::Sps,
    pub pps: &'a super::v4l2_hevc::Pps,
    pub sh: &'a super::v4l2_hevc::SliceParams,

    /// `s->log2_ctb_size` (hevc_d_h265.c:1356-1357).
    pub log2_ctb_size: u8,
    /// `s->max_num_merge_cand`, 0 for an I slice (hevc_d_h265.c:1832-1834).
    pub max_num_merge_cand: u8,
    /// `s->nb_refs[L0]` (hevc_d_h265.c:1839-1841).
    pub nb_refs_l0: u8,
    /// `s->nb_refs[L1]` (hevc_d_h265.c:1842-1844).
    pub nb_refs_l1: u8,
    /// `de->pic_width_in_ctbs_y`. Splits `slice_segment_addr` into column and
    /// row.
    pub pic_width_in_ctbs_y: u32,
    /// `s->mk_aux`: Phase 2 writes the motion vectors of this picture to
    /// memory (`mk_config2`).
    pub mk_aux: bool,
    /// `s->slice_temporal_mvp`. Used by `mk_config2` and `pre_slice_decode`.
    pub slice_temporal_mvp: bool,
    /// `s->dependent_slice_segment_flag`: `encode_slicestart` then returns
    /// `prev_reg_slicestart`.
    pub dependent_slice_segment_flag: bool,
    /// `de->reg_slicestart` as the previous slice left it. Read only for a
    /// dependent slice segment.
    pub prev_reg_slicestart: u32,
    /// `s->start_ts != 0`: the slice does not start at the first CTB of the
    /// picture, so it is not the first slice. The first slice writes the scaling
    /// factors; the others first end the slice before them.
    pub start_ts: bool,
    /// `s->slice_qp` (hevc_d_h265.c:1831). Can be negative.
    pub slice_qp: i32,

    // -----------------------------------------------------------------------
    // Position of the slice, for `decode_slice` and `wpp_decode_slice`.
    // -----------------------------------------------------------------------
    /// `s->col_bd`, `tile_width + 1` entries: the first CTB column of each tile
    /// column, then one past the last CTB column (hevc_d_h265.c:1392-1399).
    pub col_bd: &'a [u32],
    /// `s->row_bd`, `tile_height + 1` entries, the same for rows
    /// (hevc_d_h265.c:1401-1408).
    pub row_bd: &'a [u32],
    /// `s->tile_width`: number of tile columns.
    pub tile_width: u32,
    /// `s->tile_height`: number of tile rows.
    pub tile_height: u32,
    /// `s->ctb_width`: frame width in CTBs (hevc_d_h265.c:1361-1363).
    pub ctb_width: u32,
    /// `s->ctb_height`: frame height in CTBs (hevc_d_h265.c:1364-1366).
    pub ctb_height: u32,
    /// `s->start_ctb_x`: column of the slice's first CTB (hevc_d_h265.c:1864).
    pub start_ctb_x: u32,
    /// `s->start_ctb_y`: row of the slice's first CTB (hevc_d_h265.c:1865).
    pub start_ctb_y: u32,
    /// `s->prev_ctb_x`: column of the previous slice's last CTB
    /// (hevc_d_h265.c:1868).
    pub prev_ctb_x: u32,
    /// `s->prev_ctb_y`: row of the previous slice's last CTB
    /// (hevc_d_h265.c:1869).
    pub prev_ctb_y: u32,
    /// `s->slice_idx`: index of the slice in the frame, for
    /// `program_slicecmds`.
    pub slice_idx: u32,
    /// `s->data_len`: bytes of bitstream of this slice, for `write_bitstream`.
    pub data_len: u32,
    /// `s->src_addr`: DMA address of the bitstream buffer, for
    /// `write_bitstream`.
    pub src_addr: u64,
}

/// `RPI_BFNUM` includes the byte with `rbsp_stop_one_bit`, which is not part
/// of `slice_segment_data` but is almost always in the input stream
/// (hevc_d_h265.c:1822-1827).
const RBSP_STOP_BYTES: u32 = 1;

/// Errors returned by [`slice_data_len`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SliceDataError {
    /// `old_bits` is set and `bit_size` does not reach past `data_byte_offset`
    /// (hevc_d_h265.c:1808-1813). Compared in `u64`, so that an offset of 2^29
    /// or more does not wrap.
    BitSizeNotPastOffset {
        data_byte_offset: u32,
        bit_size: u32,
    },
    /// The slice data ends past the bytes that userspace filled into the
    /// OUTPUT buffer (hevc_d_h265.c:1815-1821). `bit_size` is the value
    /// upstream prints, without the offset if `old_bits` is set (:1790-1791).
    SliceOverrunsBuffer {
        data_byte_offset: u32,
        bit_size: u32,
        byte_size: u32,
        bytesused: u32,
    },
}

/// `s->data_len`, the value of `RPI_BFNUM`, for one slice: mirror of
/// hevc_d_h265.c:1790-1829.
///
/// `old_bits` is set for the single-plane `NV12[_10]_COL128` CAPTURE formats
/// (:1671; [`super::capture::OutLayout::old_bits`]): `bit_size` then counts
/// from the start of the buffer, not from `data_byte_offset`. Upstream
/// subtracts the offset first and may wrap, but refuses those slices
/// afterwards (:1808-1813); here the refusal comes first.
///
/// A slice whose data ends past `bytesused` is refused, whatever the size of
/// the two values: nothing here wraps, as upstream's `DIV_ROUND_UP_POW2`
/// (:1792) and `u64` sum (:1815) do not.
///
/// `bytesused` is `run->src->planes[0].bytesused`, the bytes that userspace
/// filled in, not the size of the buffer.
pub fn slice_data_len(
    bit_size: u32,
    data_byte_offset: u32,
    bytesused: u32,
    old_bits: bool,
) -> Result<u32, SliceDataError> {
    // hevc_d_h265.c:1808-1813: `sh->bit_size <= 8 * (u64)data_byte_offset`.
    // Past it the u64 difference is below `bit_size`, so the cast is lossless.
    let bit_size = if old_bits {
        let offset_bits = u64::from(data_byte_offset) * u64::from(u8::BITS);
        let rest = u64::from(bit_size)
            .checked_sub(offset_bits)
            .filter(|&rest| rest != 0)
            .ok_or(SliceDataError::BitSizeNotPastOffset {
                data_byte_offset,
                bit_size,
            })?;
        rest as u32
    } else {
        bit_size
    };
    // hevc_d_h265.c:1792.
    let byte_size = bit_size.div_ceil(u8::BITS);
    let overrun = SliceDataError::SliceOverrunsBuffer {
        data_byte_offset,
        bit_size,
        byte_size,
        bytesused,
    };
    // hevc_d_h265.c:1815-1821. A sum that does not fit u32 is larger than
    // any `bytesused`.
    let end = data_byte_offset.checked_add(byte_size).ok_or(overrun)?;
    if end > bytesused {
        return Err(overrun);
    }
    // hevc_d_h265.c:1828-1829. `bytesused - data_byte_offset` cannot
    // underflow: `data_byte_offset <= end <= bytesused` on this path.
    Ok(core::cmp::min(
        bit_size / u8::BITS + RBSP_STOP_BYTES,
        bytesused - data_byte_offset,
    ))
}

/// Errors returned by [`check_slice_segment_addr`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SliceAddrError {
    /// The first slice of a request does not start at CTB 0: the first slice
    /// segment of the picture is missing (truncated stream, seek into a
    /// picture). `try_ctrl_slice_params` refuses this when the control is set
    /// (hevc_d_h265.c:2535-2539); upstream does not check it again when it
    /// decodes.
    NewFrameMidPicture { slice_segment_addr: u32 },
    /// The address is past the last CTB of the picture
    /// (hevc_d_h265.c:1801-1806).
    PastPicture {
        slice_segment_addr: u32,
        ctb_count: u32,
    },
}

/// Checks the address of every slice before its `DecState` is built.
/// `ctb_count` is the number of CTBs of the picture (`s->ctb_size`,
/// hevc_d_h265.c:1367).
///
/// A first slice that does not start at CTB 0 would have `start_ts` set, and
/// `decode_slice` / `wpp_decode_slice` would then end a previous slice that
/// does not exist, in rows or tiles that were never entered.
pub fn check_slice_segment_addr(
    slice_idx: u32,
    slice_segment_addr: u32,
    ctb_count: u32,
) -> Result<(), SliceAddrError> {
    if slice_idx == 0 && slice_segment_addr != 0 {
        return Err(SliceAddrError::NewFrameMidPicture { slice_segment_addr });
    }
    if slice_segment_addr >= ctb_count {
        return Err(SliceAddrError::PastPicture {
            slice_segment_addr,
            ctb_count,
        });
    }
    Ok(())
}

/// `MaxNumMergeCand = 5 - five_minus_max_num_merge_cand` (H.265 7.4.7.1);
/// the `5` upstream writes inline at hevc_d_h265.c:1834.
pub const MAX_NUM_MERGE_CAND_BASE: u8 = 5;
/// The `26` of `SliceQpY = 26 + init_qp_minus26 + slice_qp_delta`
/// (H.265 7.4.7.1; hevc_d_h265.c:1831).
pub const SLICE_QP_BIAS: i32 = 26;
/// `is_ref_unit_type` (hevc_d_h265.c:1573-1579): a NAL unit type with any
/// bit set outside this mask is a reference unit type.
pub const NON_REF_NAL_UNIT_TYPE_MASK: u32 = 0x0e;

/// Frame-scoped inputs of [`build_dec_state`]: one per request, shared by
/// every slice of the frame (upstream's `s` fields set before the slice
/// loop, hevc_d_h265.c:1581-1783).
#[derive(Debug, Clone, Copy)]
pub struct SliceFrame<'a> {
    pub sps: &'a super::v4l2_hevc::Sps,
    pub pps: &'a super::v4l2_hevc::Pps,
    /// `s->col_bd[..=tile_width]` (hevc_d_h265.c:1392-1399).
    pub col_bd: &'a [u32],
    /// `s->row_bd[..=tile_height]` (hevc_d_h265.c:1401-1408).
    pub row_bd: &'a [u32],
    pub tile_width: u32,
    pub tile_height: u32,
    /// `s->ctb_width` / `s->ctb_height` (hevc_d_h265.c:1361-1366).
    pub ctb_width: u32,
    pub ctb_height: u32,
    /// `s->src_addr`, the OUTPUT buffer's DMA address (hevc_d_h265.c:1778).
    pub src_addr: u64,
    /// `run->src->planes[0].bytesused` (hevc_d_h265.c:1815).
    pub src_size: u32,
    /// `s->slice_temporal_mvp`, from slice 0; it is the same for all slices of
    /// a picture (hevc_d_h265.c:1613-1614, :1751-1755).
    pub slice_temporal_mvp: bool,
    /// `old_bits` of the CAPTURE format (hevc_d_h265.c:1602, :1671):
    /// [`super::capture::OutLayout::old_bits`], read by [`slice_data_len`].
    pub old_bits: bool,
}

/// Errors returned by [`build_dec_state`]. Each one ends the frame, as
/// upstream's `goto fail` does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecStateError {
    /// `log2_min_luma_coding_block_size_minus3 + 3 +
    /// log2_diff_max_min_luma_coding_block_size` does not fit `u8`.
    /// `try_ctrl_sps` accepts no such SPS (hevc_d_h265.c:2466).
    Log2CtbOverflow {
        log2_min_cb_minus3: u8,
        log2_diff_max_min: u8,
    },
    /// `slice_type` is not B, P or I. `try_ctrl_slice_params` accepts no such
    /// slice (hevc_d_h265.c:2542-2549).
    SliceTypeOutOfRange { slice_type: u8 },
    /// `five_minus_max_num_merge_cand > 5` on a P/B slice.
    /// `try_ctrl_slice_params` accepts at most 4 (hevc_d_h265.c:2554-2555).
    MergeCandUnderflow { five_minus_max_num_merge_cand: u8 },
    /// [`check_slice_segment_addr`] refused the slice.
    SliceAddr(SliceAddrError),
    /// [`slice_data_len`] refused the slice.
    SliceData(SliceDataError),
}

/// The [`DecState`] of one slice: what upstream derives in its slice loop
/// (hevc_d_h265.c:1787-1869), from the slice header and the frame's
/// [`SliceFrame`]. The kernel module logs each [`DecStateError`].
///
/// `prev_reg_slicestart` is `de->reg_slicestart` (:170): 0 for the first slice,
/// then the result of `new_slice_segment` for the slice before. Only a
/// dependent slice reads it (:689-698).
///
/// The `u8` arithmetic and `slice_type` are checked here, although the control
/// checks upstream has as well accept no value that fails.
pub fn build_dec_state<'a>(
    f: &SliceFrame<'a>,
    sh: &'a super::v4l2_hevc::SliceParams,
    slice_idx: u32,
    prev_reg_slicestart: u32,
) -> Result<DecState<'a>, DecStateError> {
    use super::v4l2_hevc::{HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P};
    use crate::pigra_regs::argon::sps_limits::LOG2_MIN_CB_SIZE_BIAS;

    let sps = f.sps;
    let pps = f.pps;
    // hevc_d_h265.c:1356-1357.
    let log2_ctb_size = u32::from(sps.log2_min_luma_coding_block_size_minus3)
        .checked_add(LOG2_MIN_CB_SIZE_BIAS)
        .and_then(|v| v.checked_add(u32::from(sps.log2_diff_max_min_luma_coding_block_size)))
        .and_then(|v| u8::try_from(v).ok())
        .ok_or(DecStateError::Log2CtbOverflow {
            log2_min_cb_minus3: sps.log2_min_luma_coding_block_size_minus3,
            log2_diff_max_min: sps.log2_diff_max_min_luma_coding_block_size,
        })?;

    // `V4L2_HEVC_SLICE_TYPE_{B,P,I}` = 0/1/2 (v4l2-controls.h:2152-2154);
    // the V4L2 core does not range-check it.
    if sh.slice_type > HEVC_SLICE_TYPE_I {
        return Err(DecStateError::SliceTypeOutOfRange {
            slice_type: sh.slice_type,
        });
    }

    // hevc_d_h265.c:1832-1834: 0 for an I slice (no merge mode).
    let max_num_merge_cand = if sh.slice_type == HEVC_SLICE_TYPE_I {
        0
    } else {
        MAX_NUM_MERGE_CAND_BASE
            .checked_sub(sh.five_minus_max_num_merge_cand)
            .ok_or(DecStateError::MergeCandUnderflow {
                five_minus_max_num_merge_cand: sh.five_minus_max_num_merge_cand,
            })?
    };

    // hevc_d_h265.c:1831.
    let slice_qp = SLICE_QP_BIAS + i32::from(pps.init_qp_minus26) + i32::from(sh.slice_qp_delta);

    // hevc_d_h265.c:1839-1844: L0 for P and B, L1 for B only.
    let (nb_refs_l0, nb_refs_l1) = if sh.slice_type == HEVC_SLICE_TYPE_P {
        (sh.num_ref_idx_l0_active_minus1.saturating_add(1), 0)
    } else if sh.slice_type == HEVC_SLICE_TYPE_B {
        (
            sh.num_ref_idx_l0_active_minus1.saturating_add(1),
            sh.num_ref_idx_l1_active_minus1.saturating_add(1),
        )
    } else {
        (0, 0)
    };

    // hevc_d_h265.c:1761-1765 with `is_ref_unit_type` (:1573-1579). Upstream
    // reads the header of slice 0; this reads the slice's own, but only the
    // `mk_aux` of slice 0 is used, for Phase 2.
    let use_aux = (sps.flags & sps_flags::FLAG_SPS_TEMPORAL_MVP_ENABLED) != 0;
    let is_ref_unit_type = (u32::from(sh.nal_unit_type) & !NON_REF_NAL_UNIT_TYPE_MASK) != 0;
    let mk_aux =
        use_aux && (sps.sps_max_sub_layers_minus1 >= sh.nuh_temporal_id_plus1 || is_ref_unit_type);

    // hevc_d_h265.c:1801-1806 on every slice, plus the slice-0 test
    // `try_ctrl_slice_params` makes (:2535-2539).
    let slice_addr = sh.slice_segment_addr;
    check_slice_segment_addr(
        slice_idx,
        slice_addr,
        f.ctb_width.saturating_mul(f.ctb_height),
    )
    .map_err(DecStateError::SliceAddr)?;

    // hevc_d_h265.c:1863-1869. Address 0 is the first CTB in both scan orders
    // (fill_rs_to_ts, :1316-1346), so `start_ts` is not 0 when the address is
    // not 0.
    let start_ts = slice_addr != 0;
    let ctb_width = f.ctb_width.max(1);
    let prev_rs = if start_ts {
        super::decode_slice::prev_rs_in_tile_scan(
            f.col_bd,
            f.row_bd,
            f.tile_width,
            f.tile_height,
            f.ctb_width,
            slice_addr,
        )
    } else {
        0
    };

    // hevc_d_h265.c:1835-1837.
    let dependent_slice_segment_flag = (sh.flags & slice_flags::FLAG_DEPENDENT_SLICE_SEGMENT) != 0;

    // hevc_d_h265.c:1790-1829.
    let data_len = slice_data_len(sh.bit_size, sh.data_byte_offset, f.src_size, f.old_bits)
        .map_err(DecStateError::SliceData)?;

    Ok(DecState {
        sps,
        pps,
        sh,
        log2_ctb_size,
        max_num_merge_cand,
        nb_refs_l0,
        nb_refs_l1,
        pic_width_in_ctbs_y: f.ctb_width,
        mk_aux,
        slice_temporal_mvp: f.slice_temporal_mvp,
        dependent_slice_segment_flag,
        prev_reg_slicestart,
        start_ts,
        slice_qp,
        col_bd: f.col_bd,
        row_bd: f.row_bd,
        tile_width: f.tile_width,
        tile_height: f.tile_height,
        ctb_width: f.ctb_width,
        ctb_height: f.ctb_height,
        start_ctb_x: slice_addr % ctb_width,
        start_ctb_y: slice_addr / ctb_width,
        prev_ctb_x: prev_rs % ctb_width,
        prev_ctb_y: prev_rs / ctb_width,
        slice_idx,
        data_len,
        src_addr: f.src_addr,
    })
}

/// Mirror of `slice_reg_const` (hevc_d_h265.c:605-621): `RPI_SLICE` without
/// the size of the last CTB, which `write_slice` adds.
pub fn slice_reg_const(s: &DecState<'_>) -> u32 {
    let mut x = (s.max_num_merge_cand as u32)
        | ((s.nb_refs_l0 as u32) << 4)
        | ((s.nb_refs_l1 as u32) << 8)
        | ((s.sh.slice_type as u32) << 12);
    if s.sh.flags & slice_flags::FLAG_SLICE_SAO_LUMA != 0 {
        x |= 1 << 14;
    }
    if s.sh.flags & slice_flags::FLAG_SLICE_SAO_CHROMA != 0 {
        x |= 1 << 15;
    }
    if s.sh.slice_type == HEVC_SLICE_TYPE_B && s.sh.flags & slice_flags::FLAG_MVD_L1_ZERO != 0 {
        x |= 1 << 16;
    }
    x
}

/// Value of RPI_SPS0 (hevc_d_h265.c:631-643).
pub fn encode_sps0(s: &DecState<'_>) -> u32 {
    let sps = s.sps;
    (sps.log2_min_luma_coding_block_size_minus3 as u32 + 3)
        | ((s.log2_ctb_size as u32) << 4)
        | ((sps.log2_min_luma_transform_block_size_minus2 as u32 + 2) << 8)
        | ((sps.log2_min_luma_transform_block_size_minus2 as u32
            + 2
            + sps.log2_diff_max_min_luma_transform_block_size as u32)
            << 12)
        | ((sps.bit_depth_luma_minus8 as u32 + 8) << 16)
        | ((sps.bit_depth_chroma_minus8 as u32 + 8) << 20)
        | ((sps.max_transform_hierarchy_depth_intra as u32) << 24)
        | ((sps.max_transform_hierarchy_depth_inter as u32) << 28)
}

/// Value of RPI_SPS1 (hevc_d_h265.c:645-662).
pub fn encode_sps1(s: &DecState<'_>) -> u32 {
    let sps = s.sps;
    let chroma_idc = if sps.flags & sps_flags::FLAG_SEPARATE_COLOUR_PLANE != 0 {
        0
    } else {
        sps.chroma_format_idc as u32
    };
    (sps.pcm_sample_bit_depth_luma_minus1 as u32 + 1)
        | ((sps.pcm_sample_bit_depth_chroma_minus1 as u32 + 1) << 4)
        | ((sps.log2_min_pcm_luma_coding_block_size_minus3 as u32 + 3) << 8)
        | ((sps.log2_min_pcm_luma_coding_block_size_minus3 as u32
            + 3
            + sps.log2_diff_max_min_pcm_luma_coding_block_size as u32)
            << 12)
        | (chroma_idc << 16)
        | ((if sps.flags & sps_flags::FLAG_AMP_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 18)
        | ((if sps.flags & sps_flags::FLAG_PCM_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 19)
        | ((if sps.flags & sps_flags::FLAG_SCALING_LIST_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 20)
        | ((if sps.flags & sps_flags::FLAG_STRONG_INTRA_SMOOTHING_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 21)
}

/// Value of RPI_PPS (hevc_d_h265.c:664-683).
///
/// `diff_cu_qp_delta_depth` comes unchecked from userspace when
/// `CU_QP_DELTA_ENABLED` is set (v4l2-ctrls-core.c:1269-1271). Upstream refuses
/// one larger than `log2_ctb_size` in `updated_ps` (hevc_d_h265.c:1358-1359);
/// here the subtraction (:666) fails, and with it the frame.
pub fn encode_pps(s: &DecState<'_>) -> Result<u32, NewSliceSegmentError> {
    let pps = s.pps;
    let sh = s.sh;
    let cb_offset = ((pps.pps_cb_qp_offset as i32 + sh.slice_cb_qp_offset as i32) & 0xff) as u32;
    let cr_offset = ((pps.pps_cr_qp_offset as i32 + sh.slice_cr_qp_offset as i32) & 0xff) as u32;
    let cu_qp_delta_log2 = s
        .log2_ctb_size
        .checked_sub(pps.diff_cu_qp_delta_depth)
        .ok_or(NewSliceSegmentError::CuQpDeltaDepthExceedsCtb {
            log2_ctb_size: s.log2_ctb_size,
            diff_cu_qp_delta_depth: pps.diff_cu_qp_delta_depth,
        })?;
    Ok((cu_qp_delta_log2 as u32)
        | ((if pps.flags & pps_flags::FLAG_CU_QP_DELTA_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 4)
        | ((if pps.flags & pps_flags::FLAG_TRANSQUANT_BYPASS_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 5)
        | ((if pps.flags & pps_flags::FLAG_TRANSFORM_SKIP_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 6)
        | ((if pps.flags & pps_flags::FLAG_SIGN_DATA_HIDING_ENABLED != 0 {
            1u32
        } else {
            0
        }) << 7)
        | (cb_offset << 8)
        | (cr_offset << 16)
        | ((if pps.flags & pps_flags::FLAG_CONSTRAINED_INTRA_PRED != 0 {
            1u32
        } else {
            0
        }) << 24))
}

/// Value of RPI_SLICESTART (hevc_d_h265.c:689-696): column and row of the
/// slice's first CTB, or `prev_reg_slicestart` for a dependent slice segment.
pub fn encode_slicestart(s: &DecState<'_>) -> u32 {
    if !s.dependent_slice_segment_flag {
        let ctb_col = s.sh.slice_segment_addr % s.pic_width_in_ctbs_y;
        let ctb_row = s.sh.slice_segment_addr / s.pic_width_in_ctbs_y;
        ctb_col | (ctb_row << 16)
    } else {
        s.prev_reg_slicestart
    }
}

/// [`new_slice_segment`] without the scaling factors: RPI_SPS0, RPI_SPS1,
/// RPI_PPS and RPI_SLICESTART. Returns the value of RPI_SLICESTART.
pub fn program_slice_segment<B: MmioBank>(
    bank: &B,
    s: &DecState<'_>,
) -> Result<u32, NewSliceSegmentError> {
    bank.write32(RPI_SPS0, encode_sps0(s));
    bank.write32(RPI_SPS1, encode_sps1(s));
    bank.write32(RPI_PPS, encode_pps(s)?);
    let slicestart = encode_slicestart(s);
    bank.write32(RPI_SLICESTART, slicestart);
    Ok(slicestart)
}

/// Writes `slice_reg_const` alone to `RPI_SLICE`. A decode uses `write_slice`,
/// which adds the size of the last CTB.
pub fn program_slice_const<B: MmioBank>(bank: &B, s: &DecState<'_>) {
    bank.write32(RPI_SLICE, slice_reg_const(s));
}

/// Mirror of `new_slice_segment` (hevc_d_h265.c:625-699): RPI_SPS0, RPI_SPS1,
/// RPI_PPS, for the first slice of a frame the scaling factors if the SPS has
/// SCALING_LIST_ENABLED (:685-687), and RPI_SLICESTART.
///
/// `scaling_factors` may be `None` if they are not needed.
///
/// Returns the value of RPI_SLICESTART, upstream's `de->reg_slicestart`, for a
/// dependent slice after this one.
pub fn new_slice_segment<B: MmioBank>(
    bank: &B,
    s: &DecState<'_>,
    scaling_factors: Option<&[u8]>,
) -> Result<u32, NewSliceSegmentError> {
    bank.write32(RPI_SPS0, encode_sps0(s));
    bank.write32(RPI_SPS1, encode_sps1(s));
    bank.write32(RPI_PPS, encode_pps(s)?);

    let scaling_list_enabled =
        s.sps.flags & super::v4l2_hevc::sps_flags::FLAG_SCALING_LIST_ENABLED != 0;
    if !s.start_ts && scaling_list_enabled {
        let factors = scaling_factors.ok_or(NewSliceSegmentError::ScalingFactorsRequired)?;
        super::phase1_writers::write_scaling_factors(bank, factors)
            .map_err(NewSliceSegmentError::WriteScalingFactors)?;
    }

    let slicestart = encode_slicestart(s);
    bank.write32(RPI_SLICESTART, slicestart);
    Ok(slicestart)
}

/// Errors returned by [`new_slice_segment`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NewSliceSegmentError {
    /// This is the first slice, the SPS has SCALING_LIST_ENABLED, and the
    /// caller gave no scaling factors.
    ScalingFactorsRequired,
    /// `write_scaling_factors` refused the buffer because of its length.
    WriteScalingFactors(super::phase1_writers::Phase1WriteError),
    /// `pps.diff_cu_qp_delta_depth > s.log2_ctb_size` (hevc_d_h265.c:1358-1359;
    /// see [`encode_pps`]).
    CuQpDeltaDepthExceedsCtb {
        log2_ctb_size: u8,
        diff_cu_qp_delta_depth: u8,
    },
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::argon::phase1::{RPI_PPS, RPI_SLICESTART, RPI_SPS0, RPI_SPS1};
    use crate::v4l2_hevc::{
        HEVC_SLICE_TYPE_B, HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P, Pps, SliceParams, Sps, pps_flags,
        slice_flags, sps_flags,
    };
    use pigra_test_bank::RecordingBank;

    fn default_state<'a>(sps: &'a Sps, pps: &'a Pps, sh: &'a SliceParams) -> DecState<'a> {
        DecState {
            sps,
            pps,
            sh,
            log2_ctb_size: 4,
            max_num_merge_cand: 5,
            nb_refs_l0: 1,
            nb_refs_l1: 0,
            pic_width_in_ctbs_y: 30,
            mk_aux: false,
            slice_temporal_mvp: false,
            dependent_slice_segment_flag: false,
            prev_reg_slicestart: 0,
            slice_qp: 0,
            start_ts: false,
            // The encoders do not read the fields below.
            col_bd: &[],
            row_bd: &[],
            tile_width: 0,
            tile_height: 0,
            ctb_width: 0,
            ctb_height: 0,
            start_ctb_x: 0,
            start_ctb_y: 0,
            prev_ctb_x: 0,
            prev_ctb_y: 0,
            slice_idx: 0,
            data_len: 0,
            src_addr: 0,
        }
    }

    #[test]
    fn slice_reg_const_basic_i_slice() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            ..SliceParams::default()
        };
        let s = DecState {
            max_num_merge_cand: 3,
            nb_refs_l0: 2,
            nb_refs_l1: 1,
            ..default_state(&sps, &pps, &sh)
        };

        let v = slice_reg_const(&s);

        // max_num_merge_cand at bits 0–3
        assert_eq!(v & 0xf, 3);
        // nb_refs_l0 at bits 4–7
        assert_eq!((v >> 4) & 0xf, 2);
        // nb_refs_l1 at bits 8–11
        assert_eq!((v >> 8) & 0xf, 1);
        // slice_type at bits 12–13
        assert_eq!((v >> 12) & 0x3, HEVC_SLICE_TYPE_I as u32);
        // bits 14, 15, 16 must be zero
        assert_eq!(v & (1 << 14), 0);
        assert_eq!(v & (1 << 15), 0);
        assert_eq!(v & (1 << 16), 0);
    }

    #[test]
    fn slice_reg_const_b_with_mvd_l1_zero() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            flags: slice_flags::FLAG_MVD_L1_ZERO,
            ..SliceParams::default()
        };
        let s = default_state(&sps, &pps, &sh);

        let v = slice_reg_const(&s);

        // bit 16 must be set for B + MVD_L1_ZERO
        assert_ne!(v & (1 << 16), 0);
    }

    #[test]
    fn slice_reg_const_p_with_mvd_l1_zero() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            flags: slice_flags::FLAG_MVD_L1_ZERO,
            ..SliceParams::default()
        };
        let s = default_state(&sps, &pps, &sh);

        let v = slice_reg_const(&s);

        // bit 16 (MVD_L1_ZERO) is for B slices only
        assert_eq!(v & (1 << 16), 0);
    }

    #[test]
    fn slice_reg_const_sao_flags() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            flags: slice_flags::FLAG_SLICE_SAO_LUMA | slice_flags::FLAG_SLICE_SAO_CHROMA,
            ..SliceParams::default()
        };
        let s = default_state(&sps, &pps, &sh);

        let v = slice_reg_const(&s);

        assert_ne!(v & (1 << 14), 0, "SAO_LUMA bit 14 must be set");
        assert_ne!(v & (1 << 15), 0, "SAO_CHROMA bit 15 must be set");
    }

    #[test]
    fn encode_sps0_pi5_typical() {
        // 8-bit, 4x4 minimum CB (log2_min_luma_coding_block_size_minus3=0),
        // bit_depths 0 (= 8/8 actual), max_tx_depth_intra/inter = 0/0.
        let sps = Sps {
            log2_min_luma_coding_block_size_minus3: 0,
            log2_min_luma_transform_block_size_minus2: 0,
            log2_diff_max_min_luma_transform_block_size: 3,
            bit_depth_luma_minus8: 0,
            bit_depth_chroma_minus8: 0,
            max_transform_hierarchy_depth_intra: 0,
            max_transform_hierarchy_depth_inter: 0,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = DecState {
            log2_ctb_size: 6, // 64-px CTB
            ..default_state(&sps, &pps, &sh)
        };

        let v = encode_sps0(&s);

        // bits 0–3: log2_min_luma_cb_size = 0+3 = 3
        assert_eq!(v & 0xf, 3);
        // bits 4–7: log2_ctb_size = 6
        assert_eq!((v >> 4) & 0xf, 6);
        // bits 8–11: log2_min_tx_size = 0+2 = 2
        assert_eq!((v >> 8) & 0xf, 2);
        // bits 12–15: log2_max_tx_size = 0+2+3 = 5
        assert_eq!((v >> 12) & 0xf, 5);
        // bits 16–19: bit_depth_luma = 0+8 = 8
        assert_eq!((v >> 16) & 0xf, 8);
        // bits 20–23: bit_depth_chroma = 0+8 = 8
        assert_eq!((v >> 20) & 0xf, 8);
        // bits 24–27: max_tx_depth_intra = 0
        assert_eq!((v >> 24) & 0xf, 0);
        // bits 28–31: max_tx_depth_inter = 0
        assert_eq!((v >> 28) & 0xf, 0);
    }

    #[test]
    fn encode_sps0_10bit_4k() {
        let sps = Sps {
            log2_min_luma_coding_block_size_minus3: 3,
            log2_min_luma_transform_block_size_minus2: 0,
            log2_diff_max_min_luma_transform_block_size: 3,
            bit_depth_luma_minus8: 2,
            bit_depth_chroma_minus8: 2,
            max_transform_hierarchy_depth_intra: 3,
            max_transform_hierarchy_depth_inter: 3,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = DecState {
            log2_ctb_size: 6,
            ..default_state(&sps, &pps, &sh)
        };

        let v = encode_sps0(&s);

        // bits 16–19: bit_depth_luma = 2+8 = 10
        assert_eq!((v >> 16) & 0xf, 10, "bit_depth_luma nibble");
        // bits 20–23: bit_depth_chroma = 2+8 = 10
        assert_eq!((v >> 20) & 0xf, 10, "bit_depth_chroma nibble");
        // bits 24–27: max_tx_depth_intra = 3
        assert_eq!((v >> 24) & 0xf, 3, "max_tx_depth_intra nibble");
        // bits 28–31: max_tx_depth_inter = 3 → combined byte 0x33
        assert_eq!(
            (v >> 24) & 0xff,
            0x33,
            "combined intra+inter nibbles = 0x33"
        );
    }

    #[test]
    fn encode_sps1_separate_colour_plane_zeros_chroma_idc() {
        let sps = Sps {
            flags: sps_flags::FLAG_SEPARATE_COLOUR_PLANE,
            chroma_format_idc: 1,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = default_state(&sps, &pps, &sh);

        let v = encode_sps1(&s);

        // chroma_format_idc must be suppressed → bits 16–17 = 0
        assert_eq!((v >> 16) & 0x3, 0);
    }

    #[test]
    fn encode_sps1_separate_colour_plane_unset_uses_chroma_idc() {
        let sps = Sps {
            flags: 0,
            chroma_format_idc: 1,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = default_state(&sps, &pps, &sh);

        let v = encode_sps1(&s);

        // chroma_format_idc = 1 → bits 16–17 = 0b01
        assert_eq!((v >> 16) & 0x3, 1);
    }

    #[test]
    fn encode_pps_negative_qp_offsets() {
        // pps_cb_qp_offset = -2, slice_cb_qp_offset = -1 → sum = -3 → 0xfd
        let sps = Sps::default();
        let pps = Pps {
            pps_cb_qp_offset: -2,
            pps_cr_qp_offset: 0,
            ..Pps::default()
        };
        let sh = SliceParams {
            slice_cb_qp_offset: -1,
            ..SliceParams::default()
        };
        let s = DecState {
            log2_ctb_size: 4,
            ..default_state(&sps, &pps, &sh)
        };

        let v = encode_pps(&s).unwrap();

        assert_eq!((v >> 8) & 0xff, 0xfd, "cb_qp bits 8–15 must be 0xfd");
    }

    /// A `diff_cu_qp_delta_depth` larger than `log2_ctb_size` gives `Err`, not
    /// a panic, up to the 255 that the V4L2 core lets through.
    #[test]
    fn encode_pps_rejects_depth_gt_ctb() {
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_CU_QP_DELTA_ENABLED,
            diff_cu_qp_delta_depth: u8::MAX,
            ..Pps::default()
        };
        let sh = SliceParams::default();
        let s = DecState {
            log2_ctb_size: 6,
            ..default_state(&sps, &pps, &sh)
        };

        assert_eq!(
            encode_pps(&s),
            Err(NewSliceSegmentError::CuQpDeltaDepthExceedsCtb {
                log2_ctb_size: 6,
                diff_cu_qp_delta_depth: u8::MAX,
            })
        );

        // The boundary itself is legal: depth == log2_ctb_size → 0.
        let pps_ok = Pps {
            flags: pps_flags::FLAG_CU_QP_DELTA_ENABLED,
            diff_cu_qp_delta_depth: 6,
            ..Pps::default()
        };
        let s_ok = DecState {
            log2_ctb_size: 6,
            ..default_state(&sps, &pps_ok, &sh)
        };
        assert_eq!(encode_pps(&s_ok).unwrap() & 0xf, 0);
    }

    /// The same error comes out of the functions that write the registers.
    #[test]
    fn new_slice_segment_rejects_depth_gt_ctb() {
        let sps = Sps::default();
        let pps = Pps {
            flags: pps_flags::FLAG_CU_QP_DELTA_ENABLED,
            diff_cu_qp_delta_depth: u8::MAX,
            ..Pps::default()
        };
        let sh = SliceParams::default();
        let s = DecState {
            log2_ctb_size: 6,
            ..default_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        assert!(matches!(
            new_slice_segment(&bank, &s, None),
            Err(NewSliceSegmentError::CuQpDeltaDepthExceedsCtb { .. })
        ));
        // SPS0/SPS1 are written before the PPS encode fails; SLICESTART is
        // not, so the slice-segment program never completes.
        let writes = bank.writes.borrow();
        assert!(
            !writes.iter().any(|w| w.0 == RPI_SLICESTART),
            "a rejected PPS must not emit RPI_SLICESTART"
        );
    }

    #[test]
    fn encode_slicestart_independent() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_segment_addr: 100,
            ..SliceParams::default()
        };
        let s = DecState {
            dependent_slice_segment_flag: false,
            pic_width_in_ctbs_y: 30,
            ..default_state(&sps, &pps, &sh)
        };

        let v = encode_slicestart(&s);

        let ctb_col = 100u32 % 30; // = 10
        let ctb_row = 100u32 / 30; // = 3
        assert_eq!(v, ctb_col | (ctb_row << 16));
        assert_eq!(v, 0x0003_000a);
    }

    #[test]
    fn encode_slicestart_dependent_uses_prev() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_segment_addr: 999,
            ..SliceParams::default()
        };
        let s = DecState {
            dependent_slice_segment_flag: true,
            prev_reg_slicestart: 0xdead_beef,
            ..default_state(&sps, &pps, &sh)
        };

        let v = encode_slicestart(&s);

        assert_eq!(v, 0xdead_beef);
    }

    #[test]
    fn program_slice_segment_writes_four_registers() {
        let sps = Sps {
            log2_min_luma_coding_block_size_minus3: 0,
            log2_min_luma_transform_block_size_minus2: 0,
            log2_diff_max_min_luma_transform_block_size: 3,
            bit_depth_luma_minus8: 0,
            bit_depth_chroma_minus8: 0,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams {
            slice_segment_addr: 60,
            ..SliceParams::default()
        };
        let s = DecState {
            log2_ctb_size: 6,
            pic_width_in_ctbs_y: 20,
            ..default_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        let slicestart = program_slice_segment(&bank, &s).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4, "must write exactly four registers");
        assert_eq!(writes[0].0, RPI_SPS0, "first write must target RPI_SPS0");
        assert_eq!(writes[1].0, RPI_SPS1, "second write must target RPI_SPS1");
        assert_eq!(writes[2].0, RPI_PPS, "third write must target RPI_PPS");
        assert_eq!(
            writes[3].0, RPI_SLICESTART,
            "fourth write must target RPI_SLICESTART"
        );

        // Values must match the individual encoders.
        assert_eq!(writes[0].1, encode_sps0(&s));
        assert_eq!(writes[1].1, encode_sps1(&s));
        assert_eq!(writes[2].1, encode_pps(&s).unwrap());
        assert_eq!(writes[3].1, encode_slicestart(&s));

        // Returned slicestart must equal what was written.
        assert_eq!(slicestart, writes[3].1);
    }

    // -----------------------------------------------------------------------
    // new_slice_segment tests
    // -----------------------------------------------------------------------

    #[test]
    fn new_slice_segment_no_scaling_emits_four_writes() {
        // SPS without SCALING_LIST_ENABLED: scaling_factors=None is allowed.
        let sps = Sps {
            flags: 0, // no FLAG_SCALING_LIST_ENABLED
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = default_state(&sps, &pps, &sh);

        let bank = RecordingBank::new();
        let result = new_slice_segment(&bank, &s, None);

        assert!(result.is_ok());
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 4, "must write exactly four registers");
        assert_eq!(writes[0].0, RPI_SPS0, "first write must target RPI_SPS0");
        assert_eq!(writes[1].0, RPI_SPS1, "second write must target RPI_SPS1");
        assert_eq!(writes[2].0, RPI_PPS, "third write must target RPI_PPS");
        assert_eq!(
            writes[3].0, RPI_SLICESTART,
            "fourth write must target RPI_SLICESTART"
        );
    }

    #[test]
    fn new_slice_segment_with_scaling_writes_scaling_block() {
        use crate::pigra_regs::argon::phase1::NUM_SCALING_FACTORS;
        extern crate std;
        use std::vec;

        // SPS with SCALING_LIST_ENABLED, start_ts=false: scaling factors written.
        let sps = Sps {
            flags: sps_flags::FLAG_SCALING_LIST_ENABLED,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = DecState {
            start_ts: false,
            ..default_state(&sps, &pps, &sh)
        };
        let factors = vec![0u8; NUM_SCALING_FACTORS];

        let bank = RecordingBank::new();
        let result = new_slice_segment(&bank, &s, Some(&factors));

        assert!(result.is_ok());
        let writes = bank.writes.borrow();
        // 3 header regs + 1016 scaling words + 1 SLICESTART = 1020
        let expected = 3 + (NUM_SCALING_FACTORS / 4) + 1;
        assert_eq!(
            writes.len(),
            expected,
            "total writes must be 4 header + 1016 scaling = {expected}"
        );
    }

    #[test]
    fn new_slice_segment_start_ts_skips_scaling_writes() {
        use crate::pigra_regs::argon::phase1::NUM_SCALING_FACTORS;
        extern crate std;
        use std::vec;

        // SPS with SCALING_LIST_ENABLED, start_ts=true: no scaling factors.
        let sps = Sps {
            flags: sps_flags::FLAG_SCALING_LIST_ENABLED,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = DecState {
            start_ts: true,
            ..default_state(&sps, &pps, &sh)
        };
        let factors = vec![0u8; NUM_SCALING_FACTORS];

        let bank = RecordingBank::new();
        let result = new_slice_segment(&bank, &s, Some(&factors));

        assert!(result.is_ok());
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            4,
            "start_ts=true must suppress scaling writes; only 4 register writes expected"
        );
    }

    #[test]
    fn new_slice_segment_scaling_required_returns_err() {
        // SPS with SCALING_LIST_ENABLED, start_ts=false, no factors supplied.
        let sps = Sps {
            flags: sps_flags::FLAG_SCALING_LIST_ENABLED,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams::default();
        let s = DecState {
            start_ts: false,
            ..default_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        let result = new_slice_segment(&bank, &s, None);

        assert_eq!(result, Err(NewSliceSegmentError::ScalingFactorsRequired));
        // SPS0/SPS1/PPS writes happened before the error; SLICESTART did not.
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            3,
            "SPS0/SPS1/PPS must have been written before the error"
        );
        assert_eq!(writes[0].0, RPI_SPS0);
        assert_eq!(writes[1].0, RPI_SPS1);
        assert_eq!(writes[2].0, RPI_PPS);
    }

    #[test]
    fn new_slice_segment_returns_recomputed_slicestart() {
        // independent slice, slice_segment_addr=120, pic_width_in_ctbs_y=30
        // ctb_col = 120 % 30 = 0, ctb_row = 120 / 30 = 4
        // expected slicestart = 0 | (4 << 16) = 0x0004_0000
        let sps = Sps {
            flags: 0,
            ..Sps::default()
        };
        let pps = Pps::default();
        let sh = SliceParams {
            slice_segment_addr: 120,
            ..SliceParams::default()
        };
        let s = DecState {
            dependent_slice_segment_flag: false,
            pic_width_in_ctbs_y: 30,
            start_ts: false,
            ..default_state(&sps, &pps, &sh)
        };

        let bank = RecordingBank::new();
        let slicestart = new_slice_segment(&bank, &s, None).unwrap();

        assert_eq!(slicestart, 0x0004_0000, "slicestart return value mismatch");
        let writes = bank.writes.borrow();
        assert_eq!(
            writes[3].0, RPI_SLICESTART,
            "fourth write must target RPI_SLICESTART"
        );
        assert_eq!(
            writes[3].1, 0x0004_0000,
            "SLICESTART register write value mismatch"
        );
    }

    // ── check_slice_segment_addr (hevc_d_h265.c:1801-1806, :2535-2539) ─────

    #[test]
    fn slice_addr_first_slice_must_start_at_ctb_0() {
        assert_eq!(check_slice_segment_addr(0, 0, 4), Ok(()));
        assert_eq!(
            check_slice_segment_addr(0, 1, 4),
            Err(SliceAddrError::NewFrameMidPicture {
                slice_segment_addr: 1
            })
        );
        // A later slice may start anywhere inside the picture.
        assert_eq!(check_slice_segment_addr(1, 3, 4), Ok(()));
    }

    /// A later slice may start at the last CTB (hevc_d_h265.c:1801).
    #[test]
    fn slice_addr_last_ctb_is_accepted_on_a_later_slice() {
        assert_eq!(check_slice_segment_addr(3, 3, 4), Ok(()));
        assert_eq!(
            check_slice_segment_addr(3, u32::MAX, 4),
            Err(SliceAddrError::PastPicture {
                slice_segment_addr: u32::MAX,
                ctb_count: 4
            })
        );
    }

    #[test]
    fn slice_addr_past_picture_is_refused() {
        assert_eq!(
            check_slice_segment_addr(1, 4, 4),
            Err(SliceAddrError::PastPicture {
                slice_segment_addr: 4,
                ctb_count: 4
            })
        );
    }

    /// A stream whose first picture has lost its first slice. The test reads
    /// the first fields of the slice header (H.265 7.3.6.1) and passes them as
    /// slice 0.
    ///
    /// What it relies on: the slices are IDR_N_LP (nal_unit_type 20, so
    /// `no_output_of_prior_pics_flag` is present), `slice_pic_parameter_set_id`
    /// is 0 (ue `1`), the PPS has `dependent_slice_segments_enabled_flag` = 0,
    /// and 128x96 with 64-pixel CTBs is 2x2 CTBs, so `slice_segment_address` is
    /// u(2).
    #[test]
    fn midframe_fixture_is_refused_as_new_frame_mid_picture() {
        const FIXTURE: &[u8] =
            include_bytes!("../../../tools/v4l2-stateless-hevc/fixtures/midframe_128x96.hevc");
        const START: [u8; 3] = [0, 0, 1];
        const CTB_COUNT: u32 = 2 * 2;
        let first_vcl = (0..FIXTURE.len() - START.len())
            .filter(|&i| FIXTURE[i..].starts_with(&START))
            .map(|i| i + START.len())
            .find(|&p| (FIXTURE[p] >> 1) & 0x3f < 32)
            .expect("fixture has a slice NAL");
        assert_eq!((FIXTURE[first_vcl] >> 1) & 0x3f, 20, "IDR_N_LP");
        let hdr = FIXTURE[first_vcl + 2];
        let first_slice_segment_in_pic_flag = hdr >> 7;
        let no_output_of_prior_pics_flag = (hdr >> 6) & 1;
        let pps_id_ue_is_zero = (hdr >> 5) & 1;
        let slice_segment_address = ((hdr >> 3) & 0b11) as u32;
        assert_eq!(first_slice_segment_in_pic_flag, 0);
        assert_eq!(no_output_of_prior_pics_flag, 0);
        assert_eq!(pps_id_ue_is_zero, 1);
        assert_eq!(
            check_slice_segment_addr(0, slice_segment_address, CTB_COUNT),
            Err(SliceAddrError::NewFrameMidPicture {
                slice_segment_addr: 1
            })
        );
    }

    // ── slice_data_len (hevc_d_h265.c:1790-1829) ───────────────────────────────

    #[test]
    fn slice_data_len_exact_fit_takes_rbsp_stop_byte() {
        // What ffmpeg usually passes: bit_size = 8 * (bytesused - offset).
        // bit_size/8 + 1 would be one byte past the buffer.
        assert_eq!(slice_data_len(8 * 1000, 24, 1024, false), Ok(1000));
    }

    #[test]
    fn slice_data_len_short_slice_includes_stop_byte() {
        // Slice ends well before the buffer: min() picks bit_size/8 + 1.
        assert_eq!(slice_data_len(8 * 100, 24, 1024, false), Ok(101));
    }

    #[test]
    fn slice_data_len_rounds_bit_size_up_for_the_bound() {
        // 801 bits -> byte_size = 101; 24 + 101 = 125 <= 128, so it fits and
        // the returned length is 801/8 + 1 = 101.
        assert_eq!(slice_data_len(801, 24, 128, false), Ok(101));
        // One byte less of payload and the same slice no longer fits.
        assert!(slice_data_len(801, 24, 124, false).is_err());
    }

    #[test]
    fn slice_data_len_overrun_is_rejected_not_truncated() {
        assert_eq!(
            slice_data_len(8 * 2000, 24, 1024, false),
            Err(SliceDataError::SliceOverrunsBuffer {
                data_byte_offset: 24,
                bit_size: 8 * 2000,
                byte_size: 2000,
                bytesused: 1024,
            })
        );
    }

    #[test]
    fn slice_data_len_offset_past_payload_is_rejected() {
        // `write_bitstream` would write a BFBASE outside the OUTPUT buffer.
        assert!(slice_data_len(8, 2048, 1024, false).is_err());
    }

    /// `DIV_ROUND_UP_POW2(bit_size, 8)` (hevc_d_h265.c:1792) does not wrap:
    /// `bit_size = u32::MAX` is 2^29 bytes, not 0.
    #[test]
    fn slice_data_len_bit_size_near_u32_max_is_rejected() {
        for bits in [u32::MAX, u32::MAX - 6] {
            assert_eq!(
                slice_data_len(bits, 0, 1 << 20, false),
                Err(SliceDataError::SliceOverrunsBuffer {
                    data_byte_offset: 0,
                    bit_size: bits,
                    byte_size: 1 << 29,
                    bytesused: 1 << 20,
                })
            );
        }
    }

    #[test]
    fn slice_data_len_offset_overflow_is_rejected() {
        // The sum does not fit u32; upstream compares in u64
        // (hevc_d_h265.c:1815).
        assert!(slice_data_len(u32::MAX, u32::MAX, u32::MAX, false).is_err());
    }

    /// With old_bits `bit_size` counts from the start of the buffer
    /// (hevc_d_h265.c:1790-1791): the length is that of `old_bits = false` for
    /// a `bit_size` without the offset.
    #[test]
    fn slice_data_len_old_bits_rebases_bit_size() {
        for (bits, off, used) in [(8 * 1000, 24, 1024), (8 * 100, 24, 1024), (801, 24, 128)] {
            assert_eq!(
                slice_data_len(bits + 8 * off, off, used, true),
                slice_data_len(bits, off, used, false),
                "bits={bits} off={off}"
            );
        }
    }

    /// `bit_size <= 8 * (u64)data_byte_offset` is refused
    /// (hevc_d_h265.c:1808-1813), also for an offset of 2^29, where `8 * off`
    /// is 0 in u32.
    #[test]
    fn slice_data_len_old_bits_refuses_bit_size_not_past_offset() {
        for (bits, off) in [
            (8 * 24, 24),
            (8 * 24 - 1, 24),
            (0, 0),
            (u32::MAX, 1 << 29),
            (8, u32::MAX),
        ] {
            assert_eq!(
                slice_data_len(bits, off, u32::MAX, true),
                Err(SliceDataError::BitSizeNotPastOffset {
                    data_byte_offset: off,
                    bit_size: bits,
                }),
                "bits={bits} off={off}"
            );
        }
        // One bit past the offset decodes 1 byte (bit_size/8 + 1 = 1).
        assert_eq!(slice_data_len(8 * 24 + 1, 24, 1024, true), Ok(1));
    }

    /// The old_bits refusal comes before the bytesused check
    /// (hevc_d_h265.c:1808, :1815), and the overrun reports `bit_size` without
    /// the offset (:1818).
    #[test]
    fn slice_data_len_old_bits_order_and_overrun_text() {
        assert!(matches!(
            slice_data_len(8 * 24, 24, 0, true),
            Err(SliceDataError::BitSizeNotPastOffset { .. })
        ));
        assert_eq!(
            slice_data_len(8 * 24 + 8 * 2000, 24, 1024, true),
            Err(SliceDataError::SliceOverrunsBuffer {
                data_byte_offset: 24,
                bit_size: 8 * 2000,
                byte_size: 2000,
                bytesused: 1024,
            })
        );
    }

    /// A 4x2-CTB, one-tile frame for the `build_dec_state` tests.
    fn frame_4x2<'a>(sps: &'a Sps, pps: &'a Pps) -> SliceFrame<'a> {
        SliceFrame {
            sps,
            pps,
            col_bd: &[0, 4],
            row_bd: &[0, 2],
            tile_width: 1,
            tile_height: 1,
            ctb_width: 4,
            ctb_height: 2,
            src_addr: 0x1000,
            src_size: 64,
            slice_temporal_mvp: true,
            old_bits: false,
        }
    }

    /// The values of hevc_d_h265.c:1828-1869 for a P slice that starts in the
    /// middle of the frame.
    #[test]
    fn build_dec_state_p_slice_mid_frame() {
        let sps = Sps {
            log2_min_luma_coding_block_size_minus3: 1,
            log2_diff_max_min_luma_coding_block_size: 2,
            flags: sps_flags::FLAG_SPS_TEMPORAL_MVP_ENABLED,
            ..Sps::default()
        };
        let pps = Pps {
            init_qp_minus26: -4,
            ..Pps::default()
        };
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_P,
            five_minus_max_num_merge_cand: 2,
            num_ref_idx_l0_active_minus1: 1,
            num_ref_idx_l1_active_minus1: 3,
            slice_qp_delta: 3,
            slice_segment_addr: 5,
            nal_unit_type: 1,
            // Above `sps_max_sub_layers_minus1` (0): only the NAL type can
            // set `mk_aux`.
            nuh_temporal_id_plus1: 1,
            bit_size: 80,
            data_byte_offset: 4,
            flags: slice_flags::FLAG_DEPENDENT_SLICE_SEGMENT,
            ..SliceParams::default()
        };
        let f = frame_4x2(&sps, &pps);
        let s = build_dec_state(&f, &sh, 1, 0x77).expect("valid slice");
        assert_eq!(s.log2_ctb_size, 6);
        assert_eq!(s.max_num_merge_cand, 3);
        assert_eq!((s.nb_refs_l0, s.nb_refs_l1), (2, 0));
        assert_eq!(s.slice_qp, 26 - 4 + 3);
        // nal_unit_type 1 is a reference unit type (Table 7-1).
        assert!(s.mk_aux);
        assert!(s.slice_temporal_mvp);
        assert!(s.dependent_slice_segment_flag);
        assert_eq!(s.prev_reg_slicestart, 0x77);
        assert!(s.start_ts);
        assert_eq!((s.start_ctb_x, s.start_ctb_y), (1, 1));
        // One tile: the CTB before in tile scan is the one before in raster scan.
        assert_eq!((s.prev_ctb_x, s.prev_ctb_y), (0, 1));
        assert_eq!(s.data_len, 80 / 8 + 1);
        assert_eq!(s.src_addr, 0x1000);
    }

    #[test]
    fn build_dec_state_i_slice_has_no_merge_cand_or_refs() {
        let sps = Sps::default();
        let pps = Pps::default();
        let sh = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I,
            // Out of range for P/B, ignored for I (hevc_d_h265.c:1832-1833).
            five_minus_max_num_merge_cand: 9,
            num_ref_idx_l0_active_minus1: 3,
            ..SliceParams::default()
        };
        let s = build_dec_state(&frame_4x2(&sps, &pps), &sh, 0, 0).expect("valid slice");
        assert_eq!(s.max_num_merge_cand, 0);
        assert_eq!((s.nb_refs_l0, s.nb_refs_l1), (0, 0));
        assert!(!s.start_ts);
        assert!(!s.mk_aux);
    }

    #[test]
    fn build_dec_state_refusals() {
        let sps = Sps::default();
        let pps = Pps::default();
        let f = frame_4x2(&sps, &pps);
        let bad_type = SliceParams {
            slice_type: HEVC_SLICE_TYPE_I + 1,
            ..SliceParams::default()
        };
        assert_eq!(
            build_dec_state(&f, &bad_type, 0, 0).map(|_| ()),
            Err(DecStateError::SliceTypeOutOfRange { slice_type: 3 })
        );
        let bad_merge = SliceParams {
            slice_type: HEVC_SLICE_TYPE_B,
            five_minus_max_num_merge_cand: 6,
            ..SliceParams::default()
        };
        assert_eq!(
            build_dec_state(&f, &bad_merge, 0, 0).map(|_| ()),
            Err(DecStateError::MergeCandUnderflow {
                five_minus_max_num_merge_cand: 6
            })
        );
        let past = SliceParams {
            slice_segment_addr: 8,
            ..SliceParams::default()
        };
        assert_eq!(
            build_dec_state(&f, &past, 1, 0).map(|_| ()),
            Err(DecStateError::SliceAddr(SliceAddrError::PastPicture {
                slice_segment_addr: 8,
                ctb_count: 8
            }))
        );
        let overrun = SliceParams {
            bit_size: 8 * 64,
            data_byte_offset: 1,
            ..SliceParams::default()
        };
        assert!(matches!(
            build_dec_state(&f, &overrun, 0, 0),
            Err(DecStateError::SliceData(_))
        ));
        let big_sps = Sps {
            log2_min_luma_coding_block_size_minus3: u8::MAX,
            log2_diff_max_min_luma_coding_block_size: 1,
            ..Sps::default()
        };
        assert_eq!(
            build_dec_state(&frame_4x2(&big_sps, &pps), &SliceParams::default(), 0, 0).map(|_| ()),
            Err(DecStateError::Log2CtbOverflow {
                log2_min_cb_minus3: u8::MAX,
                log2_diff_max_min: 1
            })
        );
    }
}
