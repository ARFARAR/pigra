// SPDX-License-Identifier: GPL-2.0-only
//! The Phase 1 command list of whole frames, compared with the one of upstream's
//! C (crates/pigra-cref/cref/hevc_pure.c).
//!
//! For each frame the tests compare every entry of the list
//! (`addr | data << 32`), the size the list has grown to
//! (`cmds_check_space`, hevc_d_h265.c:266-291) and `dpbno_col`, the index of the
//! collocated picture for Phase 2.
//!
//! The Rust side uses `build_dec_state` for each slice, as the kernel module
//! does, so that the state is tested too.
//!
//! The parameter sets are made up to reach each branch: frames 1, 2 and more
//! CTBs wide with WPP, slices that start at the first, the third and other CTBs
//! of a row, dependent slices within a tile and across tiles, scaling lists,
//! 10 bit, weighted prediction and slice QPs out of range.

extern crate std;

use core::cell::Cell;
use std::vec;
use std::vec::Vec;

use pigra_cref::{pigra_cref_p1_frame, pigra_cref_p1_frame_bits};
use pigra_hevc::cmd_buf::{CmdBufBank, CmdGrow};
use pigra_hevc::decode_slice::{
    COL_BD_LEN, DecEnv, ROW_BD_LEN, decode_slice, tile_bounds, wpp_decode_slice,
};
use pigra_hevc::phase1::{SliceFrame, build_dec_state, slice_data_len};
use pigra_hevc::phase1_writers::populate_scaling_factors;
use pigra_hevc::pre_slice::SliceMsgs;
use pigra_hevc::v4l2_hevc::{
    DPB_ENTRIES_NUM_MAX, DPB_FLAG_LONG_TERM_REFERENCE, DecodeParams, HEVC_SLICE_TYPE_B,
    HEVC_SLICE_TYPE_I, HEVC_SLICE_TYPE_P, Pps, ScalingMatrix, SliceParams, Sps, pps_flags,
    slice_flags, sps_flags,
};
use pigra_regs::argon::phase1::{CMD_BUFFER_SIZE_INIT, CMD_BUFFER_SIZE_MAX, NUM_SCALING_FACTORS};

/// First size of the command list on the C side (hevc_d_h265.c:1492). There
/// `cmds_check_space` returns an error instead of growing the list, and
/// `cref_frame` tries again with twice the size. The first size that fits is the
/// one upstream grows to, because that is a power of two as well.
const CMD_CAP: usize = CMD_BUFFER_SIZE_INIT;
/// Not a multiple of 64, to test the offset bits in BFCONTROL.
const SRC_ADDR: u64 = 0x1_2345_6780 + 0x17;
/// `bytesused` of the OUTPUT buffer, more than any slice here needs.
const BYTESUSED: u32 = 1 << 20;

#[derive(Clone)]
struct Frame {
    sps: Sps,
    pps: Pps,
    dec: DecodeParams,
    scaling: ScalingMatrix,
    slices: Vec<SliceParams>,
    /// Set for the CAPTURE formats with one plane (hevc_d_h265.c:1602, :1671).
    old_bits: bool,
}

// ---------------------------------------------------------------------------
// Rust side: the slice loop of `prepare_job` in kernel/hevc/submit.rs.
// ---------------------------------------------------------------------------

/// The command list, the size it has grown to, and `dpbno_col` after the last
/// slice.
fn rust_frame(f: &Frame) -> (Vec<u64>, usize, Option<u8>) {
    let sps = &f.sps;
    let pps = &f.pps;
    let log2_ctb_size = sps.log2_min_luma_coding_block_size_minus3
        + 3
        + sps.log2_diff_max_min_luma_coding_block_size;
    let ctb_size = 1u32 << log2_ctb_size;
    let ctb_width = u32::from(sps.pic_width_in_luma_samples).div_ceil(ctb_size);
    let ctb_height = u32::from(sps.pic_height_in_luma_samples).div_ceil(ctb_size);

    let mut col_bd_arr = [0u32; COL_BD_LEN];
    let mut row_bd_arr = [0u32; ROW_BD_LEN];
    let (tile_width, tile_height) =
        tile_bounds(pps, ctb_width, ctb_height, &mut col_bd_arr, &mut row_bd_arr)
            .expect("fixture tile grid is valid");
    let col_bd = &col_bd_arr[..=tile_width as usize];
    let row_bd = &row_bd_arr[..=tile_height as usize];

    let scaling_buf = if sps.flags & sps_flags::FLAG_SCALING_LIST_ENABLED != 0 {
        let mut b = vec![0u8; NUM_SCALING_FACTORS];
        populate_scaling_factors(&f.scaling, &mut b).expect("scaling buffer sized");
        Some(b)
    } else {
        None
    };

    // A list that grows as with `hwbuf_realloc_copy`: a new buffer and a copy.
    let first: &'static [Cell<u64>] = Vec::leak((0..CMD_CAP).map(|_| Cell::new(0)).collect());
    let current = Cell::new(first);
    let grow: &CmdGrow<'_> = &|new_max: u32| {
        let grown: &'static [Cell<u64>] =
            Vec::leak((0..new_max as usize).map(|_| Cell::new(0)).collect());
        for (d, s) in grown.iter().zip(current.get()) {
            d.set(s.get());
        }
        current.set(grown);
        Ok(grown)
    };
    let bank = CmdBufBank::with_grow(first, grow);
    let mut msgs = SliceMsgs::new();
    let mut env = DecEnv {
        pic_height_in_ctbs_y: ctb_height,
        ..Default::default()
    };
    let wpp = pps.flags & pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED != 0;
    // From the first slice for the whole frame (hevc_d_h265.c:1613-1614, :1755).
    let slice_temporal_mvp = f.slices[0].flags & slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED != 0;

    let frame = SliceFrame {
        sps,
        pps,
        col_bd,
        row_bd,
        tile_width,
        tile_height,
        ctb_width,
        ctb_height,
        src_addr: SRC_ADDR,
        src_size: BYTESUSED,
        slice_temporal_mvp,
        old_bits: f.old_bits,
    };
    for (i, sh) in f.slices.iter().enumerate() {
        let s = build_dec_state(&frame, sh, i as u32, env.reg_slicestart)
            .expect("fixture slice builds a DecState");
        let last = i + 1 == f.slices.len();
        let r = if wpp {
            wpp_decode_slice(
                &bank,
                &mut env,
                &s,
                &f.dec,
                &mut msgs,
                scaling_buf.as_deref(),
                last,
            )
        } else {
            decode_slice(
                &bank,
                &mut env,
                &s,
                &f.dec,
                &mut msgs,
                scaling_buf.as_deref(),
                last,
            )
        };
        r.expect("mirror decode_slice");
    }
    assert_eq!(
        bank.check(),
        Ok(()),
        "Rust cmd list refused, capacity {}",
        bank.capacity()
    );
    (
        bank.entries().iter().map(Cell::get).collect(),
        bank.capacity(),
        env.dpbno_col,
    )
}

// ---------------------------------------------------------------------------
// C side
// ---------------------------------------------------------------------------

/// The command list, the size upstream would have grown it to (`de->cmd_max`),
/// and `de->dpbno_col`.
fn cref_frame(f: &Frame) -> (Vec<u64>, usize, Option<u8>) {
    let mut cap = CMD_CAP;
    loop {
        match cref_frame_at(f, cap) {
            Some((cmd, col)) => return (cmd, cap, col),
            None if cap < CMD_BUFFER_SIZE_MAX => cap *= 2,
            None => panic!("pigra_cref_p1_frame: no fit up to CMD_BUFFER_SIZE_MAX"),
        }
    }
}

/// `de->dpbno_col` as an `Option`: upstream has `~0U` for "not set"
/// (hevc_d_h265.c:1651).
fn cref_dpbno_col(raw: u32) -> Option<u8> {
    (raw != u32::MAX).then(|| u8::try_from(raw).expect("C dpbno_col is a DPB index"))
}

/// The C side with a list of a fixed size; `None` if it is too small.
fn cref_frame_at(f: &Frame, cap: usize) -> Option<(Vec<u64>, Option<u8>)> {
    let mut cmd = vec![0u64; cap];
    let mut len = 0u32;
    let mut col = 0u32;
    let scaling: *const core::ffi::c_void =
        if f.sps.flags & sps_flags::FLAG_SCALING_LIST_ENABLED != 0 {
            (&f.scaling as *const ScalingMatrix).cast()
        } else {
            core::ptr::null()
        };
    // SAFETY: every pointer names a live `#[repr(C)]` uAPI mirror whose size
    // and key offsets the C side `_Static_assert`s; `slices` has
    // `slices.len()` elements; `cmd` has `cap` writable entries.
    let rc = unsafe {
        if f.old_bits {
            pigra_cref_p1_frame_bits(
                (&f.sps as *const Sps).cast(),
                (&f.pps as *const Pps).cast(),
                (&f.dec as *const DecodeParams).cast(),
                scaling,
                f.slices.as_ptr().cast(),
                f.slices.len() as u32,
                SRC_ADDR,
                BYTESUSED,
                cmd.as_mut_ptr(),
                cap as u32,
                &mut len,
                &mut col,
                true,
            )
        } else {
            pigra_cref_p1_frame(
                (&f.sps as *const Sps).cast(),
                (&f.pps as *const Pps).cast(),
                (&f.dec as *const DecodeParams).cast(),
                scaling,
                f.slices.as_ptr().cast(),
                f.slices.len() as u32,
                SRC_ADDR,
                BYTESUSED,
                cmd.as_mut_ptr(),
                cap as u32,
                &mut len,
                &mut col,
            )
        }
    };
    // From `cmds_check_space` of the C side: the list is too small.
    const CREF_ENOMEM: core::ffi::c_int = -12;
    if rc == CREF_ENOMEM {
        return None;
    }
    assert_eq!(rc, 0, "pigra_cref_p1_frame failed");
    cmd.truncate(len as usize);
    Some((cmd, cref_dpbno_col(col)))
}

fn assert_parity(name: &str, f: &Frame) {
    let (c, c_max, c_col) = cref_frame(f);
    let (r, r_max, r_col) = rust_frame(f);
    assert!(!c.is_empty(), "{name}: empty C command list");
    if let Some(i) = c.iter().zip(r.iter()).position(|(a, b)| a != b) {
        panic!(
            "{name}: first divergence at entry {i}/{}: C addr={:#06x} data={:#010x}, Rust addr={:#06x} data={:#010x}",
            c.len(),
            c[i] & 0xffff_ffff,
            c[i] >> 32,
            r[i] & 0xffff_ffff,
            r[i] >> 32,
        );
    }
    assert_eq!(c.len(), r.len(), "{name}: command-list length");
    assert_eq!(c_max, r_max, "{name}: grown cmd_max (upstream vs mirror)");
    assert_eq!(c_col, r_col, "{name}: dpbno_col (upstream vs mirror)");
}

// ---------------------------------------------------------------------------
// Parameter sets
// ---------------------------------------------------------------------------

/// The smallest coding block is 8x8.
fn sps(w: u16, h: u16, log2_ctb: u8, bit_depth_minus8: u8, flags: u64) -> Sps {
    Sps {
        pic_width_in_luma_samples: w,
        pic_height_in_luma_samples: h,
        bit_depth_luma_minus8: bit_depth_minus8,
        bit_depth_chroma_minus8: bit_depth_minus8,
        log2_min_luma_coding_block_size_minus3: 0,
        log2_diff_max_min_luma_coding_block_size: log2_ctb - 3,
        log2_min_luma_transform_block_size_minus2: 0,
        log2_diff_max_min_luma_transform_block_size: 3,
        max_transform_hierarchy_depth_inter: 1,
        max_transform_hierarchy_depth_intra: 1,
        pcm_sample_bit_depth_luma_minus1: 7,
        pcm_sample_bit_depth_chroma_minus1: 7,
        chroma_format_idc: 1,
        flags: flags | sps_flags::FLAG_SPS_TEMPORAL_MVP_ENABLED,
        ..Default::default()
    }
}

fn pps(flags: u64, init_qp_minus26: i8) -> Pps {
    Pps {
        init_qp_minus26,
        diff_cu_qp_delta_depth: 1,
        pps_cb_qp_offset: -2,
        pps_cr_qp_offset: 3,
        log2_parallel_merge_level_minus2: 0,
        flags: flags | pps_flags::FLAG_CU_QP_DELTA_ENABLED,
        ..Default::default()
    }
}

fn tiles(mut p: Pps, cols_minus1: &[u8], rows_minus1: &[u8]) -> Pps {
    p.flags |= pps_flags::FLAG_TILES_ENABLED;
    p.num_tile_columns_minus1 = cols_minus1.len() as u8;
    p.num_tile_rows_minus1 = rows_minus1.len() as u8;
    p.column_width_minus1[..cols_minus1.len()].copy_from_slice(cols_minus1);
    p.row_height_minus1[..rows_minus1.len()].copy_from_slice(rows_minus1);
    p
}

/// Eight DPB entries with POCs below and above 0, so that
/// `no_backward_pred_flag` takes both values. Entries 3 and 6 are long-term.
fn dpb() -> DecodeParams {
    let mut d = DecodeParams {
        num_active_dpb_entries: 8,
        ..Default::default()
    };
    for (i, e) in d.dpb.iter_mut().enumerate().take(8) {
        e.pic_order_cnt_val = (i as i32 - 4) * 2;
        e.timestamp = 1000 + i as u64;
        if i == 3 || i == 6 {
            e.flags = DPB_FLAG_LONG_TERM_REFERENCE;
        }
    }
    d
}

/// Scaling lists from a pseudo-random sequence, from 1 to 255: H.265 does not
/// allow 0.
fn scaling_lists(seed: u32) -> ScalingMatrix {
    let mut x = seed;
    let mut next = move || {
        x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        ((x >> 24) as u8).max(1)
    };
    let mut m = ScalingMatrix::default();
    m.scaling_list_4x4
        .iter_mut()
        .flatten()
        .for_each(|v| *v = next());
    m.scaling_list_8x8
        .iter_mut()
        .flatten()
        .for_each(|v| *v = next());
    m.scaling_list_16x16
        .iter_mut()
        .flatten()
        .for_each(|v| *v = next());
    m.scaling_list_32x32
        .iter_mut()
        .flatten()
        .for_each(|v| *v = next());
    m.scaling_list_dc_coef_16x16
        .iter_mut()
        .for_each(|v| *v = next());
    m.scaling_list_dc_coef_32x32
        .iter_mut()
        .for_each(|v| *v = next());
    m
}

struct Sl {
    addr: u32,
    ty: u8,
    dependent: bool,
    qp_delta: i8,
}

const fn sl(addr: u32, ty: u8, dependent: bool, qp_delta: i8) -> Sl {
    Sl {
        addr,
        ty,
        dependent,
        qp_delta,
    }
}

/// Slice headers with different values in each slice for what Phase 1 reads:
/// deblocking and chroma QP offsets, SAO, reference lists and weights. `extra`
/// are flags for all slices.
fn slices(list: &[Sl], extra: u64) -> Vec<SliceParams> {
    list.iter()
        .enumerate()
        .map(|(i, d)| {
            // The fields are i8, and one frame has 135 slices.
            let k = (i % 16) as i8;
            let mut sh = SliceParams {
                bit_size: 8 * (200 + 37 * i as u32),
                data_byte_offset: 64 * i as u32 + 5,
                slice_type: d.ty,
                slice_segment_addr: d.addr,
                slice_qp_delta: d.qp_delta,
                slice_cb_qp_offset: k - 1,
                slice_cr_qp_offset: 2 - k,
                slice_beta_offset_div2: k - 2,
                slice_tc_offset_div2: 1 - k,
                five_minus_max_num_merge_cand: (i % 4) as u8,
                collocated_ref_idx: (i % 2) as u8,
                slice_pic_order_cnt: 3,
                flags: extra,
                ..Default::default()
            };
            if i % 2 == 0 {
                sh.flags |= slice_flags::FLAG_SLICE_SAO_LUMA
                    | slice_flags::FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED;
            } else {
                sh.flags |= slice_flags::FLAG_SLICE_SAO_CHROMA
                    | slice_flags::FLAG_SLICE_DEBLOCKING_FILTER_DISABLED
                    | slice_flags::FLAG_MVD_L1_ZERO;
            }
            if d.dependent {
                sh.flags |= slice_flags::FLAG_DEPENDENT_SLICE_SEGMENT;
            }
            if d.ty != HEVC_SLICE_TYPE_I {
                sh.num_ref_idx_l0_active_minus1 = 2;
                sh.num_ref_idx_l1_active_minus1 = 1;
                sh.ref_idx_l0[..3].copy_from_slice(&[0, 3, 5]);
                sh.ref_idx_l1[..2].copy_from_slice(&[6, 2]);
                let w = &mut sh.pred_weight_table;
                w.luma_log2_weight_denom = 3;
                w.delta_chroma_log2_weight_denom = -1;
                for j in 0..DPB_ENTRIES_NUM_MAX {
                    let v = (j as i8) * 3 - 20 + k;
                    w.delta_luma_weight_l0[j] = v;
                    w.luma_offset_l0[j] = -v;
                    w.delta_chroma_weight_l0[j] = [v / 2, -v / 3];
                    w.chroma_offset_l0[j] = [v, v / 4];
                    w.delta_luma_weight_l1[j] = -v;
                    w.luma_offset_l1[j] = v / 2;
                    w.delta_chroma_weight_l1[j] = [v / 3, v];
                    w.chroma_offset_l1[j] = [-v, 7 - v];
                }
            }
            sh
        })
        .collect()
}

fn frame(sps: Sps, pps: Pps, slices: Vec<SliceParams>, seed: u32) -> Frame {
    Frame {
        sps,
        pps,
        dec: dpb(),
        scaling: scaling_lists(seed),
        slices,
        old_bits: false,
    }
}

/// The same frame for a CAPTURE format with one plane: `bit_size` counts from
/// the start of the buffer, and `old_bits` makes the driver subtract
/// 8 * data_byte_offset (hevc_d_h265.c:1790-1791).
fn one_plane(f: &Frame) -> Frame {
    let mut g = f.clone();
    g.old_bits = true;
    for sh in &mut g.slices {
        sh.bit_size += 8 * sh.data_byte_offset;
    }
    g
}

const I: u8 = HEVC_SLICE_TYPE_I;
const P: u8 = HEVC_SLICE_TYPE_P;
const B: u8 = HEVC_SLICE_TYPE_B;

// ---------------------------------------------------------------------------
// The frames
// ---------------------------------------------------------------------------

/// 2x2 CTBs of 64, the second slice at the second row.
#[test]
fn plain_8bit_ctu64_two_slices() {
    let f = frame(
        sps(128, 96, 6, 0, 0),
        pps(0, 0),
        slices(&[sl(0, I, false, 0), sl(2, I, false, 1)], 0),
        1,
    );
    assert_parity("plain_8bit_ctu64_two_slices", &f);
}

/// 8x6 CTBs of 16, the second slice at the fourth row.
#[test]
fn plain_8bit_ctu16_two_slices() {
    let f = frame(
        sps(128, 96, 4, 0, 0),
        pps(0, 2),
        slices(&[sl(0, I, false, 0), sl(24, P, false, -3)], 0),
        2,
    );
    assert_parity("plain_8bit_ctu16_two_slices", &f);
}

/// 30x17 CTBs of 64 with WPP, the last row only 56 high. Dependent slices start
/// at column 2 (PROB_BACKUP), at column 4 (no QP reset) and at column 0
/// (PROB_RELOAD); the independent ones in a row and some rows further on.
#[test]
fn wpp_8bit_1080p_six_slices() {
    let f = frame(
        sps(1920, 1080, 6, 0, 0),
        pps(pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED, -4),
        slices(
            &[
                sl(0, I, false, 0),
                sl(45, P, false, 2),
                sl(62, P, true, 0),
                sl(64, P, true, 0),
                sl(90, P, true, 0),
                sl(300, B, false, -1),
            ],
            0,
        ),
        3,
    );
    assert_parity("wpp_8bit_1080p_six_slices", &f);
}

/// 10 bit, WPP and 2 CTBs per row, a special case in `wpp_entry_fill` and
/// `wpp_end_previous_slice`.
#[test]
fn wpp_10bit_width2() {
    let f = frame(
        sps(32, 240, 4, 2, 0),
        pps(pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED, 0),
        slices(
            &[
                sl(0, I, false, 0),
                sl(5, P, false, 1),
                sl(8, P, true, 0),
                sl(20, B, true, 0),
            ],
            0,
        ),
        4,
    );
    assert_parity("wpp_10bit_width2", &f);
}

/// 10 bit, WPP and 1 CTB per row: `write_prob` also for dependent slices
/// (hevc_d_h265.c:1055-1056).
#[test]
fn wpp_10bit_width1() {
    let f = frame(
        sps(16, 64, 4, 2, 0),
        pps(pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED, 1),
        slices(
            &[sl(0, I, false, 0), sl(2, P, true, 0), sl(3, P, false, 4)],
            0,
        ),
        5,
    );
    assert_parity("wpp_10bit_width1", &f);
}

/// 4x3 tiles in 40x23 CTBs of 32, the last row only 16 high: independent and
/// dependent slices within a tile, a dependent slice that starts a tile, slices
/// over several tiles (`tile_entry_fill`), and the loop filter across tiles.
#[test]
fn tiles_8bit_4x3_dependent() {
    let p = tiles(
        pps(pps_flags::FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED, 3),
        &[9, 9, 9],
        &[7, 7],
    );
    let f = frame(
        sps(1280, 720, 5, 0, 0),
        p,
        slices(
            &[
                sl(0, I, false, 0),
                sl(20, P, false, 1),
                sl(142, P, true, 0),
                sl(330, B, false, -2),
                sl(372, B, true, 0),
                sl(640, B, true, 0),
                sl(835, P, false, 5),
            ],
            0,
        ),
        6,
    );
    assert_parity("tiles_8bit_4x3_dependent", &f);
}

/// 10 bit, 2x2 tiles, scaling lists, and B slices with weighted prediction,
/// CABAC init, long-term references and a collocated picture from list 1.
#[test]
fn tiles_10bit_2x2_scaling_weighted_b() {
    let p = tiles(
        pps(
            pps_flags::FLAG_WEIGHTED_BIPRED | pps_flags::FLAG_WEIGHTED_PRED,
            -1,
        ),
        &[25],
        &[14],
    );
    let f = frame(
        sps(832, 480, 4, 2, sps_flags::FLAG_SCALING_LIST_ENABLED),
        p,
        slices(
            &[sl(0, B, false, 0), sl(26, B, false, 3), sl(780, B, true, 0)],
            slice_flags::FLAG_CABAC_INIT | slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED,
        ),
        7,
    );
    assert_parity("tiles_10bit_2x2_scaling_weighted_b", &f);
}

/// Neither WPP nor tiles, CTBs of 64 with a last column of 40 and a last row of
/// 24, scaling lists, weighted prediction, CABAC init, and slice QPs below 0
/// and above 51, which are clamped for `write_prob` and in RPI_QP
/// (hevc_d_h265.c:535, :935-936).
#[test]
fn plain_8bit_scaling_partial_ctb_qp_clamp() {
    let f = frame(
        sps(1000, 600, 6, 0, sps_flags::FLAG_SCALING_LIST_ENABLED),
        pps(pps_flags::FLAG_WEIGHTED_PRED, 25),
        slices(
            &[
                sl(0, P, false, -60),
                sl(37, P, false, 10),
                sl(100, I, false, 0),
            ],
            slice_flags::FLAG_CABAC_INIT,
        ),
        8,
    );
    assert_parity("plain_8bit_scaling_partial_ctb_qp_clamp", &f);
}

/// `slice_temporal_mvp` comes from the first slice for the whole frame
/// (hevc_d_h265.c:1613-1614, :1755), also when a later slice has another value,
/// which H.265 does not allow.
#[test]
fn slice_temporal_mvp_taken_from_slice_0() {
    for (name, set_on_first) in [("stm_on_first_only", true), ("stm_on_later_only", false)] {
        let mut sl_list = slices(
            &[
                sl(0, B, false, 0),
                sl(26, B, false, 3),
                sl(300, P, false, -1),
            ],
            slice_flags::FLAG_CABAC_INIT,
        );
        for (i, sh) in sl_list.iter_mut().enumerate() {
            if (i == 0) == set_on_first {
                sh.flags |= slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED;
            }
        }
        let f = frame(sps(832, 480, 4, 0, 0), pps(0, 0), sl_list, 9);
        assert_parity(name, &f);
    }
}

/// `dpbno_col` is the one of the last P or B slice of the frame
/// (hevc_d_h265.c:801-808), also when the first slice or the last is an I slice,
/// which sets none. Without it Phase 2 would read the motion vectors of the
/// collocated picture from address 0.
#[test]
fn dpbno_col_from_last_pb_slice_after_leading_i() {
    // In `slices()` slice i has collocated_ref_idx i % 2, list 0 is [0, 3, 5]
    // and list 1 [6, 2]. B slices take the collocated picture from list 1.
    let wpp = pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED;
    for (name, flags, list, want) in [
        (
            "plain I P",
            0,
            &[sl(0, I, false, 0), sl(24, P, false, 0)][..],
            3,
        ),
        (
            "wpp I P",
            wpp,
            &[sl(0, I, false, 0), sl(24, P, false, 0)][..],
            3,
        ),
        (
            "wpp I B I",
            wpp,
            &[sl(0, I, false, 0), sl(9, B, false, 0), sl(30, I, false, 0)][..],
            2,
        ),
    ] {
        let f = frame(
            sps(128, 96, 4, 0, 0),
            pps(flags, 0),
            slices(list, slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED),
            16,
        );
        assert_parity(name, &f);
        let (_, _, c_col) = cref_frame(&f);
        assert_eq!(c_col, Some(want), "{name}: C dpbno_col");
        let slice0_only = Frame {
            slices: f.slices[..1].to_vec(),
            ..f
        };
        let (_, _, lead_col) = cref_frame(&slice0_only);
        assert_eq!(lead_col, None, "{name}: slice 0 alone sets no dpbno_col");
    }
}

/// The list grows when upstream's does, and to the same size: 240x135 CTBs of
/// 16 with WPP, scaling lists and up to one slice for each row. With 1 to 135
/// slices the list becomes full at different places of a slice, so a
/// reservation that differs from upstream's gives another size for some of
/// them.
#[test]
fn wpp_4k_ctu16_many_slices_grows_like_upstream() {
    let mut grown = 0;
    for n in 1..=135u32 {
        let rows: Vec<Sl> = (0..n)
            .map(|r| sl(r * 240, if r == 0 { I } else { P }, false, 0))
            .collect();
        let f = frame(
            sps(3840, 2160, 4, 0, sps_flags::FLAG_SCALING_LIST_ENABLED),
            pps(pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED, 0),
            slices(&rows, 0),
            10,
        );
        let (_, r_max, _) = rust_frame(&f);
        if r_max > CMD_BUFFER_SIZE_INIT {
            grown += 1;
        }
        if n == 135 {
            std::println!("135-slice 4K WPP frame: cmd_max {CMD_BUFFER_SIZE_INIT} -> {r_max}");
        }
        assert_parity(&std::format!("wpp_4k_ctu16_{n}_slices"), &f);
    }
    assert!(grown > 0, "the sweep must reach the grow path");
}

// ---------------------------------------------------------------------------
// Slice headers with values out of range
// ---------------------------------------------------------------------------

/// Puts invalid entries into the reference lists of P and B slices. Userspace
/// such as gstreamer marks missing frames that way and expects the decode to
/// succeed, so the entries are replaced (hevc_d_h265.c:1846-1852).
fn with_bad_refs(mut sl: Vec<SliceParams>) -> Vec<SliceParams> {
    for (i, sh) in sl.iter_mut().enumerate() {
        if sh.slice_type != HEVC_SLICE_TYPE_I {
            sh.ref_idx_l0[..3].copy_from_slice(&[[200, 3, 16], [16, 16, 16], [5, 255, 17]][i % 3]);
            sh.ref_idx_l1[..2].copy_from_slice(&[[0xff, 2], [6, 16], [16, 16]][i % 3]);
            // 9 is beyond the end of both lists (:801-808).
            sh.collocated_ref_idx = if i % 2 == 0 { 1 } else { 9 };
        }
    }
    sl
}

#[test]
fn bad_ref_idx_p_frame_weighted_matches_head() {
    let f = frame(
        sps(1000, 600, 6, 0, sps_flags::FLAG_SCALING_LIST_ENABLED),
        pps(pps_flags::FLAG_WEIGHTED_PRED, 0),
        with_bad_refs(slices(
            &[
                sl(0, P, false, 0),
                sl(37, P, false, 1),
                sl(100, P, false, 2),
            ],
            slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED,
        )),
        11,
    );
    assert_parity("bad_ref_idx_p_frame_weighted", &f);
}

#[test]
fn bad_ref_idx_b_frame_tiles_weighted_matches_head() {
    let p = tiles(
        pps(
            pps_flags::FLAG_WEIGHTED_BIPRED | pps_flags::FLAG_WEIGHTED_PRED,
            -1,
        ),
        &[25],
        &[14],
    );
    let f = frame(
        sps(832, 480, 4, 2, 0),
        p,
        with_bad_refs(slices(
            &[sl(0, B, false, 0), sl(26, B, false, 3), sl(780, B, true, 0)],
            slice_flags::FLAG_CABAC_INIT | slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED,
        )),
        12,
    );
    assert_parity("bad_ref_idx_b_frame_tiles_weighted", &f);
}

/// `slice_idx_inuse` gives the bitmap `s->idx_inuse` (hevc_d_h265.c:1854-1857),
/// after invalid entries have been replaced.
#[test]
fn idx_inuse_matches_head_over_bad_refs() {
    let good = slices(
        &[sl(0, I, false, 0), sl(2, P, false, 0), sl(5, B, false, 0)],
        0,
    );
    for list in [good.clone(), with_bad_refs(good)] {
        let c = unsafe {
            pigra_cref::pigra_cref_slice_idx_inuse(list.as_ptr().cast(), list.len() as u32)
        };
        let r = pigra_hevc::pre_slice::slice_idx_inuse(&list);
        assert_eq!(r, c, "idx_inuse rust={r:#06x} c={c:#06x}");
        assert!(c < 1 << DPB_ENTRIES_NUM_MAX);
    }
}

/// RPI_QP is QpBdOffsetY + SliceQpY, clamped to 0 and QpBdOffsetY + 51
/// (hevc_d_h265.c:931-936). The offset is 0 for 8 bit and 12 for 10 bit. With
/// WPP the QP is written again for each row (:995).
#[test]
fn rpi_qp_clamped_8bit_and_10bit() {
    for bd in [0u8, 2] {
        for wpp in [false, true] {
            let flags = if wpp {
                pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED
            } else {
                0
            };
            // init_qp is 26 - 20 = 6, so the slice QPs are -34, -3, 66 and 56.
            let f = frame(
                sps(256, 256, 5, bd, 0),
                pps(flags, -20),
                slices(
                    &[
                        sl(0, I, false, -40),
                        sl(16, P, false, -9),
                        sl(33, P, false, 60),
                        sl(50, B, false, 50),
                    ],
                    0,
                ),
                13,
            );
            assert_parity(&std::format!("rpi_qp bd={bd} wpp={wpp}"), &f);
            let (c, _, _) = cref_frame(&f);
            let qp_bd = 6 * u32::from(bd);
            for e in c
                .iter()
                .filter(|e| (*e & 0xffff) as usize == pigra_regs::argon::phase1::RPI_QP)
            {
                assert!(
                    (e >> 32) as u32 <= qp_bd + 51,
                    "RPI_QP past QpBdOffsetY + 51"
                );
            }
        }
    }
}

/// The checks of each slice in `hevc_d_h265_setup` (hevc_d_h265.c:1801-1821), as
/// the kernel module calls them.
fn rust_gates(f: &Frame, bytesused: u32) -> Result<(), ()> {
    let log2 = f.sps.log2_min_luma_coding_block_size_minus3
        + 3
        + f.sps.log2_diff_max_min_luma_coding_block_size;
    let ctb = 1u32 << log2;
    let ctb_count = u32::from(f.sps.pic_width_in_luma_samples).div_ceil(ctb)
        * u32::from(f.sps.pic_height_in_luma_samples).div_ceil(ctb);
    for (i, sh) in f.slices.iter().enumerate() {
        pigra_hevc::phase1::check_slice_segment_addr(i as u32, sh.slice_segment_addr, ctb_count)
            .map_err(|_| ())?;
        slice_data_len(sh.bit_size, sh.data_byte_offset, bytesused, f.old_bits).map_err(|_| ())?;
    }
    Ok(())
}

fn cref_rc(f: &Frame, bytesused: u32) -> core::ffi::c_int {
    let mut cmd = vec![0u64; CMD_BUFFER_SIZE_MAX];
    let mut len = 0u32;
    let mut col = 0u32;
    // SAFETY: as in `cref_frame_at`; these frames have no scaling lists.
    unsafe {
        pigra_cref_p1_frame_bits(
            (&f.sps as *const Sps).cast(),
            (&f.pps as *const Pps).cast(),
            (&f.dec as *const DecodeParams).cast(),
            core::ptr::null(),
            f.slices.as_ptr().cast(),
            f.slices.len() as u32,
            SRC_ADDR,
            bytesused,
            cmd.as_mut_ptr(),
            cmd.len() as u32,
            &mut len,
            &mut col,
            f.old_bits,
        )
    }
}

/// `slice_segment_addr` must be inside the frame for every slice, not only the
/// first (hevc_d_h265.c:1801-1806).
#[test]
fn slice_segment_addr_bound_per_slice() {
    // 128x96 has 8x6 CTBs of 16.
    const CTBS: u32 = 48;
    for (addr, ok) in [
        (CTBS - 1, true),
        (CTBS, false),
        (CTBS + 1, false),
        (u32::MAX, false),
    ] {
        let f = frame(
            sps(128, 96, 4, 0, 0),
            pps(0, 0),
            slices(&[sl(0, I, false, 0), sl(addr, P, false, 0)], 0),
            14,
        );
        let rc = cref_rc(&f, BYTESUSED);
        assert_eq!(rc == 0, ok, "C addr={addr} rc={rc}");
        assert_eq!(rust_gates(&f, BYTESUSED).is_ok(), ok, "Rust addr={addr}");
        if !ok {
            assert_eq!(rc, -22, "EINVAL");
        } else {
            assert_parity(&std::format!("slice_segment_addr {addr}"), &f);
        }
    }
}

/// Neither the byte size of a slice nor its end may wrap in the check against
/// `bytesused` (hevc_d_h265.c:1792, :1815).
#[test]
fn data_byte_offset_u32_overflow_refused() {
    for (offset, bits, bytesused, ok) in [
        (u32::MAX, 8u32, u32::MAX, false),   // offset + 1 is 0 in u32
        (u32::MAX - 3, 64, u32::MAX, false), // offset + 8 is 4 in u32
        (0, u32::MAX, 1 << 20, false),       // (bits + 7) / 8 is 0 in u32
        (0, u32::MAX - 6, 1 << 20, false),   // the same
        (24, 8 * 1000, 1024, true),          // exact fit
        (25, 8 * 1000, 1024, false),         // one byte past
    ] {
        let mut sl_list = slices(&[sl(0, I, false, 0)], 0);
        sl_list[0].data_byte_offset = offset;
        sl_list[0].bit_size = bits;
        let f = frame(sps(128, 96, 4, 0, 0), pps(0, 0), sl_list, 15);
        let rc = cref_rc(&f, bytesused);
        assert_eq!(rc == 0, ok, "C offset={offset} bits={bits} rc={rc}");
        if !ok {
            assert_eq!(rc, -22, "EINVAL");
        }
        assert_eq!(
            rust_gates(&f, bytesused).is_ok(),
            ok,
            "Rust offset={offset} bits={bits}"
        );
    }
}

/// The space reserved for a slice is upstream's (hevc_d_h265.c:1044-1049,
/// :1158-1163). The terms are CMDS_WRITE_BITSTREAM (:585), CMDS_WRITE_PROB
/// (:525), CMDS_PROGRAM_SLICECMDS (:708), CMDS_NEW_SLICE_SEGMENT (:623, :569)
/// and CMDS_NEW_ENTRY_POINT (:904).
#[test]
fn slice_reservation_is_head_word_for_word() {
    use pigra_hevc::cmd_buf::CMDS_SLICE_RESERVATION;
    use pigra_regs::argon::phase1::SLICE_MSGS_MAX;
    let head = 4 + ((156 / 4) + 1) + (1 + SLICE_MSGS_MAX) + (4 + 4064 / 4) + (6 + 1);
    assert_eq!(CMDS_SLICE_RESERVATION as usize, head);
}

/// A frame for a CAPTURE format with one plane has the same command list as for
/// one with two planes (`old_bits`, hevc_d_h265.c:1790-1792).
#[test]
fn old_bits_rebased_fixtures_match_head() {
    let mk = |name: &str, f: Frame| (std::string::String::from(name), f);
    for (name, f) in [
        mk(
            "plain_ctu64",
            frame(
                sps(128, 96, 6, 0, 0),
                pps(0, 0),
                slices(&[sl(0, I, false, 0), sl(2, I, false, 1)], 0),
                1,
            ),
        ),
        mk(
            "wpp_1080p",
            frame(
                sps(1920, 1080, 6, 0, 0),
                pps(pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED, -4),
                slices(
                    &[
                        sl(0, I, false, 0),
                        sl(45, P, false, 2),
                        sl(62, P, true, 0),
                        sl(300, B, false, -1),
                    ],
                    0,
                ),
                3,
            ),
        ),
        mk(
            "tiles_10bit_scaling_b",
            frame(
                sps(832, 480, 4, 2, sps_flags::FLAG_SCALING_LIST_ENABLED),
                tiles(
                    pps(
                        pps_flags::FLAG_WEIGHTED_BIPRED | pps_flags::FLAG_WEIGHTED_PRED,
                        -1,
                    ),
                    &[25],
                    &[14],
                ),
                slices(
                    &[sl(0, B, false, 0), sl(26, B, false, 3), sl(780, B, true, 0)],
                    slice_flags::FLAG_CABAC_INIT | slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED,
                ),
                7,
            ),
        ),
    ] {
        let g = one_plane(&f);
        assert_parity(&std::format!("old_bits {name}"), &g);
        let (two, _, _) = cref_frame(&f);
        let (one, _, _) = cref_frame(&g);
        assert_eq!(
            one, two,
            "{name}: old_bits rebase changes the C command list"
        );
    }
}

/// With `old_bits`, `bit_size` must be more than 8 * data_byte_offset, compared
/// in u64 (hevc_d_h265.c:1808), and what is left of it must fit into the buffer
/// (:1815).
#[test]
fn old_bits_gate_edges_match_head() {
    for (offset, bits, bytesused, ok) in [
        (24u32, 8 * 24u32, BYTESUSED, false),     // nothing left
        (24, 8 * 24 - 1, BYTESUSED, false),       // less than nothing
        (0, 0, BYTESUSED, false),                 // nothing at all
        (1 << 29, u32::MAX, u32::MAX, false),     // 8 * offset is 0 in u32
        ((1 << 29) + 1, 64, u32::MAX, false),     // 8 * offset is 8 in u32
        (24, 8 * 24 + 1, BYTESUSED, true),        // one bit left
        (24, 8 * 24 + 8 * 1000, 1024, true),      // exact fit
        (24, 8 * 24 + 8 * 1000 + 1, 1024, false), // one bit too many
        (0, 8 * 1024, 1024, true),                // nothing to subtract
    ] {
        let mut sl_list = slices(&[sl(0, I, false, 0)], 0);
        sl_list[0].data_byte_offset = offset;
        sl_list[0].bit_size = bits;
        let mut f = frame(sps(128, 96, 4, 0, 0), pps(0, 0), sl_list, 16);
        f.old_bits = true;
        let rc = cref_rc(&f, bytesused);
        assert_eq!(rc == 0, ok, "C offset={offset} bits={bits} rc={rc}");
        if !ok {
            assert_eq!(rc, -22, "EINVAL");
        }
        assert_eq!(
            rust_gates(&f, bytesused).is_ok(),
            ok,
            "Rust offset={offset} bits={bits}"
        );
    }
}
