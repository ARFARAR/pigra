// SPDX-License-Identifier: GPL-2.0-only
//! `updated_ps` fails with -EINVAL when a tile starts at or after the edge of
//! the frame (hevc_d_h265.c:1396-1397, :1405-1406). `tile_bounds` must refuse
//! the same grids: here the last position that passes and the next one.
//!
//! The other -EINVAL of `updated_ps`, `log2_ctb_size < diff_cu_qp_delta_depth`
//! (:1358-1359), is tested with `encode_pps` in src/phase1.rs.

use pigra_hevc::decode_slice::{COL_BD_LEN, ROW_BD_LEN, TileConfigError, tile_bounds};
use pigra_hevc::v4l2_hevc::{Pps, pps_flags};

fn grid(cols: &[u8], rows: &[u8]) -> Pps {
    let mut pps = Pps {
        flags: pps_flags::FLAG_TILES_ENABLED,
        num_tile_columns_minus1: cols.len() as u8,
        num_tile_rows_minus1: rows.len() as u8,
        ..Pps::default()
    };
    pps.column_width_minus1[..cols.len()].copy_from_slice(cols);
    pps.row_height_minus1[..rows.len()].copy_from_slice(rows);
    pps
}

fn run(pps: &Pps, ctb_w: u32, ctb_h: u32) -> Result<(u32, u32), TileConfigError> {
    let mut col_bd = [0u32; COL_BD_LEN];
    let mut row_bd = [0u32; ROW_BD_LEN];
    tile_bounds(pps, ctb_w, ctb_h, &mut col_bd, &mut row_bd)
}

#[test]
fn col_boundary_at_frame_edge_is_refused() {
    // The frame is 10 CTBs wide. With a first column of 9 the second starts at
    // 9 and has one CTB; with a first column of 10 nothing is left for it.
    assert_eq!(run(&grid(&[8], &[]), 10, 4), Ok((2, 1)));
    assert_eq!(
        run(&grid(&[9], &[]), 10, 4),
        Err(TileConfigError::BoundsExceedFrame)
    );
}

#[test]
fn row_boundary_at_frame_edge_is_refused() {
    assert_eq!(run(&grid(&[], &[2]), 10, 4), Ok((1, 2)));
    assert_eq!(
        run(&grid(&[], &[3]), 10, 4),
        Err(TileConfigError::BoundsExceedFrame)
    );
}

#[test]
fn later_boundary_checked_too() {
    // The start of the third column: 3 + 3 = 6 passes in a frame of 7 CTBs,
    // 3 + 4 = 7 does not.
    assert_eq!(run(&grid(&[2, 2], &[]), 7, 2), Ok((3, 1)));
    assert_eq!(
        run(&grid(&[2, 3], &[]), 7, 2),
        Err(TileConfigError::BoundsExceedFrame)
    );
}
