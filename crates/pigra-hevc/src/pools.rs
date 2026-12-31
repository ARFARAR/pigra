// SPDX-License-Identifier: GPL-2.0

//! Sizes of the decode buffers: mirrors of the upstream size formulas. The C
//! shim allocates the buffers and the kernel module checks the sizes it gets
//! against these.
//! - `hevc_d_round_up_size` (hevc_d_video.c:38-44)
//! - `hevc_d_bit_buf_size`  (hevc_d_video.c:46-63)
//! - PU/Coeff sizes         (hevc_d_h265.c:2356-2357)
//! - the exhausted-pool realloc size (`phase1_thread`, hevc_d_h265.c:2132-2151)
//! - colmv stride/picsize   (`aux_q_alloc`, hevc_d_h265.c:345-347, from the
//!   CAPTURE format)

/// `ALIGN(x, 64)` of both colmv dimensions, hevc_d_h265.c:345-347.
pub const COLMV_DIM_ALIGN: u32 = 64;
/// Height-to-rows shift in `aux_q_alloc`, hevc_d_h265.c:347 (`>> 4`).
pub const COLMV_ROWS_SHIFT: u32 = 4;
/// "Admit no size < 256", hevc_d_video.c:40-41: below `1 << 8` the exponent is
/// that of x = 256 (`n = x < 256 ? 7 : ilog2(x) - 1`, and `ilog2(256) - 1 = 7`).
pub const ROUND_UP_MIN_SHIFT: u32 = 8;
/// Picture size of Annex A level 3.1, hevc_d_video.c:53-58.
pub const BIT_BUF_LVL31_WXH: usize = 983_040;

/// Mirror of `hevc_d_round_up_size` (hevc_d_video.c:38-44):
/// `n = x < 256 ? 7 : ilog2(x) - 1; x >= 3 << n ? 4 << n : 3 << n`.
///
/// With k = floor(log2(max(x, 256))):
/// - 2^k <= x < 1.5 * 2^k gives `3 << n` = 1.5 * 2^k;
/// - 1.5 * 2^k <= x < 2^(k+1) gives `4 << n` = 2^(k+1);
/// - x < 256 gives 384.
///
/// The result is always greater than x, so a size this function returned must
/// not be passed to it again: it would grow. Upstream passes only pixel counts,
/// and `next_size` passes `x + 1` on purpose.
pub const fn round_up_size(x: usize) -> usize {
    let k = if x < (1 << ROUND_UP_MIN_SHIFT) {
        ROUND_UP_MIN_SHIFT
    } else {
        x.ilog2()
    };
    let n = k - 1;
    let three = 3usize << n;
    if x >= three { 4usize << n } else { three }
}

/// Size of one PU buffer, hevc_d_h265.c:2357.
pub const fn pu_size(wxh: usize) -> usize {
    round_up_size(wxh / 4)
}

/// Size of one Coeff buffer, hevc_d_h265.c:2356.
pub const fn coeff_size(wxh: usize) -> usize {
    round_up_size(wxh)
}

/// Growth step of the Phase 1 pool-exhausted realloc: `next_size`,
/// hevc_d_h265.c:122-125 (`hevc_d_round_up_size(x + 1)`).
///
/// From a size [`round_up_size`] returned, the step is 4/3 (1.5 * 2^k to
/// 2^(k+1)) and 3/2 (2^k to 1.5 * 2^k) in turn, so two steps double the buffer
/// and the `HEVC_P1_REALLOC_MAX_RETRIES` = 8 steps a frame may take grow it 16
/// times.
pub const fn next_size(x: usize) -> usize {
    round_up_size(x + 1)
}

/// Size a pool-exhausted realloc asks for, `phase1_thread`
/// (hevc_d_h265.c:2133-2134 PU, :2145-2146 Coeff):
/// `max(next_size(hwbuf->size), ctx->{pu,coeff}_size_max)`. The ctx then
/// records the size it got in `{pu,coeff}_size_max` (:2139, :2151), which
/// `h265_ctx_uninit` zeroes at STREAMOFF.
///
/// So the maximum never decreases within a stream, and a slot exhausted later
/// goes straight to the largest size the stream has needed so far.
pub const fn realloc_size(cur: usize, size_max: usize) -> usize {
    let next = next_size(cur);
    if next > size_max { next } else { size_max }
}

/// `ALIGN_DOWN` granularity of the PU/Coeff strides, hevc_d_h265.c:2210.
pub const STRIDE_ALIGN: u32 = 64;

/// PU/Coeff byte stride, `ALIGN_DOWN(size / pic_height_in_ctbs_y, 64)`,
/// hevc_d_h265.c:2208-2214 (`phase1_claimed`; `phase2_claimed` uses the same
/// `de->pu_stride` / `de->coeff_stride`, :2052-2055).
///
/// The size is that of the buffer as allocated now, not one computed from the
/// frame: only a larger stride gives the exhausted engine more room, so a
/// re-run after a realloc must take it from the grown buffer. Returns 0 when
/// `ctb_height` is 0; the caller refuses that, because a zero stride would put
/// every CTB row at the same address.
pub const fn pu_coeff_stride(alloc_size: usize, ctb_height: u32) -> u32 {
    if ctb_height == 0 {
        return 0;
    }
    let per_row = alloc_size / (ctb_height as usize);
    ((per_row as u32) / STRIDE_ALIGN) * STRIDE_ALIGN
}

/// colmv byte stride, `ALIGN(ctx->dst_fmt.width, 64)`, hevc_d_h265.c:345. `w`
/// is the CAPTURE width, not the SPS width.
pub const fn colmv_stride(w: u32) -> u32 {
    (w + (COLMV_DIM_ALIGN - 1)) & !(COLMV_DIM_ALIGN - 1)
}

/// colmv size of one picture, `colmv_stride * (ALIGN(dst_fmt.height, 64) >> 4)`,
/// hevc_d_h265.c:346-347 (CAPTURE dimensions).
pub const fn colmv_picsize(w: u32, h: u32) -> usize {
    (colmv_stride(w) as usize) * ((colmv_stride(h) >> COLMV_ROWS_SHIFT) as usize)
}

/// Default size of a compressed-bitstream buffer: `hevc_d_bit_buf_size`
/// (hevc_d_video.c:46-63). The driver itself uses the C shim's
/// `pigra_hevc_bit_buf_size`; this one tests the formula.
pub const fn bit_buf_size(w: u32, h: u32, bits_minus8: u32) -> usize {
    let wxh = (w as usize) * (h as usize);
    let mut bits_alloc = if wxh < BIT_BUF_LVL31_WXH {
        wxh * 3 / 4
    } else if wxh < BIT_BUF_LVL31_WXH * 2 {
        BIT_BUF_LVL31_WXH * 3 / 4
    } else {
        wxh * 3 / 8
    };
    bits_alloc += (bits_alloc * bits_minus8 as usize) / 8;
    round_up_size(bits_alloc)
}

#[cfg(test)]
mod tests {
    use crate::pools::*;

    // The sizes below are computed by hand from the formulas.
    #[test]
    fn sizes_1920x1088() {
        let wxh = 1920usize * 1088;
        assert_eq!(pu_size(wxh), 524_288); // 522240 >= 3<<17 -> 4<<17 = 512 KiB
        assert_eq!(coeff_size(wxh), 2_097_152); // 2088960 >= 3<<19 -> 2 MiB
        assert_eq!(colmv_picsize(1920, 1088), 130_560); // 1920*(1088>>4)
    }

    #[test]
    fn sizes_3840x2160() {
        let wxh = 3840usize * 2160;
        assert_eq!(pu_size(wxh), 2_097_152); // 2073600 >= 3<<19 -> 2 MiB
        assert_eq!(coeff_size(wxh), 8_388_608); // 8294400 >= 3<<21 -> 8 MiB
        // ALIGN(2160,64)=2176 -> 3840*136
        assert_eq!(colmv_picsize(3840, 2160), 522_240);
    }

    #[test]
    fn sizes_4096x4096_cap() {
        let wxh = 4096usize * 4096;
        assert_eq!(pu_size(wxh), 6_291_456); // 2^22 < 3<<21 -> 6 MiB
        assert_eq!(coeff_size(wxh), 25_165_824); // 2^24 < 3<<23 -> 24 MiB
        assert_eq!(colmv_picsize(4096, 4096), 1_048_576); // 1 MiB
    }

    #[test]
    fn sizes_small_fixture_128x96() {
        let wxh = 128usize * 96;
        assert_eq!(pu_size(wxh), 4_096); // round_up(3072) = 4<<10
        assert_eq!(coeff_size(wxh), 16_384); // round_up(12288) = 4<<12
    }

    #[test]
    fn sizes_narrow_fixture_32x240() {
        // SPS 32x240: CAPTURE NV12MT_COL128 is ALIGN(32,128) x ALIGN(240,8)
        // = 128x240 (hevc_d_video.c:127-130).
        let wxh = 128usize * 240;
        assert_eq!(pu_size(wxh), 8_192); // round_up(7680) = 4<<11
        assert_eq!(coeff_size(wxh), 32_768); // round_up(30720) = 4<<13
    }

    #[test]
    fn round_up_floor_is_384() {
        // hevc_d_video.c:40-41: x < 256 -> n = 7 -> 3<<7 (x < 384 always).
        assert_eq!(round_up_size(0), 384);
        assert_eq!(round_up_size(255), 384);
        assert_eq!(round_up_size(383), 384);
        assert_eq!(round_up_size(384), 512);
    }

    #[test]
    fn next_size_alternates_four_thirds_and_three_halves() {
        // hevc_d_h265.c:122-125 (see `next_size`).
        assert_eq!(next_size(3 << 11), 4 << 11); // x 4/3
        assert_eq!(next_size(4 << 11), 3 << 12); // x 3/2
        assert_eq!(next_size(next_size(3 << 11)), 2 * (3 << 11));
        assert_eq!(next_size(pu_size(128 * 240)), pu_size(128 * 240) * 3 / 2);
        // HEVC_P1_REALLOC_MAX_RETRIES = 8 steps grow a pool 16 times.
        let mut s = coeff_size(3840 * 2160);
        for _ in 0..8 {
            s = next_size(s);
        }
        assert_eq!(s, 16 * coeff_size(3840 * 2160));
    }

    /// What [`round_up_size`] and [`next_size`] document, for every x below
    /// 2^20 and at every edge up to 2^40.
    #[test]
    fn round_up_size_head_buckets() {
        const EXHAUSTIVE_LIMIT: usize = 1 << 20;
        const BOUNDARY_MAX_SHIFT: u32 = 40;
        for x in 0..EXHAUSTIVE_LIMIT {
            let k = if x < (1 << ROUND_UP_MIN_SHIFT) {
                ROUND_UP_MIN_SHIFT
            } else {
                usize::BITS - 1 - x.leading_zeros()
            };
            let n = k - 1;
            let want = if x >= 3usize << n {
                4usize << n
            } else {
                3usize << n
            };
            assert_eq!(round_up_size(x), want, "round_up_size({x})");
            assert!(round_up_size(x) > x, "no fixed point: {x}");
        }
        for k in ROUND_UP_MIN_SHIFT..BOUNDARY_MAX_SHIFT {
            let (p, h, p2) = (1usize << k, 3usize << (k - 1), 1usize << (k + 1));
            // 2^k <= x < 1.5 * 2^k gives 1.5 * 2^k,
            assert_eq!(round_up_size(p), h);
            assert_eq!(round_up_size(h - 1), h);
            // 1.5 * 2^k <= x < 2^(k+1) gives 2^(k+1).
            assert_eq!(round_up_size(h), p2);
            assert_eq!(round_up_size(p2 - 1), p2);
            // A returned size grows when it is passed in again.
            assert_eq!(round_up_size(p2), 3usize << k);
            // Growth factors of the realloc step.
            assert_eq!(next_size(h), p2); // x 4/3
            assert_eq!(next_size(p2), 3usize << k); // x 3/2
        }
    }

    /// The realloc floor (hevc_d_h265.c:2133-2151): with `size_max` kept as
    /// upstream keeps it, no realloc returns less than an earlier one, in
    /// whatever order the slots run out.
    #[test]
    fn realloc_size_never_shrinks_below_size_max() {
        // Three slots (HEVC_D_P2BUF_COUNT) at the 4K STREAMON Coeff size;
        // exhaust them in an irregular order.
        let base = coeff_size(3840 * 2160);
        let mut slots = [base; 3];
        let mut size_max = 0usize;
        let mut largest = 0usize;
        for &i in &[0usize, 0, 1, 2, 0, 2, 2, 1, 0, 1] {
            let got = realloc_size(slots[i], size_max);
            assert!(got >= largest, "slot {i}: {got} < earlier {largest}");
            assert!(got > slots[i], "a realloc always grows its slot");
            assert!(got >= size_max);
            slots[i] = got;
            size_max = got; // ctx->{pu,coeff}_size_max = hwbuf->size
            largest = largest.max(got);
        }
        // A slot still at its STREAMON size goes straight to the floor.
        assert_eq!(realloc_size(base, size_max), size_max);
        // Without a floor (size_max = 0, i.e. after STREAMOFF) it is next_size.
        assert_eq!(realloc_size(base, 0), next_size(base));
    }

    #[test]
    fn stride_matches_align_down_of_alloc_over_ctb_rows() {
        // 4K, CTB 64 -> 34 CTB rows; coeff pool 8 MiB.
        let rows = 2160u32.div_ceil(64);
        assert_eq!(rows, 34);
        let coeff = coeff_size(3840 * 2160);
        // ALIGN_DOWN(8388608 / 34, 64) = ALIGN_DOWN(246723, 64) = 246720.
        assert_eq!(pu_coeff_stride(coeff, rows), 246_720);
        assert_eq!(pu_coeff_stride(coeff, rows) % 64, 0);
        // A grown pool gives a larger stride.
        assert!(pu_coeff_stride(next_size(coeff), rows) > pu_coeff_stride(coeff, rows));
        // No division by zero.
        assert_eq!(pu_coeff_stride(coeff, 0), 0);
    }

    #[test]
    fn stride_never_overruns_the_allocation() {
        // stride * rows <= alloc for every size and row count: the decoder
        // stays inside the buffer.
        for wxh in [128 * 96usize, 1920 * 1088, 3840 * 2160] {
            for rows in 1u32..=64 {
                let pu = pu_size(wxh);
                let co = coeff_size(wxh);
                assert!((pu_coeff_stride(pu, rows) as usize) * (rows as usize) <= pu);
                assert!((pu_coeff_stride(co, rows) as usize) * (rows as usize) <= co);
            }
        }
    }

    #[test]
    fn bit_buf_4k_default() {
        // 3840*2160 >= 2*983040 -> wxh*3/8 = 3_110_400; +2/8 -> 3_888_000;
        // round_up: 3_888_000 >= 3<<20 -> 4<<20 = 4 MiB (upstream calls with
        // bits_minus8 = 2, hevc_d_video.c:85).
        assert_eq!(bit_buf_size(3840, 2160, 2), 4_194_304);
    }
}
