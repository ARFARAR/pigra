// SPDX-License-Identifier: GPL-2.0-only
//! End-to-end tests of the HVS6 modules: they build realistic `PlaneHwInputs` for typical Pi 5 use
//! cases, run `compute_plane_dlist` and `atomic_flush`, and check the writes a `RecordingBank`
//! captured. Tests only; the module exports nothing.

#[cfg(test)]
mod tests {
    extern crate std;

    use pigra_regs::hvs::{SCALER5_DLIST_START, dlist::ctl0};
    use pigra_test_bank::RecordingBank;

    use crate::csc::{ColorEncoding, ColorRange};
    use crate::dlist::{
        BlendMode, PageFlipInputs, PlaneHwInputs, PlaneModifier, Rotation, ScalingMode, UpmAssign,
        async_page_flip, compute_plane_dlist,
    };
    use crate::flush::{Argb64Color, FlushInputs, atomic_flush};
    use crate::format::{self, DrmFormat};
    use crate::probe::Stepping;

    // ─── Scenario builders ────────────────────────────────────────────────────

    fn argb_unity_1080p(stepping: Stepping) -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Xrgb8888).unwrap();
        PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 1920,
            crtc_h: 1080,
            unclipped_crtc_w: 1920,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt601,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x0001_0000_0000, 0, 0],
            pitches: [1920 * 4, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        }
    }

    fn argb_ppf_1080p_to_4k(stepping: Stepping) -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Xrgb8888).unwrap();
        PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 3840,
            crtc_h: 2160,
            unclipped_crtc_w: 3840,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt601,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x0001_0000_0000, 0, 0],
            pitches: [1920 * 4, 0, 0],
            modifier: PlaneModifier::Linear,
            stepping,
            linear_kernel_dlist_offset: 42,
            nearest_kernel_dlist_offset: 42,
            upm: [UpmAssign::default(); 3],
        }
    }

    fn nv12_bt709_lr_1080p(stepping: Stepping) -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 1920 << 16,
            src_h_16_16: 1080 << 16,
            fb_width: 1920,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 1920,
            crtc_h: 1080,
            unclipped_crtc_w: 1920,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x0001_0000_0000, 0x0001_0010_0000, 0],
            pitches: [1920, 960, 0],
            modifier: PlaneModifier::Linear,
            stepping,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        }
    }

    fn nv12_sand128_4k(stepping: Stepping) -> PlaneHwInputs {
        let fmt = format::lookup(DrmFormat::Nv12).unwrap();
        PlaneHwInputs {
            format: *fmt,
            src_x_16_16: 0,
            src_y_16_16: 0,
            src_w_16_16: 3840 << 16,
            src_h_16_16: 2160 << 16,
            fb_width: 3840,
            crtc_x: 0,
            crtc_y: 0,
            crtc_w: 3840,
            crtc_h: 2160,
            unclipped_crtc_w: 3840,
            alpha_16: 0xffff,
            blend_mode: BlendMode::Replace,
            color_encoding: ColorEncoding::Bt709,
            color_range: ColorRange::LimitedRange,
            rotation: Rotation::None,
            no_interpolate: false,
            chroma_siting_h: 0,
            chroma_siting_v: 0,
            plane_paddrs: [0x0002_0000_0000, 0x0002_0040_0000, 0],
            pitches: [3840, 1920, 0],
            modifier: PlaneModifier::BroadcomSand128 { tile_height: 128 },
            stepping,
            linear_kernel_dlist_offset: 0,
            nearest_kernel_dlist_offset: 0,
            upm: [UpmAssign::default(); 3],
        }
    }

    fn flush_single(bank: &RecordingBank, dlist: &[u32], stepping: Stepping) -> u32 {
        let planes: &[&[u32]] = &[dlist];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: Argb64Color(0),
            enable_bg_fill: false,
            stepping,
        };
        atomic_flush(bank, &inputs, 0).unwrap()
    }

    // ─── Scenario 1: 1080p ARGB8888 unity full-screen ─────────────

    #[test]
    fn pipeline_argb_unity_1080p_dlist_count() {
        let inputs = argb_unity_1080p(Stepping::C0);
        let mut buf = [0u32; 32];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        // Unity RGB: CTL0 POS0 CTL2 POS2 POS3 PTR0 PTR1 PTR2 END = 9 words.
        assert_eq!(state.dlist_count, 9, "unity ARGB dlist = 9 words");
        assert!(state.is_unity);
        assert!(!state.is_yuv);
        assert_eq!(state.lbm_offset, None);
    }

    #[test]
    fn pipeline_argb_unity_flush_write_count() {
        let inputs = argb_unity_1080p(Stepping::C0);
        let mut buf = [0u32; 32];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let bank = RecordingBank::new();
        let total = flush_single(&bank, state.dlist, Stepping::C0);
        // 9 plane words + 1 END = 10 total_words.
        assert_eq!(total, 10, "total_words = 10 for unity ARGB");
        let writes = bank.writes.borrow();
        // 9 plane + 1 END + 1 bgfill_C0 + 1 LPTRS = 12 writes.
        assert_eq!(writes.len(), 12);
        // First write at SCALER5_DLIST_START, last write is LPTRS.
        assert_eq!(
            writes[0].0, SCALER5_DLIST_START,
            "first write = dlist start"
        );
        // END at position 9.
        assert_eq!(writes[9].1, ctl0::END, "END sentinel at index 9");
    }

    // ─── Scenario 2: 1080p to 4K ARGB8888 PPF upscale ─────────────

    #[test]
    fn pipeline_argb_ppf_upscale_dlist_count() {
        let inputs = argb_ppf_1080p_to_4k(Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        // Scaled: base 10 (CTL0 POS0 CTL2 POS1 POS2 POS3 PTR0 PTR1 PTR2 END)
        // + LBM(1) + H-PPF(1) + V-PPF(2 with context) + kernel_ptrs(4) = 18.
        assert_eq!(state.dlist_count, 18, "PPF upscale dlist = 18 words");
        assert!(!state.is_unity);
        assert_eq!(state.x_scaling[0], ScalingMode::Ppf);
        assert_eq!(state.y_scaling[0], ScalingMode::Ppf);
        assert!(state.lbm_offset.is_some());
    }

    // ─── Scenario 3: 1080p NV12 BT.709 LR unity ─────────────

    #[test]
    fn pipeline_nv12_unity_dlist_is_yuv() {
        let inputs = nv12_bt709_lr_1080p(Stepping::C0);
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        assert!(state.is_yuv, "NV12 pipeline: is_yuv");
        // NV12 unity has CSC enabled.
        use pigra_regs::hvs::dlist::ctl2;
        let ctl2_word = state.dlist[2];
        assert_ne!(ctl2_word & ctl2::CSC_ENABLE_C, 0, "CSC enabled in pipeline");
        // 2 planes: 6 PTR words.
        assert_ne!(state.ptr0_offset[1], 0, "chroma plane present");
    }

    #[test]
    fn pipeline_nv12_unity_flush_succeeds() {
        let inputs = nv12_bt709_lr_1080p(Stepping::C0);
        let mut buf = [0u32; 128];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let bank = RecordingBank::new();
        let total = flush_single(&bank, state.dlist, Stepping::C0);
        assert!(total > 9, "NV12 dlist is more than 9 words");
        assert!(total <= 32, "NV12 dlist is bounded");
    }

    // ─── Scenario 4: 4K NV12 SAND128 unity ─────────────────

    #[test]
    fn pipeline_sand128_nv12_4k_dlist_is_sand() {
        let inputs = nv12_sand128_4k(Stepping::C0);
        let mut buf = [0u32; 64];
        let state = compute_plane_dlist(&inputs, &mut buf).unwrap();
        let addr_mode = (state.dlist[0] & ctl0::ADDR_MODE_MASK) >> ctl0::ADDR_MODE_SHIFT;
        assert_eq!(addr_mode, ctl0::ADDR_MODE_128B, "SAND128 addr mode");
        assert!(state.is_yuv);
    }

    // ─── Scenario 5: Async page-flip ─────────────────────────────────────────

    #[test]
    fn pipeline_async_page_flip_changes_ptr_only() {
        let inputs = argb_unity_1080p(Stepping::C0);
        let mut buf = [0u32; 32];
        let mut state = compute_plane_dlist(&inputs, &mut buf).unwrap();

        // Record dlist words before flip (except PTR0/PTR1).
        let ctl0_before = state.dlist[0];
        let pos0_before = state.dlist[1];
        let end_before = state.dlist[8];

        let new_paddr: u64 = 0xDEAD_BEEF_0000;
        let flip = PageFlipInputs {
            new_paddrs: [new_paddr, 0, 0],
            vflip: false,
        };
        async_page_flip(&mut state, 0, &flip);

        assert_eq!(state.dlist[0], ctl0_before, "CTL0 unchanged after flip");
        assert_eq!(state.dlist[1], pos0_before, "POS0 unchanged after flip");
        assert_eq!(state.dlist[8], end_before, "END unchanged after flip");

        let ptr1 = state.dlist[state.ptr0_offset[0] as usize + 1];
        assert_eq!(ptr1, 0xBEEF_0000u32, "PTR1 updated to lower 32 bits");
    }

    // ─── Scenario 6: Two-plane composition ───────────

    #[test]
    fn pipeline_two_plane_composition_flush() {
        // Build NV12 (bottom) and ARGB UI overlay (top).
        let yuv_inputs = nv12_bt709_lr_1080p(Stepping::C0);
        let rgb_inputs = argb_unity_1080p(Stepping::C0);

        let mut yuv_buf = [0u32; 128];
        let mut rgb_buf = [0u32; 32];

        let yuv_state = compute_plane_dlist(&yuv_inputs, &mut yuv_buf).unwrap();
        let rgb_state = compute_plane_dlist(&rgb_inputs, &mut rgb_buf).unwrap();

        let bank = RecordingBank::new();
        let planes: &[&[u32]] = &[yuv_state.dlist, rgb_state.dlist];
        let inputs = FlushInputs {
            plane_dlists: planes,
            channel: 0,
            bg_color: Argb64Color(0xff00_0000_0000_0000),
            enable_bg_fill: true,
            stepping: Stepping::C0,
        };
        let total = atomic_flush(&bank, &inputs, 0).unwrap();
        // total = yuv_dlist_count + rgb_dlist_count + 1 (END).
        let expected = yuv_state.dlist_count + rgb_state.dlist_count + 1;
        assert_eq!(total, expected, "two-plane total words");
        let writes = bank.writes.borrow();
        // Verify YUV plane words come first.
        assert_eq!(writes[0].0, SCALER5_DLIST_START, "YUV plane at dlist start");
    }
}
