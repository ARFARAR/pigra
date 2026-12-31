// SPDX-License-Identifier: GPL-2.0-only
//! `config_pv` compared with upstream's `vc4_crtc_config_pv` (vc4_crtc.c:360-504,
//! in `crates/pigra-cref/cref/pv_timing.c`) for every CEA mode in drm_edid.c.
//!
//! Both sides get the mode as `vc4_hdmi_encoder_atomic_check` leaves it: after the
//! check and fixup of odd horizontal timings (vc4_hdmi.c:1783-1803) and
//! `drm_mode_set_crtcinfo` (:1820), both from the C side. A mode which that check
//! refuses is left out. The Rust version of the fixup is tested in pigra-hdmi.

use pigra_cref::{
    CrefDisplayMode, CrefPvWrite, pigra_cref_cea_mode, pigra_cref_config_pv,
    pigra_cref_hdmi_odd_h_check, pigra_cref_mode_set_crtcinfo,
};
use pigra_pv::PvFormat;
use pigra_pv::timing::{ClockSelect, PvMode, PvPpc, PvTimingInputs, config_pv};
use pigra_regs::pv::{BCM2712_PV_PIXELS_PER_CLOCK, BCM2712_PV_PIXELS_PER_CLOCK_INT};
use pigra_test_bank::RecordingBank;

/// `CRTC_INTERLACE_HALVE_V | CRTC_STEREO_DOUBLE` (drm_modes.h:183-184), as in
/// vc4_hdmi.c:1820.
const ENCODER_CRTCINFO_FLAGS: core::ffi::c_int = (1 << 0) | (1 << 1);
/// `DRM_MODE_FLAG_INTERLACE` (uapi drm_mode.h:61).
const FLAG_INTERLACE: u32 = 1 << 4;
/// `fifo_depth` of the BCM2712 pixelvalves (vc4_crtc.c:1338, :1352).
const FIFO_DEPTH: u32 = 64;
/// An interlaced mode has 13 writes, a progressive one 11.
const LOG_CAP: usize = 32;
/// VICs 1 to 127 and 193 to 219 (drm_edid.c).
const CEA_MODE_COUNT: usize = 154;

/// Every CEA mode with its VIC, in table order.
fn cea_modes() -> Vec<(u32, CrefDisplayMode)> {
    let mut out = Vec::new();
    for i in 0.. {
        let mut m = CrefDisplayMode::default();
        // SAFETY: `m` is a live, writable CrefDisplayMode.
        let vic = unsafe { pigra_cref_cea_mode(i, &mut m) };
        if vic == 0 {
            break;
        }
        out.push((vic, m));
    }
    out
}

/// The adjusted mode for BCM2712 (vc4_hdmi.c:3500-3501), or `None` if it still has
/// odd horizontal timings.
fn adjusted(raw: &CrefDisplayMode) -> Option<CrefDisplayMode> {
    let mut m = *raw;
    // SAFETY: `m` is a live, writable CrefDisplayMode.
    if unsafe { pigra_cref_hdmi_odd_h_check(&mut m, false, true) } != 0 {
        return None;
    }
    // SAFETY: as above.
    unsafe { pigra_cref_mode_set_crtcinfo(&mut m, ENCODER_CRTCINFO_FLAGS) };
    Some(m)
}

fn c_writes(m: &CrefDisplayMode) -> Vec<(usize, u32)> {
    let mut log = [CrefPvWrite::default(); LOG_CAP];
    // SAFETY: `m` is readable; `log` holds LOG_CAP writable entries.
    let n = unsafe {
        pigra_cref_config_pv(
            m,
            BCM2712_PV_PIXELS_PER_CLOCK as u8,
            BCM2712_PV_PIXELS_PER_CLOCK_INT as u8,
            FIFO_DEPTH,
            ClockSelect::Dsi as u32,
            log.as_mut_ptr(),
            LOG_CAP as u32,
        )
    } as usize;
    assert!(n <= LOG_CAP, "C made {n} writes");
    log[..n]
        .iter()
        .map(|w| (w.offset as usize, w.value))
        .collect()
}

fn ppc(n: u32) -> PvPpc {
    match n {
        1 => PvPpc::One,
        2 => PvPpc::Two,
        other => panic!("pixels_per_clock {other}"),
    }
}

fn rust_writes(m: &CrefDisplayMode) -> Vec<(usize, u32)> {
    // Plain horizontal timings, vertical ones for the CRTC: see `PvMode`.
    let mode = PvMode {
        hdisplay: m.hdisplay,
        htotal: m.htotal,
        hsync_start: m.hsync_start,
        hsync_end: m.hsync_end,
        vdisplay: m.crtc_vdisplay,
        vtotal: m.crtc_vtotal,
        vsync_start: m.crtc_vsync_start,
        vsync_end: m.crtc_vsync_end,
        interlace: m.flags & FLAG_INTERLACE != 0,
        // Always 1 for HDMI (vc4_crtc.c:373).
        pixel_rep: 1,
        ppc: ppc(BCM2712_PV_PIXELS_PER_CLOCK),
        ppc_int: ppc(BCM2712_PV_PIXELS_PER_CLOCK_INT),
    };
    let bank = RecordingBank::new();
    let inputs = PvTimingInputs {
        mode,
        format: PvFormat::Format24,
        clock_select: ClockSelect::Dsi,
        fifo_depth: FIFO_DEPTH,
    };
    assert_eq!(config_pv(&bank, &inputs), Ok(()), "{mode:?}");
    bank.writes.borrow().clone()
}

#[test]
fn config_pv_matches_cref_over_every_cea_mode() {
    let modes = cea_modes();
    assert_eq!(modes.len(), CEA_MODE_COUNT, "the C reference's CEA tables");
    let (mut progressive, mut interlaced, mut refused) = (0, Vec::new(), Vec::new());
    for (vic, raw) in &modes {
        let Some(m) = adjusted(raw) else {
            refused.push(*vic);
            continue;
        };
        assert_eq!(rust_writes(&m), c_writes(&m), "VIC {vic}");
        if m.flags & FLAG_INTERLACE != 0 {
            interlaced.push(*vic);
        } else {
            progressive += 1;
        }
    }
    // 1080i, 480i and 576i were compared, and many progressive modes.
    for vic in [5, 6, 20, 21] {
        assert!(
            interlaced.contains(&vic),
            "VIC {vic} not compared: {interlaced:?}"
        );
    }
    assert!(
        progressive > 100,
        "{progressive} progressive modes compared"
    );
    eprintln!(
        "config_pv parity: {progressive} progressive, {} interlaced {interlaced:?}, refused by odd-h {refused:?}",
        interlaced.len()
    );
}
