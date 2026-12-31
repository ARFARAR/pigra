// SPDX-License-Identifier: GPL-2.0-only
//! Vblank timestamping helpers: HVS scanline read and HVS-to-PV translation. Mirrors
//! `vc4_crtc_get_cob_allocation` and `vc4_crtc_get_scanout_position` (Linux 7.4 vc4_crtc.c:83-251),
//! GEN_6 branch only. Register reads over `MmioBankRead` without side effects, so callable from
//! hard-interrupt context.
//!
//! The caller is `pigra_drm_scanout_position` (kernel/drm/plane_update.rs), used by
//! `pigra_crtc_get_scanout_position` (kernel/drm/modeset_shim.c). The DRM core calls that through
//! `drm_crtc_helper_funcs.get_scanout_position`, paired with
//! `drm_crtc_vblank_helper_get_vblank_timestamp`, so that vblank timestamps do not jitter with the
//! interrupt latency.
//!
//! The interlace arm (Linux 7.4 vc4_crtc.c:155-171): `vpos` halved, and `hpos += crtc_htotal / 2`
//! when the status word's OFIELD bit is clear. The frame count's parity is no substitute: it
//! survives the channel reset, so it says nothing about which field is being scanned.
//! it says nothing about which field is being scanned.

use super::probe::Stepping;
use crate::pigra_asm::MmioBankRead;
use crate::pigra_regs::hvs::{
    HVS_NUM_CHANNELS, cob, dispx_status, scaler6_dispx_cob_c0, scaler6_dispx_cob_d0,
    scaler6_dispx_status_c0, scaler6_dispx_status_d0,
};

/// Stepping-dispatched `SCALER6_DISPX_STATUS(x)` offset.
#[inline]
const fn scaler6_dispx_status(stepping: Stepping, channel: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_status_c0(channel),
        Stepping::D0 => scaler6_dispx_status_d0(channel),
    }
}

/// Stepping-dispatched `SCALER6_DISPX_COB(x)` offset.
#[inline]
const fn scaler6_dispx_cob(stepping: Stepping, channel: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_cob_c0(channel),
        Stepping::D0 => scaler6_dispx_cob_d0(channel),
    }
}

/// COB allocation for one channel expressed in pixels — the input to the
/// HVS-to-PV translation. Mirrors the `cob_size` local in
/// `vc4_crtc_get_scanout_position` (vc4_crtc.c:173).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CobAllocation {
    /// COB slice size in pixels: `top - base + 4`. Matches upstream
    /// arithmetic verbatim (vc4_crtc.c:104).
    pub cob_size_px: u32,
}

/// Slim subset of `drm_display_mode` needed by the HVS-to-PV translation:
/// the fields upstream reads on vc4_crtc.c:155, :170, :175, :212 — the
/// "crtc_" variants where upstream reads those, the plain ones for
/// `vblank_lines`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScanoutModeTimings {
    /// `mode->crtc_hdisplay` — used to convert cob byte-size into fifo_lines.
    pub crtc_hdisplay: u32,
    /// `mode->vdisplay` — vblank_lines = vtotal - vdisplay.
    pub vdisplay: u32,
    /// `mode->vtotal` — vblank_lines = vtotal - vdisplay.
    pub vtotal: u32,
    /// `mode->crtc_htotal` — the odd-field `hpos` correction (vc4_crtc.c:170).
    pub crtc_htotal: u32,
    /// `mode->flags & DRM_MODE_FLAG_INTERLACE` (vc4_crtc.c:155).
    pub interlace: bool,
}

/// Result of one scanout-position query. Mirrors the four out-parameters of
/// `vc4_crtc_get_scanout_position` (vpos, hpos, return bool) plus a hint of
/// which branch produced them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScanoutPosition {
    /// Vertical position in scanlines. Negative during vblank (see
    /// `in_vblank_region`); the DRM core uses the sign to distinguish
    /// active-scanout from vblank.
    pub vpos: i32,
    /// Horizontal position in pixels. Always 0 on progressive modes
    /// (upstream vc4_crtc.c:153); `crtc_htotal / 2` on an odd interlaced
    /// field (:169-170), in either branch.
    pub hpos: i32,
    /// Upstream return value: `true` when the reading was accurate enough
    /// that the DRM core can use the taken timestamps as-is (`fifo_lines > 0`
    /// gate at vc4_crtc.c:177). `false` on channel disabled / cob unpopulated
    /// / hdisplay=0: the caller falls back to a coarser estimate.
    pub accurate: bool,
    /// `true` when the position was not derived from the HVS line: inside the vblank IRQ (vpos is
    /// `-vblank_lines`), or while the HVS refills its fifo after the PV's VSTART restart (vpos is
    /// 0). For statistics; the DRM core does not take it.
    pub in_vblank_region: bool,
    /// `true` when the interlace arm added `crtc_htotal / 2` to `hpos`
    /// (OFIELD clear, Linux 7.4 vc4_crtc.c:169-170). Informational, like
    /// `in_vblank_region`: the kernel module counts it.
    pub odd_field: bool,
}

/// Reads `SCALER6_DISPX_COB(channel)` and decodes into a `CobAllocation`.
/// Mirrors `vc4_crtc_get_cob_allocation` (vc4_crtc.c:83-105), VC6 branch.
///
/// Firmware quirk (vc4_crtc.c:89-92): the low 2 bits of TOP/BASE are
/// filled by the Raspberry Pi firmware and presumably ignored by the HVS, so they are masked
/// `& !0x3` before the subtraction.
///
/// Returns `None` when `channel >= HVS_NUM_CHANNELS`.
pub fn read_cob_allocation<H: MmioBankRead>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
) -> Option<CobAllocation> {
    if channel >= HVS_NUM_CHANNELS {
        return None;
    }
    let dispbase = bank.read32(scaler6_dispx_cob(stepping, channel));
    let top = ((dispbase & cob::TOP_MASK) >> cob::TOP_SHIFT) & !0x3;
    let base = ((dispbase & cob::BASE_MASK) >> cob::BASE_SHIFT) & !0x3;
    // Saturating sub matches "top < base" being a malformed / uninitialised
    // register — treat as zero allocation so the caller's fifo_lines=0 path
    // returns `accurate=false`.
    let cob_size_px = top.saturating_sub(base).saturating_add(4);
    Some(CobAllocation { cob_size_px })
}

/// Reads the HVS scanline register and translates the composed HVS position
/// to the PV scanout position, exactly per `vc4_crtc_get_scanout_position`
/// (vc4_crtc.c:107-251), GEN_6 branch.
///
/// * `channel` — HVS channel driving this CRTC (matches
///   `vc4_crtc_state->assigned_channel`; the caller maps pipe to channel).
/// * `timings` — snapshot of `mode->crtc_hdisplay` + `vtotal` + `vdisplay`
///   + `crtc_htotal` + the INTERLACE flag.
/// * `in_vblank_irq` — set when the caller is inside the vblank IRQ: vpos is
///   then always `-vblank_lines`, wherever the HVS reports to be (Linux 7.4
///   vc4_crtc.c:185, :214-224).
///
/// Returns `None` when `channel >= HVS_NUM_CHANNELS` — caller returns 0 /
/// false to the DRM core.
///
/// ## Translation math (why `fifo_lines`)
///
/// The HVS composes pixels ahead of the PV, which is what actually scans
/// them out. The lead equals the fifo depth in scanlines
/// (`fifo_lines = cob_size_px / crtc_hdisplay`). While in active scanout,
/// PV vpos = HVS vpos - fifo_lines - 1 (Linux 7.4 vc4_crtc.c:198). In vblank
/// the HVS position says nothing about the PV: inside the vblank IRQ upstream
/// returns `-vblank_lines`, to be read with the IRQ-entry timestamp (:214-229),
/// and 0 outside it (:240-247). When `fifo_lines == 0` the reading is
/// meaningless: return `accurate=false` (:177-178).
pub fn read_scanout_position<H: MmioBankRead>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    timings: ScanoutModeTimings,
    in_vblank_irq: bool,
) -> Option<ScanoutPosition> {
    if channel >= HVS_NUM_CHANNELS {
        return None;
    }

    // vc4_crtc.c:135-138: the status read is the timestamped MMIO op the
    // caller brackets with ktime_get on both sides.
    let status = scaler6_dispx_status(stepping, channel);
    let val = bank.read32(status);
    // vc4_crtc.c:149 — YLINE field extraction. 13-bit unsigned; safely
    // fits in i32 (max 8191 < 2^31).
    let mut yline = ((val & dispx_status::YLINE_MASK) >> dispx_status::YLINE_SHIFT) as i32;
    // vc4_crtc.c:153.
    let mut hpos = 0i32;
    let mut odd_field = false;

    if timings.interlace {
        // vc4_crtc.c:158 — `*vpos /= 2` (YLINE counts frame lines).
        yline /= 2;
        // Linux 7.4 vc4_crtc.c:161-170 — "Use hpos to correct for field offset
        // in interlaced mode", when OFIELD is clear: in the vblank IRQ the HVS
        // still reports the field that just ended, while the timestamp is the
        // start of the next one.
        // `crtc_htotal` is a u16, so the half fits an i32.
        if val & dispx_status::OFIELD == 0 {
            hpos += (timings.crtc_htotal / 2) as i32;
            odd_field = true;
        }
    }

    // vc4_crtc.c:173-175 — cob_size to fifo_lines. hdisplay=0
    // would panic on div; `checked_div` returns None which we fold to 0
    // (inaccurate).
    let cob = read_cob_allocation(bank, stepping, channel)?;
    let fifo_lines: i32 = cob
        .cob_size_px
        .checked_div(timings.crtc_hdisplay)
        .unwrap_or(0) as i32;
    let accurate = fifo_lines > 0;

    // Linux 7.4 vc4_crtc.c:180-185: the HVS parks at fifo_lines + 1 a few
    // microseconds after the start of vblank, so past that line a late vblank
    // IRQ looks like active scanout; only the caller can tell them apart.
    if !in_vblank_irq && yline > fifo_lines {
        // Linux 7.4 vc4_crtc.c:186-201 — active scanout: HVS is ahead of PV
        // by exactly the fifo depth + 1 latency line.
        return Some(ScanoutPosition {
            vpos: yline - fifo_lines - 1,
            hpos,
            accurate,
            in_vblank_region: false,
            odd_field,
        });
    }

    // Linux 7.4 vc4_crtc.c:203-247 — inside the vblank IRQ, or the HVS in the
    // refill-from-VSTART window.
    // vblank_lines = vtotal - vdisplay. Saturating sub guards against a
    // malformed timings snapshot where vtotal < vdisplay (spec-illegal,
    // treat as zero vblank).
    let vblank_lines = timings.vtotal.saturating_sub(timings.vdisplay) as i32;
    let vpos = if in_vblank_irq {
        // Linux 7.4 vc4_crtc.c:214-229 — the assumed vblank entry. Upstream
        // also swaps stime/etime for the vblank-irq entry timestamp; that
        // happens on the C side.
        -vblank_lines
    } else {
        // Linux 7.4 vc4_crtc.c:240-247 — unknown; return 0 so DRM falls back
        // to the etime timestamp uncorrected.
        0
    };
    Some(ScanoutPosition {
        vpos,
        hpos,
        accurate,
        in_vblank_region: true,
        odd_field,
    })
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use crate::pigra_regs::hvs::cob;
    use crate::probe::Stepping;
    use pigra_test_bank::ReadOnlyBank;

    use super::*;

    fn make_bank(pairs: &[(usize, u32)]) -> ReadOnlyBank {
        let mut m = HashMap::new();
        for &(off, v) in pairs {
            m.insert(off, v);
        }
        ReadOnlyBank::new(m)
    }

    // Build a DISPX_COB register value from top/base pixel offsets.
    fn cob_reg(top: u32, base: u32) -> u32 {
        cob::pack(top, base)
    }

    // Active scanout: yline > fifo_lines, expect vpos = yline - fifo - 1.
    #[test]
    fn scanout_active_translation_1080p60_d0() {
        // 1920x1080@60 progressive: htotal 2200, vtotal 1125.
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        // Channel 0 of the D0 COB partition of `configure_pi5_3_channel`:
        // ch0 base = 19216, top = 34560, size = 34560-19216+4 = 15348 px.
        // fifo_lines = 15348 / 1920 = 7.
        let cob_ch0 = cob_reg(34560, 19216);
        // HVS is at scanline 500 (well into the active region).
        let status = 500u32; // yline field, bits [12:0].
        let bank = make_bank(&[
            (scaler6_dispx_cob_d0(0), cob_ch0),
            (scaler6_dispx_status_d0(0), status),
        ]);
        let sp = read_scanout_position(&bank, Stepping::D0, 0, timings, false).unwrap();
        assert_eq!(sp.vpos, 500 - 7 - 1);
        assert_eq!(sp.hpos, 0);
        assert!(sp.accurate);
        assert!(!sp.in_vblank_region);
    }

    // In the vblank irq: yline <= fifo_lines and in_vblank_irq=true give vpos == -vblank_lines.
    #[test]
    fn scanout_in_vblank_irq_returns_neg_vblank_lines() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        // vblank_lines = 1125 - 1080 = 45.
        // ch0 D0 same as above, so fifo_lines = 7.
        let cob_ch0 = cob_reg(34560, 19216);
        // yline = 3 (below fifo, HVS still refilling).
        let bank = make_bank(&[
            (scaler6_dispx_cob_d0(0), cob_ch0),
            (scaler6_dispx_status_d0(0), 3),
        ]);
        let sp = read_scanout_position(&bank, Stepping::D0, 0, timings, true).unwrap();
        assert_eq!(sp.vpos, -45);
        assert!(sp.accurate);
        assert!(sp.in_vblank_region);
    }

    // Not in the vblank irq: yline <= fifo_lines and in_vblank_irq=false give vpos = 0.
    #[test]
    fn scanout_in_vblank_no_irq_returns_zero_vpos() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        let cob_ch0 = cob_reg(34560, 19216);
        let bank = make_bank(&[
            (scaler6_dispx_cob_d0(0), cob_ch0),
            (scaler6_dispx_status_d0(0), 3),
        ]);
        let sp = read_scanout_position(&bank, Stepping::D0, 0, timings, false).unwrap();
        assert_eq!(sp.vpos, 0);
        assert!(sp.accurate);
        assert!(sp.in_vblank_region);
    }

    // fifo_lines == 0 (cob empty / hdisplay > cob_size): accurate=false.
    #[test]
    fn scanout_zero_fifo_lines_is_inaccurate() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        // COB unpopulated (top == base): cob_size_px = 4, so fifo_lines = 0.
        let cob_ch0 = cob_reg(0, 0);
        let bank = make_bank(&[
            (scaler6_dispx_cob_d0(0), cob_ch0),
            (scaler6_dispx_status_d0(0), 100),
        ]);
        let sp = read_scanout_position(&bank, Stepping::D0, 0, timings, false).unwrap();
        assert!(!sp.accurate);
    }

    // hdisplay=0: fifo_lines=0, inaccurate.
    #[test]
    fn scanout_hdisplay_zero_is_inaccurate() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 0,
            vdisplay: 0,
            vtotal: 0,
            crtc_htotal: 0,
            interlace: false,
        };
        let cob_ch0 = cob_reg(34560, 19216);
        let bank = make_bank(&[
            (scaler6_dispx_cob_d0(0), cob_ch0),
            (scaler6_dispx_status_d0(0), 500),
        ]);
        let sp = read_scanout_position(&bank, Stepping::D0, 0, timings, false).unwrap();
        assert!(!sp.accurate);
    }

    // Out-of-range channel: None.
    #[test]
    fn scanout_channel_out_of_range_returns_none() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        let bank = make_bank(&[]);
        assert!(
            read_scanout_position(&bank, Stepping::D0, HVS_NUM_CHANNELS, timings, false).is_none()
        );
        assert!(read_cob_allocation(&bank, Stepping::D0, HVS_NUM_CHANNELS).is_none());
    }

    // C0 stepping wires to different offsets; verify same math.
    #[test]
    fn scanout_active_translation_c0_stepping() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        let cob_ch0 = cob_reg(34560, 19216);
        let bank = make_bank(&[
            (scaler6_dispx_cob_c0(0), cob_ch0),
            (scaler6_dispx_status_c0(0), 500),
        ]);
        let sp = read_scanout_position(&bank, Stepping::C0, 0, timings, false).unwrap();
        assert_eq!(sp.vpos, 500 - 7 - 1);
    }

    // The low 2 bits of top/base, which the firmware fills, are masked before cob_size is computed.
    #[test]
    fn cob_allocation_masks_low_2_bits_of_top_and_base() {
        // top raw 34563 (low bits 11), masked: 34560.
        // base raw 19219 (low bits 11), masked: 19216.
        // Expected: 34560 - 19216 + 4 = 15348.
        let cob_reg = cob_reg(34563, 19219);
        let bank = make_bank(&[(scaler6_dispx_cob_d0(0), cob_reg)]);
        let a = read_cob_allocation(&bank, Stepping::D0, 0).unwrap();
        assert_eq!(a.cob_size_px, 15348);
    }

    // Computed by hand from 1920x1080@60, channel 1 (base=3856, top=19200), yline=800.
    //    cob_size = 19200 - 3856 + 4 = 15348, fifo_lines = 15348/1920 = 7.
    //    yline=800 > 7 is the active branch: vpos = 800 - 7 - 1 = 792.
    #[test]
    fn scanout_golden_vector_ch1_1080p60_hand_computed() {
        let timings = ScanoutModeTimings {
            crtc_hdisplay: 1920,
            vdisplay: 1080,
            vtotal: 1125,
            crtc_htotal: 2200,
            interlace: false,
        };
        let cob_ch1 = cob_reg(19200, 3856);
        let bank = make_bank(&[
            (scaler6_dispx_cob_d0(1), cob_ch1),
            (scaler6_dispx_status_d0(1), 800),
        ]);
        let sp = read_scanout_position(&bank, Stepping::D0, 1, timings, false).unwrap();
        assert_eq!(sp.vpos, 792);
        assert!(sp.accurate);
    }

    // top < base (malformed register): cob_size=4.
    #[test]
    fn cob_allocation_top_less_than_base_saturates() {
        // top=0, base=100: saturating_sub gives 0, +4 = 4.
        let cob_reg = cob_reg(0, 100);
        let bank = make_bank(&[(scaler6_dispx_cob_d0(0), cob_reg)]);
        let a = read_cob_allocation(&bank, Stepping::D0, 0).unwrap();
        assert_eq!(a.cob_size_px, 4);
    }

    // ── The interlace arm (vc4_crtc.c:155-171), the hpos phase included ──────

    /// 1080i60 as `pigra_crtc_get_scanout_position` passes it: crtc_hdisplay
    /// 1920, the plain vdisplay/vtotal 1080/1125 (vblank_lines 45, :212),
    /// crtc_htotal 2200.
    const T_1080I: ScanoutModeTimings = ScanoutModeTimings {
        crtc_hdisplay: 1920,
        vdisplay: 1080,
        vtotal: 1125,
        crtc_htotal: 2200,
        interlace: true,
    };

    /// `SCALER6_DISPX_STATUS` with `FRCNT` (21:16) and `YLINE` (12:0).
    fn status(frcnt: u32, yline: u32) -> u32 {
        (frcnt << dispx_status::FRCNT_SHIFT) | yline
    }

    /// Channel 0, D0, the same COB: fifo_lines = 15348 / 1920 = 7.
    fn bank_1080i(status_word: u32) -> ReadOnlyBank {
        make_bank(&[
            (scaler6_dispx_cob_d0(0), cob_reg(34560, 19216)),
            (scaler6_dispx_status_d0(0), status_word),
        ])
    }

    #[test]
    fn scanout_interlace_halves_yline() {
        // :158 `*vpos /= 2`, then :198: 1000 / 2 - 7 - 1 = 492.
        let sp = read_scanout_position(
            &bank_1080i(status_of(0, true, 1000)),
            Stepping::D0,
            0,
            T_1080I,
            false,
        )
        .unwrap();
        assert_eq!((sp.vpos, sp.hpos, sp.odd_field), (492, 0, false));
        assert!(sp.accurate);
    }

    #[test]
    fn scanout_interlace_odd_field_adds_half_line() {
        // OFIELD clear (:169-170): hpos += crtc_htotal / 2 = 1100.
        let sp = read_scanout_position(
            &bank_1080i(status_of(0, false, 1000)),
            Stepping::D0,
            0,
            T_1080I,
            false,
        )
        .unwrap();
        assert_eq!((sp.vpos, sp.hpos, sp.odd_field), (492, 1100, true));
    }

    #[test]
    fn scanout_interlace_even_field_no_hpos() {
        let sp = read_scanout_position(
            &bank_1080i(status_of(1, true, 1000)),
            Stepping::D0,
            0,
            T_1080I,
            false,
        )
        .unwrap();
        assert_eq!((sp.vpos, sp.hpos, sp.odd_field), (492, 0, false));
    }

    fn status_of(frcnt: u32, ofield: bool, yline: u32) -> u32 {
        status(frcnt, yline) | if ofield { dispx_status::OFIELD } else { 0 }
    }

    /// The field comes from OFIELD (clear = next field odd, vc4_crtc.c:161),
    /// not from FRCNT parity: the channel reset does not clear FRCNT, so its
    /// parity carries no field information.
    #[test]
    fn scanout_interlace_field_is_ofield_not_frcnt() {
        for (frcnt, ofield, hpos) in [
            (1, true, 0),
            (2, false, 1100),
            (3, false, 1100),
            (4, true, 0),
        ] {
            let sp = read_scanout_position(
                &bank_1080i(status_of(frcnt, ofield, 1000)),
                Stepping::D0,
                0,
                T_1080I,
                false,
            )
            .unwrap();
            assert_eq!(
                (sp.hpos, sp.odd_field),
                (hpos, !ofield),
                "frcnt={frcnt} ofield={ofield}"
            );
        }
    }

    #[test]
    fn scanout_interlace_vblank_irq_keeps_hpos() {
        // The correction runs before the fifo_lines branch (:155-171, :185),
        // so the vblank-IRQ arm (vpos = -vblank_lines, :224) keeps hpos.
        let sp = read_scanout_position(
            &bank_1080i(status_of(0, false, 4)),
            Stepping::D0,
            0,
            T_1080I,
            true,
        )
        .unwrap();
        assert_eq!((sp.vpos, sp.hpos, sp.odd_field), (-45, 1100, true));
        assert!(sp.in_vblank_region);
    }

    /// A late vblank IRQ: the HVS already parked at `fifo_lines + 1` (or past
    /// it) for the next frame. Inside the IRQ that is still the start of
    /// vblank, never active scanout (vc4_crtc.c:185).
    #[test]
    fn scanout_late_vblank_irq_is_still_vblank() {
        let progressive = ScanoutModeTimings {
            interlace: false,
            ..T_1080I
        };
        for yline in [8, 9, 500] {
            let bank = bank_1080i(status(0, yline));
            let sp = read_scanout_position(&bank, Stepping::D0, 0, progressive, true).unwrap();
            assert_eq!(sp.vpos, -45, "yline={yline}");
            assert!(sp.in_vblank_region, "yline={yline}");
        }
    }

    /// Position, field offset and return value against the C over every YLINE
    /// near the fifo depth, both fields, both callers and three modes.
    #[test]
    fn scanout_position_matches_cref_over_domain() {
        use pigra_cref::{CrefScanoutMode, pigra_cref_scanout_position};

        const DRM_MODE_FLAG_INTERLACE: u32 = 1 << 4;
        let mut cases = 0u32;
        for (hdisplay, vdisplay, vtotal, htotal) in [
            (1920, 1080, 1125, 2200),
            (3840, 2160, 2250, 4400),
            (720, 480, 525, 858),
        ] {
            for (top, base) in [(34560, 19216), (34563, 19219), (0, 0)] {
                for interlace in [false, true] {
                    for frcnt in [0, 1] {
                        for ofield in [false, true] {
                            for irq in [false, true] {
                                for yline in (0..64).chain([500, 1079, 2159, 8191]) {
                                    let val = status_of(frcnt, ofield, yline);
                                    let bank = make_bank(&[
                                        (scaler6_dispx_cob_d0(0), cob_reg(top, base)),
                                        (scaler6_dispx_status_d0(0), val),
                                    ]);
                                    let t = ScanoutModeTimings {
                                        crtc_hdisplay: hdisplay,
                                        vdisplay,
                                        vtotal,
                                        crtc_htotal: htotal,
                                        interlace,
                                    };
                                    let mode = CrefScanoutMode {
                                        crtc_hdisplay: hdisplay as i32,
                                        vdisplay: vdisplay as i32,
                                        vtotal: vtotal as i32,
                                        crtc_htotal: htotal as i32,
                                        flags: if interlace {
                                            DRM_MODE_FLAG_INTERLACE
                                        } else {
                                            0
                                        },
                                    };
                                    let (mut vpos, mut hpos) = (0, 0);
                                    let ret = unsafe {
                                        pigra_cref_scanout_position(
                                            val,
                                            cob_reg(top, base),
                                            &mode,
                                            irq,
                                            &mut vpos,
                                            &mut hpos,
                                        )
                                    };
                                    let sp = read_scanout_position(&bank, Stepping::D0, 0, t, irq)
                                        .unwrap();
                                    assert_eq!(
                                        (sp.vpos, sp.hpos, sp.accurate),
                                        (vpos, hpos, ret),
                                        "{t:?} val={val:#x} irq={irq}"
                                    );
                                    cases += 1;
                                }
                            }
                        }
                    }
                }
            }
        }
        assert_eq!(cases, 3 * 3 * 2 * 2 * 2 * 2 * 68);
    }

    #[test]
    fn scanout_progressive_unchanged() {
        // Without INTERLACE neither the halving nor the field apply (:153-155).
        let t = ScanoutModeTimings {
            interlace: false,
            ..T_1080I
        };
        let sp = read_scanout_position(
            &bank_1080i(status_of(1, true, 1000)),
            Stepping::D0,
            0,
            t,
            false,
        )
        .unwrap();
        assert_eq!((sp.vpos, sp.hpos, sp.odd_field), (992, 0, false));
    }
}
