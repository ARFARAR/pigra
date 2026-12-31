// SPDX-License-Identifier: GPL-2.0-only
//! HVS6 channel-level operations: init, stop, status, dlist-pointer install.
//!
//! Mirrors the VC6 arms of:
//! - `vc6_hvs_init_channel`         (vc4_hvs.c:1505-1546)
//! - `__vc6_hvs_stop_channel`       (vc4_hvs.c:1579-1605)
//! - `vc4_hvs_check_channel_active` (vc4_hvs.c:1222-1239)
//! - `vc4_hvs_get_fifo_frame_count` (vc4_hvs.c:1288-1345)
//! - `vc4_hvs_install_dlist`        (vc4_hvs.c:1692-1716)
//! - `vc4_hvs_get_fifo_from_output` (vc4_hvs.c:1347-1431), VC6 arms only.
//!
//! All functions take `stepping: Stepping` to select the C0 or D0 register addresses, as the C
//! driver does at run time.

use crate::pigra_asm::{MmioBank, MmioBankRead};
use crate::pigra_regs::hvs::{
    HVS_NUM_CHANNELS, dispx_ctrl0, dispx_ctrl1, dispx_dl, dispx_lptrs, dispx_status, pack_lptrs,
    scaler6_dispx_ctrl0_c0, scaler6_dispx_ctrl0_d0, scaler6_dispx_ctrl1_c0, scaler6_dispx_ctrl1_d0,
    scaler6_dispx_dl_c0, scaler6_dispx_dl_d0, scaler6_dispx_lptrs_c0, scaler6_dispx_lptrs_d0,
    scaler6_dispx_status_c0, scaler6_dispx_status_d0,
};

use super::error::ChannelError;
use super::flush::{Argb64Color, write_background_fill};
use super::probe::Stepping;

// -----------------------------------------------------------------------
// Register address helpers (dispatch by stepping)
// -----------------------------------------------------------------------

#[inline]
fn ctrl0(stepping: Stepping, ch: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_ctrl0_c0(ch),
        Stepping::D0 => scaler6_dispx_ctrl0_d0(ch),
    }
}

#[inline]
pub(super) fn ctrl1(stepping: Stepping, ch: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_ctrl1_c0(ch),
        Stepping::D0 => scaler6_dispx_ctrl1_d0(ch),
    }
}

#[inline]
pub fn status_reg(stepping: Stepping, ch: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_status_c0(ch),
        Stepping::D0 => scaler6_dispx_status_d0(ch),
    }
}

#[inline]
fn lptrs(stepping: Stepping, ch: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_lptrs_c0(ch),
        Stepping::D0 => scaler6_dispx_lptrs_d0(ch),
    }
}

#[inline]
fn dl_reg(stepping: Stepping, ch: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_dl_c0(ch),
        Stepping::D0 => scaler6_dispx_dl_d0(ch),
    }
}

// -----------------------------------------------------------------------
// Public types
// -----------------------------------------------------------------------

/// Decoded channel operating mode from `SCALER6_DISPX_STATUS.MODE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelMode {
    /// MODE = 0. Channel is disabled.
    Disabled,
    /// MODE = 1. Channel is initialising.
    Init,
    /// MODE = 2. Channel is actively scanning.
    Run,
    /// MODE = 3. Channel is at end of frame.
    Eof,
}

/// Decoded contents of one `SCALER6_DISPX_STATUS` register read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelStatus {
    /// Operating mode decoded from bits 14:13.
    pub mode: ChannelMode,
    /// Frame count from bits 21:16.
    pub frame_count: u8,
    /// FIFO empty flag (bit 22).
    pub empty: bool,
    /// Interlace odd-field flag (bit 15).
    pub ofield: bool,
    /// Current scanline from bits 12:0.
    pub yline: u16,
}

/// Parameters for `init_channel`.
#[derive(Debug, Clone, Copy)]
pub struct ChannelInitParams {
    /// Active horizontal pixels. Written as `hdisplay - 1` into FWIDTH.
    pub hdisplay: u16,
    /// Active vertical lines. Written as `vdisplay - 1` into LINES.
    pub vdisplay: u16,
    /// When true, sets CTRL1.INTLACE.
    pub interlace: bool,
    /// When true, sets CTRL0.ONESHOT (single-shot mode).
    pub oneshot: bool,
}

// -----------------------------------------------------------------------
// Channel validation
// -----------------------------------------------------------------------

#[inline]
pub(super) fn validate_channel(ch: usize) -> Result<(), ChannelError> {
    if ch < HVS_NUM_CHANNELS {
        Ok(())
    } else {
        Err(ChannelError::InvalidChannel { ch })
    }
}

// -----------------------------------------------------------------------
// Public functions
// -----------------------------------------------------------------------

/// Initialise a display channel.
///
/// Mirrors `vc6_hvs_init_channel` (vc4_hvs.c:1505-1546):
/// 1. Write `RESET` to CTRL0 (puts channel into reset state).
/// 2. Read-modify-write CTRL1: clear INTLACE, set it iff `params.interlace`.
/// 3. Write `ENB | FWIDTH | LINES | ONESHOT` to CTRL0.
///
/// Returns `Err(InvalidChannel)` for `channel >= 3`.
pub fn init_channel<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    params: ChannelInitParams,
) -> Result<(), ChannelError> {
    validate_channel(channel)?;

    let c0 = ctrl0(stepping, channel);
    let c1 = ctrl1(stepping, channel);

    // Step 1: assert reset (vc4_hvs.c:1525).
    bank.write32(c0, dispx_ctrl0::RESET);

    // Step 2: read-modify-write CTRL1 for interlace (vc4_hvs.c:1527–1530).
    let mut ctrl1_val = bank.read32(c1);
    ctrl1_val &= !dispx_ctrl1::INTLACE;
    if params.interlace {
        ctrl1_val |= dispx_ctrl1::INTLACE;
    }
    bank.write32(c1, ctrl1_val);

    // Step 3: enable with display geometry (vc4_hvs.c:1532–1538).
    // `hdisplay` and `vdisplay` are those of `drm_mode_get_hv_timing` (vc4_hvs.c:1523;
    // drm_modes.c:1320-1330). They differ from the fields of the mode only for
    // `DRM_MODE_FLAG_3D_FRAME_PACKING`, where the height is doubled (drm_modes.c:1391-1401:
    // vdisplay += vtotal). For an interlaced mode they are the full frame, not one field. The
    // caller (`pigra_pipe_enable`, kernel/drm/modeset_shim.c) passes the values of that function.
    let fwidth = u32::from(params.hdisplay).saturating_sub(1);
    let lines = u32::from(params.vdisplay).saturating_sub(1);
    let ctrl0_val = dispx_ctrl0::pack(fwidth, lines, params.oneshot);
    bank.write32(c0, ctrl0_val);

    Ok(())
}

pub struct OneshotCaptureParams {
    /// Display width in pixels (programmed as W-1 into FWIDTH).
    pub hdisplay: u16,
    /// Display height in pixels (programmed as H-1 into LINES).
    pub vdisplay: u16,
    /// Word offset of the dlist head in the HVS dlist RAM (installed into
    /// LPTRS). The caller must have already written the END terminator at this
    /// offset (a runtime-offset dlist-RAM write; see the fn doc).
    pub dlist_head_dwords: u32,
    /// Optional solid background colour. `Some(color)` writes the background
    /// register and sets `CTRL1.BGENB`, used for background-only capture (no
    /// plane dlist). `None` skips both writes: the caller has pre-written a
    /// plane dlist that covers the whole frame, so no background fill is
    /// needed and `BGENB` must stay clear to avoid double-composing.
    pub bgnd: Option<Argb64Color>,
}

/// Arm one HVS display channel for a single one-shot writeback capture.
/// Mirrors the HVS half of the one-shot writeback sequence: `vc6_hvs_init_channel`
/// (vc4_hvs.c:1505-1546), the background fill of atomic_flush (vc4_hvs.c:1874-1883) and
/// `vc4_hvs_install_dlist` (vc4_hvs.c:1707-1710), in the order the hardware needs. This does not
/// start the frame: the caller writes MOP `TXP_GO` afterwards (see `super::writeback::arm`) and
/// waits for `TXP_DST_CTRL.BUSY` to clear.
///
/// `params.bgnd` selects the composition source:
/// - `Some(color)`: solid-fill capture: programs the background register
///   and sets `CTRL1.BGENB` so the channel composes the fill on the single
///   frame the transposer captures (background-only, no plane dlist).
/// - `None`: the caller has already written a plane dlist that covers the
///   whole frame into HVS DLIST RAM at `dlist_head_dwords`, so no background
///   fill is programmed and `BGENB` stays clear (avoids double-compose).
///
/// The upstream driver normally defers `BGENB` to the EOF IRQ handler
/// (vc4_hvs.c:2090-2097). A one-shot capture has only one frame, so it is set before that frame: the
/// fill would otherwise be missing from the capture.
///
/// Returns `Err(InvalidChannel)` for `channel >= HVS_NUM_CHANNELS`.
pub fn arm_oneshot_capture_channel<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    params: OneshotCaptureParams,
) -> Result<(), ChannelError> {
    validate_channel(channel)?;

    let c0 = ctrl0(stepping, channel);
    let c1 = ctrl1(stepping, channel);

    // The caller must already have written the END terminator at `params.dlist_head_dwords` into
    // the HVS dlist RAM. That is a write at a run-time offset (`SCALER5_DLIST_START + head*4`), and
    // the `write32` of the kernel's `IoMem` adapter accepts only offsets known at compile time. A
    // background-only capture needs no plane dlist, only the END word (vc4_hvs.c:1864,
    // vc4_hvs.c:1679).

    // Step 1: program the background-fill register(s) if a colour was passed.
    // `None` means the caller has installed a plane dlist that covers the
    // whole frame: no background fill is needed, and enabling BGENB would
    // double-compose (vc4_hvs.c:1874-1883).
    if let Some(color) = params.bgnd {
        write_background_fill(bank, channel, color, stepping);
    }

    // Step 2: assert reset (vc4_hvs.c:1525).
    bank.write32(c0, dispx_ctrl0::RESET);

    // Step 3: CTRL1 = (read & !INTLACE) | (BGENB if bgnd is Some): always
    // clear interlace; set BGENB only with a background
    // fill (vc4_hvs.c:1527-1530 + BGENB from :2091-2093).
    let mut v = bank.read32(c1);
    v &= !dispx_ctrl1::INTLACE;
    if params.bgnd.is_some() {
        v |= dispx_ctrl1::BGENB;
    }
    bank.write32(c1, v);

    // Step 4: install the dlist head pointer into LPTRS (vc4_hvs.c:1707-1710).
    install_dlist_pointer(bank, stepping, channel, params.dlist_head_dwords)?;

    // Step 5: arm one-shot: enable + geometry + ONESHOT. The MOP TXP_GO kick
    // (not written here) starts the single frame (vc4_hvs.c:1532-1538).
    let fwidth = u32::from(params.hdisplay).saturating_sub(1);
    let lines = u32::from(params.vdisplay).saturating_sub(1);
    bank.write32(c0, dispx_ctrl0::pack(fwidth, lines, true));

    Ok(())
}

/// Stop a display channel.
///
/// Mirrors `__vc6_hvs_stop_channel` (vc4_hvs.c:1579–1605). If ENB is not
/// set the function is a no-op (channel was already stopped). Otherwise:
/// 1. Set RESET bit (read-modify-write).
/// 2. Clear ENB bit (read-modify-write).
/// 3. Poll STATUS.MODE until `DISABLED`, up to `max_iters` iterations.
///    Returns `Err(TimeoutWaitingForReset)` if the timeout is reached.
///
/// The C code only warns when the mode is not DISABLED after the stop; this waits for it, a bounded
/// number of times.
pub fn stop_channel<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    max_iters: u32,
) -> Result<(), ChannelError> {
    validate_channel(channel)?;

    let c0 = ctrl0(stepping, channel);
    let sr = status_reg(stepping, channel);

    // If not enabled, nothing to do (vc4_hvs.c:1590–1591).
    if bank.read32(c0) & dispx_ctrl0::ENB == 0 {
        return Ok(());
    }

    // Set RESET bit (vc4_hvs.c:1593–1594).
    let v = bank.read32(c0) | dispx_ctrl0::RESET;
    bank.write32(c0, v);

    // Clear ENB bit (vc4_hvs.c:1596–1597).
    let v = bank.read32(c0) & !dispx_ctrl0::ENB;
    bank.write32(c0, v);

    // Poll until DISABLED (bounded).
    for _ in 0..max_iters {
        let raw = bank.read32(sr);
        let mode_raw = (raw & dispx_status::MODE_MASK) >> dispx_status::MODE_SHIFT;
        if mode_raw == dispx_status::MODE_DISABLED {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(ChannelError::TimeoutWaitingForReset { iters: max_iters })
}

/// Read and decode `SCALER6_DISPX_STATUS` for one channel.
///
/// Returns `Err(InvalidChannel)` if `channel >= 3`. Returns
/// `Err(ModeUnexpected)` if STATUS.MODE decodes to a value outside 0–3.
pub fn read_channel_status<H: MmioBankRead>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
) -> Result<ChannelStatus, ChannelError> {
    validate_channel(channel)?;

    let raw = bank.read32(status_reg(stepping, channel));

    let mode_raw = (raw & dispx_status::MODE_MASK) >> dispx_status::MODE_SHIFT;
    let mode = match mode_raw {
        dispx_status::MODE_DISABLED => ChannelMode::Disabled,
        dispx_status::MODE_INIT => ChannelMode::Init,
        dispx_status::MODE_RUN => ChannelMode::Run,
        dispx_status::MODE_EOF => ChannelMode::Eof,
        // MODE is a 2-bit field (mask = 0x3 << 13), so values 0–3 are exhaustive and this arm is
        // unreachable.
        _ => return Err(ChannelError::ModeUnexpected { mode_raw }),
    };

    let frame_count = ((raw & dispx_status::FRCNT_MASK) >> dispx_status::FRCNT_SHIFT) as u8;
    let empty = raw & dispx_status::EMPTY != 0;
    let ofield = raw & dispx_status::OFIELD != 0;
    let yline = ((raw & dispx_status::YLINE_MASK) >> dispx_status::YLINE_SHIFT) as u16;

    Ok(ChannelStatus {
        mode,
        frame_count,
        empty,
        ofield,
        yline,
    })
}

/// Decoded fields of `SCALER6_DISPX_CTRL0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ctrl0Snapshot {
    /// Channel enable bit (`dispx_ctrl0::ENB`, bit 31).
    pub enb: bool,
    /// Channel reset bit (`dispx_ctrl0::RESET`, bit 30).
    pub reset: bool,
    /// Frame width − 1 in pixels (`dispx_ctrl0::FWIDTH_MASK`, bits [28:16]).
    pub fwidth: u16,
    /// One-shot mode (`dispx_ctrl0::ONESHOT`, bit 15).
    pub oneshot: bool,
    /// Frame height − 1 in lines (`dispx_ctrl0::LINES_MASK`, bits [12:0]).
    pub lines: u16,
}

/// Read `SCALER6_DISPX_CTRL0` for one channel and decode its fields. Read-only.
///
/// Returns `Err(InvalidChannel)` if `channel >= 3`.
pub fn read_channel_ctrl0<H: MmioBankRead>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
) -> Result<Ctrl0Snapshot, ChannelError> {
    validate_channel(channel)?;
    let raw = bank.read32(ctrl0(stepping, channel));
    Ok(Ctrl0Snapshot {
        enb: (raw & dispx_ctrl0::ENB) != 0,
        reset: (raw & dispx_ctrl0::RESET) != 0,
        fwidth: ((raw & dispx_ctrl0::FWIDTH_MASK) >> dispx_ctrl0::FWIDTH_SHIFT) as u16,
        oneshot: (raw & dispx_ctrl0::ONESHOT) != 0,
        lines: ((raw & dispx_ctrl0::LINES_MASK) >> dispx_ctrl0::LINES_SHIFT) as u16,
    })
}

/// Decoded fields of `SCALER6_DISPX_LPTRS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LptrsSnapshot {
    /// Head-pointer dword offset into HVS DLIST RAM (`dispx_lptrs::HEADE_MASK`, bits [11:0]).
    pub headp_dwords: u16,
}

/// Read `SCALER6_DISPX_LPTRS` for one channel and decode its fields. Read-only.
///
/// Returns `Err(InvalidChannel)` if `channel >= 3`.
pub fn read_channel_lptrs<H: MmioBankRead>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
) -> Result<LptrsSnapshot, ChannelError> {
    validate_channel(channel)?;
    let raw = bank.read32(lptrs(stepping, channel));
    Ok(LptrsSnapshot {
        headp_dwords: ((raw & dispx_lptrs::HEADE_MASK) >> dispx_lptrs::HEADE_SHIFT) as u16,
    })
}

/// Returns `true` if the channel is active (CTRL0.ENB is set).
///
/// Mirrors the VC6 arm of `vc4_hvs_check_channel_active` (vc4_hvs.c:1232-1233).
/// Returns `false` for invalid channel indices (safe read-only probe path).
pub fn channel_active<H: MmioBankRead>(bank: &H, stepping: Stepping, channel: usize) -> bool {
    if channel >= HVS_NUM_CHANNELS {
        return false;
    }
    bank.read32(ctrl0(stepping, channel)) & dispx_ctrl0::ENB != 0
}

/// Classification of one channel frame as seen from its EOF interrupt.
///
/// A frame whose HVS input starves for at least the drain time of the COB (46 µs at 3440x1440@60)
/// is not completed: the channel stays in `MODE_RUN` with `YLINE` frozen below `vdisplay` and never
/// enters `MODE_EOF`, while `FRCNT` still advances by one. On the screen this is a flash. At the
/// EOF interrupt a healthy frame reads `MODE_EOF`, `YLINE == vdisplay` (`CTRL0.LINES + 1`) and
/// `FRCNT == prev + 1`. A mode set or a channel enable or disable produces two harmless
/// discontinuities: a second EOF interrupt with the same FRCNT, and a healthy frame end whose FRCNT
/// does not follow the previous one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EofFrameClass {
    /// `MODE_EOF` at `YLINE == vdisplay`, frame counter advanced by one.
    Healthy,
    /// The handler ran after the next frame already started (`MODE_RUN`,
    /// `YLINE < LATE_IRQ_YLINE_MAX`): IRQ latency, not a hardware event.
    LateIrq,
    /// `FRCNT` did not advance by one, and the frame did not end healthy:
    /// a frame whose EOF interrupt never fired.
    FrcntSkip,
    /// Any other state with a consecutive FRCNT: composition did not
    /// complete (`MODE_RUN` with `YLINE` stuck mid-frame, or `INIT`/`DISABLED`).
    Short,
    /// Same FRCNT as the previous EOF interrupt: it fired twice for one
    /// frame (channel enable/disable, modeset). Benign.
    Duplicate,
    /// Healthy frame end but FRCNT not consecutive: the counter was reset or
    /// jumped across a modeset / channel re-enable. Benign.
    Resync,
}

/// Number of [`EofFrameClass`] variants, the size of the per-class counters.
pub const EOF_FRAME_CLASSES: usize = 6;

impl EofFrameClass {
    /// Stable index for counter arrays: Healthy 0, LateIrq 1, FrcntSkip 2,
    /// Short 3, Duplicate 4, Resync 5.
    pub const fn index(self) -> usize {
        match self {
            EofFrameClass::Healthy => 0,
            EofFrameClass::LateIrq => 1,
            EofFrameClass::FrcntSkip => 2,
            EofFrameClass::Short => 3,
            EofFrameClass::Duplicate => 4,
            EofFrameClass::Resync => 5,
        }
    }

    /// True for the two classes that mean a frame was lost on screen.
    pub const fn is_anomaly(self) -> bool {
        matches!(self, EofFrameClass::FrcntSkip | EofFrameClass::Short)
    }
}

/// Lines the next frame can progress before an EOF handler reads STATUS and still be attributed to
/// interrupt latency instead of a stuck frame. 16 lines are 166 µs at 3440x1440@60 (10.4 µs per
/// line). The aborted frames measured there stopped at line 43 or later, and `MODE_EOF` itself
/// lasts about 40 µs.
pub const LATE_IRQ_YLINE_MAX: u16 = 16;

/// Classify a frame from the STATUS word sampled in its EOF interrupt.
/// `lines` is `CTRL0.LINES` (vdisplay - 1); `prev_frcnt` is the FRCNT seen
/// by the previous EOF IRQ, `None` on the first one.
pub fn classify_eof_frame(
    status: &ChannelStatus,
    lines: u16,
    prev_frcnt: Option<u8>,
) -> EofFrameClass {
    let delta = prev_frcnt.map(|p| status.frame_count.wrapping_sub(p) & 0x3f);
    if delta == Some(0) {
        return EofFrameClass::Duplicate;
    }
    let healthy_end = status.mode == ChannelMode::Eof && status.yline == lines.wrapping_add(1);
    let late_read = status.mode == ChannelMode::Run && status.yline < LATE_IRQ_YLINE_MAX;
    match delta {
        // First IRQ, or the counter advanced by exactly one: judge the frame.
        None | Some(1) => {
            if healthy_end {
                EofFrameClass::Healthy
            } else if late_read {
                EofFrameClass::LateIrq
            } else {
                EofFrameClass::Short
            }
        }
        // Exactly one frame passed without an EOF interrupt. When this one is read late, at the top
        // of the next frame, it is the plane change of a starting client, which is harmless;
        // otherwise that frame is lost whatever this one looks like.
        Some(2) => {
            if late_read {
                EofFrameClass::Resync
            } else {
                EofFrameClass::FrcntSkip
            }
        }
        // A larger jump is a counter reset or a mode set; the state read across
        // it (healthy end, or RUN at the top of the next frame) is benign,
        // anything else is a stuck frame on top of the jump.
        Some(_) => {
            if healthy_end || late_read {
                EofFrameClass::Resync
            } else {
                EofFrameClass::Short
            }
        }
    }
}

/// RFC1982 serial-number compare over the 6-bit frame counter: `true` when
/// `a` has been reached by the time the counter reads `b`. Bit-for-bit
/// `vc4_hvs_frcnt_lte` (vc4_hvs.c:1215-1222).
#[inline]
pub fn frcnt_lte(a: u8, b: u8) -> bool {
    ((a << 2).wrapping_sub(b << 2) as i8) <= 0
}

/// Is a retired dlist allocation still being fetched by the hardware?
///
/// Mirror of the `continue` condition in `vc4_hvs_dlist_free_work`
/// (vc4_hvs.c:1279-1281, sampled at :1274-1277): an entry is kept only while
/// both its channel is active (`vc4_hvs_check_channel_active`, vc4_hvs.c:1222-1239) and the
/// channel's frame counter has not yet passed the entry's
/// `target_frame_count`. Everything else is freed immediately. In
/// particular a stamp on a disabled channel is void, because a disabled
/// channel's FRCNT is frozen and would never pass it.
///
/// `target_frame_count` is the stamp taken at retire time
/// (`vc4_hvs_mark_dlist_entry_stale`, vc4_hvs.c:1184-1185); `frcnt` is the
/// channel's live counter (`vc4_hvs_get_fifo_frame_count`, vc4_hvs.c:1288-1300).
#[inline]
pub fn dlist_entry_in_use(target_frame_count: u8, frcnt: u8, channel_active: bool) -> bool {
    channel_active && !frcnt_lte(target_frame_count, frcnt)
}

/// Width mask of the 6-bit FRCNT field, derived from its register layout
/// (`SCALER6_DISPX_STATUS_FRCNT_MASK`, vc4_regs.h:629); upstream writes the same
/// value `(1 << 6) - 1` at vc4_hvs.c:1184.
pub const FRCNT_FIELD_MASK: u8 = (dispx_status::FRCNT_MASK >> dispx_status::FRCNT_SHIFT) as u8;

/// The frame count at which a retired dlist stops being fetched: one past the
/// counter read at retire time, wrapped to 6 bits. Bit-for-bit
/// `alloc->target_frame_count = (frcnt + 1) & ((1 << 6) - 1)`
/// (`vc4_hvs_mark_dlist_entry_stale`, vc4_hvs.c:1183-1184).
#[inline]
#[must_use]
pub const fn retire_target_frame_count(frcnt_now: u8) -> u8 {
    frcnt_now.wrapping_add(1) & FRCNT_FIELD_MASK
}

/// Write the dlist head pointer into `SCALER6_DISPX_LPTRS`.
///
/// Mirrors the VC6 arm of `vc4_hvs_install_dlist` (vc4_hvs.c:1707–1710).
/// `dlist_offset_in_dwords` is the dlist MM node start address (in dwords).
/// The value is masked to 12 bits by `pack_lptrs`.
///
/// # Errors
///
/// `ChannelError::InvalidChannel` for `channel >= HVS_NUM_CHANNELS`, and no register is written.
/// Upstream trusts `vc4_state->assigned_channel` (vc4_hvs.c:1707-1709).
pub fn install_dlist_pointer<H: MmioBank>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    dlist_offset_in_dwords: u32,
) -> Result<(), ChannelError> {
    validate_channel(channel)?;
    bank.write32(lptrs(stepping, channel), pack_lptrs(dlist_offset_in_dwords));
    Ok(())
}

/// Map a CRTC output index to its HVS FIFO number.
///
/// Mirrors `vc4_hvs_get_fifo_from_output` (vc4_hvs.c:1347–1431) for the
/// `VC4_GEN_6_C` and `VC4_GEN_6_D` arms. Both C0 and D0 use the same
/// mapping (the switch has a shared `case VC4_GEN_6_C: case VC4_GEN_6_D:`
/// body at vc4_hvs.c:1409–1424):
///
/// | output | FIFO |
/// |--------|------|
/// | 0      | 0    |
/// | 1      | 1    |
/// | 2      | 2    |
/// | 3      | 1    |
/// | 4      | 1    |
/// | other  | None |
///
/// Returns `None` for unmapped outputs (C returns `-EPIPE`).
pub fn get_fifo_from_output(_stepping: Stepping, output: u8) -> Option<u8> {
    // vc4_hvs.c:1409–1424: same body for both VC4_GEN_6_C and VC4_GEN_6_D.
    match output {
        0 => Some(0),
        2 => Some(2),
        1 | 3 | 4 => Some(1),
        _ => None,
    }
}

/// Extract the `LACT` field (last active dlist offset in dwords) from a raw
/// `SCALER6_DISPX_DL` register value. Mirrors the
/// `VC4_GET_FIELD(..., SCALER6_DISPX_DL_LACT)` extraction at
/// `vc4_crtc.c:862-863`.
#[inline]
pub const fn extract_dl_lact(raw: u32) -> u32 {
    (raw & dispx_dl::LACT_MASK) >> dispx_dl::LACT_SHIFT
}

/// Read `SCALER6_DISPX_DL` for `channel` and return the extracted `LACT`
/// field, the dlist head offset (in dwords) the HVS most recently latched
/// from LPTRS at end-of-frame. Mirrors the VC6_C arm of
/// `vc4_crtc_handle_page_flip` (`vc4_crtc.c:861-863`).
///
/// Returns `None` when `channel >= HVS_NUM_CHANNELS`; the caller must then not deliver an event.
pub fn read_dl<H: MmioBankRead>(bank: &H, stepping: Stepping, channel: usize) -> Option<u32> {
    if channel >= HVS_NUM_CHANNELS {
        return None;
    }
    Some(extract_dl_lact(bank.read32(dl_reg(stepping, channel))))
}

pub fn should_deliver_flip_done<H: MmioBankRead>(
    bank: &H,
    stepping: Stepping,
    channel: usize,
    committed_dlist: u32,
    feeds_txp: bool,
) -> Option<bool> {
    // A bad channel index means that the caller lost track of which pipe queued the event, so this
    // returns `None` also for `feeds_txp`, which upstream lets pass (vc4_crtc.c:868).
    let lact = read_dl(bank, stepping, channel)?;
    if feeds_txp {
        return Some(true);
    }
    Some(lact == (committed_dlist & dispx_dl::LACT_MASK))
}

// -----------------------------------------------------------------------
// Tests
// -----------------------------------------------------------------------

#[cfg(test)]
mod tests {
    extern crate std;
    use std::cell::Cell;
    use std::collections::HashMap;
    use std::rc::Rc;

    use crate::pigra_regs::hvs::{
        dispx_ctrl0, dispx_ctrl1, dispx_status, pack_lptrs, scaler6_dispx_ctrl0_c0,
        scaler6_dispx_ctrl1_c0, scaler6_dispx_lptrs_c0, scaler6_dispx_lptrs_d0,
        scaler6_dispx_status_c0,
    };
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use super::*;
    use crate::probe::Stepping;

    // Helper: ChannelInitParams with sensible defaults.
    fn params_1080p(interlace: bool, oneshot: bool) -> ChannelInitParams {
        ChannelInitParams {
            hdisplay: 1920,
            vdisplay: 1080,
            interlace,
            oneshot,
        }
    }

    // -----------------------------------------------------------------------
    // init_channel ch=0, 1080p, non-interlace, non-oneshot
    // -----------------------------------------------------------------------
    #[test]
    fn init_channel_ch0_1080p_writes_expected_sequence() {
        let bank = RecordingBank::new();
        init_channel(&bank, Stepping::C0, 0, params_1080p(false, false)).unwrap();

        let writes = bank.writes.borrow();
        // Expect 3 writes: CTRL0 reset, CTRL1 r-m-w, CTRL0 enable.
        assert_eq!(writes.len(), 3);

        let c0 = scaler6_dispx_ctrl0_c0(0);
        let c1 = scaler6_dispx_ctrl1_c0(0);

        // Write 0: CTRL0 = RESET
        assert_eq!(writes[0], (c0, dispx_ctrl0::RESET));

        // Write 1: CTRL1 = 0 (RecordingBank reads return 0; INTLACE cleared, not set)
        assert_eq!(writes[1], (c1, 0u32));

        // Write 2: CTRL0 = ENB | FWIDTH(1919) | LINES(1079)
        let expected_ctrl0 = dispx_ctrl0::pack(1919, 1079, false);
        assert_eq!(writes[2], (c0, expected_ctrl0));
    }

    // -----------------------------------------------------------------------
    // init_channel with interlace=true sets CTRL1.INTLACE
    // -----------------------------------------------------------------------
    #[test]
    fn init_channel_interlace_sets_ctrl1_intlace_bit() {
        let bank = RecordingBank::new();
        init_channel(&bank, Stepping::C0, 0, params_1080p(true, false)).unwrap();

        let writes = bank.writes.borrow();
        let c1 = scaler6_dispx_ctrl1_c0(0);
        // CTRL1 write: RecordingBank reads 0, then we set INTLACE.
        assert_eq!(writes[1], (c1, dispx_ctrl1::INTLACE));
    }

    // -----------------------------------------------------------------------
    // An interlaced mode's LINES is the full frame of `drm_mode_get_hv_timing` (vc4_hvs.c:1523,
    // drm_modes.c:1320-1330), not the halved crtc_vdisplay. The expected words are
    // `CTRL0 & 0x1fff1fff` as read from hardware under vc4.
    // -----------------------------------------------------------------------
    #[test]
    fn init_channel_interlaced_lines_are_the_full_frame() {
        for (hdisplay, vdisplay, fields) in [
            (1920, 1080, 0x077f_0437), // VIC 5 / 20
            (720, 480, 0x02cf_01df),   // VIC 6
            (720, 576, 0x02cf_023f),   // VIC 21
        ] {
            let bank = RecordingBank::new();
            let params = ChannelInitParams {
                hdisplay,
                vdisplay,
                interlace: true,
                oneshot: false,
            };
            init_channel(&bank, Stepping::D0, 1, params).unwrap();
            let writes = bank.writes.borrow();
            assert_eq!(writes[2].1 & 0x1fff_1fff, fields, "{hdisplay}x{vdisplay}");
            assert_eq!(writes[1].1 & dispx_ctrl1::INTLACE, dispx_ctrl1::INTLACE);
        }
    }

    // -----------------------------------------------------------------------
    // init_channel ch=3 returns InvalidChannel
    // -----------------------------------------------------------------------
    #[test]
    fn init_channel_invalid_channel_3_returns_err() {
        let bank = RecordingBank::new();
        let result = init_channel(&bank, Stepping::C0, 3, params_1080p(false, false));
        assert_eq!(result, Err(ChannelError::InvalidChannel { ch: 3 }));
        // No writes must have been issued.
        assert!(bank.writes.borrow().is_empty());
    }

    // -----------------------------------------------------------------------
    // stop_channel, not enabled: no-op, Ok(())
    // -----------------------------------------------------------------------
    #[test]
    fn stop_channel_not_enabled_is_noop() {
        // RecordingBank reads return 0, so ENB is not set.
        let bank = RecordingBank::new();
        let result = stop_channel(&bank, Stepping::C0, 0, 16);
        assert_eq!(result, Ok(()));
        // Only one read (checking ENB); no writes.
        assert!(bank.writes.borrow().is_empty());
    }

    // -----------------------------------------------------------------------
    // stop_channel, MODE becomes DISABLED on iteration 3: Ok(())
    // -----------------------------------------------------------------------
    #[test]
    fn stop_channel_disabled_on_iter3_returns_ok() {
        let status_addr = scaler6_dispx_status_c0(0);
        let ctrl0_addr = scaler6_dispx_ctrl0_c0(0);

        // Poll count for STATUS reads only.
        let poll_count = Rc::new(Cell::new(0u32));
        let pc = Rc::clone(&poll_count);

        let bank = StatefulBank::new(
            {
                let mut m = HashMap::new();
                // CTRL0 initially has ENB set.
                m.insert(ctrl0_addr, dispx_ctrl0::ENB);
                m
            },
            move |state, offset, _cur, _idx| {
                if offset == status_addr {
                    let n = pc.get();
                    pc.set(n + 1);
                    if n < 2 {
                        // Iterations 0 and 1: still running (MODE=RUN).
                        dispx_status::MODE_RUN << dispx_status::MODE_SHIFT
                    } else {
                        // Iteration 2: DISABLED.
                        0
                    }
                } else {
                    *state.get(&offset).unwrap_or(&0)
                }
            },
        );

        let result = stop_channel(&bank, Stepping::C0, 0, 16);
        assert_eq!(result, Ok(()));
        assert!(poll_count.get() >= 3);
    }

    // -----------------------------------------------------------------------
    // stop_channel, max_iters exhausted: TimeoutWaitingForReset
    // -----------------------------------------------------------------------
    #[test]
    fn stop_channel_timeout_after_max_iters() {
        let ctrl0_addr = scaler6_dispx_ctrl0_c0(0);

        let bank = StatefulBank::new(
            {
                let mut m = HashMap::new();
                m.insert(ctrl0_addr, dispx_ctrl0::ENB);
                m
            },
            move |_state, offset, cur, _idx| {
                if offset == ctrl0_addr {
                    cur
                } else {
                    // STATUS always returns MODE_RUN, never DISABLED.
                    dispx_status::MODE_RUN << dispx_status::MODE_SHIFT
                }
            },
        );

        let result = stop_channel(&bank, Stepping::C0, 0, 1);
        assert_eq!(
            result,
            Err(ChannelError::TimeoutWaitingForReset { iters: 1 })
        );
    }

    // -----------------------------------------------------------------------
    // read_channel_status decodes a known status word correctly
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_status_decodes_known_word() {
        let status_addr = scaler6_dispx_status_c0(1);
        // Compose a status word: MODE=RUN, FRCNT=5, EMPTY=false, OFIELD=true, YLINE=100.
        let raw = (dispx_status::MODE_RUN << dispx_status::MODE_SHIFT)
            | (5u32 << dispx_status::FRCNT_SHIFT)
            | dispx_status::OFIELD
            | 100u32; // YLINE = 100

        let mut m = HashMap::new();
        m.insert(status_addr, raw);
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(m);

        let s = read_channel_status(&bank, Stepping::C0, 1).unwrap();
        assert_eq!(s.mode, ChannelMode::Run);
        assert_eq!(s.frame_count, 5);
        assert!(!s.empty);
        assert!(s.ofield);
        assert_eq!(s.yline, 100);
    }

    // -----------------------------------------------------------------------
    // read_channel_status: all 4 valid MODE values map correctly
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_status_all_four_modes() {
        let status_addr = scaler6_dispx_status_c0(0);

        for (mode_raw, expected_mode) in [
            (dispx_status::MODE_DISABLED, ChannelMode::Disabled),
            (dispx_status::MODE_INIT, ChannelMode::Init),
            (dispx_status::MODE_RUN, ChannelMode::Run),
            (dispx_status::MODE_EOF, ChannelMode::Eof),
        ] {
            let raw = mode_raw << dispx_status::MODE_SHIFT;
            let mut m = HashMap::new();
            m.insert(status_addr, raw);
            use pigra_test_bank::ReadOnlyBank;
            let bank = ReadOnlyBank::new(m);
            let s = read_channel_status(&bank, Stepping::C0, 0).unwrap();
            assert_eq!(
                s.mode, expected_mode,
                "mode_raw={mode_raw} expected {expected_mode:?}"
            );
        }
    }

    // -----------------------------------------------------------------------
    // channel_active returns true when ENB set, false when not
    // -----------------------------------------------------------------------
    #[test]
    fn channel_active_reflects_enb_bit() {
        let c0 = scaler6_dispx_ctrl0_c0(0);
        let mut m = HashMap::new();
        m.insert(c0, dispx_ctrl0::ENB);
        use pigra_test_bank::ReadOnlyBank;
        let bank_enb = ReadOnlyBank::new(m);
        assert!(channel_active(&bank_enb, Stepping::C0, 0));

        let bank_zero = ReadOnlyBank::new(HashMap::new());
        assert!(!channel_active(&bank_zero, Stepping::C0, 0));
    }

    // -----------------------------------------------------------------------
    // install_dlist_pointer writes pack_lptrs(offset) to LPTRS
    // -----------------------------------------------------------------------
    #[test]
    fn install_dlist_pointer_writes_packed_lptrs() {
        let bank = RecordingBank::new();
        install_dlist_pointer(&bank, Stepping::C0, 1, 0x123).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        let expected_addr = scaler6_dispx_lptrs_c0(1);
        let expected_val = pack_lptrs(0x123);
        assert_eq!(writes[0], (expected_addr, expected_val));
    }

    // -----------------------------------------------------------------------
    // install_dlist_pointer truncates offset to 12 bits via HEADE_MASK
    // -----------------------------------------------------------------------
    #[test]
    fn install_dlist_pointer_truncates_to_12_bits() {
        let bank = RecordingBank::new();
        // 0x1234 = 0001_0010_0011_0100: only low 12 bits (0x234) fit in HEADE.
        install_dlist_pointer(&bank, Stepping::C0, 0, 0x1234).unwrap();

        let writes = bank.writes.borrow();
        let expected_val = pack_lptrs(0x1234); // pack_lptrs masks to 0xfff: 0x234
        assert_eq!(writes[0].1, expected_val);
        assert_eq!(writes[0].1, 0x234u32); // direct check of truncated value
    }

    // -----------------------------------------------------------------------
    // get_fifo_from_output, C0 mapping (output 0, 1, 2, 3, 4, 5)
    // -----------------------------------------------------------------------
    #[test]
    fn get_fifo_from_output_c0_mapping() {
        assert_eq!(get_fifo_from_output(Stepping::C0, 0), Some(0));
        assert_eq!(get_fifo_from_output(Stepping::C0, 1), Some(1));
        assert_eq!(get_fifo_from_output(Stepping::C0, 2), Some(2));
        assert_eq!(get_fifo_from_output(Stepping::C0, 3), Some(1));
        assert_eq!(get_fifo_from_output(Stepping::C0, 4), Some(1));
        assert_eq!(get_fifo_from_output(Stepping::C0, 5), None);
    }

    // -----------------------------------------------------------------------
    // get_fifo_from_output: D0 uses same mapping as C0
    // -----------------------------------------------------------------------
    #[test]
    fn get_fifo_from_output_d0_same_as_c0() {
        // C source shares the same case body for both GEN_6_C and GEN_6_D.
        for output in 0u8..=5 {
            assert_eq!(
                get_fifo_from_output(Stepping::C0, output),
                get_fifo_from_output(Stepping::D0, output),
                "output={output}"
            );
        }
    }

    // -----------------------------------------------------------------------
    // init_channel with oneshot=true sets CTRL0.ONESHOT bit
    // -----------------------------------------------------------------------
    #[test]
    fn init_channel_oneshot_sets_ctrl0_oneshot_bit() {
        let bank = RecordingBank::new();
        init_channel(&bank, Stepping::C0, 0, params_1080p(false, true)).unwrap();

        let writes = bank.writes.borrow();
        let c0 = scaler6_dispx_ctrl0_c0(0);
        // Third write is the enabling write with ONESHOT.
        assert!(writes[2].0 == c0);
        assert!(writes[2].1 & dispx_ctrl0::ONESHOT != 0);
    }

    // -----------------------------------------------------------------------
    // install_dlist_pointer, D0 stepping: D0 register address
    // -----------------------------------------------------------------------
    #[test]
    fn install_dlist_pointer_d0_uses_d0_address() {
        let bank = RecordingBank::new();
        install_dlist_pointer(&bank, Stepping::D0, 0, 0x10).unwrap();

        let writes = bank.writes.borrow();
        let expected_addr = scaler6_dispx_lptrs_d0(0);
        assert_eq!(writes[0].0, expected_addr);
    }

    // -----------------------------------------------------------------------
    // install_dlist_pointer rejects an out-of-range channel and writes nothing.
    // -----------------------------------------------------------------------
    #[test]
    fn install_dlist_pointer_rejects_invalid_channel() {
        let bank = RecordingBank::new();
        assert_eq!(
            install_dlist_pointer(&bank, Stepping::C0, HVS_NUM_CHANNELS, 0x10),
            Err(ChannelError::InvalidChannel {
                ch: HVS_NUM_CHANNELS
            })
        );
        assert!(
            bank.writes.borrow().is_empty(),
            "a rejected channel must not touch LPTRS"
        );
    }

    // -----------------------------------------------------------------------
    // channel_active returns false for invalid channel index
    // -----------------------------------------------------------------------
    #[test]
    fn channel_active_invalid_channel_returns_false() {
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(HashMap::new());
        assert!(!channel_active(&bank, Stepping::C0, 99));
    }

    // -----------------------------------------------------------------------
    // read_channel_ctrl0, zero bank: enb=false, lines=0
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_ctrl0_zero_bank_all_false() {
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(HashMap::new());
        let snap = read_channel_ctrl0(&bank, Stepping::C0, 0).unwrap();
        assert_eq!(
            snap,
            Ctrl0Snapshot {
                enb: false,
                reset: false,
                fwidth: 0,
                oneshot: false,
                lines: 0
            }
        );
    }

    // -----------------------------------------------------------------------
    // read_channel_ctrl0 decodes pack(1919, 1079, false) | ENB
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_ctrl0_pack_1080p_decodes_correctly() {
        let ctrl0_addr = scaler6_dispx_ctrl0_c0(0);
        // pack() sets ENB, FWIDTH=1919, LINES=1079.
        let raw = dispx_ctrl0::pack(1919, 1079, false);
        let mut m = HashMap::new();
        m.insert(ctrl0_addr, raw);
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(m);
        let snap = read_channel_ctrl0(&bank, Stepping::C0, 0).unwrap();
        assert!(snap.enb);
        assert!(!snap.reset);
        assert_eq!(snap.fwidth, 1919);
        assert!(!snap.oneshot);
        assert_eq!(snap.lines, 1079);
    }

    // -----------------------------------------------------------------------
    // read_channel_ctrl0: channel=3 returns InvalidChannel
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_ctrl0_invalid_channel_returns_err() {
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(HashMap::new());
        let result = read_channel_ctrl0(&bank, Stepping::C0, 3);
        assert_eq!(result, Err(ChannelError::InvalidChannel { ch: 3 }));
    }

    // -----------------------------------------------------------------------
    // read_channel_lptrs: LPTRS raw=42 gives headp_dwords=42
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_lptrs_value_42() {
        let lptrs_addr = scaler6_dispx_lptrs_c0(0);
        let mut m = HashMap::new();
        m.insert(lptrs_addr, 42u32);
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(m);
        let snap = read_channel_lptrs(&bank, Stepping::C0, 0).unwrap();
        assert_eq!(snap.headp_dwords, 42);
    }

    // -----------------------------------------------------------------------
    // read_channel_lptrs: channel=3 returns InvalidChannel
    // -----------------------------------------------------------------------
    #[test]
    fn read_channel_lptrs_invalid_channel_returns_err() {
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(HashMap::new());
        let result = read_channel_lptrs(&bank, Stepping::C0, 3);
        assert_eq!(result, Err(ChannelError::InvalidChannel { ch: 3 }));
    }

    // -----------------------------------------------------------------------
    // Flip-done delivery, mirror of vc4_crtc_handle_page_flip
    // (vc4_crtc.c:848-884). LACT is the low 12 bits of SCALER6_DISPX_DL.
    // -----------------------------------------------------------------------

    /// extract_dl_lact strips the top 20 bits per LACT_MASK = 0xfff.
    #[test]
    fn extract_dl_lact_masks_low_12_bits() {
        assert_eq!(extract_dl_lact(0x0000_0000), 0);
        assert_eq!(extract_dl_lact(0x0000_0abc), 0xabc);
        // Upper bits are ignored.
        assert_eq!(extract_dl_lact(0xffff_f123), 0x123);
    }

    /// read_dl returns the LACT-extracted value for a valid channel.
    #[test]
    fn read_dl_returns_lact_field_only() {
        use crate::pigra_regs::hvs::scaler6_dispx_dl_d0;
        use pigra_test_bank::ReadOnlyBank;
        let mut m = HashMap::new();
        // Raw register holds LACT=0x400 in the low 12 bits, with reserved/high
        // bits set to noise; read_dl must strip them.
        m.insert(scaler6_dispx_dl_d0(0), 0xdead_0400);
        let bank = ReadOnlyBank::new(m);
        assert_eq!(read_dl(&bank, Stepping::D0, 0), Some(0x400));
    }

    /// read_dl rejects out-of-range channel indices.
    #[test]
    fn read_dl_invalid_channel_returns_none() {
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(HashMap::new());
        assert_eq!(read_dl(&bank, Stepping::D0, HVS_NUM_CHANNELS), None);
    }

    /// LACT == committed_dlist: deliver now (mirror of vc4_crtc.c:868 match arm).
    #[test]
    fn should_deliver_flip_done_lact_matches_committed_returns_true() {
        use crate::pigra_regs::hvs::scaler6_dispx_dl_d0;
        use pigra_test_bank::ReadOnlyBank;
        let committed: u32 = 0x123;
        let mut m = HashMap::new();
        m.insert(scaler6_dispx_dl_d0(0), committed);
        let bank = ReadOnlyBank::new(m);
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, 0, committed, false),
            Some(true)
        );
    }

    /// LACT != committed_dlist: defer (event stays pending for a later vblank).
    #[test]
    fn should_deliver_flip_done_lact_mismatch_returns_false() {
        use crate::pigra_regs::hvs::scaler6_dispx_dl_d0;
        use pigra_test_bank::ReadOnlyBank;
        let committed: u32 = 0x200;
        // HW is still latched on the previous dlist head (0x100). This is the
        // exact "premature flip-done" window vc4 guards against.
        let mut m = HashMap::new();
        m.insert(scaler6_dispx_dl_d0(0), 0x100);
        let bank = ReadOnlyBank::new(m);
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, 0, committed, false),
            Some(false)
        );
    }

    /// feeds_txp bypasses the LACT check unconditionally (vc4_crtc.c:868 OR arm).
    #[test]
    fn should_deliver_flip_done_feeds_txp_bypasses_check() {
        use crate::pigra_regs::hvs::scaler6_dispx_dl_d0;
        use pigra_test_bank::ReadOnlyBank;
        // LACT would mismatch, but feeds_txp=true forces deliver=true.
        let mut m = HashMap::new();
        m.insert(scaler6_dispx_dl_d0(0), 0x100);
        let bank = ReadOnlyBank::new(m);
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, 0, 0x400, true),
            Some(true)
        );
    }

    /// Only the low 12 bits of the committed value participate in the compare.
    /// HVS truncates on latch: a value with high bits set must still match
    /// when the low 12 bits are equal.
    #[test]
    fn should_deliver_flip_done_committed_high_bits_ignored() {
        use crate::pigra_regs::hvs::scaler6_dispx_dl_d0;
        use pigra_test_bank::ReadOnlyBank;
        let mut m = HashMap::new();
        m.insert(scaler6_dispx_dl_d0(1), 0x0abc);
        let bank = ReadOnlyBank::new(m);
        // committed = 0xdead_0abc: only 0xabc compares against LACT=0xabc.
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, 1, 0xdead_0abc, false),
            Some(true)
        );
    }

    /// Out-of-range channel returns None (the caller must not deliver).
    #[test]
    fn should_deliver_flip_done_invalid_channel_returns_none() {
        use pigra_test_bank::ReadOnlyBank;
        let bank = ReadOnlyBank::new(HashMap::new());
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, HVS_NUM_CHANNELS, 0, false),
            None
        );
    }

    // -----------------------------------------------------------------------
    // arm_oneshot_capture_channel: HVS-side one-shot writeback arm sequence
    // -----------------------------------------------------------------------

    /// Full write log for C0/ch=2/64x64/head=2048/solid-red: exactly 6 writes
    /// in the order dictated by the vc4_hvs.c one-shot recipe.
    #[test]
    fn arm_oneshot_capture_write_sequence() {
        use crate::pigra_regs::hvs::{
            bgnd_c, dispx_ctrl1, scaler6_dispx_bgnd_c0, scaler6_dispx_ctrl0_c0,
            scaler6_dispx_ctrl1_c0, scaler6_dispx_lptrs_c0,
        };

        let bank = RecordingBank::new();
        let params = OneshotCaptureParams {
            hdisplay: 64,
            vdisplay: 64,
            dlist_head_dwords: 2048,
            // alpha=0, red=0xff, green=0, blue=0: solid red.
            bgnd: Some(Argb64Color(0x0000_ff00_0000_0000)),
        };
        arm_oneshot_capture_channel(&bank, Stepping::C0, 2, params).unwrap();

        // The END-terminator dlist-RAM write is the caller's job (runtime
        // offset), so it is not among these register writes.
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 5, "expected exactly 5 writes, got {writes:?}");

        // Write 0: background-fill (C0 = one write to SCALER6_DISPX_BGND(2)).
        let bgnd_addr = scaler6_dispx_bgnd_c0(2);
        // Packed value: alpha=0, red=0xff, green=0, blue=0: 0x00FF_0000.
        let expected_bgnd = ((0u32 << bgnd_c::FILL_ALPHA_SHIFT) & bgnd_c::FILL_ALPHA_MASK)
            | ((0xffu32 << bgnd_c::FILL_RED_SHIFT) & bgnd_c::FILL_RED_MASK)
            | ((0u32 << bgnd_c::FILL_GREEN_SHIFT) & bgnd_c::FILL_GREEN_MASK)
            | ((0u32 << bgnd_c::FILL_BLUE_SHIFT) & bgnd_c::FILL_BLUE_MASK);
        assert_eq!(writes[0], (bgnd_addr, expected_bgnd));
        assert_ne!(writes[0].1, 0);

        // Write 1: CTRL0 = RESET.
        let c0_addr = scaler6_dispx_ctrl0_c0(2);
        assert_eq!(writes[1], (c0_addr, dispx_ctrl0::RESET));

        // Write 2: CTRL1 = BGENB (read returned 0, INTLACE cleared, BGENB set).
        let c1_addr = scaler6_dispx_ctrl1_c0(2);
        assert_eq!(writes[2], (c1_addr, dispx_ctrl1::BGENB));

        // Write 3: LPTRS = pack_lptrs(2048).
        let lptrs_addr = scaler6_dispx_lptrs_c0(2);
        assert_eq!(writes[3], (lptrs_addr, pack_lptrs(2048)));

        // Write 4: CTRL0 = pack(63, 63, oneshot=true).
        assert_eq!(writes[4], (c0_addr, dispx_ctrl0::pack(63, 63, true)));
    }

    /// Invalid channel is rejected up-front with no writes performed.
    #[test]
    fn arm_oneshot_capture_rejects_bad_channel() {
        let bank = RecordingBank::new();
        let params = OneshotCaptureParams {
            hdisplay: 64,
            vdisplay: 64,
            dlist_head_dwords: 2048,
            bgnd: Some(Argb64Color(0x0000_ff00_0000_0000)),
        };
        let result = arm_oneshot_capture_channel(&bank, Stepping::C0, 3, params);
        assert_eq!(result, Err(ChannelError::InvalidChannel { ch: 3 }));
        assert!(bank.writes.borrow().is_empty());
    }

    /// `bgnd: None`: the caller has installed a plane dlist that covers the
    /// whole frame, so `arm_oneshot_capture_channel` must:
    /// 1. Skip the background-fill register write (no BGND write in the log).
    /// 2. Leave `CTRL1.BGENB` clear (CTRL1 = 0: INTLACE cleared, BGENB not
    ///    set, because the RecordingBank reads return 0).
    ///
    /// Exactly 4 register writes are expected: reset, CTRL1, LPTRS, CTRL0.
    #[test]
    fn arm_oneshot_capture_none_bgnd_skips_fill_and_bgenb() {
        use crate::pigra_regs::hvs::{
            scaler6_dispx_ctrl0_c0, scaler6_dispx_ctrl1_c0, scaler6_dispx_lptrs_c0,
        };

        let bank = RecordingBank::new();
        let params = OneshotCaptureParams {
            hdisplay: 64,
            vdisplay: 64,
            dlist_head_dwords: 2048,
            bgnd: None,
        };
        arm_oneshot_capture_channel(&bank, Stepping::C0, 2, params).unwrap();

        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            4,
            "expected exactly 4 writes (no BGND fill), got {writes:?}"
        );

        let c0_addr = scaler6_dispx_ctrl0_c0(2);
        let c1_addr = scaler6_dispx_ctrl1_c0(2);
        let lptrs_addr = scaler6_dispx_lptrs_c0(2);

        // Write 0: CTRL0 = RESET (no BGND write ahead of it).
        assert_eq!(writes[0], (c0_addr, dispx_ctrl0::RESET));

        // Write 1: CTRL1 = 0 (INTLACE cleared, BGENB not set).
        assert_eq!(writes[1], (c1_addr, 0u32));
        assert_eq!(
            writes[1].1 & dispx_ctrl1::BGENB,
            0,
            "BGENB must be clear when bgnd is None"
        );

        // Write 2: LPTRS.
        assert_eq!(writes[2], (lptrs_addr, pack_lptrs(2048)));

        // Write 3: CTRL0 arm = pack(63, 63, oneshot=true).
        assert_eq!(writes[3], (c0_addr, dispx_ctrl0::pack(63, 63, true)));
    }

    /// Deferred-then-delivered lifecycle: on vblank N the LACT is still on
    /// the previous head so the event is held; on vblank N+1 the HVS has
    /// caught up and the event delivers. StatefulBank models the LACT
    /// register advancing between two `should_deliver_flip_done` calls.
    #[test]
    fn should_deliver_flip_done_deferred_event_delivers_on_next_vblank() {
        use crate::pigra_regs::hvs::scaler6_dispx_dl_d0;
        use pigra_test_bank::StatefulBank;
        let committed: u32 = 0x300;
        let dl_addr = scaler6_dispx_dl_d0(0);

        // Number of times the DL register has been read. HW latches the new
        // dlist head at end-of-frame; we simulate that by advancing LACT from
        // the previous head (0x180) to the committed head (0x300) only on the
        // second read.
        let read_count = Rc::new(Cell::new(0u32));
        let rc = Rc::clone(&read_count);

        let bank = StatefulBank::new(
            {
                let mut m = HashMap::new();
                m.insert(dl_addr, 0x180); // initial LACT, previous frame
                m
            },
            move |_state, offset, cur, _idx| {
                if offset == dl_addr {
                    let n = rc.get();
                    rc.set(n + 1);
                    if n == 0 {
                        // First read: HW still on previous head.
                        return 0x180;
                    }
                    // Second read: HW has latched the committed head.
                    return 0x300;
                }
                cur
            },
        );

        // Vblank N: LACT still on old head: defer.
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, 0, committed, false),
            Some(false)
        );
        // Vblank N+1: LACT has caught up: deliver.
        assert_eq!(
            should_deliver_flip_done(&bank, Stepping::D0, 0, committed, false),
            Some(true)
        );
    }

    // -----------------------------------------------------------------------
    // frcnt_lte is RFC1982 over the 6-bit counter (vc4_hvs.c:1215-1222)
    // -----------------------------------------------------------------------
    #[test]
    fn frcnt_lte_wraps_like_rfc1982() {
        assert!(frcnt_lte(5, 5));
        assert!(frcnt_lte(5, 6));
        assert!(!frcnt_lte(6, 5));
        // 6-bit wrap: stamp 0 has been passed by a counter that wrapped to 1.
        assert!(frcnt_lte(0, 1));
        // Stamp 0 has not been passed while the counter still reads 63.
        assert!(!frcnt_lte(0, 63));
    }

    // -----------------------------------------------------------------------
    // dlist_entry_in_use: vc4_hvs_dlist_free_work (vc4_hvs.c:1274-1277)
    // -----------------------------------------------------------------------
    #[test]
    fn dlist_entry_in_use_only_on_an_active_channel() {
        // Args are (target_frame_count, frcnt, channel_active).
        // Active channel, stamp not yet reached: still fetched by the HVS.
        assert!(dlist_entry_in_use(7, 6, true));
        // Active channel, counter passed the stamp: free to reuse.
        assert!(!dlist_entry_in_use(7, 7, true));
        assert!(!dlist_entry_in_use(7, 8, true));
        // Inactive channel: the stamp is void however far behind FRCNT is. A disabled channel
        // freezes its counter and fetches nothing, so upstream frees the entry immediately.
        assert!(!dlist_entry_in_use(7, 6, false));
        assert!(!dlist_entry_in_use(63, 0, false));
    }

    // -----------------------------------------------------------------------
    // retire stamp = (frcnt + 1) & 63 (vc4_hvs.c:1183-1184)
    // -----------------------------------------------------------------------
    #[test]
    fn retire_target_frame_count_wraps_at_six_bits() {
        assert_eq!(FRCNT_FIELD_MASK, 63);
        assert_eq!(retire_target_frame_count(0), 1);
        assert_eq!(retire_target_frame_count(62), 63);
        // 6-bit wrap: the counter at 63 stamps 0, not 64.
        assert_eq!(retire_target_frame_count(63), 0);
        // A raw u8 above the field (never produced by the 6-bit read) still
        // lands inside the field: u8 wrap first, then the mask.
        assert_eq!(retire_target_frame_count(255), 0);
        // The stamp is always strictly "after" the counter it was taken from.
        for f in 0..=FRCNT_FIELD_MASK {
            let t = retire_target_frame_count(f);
            assert!(!frcnt_lte(t, f));
        }
    }
}

#[cfg(test)]
mod eof_frame_class_tests {
    use super::*;

    fn st(mode: ChannelMode, frcnt: u8, yline: u16) -> ChannelStatus {
        ChannelStatus {
            mode,
            frame_count: frcnt,
            empty: false,
            ofield: false,
            yline,
        }
    }

    #[test]
    fn healthy_frame_is_eof_at_vdisplay_with_frcnt_plus_one() {
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 7, 1440), 1439, Some(6)),
            EofFrameClass::Healthy
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 0, 1440), 1439, Some(63)),
            EofFrameClass::Healthy
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 7, 1440), 1439, None),
            EofFrameClass::Healthy
        );
    }

    #[test]
    fn run_with_yline_stuck_mid_frame_is_short() {
        // Lines where aborted frames stopped on hardware, all in MODE_RUN at EOF time.
        for y in [43u16, 174, 1106, 1388] {
            assert_eq!(
                classify_eof_frame(&st(ChannelMode::Run, 8, y), 1439, Some(7)),
                EofFrameClass::Short
            );
        }
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Init, 8, 0), 1439, Some(7)),
            EofFrameClass::Short
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 8, 1200), 1439, Some(7)),
            EofFrameClass::Short
        );
    }

    #[test]
    fn late_handler_in_next_frame_is_irq_latency_not_short() {
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 8, 0), 1439, Some(7)),
            EofFrameClass::LateIrq
        );
        assert_eq!(
            classify_eof_frame(
                &st(ChannelMode::Run, 8, LATE_IRQ_YLINE_MAX - 1),
                1439,
                Some(7)
            ),
            EofFrameClass::LateIrq
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 8, LATE_IRQ_YLINE_MAX), 1439, Some(7)),
            EofFrameClass::Short
        );
    }

    #[test]
    fn same_frcnt_twice_is_duplicate_irq() {
        // FRCNT 63 twice, as seen at a mode set.
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 63, 0), 1439, Some(63)),
            EofFrameClass::Duplicate
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 7, 1440), 1439, Some(7)),
            EofFrameClass::Duplicate
        );
    }

    #[test]
    fn healthy_end_with_counter_jump_is_resync_not_skip() {
        // EOF at line 1440, FRCNT 23 after an unrelated value.
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 23, 1440), 1439, Some(7)),
            EofFrameClass::Resync
        );
        // RUN at line 0 read across a jump, as seen when a client starts.
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 49, 0), 1439, Some(7)),
            EofFrameClass::Resync
        );
        // RUN at line 1 with FRCNT +2, also seen when a client starts.
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 61, 1), 1439, Some(59)),
            EofFrameClass::Resync
        );
    }

    #[test]
    fn exactly_one_missing_eof_is_a_real_skip() {
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Eof, 9, 1440), 1439, Some(7)),
            EofFrameClass::FrcntSkip
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 9, 700), 1439, Some(7)),
            EofFrameClass::FrcntSkip
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 9, LATE_IRQ_YLINE_MAX), 1439, Some(7)),
            EofFrameClass::FrcntSkip
        );
    }

    #[test]
    fn counter_jump_with_stuck_frame_is_short() {
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Run, 40, 700), 1439, Some(7)),
            EofFrameClass::Short
        );
        assert_eq!(
            classify_eof_frame(&st(ChannelMode::Init, 40, 0), 1439, Some(7)),
            EofFrameClass::Short
        );
    }

    #[test]
    fn class_indices_are_dense_and_anomaly_set_is_skip_and_short() {
        let all = [
            EofFrameClass::Healthy,
            EofFrameClass::LateIrq,
            EofFrameClass::FrcntSkip,
            EofFrameClass::Short,
            EofFrameClass::Duplicate,
            EofFrameClass::Resync,
        ];
        for (i, c) in all.iter().enumerate() {
            assert_eq!(c.index(), i);
            assert_eq!(
                c.is_anomaly(),
                matches!(c, EofFrameClass::FrcntSkip | EofFrameClass::Short)
            );
        }
        assert_eq!(all.len(), EOF_FRAME_CLASSES);
    }
}
