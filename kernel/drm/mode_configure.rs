// SPDX-License-Identifier: GPL-2.0

//! `pigra_drm_configure_mode`, called by the C `pigra_pipe_enable` with the adjusted
//! mode, and `pigra_drm_crtc_disable`: the enable and disable sequences of one HDMI
//! head, through the pigra-{hdmi,pv,hvs} mirrors. Also the small HDMI entry points
//! modeset_shim.c calls: HPD, scrambling, InfoFrames, the odd-timing check.
//!
//! Mirrors `vc4_crtc_atomic_enable` and `vc4_crtc_atomic_disable` with their encoder
//! hooks (vc4_crtc.c:643-718, vc4_hdmi.c:890-970, :1484-1708). Enable order:
//!   1. HVS channel: `pigra_hvs::channel::init_channel` and the colour blocks
//!   2. HDMI clocks, scrambling and PHY: `pigra_hdmi::runtime::pre_crtc_configure_phy`
//!   3. HDMI timings: `pigra_hdmi::mode_set::set_timings`
//!   4. PV timings and PV_CONTROL.EN: `pigra_pv::timing::config_pv`
//!   5. HDMI CSC and FIFO_CTL, then PV_V_CONTROL.VIDEN
//!   6. HDMI VID_CTL and HDMI_ACTIVE, then `pigra_hdmi::mode_set::recenter_fifo`
//!
//! The enable disables nothing first: as upstream it starts from a pipe that is off,
//! because `.atomic_disable` ([`crtc_disable_inner`]) runs before DRM enables a lit
//! CRTC again and `disable_at_boot.rs` stops a pipe the firmware left scanning. Its
//! one PV reset is inside `config_pv` (vc4_crtc.c:400).
//!
//! Every MMIO bank is reached through a module static that probe publishes and
//! `PinnedDrop` nulls, after it unplugged the device, shut the pipes down and closed
//! the hooks' hardware gate, and before the bank is unmapped.

use core::ffi::c_int;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use kernel::error::code::{EIO, ENODEV};
use kernel::error::Error;
use kernel::prelude::*;
use kernel::time::delay::fsleep;
use kernel::time::{Delta, Instant, Monotonic};

use crate::mirror::{pigra_hdmi, pigra_hvs, pigra_pv};
use crate::mmio_adapter::RawPtrBank;

// ---------------------------------------------------------------------------
// DRM_MODE_FLAG_*, include/uapi/drm/drm_mode.h:57, :59, :61.
// ---------------------------------------------------------------------------
const DRM_MODE_FLAG_PHSYNC:    u32 = 1 << 0;
const DRM_MODE_FLAG_PVSYNC:    u32 = 1 << 2;
const DRM_MODE_FLAG_INTERLACE: u32 = 1 << 4;

/// `pv_data->fifo_depth` of both pixelvalves: `bcm2712_pv0_data` (vc4_crtc.c:1338)
/// and `bcm2712_pv1_data` (:1352).
const PV0_FIFO_DEPTH: u32 = 64;

/// The pauses between two reads of a [`wait_for`]: the `Wmin` and `Wmax` of upstream's
/// (vc4_drv.h:1020).
const WAIT_FOR_SLEEP_MIN: Delta = Delta::from_micros(10);
const WAIT_FOR_SLEEP_MAX: Delta = Delta::from_micros(1000);

/// `wait_for` (vc4_drv.h:994-1020): calls `cond` until it is true, or once more after
/// `limit` has passed, and returns whether it was true. The first call comes before
/// any pause; each pause is twice the one before, up to [`WAIT_FOR_SLEEP_MAX`].
/// `fsleep` stands for upstream's `usleep_range`, except that its first pause, of
/// 10 us, is a `udelay` (include/linux/delay.h:132-133). May sleep.
fn wait_for(limit: Delta, cond: &mut dyn FnMut() -> bool) -> bool {
    kernel::task::might_sleep();
    let start = Instant::<Monotonic>::now();
    let mut pause = WAIT_FOR_SLEEP_MIN;
    loop {
        // Read the clock first, so that the last call of `cond` follows the limit.
        let expired = start.elapsed() > limit;
        if cond() {
            return true;
        }
        if expired {
            return false;
        }
        fsleep(pause);
        if pause < WAIT_FOR_SLEEP_MAX {
            pause *= 2;
        }
    }
}

/// The `wait_for` of `vc4_hdmi_recenter_fifo` (vc4_hdmi.c:1476).
const RECENTER_WAIT: Delta = Delta::from_millis(1);

/// The `usleep_range(1000, 1100)` between the two `FIFO_CTL` pulse pairs of
/// `vc4_hdmi_recenter_fifo` (vc4_hdmi.c:1465). Rust has no `usleep_range` binding;
/// `fsleep` (rust/kernel/time/delay.rs:32) with the range's lower bound sleeps at
/// least as long (`usleep_range(1000, 1250)`, include/linux/delay.h:129-137).
const RECENTER_SETTLE: Delta = Delta::from_micros(1000);

/// The `mdelay(1)` of `vc4_hdmi_encoder_post_crtc_disable` (vc4_hdmi.c:916), after
/// the RAM_PACKET_CONFIG and VID_CTL writes. `mdelay` of a constant up to
/// `MAX_UDELAY_MS` (5, include/linux/delay.h:32) is `udelay(1000)`, so the
/// busy-wait `udelay` (rust/kernel/time/delay.rs:69) is the same.
const POST_CRTC_DISABLE_SETTLE: kernel::time::Delta = kernel::time::Delta::from_millis(1);

/// Diagnostic knob, `false` in a normal build: `true` runs the bracket of
/// `vc4_crtc_disable` (vc4_crtc.c:517-566) at the top of every `configure_mode`,
/// which `vc4_crtc_atomic_enable` (:672-718) does not. The `configure_mode step D*`
/// lines and `CRTC_VBLANK ablate_enable_bracket=1` in `hvs_dump` identify the build.
pub(crate) const PIGRA_DRM_ABLATE_ENABLE_DISABLE_BRACKET: bool = false;

// ---------------------------------------------------------------------------
// The MMIO banks here are `mmio_adapter::RawPtrBank`: a raw base loaded from a module
// static plus the DT `reg` size kept beside it, so every access is bounds-checked.
// ---------------------------------------------------------------------------

/// C-callable mode set, called from `pigra_pipe_enable` (modeset_shim.c) with the
/// adjusted mode. Returns 0 or a negative errno.
///
/// `instance` selects the HDMI controller and the PV (0 = HDMI0/PV0, 1 = HDMI1/PV1);
/// any other value is -EINVAL.
///
/// The sink's `is_hdmi` (when false the DVI branch: `MODE_HDMI` cleared, wait for
/// `!HDMI_ACTIVE`, no InfoFrames, vc4_hdmi.c:1639, :1667, :1691) comes with the rest
/// of the connector snapshot from `pigra_drm_hdmi_output_config`.
///
/// `hvs_hdisplay` and `hvs_vdisplay` are `drm_mode_get_hv_timing` of the mode, the
/// source of the HVS channel's FWIDTH and LINES (vc4_hvs.c:1523): the full frame
/// where `vdisplay` is one field of an interlaced mode.
///
/// `colour` is the new CRTC state's gamma table and matrix; the channel init ends
/// with programming them (vc4_hvs.c:1540).
///
/// # Safety
///
/// Caller is the DRM atomic-enable callback path; the mode parameters were
/// validated by DRM core via the connector's `mode_valid` hook. `colour` and
/// the blobs it points to are valid for the call: they belong to the CRTC
/// state being enabled.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_configure_mode(
    hdisplay: u32,
    htotal: u32,
    hsync_start: u32,
    hsync_end: u32,
    vdisplay: u32,
    vtotal: u32,
    vsync_start: u32,
    vsync_end: u32,
    hvs_hdisplay: u32,
    hvs_vdisplay: u32,
    pixel_clock_khz: u32,
    flags: u32,
    instance: u32,
    colour: *const crate::crtc_colour::PigraCrtcColour,
) -> c_int {
    if instance > 1 {
        pr_warn!("pigra-drm: configure_mode rejected instance={}\n", instance);
        return kernel::error::code::EINVAL.to_errno();
    }
    // SAFETY: per the contract above.
    let colour = match unsafe { crate::crtc_colour::borrow(colour) } {
        Ok(colour) => colour,
        Err(e) => {
            pr_warn!("pigra-drm: configure_mode(inst={}) colour: {:?}\n", instance, e);
            return e.to_errno();
        }
    };
    match configure_mode_inner(
        hdisplay,
        htotal,
        hsync_start,
        hsync_end,
        vdisplay,
        vtotal,
        vsync_start,
        vsync_end,
        hvs_hdisplay,
        hvs_vdisplay,
        pixel_clock_khz,
        flags,
        instance as usize,
        &colour,
    ) {
        // The flush takes the mode and the refresh rate from the new CRTC state
        // itself (`pigra_crtc_atomic_flush`, deviation DEV-85).
        Ok(()) => 0,
        Err(e) => {
            pr_warn!("pigra-drm: configure_mode(inst={}) failed: {:?}\n", instance, e);
            e.to_errno()
        }
    }
}

/// C-callable HPD probe, called from `pigra_connector_detect_ctx` (modeset_shim.c)
/// for both connectors. Returns 1 for a connected sink, 0 for none, or a negative
/// errno: -EINVAL for a bad `instance`, -ENODEV when its HDMI core bank is not
/// mapped.
///
/// `force` is this instance's bit of the `force_hotplug` module parameter
/// (vc4_hdmi.c:120-122, declared in modeset_shim.c). The Pi 5 has no HPD GPIO, so
/// without the parameter the register bit alone decides.
///
/// # Safety
///
/// FFI-safe (no pointer arguments). `HDMI_CORE_BANK_BASE` is null or a mapping that
/// outlives the call: PinnedDrop unplugs the device and frees the HPD IRQs before it
/// nulls the pointer and unmaps the bank.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hdmi_hpd(instance: u32, force: bool) -> c_int {
    use crate::driver::{HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE};
    use kernel::error::code::EINVAL;

    if instance > 1 {
        return EINVAL.to_errno();
    }
    let inst = instance as usize;
    let core_ptr = HDMI_CORE_BANK_BASE[inst].load(Ordering::Acquire);
    if core_ptr.is_null() {
        return ENODEV.to_errno();
    }
    let core_bank = RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[inst].load(Ordering::Acquire));
    // `vc4_hdmi_connector_detect_ctx` (vc4_hdmi.c:400-441, `force` at :426) and
    // `vc5_hdmi_hp_detect` (:1886-1903).
    let state = pigra_hdmi::hpd::detect(&core_bank, force, /*gpio_override=*/ None);
    if state.connected { 1 } else { 0 }
}

/// Source half of the HDMI 2.0 scrambling handshake: the read-modify-write of
/// `HDMI_SCRAMBLER_CTL.ENABLE`, set in `vc4_hdmi_enable_scrambling`
/// (vc4_hdmi.c:830-831), cleared in `vc4_hdmi_disable_scrambling` (:863-864). The
/// sink half (`drm_scdc_set_scrambling`, `drm_scdc_set_high_tmds_clock_ratio`) is
/// SCDC over DDC and stays in modeset_shim.c, which drives both halves in upstream's
/// order. A TMDS rate above 340 MHz without scrambling is outside HDMI 2.0.
///
/// Returns 0, -EINVAL for a bad `instance`, or -ENODEV when its HDMI core bank is not
/// mapped.
///
/// # Safety
///
/// FFI-safe (no pointer arguments). `HDMI_CORE_BANK_BASE` is null or a mapping that
/// outlives the call: the callers run for the current bind, and PinnedDrop ends them
/// before it nulls the pointer and unmaps the bank.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hdmi_set_scrambling(instance: u32, enable: bool) -> c_int {
    use crate::driver::{HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE};
    use kernel::error::code::EINVAL;

    if instance > 1 {
        return EINVAL.to_errno();
    }
    let inst = instance as usize;
    let core_ptr = HDMI_CORE_BANK_BASE[inst].load(Ordering::Acquire);
    if core_ptr.is_null() {
        return ENODEV.to_errno();
    }
    let core_bank = RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[inst].load(Ordering::Acquire));
    // Under the HDMI device's hw_lock, as vc4_hdmi.c:829-832 and :862-865; no caller
    // holds it (both do DDC transfers around this call).
    pigra_hdmi::HwLock::locked(&crate::hdmi_pm::DevHwLock(instance), || {
        pigra_hdmi::scrambler::set_scrambling_enable(&core_bank, enable)
    });
    0
}

// ---------------------------------------------------------------------------
// InfoFrame packet-RAM backends of the DRM HDMI connector.
//
// `vc4_hdmi_encoder_post_crtc_enable` writes the InfoFrames through
// `drm_atomic_helper_connector_hdmi_update_infoframes` (vc4_hdmi.c:1699), which calls
// the connector's `.write_infoframe` or `.clear_infoframe` per type
// (drm_hdmi_state_helper.c:1221-1283); vc4's are `vc4_hdmi_write_infoframe`
// (vc4_hdmi.c:660-740) and `vc4_hdmi_clear_infoframe` (:636-658). The connector of
// modeset_shim.c is a `drmm_connector_hdmi_ini2` one too, and its callbacks land here.
// ---------------------------------------------------------------------------

/// InfoFrames written to the packet RAM since module load. A modeset on an HDMI sink
/// moves this by 2 (AVI and SPD), plus 1 for HDR DRM when `HDR_OUTPUT_METADATA` is set
/// and 1 for HDMI-VS on a 4K HDMI-VIC mode (`hdmi_generate_hdmi_vendor_infoframe`,
/// drm_hdmi_state_helper.c:840-865). Printed in debugfs `hdmi0_regs`.
pub(crate) static INFOFRAME_OK: AtomicU32 = AtomicU32::new(0);

/// InfoFrame writes or clears that failed (a `RAM_PACKET_STATUS` timeout, an unmapped
/// bank). Not fatal: the modeset goes on, as upstream ignores the helper's return
/// value at vc4_hdmi.c:1699.
pub(crate) static INFOFRAME_ERR: AtomicU32 = AtomicU32::new(0);

/// InfoFrame writes that found the packet RAM's master enable clear
/// (`RAM_PACKET_CONFIG & VC4_HDMI_RAM_PACKET_ENABLE == 0`, the `WARN_ONCE` of
/// vc4_hdmi.c:690-692) since module load. Such a write goes on, as upstream's; only
/// the first is logged ([`INFOFRAME_RAM_OFF_LOGGED`]). An HDMI audio `prepare`
/// between a bind and the first modeset moves it: the runtime suspend turned the
/// packet RAM off (vc4_hdmi.c:3184, `hdmi_pm.rs`). It stays flat while the outputs
/// are lit.
pub(crate) static INFOFRAME_RAM_OFF: AtomicU32 = AtomicU32::new(0);

// ---------------------------------------------------------------------------
// Interlaced modes: the encoder's odd-timing check and the counters on the
// `INTERLACE` line of `hvs_dump` (hvs_debug.rs).
// ---------------------------------------------------------------------------

/// `config_pv` calls that took the interlace arm (vc4_crtc.c:414-455) and succeeded,
/// per instance, since module load: one per enable of an interlaced mode.
pub(crate) static PV_INT_CFG: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Encoder atomic_checks whose odd-h fixup (vc4_hdmi.c:1793-1796) changed
/// the adjusted mode and passed, since insmod: one per checked commit of a
/// DBLCLK interlaced mode with an odd porch or sync (VIC 6/7, 21/22, …).
pub(crate) static ODDH_FIX: AtomicU32 = AtomicU32::new(0);

/// Encoder atomic_checks the odd-timing check refused with `-EINVAL`
/// (vc4_hdmi.c:1799-1802), since module load. Not logged, as upstream.
pub(crate) static ODDH_EINVAL: AtomicU32 = AtomicU32::new(0);

/// The odd-timing block of `vc4_hdmi_encoder_atomic_check` (vc4_hdmi.c:1783-1803) for
/// `pigra_encoder_atomic_check` (modeset_shim.c), through
/// `pigra_hdmi::mode_set::encoder_check_odd_h` on the instance's variant
/// (`bcm2712_hdmi{0,1}_variant`, :3500-3501, :3528-3529). Writes the fixed
/// `hsync_start` and `hsync_end` back into the adjusted mode, as upstream fixes it in
/// place, and returns 0, or `-EINVAL` when an odd value is left, counted in
/// [`ODDH_EINVAL`].
///
/// # Safety
///
/// `hsync_start` and `hsync_end` must point at writable `u16`s for the call
/// (`&crtc_state->adjusted_mode.hsync_start` / `.hsync_end`, which the caller
/// owns under the commit's modeset locks); null is refused with `-EINVAL`.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_drm_hdmi_encoder_check_odd_h(
    instance: u32,
    hsync_start: *mut u16,
    hsync_end: *mut u16,
    hdisplay: u16,
    htotal: u16,
    flags: u32,
) -> c_int {
    use pigra_hdmi::mode_set::{encoder_check_odd_h, HTimings};
    let variant = match instance {
        0 => &pigra_hdmi::BCM2712_HDMI0_VARIANT,
        1 => &pigra_hdmi::BCM2712_HDMI1_VARIANT,
        _ => {
            pr_warn!("pigra-drm: encoder_check_odd_h rejected instance={}\n", instance);
            return kernel::error::code::EINVAL.to_errno();
        }
    };
    if hsync_start.is_null() || hsync_end.is_null() {
        pr_err!("pigra-drm: encoder_check_odd_h(inst={}) null mode field\n", instance);
        return kernel::error::code::EINVAL.to_errno();
    }
    // SAFETY: both pointers are non-null and, per the contract above, point at
    // the caller's writable adjusted-mode fields for the call.
    let (start, end) = unsafe { (*hsync_start, *hsync_end) };
    let mut h = HTimings {
        hdisplay,
        hsync_start: start,
        hsync_end: end,
        htotal,
    };
    let checked = encoder_check_odd_h(variant, &mut h, flags);
    // SAFETY: as above.
    unsafe {
        *hsync_start = h.hsync_start;
        *hsync_end = h.hsync_end;
    }
    match checked {
        Ok(()) => {
            if (h.hsync_start, h.hsync_end) != (start, end) {
                ODDH_FIX.fetch_add(1, Ordering::Relaxed);
            }
            0
        }
        Err(_) => {
            ODDH_EINVAL.fetch_add(1, Ordering::Relaxed);
            kernel::error::code::EINVAL.to_errno()
        }
    }
}

/// Latch for the one log line of [`INFOFRAME_RAM_OFF`]: upstream's
/// `WARN_ONCE` keeps one `__already_done` flag per call site
/// (include/linux/once_lite.h:11-26), i.e. one splat per module load, not
/// per call and not per HDMI instance.
static INFOFRAME_RAM_OFF_LOGGED: AtomicBool = AtomicBool::new(false);

/// InfoFrame slots stopped by `.clear_infoframe` since module load.
///
/// The helper clears a type only when the old state had it and the new one does not
/// (`write_or_clear_infoframe`, drm_hdmi_state_helper.c:1194-1219), and only at an
/// encoder enable (vc4_hdmi.c:1691-1700). So this moves on a modeset after
/// `HDR_OUTPUT_METADATA` was removed (HDR DRM, type 0x87), or from a 4K HDMI-VIC mode
/// to another mode (HDMI-VS, 0x81), not on a property change without a modeset.
pub(crate) static INFOFRAME_CLEARED: AtomicU32 = AtomicU32::new(0);

/// EDID reads of `pigra_connector_detect_ctx` (modeset_shim.c) from a detect that is
/// not forced, per instance. The connectors are `DRM_CONNECTOR_POLL_HPD`
/// (vc4_hdmi.c:2510), so such a detect is the HPD IRQ thread's
/// `drm_connector_helper_hpd_irq_event` (:2475). Flat without hotplug events; at least
/// one more per connector and plug-in; an unplug reads nothing. Printed in
/// `hdmi{0,1}_regs`.
pub(crate) static HDMI_EDID_READS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// EDID reads of `pigra_connector_detect_ctx` for a forced probe (GETCONNECTOR or an
/// in-kernel client: `drm_helper_probe_single_connector_modes`,
/// drm_probe_helper.c:615), per instance: upstream reads the EDID on every detect
/// (vc4_hdmi.c:384). It is the probe's only read, as `pigra_connector_get_modes` reads
/// none of its own (vc4_hdmi.c:443-463), so on a connected sink this counts the forced
/// probes. The `.force` callback, which replaces the detect when `connector->force` is
/// set (drm_probe_helper.c:594-613), reads an EDID neither counter sees.
pub(crate) static HDMI_EDID_READS_FORCED: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// C-callable: count one EDID read made from `pigra_connector_detect_ctx`.
/// `forced` selects [`HDMI_EDID_READS_FORCED`] over [`HDMI_EDID_READS`].
///
/// # Safety
///
/// FFI-safe: scalar arguments only, touches nothing but the two atomic
/// counter arrays, and a bad `instance` is logged instead of indexed.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_count_edid_read(instance: u32, forced: bool) {
    let counters = if forced {
        &HDMI_EDID_READS_FORCED
    } else {
        &HDMI_EDID_READS
    };
    match counters.get(instance as usize) {
        Some(c) => {
            c.fetch_add(1, Ordering::Relaxed);
        }
        None => pr_warn!("pigra-drm: EDID read counted for bad instance={}\n", instance),
    }
}

/// HPD IRQ thread runs (`pigra_hdmi_hpd_irq_thread`, modeset_shim.c; mirror of
/// `vc4_hdmi_hpd_irq_thread`, vc4_hdmi.c:2467-2478), per instance, `hpd-connected` and
/// `hpd-removed` summed: an unplug and plug-in moves it by at least 2 on that
/// connector. Printed in `hdmi{0,1}_regs`.
pub(crate) static HDMI_HPD_IRQS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Full modesets forced by `pigra_hdmi_reset_link` (modeset_shim.c; mirror of
/// `vc4_hdmi_reset_link`, vc4_hdmi.c:282-361) because the sink's
/// `SCDC_TMDS_CONFIG.SCRAMBLING_ENABLE` disagreed with the active mode after a
/// connected detect (:344, :360): a sink plugged in again, its SCDC reset, while the
/// CRTC stayed active above a 340 MHz TMDS rate.
pub(crate) static HDMI_LINK_RESETS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// C-callable: count one run of the HPD IRQ thread on `instance`.
///
/// # Safety
///
/// FFI-safe: scalar argument only, touches nothing but an atomic counter
/// array, and a bad `instance` is logged instead of indexed.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_count_hpd_irq(instance: u32) {
    match HDMI_HPD_IRQS.get(instance as usize) {
        Some(c) => {
            c.fetch_add(1, Ordering::Relaxed);
        }
        None => pr_warn!("pigra-drm: HPD IRQ counted for bad instance={}\n", instance),
    }
}

/// C-callable: count one SCDC link reset (full modeset) on `instance`.
///
/// # Safety
///
/// FFI-safe: scalar argument only, touches nothing but an atomic counter
/// array, and a bad `instance` is logged instead of indexed.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_count_link_reset(instance: u32) {
    match HDMI_LINK_RESETS.get(instance as usize) {
        Some(c) => {
            c.fetch_add(1, Ordering::Relaxed);
        }
        None => pr_warn!("pigra-drm: link reset counted for bad instance={}\n", instance),
    }
}

/// The two `RAM_PACKET_STATUS` waits of an InfoFrame, `wait_for(…, 100)`
/// (vc4_hdmi.c:628 for the stop, :732 for the start).
const INFOFRAME_WAIT: Delta = Delta::from_millis(100);

/// Errno for a mirror error on the InfoFrame path, as upstream returns for the same
/// condition.
fn infoframe_errno(e: pigra_hdmi::HdmiError) -> c_int {
    use kernel::error::code::{EINVAL, ENOMEM, ETIMEDOUT};
    use pigra_hdmi::HdmiError;

    match e {
        // `len > VC4_HDMI_PACKET_SIZE` (31): -ENOMEM (vc4_hdmi.c:683-685).
        HdmiError::InfoframeTooLong { .. } => ENOMEM.to_errno(),
        // `wait_for()`: -ETIMEDOUT (vc4_hdmi.c:628-629, :732-733).
        HdmiError::TimeoutWaitingForPacketStop
        | HdmiError::TimeoutWaitingForPacketStart => ETIMEDOUT.to_errno(),
        HdmiError::InvalidInfoframeType { .. } => EINVAL.to_errno(),
        // No other variant is produced by the InfoFrame mirror.
        _ => EIO.to_errno(),
    }
}

/// The HDMI core bank (`RAM_PACKET_CONFIG`, `RAM_PACKET_STATUS`) and, with `with_ram`,
/// the packet-RAM bank (`RAM_PACKET_START`) of `instance`, or the errno to return. A
/// clear touches only the core bank (vc4_hdmi.c:609-634), so it does not need the
/// "packet" region.
fn infoframe_banks(
    instance: u32,
    with_ram: bool,
) -> Result<(RawPtrBank, Option<RawPtrBank>), c_int> {
    use crate::driver::{
        HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_RAM_BANK_BASE, HDMI_RAM_BANK_SIZE,
    };
    use kernel::error::code::EINVAL;

    if instance > 1 {
        return Err(EINVAL.to_errno());
    }
    let inst = instance as usize;
    let core_ptr = HDMI_CORE_BANK_BASE[inst].load(Ordering::Acquire);
    if core_ptr.is_null() {
        return Err(ENODEV.to_errno());
    }
    let core_bank = RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[inst].load(Ordering::Acquire));
    if !with_ram {
        return Ok((core_bank, None));
    }
    let ram_ptr = HDMI_RAM_BANK_BASE[inst].load(Ordering::Acquire);
    if ram_ptr.is_null() {
        return Err(ENODEV.to_errno());
    }
    let ram_bank = RawPtrBank::new(ram_ptr, HDMI_RAM_BANK_SIZE[inst].load(Ordering::Acquire));
    Ok((core_bank, Some(ram_bank)))
}

/// `.write_infoframe` backend, the mirror of `vc4_hdmi_write_infoframe`
/// (vc4_hdmi.c:660-740) through `pigra_hdmi::infoframe::write_infoframe`. Contract in
/// modeset_shim.h. Every failure is counted in [`INFOFRAME_ERR`] and logged, as
/// upstream's `drm_err` at :696 and :735. A packet RAM that is off is no failure
/// (:690-692 warns once and writes on): counted in [`INFOFRAME_RAM_OFF`], logged once
/// per module load.
///
/// # Safety
///
/// `buf` must be valid for reads of `len` bytes for the duration of the call. The one
/// caller is `write_infoframe` in drm_hdmi_state_helper.c:1164-1192, which passes a
/// stack buffer of `HDMI_INFOFRAME_SIZE(MAX)` bytes and the packed length.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hdmi_write_infoframe(
    instance: u32,
    type_byte: u8,
    buf: *const u8,
    len: usize,
) -> c_int {
    let rc = if buf.is_null() {
        kernel::error::code::EINVAL.to_errno()
    } else {
        match infoframe_banks(instance, true) {
            Err(errno) => errno,
            Ok((_, None)) => ENODEV.to_errno(),
            Ok((core_bank, Some(ram_bank))) => {
                // SAFETY: non-null, and valid for `len` bytes per the caller
                // contract above; the slice does not outlive this call.
                let payload = unsafe { core::slice::from_raw_parts(buf, len) };
                // The WARN_ONCE of vc4_hdmi.c:690-692: log the first, count all.
                let on_ram_off = || {
                    INFOFRAME_RAM_OFF.fetch_add(1, Ordering::Relaxed);
                    if !INFOFRAME_RAM_OFF_LOGGED.swap(true, Ordering::Relaxed) {
                        pr_warn!(
                            "pigra-drm: packet RAM has to be on to store the packet (inst={} type {:#04x}; vc4_hdmi.c:690 WARN_ONCE, write continues; later ones only counted in INFOFRAME_RAM_OFF)\n",
                            instance,
                            type_byte,
                        );
                    }
                };
                // The stop's read-modify-write and the slot write run under the
                // device's hw_lock (vc4_hdmi.c:622-625, :700-730).
                match pigra_hdmi::infoframe::write_infoframe(
                    &core_bank,
                    &ram_bank,
                    &crate::hdmi_pm::DevHwLock(instance),
                    type_byte,
                    payload,
                    |cond: &mut dyn FnMut() -> bool| wait_for(INFOFRAME_WAIT, cond),
                    on_ram_off,
                ) {
                    Ok(()) => 0,
                    Err(e) => {
                        pr_warn!(
                            "pigra-drm: infoframe type {:#04x} write failed on inst={}: {:?}\n",
                            type_byte,
                            instance,
                            e,
                        );
                        infoframe_errno(e)
                    }
                }
            }
        }
    };
    if rc == 0 {
        INFOFRAME_OK.fetch_add(1, Ordering::Relaxed);
    } else {
        INFOFRAME_ERR.fetch_add(1, Ordering::Relaxed);
    }
    rc
}

/// `.clear_infoframe` backend, the mirror of `vc4_hdmi_clear_infoframe`
/// (vc4_hdmi.c:636-658) through `pigra_hdmi::infoframe::clear_infoframe`. Contract in
/// modeset_shim.h.
///
/// # Safety
///
/// FFI-safe (no pointer arguments). The bank statics are null or mappings that outlive
/// the call: it runs in a commit of the current bind, and PinnedDrop shuts the pipes
/// down before it nulls them and unmaps the banks.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hdmi_clear_infoframe(instance: u32, type_byte: u8) -> c_int {
    let rc = match infoframe_banks(instance, false) {
        Err(errno) => errno,
        Ok((core_bank, _)) => {
            // The stop's read-modify-write under the device's hw_lock
            // (vc4_hdmi.c:622-625).
            match pigra_hdmi::infoframe::clear_infoframe(
                &core_bank,
                &crate::hdmi_pm::DevHwLock(instance),
                type_byte,
                |cond| wait_for(INFOFRAME_WAIT, cond),
            )
            {
                Ok(()) => 0,
                Err(e) => {
                    // vc4_hdmi.c:652-653.
                    pr_err!(
                        "pigra-drm: infoframe type {:#04x} failed to go idle on inst={}: {:?}\n",
                        type_byte,
                        instance,
                        e,
                    );
                    infoframe_errno(e)
                }
            }
        }
    };
    if rc == 0 {
        INFOFRAME_CLEARED.fetch_add(1, Ordering::Relaxed);
    } else {
        INFOFRAME_ERR.fetch_add(1, Ordering::Relaxed);
    }
    rc
}

// ---------------------------------------------------------------------------
// HDMI connector state consumed by `configure_mode`.
// ---------------------------------------------------------------------------
unsafe extern "C" {
    /// See `modeset_shim.h` for the full contract.
    fn pigra_drm_hdmi_output_config(
        instance: core::ffi::c_uint,
        output_bpc: *mut u32,
        output_format: *mut u32,
        colorspace: *mut u32,
        is_limited_range: *mut bool,
        tmds_char_rate: *mut u64,
        is_hdmi: *mut bool,
    ) -> c_int;
}

/// The subset of `drm_connector_state` that vc4 reads on the enable path,
/// already mapped onto the mirror's types.
struct HdmiOutputConfig {
    /// `conn_state->hdmi.tmds_char_rate` (vc4_hdmi.c:1493).
    tmds_char_rate: u64,
    /// `conn_state->hdmi.output_bpc` (vc4_hdmi.c:1719, :1391).
    output_bpc: pigra_hdmi::mode_set::OutputBpc,
    /// `conn_state->hdmi.output_format` (vc4_hdmi.c:1720, :1227).
    output_format: pigra_hdmi::csc::HdmiOutputFormat,
    /// `conn_state->colorspace`, the matrix family (vc4_hdmi.c:1229, :1235).
    colorspace_family: pigra_hdmi::csc::HdmiColorspaceFamily,
    /// `conn_state->hdmi.is_limited_range` (vc4_hdmi.c:1212).
    is_limited_range: bool,
    /// `display->is_hdmi` (vc4_hdmi.c:1639, :1667): EDID-parsed
    /// `connector->display_info.is_hdmi` at the same snapshot.
    is_hdmi: bool,
}

/// Last connector configuration `configure_mode` fetched, per instance, for
/// `hdmi{0,1}_regs`; programmed unless a later step failed (see the log). 0 means
/// "never fetched by this bind" ([`reset_hdmi_output_snapshot`]).
pub(crate) static HDMI_OUTPUT_BPC: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
/// Raw `enum drm_output_color_format` of the last programmed configuration.
pub(crate) static HDMI_OUTPUT_FORMAT: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
/// TMDS character rate (Hz) of the last programmed configuration, also the clock of
/// the HDMI audio ACR values (`hdmi_audio.rs` prepare).
pub(crate) static HDMI_TMDS_CHAR_RATE: [AtomicU64; 2] = [AtomicU64::new(0), AtomicU64::new(0)];

/// Zero the connector snapshot above at the start of a bind.
///
/// Invariant: from `probe` until this bind's first `configure_mode` of an instance,
/// `HDMI_TMDS_CHAR_RATE[instance]` and its two siblings read 0, never a value an
/// earlier bind stored. Upstream keeps the same inputs in `struct vc4_hdmi`
/// (`saved_adjusted_mode`, `output_bpc`, `output_format`, written by
/// `vc4_hdmi_encoder_atomic_mode_set`, vc4_hdmi.c:1717-1720), allocated zeroed on every
/// bind (`drmm_kzalloc`, :3273); these statics survive an unbind, so `probe` zeroes
/// them. The audio `prepare` then reads 0 before the first modeset and refuses instead
/// of programming CTS from the previous bind's mode.
pub(crate) fn reset_hdmi_output_snapshot() {
    for inst in 0..HDMI_TMDS_CHAR_RATE.len() {
        HDMI_OUTPUT_BPC[inst].store(0, Ordering::Relaxed);
        HDMI_OUTPUT_FORMAT[inst].store(0, Ordering::Relaxed);
        HDMI_TMDS_CHAR_RATE[inst].store(0, Ordering::Relaxed);
    }
}

/// Fetch and validate the connector-state snapshot `pigra_pipe_enable` took for
/// `instance`. An error, not a fallback to 8 bpc RGB: that would program a link that
/// disagrees with the AVI InfoFrame the helper sends for the same state.
fn fetch_hdmi_output_config(instance: usize) -> Result<HdmiOutputConfig, Error> {
    use kernel::error::code::EINVAL;

    let mut bpc = 0u32;
    let mut format = 0u32;
    let mut colorspace = 0u32;
    let mut limited = false;
    let mut rate = 0u64;
    let mut is_hdmi = false;
    // SAFETY: six exclusively-borrowed locals of exactly the types the C
    // prototype names; the shim writes each once and keeps no pointer.
    let rc = unsafe {
        pigra_drm_hdmi_output_config(
            instance as core::ffi::c_uint,
            &mut bpc,
            &mut format,
            &mut colorspace,
            &mut limited,
            &mut rate,
            &mut is_hdmi,
        )
    };
    if rc != 0 {
        pr_err!(
            "pigra-drm: configure_mode(inst={}) no HDMI connector state rc={}\n",
            instance,
            rc,
        );
        return Err(Error::from_errno(rc));
    }
    let output_bpc = pigra_hdmi::mode_set::OutputBpc::from_bpc(bpc).map_err(|e| {
        pr_err!("pigra-drm: configure_mode(inst={}) {:?}\n", instance, e);
        EINVAL
    })?;
    let output_format = pigra_hdmi::csc::HdmiOutputFormat::from_drm(format).map_err(|e| {
        pr_err!("pigra-drm: configure_mode(inst={}) {:?}\n", instance, e);
        EINVAL
    })?;
    HDMI_OUTPUT_BPC[instance].store(bpc, Ordering::Relaxed);
    HDMI_OUTPUT_FORMAT[instance].store(format, Ordering::Relaxed);
    HDMI_TMDS_CHAR_RATE[instance].store(rate, Ordering::Relaxed);
    Ok(HdmiOutputConfig {
        tmds_char_rate: rate,
        output_bpc,
        output_format,
        colorspace_family: pigra_hdmi::csc::HdmiColorspaceFamily::from_drm_colorimetry(
            colorspace,
        ),
        is_limited_range: limited,
        is_hdmi,
    })
}

/// Iteration cap for `pigra_hvs::channel::stop_channel`'s wait for the DISABLED mode.
/// The stop completes in microseconds; a timeout is logged and the disable goes on.
/// Upstream reads the mode once (vc4_hvs.c:1599-1601; deviation DEV-145).
const HVS_STOP_MAX_ITERS: u32 = 10_000;

/// Stops HVS channel `channel`: `vc4_hvs_stop_channel` (vc4_hvs.c:1607-1615). A channel
/// that is not DISABLED after it is upstream's `WARN_ON_ONCE` (:1599-1601), and the
/// caller goes on, as upstream's do. Every mirror of `vc4_crtc_disable` calls it.
pub(crate) fn hvs_stop_channel(
    hvs_bank: &impl crate::pigra_asm::MmioBank,
    stepping: pigra_hvs::probe::Stepping,
    channel: usize,
) {
    if let Err(e) =
        pigra_hvs::channel::stop_channel(hvs_bank, stepping, channel, HVS_STOP_MAX_ITERS)
    {
        kernel::do_once_lite! {
            pr_warn!("pigra-drm: HVS stop_channel(ch{}) failed: {:?}\n", channel, e);
            kernel::warn_on!(true);
        }
    }
}

/// The `wait_for` of `vc4_crtc_disable` for `PV_V_CONTROL.VIDEN` (vc4_crtc.c:533).
const VIDEN_WAIT: Delta = Delta::from_millis(1);

/// Clears `PV_V_CONTROL.VIDEN` of pixelvalve `instance` and waits until it reads back
/// as clear (vc4_crtc.c:531-533). A timeout is upstream's `WARN_ONCE` (:534), and the
/// caller goes on: the PV reset that follows is what stops such a PV. Every mirror of
/// `vc4_crtc_disable` calls it. May sleep.
pub(crate) fn pv_disable(pv_bank: &impl crate::pigra_asm::MmioBank, instance: usize) {
    if pigra_pv::runtime::disable(pv_bank, |cond| wait_for(VIDEN_WAIT, cond)).is_err() {
        kernel::do_once_lite! {
            pr_warn!("pigra-drm: PV{}: timeout waiting for !PV_VCONTROL_VIDEN\n", instance);
            kernel::warn_on!(true);
        }
    }
}

/// `mdelay(20)` of `vc4_crtc_disable` between the VIDEN clear and the PV reset
/// (vc4_crtc.c:552), against a pixel stuck in the FIFO between PV and HDMI.
const PV_STUCK_PIXEL_DELAY_MS: u32 = 20;

/// One `udelay(1000)` of `mdelay`'s loop: 20 is above `MAX_UDELAY_MS` (5,
/// include/linux/delay.h:32), so `mdelay(20)` busy-waits 20 times `udelay(1000)`
/// (:46-48). Rust has no `mdelay`, and its `udelay` takes at most `MAX_UDELAY_MS`
/// (rust/kernel/time/delay.rs:69-80).
const MDELAY_STEP: Delta = Delta::from_millis(1);

/// The stuck-pixel guard of `vc4_crtc_disable` (vc4_crtc.c:552), a busy-wait as
/// upstream's: "Timing is fairly sensitive here, so mdelay is the safest approach"
/// (:541-542). Every mirror of `vc4_crtc_disable` calls it: `crtc_disable_inner`,
/// `disable_at_boot` and `configure_mode`'s diagnostic bracket.
pub(crate) fn pv_stuck_pixel_guard() {
    for _ in 0..PV_STUCK_PIXEL_DELAY_MS {
        kernel::time::delay::udelay(MDELAY_STEP);
    }
}

/// Mirror of `require_hvs_enabled` (vc4_crtc.c:506-515), GEN_6 arm (:511-512): a
/// `WARN_ON_ONCE` when `SCALER6_CONTROL.HVS_EN` is clear. Upstream calls it first in
/// `vc4_crtc_atomic_disable` (:655) and `vc4_crtc_atomic_enable` (:689). It only
/// reports, as upstream: stopping a disable would leave the PV scanning.
fn require_hvs_enabled(hvs_bank: &RawPtrBank) {
    if !pigra_hvs::read_control(hvs_bank).hvs_en {
        kernel::do_once_lite! {
            pr_warn!("pigra-drm: SCALER6_CONTROL.HVS_EN clear on a CRTC enable/disable\n");
            kernel::warn_on!(true);
        }
    }
}

/// The `HDMI_ACTIVE` waits of `vc4_hdmi_encoder_post_crtc_enable`, `wait_for(…, 1000)`
/// (vc4_hdmi.c:1674, :1685).
const HDMI_ACTIVE_WAIT: Delta = Delta::from_millis(1000);

// The HDMI runtime-PM references are `crate::hdmi_pm`'s: the output's, from
// `pre_crtc_configure` (vc4_hdmi.c:1504) to `post_crtc_powerdown` (:964), and the
// one-function brackets of `PmRuntimeGuard`. The resume and suspend work (DVP reset,
// CEC block, RAM_PACKET_CONFIG) runs in the HDMI device's runtime callbacks
// (`hdmi_pm.rs`, vc4_hdmi.c:3178-3254).
use crate::hdmi_pm::PmRuntimeGuard;

// ---------------------------------------------------------------------------
// The BVB clock enable is upstream's pair: `clk_prepare_enable(pixel_bvb_clock)` at
// the end of `vc4_hdmi_encoder_pre_crtc_configure`'s clock setup (vc4_hdmi.c:1562) and
// `clk_disable_unprepare` in `vc4_hdmi_encoder_post_crtc_powerdown` (:961). So each
// HDMI holds one BVB reference while its pipe is enabled and none otherwise. HDMI0 and
// HDMI1 name the same firmware clock (`pixel-bvb`, `CLK_IS_CRITICAL`,
// clk-raspberrypi.c:156-160), whose `enable_count` is then 1 (the critical reference)
// plus the lit HDMIs, as with vc4.
// ---------------------------------------------------------------------------

unsafe extern "C" {
    fn pigra_foreign_clk_prepare_enable(clk: *mut core::ffi::c_void) -> c_int;
    fn pigra_foreign_clk_disable_unprepare(clk: *mut core::ffi::c_void);
}

/// Whether HDMI `instance` holds its BVB enable: set by [`bvb_enable`], cleared by
/// [`bvb_disable`] and at the bind's edges ([`bvb_close_open_pairs`]). It is set only
/// while that pipe is enabled; a disable whose enable failed or never ran drops nothing
/// (deviation DEV-108: vc4_hdmi.c:961 is unconditional).
static BVB_ENABLED: [AtomicBool; 2] = [AtomicBool::new(false), AtomicBool::new(false)];

/// `clk_prepare_enable(vc4_hdmi->pixel_bvb_clock)` (vc4_hdmi.c:1562), with upstream's
/// error line (:1563-1566). May sleep, so callers hold no `Devres::try_access` guard
/// (an RCU read section); `configure_mode_inner` reaches its banks through
/// `RawPtrBank`.
fn bvb_enable(instance: usize, bvb_clk: *mut core::ffi::c_void) -> Result<(), Error> {
    let flag = BVB_ENABLED.get(instance).ok_or(kernel::error::code::EINVAL)?;
    if flag.load(Ordering::Acquire) {
        // DRM enables only a disabled CRTC, and every disable closes the pair
        // (`crtc_disable_inner`), so this is a broken invariant: report it and keep the
        // one reference.
        pr_err!(
            "pigra-drm: HDMI{} bvb enable with its pair already open — not taking a second reference\n",
            instance,
        );
        return Ok(());
    }
    // SAFETY: callers pass the non-null `HDMI_BVB_CLK[instance]`, whose `ForeignClk`
    // the driver data owns: PinnedDrop shuts the pipes down and closes the hooks' gate
    // before it nulls the static, and only then does the clock go.
    let rc = unsafe { pigra_foreign_clk_prepare_enable(bvb_clk) };
    if rc < 0 {
        pr_err!("pigra-drm: HDMI{} failed to turn on pixel bvb clock: {}\n", instance, rc);
        return Err(Error::from_errno(rc));
    }
    flag.store(true, Ordering::Release);
    Ok(())
}

/// `clk_disable_unprepare(vc4_hdmi->pixel_bvb_clock)` (vc4_hdmi.c:961), only when
/// [`bvb_enable`] opened this HDMI's pair (deviation DEV-108). May sleep.
fn bvb_disable(instance: usize, bvb_clk: *mut core::ffi::c_void) {
    let Some(flag) = BVB_ENABLED.get(instance) else {
        pr_err!("pigra-drm: bvb disable for bad instance={}\n", instance);
        return;
    };
    if !flag.swap(false, Ordering::AcqRel) {
        // Upstream would drop a reference it does not hold here (a clock core
        // "already disabled" warning, or the other HDMI's reference on the shared
        // clock).
        pr_warn!(
            "pigra-drm: HDMI{} post_crtc_powerdown: no bvb enable to drop (its enable failed or never ran)\n",
            instance,
        );
        return;
    }
    // SAFETY: as in `bvb_enable`; the pair was opened on this same pointer, as the
    // static changes only at probe and unbind.
    unsafe { pigra_foreign_clk_disable_unprepare(bvb_clk) };
}

/// Ends the state of [`BVB_ENABLED`] with the bind. `PinnedDrop` calls it with
/// `clocks_live = true` after `drm_atomic_helper_shutdown` and `pigra_drm_hw_kill`,
/// before it nulls `HDMI_BVB_CLK`: a pair still open there (a `crtc_disable_inner` that
/// stopped before its powerdown) is dropped, so the clock's count is balanced across an
/// unbind. The failed-probe unwind (`reset_probe_statics`) calls it with `false`: its
/// clocks are already put, so a pair open there is only forgotten, and logged.
pub(crate) fn bvb_close_open_pairs(clocks_live: bool) {
    use crate::driver::HDMI_BVB_CLK;

    for (inst, flag) in BVB_ENABLED.iter().enumerate().rev() {
        if !flag.swap(false, Ordering::AcqRel) {
            continue;
        }
        let clk = HDMI_BVB_CLK[inst].load(Ordering::Acquire);
        if clocks_live && !clk.is_null() {
            pr_warn!("pigra-drm: HDMI{} bvb enable still held at unbind — dropped\n", inst);
            // SAFETY: PinnedDrop still owns the `ForeignClk` behind `clk`.
            unsafe { pigra_foreign_clk_disable_unprepare(clk) };
        } else {
            pr_err!(
                "pigra-drm: HDMI{} bvb enable still held at a failed probe — clock already put, reference left\n",
                inst,
            );
        }
    }
}

fn configure_mode_inner(
    hdisplay: u32,
    htotal: u32,
    hsync_start: u32,
    hsync_end: u32,
    vdisplay: u32,
    vtotal: u32,
    vsync_start: u32,
    vsync_end: u32,
    hvs_hdisplay: u32,
    hvs_vdisplay: u32,
    pixel_clock_khz: u32,
    flags: u32,
    instance: usize,
    colour: &pigra_hvs::colour::Colour<'_>,
) -> Result<(), Error> {
    use crate::driver::{
        HDMI_BVB_CLK, HDMI_CORE_BANK_BASE,
        HDMI_CORE_BANK_SIZE, HDMI_CSC_BANK_BASE, HDMI_CSC_BANK_SIZE,
        HDMI_DVP_BANK_BASE, HDMI_DVP_BANK_SIZE, HDMI_HD_BANK_BASE,
        HDMI_HD_BANK_SIZE, HDMI_HSM_CLK, HDMI_PHY_BANK_BASE,
        HDMI_PHY_BANK_SIZE, HDMI_RM_BANK_BASE, HDMI_RM_BANK_SIZE, HVS_BANK_BASE,
    };
    use crate::irq_handler::{PV_BANK_BASE, PV_BANK_SIZE};
    use crate::pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT, HdRegLayout};

    // A head without an HDMI device has no runtime PM, so nothing would turn its HSM
    // on: refuse its modeset. vc4 has no such head at all (deviation DEV-73, deviation
    // DEV-100). `pigra_encoder_atomic_check` has refused such a commit already, so
    // this only keeps the registers safe.
    if !crate::hdmi_pm::has_device(instance) {
        pr_err!("pigra-drm: configure_mode(inst={}) refused: HDMI{} has no device (no runtime PM)\n", instance, instance);
        return Err(ENODEV);
    }

    // HDMI0 and HDMI1 differ in the "hd" block only (vc4_hdmi_regs.h,
    // `vc6_hdmi_hdmi0_fields` and `vc6_hdmi_hdmi1_fields`: vid_ctl 0x44 and 0x48,
    // frame_count 0x60 and 0x64, mai_* 0x10-0x20 and 0x30-0x40). With the wrong layout
    // VID_CTL goes to the other controller without an error.
    let hd_layout: &HdRegLayout = match instance {
        0 => &HD0_LAYOUT,
        1 => &HD1_LAYOUT,
        _ => return Err(kernel::error::code::EINVAL),
    };

    use pigra_hdmi::csc::{self, CscInputs};
    use pigra_hdmi::mode_set::{self, PixelRep, TimingInputs};
    use pigra_hdmi::phy::{Vc6PhyChannel, Vc6PhyInitInputs};
    use pigra_hdmi::runtime::{self as hdmi_runtime, PostEnableInputs};
    use pigra_hvs::channel as hvs_channel;
    use pigra_hvs::channel::ChannelInitParams;
    use pigra_pv::runtime as pv_runtime;
    use pigra_pv::timing::{
        config_pv, ClockSelect, PvMode, PvTimingInputs, BCM2712_PV_PPC, BCM2712_PV_PPC_INT,
    };
    use pigra_pv::PvFormat;

    // The clocks reach this callback as the raw pointers of the module statics, not as
    // `ForeignClk` handles, so the FFI functions are called directly.
    #[allow(dead_code)]
    unsafe extern "C" {
        fn pigra_foreign_clk_set_min_rate(
            clk: *mut core::ffi::c_void,
            rate: core::ffi::c_ulong,
        ) -> core::ffi::c_int;
        fn pigra_foreign_clk_get_rate(clk: *mut core::ffi::c_void) -> core::ffi::c_ulong;
        /// hdmi_cec_shim.c: `vc4_hdmi_cec_update_clk_div` under the instance's CEC
        /// `hw_lock`; no-op when no adapter is live.
        fn pigra_drm_hdmi_cec_clk_changed(instance: u32);
    }

    // `inst=` first, so that scripts select the head by instance, not by mode size.
    pr_verbose!(
        "pigra-drm: configure_mode start inst={} hdisp={} vdisp={} pclk_khz={} flags={:#x}\n",
        instance,
        hdisplay,
        vdisplay,
        pixel_clock_khz,
        flags,
    );

    // 1. Load the banks and clocks of the instance. ENODEV if any is null: its DT node
    //    is absent, or PinnedDrop has cleared them.
    let hvs_ptr = HVS_BANK_BASE.load(Ordering::Acquire);
    let core_ptr = HDMI_CORE_BANK_BASE[instance].load(Ordering::Acquire);
    let dvp_ptr = HDMI_DVP_BANK_BASE[instance].load(Ordering::Acquire);
    let hd_ptr = HDMI_HD_BANK_BASE[instance].load(Ordering::Acquire);
    let phy_ptr = HDMI_PHY_BANK_BASE[instance].load(Ordering::Acquire);
    let rm_ptr = HDMI_RM_BANK_BASE[instance].load(Ordering::Acquire);
    let csc_ptr = HDMI_CSC_BANK_BASE[instance].load(Ordering::Acquire);
    let pv_ptr = PV_BANK_BASE[instance].load(Ordering::Acquire);
    let hsm_clk = HDMI_HSM_CLK[instance].load(Ordering::Acquire);
    let bvb_clk = HDMI_BVB_CLK[instance].load(Ordering::Acquire);
    if hvs_ptr.is_null()
        || core_ptr.is_null()
        || dvp_ptr.is_null()
        || hd_ptr.is_null()
        || phy_ptr.is_null()
        || rm_ptr.is_null()
        || csc_ptr.is_null()
        || pv_ptr.is_null()
        || hsm_clk.is_null()
        || bvb_clk.is_null()
    {
        pr_warn!(
            "pigra-drm: configure_mode(inst={}) missing bank/clk pointer (firmware-handoff incomplete)\n",
            instance,
        );
        return Err(ENODEV);
    }

    // Each bank carries the mapped size probe published beside its base
    // (`ForeignBank::size_for_irq`, `HVS_IOMEM_SIZE` for the HVS), so `RawPtrBank` can
    // check every access.
    let hvs_bank = RawPtrBank::new(hvs_ptr, crate::banks::HVS_IOMEM_SIZE);
    let core_bank = RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[instance].load(Ordering::Acquire));
    let dvp_bank = RawPtrBank::new(dvp_ptr, HDMI_DVP_BANK_SIZE[instance].load(Ordering::Acquire));
    let hd_bank = RawPtrBank::new(hd_ptr, HDMI_HD_BANK_SIZE[instance].load(Ordering::Acquire));
    let phy_bank = RawPtrBank::new(phy_ptr, HDMI_PHY_BANK_SIZE[instance].load(Ordering::Acquire));
    let rm_bank = RawPtrBank::new(rm_ptr, HDMI_RM_BANK_SIZE[instance].load(Ordering::Acquire));
    let csc_bank = RawPtrBank::new(csc_ptr, HDMI_CSC_BANK_SIZE[instance].load(Ordering::Acquire));
    let pv_bank = RawPtrBank::new(pv_ptr, PV_BANK_SIZE[instance].load(Ordering::Acquire));

    // HVS stepping, detected once at probe by `pigra_hvs::probe::detect_stepping` (the
    // `SCALER6_VERSION` read of `vc4_hvs_bind`, vc4_hvs.c:2691-2696) and kept in
    // `HVS_STEPPING_RAW`. Upstream selects every per-channel HVS register by
    // `vc4->gen`: `SCALER6_DISPX_CTRL0(x)` (vc4_regs.h:581-583) has base 0x30 and stride
    // 0x20 on C0, base 0x100 and stride 0x40 on D0 (:580, :646, :725, :748), and the
    // windows do not overlap, so the wrong stepping writes foreign registers. Probe
    // publishes it before any modeset, so an unset value is an error, not a race.
    let stepping = crate::plane_update::load_stepping().map_err(|_| {
        pr_err!("pigra-drm: configure_mode: HVS stepping unknown (probe incomplete)\n");
        EIO
    })?;

    // Instance N drives HVS channel N. vc4 picks the channel at each atomic_check in
    // `vc4_pv_muxing_atomic_check` (vc4_kms.c:963-1086): the lowest free bit of the
    // CRTC's `hvs_available_channels` (:1066-1072). On BCM2712 each pixelvalve offers
    // exactly one, `BIT(0)` for PV0 and `BIT(1)` for PV1 (vc4_crtc.c:1335, :1349), so
    // vc4's choice is the same.
    //
    // Not named `channel`, which would shadow the module alias above.
    let channel_idx: usize = instance;

    // 2. Clock rates. The TMDS character rate is the one
    //    drm_atomic_helper_connector_hdmi_check chose for the negotiated bpc and format
    //    (`conn_state->hdmi.tmds_char_rate`, vc4_hdmi.c:1493). Fetched before any
    //    hardware write, so that a missing state ends the modeset with nothing touched.
    let out_cfg = fetch_hdmi_output_config(instance)?;
    let tmds_rate = out_cfg.tmds_char_rate;
    // vc4_hdmi.c:1549-1554 and :1526-1528.
    let bvb_rate = pigra_hdmi::clocks::bvb_min_rate_hz(tmds_rate);
    let hsm_rate = pigra_hdmi::clocks::hsm_min_rate_hz(tmds_rate);
    pr_verbose!(
        "pigra-drm: configure_mode rates tmds={}Hz bvb_min={}Hz hsm_min={}Hz bpc={:?} fmt={:?} limited={}\n",
        tmds_rate,
        bvb_rate,
        hsm_rate,
        out_cfg.output_bpc,
        out_cfg.output_format,
        out_cfg.is_limited_range,
    );

    // First in `vc4_crtc_atomic_enable` (vc4_crtc.c:689); `crtc_disable_inner` runs it
    // for `vc4_crtc_atomic_disable` (:655).
    require_hvs_enabled(&hvs_bank);

    // 3. No disable here: `vc4_crtc_atomic_enable` (vc4_crtc.c:672-718) runs no
    //    `vc4_crtc_disable`. That runs in `crtc_disable_inner` (`.atomic_disable`,
    //    :660) and, for a pipe the firmware left scanning, in `disable_at_boot.rs`
    //    (:616). Only the diagnostic knob brings it back.
    if PIGRA_DRM_ABLATE_ENABLE_DISABLE_BRACKET {
        // The bracket writes HDMI registers with the pipe off, i.e. with no output
        // reference, so it takes the one `vc4_crtc_disable_at_boot` takes for the same
        // writes (vc4_crtc.c:612) and drops it at its end.
        let _ablation_pm = boot_hdmi_pm_get(instance)?;
        // `vc4_crtc_disable` (vc4_crtc.c:517-566) in upstream's order, which is also
        // `crtc_disable_inner`'s: D2 VIDEN off (:531-534), D2b mdelay(20) (:552), D1
        // HDMI post_crtc_disable (:554-555), D3 PV reset (:557), D0 HVS stop (:558), D4
        // HDMI post_crtc_powerdown (:560-561). The log lines print in this order.

        // Step D2: clear VIDEN (vc4_crtc.c:531-534).
        pr_verbose!("pigra-drm: configure_mode step D2 pv::disable\n");
        pv_disable(&pv_bank, instance);

        // Step D2b: the delay between the VIDEN clear and the PV reset, vc4_crtc.c:552.
        pv_stuck_pixel_guard();

        // Step D1: HDMI post_crtc_disable (vc4_crtc.c:554-555, vc4_hdmi.c:890-934):
        // RAM_PACKET_CONFIG = ENABLE, VID_CTL |= CLRRGB, VID_CTL |= BLANKPIX.
        pr_verbose!("pigra-drm: configure_mode step D1 hdmi post_crtc_disable\n");
        // With its mdelay(1) (vc4_hdmi.c:916).
        hdmi_post_crtc_disable(instance, &core_bank, &hd_bank, hd_layout);

        // Step D3: PV reset, EN clear and FIFO_CLR (vc4_crtc.c:557, :354-355).
        pr_verbose!("pigra-drm: configure_mode step D3 pv::reset::pixelvalve_reset\n");
        pigra_pv::reset::pixelvalve_reset(&pv_bank);

        // Step D0: HVS stop (vc4_crtc.c:558, vc4_hvs_stop_channel, vc4_hvs.c:1607-1615,
        // __vc6_hvs_stop_channel, :1579-1605).
        pr_verbose!("pigra-drm: configure_mode step D0 hvs stop_channel\n");
        hvs_stop_channel(&hvs_bank, stepping, channel_idx);

        // Step D4: BLANKPIX, PHY off, BVB rate floor to 0 (post_crtc_powerdown,
        // vc4_hdmi.c:936-970). Its put is `_ablation_pm`'s drop.
        pr_verbose!("pigra-drm: configure_mode step D4 hdmi post_crtc_powerdown_blank + vc6_disable + bvb floor 0\n");
        hdmi_runtime::post_crtc_powerdown(&hd_bank, hd_layout, &phy_bank, || {
            hdmi_disable_scrambling(instance)
        });
        // `RAM_PACKET_CONFIG = 0` is the runtime suspend's (vc4_hdmi.c:3184,
        // `hdmi_pm.rs`), which does not run while this bracket holds its reference.
        // SAFETY: bvb_clk is non-null (checked above), and the driver data owns its
        // `ForeignClk`: PinnedDrop shuts the pipes down and closes the hooks' gate, in
        // which this callback runs, before the clock goes.
        let rc = unsafe { pigra_foreign_clk_set_min_rate(bvb_clk, 0) };
        if rc < 0 {
            pr_warn!("pigra-drm: bvb set_min_rate(0) rc={}\n", rc);
        }
        // No BVB disable here: the enable path starts from a disabled pipe, whose pair
        // `crtc_disable_inner` already closed; step E1 below opens it.
    }

    // 5. The enable, in the order of vc4_crtc_atomic_enable (vc4_crtc.c:672-718): HVS,
    //    pre_crtc_configure (clocks, PHY, timings), config_pv, PV_CONTROL.EN,
    //    pre_crtc_enable (CSC, HDMI FIFO_CTL), PV_V_CONTROL.VIDEN, post_crtc_enable
    //    (with recenter_fifo).

    // Step R0: HVS channel init, vc4_hvs_atomic_enable (vc4_crtc.c:696), before
    // pre_crtc_configure (:698-699: runtime-PM get, clock rates, BVB, PHY).
    pr_verbose!(
        "pigra-drm: configure_mode step R0 hvs init_channel stepping={:?}\n",
        stepping,
    );
    let interlaced = (flags & DRM_MODE_FLAG_INTERLACE) != 0;
    // Mark the window of the CTRL1 read-modify-write (vc4_hvs.c:1527-1530, inside
    // `init_channel`), so that the EOF handler can count an overlap with its own
    // (`plane_update::CTRL1_RMW_OVERLAP`). Both run under the HVS register lock
    // (deviation DEV-133), so the count stays 0.
    crate::crtc_colour::hvs_rmw_locked(|| {
        let rmw_open = crate::plane_update::CTRL1_MODESET_RMW_OPEN.get(channel_idx);
        if let Some(open) = rmw_open {
            open.store(true, Ordering::Release);
        }
        let init = hvs_channel::init_channel(
            &hvs_bank,
            stepping,
            channel_idx,
            ChannelInitParams {
                interlace: interlaced,
                // The full frame of `drm_mode_get_hv_timing` (vc4_hvs.c:1523), not
                // `crtc_vdisplay`, which is one field of an interlaced mode.
                hdisplay: hvs_hdisplay as u16,
                vdisplay: hvs_vdisplay as u16,
                oneshot: false,
            },
        );
        if let Some(open) = rmw_open {
            open.store(false, Ordering::Release);
        }
        init
    })
    .map_err(|_| EIO)?;
    // vc4_hvs.c:1540, the end of vc6_hvs_init_channel. The flush of a modeset leaves
    // the colour to this call, so it also turns off what the previous mode had on.
    crate::crtc_colour::update(&hvs_bank, stepping, channel_idx, colour).map_err(|_| EIO)?;

    // Step R0b: the 6 plane-CSC slots of the HVS (BT.601, 709, 2020, each limited and
    // full range), per stepping as vc4_hvs.c:2526-2564. Upstream loads them once in
    // vc6_hvs_hw_init at bind; here the bind writes them only when it found the HVS
    // disabled (deviation DEV-96), and the firmware leaves the slots zero, which would
    // turn every YUV plane black. The writes are constant, so repeating them at every
    // modeset is safe. `SCALER6_CONTROL` (:2517-2520) is not written here: see
    // `init::set_arbiter_priority_max`.
    pr_verbose!(
        "pigra-drm: configure_mode step R0b hvs program_csc_matrices ({:?})\n",
        stepping,
    );
    pigra_hvs::init::program_csc_matrices(&hvs_bank, stepping);

    // Steps E0 and E1: `vc4_hdmi_encoder_pre_crtc_configure` (vc4_crtc.c:698-699,
    // vc4_hdmi.c:1484-1600). Its runtime-PM get (:1504) resumes the HDMI device when no
    // reference is held (HSM and audio on, DVP reset, CEC block, RAM_PACKET_CONFIG on:
    // `hdmi_pm.rs`, :3195-3254) and stays the output's reference until
    // `post_crtc_powerdown` (:964). An error of the clock steps puts it again (:1594);
    // a later error leaves it to the disable.
    pr_verbose!("pigra-drm: configure_mode step E0 pre_crtc_configure runtime-PM get (inst={})\n", instance);
    // Upstream's hooks return nothing and the PV is programmed all the same
    // (deviation DEV-142).
    crate::hdmi_pm::output_get(instance)?;
    let pre_crtc_configure_clocks = || -> Result<(), Error> {
        // SAFETY: hsm_clk and bvb_clk are non-null (checked above), and the driver data
        // owns their `ForeignClk`s: PinnedDrop shuts the pipes down and closes the
        // hooks' gate, in which this callback runs, before the clocks go.
        unsafe {
            // 4. The new rates (vc4_hdmi.c:1526-1562), ending in the BVB enable that
            // `crtc_disable_inner` undoes (:961). A rate the clock refuses is an error:
            // `mode_valid` already rejects modes above the 600 MHz TMDS limit (:3491),
            // and going on would leave the pipeline with wrong clocks.
            let rc = pigra_foreign_clk_set_min_rate(hsm_clk, hsm_rate as core::ffi::c_ulong);
            if rc < 0 {
                pr_err!(
                    "pigra-drm: hsm set_min_rate({} Hz) failed rc={} (mode exceeds HSM capability)\n",
                    hsm_rate,
                    rc,
                );
                return Err(Error::from_errno(rc));
            }
            // `vc4_hdmi_cec_update_clk_div` after the HSM rate and before the BVB rate
            // (vc4_hdmi.c:1547, :1549-1556). `instance` is 0 or 1 (checked above).
            pigra_drm_hdmi_cec_clk_changed(instance as u32);
            let rc = pigra_foreign_clk_set_min_rate(bvb_clk, bvb_rate as core::ffi::c_ulong);
            if rc < 0 {
                pr_err!(
                    "pigra-drm: bvb set_min_rate({} Hz) failed rc={} (mode exceeds BVB capability)\n",
                    bvb_rate,
                    rc,
                );
                return Err(Error::from_errno(rc));
            }
        }
        pr_verbose!("pigra-drm: configure_mode step E1 set rates + bvb enable\n");
        bvb_enable(instance, bvb_clk)
    };
    if let Err(e) = pre_crtc_configure_clocks() {
        // vc4_hdmi.c:1594, `err_put_runtime_pm`.
        crate::hdmi_pm::output_put(instance);
        return Err(e);
    }

    // vc4_hdmi.c:1568-1571.
    pr_verbose!("pigra-drm: configure_mode step R1 vc6_init phy\n");
    let lane_mapping = [
        Vc6PhyChannel::Lane0,
        Vc6PhyChannel::Lane1,
        Vc6PhyChannel::Lane2,
        Vc6PhyChannel::Clock,
    ];
    // Scrambling first, so that the sink knows the clock ratio before the PHY drives
    // the clock.
    hdmi_runtime::pre_crtc_configure_phy(
        &phy_bank,
        &rm_bank,
        &Vc6PhyInitInputs {
            tmds_rate,
            lane_mapping,
        },
        || {
            // SAFETY: scalar argument, bounds-checked by the C side; the runtime-PM
            // reference taken above clocks the HDMI core. No `try_access` guard (an RCU
            // read section) is held, so the DDC transfers may sleep.
            unsafe { pigra_drm_hdmi_enable_scrambling(instance as u32) }
        },
    )
    .map_err(|e| {
        // deviation DEV-130: upstream's PHY init is void and programs whatever VCO it
        // computes (vc4_hdmi_phy.c:608-628, :954-968); the mirror refuses a TMDS rate
        // with no VCO in 8-12 GHz before its first write. No mode that passed
        // mode_valid (at most 600 MHz, vc4_hdmi.c:1732-1733) gets here.
        pr_err!(
            "pigra-drm: hdmi{} PHY init refused TMDS rate {} Hz: {:?}\n",
            instance,
            tmds_rate,
            e
        );
        EIO
    })?;

    // Step R1b: MANUAL_FORMAT and IGNORE_VSYNC_PREDICTS of the scheduler
    // (vc4_hdmi.c:1575-1578). In automatic mode the scheduler ignores the timing
    // registers written next.
    pr_verbose!("pigra-drm: configure_mode step R1b scheduler MANUAL_FORMAT\n");
    hdmi_runtime::scheduler_set_manual(&core_bank);

    // vc4_hdmi.c:1582-1583, the end of pre_crtc_configure.
    pr_verbose!("pigra-drm: configure_mode step R2 set_timings\n");
    let hsync_pos = (flags & DRM_MODE_FLAG_PHSYNC) != 0;
    let vsync_pos = (flags & DRM_MODE_FLAG_PVSYNC) != 0;
    mode_set::set_timings(
        &core_bank,
        &dvp_bank,
        &TimingInputs {
            hdisplay,
            htotal,
            hsync_start,
            hsync_end,
            vdisplay,
            vtotal,
            vsync_start,
            vsync_end,
            hsync_pos,
            vsync_pos,
            interlaced,
            // 2 for a DBLCLK mode (vc4_hdmi.c:1343); the PV below stays at 1 for an
            // HDMI encoder (vc4_crtc.c:373).
            pixel_rep: PixelRep::from_mode_flags(flags),
            // state->hdmi.output_bpc and output_format (vc4_hdmi.c:1391, :1408).
            output_bpc: out_cfg.output_bpc,
            output_format: out_cfg.output_format,
        },
    );

    // vc4_crtc.c:701, vc4_crtc_config_pv: PV reset, timings, PV_CONTROL.
    pr_verbose!("pigra-drm: configure_mode step R3 config_pv\n");
    // u32 to u16: DRM mode timings are u16.
    config_pv(
        &pv_bank,
        &PvTimingInputs {
            mode: PvMode {
                hdisplay: hdisplay as u16,
                htotal: htotal as u16,
                hsync_start: hsync_start as u16,
                hsync_end: hsync_end as u16,
                vdisplay: vdisplay as u16,
                vtotal: vtotal as u16,
                vsync_start: vsync_start as u16,
                vsync_end: vsync_end as u16,
                // The one flag HVS (step R0), HDMI (step R2) and PV
                // (vc4_crtc.c:414-455) share.
                interlace: interlaced,
                pixel_rep: 1,
                // vc4_crtc.c:379-381 with `bcm2712_pv{0,1}_data` (:1339-1340,
                // :1353-1354): 1 progressive, 2 interlaced.
                ppc: BCM2712_PV_PPC,
                ppc_int: BCM2712_PV_PPC_INT,
            },
            format: PvFormat::Format24,
            // `clock_select` is the encoder's index in `pv_data->encoder_types`
            // (vc4_crtc.c:1390-1392), and PV0 and PV1 list HDMI0 and HDMI1 at index 0
            // (:1341-1343, :1355-1357): slot 0. vc4 leaves PV_CONTROL[3:2] = 0 on a
            // BCM2712.
            clock_select: ClockSelect::Dsi,
            fifo_depth: PV0_FIFO_DEPTH,
        },
    )
    .map_err(|e| {
        pr_err!("pigra-drm: configure_mode(inst={}) config_pv {:?}\n", instance, e);
        EIO
    })?;
    if interlaced {
        // The interlace arm ran for this instance.
        PV_INT_CFG[instance].fetch_add(1, Ordering::Relaxed);
    }

    // Step R4: PV_CONTROL.EN, right after `vc4_crtc_config_pv` (vc4_crtc.c:703). The
    // encoder's `pre_crtc_enable` (:705-706, R5 and R6) runs before
    // PV_V_CONTROL.VIDEN (:711-712, R6b), so the PV starts video only after the HDMI
    // CSC and FIFO_CTL are programmed.
    pr_verbose!(
        "pigra-drm: configure_mode step R4 pv::enable_output (after config_pv) (inst={})\n",
        instance,
    );
    pv_runtime::enable_output(&pv_bank);

    // Step R5: CSC setup, first in pre_crtc_enable (vc4_hdmi.c:1619-1620): the HDMI
    // colour matrix and the VEC interface for the output format. Without it HDMI keeps
    // a YUV matrix and the monitor shows wrong colours.
    pr_verbose!(
        "pigra-drm: configure_mode step R5 csc::setup (pre-encoder, before HDMI FIFO_CTL) (inst={})\n",
        instance,
    );
    csc::setup(
        &csc_bank,
        &dvp_bank,
        &CscInputs {
            // state->hdmi.output_format, ->colorspace and ->hdmi.is_limited_range
            // (vc4_hdmi.c:1207-1255). The helper puts the same range into the AVI
            // InfoFrame's Q field, so link and InfoFrame agree.
            output_format: out_cfg.output_format,
            colorspace_family: out_cfg.colorspace_family,
            is_limited_range: out_cfg.is_limited_range,
        },
    );

    // Step R6: HDMI FIFO_CTL = MASTER_SLAVE_N, the end of pre_crtc_enable
    // (vc4_hdmi.c:1623).
    pr_verbose!(
        "pigra-drm: configure_mode step R6 hdmi fifo_set_master_slave_n (pre_crtc_enable) (inst={})\n",
        instance,
    );
    hdmi_runtime::fifo_set_master_slave_n(&core_bank);

    // Step R6b: PV_V_CONTROL.VIDEN (vc4_crtc.c:711-712), between the encoder's
    // `pre_crtc_enable` and `post_crtc_enable` (:714-715).
    pr_verbose!(
        "pigra-drm: configure_mode step R6b pv::enable_video (after pre_crtc_enable) (inst={})\n",
        instance,
    );
    pv_runtime::enable_video(&pv_bank);

    // Step R7: post_crtc_enable (vc4_hdmi.c:1651-1689): VID_CTL, SCHEDULER_CONTROL,
    // the HDMI_ACTIVE wait. A missed HDMI_ACTIVE is a warning upstream (:1676, :1687),
    // and the FIFO recenter runs all the same (:1702).
    pr_verbose!("pigra-drm: configure_mode step R7 hdmi post_crtc_enable (inst={})\n", instance);
    if let Err(e) = hdmi_runtime::post_crtc_enable(
        &core_bank,
        &hd_bank,
        hd_layout,
        &PostEnableInputs {
            hsync_pos,
            vsync_pos,
            // `display->is_hdmi` (vc4_hdmi.c:1639, :1667): the EDID-parsed
            // `connector->display_info.is_hdmi`, taken with the connector state.
            is_hdmi: out_cfg.is_hdmi,
        },
        |cond| wait_for(HDMI_ACTIVE_WAIT, cond),
    ) {
        pr_warn!("pigra-drm: HDMI{} post_crtc_enable: {:?}, going on\n", instance, e);
    }

    // The InfoFrames (vc4_hdmi.c:1699) are written by `pigra_encoder_atomic_enable`
    // (modeset_shim.c), the first enable hook that is handed the atomic commit, through
    // `pigra_drm_hdmi_write_infoframe` above. See the deviation note there.

    // Step R8: recenter_fifo at the end of post_crtc_enable, after HDMI_ACTIVE
    // (vc4_hdmi.c:1702). A timeout is a warning upstream (:1478).
    pr_verbose!(
        "pigra-drm: configure_mode step R8 recenter_fifo (after HDMI active) (inst={})\n",
        instance,
    );
    if let Err(e) = mode_set::recenter_fifo(
        &core_bank,
        || fsleep(RECENTER_SETTLE),
        |cond| wait_for(RECENTER_WAIT, cond),
    ) {
        pr_warn!("pigra-drm: HDMI{} recenter_fifo: {:?}, going on\n", instance, e);
    }

    // No `PV_INTEN` or `PV_INTSTAT` write here, as `vc4_crtc_atomic_enable` makes none:
    // the bind pair (vc4_crtc.c:1550-1551) is probe's (`irq_handler::pv_bind_clear`),
    // and `PV_INTEN = VFP_START` comes only from `.enable_vblank` (:824), once a vblank
    // reference is taken.

    // `inst=` in R4 to R8 and here: two CRTC enables may overlap (deviation DEV-22), and
    // the log must still assign each step to its CRTC.
    pr_verbose!("pigra-drm: configure_mode DONE inst={}\n", instance);

    Ok(())
}

/// C-callable CRTC disable, called from `pigra_pipe_disable` (modeset_shim.c) right
/// after `drm_crtc_vblank_off`: `vc4_crtc_atomic_disable` (vc4_crtc.c:643-670).
/// Returns 0 or a negative errno. `instance` selects HDMI, PV and HVS channel
/// (`configure_mode_inner`).
///
/// # Safety
///
/// FFI-safe (no pointer arguments). The bank statics are null or mappings that outlive
/// the call: at unbind `drm_atomic_helper_shutdown` and `pigra_drm_hw_kill` (PinnedDrop
/// in driver.rs) run before any of them is nulled.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_crtc_disable(instance: u32) -> c_int {
    if instance > 1 {
        pr_warn!("pigra-drm: crtc_disable rejected instance={}\n", instance);
        return kernel::error::code::EINVAL.to_errno();
    }
    // `hvs_load=` must not count a dark head. HVS channel = instance (`channel_idx` in
    // `configure_mode_inner`).
    crate::plane_update::clear_committed_load(instance as usize);
    match crtc_disable_inner(instance as usize) {
        Ok(()) => 0,
        Err(e) => {
            pr_warn!("pigra-drm: crtc_disable(inst={}) failed: {:?}\n", instance, e);
            e.to_errno()
        }
    }
}

// ---------------------------------------------------------------------------
// The locks of `RAM_PACKET_CONFIG`.
//
// vc4 holds `vc4_hdmi->hw_lock` over each access sequence of that register: the slot
// read-modify-writes of `vc4_hdmi_stop_packet` (vc4_hdmi.c:622-625) and
// `vc4_hdmi_write_infoframe` (:700-730), and the plain writes of
// `vc4_hdmi_encoder_post_crtc_disable` (:904-914), `vc4_hdmi_runtime_suspend`
// (:3183-3185) and `vc4_hdmi_runtime_resume` (:3245-3247). Here each of those sections
// holds the HDMI device's `hw_lock` (`hdmi_pm_shim.c`, through `hdmi_pm::DevHwLock`),
// the lock the runtime callbacks take. They run with no other lock, from CEC, detect
// or `pm_wq`, so only this spinlock orders them against an ALSA write.
//
// The modeset and ALSA writers hold `connector->hdmi.infoframes.lock` around it as
// well: the DRM HDMI helper around each `.write_infoframe` and `.clear_infoframe`
// (drm_hdmi_state_helper.c:1240, :1316, :1358), `pigra_hdmi_audio_shutdown` around the
// stop of the audio slot (hdmi_audio_shim.c), and `post_crtc_disable` here
// (`RamPacketLock`). deviation DEV-29: upstream's `post_crtc_disable` holds
// `vc4_hdmi->mutex` there, a mutex this driver does not have (deviation DEV-27).
// Order: the infoframes mutex, then `hw_lock`, never the reverse.
// ---------------------------------------------------------------------------
unsafe extern "C" {
    /// `modeset_shim.h`: `mutex_lock`s the current bind's
    /// `connector->hdmi.infoframes.lock` of HDMI `instance` and returns it, or
    /// returns NULL (nothing locked) for a bad instance or no bind. May sleep.
    fn pigra_drm_hdmi_packet_lock(instance: u32) -> *mut core::ffi::c_void;
    /// Unlocks what `pigra_drm_hdmi_packet_lock` returned.
    fn pigra_drm_hdmi_packet_unlock(lock: *mut core::ffi::c_void);
}

/// Holds HDMI `instance`'s infoframes mutex (see above) until dropped.
struct RamPacketLock(*mut core::ffi::c_void);

impl RamPacketLock {
    /// A NULL lock cannot happen to a caller here: each runs for the current bind (a
    /// commit hook inside `pigra_drm_hw_enter`, or probe after `pigra_drm_modeset_init`
    /// published it, `pigra_drm_bind_cur` in modeset_shim.c). If it does, the write
    /// still goes out, as upstream's always does, and the log says so.
    fn acquire(instance: usize) -> Self {
        // SAFETY: scalar argument; the shim range-checks it and locks a mutex that
        // `drmm_connector_hdmi_ini2` initialised (drm_connector.c:340).
        let lock = unsafe { pigra_drm_hdmi_packet_lock(instance as u32) };
        if lock.is_null() {
            pr_err!(
                "pigra-drm: HDMI{} RAM_PACKET_CONFIG lock failed: no current bind, writing unlocked\n",
                instance,
            );
        }
        Self(lock)
    }
}

impl Drop for RamPacketLock {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: the mutex `acquire` locked on this task, unlocked once.
            unsafe { pigra_drm_hdmi_packet_unlock(self.0) };
        }
    }
}

/// `vc4_hdmi_encoder_post_crtc_disable` (vc4_hdmi.c:890-934) for HDMI `instance`: the
/// register writes (:906-912: `RAM_PACKET_CONFIG = ENABLE`, `VID_CTL |= CLRRGB`,
/// `|= BLANKPIX`) under the infoframes mutex and the device's `hw_lock` (:904-914),
/// then, outside them as upstream, the `mdelay(1)` (:916). Every caller runs it where
/// `vc4_crtc_disable` runs the encoder hook (vc4_crtc.c:554-555): after the PV's VIDEN
/// is off and the 20 ms delay, before the PV reset. May sleep (the infoframes mutex).
fn hdmi_post_crtc_disable(
    instance: usize,
    core_bank: &RawPtrBank,
    hd_bank: &RawPtrBank,
    hd_layout: &crate::pigra_regs::hdmi::HdRegLayout,
) {
    {
        let _locked = RamPacketLock::acquire(instance);
        // vc4_hdmi.c:904-914, under the HDMI device's hw_lock.
        pigra_hdmi::HwLock::locked(&crate::hdmi_pm::DevHwLock(instance as u32), || {
            pigra_hdmi::runtime::post_crtc_disable(core_bank, hd_bank, hd_layout)
        });
    }
    kernel::time::delay::udelay(POST_CRTC_DISABLE_SETTLE);
}

unsafe extern "C" {
    /// modeset_shim.c: `vc4_hdmi_enable_scrambling` (vc4_hdmi.c:804-840) for the current
    /// bind and the connector state `pigra_pipe_enable` saved; a no-op for a mode or a
    /// sink that needs no scrambling. May sleep (SCDC over DDC).
    fn pigra_drm_hdmi_enable_scrambling(instance: u32);
    /// modeset_shim.c: `vc4_hdmi_disable_scrambling` (vc4_hdmi.c:842-871) for the
    /// current bind; a no-op unless scrambling is on. Its source half (`SCRAMBLER_CTL`,
    /// :862-865) goes through `pigra_drm_hdmi_set_scrambling` when `source_reg`, which
    /// touches nothing when the core bank is not mapped; the sink half (SCDC over DDC,
    /// :867-868) always runs.
    fn pigra_drm_hdmi_disable_scrambling(instance: u32, source_reg: bool);
}

/// `vc4_hdmi_disable_scrambling` (vc4_hdmi.c:957) for HDMI `instance`, both halves; the
/// caller holds a runtime-PM reference. May sleep, so no caller holds a `try_access`
/// guard (an RCU read section).
fn hdmi_disable_scrambling(instance: usize) {
    // SAFETY: scalar arguments; the C side bounds-checks `instance` and finds
    // its scrambling context through the current bind (each caller runs for
    // it: a commit hook inside `pigra_drm_hw_enter`, or probe after
    // `pigra_drm_modeset_init`).
    unsafe { pigra_drm_hdmi_disable_scrambling(instance as u32, true) };
}

/// An exit of [`crtc_disable_inner`] before its encoder hook: a failed runtime-PM get,
/// an unmapped bank, an unknown HVS stepping, none of them reachable inside the hooks'
/// gate after probe; `vc4_crtc_disable` (vc4_crtc.c:517-566) has no such exit. The
/// scrambling teardown (vc4_hdmi.c:957) still runs, so that a later low-rate mode never
/// inherits a sink set for scrambling and the 1:40 ratio. The sink half only (SCDC over
/// DDC, whose adapter lives as long as the bind), not the `SCRAMBLER_CTL` write: no
/// runtime-PM reference may be held here, and without one the HSM clock is off. Returns
/// `e`.
fn crtc_disable_bailout(instance: usize, e: Error) -> Error {
    pr_warn!(
        "pigra-drm: crtc_disable(inst={}) stops before post_crtc_disable ({:?}): sink scrambling torn down only\n",
        instance,
        e,
    );
    // SAFETY: as in `hdmi_disable_scrambling`.
    unsafe { pigra_drm_hdmi_disable_scrambling(instance as u32, false) };
    e
}

/// `vc4_hdmi_encoder_post_crtc_powerdown` (vc4_hdmi.c:936-970): `VID_CTL |= BLANKPIX`
/// (:950-951), `phy_disable` (:954-955), `vc4_hdmi_disable_scrambling` (:957), the BVB
/// rate floor to 0 (:960), the BVB disable (:961) when `drop_bvb_enable`, then the
/// output's `pm_runtime_put` (:964) when `drop_output_ref`, whose runtime suspend
/// (`hdmi_pm.rs`) writes `RAM_PACKET_CONFIG = 0` (:3184) once no reference is left.
///
/// Shared by [`crtc_disable_inner`] (`drop_bvb_enable` set; `drop_output_ref` unless it
/// took a reference of its own, deviation DEV-120) and the boot-time disable
/// ([`hdmi_post_crtc_powerdown_at_boot`], neither set: deviation DEV-107 for the BVB,
/// and its reference is the boot bracket's, vc4_crtc.c:612).
fn hdmi_post_crtc_powerdown(
    instance: usize,
    hd_bank: &RawPtrBank,
    phy_bank: &RawPtrBank,
    hd_layout: &crate::pigra_regs::hdmi::HdRegLayout,
    bvb_clk: *mut core::ffi::c_void,
    drop_bvb_enable: bool,
    drop_output_ref: bool,
) {
    unsafe extern "C" {
        fn pigra_foreign_clk_set_min_rate(
            clk: *mut core::ffi::c_void,
            rate: core::ffi::c_ulong,
        ) -> core::ffi::c_int;
    }

    pigra_hdmi::runtime::post_crtc_powerdown(hd_bank, hd_layout, phy_bank, || {
        hdmi_disable_scrambling(instance)
    });
    // SAFETY: callers pass the non-null `HDMI_BVB_CLK[instance]`. Its `ForeignClk`
    // outlives the call: at boot probe owns it, later the driver data, which PinnedDrop
    // releases only after the pipes are shut down and the hooks' gate is closed.
    let rc = unsafe { pigra_foreign_clk_set_min_rate(bvb_clk, 0) };
    if rc < 0 {
        pr_warn!("pigra-drm: hdmi post_crtc_powerdown bvb set_min_rate(0) rc={}\n", rc);
    }
    if drop_bvb_enable {
        bvb_disable(instance, bvb_clk);
    }
    if drop_output_ref {
        // vc4_hdmi.c:964 (deviation DEV-120: only a reference the output holds).
        crate::hdmi_pm::output_put(instance);
    }
}

/// HDMI banks and BVB clock of `instance` from the module statics, for the boot-time
/// hooks below. `Err(ENODEV)` (logged) when probe has not published them; the hooks are
/// then skipped, which the caller logs.
fn boot_hdmi_banks(
    instance: usize,
) -> Result<
    (
        RawPtrBank,
        RawPtrBank,
        RawPtrBank,
        &'static crate::pigra_regs::hdmi::HdRegLayout,
        *mut core::ffi::c_void,
    ),
    Error,
> {
    use crate::driver::{
        HDMI_BVB_CLK, HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_HD_BANK_BASE,
        HDMI_HD_BANK_SIZE, HDMI_PHY_BANK_BASE, HDMI_PHY_BANK_SIZE,
    };
    use crate::pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT};

    let hd_layout = match instance {
        0 => &HD0_LAYOUT,
        1 => &HD1_LAYOUT,
        _ => return Err(kernel::error::code::EINVAL),
    };
    let core_ptr = HDMI_CORE_BANK_BASE[instance].load(Ordering::Acquire);
    let hd_ptr = HDMI_HD_BANK_BASE[instance].load(Ordering::Acquire);
    let phy_ptr = HDMI_PHY_BANK_BASE[instance].load(Ordering::Acquire);
    let bvb_clk = HDMI_BVB_CLK[instance].load(Ordering::Acquire);
    if core_ptr.is_null() || hd_ptr.is_null() || phy_ptr.is_null() || bvb_clk.is_null() {
        pr_err!("pigra-drm: boot HDMI{} disable: bank/clk not stashed\n", instance);
        return Err(ENODEV);
    }
    Ok((
        RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[instance].load(Ordering::Acquire)),
        RawPtrBank::new(hd_ptr, HDMI_HD_BANK_SIZE[instance].load(Ordering::Acquire)),
        RawPtrBank::new(phy_ptr, HDMI_PHY_BANK_SIZE[instance].load(Ordering::Acquire)),
        hd_layout,
        bvb_clk,
    ))
}

/// The HDMI runtime-PM reference `vc4_crtc_disable_at_boot` takes before
/// `vc4_crtc_disable` (vc4_crtc.c:612-614). Upstream drops it in
/// `post_crtc_powerdown` (vc4_hdmi.c:964), here the guard's drop does, after
/// [`hdmi_post_crtc_powerdown_at_boot`]. It resumes the device, as the bind's reference
/// is already put. An error for a head without a device: the quiesce is then skipped,
/// as vc4's returns at `WARN_ON(!encoder)` for a head without an encoder
/// (vc4_crtc.c:608-609).
pub(crate) fn boot_hdmi_pm_get(instance: usize) -> Result<PmRuntimeGuard, Error> {
    // vc4_crtc.c:612
    PmRuntimeGuard::acquire(instance)
}

/// Boot-time `vc4_hdmi_encoder_post_crtc_disable` (vc4_crtc.c:554-555,
/// vc4_hdmi.c:890-934), see [`hdmi_post_crtc_disable`].
pub(crate) fn hdmi_post_crtc_disable_at_boot(instance: usize) -> Result<(), Error> {
    let (core_bank, hd_bank, _phy_bank, hd_layout, _bvb) = boot_hdmi_banks(instance)?;
    hdmi_post_crtc_disable(instance, &core_bank, &hd_bank, hd_layout);
    Ok(())
}

/// Boot-time `vc4_hdmi_encoder_post_crtc_powerdown` (vc4_crtc.c:560-561,
/// vc4_hdmi.c:936-970): the body of the modeset path ([`hdmi_post_crtc_powerdown`])
/// without the BVB disable (vc4_hdmi.c:961), deviation DEV-107. Upstream drops there
/// the enable `vc4_hdmi_bind` took for an HDMI the firmware left lit (:3355); this
/// probe takes no BVB enable, so there is none to drop.
///
/// Its scrambling teardown is not a no-op here: the bind presets the enabled flag
/// (`pigra_drm_scrambling_bind`), so `SCRAMBLER_CTL.ENABLE` and the sink's scrambling
/// and 1:40 ratio, which the firmware may have left on, are cleared once.
pub(crate) fn hdmi_post_crtc_powerdown_at_boot(instance: usize) -> Result<(), Error> {
    let (_core_bank, hd_bank, phy_bank, hd_layout, bvb_clk) = boot_hdmi_banks(instance)?;
    hdmi_post_crtc_powerdown(
        instance, &hd_bank, &phy_bank, hd_layout, bvb_clk, /*drop_bvb_enable=*/ false,
        /*drop_output_ref=*/ false,
    );
    Ok(())
}

/// Body of [`pigra_drm_crtc_disable`]: `vc4_crtc_disable` (vc4_crtc.c:517-566) with its
/// encoder hooks, then `vc4_hvs_atomic_disable` (:662). `drm_crtc_vblank_off` (:658),
/// the event send (:668) and the closing `msleep(20)` (:669) are the caller's.
///
/// A hardware step that fails warns once and the sequence goes on, as upstream
/// ([`pv_disable`], [`hvs_stop_channel`]).
///
/// The runtime-PM reference is the one the output took in `pre_crtc_configure`
/// (vc4_hdmi.c:1504), put by the powerdown (vc4_hdmi.c:964). deviation DEV-120: a disable whose
/// enable stopped before that get, or whose get failed, finds none and takes a
/// reference of its own for its register writes, as the boot disable does
/// (vc4_crtc.c:612). Upstream writes the registers of a possibly suspended device there
/// and then puts a reference it does not hold.
///
/// The BVB disable (vc4_hdmi.c:961) closes the pair `configure_mode_inner` opened
/// (vc4_hdmi.c:1562). This driver does not hold `pixel_clock` (vc4_hdmi.c:962).
fn crtc_disable_inner(instance: usize) -> Result<(), Error> {
    use crate::driver::{
        HDMI_BVB_CLK, HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_HD_BANK_BASE,
        HDMI_HD_BANK_SIZE, HDMI_PHY_BANK_BASE, HDMI_PHY_BANK_SIZE, HVS_BANK_BASE,
    };
    use crate::irq_handler::{PV_BANK_BASE, PV_BANK_SIZE};
    use crate::pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT, HdRegLayout};

    // The exits before the encoder hook below go through `crtc_disable_bailout`, which
    // still tears the sink's scrambling down.
    // deviation DEV-120: without an output reference (its enable stopped before
    // vc4_hdmi.c:1504) this disable takes its own, put at its end instead of by the
    // powerdown.
    let own_ref = if crate::hdmi_pm::output_ref_held(instance) {
        None
    } else {
        pr_warn!(
            "pigra-drm: crtc_disable(inst={}) without the output's runtime-PM reference — taking one for the disable\n",
            instance,
        );
        // As vc4_crtc.c:612 (deviation DEV-120).
        Some(PmRuntimeGuard::acquire(instance).map_err(|e| crtc_disable_bailout(instance, e))?)
    };

    let hd_layout: &HdRegLayout = match instance {
        0 => &HD0_LAYOUT,
        1 => &HD1_LAYOUT,
        _ => return Err(kernel::error::code::EINVAL),
    };

    let hvs_ptr = HVS_BANK_BASE.load(Ordering::Acquire);
    let core_ptr = HDMI_CORE_BANK_BASE[instance].load(Ordering::Acquire);
    let hd_ptr = HDMI_HD_BANK_BASE[instance].load(Ordering::Acquire);
    let phy_ptr = HDMI_PHY_BANK_BASE[instance].load(Ordering::Acquire);
    let pv_ptr = PV_BANK_BASE[instance].load(Ordering::Acquire);
    let bvb_clk = HDMI_BVB_CLK[instance].load(Ordering::Acquire);
    if hvs_ptr.is_null()
        || core_ptr.is_null()
        || hd_ptr.is_null()
        || phy_ptr.is_null()
        || pv_ptr.is_null()
        || bvb_clk.is_null()
    {
        pr_warn!("pigra-drm: crtc_disable(inst={}) missing bank/clk pointer\n", instance);
        return Err(crtc_disable_bailout(instance, ENODEV));
    }
    let hvs_bank = RawPtrBank::new(hvs_ptr, crate::banks::HVS_IOMEM_SIZE);
    let core_bank =
        RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[instance].load(Ordering::Acquire));
    let hd_bank = RawPtrBank::new(hd_ptr, HDMI_HD_BANK_SIZE[instance].load(Ordering::Acquire));
    let phy_bank =
        RawPtrBank::new(phy_ptr, HDMI_PHY_BANK_SIZE[instance].load(Ordering::Acquire));
    let pv_bank = RawPtrBank::new(pv_ptr, PV_BANK_SIZE[instance].load(Ordering::Acquire));
    let stepping = crate::plane_update::load_stepping().map_err(|_| {
        pr_err!("pigra-drm: crtc_disable: HVS stepping unknown (probe incomplete)\n");
        crtc_disable_bailout(instance, EIO)
    })?;
    // Static channel assignment, identical to `configure_mode_inner`.
    let channel_idx: usize = instance;

    // vc4_crtc.c:655.
    require_hvs_enabled(&hvs_bank);

    // vc4_crtc.c:531-534.
    pv_disable(&pv_bank, instance);

    // vc4_crtc.c:552.
    pv_stuck_pixel_guard();

    // vc4_crtc.c:554-555, vc4_hdmi_encoder_post_crtc_disable (vc4_hdmi.c:890-934):
    // after the VIDEN clear above, before the PV reset below.
    hdmi_post_crtc_disable(instance, &core_bank, &hd_bank, hd_layout);

    // vc4_crtc.c:557, vc4_crtc_pixelvalve_reset (:354-355): EN clear, FIFO_CLR.
    pigra_pv::reset::pixelvalve_reset(&pv_bank);

    // vc4_crtc.c:558, vc4_hvs_stop_channel (vc4_hvs.c:1607-1615).
    hvs_stop_channel(&hvs_bank, stepping, channel_idx);

    // vc4_crtc.c:560-561, vc4_hdmi_encoder_post_crtc_powerdown (vc4_hdmi.c:936-970),
    // with the output's put (:964), whose runtime suspend writes
    // `RAM_PACKET_CONFIG = 0` (:3184) when it was the last reference.
    hdmi_post_crtc_powerdown(
        instance, &hd_bank, &phy_bank, hd_layout, bvb_clk, /*drop_bvb_enable=*/ true,
        /*drop_output_ref=*/ own_ref.is_none(),
    );

    // vc4_crtc.c:662, vc4_hvs_atomic_disable (vc4_hvs.c:1777-1793): upstream stops the
    // channel a second time; on a stopped channel this does nothing (:1590-1591).
    hvs_stop_channel(&hvs_bank, stepping, channel_idx);

    // `vc4_crtc_send_vblank` and `msleep(20)` (vc4_crtc.c:668-669) follow in
    // `pigra_pipe_disable` (modeset_shim.c).

    pr_verbose!("pigra-drm: crtc_disable(inst={}) done\n", instance);
    Ok(())
}
