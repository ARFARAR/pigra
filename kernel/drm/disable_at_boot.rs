// SPDX-License-Identifier: GPL-2.0

//! Quiesce of a PV and HVS channel that the firmware left scanning: the mirror
//! of `vc4_crtc_disable_at_boot` (vc4_crtc.c:568-627), which `vc4_drm_bind`
//! calls (vc4_drv.c:436-439).
//!
//! It must run before the driver programs its own scanout. Without it a PV0
//! that was active at probe stopped after exactly two vblank interrupts
//! (measured on a BCM2712).

use kernel::prelude::*;

use crate::mirror::pigra_hvs;
use crate::mirror::pigra_pv;
use crate::pigra_asm::MmioBankWrite;
use crate::pigra_regs::pv::{PV_CONTROL, PV_V_CONTROL};

/// Iteration cap for `pigra_pv::runtime::disable` (VIDEN poll); upstream waits
/// 1 ms (vc4_crtc.c:533).
const MAX_VIDEN_POLL_ITERS: u32 = 10_000;

/// Iteration cap for `pigra_hvs::channel::stop_channel`. Mirrors the
/// `HVS_STOP_MAX_ITERS` value of mode_configure's `crtc_disable` stop.
const MAX_STOP_CHANNEL_ITERS: u32 = 10_000;

/// The one error of the firmware-quiesce sequence.
pub(crate) enum DisableAtBootError {
    /// `pm_runtime_resume_and_get` on the HDMI device failed; upstream returns
    /// before touching the PV (vc4_crtc.c:612-614).
    HdmiPmRuntime(kernel::error::Error),
}

/// If the PixelValve scans at probe entry, run the body of `vc4_crtc_disable`
/// (vc4_crtc.c:517-566):
///
/// 1. clear `PV_V_CONTROL.VIDEN` and poll until it deasserts;
/// 2. `mdelay(20)`, the stuck-pixel guard (vc4_crtc.c:536-552);
/// 3. `vc4_crtc_pixelvalve_reset`: clear EN, assert FIFO_CLR;
/// 4. `vc4_hvs_stop_channel`: RESET, clear ENB, poll MODE for DISABLED.
///
/// The encoder hooks of HDMI `hdmi_instance` run as upstream runs them: the
/// HDMI runtime-PM get before step 1 (vc4_crtc.c:612), `post_crtc_disable`
/// between steps 2 and 3 (vc4_crtc.c:554-555), `post_crtc_powerdown` after step
/// 4 (vc4_crtc.c:560-561), and the `pm_runtime_put` (vc4_hdmi.c:964) when the
/// guard drops. The encoder is the one of PV_CONTROL.CLK_SELECT 0
/// (vc4_crtc.c:601-609): HDMI0 for PV0 (`bcm2712_pv0_data`,
/// vc4_crtc.c:1341-1343), HDMI1 for PV1 (`bcm2712_pv1_data`,
/// vc4_crtc.c:1355-1357). A hook that cannot find its banks is logged and
/// skipped; the PV and HVS steps run either way.
///
/// A poll that times out in step 1 or 4 is logged and the sequence goes on, as
/// upstream's does: the VIDEN poll ends in a `WARN_ONCE` (vc4_crtc.c:533-534),
/// the MODE check of `__vc6_hvs_stop_channel` in a `WARN_ON_ONCE`
/// (vc4_hvs.c:1599-1601), and `vc4_crtc_disable` returns 0 either way. Step 3 is
/// what stops a PV whose VIDEN poll timed out, and nothing else quiesces this
/// head before its first enable.
///
/// Returns `Ok(true)` if the quiesce ran, `Ok(false)` if the pipeline was
/// already idle, and `Err` only if the HDMI runtime-PM get failed, before any
/// write (vc4_crtc.c:612-614).
pub(crate) fn disable_pv_if_firmware_active(
    pv_bank: &impl MmioBankWrite,
    hvs_bank: &impl MmioBankWrite,
    hvs_stepping: pigra_hvs::probe::Stepping,
    hvs_channel: usize,
    hdmi_instance: usize,
) -> Result<bool, DisableAtBootError> {
    // Under `verbose`, log the words that decide the branch below, for both PVs.
    // The PV timing shows whether the firmware programmed a mode on this PV. No
    // HDMI register is read here: the HDMI core has no clock without a
    // runtime-PM reference.
    if crate::verbose::enabled() {
        let timing = pigra_pv::probe::probe_timing(pv_bank);
        pr_info!(
            "pigra disable_at_boot: ch{} PV_CONTROL={:#010x} PV_V_CONTROL={:#010x} mode={}x{} HDMI{}\n",
            hvs_channel,
            pv_bank.read32(PV_CONTROL),
            pv_bank.read32(PV_V_CONTROL),
            timing.hactive,
            timing.vactive,
            hdmi_instance,
        );
    }
    if !pigra_pv::disable_at_boot::pv_is_active_from_firmware(pv_bank) {
        return Ok(false);
    }

    pr_verbose!("pigra: PV+HVS hot from firmware - quiescing\n");

    // vc4_crtc.c:612-614: the HDMI runtime-PM reference of the whole sequence;
    // the guard's drop is the pm_runtime_put of post_crtc_powerdown
    // (vc4_hdmi.c:964). It resumes the device, whose bind-time reference was
    // put after the modeset init (vc4_hdmi.c:3383): HSM and audio clocks on, DVP
    // reset, RAM_PACKET_CONFIG on. A head without an HDMI device is not
    // quiesced, as vc4 has no encoder for it.
    let _hdmi_pm = crate::mode_configure::boot_hdmi_pm_get(hdmi_instance)
        .map_err(DisableAtBootError::HdmiPmRuntime)?;

    // 1. Clear VIDEN and poll (vc4_crtc.c:531-534); a timeout is upstream's
    // WARN_ONCE, and the sequence goes on.
    if let Err(e) = pigra_pv::runtime::disable(pv_bank, MAX_VIDEN_POLL_ITERS) {
        pr_warn!(
            "pigra disable_at_boot: ch{} VIDEN clear timed out: {:?}\n",
            hvs_channel,
            e
        );
    }

    // 2. Stuck-pixel guard, vc4_crtc.c:552 (rationale :536-551).
    crate::mode_configure::pv_stuck_pixel_guard();

    // vc4_crtc.c:554-555: encoder post_crtc_disable (HDMI VID_CTL). Skipped with
    // a log line if the banks are missing.
    if let Err(e) = crate::mode_configure::hdmi_post_crtc_disable_at_boot(hdmi_instance) {
        pr_err!(
            "pigra disable_at_boot: HDMI{} post_crtc_disable skipped: {:?}\n",
            hdmi_instance,
            e
        );
    }

    // 3. Clear EN, assert FIFO_CLR (vc4_crtc.c:557).
    pigra_pv::reset::pixelvalve_reset(pv_bank);

    // 4. HVS channel stop (vc4_crtc.c:558, vc4_hvs_stop_channel); a failure is
    // the WARN_ON_ONCE of __vc6_hvs_stop_channel (vc4_hvs.c:1599-1601), and the
    // sequence goes on.
    if let Err(e) = pigra_hvs::channel::stop_channel(
        hvs_bank,
        hvs_stepping,
        hvs_channel,
        MAX_STOP_CHANNEL_ITERS,
    ) {
        pr_warn!(
            "pigra disable_at_boot: ch{} HVS stop_channel failed: {:?}\n",
            hvs_channel,
            e
        );
    }

    // vc4_crtc.c:560-561: encoder post_crtc_powerdown.
    if let Err(e) = crate::mode_configure::hdmi_post_crtc_powerdown_at_boot(hdmi_instance) {
        pr_err!(
            "pigra disable_at_boot: HDMI{} post_crtc_powerdown skipped: {:?}\n",
            hdmi_instance,
            e
        );
    }

    Ok(true)
}
