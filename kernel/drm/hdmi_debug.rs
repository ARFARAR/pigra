// SPDX-License-Identifier: GPL-2.0

//! HDMI register dump, `/sys/kernel/debug/pigra_drm/hdmi{0,1}_regs`.
//!
//! The counterpart of `vc4_hdmi_debugfs_regs` (vc4_hdmi.c:149-176), which
//! upstream registers as `hdmi0_regs` (vc4_hdmi.c:3489) and `hdmi1_regs`
//! (:3517). Upstream prints eight complete regsets built by
//! `vc4_hdmi_build_regset` (:2974-3013); this prints a subset of the
//! `VC4_HDMI` / `VC4_HD` registers (`vc6_hdmi_hdmi0_fields`,
//! vc4_hdmi_regs.h:437-535) and the driver's HDMI counters. It only reads.
//!
//! Every block it reads must be clocked. None of them is in a power domain (no
//! `power-domains` on the `hdmi`, `pixelvalve` and `hvs` nodes,
//! bcm2712.dtsi:374-386, bcm2712.dtsi:459-517, bcm2712.dtsi:771-779), so it is
//! enough that its clocks are enabled:
//! - HDMI (`hdmi` and `hd` banks): as upstream, the dump holds a runtime-PM
//!   reference (vc4_hdmi.c:160, vc4_hdmi.c:171), whose resume enables the HSM and
//!   audio clocks (`hdmi_pm.rs`, vc4_hdmi.c:3178-3253). The get runs inside
//!   `entered` (hvs_debug.rs), so no dump takes one after the unplug. A head
//!   without a device prints `no device` and reads nothing. The BVB clock is
//!   enabled only while a pipe is (`bvb_enable` / `bvb_disable` in
//!   `mode_configure.rs`, vc4_hdmi.c:1562 / :961), and upstream's dump holds no
//!   BVB reference either.
//! - PV (`PV_VERTA`, `PV_VERTB`): upstream has no runtime PM for the pixelvalve
//!   (`vc4_crtc_driver` has no `.pm`, vc4_crtc.c:1590-1597) and its node has no
//!   clocks (bcm2712.dtsi:374-386). `crtcN_regs` (vc4_crtc.c:1176) reads through
//!   `vc4_debugfs_regset32`, whose only bracket is `drm_dev_enter`
//!   (vc4_debugfs.c:45-50), which `entered` gives here.
//! - HVS (`DISPx_CTRL0`, `DISPx_CTRL1`): upstream has no runtime PM for the HVS
//!   (`vc4_hvs_driver` has no `.pm`, vc4_hvs.c:2337-2344); its core and disp
//!   clocks are enabled for the whole bind (vc4_hvs.c:2750, vc4_hvs.c:2756;
//!   disabled at vc4_hvs.c:2854, vc4_hvs.c:2856) and `hvs_regs` reads under
//!   `drm_dev_enter` only (vc4_hvs.c:2138). Here the same clocks are enabled at
//!   probe and disabled after the unplug (driver.rs).

use core::fmt;
use core::sync::atomic::Ordering;

use crate::driver::{
    HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_HD_BANK_BASE, HDMI_HD_BANK_SIZE, HVS_BANK_BASE,
};
use crate::hvs_debug::HvsDump;
use crate::irq_handler::{PV_BANK_BASE, PV_BANK_SIZE};
use crate::mirror::pigra_hvs::Stepping;
use crate::mmio_adapter::RawPtrBank;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    HD0_LAYOUT, HD1_LAYOUT,
    audio::{CRP_CFG, CTS_0, CTS_1},
    core::{
        DEEP_COLOR_CONFIG_1, FIFO_CTL, GCP_CONFIG, GCP_WORD_1, HORZA, HORZB, HOTPLUG,
        MISC_CONTROL, RAM_PACKET_CONFIG, RAM_PACKET_STATUS, SCHEDULER_CONTROL, SCRAMBLER_CTL,
        VERTA0, VERTA1, VERTB0, VERTB1,
    },
};
use crate::pigra_regs::hvs::{
    scaler6_dispx_ctrl0_c0, scaler6_dispx_ctrl0_d0, scaler6_dispx_ctrl1_c0, scaler6_dispx_ctrl1_d0,
};
use crate::pigra_regs::pv::{PV_VERTA, PV_VERTB};

/// Registers dumped from the `VC4_HDMI` ("hdmi") region. Offsets are the
/// `VC4_HDMI_REG(...)` rows of `vc6_hdmi_hdmi0_fields`
/// (vc4_hdmi_regs.h:447-479). The region is 0x300 bytes wide
/// (bcm2712.dtsi:461) and the largest offset below is `SCRAMBLER_CTL` at 0x1e4,
/// so all of them are in range; `RawPtrBank` checks each one anyway.
const CORE_FIELDS: &[(&str, usize)] = &[
    ("RAM_PACKET_CONFIG", RAM_PACKET_CONFIG),
    ("RAM_PACKET_STATUS", RAM_PACKET_STATUS),
    ("SCHEDULER_CONTROL", SCHEDULER_CONTROL),
    ("FIFO_CTL", FIFO_CTL),
    ("DEEP_COLOR_CONFIG_1", DEEP_COLOR_CONFIG_1),
    ("GCP_CONFIG", GCP_CONFIG),
    ("GCP_WORD_1", GCP_WORD_1),
    ("SCRAMBLER_CTL", SCRAMBLER_CTL),
    ("HOTPLUG", HOTPLUG),
];

/// Shared body for both instances.
///
/// Both banks go through `RawPtrBank`: the base comes from a module static and
/// the size from the `HDMI_*_BANK_SIZE` static set with it, so an offset outside
/// the DT `reg` window is refused and counted in `MMIO_OOB`.
fn dump(f: &mut fmt::Formatter<'_>, instance: usize) -> fmt::Result {
    let core_ptr = HDMI_CORE_BANK_BASE[instance].load(Ordering::Acquire);
    let hd_ptr = HDMI_HD_BANK_BASE[instance].load(Ordering::Acquire);
    if core_ptr.is_null() || hd_ptr.is_null() {
        return writeln!(f, "hdmi{instance}: unmapped");
    }
    let core_bank = RawPtrBank::new(
        core_ptr,
        HDMI_CORE_BANK_SIZE[instance].load(Ordering::Acquire),
    );
    let hd_bank = RawPtrBank::new(hd_ptr, HDMI_HD_BANK_SIZE[instance].load(Ordering::Acquire));

    if !crate::hdmi_pm::has_device(instance) {
        return writeln!(f, "hdmi{instance}: no device (no runtime PM, registers not read)");
    }
    // vc4_hdmi.c:160, `WARN_ON(pm_runtime_resume_and_get())`; the put is the
    // guard's drop (:171). Upstream reads on after a failed get; here a failed
    // resume reads nothing and says so, as an unclocked HDMI register can stall
    // the CPU (vc4_hdmi.c:3206-3214).
    let _pm = match crate::hdmi_pm::PmRuntimeGuard::acquire(instance) {
        Ok(g) => g,
        Err(e) => {
            kernel::pr_warn!("pigra-drm: hdmi{}_regs: pm_runtime_resume_and_get failed: {:?}\n", instance, e);
            return writeln!(f, "hdmi{instance}: runtime resume failed ({e:?}), registers not read");
        }
    };
    for &(name, offset) in CORE_FIELDS {
        let val = core_bank.read32(offset);
        writeln!(f, "{name}=0x{val:08x}")?;
    }

    // VID_CTL lives in the shared "hd" region and is the one register whose
    // offset differs between the two controllers: 0x44 on HDMI0,
    // 0x48 on HDMI1 (vc4_hdmi_regs.h:444 / :544).
    let hd_layout = if instance == 0 {
        &HD0_LAYOUT
    } else {
        &HD1_LAYOUT
    };
    let vid_ctl = hd_bank.read32(hd_layout.vid_ctl);
    writeln!(f, "VID_CTL=0x{vid_ctl:08x}")?;

    // The timing words `set_timings` programs (vc4_hdmi.c:1368-1433), rows of
    // upstream's `hdmi_regset` (`vc6_hdmi_hdmi0_fields` / `_hdmi1_fields`,
    // vc4_hdmi_regs.h:455-461 / :555-561, printed by `hdmiN_regs`,
    // vc4_hdmi.c:162). The VFP field of VERTA0/1 reads back 0, with vc4 too.
    writeln!(
        f,
        "HDMI_TIMING HORZA=0x{:08x} HORZB=0x{:08x} VERTA0=0x{:08x} VERTA1=0x{:08x} \
         VERTB0=0x{:08x} VERTB1=0x{:08x} MISC_CONTROL=0x{:08x}",
        core_bank.read32(HORZA),
        core_bank.read32(HORZB),
        core_bank.read32(VERTA0),
        core_bank.read32(VERTA1),
        core_bank.read32(VERTB0),
        core_bank.read32(VERTB1),
        core_bank.read32(MISC_CONTROL),
    )?;

    // The pipe that feeds this controller, PV `instance` and HVS channel
    // `instance` (static map, `channel_idx` in `mode_configure.rs`), as raw
    // words: `PV_VERTA` / `PV_VERTB` (vc4_regs.h:196, :202; rows of upstream's
    // `crtcN_regs`, vc4_crtc.c:73-74), `SCALER6(D)_DISPX_CTRL0`
    // (vc4_regs.h:581-583) and `DISPX_CTRL1` (`INTLACE`, vc4_hvs.c:1527-1530),
    // rows of upstream's `hvs_regs` (vc4_hvs.c:87, :95 on C0; :161, :170 on D0).
    // No PM bracket, as upstream: the PV has no runtime PM or clock, and the HVS
    // clocks are held for the bind (file header).
    let pv_ptr = PV_BANK_BASE[instance].load(Ordering::Acquire);
    let hvs_ptr = HVS_BANK_BASE.load(Ordering::Acquire);
    match crate::plane_update::load_stepping() {
        Ok(stepping) if !pv_ptr.is_null() && !hvs_ptr.is_null() => {
            let pv_bank = RawPtrBank::new(pv_ptr, PV_BANK_SIZE[instance].load(Ordering::Acquire));
            let hvs_bank = RawPtrBank::new(hvs_ptr, crate::banks::HVS_IOMEM_SIZE);
            let (ctrl0, ctrl1) = match stepping {
                Stepping::C0 => (scaler6_dispx_ctrl0_c0(instance), scaler6_dispx_ctrl1_c0(instance)),
                Stepping::D0 => (scaler6_dispx_ctrl0_d0(instance), scaler6_dispx_ctrl1_d0(instance)),
            };
            writeln!(
                f,
                "PV_VERTA=0x{:08x} PV_VERTB=0x{:08x} DISP{instance}_CTRL0=0x{:08x} DISP{instance}_CTRL1=0x{:08x}",
                pv_bank.read32(PV_VERTA),
                pv_bank.read32(PV_VERTB),
                hvs_bank.read32(ctrl0),
                hvs_bank.read32(ctrl1),
            )?;
        }
        _ => writeln!(f, "pipe{instance}: unmapped")?,
    }

    // The connector configuration configure_mode programmed for this instance:
    // `output_bpc`, `output_format` (raw `enum drm_output_color_format`,
    // 0 = RGB444) and `tmds_char_rate` from
    // drm_atomic_helper_connector_hdmi_check. 0 = never programmed by this bind.
    writeln!(
        f,
        "OUTPUT_BPC={} OUTPUT_FORMAT={} TMDS_CHAR_RATE={}",
        crate::mode_configure::HDMI_OUTPUT_BPC[instance].load(Ordering::Relaxed),
        crate::mode_configure::HDMI_OUTPUT_FORMAT[instance].load(Ordering::Relaxed),
        crate::mode_configure::HDMI_TMDS_CHAR_RATE[instance].load(Ordering::Relaxed),
    )?;

    // InfoFrame counters, global and not per instance: a modeset on an HDMI
    // sink moves INFOFRAME_OK by 2 (AVI and SPD); INFOFRAME_CLEARED moves only
    // when a frame type goes away between two commits (see its doc in
    // mode_configure.rs).
    writeln!(
        f,
        "INFOFRAME_OK={} INFOFRAME_ERR={} INFOFRAME_CLEARED={} INFOFRAME_RAM_OFF={}",
        crate::mode_configure::INFOFRAME_OK.load(Ordering::Relaxed),
        crate::mode_configure::INFOFRAME_ERR.load(Ordering::Relaxed),
        crate::mode_configure::INFOFRAME_CLEARED.load(Ordering::Relaxed),
        crate::mode_configure::INFOFRAME_RAM_OFF.load(Ordering::Relaxed),
    )?;

    // EDID reads from .detect_ctx, HPD IRQ thread runs and SCDC link resets, per
    // instance: see HDMI_EDID_READS, HDMI_EDID_READS_FORCED, HDMI_HPD_IRQS and
    // HDMI_LINK_RESETS in mode_configure.rs.
    writeln!(
        f,
        "EDID_READS={} EDID_READS_FORCED={} HPD_IRQS={} LINK_RESETS={}",
        crate::mode_configure::HDMI_EDID_READS[instance].load(Ordering::Relaxed),
        crate::mode_configure::HDMI_EDID_READS_FORCED[instance].load(Ordering::Relaxed),
        crate::mode_configure::HDMI_HPD_IRQS[instance].load(Ordering::Relaxed),
        crate::mode_configure::HDMI_LINK_RESETS[instance].load(Ordering::Relaxed),
    )?;

    // HDMI audio: AUDIO_PREP, MAI_ERR and MAI_CTL_AT_SHUTDOWN of hdmi_audio.rs,
    // and the words the last `prepare` wrote (vc4_hdmi.c:1927-1959; shutdown
    // rewrites only MAI_CTL, :2071-2074 / :2050-2052, so these survive the
    // stream).
    writeln!(
        f,
        "AUDIO_PREP={} MAI_ERR={} MAI_CTL_AT_SHUTDOWN=0x{:08x} MAI_SMP=0x{:08x} \
         MAI_THR=0x{:08x} MAI_FMT=0x{:08x} CRP_CFG=0x{:08x} CTS_0={} CTS_1={}",
        crate::hdmi_audio::AUDIO_PREP[instance].load(Ordering::Relaxed),
        crate::hdmi_audio::MAI_ERR[instance].load(Ordering::Relaxed),
        crate::hdmi_audio::MAI_CTL_AT_SHUTDOWN[instance].load(Ordering::Relaxed),
        hd_bank.read32(hd_layout.mai_smp),
        hd_bank.read32(hd_layout.mai_thr),
        hd_bank.read32(hd_layout.mai_fmt),
        core_bank.read32(CRP_CFG),
        core_bank.read32(CTS_0),
        core_bank.read32(CTS_1),
    )?;

    // CEC hard IRQ outcomes per instance, see HDMI_CEC_TX_OK, HDMI_CEC_TX_NACK
    // and HDMI_CEC_RX in hdmi_cec.rs.
    writeln!(
        f,
        "CEC_TX_OK={} CEC_TX_NACK={} CEC_RX={}",
        crate::hdmi_cec::HDMI_CEC_TX_OK[instance].load(Ordering::Relaxed),
        crate::hdmi_cec::HDMI_CEC_TX_NACK[instance].load(Ordering::Relaxed),
        crate::hdmi_cec::HDMI_CEC_RX[instance].load(Ordering::Relaxed),
    )
}

/// `hdmi0_regs` read callback.
///
/// The `HvsDump` argument is the `Scope`'s shared data, used only for its
/// `drm_device` (the `drm_dev_enter` bracket): every value printed here comes
/// from module statics. The same payload type lets both dumps live in the one
/// `pigra_drm` debugfs directory without a second `Scope`.
pub(crate) fn hdmi0_regs_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    crate::hvs_debug::entered(this, f, |f| dump(f, 0))
}

/// `hdmi1_regs` read callback. Prints `hdmi1: unmapped` when the second
/// controller's DT node was absent (best-effort acquire in `driver.rs`).
pub(crate) fn hdmi1_regs_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    crate::hvs_debug::entered(this, f, |f| dump(f, 1))
}
