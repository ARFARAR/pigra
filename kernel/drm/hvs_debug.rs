// SPDX-License-Identifier: GPL-2.0

//! HVS and pixelvalve debugfs files under `/sys/kernel/debug/pigra_drm/`:
//! `hvs_dump` (registers and the driver's display counters), upstream's
//! `hvs_dlists`, `hvs_upm`, `hvs_lbm`, `gamma`, `hvs_dlist_allocs` and
//! `crtc{0,1}_regs`. They only read.
//!
//! Every HVS read here runs inside [`entered`] and holds no runtime-PM
//! reference, as upstream: the HVS has no runtime PM (`vc4_hvs_driver` has no
//! `.pm`, vc4_hvs.c:2337-2344; no `power-domains` on the node,
//! bcm2712.dtsi:771-779), `hvs_regs` reads under `drm_dev_enter` only
//! (vc4_hvs.c:2138, vc4_debugfs.c:45-50) and `hvs_dlists` under nothing
//! (vc4_hvs.c:288-335). Inside a `drm_dev_enter` section the HVS core and disp
//! clocks are always enabled: probe enables them (as vc4_hvs.c:2750,
//! vc4_hvs.c:2756) before it registers the device, and `PinnedDrop` disables them
//! (as vc4_hvs.c:2854, vc4_hvs.c:2856) only after `drm_dev_unplug`, whose SRCU
//! sync waits for every reader.

use core::fmt;
use core::sync::atomic::{AtomicU32, Ordering};

use kernel::bindings;
// Linux 7.4: `Io<'a>` (try_read32) and `IoBase` (`as_view`, the only way to
// `Mmio::relaxed`, rust/kernel/io.rs:1425) must both be in scope.
use kernel::io::mem::{DevresIoMem, IoMem};
use kernel::io::{Io, IoBase};
use kernel::sync::Arc;

use crate::banks::HVS_IOMEM_SIZE;

/// The guard of `DevresLt::try_access` derefs to `IoMem<'guard, N>`
/// (rust/kernel/devres.rs:396-407), not to an `IoMem<'static, N>`.
type HvsMem<'a> = IoMem<'a, HVS_IOMEM_SIZE>;

/// Registers of `hvs_dump` on a C0 HVS. Offsets must be ones upstream reads (its
/// `vc6_c_hvs_regs` / `vc6_d_hvs_regs`): a read of an unmapped HVS offset such as
/// 0x1004 is a bus fault that reboots the machine.
///
/// The tables differ per stepping because the same offset names different
/// registers. SCALER6_BAD_{COB,LBM,UPM,AXI} at 0x224..0x230 exist only on C0
/// (vc4_hvs.c:143-146). On D0 that window is the PI_CMP CSC bank
/// (vc4_hvs.c:2383-2392): 0x224 = `SCALER_PI_CMP_CSC_BLUE1(0)`, 0x228 =
/// `SCALER_PI_CMP_CSC_BLUE_CLAMP(0)`, 0x22c and 0x230 are undefined, so its idle
/// 0xfff00000 (`PI_CMP_CSC_CLAMP_DEFAULT` in `pigra_regs::hvs::csc`) would read as
/// an error under the C0 name. The error registers of D0 (`vc6_d_hvs_regs`,
/// vc4_hvs.c:148-208) are FETCHER_STATUS, FETCH_STATUS and HANDLE_ERROR
/// (0x24/0x28/0x2c, the same offsets as on C0). `dump_body` picks the table by
/// `HVS_STEPPING_RAW`.
const NAMED_OFFSETS_C0: &[(&str, u32)] = &[
    ("SCALER6_CONTROL",        crate::pigra_regs::hvs::SCALER6_CONTROL as u32),
    ("SCALER6_FETCHER_STATUS", crate::pigra_regs::hvs::SCALER6_FETCHER_STATUS as u32),
    ("SCALER6_FETCH_STATUS",   crate::pigra_regs::hvs::SCALER6_FETCH_STATUS as u32),
    ("SCALER6_HANDLE_ERROR",   crate::pigra_regs::hvs::SCALER6_HANDLE_ERROR as u32),
    ("SCALER6_BAD_COB",        crate::pigra_regs::hvs::SCALER6_BAD_COB as u32),
    ("SCALER6_BAD_LBM",        crate::pigra_regs::hvs::SCALER6_BAD_LBM as u32),
    ("SCALER6_BAD_UPM",        crate::pigra_regs::hvs::SCALER6_BAD_UPM as u32),
    ("SCALER6_BAD_AXI",        crate::pigra_regs::hvs::SCALER6_BAD_AXI as u32),
    ("SCALER6_DISP0_STATUS",   crate::pigra_regs::hvs::SCALER6_DISP0_STATUS as u32),
    ("SCALER6_DISP0_LPTRS",    crate::pigra_regs::hvs::SCALER6_DISP0_LPTRS as u32),
];

const NAMED_OFFSETS_D0: &[(&str, u32)] = &[
    ("SCALER6_CONTROL",        crate::pigra_regs::hvs::SCALER6_CONTROL as u32),
    ("SCALER6_FETCHER_STATUS", crate::pigra_regs::hvs::SCALER6_FETCHER_STATUS as u32),
    ("SCALER6_FETCH_STATUS",   crate::pigra_regs::hvs::SCALER6_FETCH_STATUS as u32),
    ("SCALER6_HANDLE_ERROR",   crate::pigra_regs::hvs::SCALER6_HANDLE_ERROR as u32),
    ("PI_CMP_CSC_BLUE1(0)",       crate::pigra_regs::hvs::csc::PI_CMP_CSC_BLUE1_BASE as u32),
    ("PI_CMP_CSC_BLUE_CLAMP(0)",  crate::pigra_regs::hvs::csc::PI_CMP_CSC_BLUE_CLAMP_BASE as u32),
    ("SCALER6D_DISP0_STATUS",  crate::pigra_regs::hvs::SCALER6D_DISP0_STATUS as u32),
    ("SCALER6D_DISP0_LPTRS",   crate::pigra_regs::hvs::SCALER6D_DISP0_LPTRS as u32),
    // The background fill colour, an ARGB64 value in two words: BGND0
    // (vc4_regs.h:727) and BGND1 (vc4_regs.h:734). It is how
    // `ABLATION_BGND_MARKER` can be checked: a healthy frame never shows the
    // background.
    ("SCALER6D_DISP0_BGND0",   crate::pigra_regs::hvs::SCALER6D_DISP0_BGND0 as u32),
    ("SCALER6D_DISP0_BGND1",   crate::pigra_regs::hvs::SCALER6D_DISP0_BGND1 as u32),
    // Which channels run their gamma table and matrix (vc4_hvs.c:207).
    ("SCALER6D_DITHERGAMMA",   crate::pigra_regs::hvs::colour::SCALER6D_DITHERGAMMA as u32),
];

/// Backing data of the debugfs files. The Arc clone of the HVS Devres keeps
/// reads safe after the probe's own reference moved into `PigraDrmDriver`.
pub(crate) struct HvsDump {
    pub(crate) hvs: Arc<DevresIoMem<HVS_IOMEM_SIZE>>,
    /// This bind's `drm_device`, for `drm_dev_enter` only. It outlives every
    /// read: `_debugfs` is `PigraDrmDriver`'s first field, so its drop (file
    /// removal waits for active readers) precedes the `drm` field's
    /// `drm_dev_put`.
    pub(crate) drm: *mut bindings::drm_device,
}

// SAFETY: Arc<DevresIoMem<_>> is Send+Sync because Devres<T> is Send+Sync
// for T: Send+Sync (rust/kernel/devres.rs:365-368); IoMem<'a, N> holds a
// `&Device<Bound>` and an `MmioRaw` (Send+Sync, rust/kernel/io.rs:204-206).
// Debugfs callbacks run from arbitrary process context (`cat`); the
// Devres::try_access path performs RCU-protected revocation checks, so a
// concurrent rmmod can safely revoke the mapping while a read is in flight.
// `drm` is only passed to `drm_dev_enter`, which is callable from any
// context on a live device (see the field comment for the lifetime).
unsafe impl Send for HvsDump {}
unsafe impl Sync for HvsDump {}

/// Debugfs register reads refused after `drm_dev_unplug` since module load.
/// Rises only when a register file is read during `PinnedDrop`, between the
/// unplug and the file removal.
pub(crate) static DEBUGFS_AFTER_UNPLUG: AtomicU32 = AtomicU32::new(0);

/// Runs `body` inside `drm_dev_enter`/`drm_dev_exit`, as upstream brackets every
/// register dump (`vc4_debugfs_regset32`, vc4_debugfs.c:45-46/:50;
/// `vc4_hdmi_debugfs_regs`, vc4_hdmi.c:157-158/:173). `PinnedDrop` starts with
/// `drm_dev_unplug`, whose `synchronize_srcu` (drm_drv.c:492, called at
/// drm_drv.c:507) waits for a read already inside; a later read prints
/// `unplugged` and touches no register while the statics are nulled and the
/// clocks disabled. It is a line and not upstream's -ENODEV because the kernel's
/// Rust seq writer always returns 0 (rust/kernel/debugfs/file_ops.rs:109-121).
pub(crate) fn entered(
    this: &HvsDump,
    f: &mut fmt::Formatter<'_>,
    body: impl FnOnce(&mut fmt::Formatter<'_>) -> fmt::Result,
) -> fmt::Result {
    let mut idx: core::ffi::c_int = 0;
    // SAFETY: `this.drm` is live for the whole read (field comment); `idx` is
    // a valid out-pointer.
    if !unsafe { bindings::drm_dev_enter(this.drm, &mut idx) } {
        DEBUGFS_AFTER_UNPLUG.fetch_add(1, Ordering::Relaxed);
        return writeln!(f, "unplugged");
    }
    let ret = body(f);
    // SAFETY: pairs the successful `drm_dev_enter` above.
    unsafe { bindings::drm_dev_exit(idx) };
    ret
}

/// Read callback for `Dir::read_callback_file`, which needs a non-capturing
/// function item.
pub(crate) fn dump_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    entered(this, f, |f| dump_body(this, f))
}

fn dump_body(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    let Some(guard) = this.hvs.try_access() else {
        return writeln!(f, "hvs: unmapped (devres revoked)");
    };
    let iomem: &HvsMem<'_> = &*guard;
    // Clocked: inside `entered` (module header).
    // Same values as `plane_update::load_stepping` (0 = C0, 1 = D0). With any
    // other (u32::MAX before probe) no table is known to be right, so nothing is
    // read.
    let (stepping_label, table) = match crate::plane_update::HVS_STEPPING_RAW
        .load(core::sync::atomic::Ordering::Acquire)
    {
        0 => ("C0", NAMED_OFFSETS_C0),
        1 => ("D0", NAMED_OFFSETS_D0),
        raw => return writeln!(f, "stepping = unknown (raw={raw:#x})"),
    };
    writeln!(f, "stepping = {stepping_label}")?;
    for &(name, offset) in table {
        match iomem.as_view().relaxed().try_read32(offset as usize) {
            Ok(val) => writeln!(f, "{name} = {val:#010x}")?,
            Err(_) => writeln!(f, "{name} = <out-of-bounds>")?,
        }
    }
    // `SCALER6_CONTROL.DSP1_TARGET` decoded: the HVS channel 1 output mux
    // (0 = HDMI1, 2 = TXP1; vc4_kms.c:375-389) that the commit tail programs.
    writeln!(
        f,
        "dsp1_target = {}",
        match iomem
            .as_view()
            .relaxed()
            .try_read32(crate::pigra_regs::hvs::SCALER6_CONTROL)
        {
            Ok(v) => ((v & crate::pigra_regs::hvs::control::DSP1_TARGET_MASK)
                >> crate::pigra_regs::hvs::control::DSP1_TARGET_SHIFT) as i32,
            Err(_) => -1,
        }
    )?;
    // `SCALER6_CONTROL` decoded: expected `hvs_en=1 pf_lines=8 max_reqs=15`
    // (`vc6_hvs_hw_init`, vc4_hvs.c:2517-2520), and how many times the bind-time
    // init found `HVS_EN = 0` and ran the whole of it
    // (`plane_update::HVS_HW_INIT_RUNS`).
    match iomem
        .as_view()
        .relaxed()
        .try_read32(crate::pigra_regs::hvs::SCALER6_CONTROL)
    {
        Ok(raw) => {
            let c = crate::mirror::pigra_hvs::decode_control(raw);
            writeln!(
                f,
                "SCALER6_CONTROL hvs_en={} pf_lines={} max_reqs={} hw_init_runs={}",
                c.hvs_en as u8,
                c.pf_lines,
                c.max_reqs,
                crate::plane_update::HVS_HW_INIT_RUNS
                    .load(core::sync::atomic::Ordering::Relaxed),
            )?;
        }
        Err(_) => writeln!(f, "SCALER6_CONTROL <out-of-bounds>")?,
    }
    // Stale dlists freed by force (`plane_alloc::DLIST_FORCED_REUSE_COUNT`, expected 0);
    // moves of a plane between channels; refused handle get/put/lookups (must
    // read 0); flushes whose words disagreed with the CRTC's allocation (must
    // read 0); the high-water mark of dlist handles.
    {
        use core::sync::atomic::Ordering::Relaxed;
        writeln!(
            f,
            "DLIST_FORCED_REUSE = {} PLANE_CHANNEL_MOVES={} HW_REF_REJECTED={} DLIST_WRITTEN_MISMATCH={} DLIST_HANDLES_HWM={}/{}",
            crate::plane_alloc::DLIST_FORCED_REUSE_COUNT.load(Relaxed),
            crate::plane_update::PLANE_CHANNEL_MOVES.load(Relaxed),
            crate::plane_alloc::HW_REF_REJECTED.load(Relaxed),
            crate::plane_update::DLIST_WRITTEN_MISMATCH.load(Relaxed),
            crate::plane_alloc::DLIST_HANDLES_HWM.load(Relaxed),
            crate::plane_alloc::DLIST_HANDLES,
        )?;
    }
    // Lost updates of `CTRL1`'s read-modify-write per channel (see
    // `plane_update::CTRL1_BGENB_CLOBBERED` / `CTRL1_RMW_OVERLAP`), 0 when
    // healthy, and `bg_fill_wanted`, the flag the EOF IRQ writes into
    // `CTRL1.BGENB` (`plane_update::BG_FILL_WANTED`, vc4_hvs.c:1897).
    {
        use core::sync::atomic::Ordering::Relaxed;
        use crate::plane_update as pu;
        writeln!(
            f,
            "CTRL1_RACE bgenb_clobbered={},{} rmw_overlap={},{} bg_fill_wanted={},{}",
            pu::CTRL1_BGENB_CLOBBERED[0].load(Relaxed),
            pu::CTRL1_BGENB_CLOBBERED[1].load(Relaxed),
            pu::CTRL1_RMW_OVERLAP[0].load(Relaxed),
            pu::CTRL1_RMW_OVERLAP[1].load(Relaxed),
            u8::from(pu::BG_FILL_WANTED[0].load(Relaxed)),
            u8::from(pu::BG_FILL_WANTED[1].load(Relaxed)),
        )?;
    }
    // Interlace counters, per instance where they are per pipe
    // (`mode_configure::PV_INT_CFG`, `plane_update::SCANOUT_INT` /
    // `SCANOUT_ODD`), global for the encoder check (`ODDH_FIX`, `ODDH_EINVAL`).
    {
        use core::sync::atomic::Ordering::Relaxed;
        use crate::mode_configure as mc;
        use crate::plane_update as pu;
        writeln!(
            f,
            "INTERLACE pv_int_cfg={},{} scanout_int={},{} scanout_odd={},{} oddh_fix={} oddh_einval={}",
            mc::PV_INT_CFG[0].load(Relaxed),
            mc::PV_INT_CFG[1].load(Relaxed),
            pu::SCANOUT_INT[0].load(Relaxed),
            pu::SCANOUT_INT[1].load(Relaxed),
            pu::SCANOUT_ODD[0].load(Relaxed),
            pu::SCANOUT_ODD[1].load(Relaxed),
            mc::ODDH_FIX.load(Relaxed),
            mc::ODDH_EINVAL.load(Relaxed),
        )?;
    }
    // Plane `.atomic_check` refusals by reason (`plane_update::CheckReject`; the
    // same reasons go to dmesg at `drm.debug=0x04`). Only non-zero ones are
    // listed.
    {
        use core::sync::atomic::Ordering::Relaxed;
        use crate::plane_update as pu;
        let total = pu::PLANE_CHECK_REJECTS
            .iter()
            .fold(0u32, |acc, c| acc.saturating_add(c.load(Relaxed)));
        write!(f, "PLANE_CHECK_REJECTED = {total}")?;
        for why in pu::CheckReject::ALL {
            let n = pu::PLANE_CHECK_REJECTS[why as usize].load(Relaxed);
            if n != 0 {
                write!(f, " [{}]:{}", why.name().to_str().unwrap_or("?"), n)?;
            }
        }
        writeln!(f)?;
    }
    // Accesses `RawPtrBank` refused because the offset is outside the bank's DT
    // `reg` window. `MmioBank::read32` cannot return an error, so this counter
    // and a one-shot `pr_err_once!` report it. 0 when healthy.
    {
        let (reads, writes) = crate::mmio_adapter::mmio_oob_counts();
        writeln!(
            f,
            "MMIO_OOB = {} reads={} writes={}",
            reads + writes,
            reads,
            writes
        )?;
    }
    // The diagnostic knobs this build was compiled with. `srcversion` does not
    // cover .rs files, so this line is what tells two builds apart.
    writeln!(
        f,
        "ABLATIONS = bgnd_marker={}",
        crate::plane_update::ABLATION_BGND_MARKER as u8,
    )?;
    // Dlist content-diff masks (see plane_update.rs).
    {
        use core::sync::atomic::Ordering::Relaxed;
        use crate::plane_update as pu;
        write!(f, "DLIST_CHANGE_MASKS =")?;
        for k in 0..pu::DLIST_CHANGE_MASKS.len() {
            let c = pu::DLIST_CHANGE_MASK_COUNTS[k].load(Relaxed);
            if c != 0 {
                write!(f, " {:#x}:{}", pu::DLIST_CHANGE_MASKS[k].load(Relaxed), c)?;
            }
        }
        writeln!(
            f,
            " overflow={} len_changes={}",
            pu::DLIST_MASK_OVERFLOW.load(Relaxed),
            pu::DLIST_LEN_CHANGE_COUNT.load(Relaxed),
        )?;
        // The `EOF_*` lines below are sampled only while `verbose` is set; without
        // it their counts stand still and say nothing.
        writeln!(f, "EOF_SAMPLING = {}", if crate::verbose::enabled() { "on" } else { "off" })?;
        // Values seen in the fetch and error status registers, per frame.
        for (reg, label) in ["FETCHER_STATUS", "FETCH_STATUS", "HANDLE_ERROR"]
            .iter()
            .enumerate()
        {
            write!(f, "EOF_{label} =")?;
            for k in 0..8 {
                let c = pu::EOF_STATUS_COUNTS[reg][k].load(Relaxed);
                if c != 0 {
                    write!(f, " {:#x}:{}", pu::EOF_STATUS_VALS[reg][k].load(Relaxed), c)?;
                }
            }
            writeln!(f, " overflow={}", pu::EOF_STATUS_OVERFLOW[reg].load(Relaxed))?;
        }
        // End-of-frame classes and a ring of raw STATUS words. `short` is an
        // aborted composition, visible as a flash.
        write!(
            f,
            "EOF_FRAMES healthy={} late_irq={} frcnt_skip={} short={} duplicate={} resync={} ring=",
            pu::EOF_FRAME_CLASS_COUNTS[0].load(Relaxed),
            pu::EOF_FRAME_CLASS_COUNTS[1].load(Relaxed),
            pu::EOF_FRAME_CLASS_COUNTS[2].load(Relaxed),
            pu::EOF_FRAME_CLASS_COUNTS[3].load(Relaxed),
            pu::EOF_FRAME_CLASS_COUNTS[4].load(Relaxed),
            pu::EOF_FRAME_CLASS_COUNTS[5].load(Relaxed),
        )?;
        for k in 0..8 {
            write!(f, " {:#x}", pu::EOF_ANOMALY_RING[k].load(Relaxed))?;
        }
        writeln!(f)?;
        // The `vc4_plane_calc_load` sums (vc4_plane.c:1028-1081) of the plane set
        // each channel's last full commit computed, first the sum of both
        // channels (upstream's global `load_state`, vc4_kms.c:725-748), then per
        // channel. For measurement only: on VC4_GEN_6_* upstream uses neither
        // sum, and neither does this driver.
        let hvs = [
            pu::COMMITTED_HVS_LOAD[0].load(Relaxed),
            pu::COMMITTED_HVS_LOAD[1].load(Relaxed),
        ];
        let membus = [
            pu::COMMITTED_MEMBUS_LOAD[0].load(Relaxed),
            pu::COMMITTED_MEMBUS_LOAD[1].load(Relaxed),
        ];
        writeln!(
            f,
            "hvs_load={} membus_load={} hvs_load_ch={},{} membus_load_ch={},{}",
            hvs[0].saturating_add(hvs[1]),
            membus[0].saturating_add(membus[1]),
            hvs[0],
            hvs[1],
            membus[0],
            membus[1],
        )?;
    }
    // Flip-event, PV vblank-IRQ and async-flip counters per PV instance
    // (`irq_handler.rs`), and two more compile-time diagnostic knobs.
    {
        use core::sync::atomic::Ordering::Relaxed;
        use crate::irq_handler as ih;
        writeln!(
            f,
            "CRTC_VBLANK flip_event_immediate={},{} flip_event_enable_held={},{} flip_event_disable_sent={},{} pv_vblank_enable={},{} pv_vblank_disable={},{} ablate_enable_bracket={} ablate_enable_event_in_flush={} async_flips={},{} async_flips_stored={},{} async_flips_superseded={},{} async_flips_fenced={},{} async_flips_refused={},{}",
            ih::FLIP_EVENT_IMMEDIATE[0].load(Relaxed),
            ih::FLIP_EVENT_IMMEDIATE[1].load(Relaxed),
            ih::FLIP_EVENT_ENABLE_HELD[0].load(Relaxed),
            ih::FLIP_EVENT_ENABLE_HELD[1].load(Relaxed),
            ih::FLIP_EVENT_DISABLE_SENT[0].load(Relaxed),
            ih::FLIP_EVENT_DISABLE_SENT[1].load(Relaxed),
            ih::PV_VBLANK_ENABLE[0].load(Relaxed),
            ih::PV_VBLANK_ENABLE[1].load(Relaxed),
            ih::PV_VBLANK_DISABLE[0].load(Relaxed),
            ih::PV_VBLANK_DISABLE[1].load(Relaxed),
            crate::mode_configure::PIGRA_DRM_ABLATE_ENABLE_DISABLE_BRACKET as u8,
            ih::PIGRA_DRM_ABLATE_ENABLE_EVENT_IN_FLUSH as u8,
            ih::ASYNC_FLIPS[0].load(Relaxed),
            ih::ASYNC_FLIPS[1].load(Relaxed),
            ih::ASYNC_FLIPS_STORED[0].load(Relaxed),
            ih::ASYNC_FLIPS_STORED[1].load(Relaxed),
            ih::ASYNC_FLIPS_SUPERSEDED[0].load(Relaxed),
            ih::ASYNC_FLIPS_SUPERSEDED[1].load(Relaxed),
            ih::ASYNC_FLIPS_FENCED[0].load(Relaxed),
            ih::ASYNC_FLIPS_FENCED[1].load(Relaxed),
            ih::ASYNC_FLIPS_REFUSED[0].load(Relaxed),
            ih::ASYNC_FLIPS_REFUSED[1].load(Relaxed),
        )?;
    }
    // The HDMI runtime-PM state and its counters, one line per HDMI. Atomics and
    // PM words only: no HDMI register, and nothing that sleeps, since the
    // `try_access` guard is an RCU read-side section.
    crate::hdmi_pm::dump_lines(f)?;
    Ok(())
}

// ---------------------------------------------------------------------------
// The VC4_GEN_6_* files of `vc4_hvs_debugfs_init` (vc4_hvs.c:2106-2140):
// `hvs_dlists` (:2121), `hvs_upm` (:2122), `gamma` (:2124), `hvs_lbm` (:2132) and
// `hvs_dlist_allocs` (:2136). They sit next to `hvs_dump` because this driver has
// no `drm_driver.debugfs_init`.
// ---------------------------------------------------------------------------

/// `hvs_dlists`, mirror of `vc6_hvs_debugfs_dlist` (vc4_hvs.c:288-335): for each
/// channel that is not DISABLED or EOF, walk the dlist RAM from the latched head
/// (`SCALER6_DISPX_DL.LACT`) following each entry's size field until the END
/// word.
pub(crate) fn dlists_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    entered(this, f, |f| dlists_body(this, f))
}

fn dlists_body(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    use crate::mirror::pigra_hvs::channel::{extract_dl_lact, status_reg};
    use crate::mirror::pigra_hvs::probe::Stepping;
    use crate::pigra_regs::hvs::{
        dispx_status, dlist::ctl0, scaler6_dispx_dl_c0, scaler6_dispx_dl_d0, HVS_NUM_CHANNELS,
        SCALER5_DLIST_START, SCALER6_CXM_SIZE,
    };
    /// Bytes per dlist word (`readl((u32 __iomem *)vc4->hvs->dlist + j)`).
    const DLIST_WORD_BYTES: usize = 4;

    let Some(guard) = this.hvs.try_access() else {
        return writeln!(f, "hvs: unmapped (devres revoked)");
    };
    let iomem: &HvsMem<'_> = &*guard;
    // Clocked: inside `entered` (module header).
    let Ok(stepping) = crate::plane_update::load_stepping() else {
        return writeln!(f, "stepping = unknown");
    };
    // `hvs->dlist_mem_size` is `HVS_READ(SCALER6_CXM_SIZE)` on gen6
    // (vc4_hvs.c:2191, stored at :2209); read here from the register.
    let Ok(dlist_mem_size) = iomem.as_view().relaxed().try_read32(SCALER6_CXM_SIZE) else {
        return writeln!(f, "SCALER6_CXM_SIZE = <out-of-bounds>");
    };
    // vc4_hvs.c:299 `for (i = 0; i < SCALER_CHANNELS_COUNT; i++)`.
    for i in 0..HVS_NUM_CHANNELS {
        let Ok(status) = iomem.as_view().relaxed().try_read32(status_reg(stepping, i)) else {
            writeln!(f, "HVS chan {i}: STATUS <out-of-bounds>")?;
            continue;
        };
        // vc4_hvs.c:303-309
        let mode = (status & dispx_status::MODE_MASK) >> dispx_status::MODE_SHIFT;
        if mode == dispx_status::MODE_DISABLED || mode == dispx_status::MODE_EOF {
            writeln!(f, "HVS chan {i} disabled")?;
            continue;
        }
        writeln!(f, "HVS chan {i}:")?;
        // vc4_hvs.c:313: `SCALER6_DISPX_DL(i)` depends on the stepping
        // (vc4_regs.h:640-642).
        let dl_off = match stepping {
            Stepping::C0 => scaler6_dispx_dl_c0(i),
            Stepping::D0 => scaler6_dispx_dl_d0(i),
        };
        let Ok(dl) = iomem.as_view().relaxed().try_read32(dl_off) else {
            writeln!(f, "HVS chan {i}: DL <out-of-bounds>")?;
            continue;
        };
        let active_dlist = extract_dl_lact(dl);
        let mut next_entry_start: u32 = 0;
        // vc4_hvs.c:317-331
        for j in active_dlist..dlist_mem_size {
            let off = SCALER5_DLIST_START + DLIST_WORD_BYTES * j as usize;
            let Ok(dlist_word) = iomem.as_view().relaxed().try_read32(off) else {
                writeln!(f, "dlist: {j:02}: <out-of-bounds>")?;
                break;
            };
            writeln!(f, "dlist: {j:02}: {dlist_word:#010x}")?;
            if next_entry_start == 0 || next_entry_start == j {
                if dlist_word & ctl0::END != 0 {
                    break;
                }
                // `SCALER_CTL0_SIZE` (vc4_regs.h:1200, bits 29:24) is the same
                // field as `SCALER6_CTL0_NEXT` here.
                next_entry_start = j + ((dlist_word & ctl0::NEXT_MASK) >> ctl0::NEXT_SHIFT);
            }
        }
    }
    Ok(())
}

/// Prints one `handle %u: refcount %u, size %zu [%08llx + %08llx]` line, the
/// per-handle format of `vc6_hvs_debugfs_upm_allocs` and
/// `vc4_hvs_debugfs_lbm_allocs` (vc4_hvs.c:350-352, :401-403). A free handle
/// prints zeros, as upstream's release clears `start`, `size` and `size`
/// (vc4_plane.c:387-415). `unit` scales pool units to what upstream's `drm_mm`
/// counts (UPM: bytes; LBM: LBM units).
fn handle_line(
    f: &mut fmt::Formatter<'_>,
    handle: u16,
    snap: Option<crate::mirror::pigra_hvs::range_alloc::Alloc>,
    unit: u64,
) -> fmt::Result {
    let (refcount, start, len) = match snap {
        Some(a) => (a.refcount, u64::from(a.start) * unit, u64::from(a.len) * unit),
        None => (0, 0, 0),
    };
    // `refcount->size` is the requested size, equal to the node size: every
    // request is placed exactly (UPM sizes are word multiples, LBM align 1).
    writeln!(f, "handle {handle}: refcount {refcount}, size {len} [{start:08x} + {len:08x}]")
}

/// `hvs_upm`, mirror of `vc6_hvs_debugfs_upm_allocs` (vc4_hvs.c:337-356): one
/// line per UPM handle `1..=VC4_NUM_UPM_HANDLES` (:348), in bytes as upstream's
/// `upm_mm` (`drm_mm_init(…, 1024 * HVS_UBM_WORD_SIZE)`, vc4_hvs.c:2267). Reads
/// the allocator only, no MMIO.
pub(crate) fn upm_callback(_this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    use crate::mirror::pigra_hvs::upm::MAX_UPM_HANDLES;
    use crate::pigra_regs::hvs::HVS_UBM_WORD_SIZE;

    writeln!(f, "UPM Handles:")?;
    for handle in 1..=MAX_UPM_HANDLES {
        handle_line(
            f,
            handle,
            crate::plane_alloc::upm_snapshot(handle),
            HVS_UBM_WORD_SIZE as u64,
        )?;
    }
    Ok(())
}

/// `hvs_lbm`, mirror of `vc4_hvs_debugfs_lbm_allocs` (vc4_hvs.c:388-407). Its
/// loop is `for (i = 0; i < VC4_NUM_LBM_HANDLES; i++)` (:399), i.e. handles 0 to
/// 63: handle 0 (never allocated) prints zeros and handle 64 is not listed, as
/// upstream, whose ida hands out 1..=64 (vc4_plane.c:1132-1134). LBM units.
pub(crate) fn lbm_callback(_this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    /// LBM `drm_mm` counts in LBM units (vc4_hvs.c:2254), as the pool does.
    const LBM_UNIT: u64 = 1;
    writeln!(f, "LBM Handles:")?;
    for i in 0..crate::plane_alloc::LBM_HANDLES {
        let Ok(handle) = u16::try_from(i) else {
            break;
        };
        handle_line(f, handle, crate::plane_alloc::lbm_snapshot(handle), LBM_UNIT)?;
    }
    Ok(())
}

/// `gamma`: the D0 gamma tables as the hardware holds them (vc4_hvs.c:422-497,
/// registered on D0 only, :2123-2124).
pub(crate) fn gamma_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    entered(this, f, |f| {
        // Published before this file exists and cleared after `entered` closed
        // (`driver.rs`). Runtime offsets: `KernelBank` takes constant ones only.
        let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
        if base.is_null() {
            return writeln!(f, "hvs: unmapped");
        }
        let bank = crate::mmio_adapter::RawPtrBank::new(base, HVS_IOMEM_SIZE);
        crate::mirror::pigra_hvs::colour::write_gamma_text(&bank, f)
    })
}

/// `hvs_dlist_allocs`, mirror of `vc4_hvs_debugfs_dlist_allocs`
/// (vc4_hvs.c:358-386): every node of the dlist pool in address order
/// (`drm_mm_nodes`, :372-374; a stale node is still allocated, so it is listed
/// here too), then the stale ones with their channel and FRCNT stamp (:376-381).
/// Upstream allocates its two PPF filter kernels from the same `dlist_mm`
/// (vc4_hvs.c:583); here they have fixed places
/// (`dlist_ram::{LINEAR,NEAREST}_KERNEL`) and are listed as nodes, so that the
/// counts compare one to one with vc4. Reads the allocator only, no MMIO.
pub(crate) fn dlist_allocs_callback(_this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    use crate::mirror::pigra_hvs::dlist_ram::{LINEAR_KERNEL, NEAREST_KERNEL};
    use crate::mirror::pigra_hvs::range_alloc::Span;
    use crate::plane_alloc::{DLIST_NODES_MAX, StaleNode, dlist_nodes};
    /// The two filter kernels listed with the pool nodes.
    const KERNELS: usize = 2;
    const NONE: Span = Span { start: 0, len: 0 };

    let mut nodes = [NONE; DLIST_NODES_MAX + KERNELS];
    let mut stale = [StaleNode {
        span: NONE,
        channel: 0,
        target_frame_count: 0,
    }; DLIST_NODES_MAX];
    let (n_pool, n_stale) = dlist_nodes(&mut nodes[..DLIST_NODES_MAX], &mut stale);
    for (dst, k) in nodes[n_pool..].iter_mut().zip([LINEAR_KERNEL, NEAREST_KERNEL]) {
        *dst = Span {
            start: k.start,
            len: k.len,
        };
    }
    // Pool nodes come in slot order: sort by start (insertion sort, no
    // allocation), the order `drm_mm_nodes` walks.
    let list = &mut nodes[..n_pool + KERNELS];
    for i in 1..list.len() {
        let mut j = i;
        while j > 0 && list[j - 1].start > list[j].start {
            list.swap(j - 1, j);
            j -= 1;
        }
    }

    writeln!(f, "Allocated nodes:")?;
    for n in list.iter() {
        writeln!(f, "node [{:08x} + {:08x}]", n.start, n.len)?;
    }
    writeln!(f, "Stale nodes:")?;
    for s in &stale[..n_stale] {
        writeln!(
            f,
            "node [{:08x} + {:08x}] channel {} frcnt {}",
            s.span.start, s.span.len, s.channel, s.target_frame_count,
        )?;
    }
    Ok(())
}

/// Upstream's `crtc_regs` regset (vc4_crtc.c:67-81), in its order, names and
/// offsets (vc4_regs.h:145-226). Every read is a plain `readl` of the PV bank, as
/// `drm_print_regset32` does (drm_print.c:389-393).
const CRTC_REGS: &[(&str, usize)] = {
    use crate::pigra_regs::pv::{
        PV_CONTROL, PV_HACT_ACT, PV_HORZA, PV_HORZB, PV_INTEN, PV_INTSTAT, PV_STAT, PV_V_CONTROL,
        PV_VERTA, PV_VERTA_EVEN, PV_VERTB, PV_VERTB_EVEN, PV_VSYNCD_EVEN,
    };
    &[
        ("PV_CONTROL", PV_CONTROL),         // vc4_crtc.c:68
        ("PV_V_CONTROL", PV_V_CONTROL),     // :69
        ("PV_VSYNCD_EVEN", PV_VSYNCD_EVEN), // :70
        ("PV_HORZA", PV_HORZA),             // :71
        ("PV_HORZB", PV_HORZB),             // :72
        ("PV_VERTA", PV_VERTA),             // :73
        ("PV_VERTB", PV_VERTB),             // :74
        ("PV_VERTA_EVEN", PV_VERTA_EVEN),   // :75
        ("PV_VERTB_EVEN", PV_VERTB_EVEN),   // :76
        ("PV_INTEN", PV_INTEN),             // :77
        ("PV_INTSTAT", PV_INTSTAT),         // :78
        ("PV_STAT", PV_STAT),               // :79
        ("PV_HACT_ACT", PV_HACT_ACT),       // :80
    ]
};

/// The width `drm_print_regset32` pads every name to: the longest name of the
/// set (drm_print.c:386-387), so a line reads `%*s = 0x%08x` (:390-392).
const CRTC_REGS_NAME_WIDTH: usize = {
    let mut w = 0;
    let mut i = 0;
    while i < CRTC_REGS.len() {
        if CRTC_REGS[i].0.len() > w {
            w = CRTC_REGS[i].0.len();
        }
        i += 1;
    }
    w
};

/// `crtc{0,1}_regs` body: `vc4_debugfs_regset32` (vc4_debugfs.c:37-53) over PV
/// `instance`'s bank, under the BCM2712 `debugfs_name`s of `bcm2712_pv0_data` and
/// `bcm2712_pv1_data` (vc4_crtc.c:1334, :1348), registered per CRTC at late
/// register (vc4_crtc.c:1176-1177). The text is the same as vc4's, so the two can
/// be compared with diff. No runtime PM: the PV has none, nor a clock
/// (hdmi_debug.rs header); [`entered`] is upstream's `drm_dev_enter`
/// (vc4_debugfs.c:45-50). An offset outside the mapped size is refused and
/// counted in `MMIO_OOB`. Upstream has no "unmapped" case (the regset exists only
/// for a bound CRTC); this prints one line when PV `instance` was not acquired.
fn crtc_regs_body(f: &mut fmt::Formatter<'_>, instance: usize) -> fmt::Result {
    use crate::irq_handler::{PV_BANK_BASE, PV_BANK_SIZE};
    use crate::mmio_adapter::RawPtrBank;
    use crate::pigra_asm::MmioBank;

    let ptr = PV_BANK_BASE[instance].load(Ordering::Acquire);
    if ptr.is_null() {
        return writeln!(f, "crtc{instance}: unmapped");
    }
    let bank = RawPtrBank::new(ptr, PV_BANK_SIZE[instance].load(Ordering::Acquire));
    for &(name, offset) in CRTC_REGS {
        writeln!(
            f,
            "{name:>width$} = 0x{val:08x}",
            width = CRTC_REGS_NAME_WIDTH,
            val = bank.read32(offset),
        )?;
    }
    Ok(())
}

/// `crtc0_regs` read callback (PV0, HDMI0).
pub(crate) fn crtc0_regs_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    entered(this, f, |f| crtc_regs_body(f, 0))
}

/// `crtc1_regs` read callback (PV1, HDMI1).
pub(crate) fn crtc1_regs_callback(this: &HvsDump, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    entered(this, f, |f| crtc_regs_body(f, 1))
}
