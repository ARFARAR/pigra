// SPDX-License-Identifier: GPL-2.0

//! `PigraDrmDriver`, the platform driver of the BCM2712 display.
//!
//! Binds to the HVS node (`brcm,bcm2712-hvs`) and takes the MMIO banks and clocks
//! of the HVS, of both pixelvalves and of both HDMI controllers (sibling nodes).
//! Probe runs what `vc4_drm_bind` and its component binds run: clocks, banks, HDMI
//! runtime PM, modeset objects, HVS setup, the quiesce of a pipe the firmware left
//! running, the vblank IRQs, then `drm_dev_register` and the in-kernel client.
//! `PinnedDrop` undoes it.

// `as_char_ptr` lives on the `CStrExt` trait.
use kernel::str::CStrExt;

use kernel::bindings;
use kernel::c_str;
use kernel::clk::Clk;
use kernel::device::{Core, Device};
// `IoBase` brings `as_view()` for the HVS base address taken in probe;
// `DevresIoMem` is the devres form of `IoMem` (rust/kernel/io/mem.rs:263, :305).
use kernel::io::mem::DevresIoMem;
use kernel::io::{IoBackend, IoBase, MmioBackend};
use kernel::of;
use kernel::platform;
use kernel::prelude::*;
use kernel::sync::Arc;
use kernel::types::ScopeGuard;

use core::sync::atomic::{AtomicPtr, AtomicUsize, Ordering};

use crate::banks::{ForeignBank, ForeignClk, HVS_IOMEM_SIZE};
use crate::drm::PigraDrmDev;
use crate::mmio_adapter::KernelBank;

// ---------------------------------------------------------------------------
// HVS bank base for the FFI callbacks (plane_update, mode_configure, EOF IRQ),
// which have no `&Device<Bound>` for `Devres::access`. Stored in probe before the
// device is registered; valid until `_hvs: Arc<HvsDevres>` drops, before which
// PinnedDrop nulls it.
// ---------------------------------------------------------------------------
pub(crate) static HVS_BANK_BASE: AtomicPtr<u8> = AtomicPtr::new(core::ptr::null_mut());

/// Diagnostic knob, `false` in a normal build. `true` makes probe fail with
/// `EINVAL` where it would call `drm_dev_register`, so that the unwind of a failed
/// registration can be tested: it is the same `?` exit, and `drm_dev_register`
/// undoes its own partial work before it returns an error (drm_drv.c:1137-1155).
pub(crate) const PIGRA_DRM_ABLATE_FAIL_REGISTER: bool = false;

/// The four named clocks of one HDMI device, acquired (never enabled) with
/// `clk_get` on that device as `vc5_hdmi_init_resources` takes them
/// (vc4_hdmi.c:3113-3135). Their enables belong to the runtime callbacks
/// (`hdmi_pm.rs`: HSM and audio, vc4_hdmi.c:3202, :3221) and the modeset (BVB,
/// :1562); the CEC clock is only read (:258). Each `ForeignClk` drop is a
/// `clk_put`.
struct HdmiClocks {
    _hsm: ForeignClk,
    _bvb: ForeignClk,
    _audio: ForeignClk,
    _cec: ForeignClk,
}

/// `HdmiClocks` of HDMI `inst` on `hdmi` (its looked-up device), published in the
/// clock statics below; `None` for an instance without a device. A failed lookup
/// on an existing device fails the probe, as a failed `devm_clk_get` fails
/// `vc4_hdmi_bind` (vc4_hdmi.c:3113-3135).
fn acquire_hdmi_clocks(
    dev: &Device<Core<'_>>,
    inst: usize,
    hdmi: *mut core::ffi::c_void,
) -> Result<Option<HdmiClocks>> {
    if hdmi.is_null() {
        return Ok(None);
    }
    let named = |name: &'static kernel::str::CStr| {
        ForeignClk::acquire(hdmi, name).inspect_err(|e| {
            dev_err!(dev, "pigra-drm: HDMI{} clock {:?} lookup failed: {}\n", inst, name, e.to_errno());
        })
    };
    let clks = HdmiClocks {
        _hsm: named(c_str!("hdmi"))?,
        _bvb: named(c_str!("bvb"))?,
        _audio: named(c_str!("audio"))?,
        _cec: named(c_str!("cec"))?,
    };
    dev_verbose!(
        dev,
        "pigra-drm: HDMI{} clocks acquired: hsm={}Hz bvb={}Hz audio={}Hz cec={}Hz\n",
        inst,
        clks._hsm.rate_hz(),
        clks._bvb.rate_hz(),
        clks._audio.rate_hz(),
        clks._cec.rate_hz(),
    );
    HDMI_HSM_CLK[inst].store(clks._hsm.raw_ptr(), Ordering::Release);
    HDMI_BVB_CLK[inst].store(clks._bvb.raw_ptr(), Ordering::Release);
    HDMI_AUDIO_CLK[inst].store(clks._audio.raw_ptr(), Ordering::Release);
    HDMI_CEC_CLK[inst].store(clks._cec.raw_ptr(), Ordering::Release);
    Ok(Some(clks))
}

/// A probe guard over one HDMI instance: its cleanup runs with the instance
/// on an early exit, `dismiss` hands the instance back.
type InstGuard = ScopeGuard<usize, fn(usize)>;

/// A device reference `pigra_foreign_node_get_device` took for an HDMI
/// device, put on drop unless [`Self::into_raw`] moved it into
/// `HDMI_PDEV_PTR` (whose owner is then `pm_runtime_disable_hdmi`). Null for
/// an instance without a platform device.
struct HdmiDevRef(*mut core::ffi::c_void);

impl HdmiDevRef {
    /// Probe's first step: HDMI `inst`'s device and its binding. No device (a
    /// node disabled in DT, deviation DEV-73, or absent, deviation DEV-100) is a
    /// head without runtime PM (`Ok` of a null ref, logged); a device not bound
    /// yet defers the probe, one bound elsewhere refuses it (the shim logs both).
    fn lookup_bound(
        dev: &Device<Core<'_>>,
        probing: *mut bindings::device,
        inst: usize,
        compatible: &'static kernel::str::CStr,
    ) -> Result<Self> {
        let mut raw: *mut core::ffi::c_void = core::ptr::null_mut();
        // SAFETY: valid out-pointer; on failure the shim leaves it NULL and
        // takes no reference.
        let rc = unsafe { pigra_foreign_node_get_device(compatible.as_char_ptr(), &mut raw) };
        let this = Self(if rc == 0 { raw } else { core::ptr::null_mut() });
        if this.0.is_null() {
            dev_verbose!(
                dev,
                "pigra-drm: HDMI{} has no platform device — head without runtime PM: modesets refused, connector disconnected\n",
                inst
            );
            return Ok(this);
        }
        // SAFETY: `probing` is this probe's device, `this.0` a live device
        // we hold a reference on; scalar instance.
        let rc = unsafe { pigra_hdmi_check_bound(probing.cast(), this.0, inst as u32) };
        if rc < 0 {
            return Err(Error::from_errno(rc));
        }
        Ok(this)
    }

    fn raw(&self) -> *mut core::ffi::c_void {
        self.0
    }

    fn into_raw(self) -> *mut core::ffi::c_void {
        let raw = self.0;
        core::mem::forget(self);
        raw
    }
}

impl Drop for HdmiDevRef {
    fn drop(&mut self) {
        // SAFETY: the lookup's reference (NULL is a no-op).
        unsafe { pigra_foreign_node_put_device(self.0) };
    }
}

/// Failure-path unwind of a PV vblank IRQ installed by probe; upstream requests it
/// with `devm_request_irq` in `vc4_crtc_bind` (vc4_crtc.c:1552), so a failed bind
/// frees it. A no-op when `inst`'s IRQ was never installed.
fn uninstall_pv_irq(inst: usize) {
    let sentinel = match inst {
        0 => crate::irq_handler::IRQ_DEV_ID_SENTINEL_PV0,
        _ => crate::irq_handler::IRQ_DEV_ID_SENTINEL_PV1,
    };
    let irq = crate::irq_handler::PV_IRQ_LINUX[inst].swap(0, Ordering::AcqRel);
    if irq != 0 {
        // SAFETY: `irq` and `sentinel` are exactly what probe passed to
        // `pigra_foreign_irq_install`; process context.
        unsafe {
            pigra_foreign_irq_uninstall(
                irq as core::ffi::c_int,
                sentinel as *mut core::ffi::c_void,
            )
        };
    }
}

/// The result of the vblank IRQ install of PV `inst`. A failure fails the bind, as
/// in `vc4_crtc_bind` (vc4_crtc.c:1552-1557), logged unless it is a deferral.
fn pv_irq_result(dev: &kernel::device::Device, inst: usize, rc: core::ffi::c_int) -> Result {
    kernel::error::to_result(rc).inspect_err(|e| {
        if *e != EPROBE_DEFER {
            dev_err!(dev, "pigra-drm: PV{} IRQ install failed: {:?}\n", inst, e);
        }
    })
}

/// Undo of probe's `pm_runtime_enable` on HDMI `inst` and the end of the device
/// pointer's life, for `PinnedDrop` and the failure path of probe. Upstream uses
/// `devm_pm_runtime_enable` (vc4_hdmi.c:3336), undone with the bind.
///
/// Order: a synchronous suspend first, since the disable alone cancels a pending
/// one (drivers/base/power/runtime.c:1443, `__pm_runtime_barrier`) and leaves the
/// HDMI active with its HSM and audio enables (deviation DEV-119); the disable; a
/// suspend by hand of a device still active; the DVP reset handle the resume took
/// (the devm undo of vc4_hdmi.c:3137); last the device reference of
/// `pigra_foreign_node_get_device`, at the pointer's last use, as
/// `of_find_device_by_node` requires (drivers/of/platform.c:31-32).
///
/// Returns whether there was a device: `false` (a no-op) when `HDMI_PDEV_PTR[inst]`
/// is null, i.e. the enable was never called.
fn pm_runtime_disable_hdmi(inst: usize) -> bool {
    let pdev = HDMI_PDEV_PTR[inst].swap(core::ptr::null_mut(), Ordering::AcqRel);
    if pdev.is_null() {
        return false;
    }
    // deviation DEV-119: run or wait for the suspend before the disable.
    let left_active = crate::hdmi_pm::unbind_suspend(inst);
    // The devm undo of the enable, vc4_hdmi.c:3336.
    // SAFETY: the `struct device *` probe enabled, still holding the
    // lookup's reference (released below, its last use); void.
    unsafe { pigra_drm_pm_runtime_disable(pdev) };
    if left_active {
        // deviation DEV-119
        crate::hdmi_pm::force_suspended(inst);
    }
    // SAFETY: scalar-in FFI (the shim range-checks and owns its handle, a
    // no-op when none was taken); then the lookup's reference, last use.
    unsafe {
        pigra_drm_hdmi_reset_control_put(inst as core::ffi::c_uint);
        pigra_foreign_node_put_device(pdev);
    }
    true
}

/// Failure-path reset of every module static probe publishes, so that none
/// survives a failed probe pointing into a mapping, clock or DRM object the unwind
/// has released. It runs last on that path (its guard is armed first), when its
/// readers are gone: the PV IRQ guards freed the vblank handlers; the HPD and CEC
/// IRQs and the audio children went before any HDMI bank or clock dropped. On an
/// exit before `drm_dev_register` that is `drm_dev`'s drmm release (its drop is the
/// last put, as no minor was ever openable, and `drm_dev` is declared after every
/// HDMI resource); on a register failure, where an opener may still hold the device
/// and defer that release, it is the register error closure, which runs the same
/// steps as PinnedDrop. Every other reader is a DRM hook or callback, and the
/// device never registered or was unplugged by the core (drm_drv.c:1137-1146).
/// `PinnedDrop` does the same nulling after a successful probe.
fn reset_probe_statics() {
    for inst in 0..crate::irq_handler::NUM_PV_INSTANCES {
        crate::irq_handler::DRM_CRTC_PTR[inst].store(core::ptr::null_mut(), Ordering::Release);
        crate::irq_handler::PV_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
        crate::irq_handler::PV_BANK_SIZE[inst].store(0, Ordering::Release);
    }
    for inst in 0..HDMI_PDEV_PTR.len() {
        for base in [
            &HDMI_CORE_BANK_BASE, &HDMI_DVP_BANK_BASE, &HDMI_HD_BANK_BASE, &HDMI_PHY_BANK_BASE,
            &HDMI_RM_BANK_BASE, &HDMI_CSC_BANK_BASE, &HDMI_RAM_BANK_BASE, &HDMI_CEC_BANK_BASE,
        ] {
            base[inst].store(core::ptr::null_mut(), Ordering::Release);
        }
        for size in [
            &HDMI_CORE_BANK_SIZE, &HDMI_DVP_BANK_SIZE, &HDMI_HD_BANK_SIZE, &HDMI_PHY_BANK_SIZE,
            &HDMI_RM_BANK_SIZE, &HDMI_CSC_BANK_SIZE, &HDMI_RAM_BANK_SIZE, &HDMI_CEC_BANK_SIZE,
        ] {
            size[inst].store(0, Ordering::Release);
        }
        for clk in [&HDMI_HSM_CLK, &HDMI_BVB_CLK, &HDMI_AUDIO_CLK, &HDMI_CEC_CLK] {
            clk[inst].store(core::ptr::null_mut(), Ordering::Release);
        }
    }
    // The per-HDMI BVB pair flags must start the next probe closed. The clocks are
    // already put here, so this only forgets (and logs) a pair a modeset left
    // open, and must run after the nulling above so that it cannot touch a clock.
    crate::mode_configure::bvb_close_open_pairs(/*clocks_live=*/ false);
    // Stop the dlist sweep and its HVS reads before the base they use goes.
    crate::plane_alloc::set_hw_live(false);
    // Published right after the base, so cleared right before it.
    crate::plane_update::HVS_STEPPING_RAW.store(u32::MAX, Ordering::Release);
    HVS_BANK_BASE.store(core::ptr::null_mut(), Ordering::Release);
}

// ---------------------------------------------------------------------------
// HDMI MMIO bases for the callbacks that have no Devres handle:
// `mode_configure::pigra_drm_configure_mode` (from the C `pigra_pipe_enable`), the
// InfoFrame, CEC and audio code and the runtime-PM callbacks. Published by probe
// before the device is registered; PinnedDrop nulls them, in reverse order, after
// the device is unplugged, the pipes are shut down and the IRQs are freed, and
// before the `ForeignBank` fields unmap them. So no reader can meet an unmapped
// bank.
//
// Arrays are indexed by HDMI instance: 0 = HDMI0 (brcm,bcm2712-hdmi0, required),
// 1 = HDMI1 (brcm,bcm2712-hdmi1, null when its node is absent), so callers must
// check the loaded pointer. The PV bases are in `irq_handler::PV_BANK_BASE`.
// ---------------------------------------------------------------------------
pub(crate) static HDMI_CORE_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_DVP_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_HD_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_PHY_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_RM_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
/// reg[4] "packet" (0x200 bytes): the `VC5_RAM` region with the 16 InfoFrame slots
/// (`VC5_RAM_REG(HDMI_RAM_PACKET_START, 0x000)`, vc4_hdmi_regs.h:511), used by
/// `pigra_hdmi::infoframe::write_infoframe`; upstream's `vc4_hdmi->ram_regs`
/// (`vc5_hdmi_init_resources`, vc4_hdmi.c:3104-3107).
pub(crate) static HDMI_RAM_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
// reg[6] "csc" (0x80 bytes; HDMI0's and HDMI1's have the same layout,
// vc4_hdmi_regs.h:527-534), used by `pigra_hdmi::csc::setup`, the mirror of
// vc5_hdmi_csc_setup. Without it the controller keeps the colour matrix the
// firmware left.
pub(crate) static HDMI_CSC_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];

/// Mapped byte length of the matching `HDMI_*_BANK_BASE[inst]` window, from its DT
/// `reg` entry (`ForeignBank::size_for_irq`). `RawPtrBank` checks every access
/// against it: a bank never published has size 0, which refuses every access and
/// shows up as `MMIO_OOB`. Not cleared in PinnedDrop: the base pointer decides
/// whether the bank is live, the size is only a bound.
pub(crate) static HDMI_CORE_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
pub(crate) static HDMI_DVP_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
pub(crate) static HDMI_HD_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
pub(crate) static HDMI_PHY_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
pub(crate) static HDMI_RM_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
pub(crate) static HDMI_CSC_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
/// Size of [`HDMI_RAM_BANK_BASE`]'s window (0x200 bytes). It bounds the slot walk
/// of `pigra_hdmi::infoframe::write_infoframe`: `RAM_PACKET_START + PACKET_STRIDE *
/// (id + 1)` reaches 0x240 for id 15, past the window.
pub(crate) static HDMI_RAM_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
/// reg[7] "cec" (0x7d510800 and 0x7d511000, 0x100 bytes; bcm2712.dtsi:468, :498):
/// the `VC5_CEC` region (vc4_hdmi_regs.h:513-525, :613-625) upstream maps in
/// `vc5_hdmi_init_resources` (vc4_hdmi.c:3083-3086). The CEC hard IRQ handlers
/// (`hdmi_cec.rs`) read it, so it is published before `pigra_drm_modeset_init`
/// requests the `cec-rx` and `cec-tx` lines and nulled only after
/// `pigra_drm_hdmi_cec_shutdown` freed them.
pub(crate) static HDMI_CEC_BANK_BASE: [AtomicPtr<u8>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_CEC_BANK_SIZE: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];

/// HDMI clock handles for the callbacks that have no driver data
/// (`configure_mode_inner`, the runtime-PM callbacks). Published by
/// `acquire_hdmi_clocks`, nulled in PinnedDrop before the owning `ForeignClk` fields
/// drop, whose `clk_put` invalidates the pointer. Index 0 = HDMI0, 1 = HDMI1; null
/// for an instance without a device, which configure_mode_inner refuses with ENODEV.
pub(crate) static HDMI_HSM_CLK: [AtomicPtr<core::ffi::c_void>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_BVB_CLK: [AtomicPtr<core::ffi::c_void>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
/// Clock handles of the audio and CEC code: `hdmi_audio.rs` reads the audio clock
/// rate in `prepare` (`audio_clock`, vc4_hdmi.c:1918) and `hdmi_cec.rs` the CEC
/// clock rate for the divider (`cec_clock`, :258).
pub(crate) static HDMI_AUDIO_CLK: [AtomicPtr<core::ffi::c_void>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];
pub(crate) static HDMI_CEC_CLK: [AtomicPtr<core::ffi::c_void>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];

/// Each HDMI's `struct device *`, bound to `pigra-hdmi` (checked by probe's first
/// step), while this driver's bind has its runtime PM enabled: stored with
/// `pm_runtime_enable` (vc4_hdmi.c:3336) after the HDMI banks, clocks and CEC bank
/// are published, and nulled by `pm_runtime_disable_hdmi` before any of them, so a
/// runtime callback never runs without them (`hdmi_pm.rs`). Null for an instance
/// without a device (`hdmi_pm::has_device`). A non-null cell holds the lookup's
/// device reference, which `pm_runtime_disable_hdmi` puts when it nulls the cell.
pub(crate) static HDMI_PDEV_PTR: [AtomicPtr<core::ffi::c_void>; 2] = [
    AtomicPtr::new(core::ptr::null_mut()),
    AtomicPtr::new(core::ptr::null_mut()),
];

// ---------------------------------------------------------------------------
// C shim declarations: modeset_shim.c, of_node_shim.c, hdmi_pm_shim.c,
// hdmi_cec_shim.c, hdmi_audio_shim.c.
// ---------------------------------------------------------------------------
unsafe extern "C" {
    /// Initialise the modeset objects on `drm`: two
    /// drm_simple_display_pipe_init() pipes with HDMI-A connectors (modes
    /// from the EDID over DDC, the probe helper's no-EDID set without one).
    /// `gamma_size`: the CRTCs' gamma table length, 0 without a gamma block.
    /// Returns 0 on success, negative errno on failure.
    fn pigra_drm_modeset_init(drm: *mut bindings::drm_device, gamma_size: u32)
    -> core::ffi::c_int;

    /// `drm_client_setup_with_fourcc(drm, RGB565)`, XRGB8888 as the logged
    /// fallback (modeset_shim.c): the in-kernel fbdev client, started after
    /// registration (vc4_drv.c:445).
    fn pigra_drm_client_setup(drm: *mut bindings::drm_device);

    /// Point the bound `platform_driver.shutdown` at the counterpart of vc4's
    /// (`drm_atomic_helper_shutdown`, vc4_drv.c:505-508, :539; modeset_shim.c). 0,
    /// or -EINVAL when `dev->driver` is NULL.
    fn pigra_drm_install_shutdown(dev: *mut bindings::device) -> core::ffi::c_int;

    /// Install an IRQ handler for a foreign DT node's interrupt line.
    /// Calls of_irq_get(np, irq_index) then request_irq.
    /// Returns 0 on success; negative errno on failure (sets *out_irq = 0).
    fn pigra_foreign_irq_install(
        np: *mut core::ffi::c_void,
        irq_index: core::ffi::c_int,
        handler: Option<unsafe extern "C" fn(core::ffi::c_int, *mut core::ffi::c_void) -> u32>,
        dev_id: *mut core::ffi::c_void,
        flags: core::ffi::c_ulong,
        name: *const core::ffi::c_char,
        out_irq: *mut core::ffi::c_int,
    ) -> core::ffi::c_int;

    /// Release an IRQ installed via pigra_foreign_irq_install.
    /// No-op if irq == 0.
    fn pigra_foreign_irq_uninstall(irq: core::ffi::c_int, dev_id: *mut core::ffi::c_void);

    /// drm_atomic_helper.c. Disables every active CRTC (.atomic_disable, vblank
    /// off).
    fn drm_atomic_helper_shutdown(dev: *mut bindings::drm_device);

    /// Find a platform device by compatible string and return its `struct device
    /// *` (of_node_shim.h). On success the caller owns one device reference and
    /// drops it with `pigra_foreign_node_put_device` at the pointer's last use.
    /// Returns 0 on success; negative errno on failure with *out = NULL.
    fn pigra_foreign_node_get_device(
        compatible: *const core::ffi::c_char,
        out: *mut *mut core::ffi::c_void,
    ) -> core::ffi::c_int;

    /// `put_device` of a pointer `pigra_foreign_node_get_device` returned
    /// (of_node_shim.c). NULL is a no-op.
    fn pigra_foreign_node_put_device(dev: *mut core::ffi::c_void);

    /// `devm_pm_runtime_enable(dev)` of vc4_hdmi_bind (vc4_hdmi.c:3336) on an
    /// HDMI device bound to `pigra-hdmi` (of_node_shim.c); the devm undo is
    /// `pigra_drm_pm_runtime_disable` in `pm_runtime_disable_hdmi`.
    fn pigra_drm_pm_runtime_enable(dev: *mut core::ffi::c_void);
    fn pigra_drm_pm_runtime_disable(dev: *mut core::ffi::c_void);

    /// Claims the HVS register range for the bind (of_node_shim.c): 0 or a
    /// negative errno, already logged.
    fn pigra_drm_claim_hvs_regs(dev: *mut core::ffi::c_void) -> core::ffi::c_int;

    /// hdmi_pm_shim.c: 0 when `hdmi` is bound to `pigra-hdmi` as HDMI `instance`,
    /// otherwise `-EPROBE_DEFER` (recorded with `dev_err_probe` on `probing`) or
    /// `-EBUSY` (logged).
    fn pigra_hdmi_check_bound(
        probing: *mut core::ffi::c_void,
        hdmi: *mut core::ffi::c_void,
        instance: u32,
    ) -> core::ffi::c_int;

    /// Release the DVP reset handle of one HDMI instance, taken on first use by
    /// `pigra_drm_hdmi_reset_control_reset` in the runtime resume (`hdmi_pm.rs`).
    /// Without it vc4_hdmi's own exclusive `devm_reset_control_get`
    /// (vc4_hdmi.c:3137) fails with -EBUSY after this module is removed.
    /// Idempotent.
    fn pigra_drm_hdmi_reset_control_put(hdmi_idx: core::ffi::c_uint);

    /// `free_irq` both HDMI instances' HPD lines now (modeset_shim.c). Idempotent;
    /// the drmm release then skips them.
    fn pigra_drm_hdmi_hpd_free_all();

    /// Ioctls refused with `-ENODEV` after `PigraDrmDev::unplug` since module load
    /// (modeset_shim.c `pigra_drm_ioctl`).
    fn pigra_drm_ioctl_after_unplug_count() -> u32;

    /// Open the commit hooks' hardware gate for this bind's `drm_device`
    /// (modeset_shim.c). Before `drm_dev_register`.
    fn pigra_drm_hw_revive(dev: *mut bindings::drm_device);

    /// Close the gate and wait for every hook inside it (`synchronize_srcu`).
    /// After `drm_atomic_helper_shutdown`.
    fn pigra_drm_hw_kill();

    /// Hooks refused by the closed gate since module load.
    fn pigra_drm_hook_after_teardown_count() -> u32;

    /// Free the instance's `cec-rx` and `cec-tx` IRQs, stop every CEC callback
    /// from touching the bank, leave an enabled block in reset (hdmi_cec_shim.c).
    /// Idempotent; void.
    fn pigra_drm_hdmi_cec_shutdown(instance: u32);

    /// Remove this bind's `pigra-hdmi-audio` children (card, hdmi-codec, PCM) now
    /// (hdmi_audio_shim.c). Idempotent; void.
    fn pigra_drm_hdmi_audio_unbind();

    /// Complete the current bind's async page flips still waiting for their
    /// producer fence, their callbacks removed, and flush the completion work
    /// (modeset_shim.c). After `pigra_drm_hw_kill`. Idempotent; void.
    fn pigra_drm_async_flip_drain();
}

// IRQF_SHARED (linux/interrupt.h), as vc4_crtc_bind requests the PV lines
// (vc4_crtc.c:1552-1555).
const IRQF_SHARED: core::ffi::c_ulong = 0x80;

// ---------------------------------------------------------------------------
// OF device table: the BCM2712 HVS node, parent of the DRM device.
// ---------------------------------------------------------------------------
kernel::of_device_table!(
    OF_TABLE,
    <PigraDrmDriver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c_str!("brcm,bcm2712-hvs")), ())]
);

// Type alias so the field declaration stays readable.
type HvsDevres = DevresIoMem<HVS_IOMEM_SIZE>;

// ---------------------------------------------------------------------------
// Driver data: the DRM device and every bank and clock probe acquired. It is the
// platform driver's data, not `drm::Device`'s, so it may hold the HVS Devres: a
// Devres dropped from the DRM device's release would wait for the very devres batch
// that runs that release, and the unbind would hang.
//
// Fields drop in declaration order, after PinnedDrop has run.
// ---------------------------------------------------------------------------
#[pin_data(PinnedDrop)]
pub(crate) struct PigraDrmDriver {
    // debugfs `/sys/kernel/debug/pigra_drm/`. Declared first so that it drops
    // first: removing the files waits for an active reader, before any bank below
    // is unmapped. The `hdmi*_regs` callbacks read through the module statics, so a
    // reader that loaded a base before PinnedDrop nulled it must finish before the
    // unmap.
    #[pin]
    _debugfs: kernel::debugfs::Scope<crate::hvs_debug::HvsDump>,
    // Drop: drm_dev_put (and drm_dev_unregister if PinnedDrop's `unplug` did not
    // run it).
    drm: PigraDrmDev,
    // HVS MMIO bank, own DT node. debugfs holds a second Arc.
    _hvs: Arc<HvsDevres>,
    // HVS display-pipe clock ("disp", vc4_hvs.c:2723-2728). Enabled for the whole
    // bind as upstream; PinnedDrop disables it before the core clock, upstream's
    // unbind order (vc4_hvs.c:2853-2856).
    _hvs_disp_clk: Clk,
    // HVS core clock, enabled for the whole bind: an HVS access without it faults.
    _hvs_clk: Clk,
    // PV0, brcm,bcm2712-pixelvalve0 reg[0] (0x7c410000, 0x100).
    _pv0: ForeignBank,
    // HDMI0 core, brcm,bcm2712-hdmi0 reg[0] "hdmi" (0x7c701400, 0x300).
    _hdmi0_core: ForeignBank,
    // HDMI0 reg[8] "hd" (0x7c720000, 0x100; bcm2712.dtsi:469). The one window both
    // controllers share (HDMI1's reg[8] is the same range, bcm2712.dtsi:499;
    // upstream maps it with a plain devm_ioremap for that reason,
    // vc4_hdmi.c:3070-3079); the per-instance registers differ only by offset
    // (`HD0_LAYOUT` / `HD1_LAYOUT`).
    _hdmi0_hd: ForeignBank,
    // HDMI0 reg[1] "dvp" (0x7c701000, 0x200): CLOCK_STOP of
    // pigra_hdmi::mode_set::set_timings.
    _hdmi0_dvp: ForeignBank,
    // HDMI0 reg[2] "phy" (0x7c701d00, 0x300): pigra_hdmi::phy::vc6_init.
    _hdmi0_phy: ForeignBank,
    // HDMI0 reg[3] "rm" (0x7c702000, 0x80): pigra_hdmi::phy::vc6_init.
    _hdmi0_rm: ForeignBank,
    // HDMI0 reg[6] "csc" (0x7c700100, 0x80): pigra_hdmi::csc::setup.
    _hdmi0_csc: ForeignBank,
    // HDMI0 reg[4] "packet" (0x7c703800, 0x200):
    // pigra_hdmi::infoframe::write_infoframe.
    _hdmi0_ram: ForeignBank,
    // HDMI0's four clocks, acquired only (see `HdmiClocks`). `None` for an HDMI0
    // without a device.
    _hdmi0_clks: Option<HdmiClocks>,
    // PV1 and HDMI1, `None` where the DT node is absent. All accesses go through
    // the per-instance statics above; these fields only keep the resources alive.
    // They drop after their HDMI0 counterparts, which is harmless: PinnedDrop has
    // already freed the IRQs, nulled every static and ended the clock enables.
    _pv1: Option<ForeignBank>,
    _hdmi1_core: Option<ForeignBank>,
    // HDMI1 reg[8] "hd": the same window as `_hdmi0_hd`, addressed through
    // `HD1_LAYOUT`.
    _hdmi1_hd: Option<ForeignBank>,
    _hdmi1_dvp: Option<ForeignBank>,
    _hdmi1_phy: Option<ForeignBank>,
    _hdmi1_rm: Option<ForeignBank>,
    _hdmi1_csc: Option<ForeignBank>,
    // HDMI1 reg[4] "packet"; HDMI1's reg list has HDMI0's order.
    _hdmi1_ram: Option<ForeignBank>,
    _hdmi1_clks: Option<HdmiClocks>,
    // CEC banks, reg[7] "cec" (bcm2712.dtsi:468, :498). Declared after `drm`, so
    // they unmap after `drm`'s drop ran the drmm CEC release (which frees the
    // IRQs); PinnedDrop frees those IRQs even earlier.
    _hdmi0_cec_bank: ForeignBank,
    _hdmi1_cec_bank: Option<ForeignBank>,
}

// ---------------------------------------------------------------------------
// PinnedDrop: unplugs the device, shuts the pipes down, frees the IRQs, then nulls
// every module static before the field it points into drops. It writes no HVS
// register of its own.
// ---------------------------------------------------------------------------
#[pinned_drop]
impl PinnedDrop for PigraDrmDriver {
    fn drop(self: Pin<&mut Self>) {
        let this = self.into_ref().get_ref();
        // Order of vc4_drm_unbind (vc4_drv.c:458-459): unplug, then shut the pipes
        // down. `unplug` waits for every ioctl in flight but the core syncobj ones
        // (`kernel/common/ioctl_gate.h`), which run no code of this driver, and
        // unregisters. From here no fd opened before the unbind runs our code
        // (-ENODEV), no new fd can open, and the fbdev client is gone, so its
        // lastclose restore cannot enable a pipe again behind the nulling below.
        // The vblank IRQs are still live, so a blocking commit or WAIT_VBLANK in
        // flight completes instead of timing out.
        this.drm.unplug();
        // From here a runtime-PM get is counted.
        crate::hdmi_pm::set_unplugged(true);

        // Runs pigra_pipe_disable for every lit pipe. That hook turns vblank off
        // itself: a drm_crtc_vblank_off here as well would unbalance the vblank
        // refcount.
        unsafe { drm_atomic_helper_shutdown(this.drm.as_raw()) };

        // The pipes are off. A commit that still reaches a hook from here on (an
        // FBIO* ioctl that passed `file_fb_info` before the fbdev unregister, then
        // waited out the shutdown on the modeset locks) must not touch PV, HVS or
        // HDMI while the statics below are nulled and the clocks disabled. `kill`
        // waits for any hook already inside the gate.
        // SAFETY: void FFI; process context, no lock held.
        unsafe { pigra_drm_hw_kill() };
        // The stale dlists go, the sweep work is cancelled and no end-of-frame
        // interrupt can start it again; from here the dlist pool does bookkeeping
        // only. Plane and CRTC states outlive this unbind
        // (`drm_mode_config_cleanup` destroys them at the drm release), and
        // retiring them must not read FRCNT once the statics are nulled and the
        // clocks are off.
        crate::plane_alloc::set_hw_live(false);

        // No async page flip can be armed any more (`unplug` waited out the ioctls,
        // `kill` the gate the flip arms inside). One still waiting for its producer
        // fence holds a dma_fence callback into this module, a vblank reference and
        // two framebuffers: remove the callback, send the event, drop the
        // references, then flush the CRTCs' queues. vc4 leaves such a callback
        // armed (vc4_crtc.c:993-996).
        // SAFETY: void FFI; process context, no lock held.
        unsafe { pigra_drm_async_flip_drain() };

        // The HDMI audio children go now, as vc4's card goes with the HDMI
        // component's devres right after `vc4_drm_unbind`'s unplug and shutdown
        // (vc4_drv.c:458-459, :422; drivers/base/component.c:600). If they went at
        // the drm release, a holder of this device (fd, /dev/fb0, dma-buf) would
        // keep them past the next probe, which would then fail with EEXIST on the
        // child name. Every audio callback already returns at `drm_dev_enter`; the
        // banks and the audio clock are still live for the PCM's stop.
        // SAFETY: void FFI; process context, no lock held.
        unsafe { pigra_drm_hdmi_audio_unbind() };

        // Statics and IRQs of the PVs:
        //
        // 1. Null DRM_CRTC_PTR first: it owns nothing, and the handlers then no
        //    longer call drm_crtc_handle_vblank.
        for inst in (0..crate::irq_handler::NUM_PV_INSTANCES).rev() {
            crate::irq_handler::DRM_CRTC_PTR[inst].store(core::ptr::null_mut(), Ordering::Release);
        }
        //
        // 1b. `vc4_crtc_unbind`'s `PV_INTEN = 0` (vc4_crtc.c:1570) on both PVs:
        //    after the shutdown above turned every CRTC's vblank off, before
        //    free_irq releases the line (component unbind, then its devres).
        for inst in (0..crate::irq_handler::NUM_PV_INSTANCES).rev() {
            crate::irq_handler::pv_unbind_clear(inst);
        }
        //
        // 2. free_irq per instance before clearing PV_BANK_BASE: free_irq() waits
        //    for a running handler, so after it the handler that dereferences the
        //    base cannot run.
        let sentinels: [usize; crate::irq_handler::NUM_PV_INSTANCES] = [
            crate::irq_handler::IRQ_DEV_ID_SENTINEL_PV0,
            crate::irq_handler::IRQ_DEV_ID_SENTINEL_PV1,
        ];
        for inst in (0..crate::irq_handler::NUM_PV_INSTANCES).rev() {
            let irq = crate::irq_handler::PV_IRQ_LINUX[inst].swap(0, Ordering::AcqRel);
            if irq != 0 {
                // SAFETY: irq matches what was passed to request_irq; sentinel
                // matches. free_irq is safe to call from process context.
                unsafe {
                    pigra_foreign_irq_uninstall(
                        irq as core::ffi::c_int,
                        sentinels[inst] as *mut core::ffi::c_void,
                    );
                }
            }
        }
        // The HDMI HPD threads (.detect_ctx reads the HDMI core bank) are freed
        // here too, before the HDMI bank statics are nulled and the banks unmapped,
        // the order upstream's devm gives (vc4_hdmi.c:3304 maps the banks, :3371
        // requests the IRQs; undone in reverse).
        // SAFETY: void FFI; process context; idempotent.
        unsafe { pigra_drm_hdmi_hpd_free_all() };
        //
        // 3. Null PV_BANK_BASE, now that no handler can run.
        crate::irq_handler::PV_BANK_BASE[1].store(core::ptr::null_mut(), Ordering::Release);
        crate::irq_handler::PV_BANK_BASE[0].store(core::ptr::null_mut(), Ordering::Release);

        // Free the CEC IRQs (free_irq waits for a running handler) and gate every
        // CEC callback before the bank statics are nulled and long before the
        // `_hdmi*_cec_bank` fields unmap. The shim also drops an enabled adapter's
        // runtime-PM reference here, while runtime PM is still enabled.
        for inst in (0..HDMI_CEC_BANK_BASE.len()).rev() {
            // SAFETY: scalar-in FFI; the shim range-checks `inst`.
            unsafe { pigra_drm_hdmi_cec_shutdown(inst as u32) };
            HDMI_CEC_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
        }

        // The shutdown above ran every lit pipe's powerdown, whose put dropped its
        // output's runtime-PM reference; one a disable left held is dropped here
        // (logged), so that the suspend below can run (deviation DEV-119; upstream
        // leaks it, its disable returns at drm_dev_enter, vc4_crtc.c:528-529).
        crate::hdmi_pm::close_open_output_refs();

        // Per HDMI, HDMI1 first (the reverse of probe's enables): a synchronous
        // runtime suspend, `pm_runtime_disable` (the devm undo of vc4_hdmi.c:3336),
        // the suspend by hand of a device left active (deviation DEV-119), the DVP
        // reset handle and the device reference. Before the HDMI bank and clock
        // statics below are nulled: after this no runtime callback can run.
        for inst in (0..HDMI_PDEV_PTR.len()).rev() {
            if pm_runtime_disable_hdmi(inst) {
                pr_verbose!(
                    "pigra-drm: HDMI{} runtime PM suspended and disabled (PinnedDrop)\n",
                    inst
                );
            }
        }

        // The HDMI bank bases, in the reverse of probe's order, HDMI1 before HDMI0.
        for inst in (0..2usize).rev() {
            HDMI_RAM_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_CSC_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_RM_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_PHY_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_HD_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_DVP_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_CORE_BANK_BASE[inst].store(core::ptr::null_mut(), Ordering::Release);
        }

        // The UPM, LBM and dlist pools are not reset here. Every range is owned by
        // a plane or CRTC state that `drm_mode_config_cleanup` destroys after this
        // returns, and those destroys give each range back; after a reset they
        // would put handles the pools no longer know (`HW_REF_REJECTED`).

        // The stepping was published after HVS_BANK_BASE, so it is cleared first.
        crate::plane_update::HVS_STEPPING_RAW.store(u32::MAX, Ordering::Release);
        // No `LPTRS` write here: upstream's unbind writes nothing to it
        // (vc4_hvs_unbind, vc4_hvs.c:2830-2860), and `drm_atomic_helper_shutdown`
        // above has already stopped the channel through `crtc_disable`
        // (vc4_crtc.c:558, vc4_hvs_stop_channel; mode_configure.rs).
        HVS_BANK_BASE.store(core::ptr::null_mut(), Ordering::Release);

        // Null the clock statics before the `ForeignClk` fields drop, HDMI1 before
        // HDMI0. First close a BVB pair the shutdown above left open
        // (`mode_configure::bvb_close_open_pairs`), while `HDMI_BVB_CLK` and the
        // `ForeignClk` behind it are still live.
        crate::mode_configure::bvb_close_open_pairs(/*clocks_live=*/ true);
        for inst in (0..2usize).rev() {
            // The bind-time HSM enable of an HDMI the firmware left lit
            // (vc4_hdmi.c:3354) goes with the bind, on its handle, before the
            // handle is nulled (deviation DEV-121).
            crate::hdmi_pm::bind_hsm_release(inst);
            HDMI_CEC_CLK[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_AUDIO_CLK[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_BVB_CLK[inst].store(core::ptr::null_mut(), Ordering::Release);
            HDMI_HSM_CLK[inst].store(core::ptr::null_mut(), Ordering::Release);
        }

        // No HDMI clock disable here: HSM and audio are enabled exactly while the
        // device is runtime-active (`hdmi_pm.rs`), and the suspend above ended
        // that; the CEC clock is never enabled; BVB is per pipe. The field drop
        // then `clk_put`s each (`HdmiClocks`).

        // `Clk::drop` only calls clk_put, so probe's enables are undone here. disp
        // before core, upstream's unbind order (vc4_hvs.c:2853-2856).
        this._hvs_disp_clk.disable_unprepare();
        this._hvs_clk.disable_unprepare();
    }
}

// SAFETY: all fields are Send+Sync (Arc, Clk, ForeignBank all implement or
// have explicit unsafe impls).
unsafe impl Send for PigraDrmDriver {}
unsafe impl Sync for PigraDrmDriver {}


impl platform::Driver for PigraDrmDriver {
    type IdInfo = ();
    // Driver private data is bound to the lifetime of the device binding.
    type Data<'bound> = Self;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    // Probe shape: samples/rust/rust_driver_platform.rs.
    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self, Error> + 'bound {
        pin_init::pin_init_scope(move || {
        let dev: &Device<Core> = pdev.as_ref();
        dev_verbose!(
            dev,
            "pigra-drm: probe (ioctl_after_unplug={} hook_after_teardown={} debugfs_after_unplug={})\n",
            // SAFETY: scalar-returning FFI read of an atomic counter.
            unsafe { pigra_drm_ioctl_after_unplug_count() },
            // SAFETY: as above.
            unsafe { pigra_drm_hook_after_teardown_count() },
            crate::hvs_debug::DEBUGFS_AFTER_UNPLUG.load(Ordering::Relaxed),
        );

        // ------------------------------------------------------------------
        // 0. PIGRA_DRM_FOPS.owner = THIS_MODULE, before drm_dev_alloc. Without it
        //    an open fd does not pin this module, and rmmod can free code that the
        //    fd's release still runs. Later probes find it set.
        // ------------------------------------------------------------------
        //    `module!` emits no `THIS_MODULE` static, only
        //    `ModuleMetadata::THIS_MODULE` on `LocalModule`
        //    (rust/macros/module.rs:503-523, rust/kernel/module.rs:50-53).
        crate::drm::pigra_drm_fops_init_owner(
            kernel::module::this_module::<crate::LocalModule>(),
        );

        // Before any static is published and anything is enabled: both HDMI
        // devices must be bound to `pigra-hdmi`, whose runtime-PM callbacks this
        // bind drives (vc4_hdmi_pm_ops, vc4_hdmi.c:3534-3538). Not bound yet: defer
        // (tried again after each successful bind); bound to vc4_hdmi: EBUSY. An
        // instance without a device keeps a head without runtime PM. The references
        // are held through the probe and move into `HDMI_PDEV_PTR` with
        // `pm_runtime_enable` below.
        let dev_raw: *mut bindings::device = dev as *const Device<Core> as *mut bindings::device;
        let hdmi0_dev = HdmiDevRef::lookup_bound(dev, dev_raw, 0, c_str!("brcm,bcm2712-hdmi0"))?;
        let hdmi1_dev = HdmiDevRef::lookup_bound(dev, dev_raw, 1, c_str!("brcm,bcm2712-hdmi1"))?;
        // This bind's gets are not after an unplug.
        crate::hdmi_pm::set_unplugged(false);

        // This bind starts with no HDMI connector snapshot, as vc4's per-bind
        // `drmm_kzalloc`ed `struct vc4_hdmi` (vc4_hdmi.c:3273).
        crate::mode_configure::reset_hdmi_output_snapshot();

        // Armed before the first module static is published, so it drops last on any
        // early exit; dismissed with the other guards below.
        let statics_guard = ScopeGuard::new(reset_probe_statics);

        // ------------------------------------------------------------------
        // DMA mask of the HVS device, under which every HVS IOVA (framebuffers,
        // dumb buffers) is mapped: 36 bits, as `vc4_hvs_bind` sets for GEN_6_C and
        // later before it takes the clocks (vc4_hvs.c:2702-2706). This driver binds
        // on the HVS node, so this device is also the drm DMA device vc4 makes it
        // (vc4_hvs.c:2708-2709) and no `drm_dev_set_dma_dev` is needed.
        // ------------------------------------------------------------------
        // `DMA_BIT_MASK(36)` of vc4_hvs.c:2703.
        const HVS_DMA_MASK_BITS: u32 = 36;
        // SAFETY: probe, before any DMA allocation or mapping on this device
        // (the requirement of rust/kernel/dma.rs:99-102).
        unsafe {
            use kernel::dma::{Device as _, DmaMask};
            pdev.dma_set_mask_and_coherent(DmaMask::new::<HVS_DMA_MASK_BITS>())?;
        }

        // ------------------------------------------------------------------
        // 1. HVS clocks.
        // ------------------------------------------------------------------
        // Both by name, as upstream's BCM2712 arm (`vc4_hvs.c:2716-2728`, enabled at
        // `:2750-2760`, with its four error lines; `gen >= VC4_GEN_6_C` takes "core" and
        // "disp"). With "disp" not held the firmware may gate or scale the display-pipe
        // clock.
        //
        // Each enable is wrapped in a `ScopeGuard` right after it succeeds, so that
        // every early exit below undoes it: `Clk::drop` only `clk_put`s
        // (rust/kernel/clk.rs:269-273). Guards drop in reverse declaration order,
        // disp then core, as `PinnedDrop` disables them. The success path dismisses
        // them inside `try_pin_init!` below; from there `PinnedDrop` owns the
        // disable. (Upstream's `vc4_hvs_bind` returns without disabling them on its
        // later errors, vc4_hvs.c:2762-2791.)
        let hvs_clk = Clk::get(dev, Some(c_str!("core")))
            .inspect_err(|_| dev_err!(dev, "Couldn't get core clock\n"))?;
        let hvs_disp_clk = Clk::get(dev, Some(c_str!("disp")))
            .inspect_err(|_| dev_err!(dev, "Couldn't get disp clock\n"))?;
        hvs_clk
            .prepare_enable()
            .inspect_err(|_| dev_err!(dev, "Couldn't enable the core clock\n"))?;
        let hvs_clk = ScopeGuard::new_with_data(hvs_clk, |c: Clk| c.disable_unprepare());
        hvs_disp_clk
            .prepare_enable()
            .inspect_err(|_| dev_err!(dev, "Couldn't enable the disp clock\n"))?;
        let hvs_disp_clk = ScopeGuard::new_with_data(hvs_disp_clk, |c: Clk| c.disable_unprepare());
        dev_verbose!(dev, "pigra-drm: HVS core+disp clocks enabled\n");

        // ------------------------------------------------------------------
        // 2. HDMI clocks, both instances: `clk_get` on the device, acquire only.
        //    The enables belong to the runtime callbacks (HSM vc4_hdmi.c:3202,
        //    audio :3221), the modeset (BVB :1562) and, for an output the firmware
        //    left lit, the bind (HSM :3354, below); the CEC clock is only read
        //    (:258).
        // ------------------------------------------------------------------
        let hdmi0_clks = acquire_hdmi_clocks(dev, 0, hdmi0_dev.raw())?;
        let hdmi1_clks = acquire_hdmi_clocks(dev, 1, hdmi1_dev.raw())?;

        // ------------------------------------------------------------------
        // 3. HVS MMIO bank, then PV0's bank.
        // ------------------------------------------------------------------
        // SAFETY: the platform device being probed.
        kernel::error::to_result(unsafe { pigra_drm_claim_hvs_regs(dev_raw.cast()) })?;
        let hvs_req = pdev.io_request_by_index(0).ok_or(ENODEV)?;
        let hvs: Arc<HvsDevres> =
            Arc::new(hvs_req.iomap_sized::<HVS_IOMEM_SIZE>()?.into_devres()?, GFP_KERNEL)?;

        let pv0 = ForeignBank::acquire(c_str!("brcm,bcm2712-pixelvalve0"), 0)?;
        crate::irq_handler::PV_BANK_BASE[0].store(pv0.vaddr_for_irq(), Ordering::Release);
        crate::irq_handler::PV_BANK_SIZE[0].store(pv0.size_for_irq(), Ordering::Release);

        let gamma_size = {
            let hvs_acc = (*hvs).access(dev).map_err(|_| ENODEV)?;
            let bank = KernelBank::new(&hvs_acc);
            let stepping = crate::mirror::pigra_hvs::probe::detect_stepping(&bank);
            dev_verbose!(dev, "pigra-drm: HVS stepping={:?}\n", stepping);

            // SCALER6_LBM_SIZE against LBM_POOL_TOTAL_UNITS, which seeds the LBM
            // pool (`plane_alloc` `LBM_ALLOC`; upstream `drm_mm_init(&hvs->lbm_mm,
            // 0, 1024)`, vc4_hvs.c:2246-2254). A mismatch is a warning, not an
            // error.
            let sizes = crate::mirror::pigra_hvs::read_sizes(&bank);
            const EXPECTED_LBM_TOTAL_UNITS: u32 =
                crate::mirror::pigra_hvs::scaling::LBM_POOL_TOTAL_UNITS;
            if sizes.lbm == EXPECTED_LBM_TOTAL_UNITS {
                dev_verbose!(
                    dev,
                    "pigra-drm: SCALER6_LBM_SIZE={} (matches LBM_POOL_TOTAL_UNITS={})\n",
                    sizes.lbm,
                    EXPECTED_LBM_TOTAL_UNITS,
                );
            } else {
                dev_warn!(
                    dev,
                    "pigra-drm: SCALER6_LBM_SIZE={} != LBM_POOL_TOTAL_UNITS={} — LBM pool may be miscalibrated\n",
                    sizes.lbm,
                    EXPECTED_LBM_TOTAL_UNITS,
                );
            }
            // Upstream sizes its dlist allocator from `SCALER6_CXM_SIZE`
            // (vc4_hvs.c:2190-2191), so it can never place a dlist past the RAM.
            // Here the layout is fixed (`pigra_hvs::dlist_ram`), so check the RAM
            // size against the end of the layout before the first dlist write. In a
            // smaller RAM commits would write past its end: refuse to bind.
            let dlist_end = crate::mirror::pigra_hvs::dlist_ram::max_end(
                &crate::mirror::pigra_hvs::dlist_ram::POOL_LAYOUT,
            );
            if sizes.cxm < dlist_end {
                dev_err!(
                    dev,
                    "pigra-drm: SCALER6_CXM_SIZE={} dwords < dlist-RAM layout end {} — refusing probe\n",
                    sizes.cxm,
                    dlist_end,
                );
                return Err(ENOSPC);
            }
            dev_verbose!(
                dev,
                "pigra-drm: SCALER6_CXM_SIZE={} dwords (dlist-RAM layout end {})\n",
                sizes.cxm,
                dlist_end,
            );
            crate::mirror::pigra_hvs::colour::gamma_size(stepping) as u32
        };

        // PV0 state as the firmware left it, read only to be logged.
        if crate::verbose::enabled() {
            let pv_info = crate::mirror::pigra_pv::probe::probe(&pv0);
            dev_info!(
                dev,
                "pigra-drm: PV0 control_raw={:#010x} enabled={}\n",
                pv_info.control_raw,
                pv_info.enabled,
            );
            let pv_timing = crate::mirror::pigra_pv::probe::probe_timing(&pv0);
            dev_info!(
                dev,
                "pigra-drm: PV0 firmware mode = {}x{} (htotal={} vtotal={})\n",
                pv_timing.hactive,
                pv_timing.vactive,
                pv_timing.htotal(),
                pv_timing.vtotal(),
            );
            dev_info!(
                dev,
                "pigra-drm: PV0 hsync={} hbp={} hfp={} vsync={} vbp={} vfp={}\n",
                pv_timing.hsync,
                pv_timing.hbp,
                pv_timing.hfp,
                pv_timing.vsync,
                pv_timing.vbp,
                pv_timing.vfp,
            );
        }

        // HDMI0 banks; no MMIO here.
        let hdmi0_core = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 0)?;
        let hdmi0_dvp = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 1)?;
        let hdmi0_phy = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 2)?;
        let hdmi0_rm = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 3)?;
        let hdmi0_csc = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 6)?;
        let hdmi0_hd = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 8)?;
        // reg[4] = "packet" (bcm2712.dtsi:465), the VC5_RAM InfoFrame window.
        let hdmi0_ram = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 4)?;

        // Published right after the acquire, so that the boot-time HDMI hooks of
        // `disable_at_boot` below find them; `statics_guard` nulls them on any
        // early exit.
        HDMI_CORE_BANK_BASE[0].store(hdmi0_core.vaddr_for_irq(), Ordering::Release);
        HDMI_CORE_BANK_SIZE[0].store(hdmi0_core.size_for_irq(), Ordering::Release);
        HDMI_DVP_BANK_BASE[0].store(hdmi0_dvp.vaddr_for_irq(), Ordering::Release);
        HDMI_DVP_BANK_SIZE[0].store(hdmi0_dvp.size_for_irq(), Ordering::Release);
        HDMI_HD_BANK_BASE[0].store(hdmi0_hd.vaddr_for_irq(), Ordering::Release);
        HDMI_HD_BANK_SIZE[0].store(hdmi0_hd.size_for_irq(), Ordering::Release);
        HDMI_PHY_BANK_BASE[0].store(hdmi0_phy.vaddr_for_irq(), Ordering::Release);
        HDMI_PHY_BANK_SIZE[0].store(hdmi0_phy.size_for_irq(), Ordering::Release);
        HDMI_RM_BANK_BASE[0].store(hdmi0_rm.vaddr_for_irq(), Ordering::Release);
        HDMI_RM_BANK_SIZE[0].store(hdmi0_rm.size_for_irq(), Ordering::Release);
        HDMI_CSC_BANK_BASE[0].store(hdmi0_csc.vaddr_for_irq(), Ordering::Release);
        HDMI_CSC_BANK_SIZE[0].store(hdmi0_csc.size_for_irq(), Ordering::Release);
        HDMI_RAM_BANK_BASE[0].store(hdmi0_ram.vaddr_for_irq(), Ordering::Release);
        HDMI_RAM_BANK_SIZE[0].store(hdmi0_ram.size_for_irq(), Ordering::Release);

        // CEC banks, reg[7] "cec" (bcm2712.dtsi:468 hdmi0, :498 hdmi1). Mapped here,
        // before `drm_dev` is allocated and `pigra_drm_modeset_init` registers the
        // CEC adapters, whose IRQ handlers read this bank; upstream maps its regs in
        // `init_resources` (vc4_hdmi.c:3304) before `vc4_hdmi_cec_register` (:3375).
        // Declared before `drm_dev`, they drop after it on an early exit, i.e. after
        // drmm freed the IRQs. HDMI1's may be absent, as its other banks.
        let hdmi0_cec = ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi0"), 7)?;
        HDMI_CEC_BANK_BASE[0].store(hdmi0_cec.vaddr_for_irq(), Ordering::Release);
        HDMI_CEC_BANK_SIZE[0].store(hdmi0_cec.size_for_irq(), Ordering::Release);
        let hdmi1_cec = match ForeignBank::acquire(c_str!("brcm,bcm2712-hdmi1"), 7) {
            Ok(b) => {
                HDMI_CEC_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_CEC_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
                Some(b)
            }
            Err(e) => {
                dev_verbose!(dev, "pigra-drm: hdmi1 cec bank not mapped (errno {})\n", e.to_errno());
                None
            }
        };

        // ------------------------------------------------------------------
        // PV1 and HDMI1, which may be absent: then this logs and goes on with
        // `None`, and instance 0 works alone. HDMI1's reg list has HDMI0's order;
        // its registers differ only by their offsets in the "hd" window
        // (`HD1_LAYOUT`).
        //
        // HDMI1's banks (here), clocks (step 2) and runtime PM (below) are taken
        // before `drm_dev`, as HDMI0's: `pigra_drm_modeset_init` registers both
        // instances' connector, HPD, CEC and audio, and `vc4_hdmi_bind` takes every
        // resource of an instance (init_resources vc4_hdmi.c:3304,
        // devm_pm_runtime_enable vc4_hdmi.c:3336) before those
        // (vc4_hdmi.c:3367-3379). Declared before `drm_dev`, they drop after it on
        // an early exit, i.e. after its drmm release freed the HPD and CEC IRQs and
        // removed the audio children.
        // ------------------------------------------------------------------
        let (
            _pv1_opt,
            _hdmi1_core_opt,
            _hdmi1_dvp_opt,
            _hdmi1_phy_opt,
            _hdmi1_rm_opt,
            _hdmi1_csc_opt,
            _hdmi1_hd_opt,
            _hdmi1_ram_opt,
        ) = {
            const HDMI1_COMPAT: &kernel::str::CStr = c_str!("brcm,bcm2712-hdmi1");
            const PV1_COMPAT: &kernel::str::CStr = c_str!("brcm,bcm2712-pixelvalve1");

            let pv1 = match ForeignBank::acquire(PV1_COMPAT, 0) {
                Ok(b) => {
                    crate::irq_handler::PV_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                    crate::irq_handler::PV_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
                    dev_verbose!(dev, "pigra-drm: PV1 bank acquired\n");
                    Some(b)
                }
                Err(e) => {
                    dev_err!(
                        dev,
                        "pigra-drm: pv1 not mapped (errno {}), single-pipe mode\n",
                        e.to_errno()
                    );
                    None
                }
            };

            // A window that cannot be mapped is logged and left out (deviation
            // DEV-146). Without core, dvp or hd the runtime resume below fails the
            // probe of an enabled HDMI1, as `vc4_hdmi_bind`.
            let hdmi1_bank = |index| {
                ForeignBank::acquire(HDMI1_COMPAT, index)
                    .inspect_err(|e| {
                        dev_err!(
                            dev,
                            "pigra-drm: hdmi1 window {} not mapped (errno {})\n",
                            index,
                            e.to_errno()
                        );
                    })
                    .ok()
            };
            let hdmi1_core = match ForeignBank::acquire(HDMI1_COMPAT, 0) {
                Ok(b) => Some(b),
                Err(e) => {
                    dev_err!(
                        dev,
                        "pigra-drm: hdmi1 not mapped (errno {}), single-controller mode\n",
                        e.to_errno()
                    );
                    None
                }
            };
            let hdmi1_dvp = hdmi1_core
                .as_ref()
                .and_then(|_| hdmi1_bank(1));
            let hdmi1_phy = hdmi1_core
                .as_ref()
                .and_then(|_| hdmi1_bank(2));
            let hdmi1_rm = hdmi1_core
                .as_ref()
                .and_then(|_| hdmi1_bank(3));
            let hdmi1_csc = hdmi1_core
                .as_ref()
                .and_then(|_| hdmi1_bank(6));
            let hdmi1_hd = hdmi1_core
                .as_ref()
                .and_then(|_| hdmi1_bank(8));
            let hdmi1_ram = hdmi1_core
                .as_ref()
                .and_then(|_| hdmi1_bank(4));

            // Publish the bases of those that succeeded.
            if let Some(b) = hdmi1_core.as_ref() {
                HDMI_CORE_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_CORE_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
            }
            if let Some(b) = hdmi1_dvp.as_ref() {
                HDMI_DVP_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_DVP_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
            }
            if let Some(b) = hdmi1_phy.as_ref() {
                HDMI_PHY_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_PHY_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
            }
            if let Some(b) = hdmi1_rm.as_ref() {
                HDMI_RM_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_RM_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
            }
            if let Some(b) = hdmi1_csc.as_ref() {
                HDMI_CSC_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_CSC_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
            }
            if let Some(b) = hdmi1_ram.as_ref() {
                HDMI_RAM_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_RAM_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
            }
            if let Some(b) = hdmi1_hd.as_ref() {
                HDMI_HD_BANK_BASE[1].store(b.vaddr_for_irq(), Ordering::Release);
                HDMI_HD_BANK_SIZE[1].store(b.size_for_irq(), Ordering::Release);
                dev_verbose!(
                    dev,
                    "pigra-drm: hdmi1 banks acquired (core/dvp/phy/rm/csc/hd)\n"
                );
            }
            (
                pv1, hdmi1_core, hdmi1_dvp, hdmi1_phy, hdmi1_rm, hdmi1_csc, hdmi1_hd, hdmi1_ram,
            )
        };

        // ------------------------------------------------------------------
        // Runtime PM of each HDMI with a device, in instance order, now that every
        // static its callbacks read is published (banks, clocks, CEC bank):
        // upstream's `devm_pm_runtime_enable` (vc4_hdmi.c:3336) and
        // `resume_and_get` (:3344), the VID_CTL read under that reference
        // (:3348-3352) and, for an output the firmware left lit, the bind's HSM
        // enable (:3354; dropped at unbind, deviation DEV-121). A failed get fails
        // the probe, for HDMI1 as for HDMI0. The bind's references go with
        // `put_sync` after `pigra_drm_modeset_init` (:3383), or with their guards on
        // an early exit (:3388), before the PM guards disable runtime PM.
        // ------------------------------------------------------------------
        let mut hdmi_pm_guards: [Option<InstGuard>; 2] = [None, None];
        let mut hdmi_bind_guards: [Option<InstGuard>; 2] = [None, None];
        let mut hdmi_hsm_guards: [Option<InstGuard>; 2] = [None, None];
        {
            let cores = [Some(&hdmi0_core), _hdmi1_core_opt.as_ref()];
            let hds = [Some(&hdmi0_hd), _hdmi1_hd_opt.as_ref()];
            let vid_ctl = [
                crate::pigra_regs::hdmi::HD0_LAYOUT.vid_ctl,
                crate::pigra_regs::hdmi::HD1_LAYOUT.vid_ctl,
            ];
            for (inst, hdmi) in [hdmi0_dev, hdmi1_dev].into_iter().enumerate() {
                if hdmi.raw().is_null() {
                    // No runtime PM, so no HSM: its VID_CTL is not read.
                    continue;
                }
                let raw = hdmi.into_raw();
                HDMI_PDEV_PTR[inst].store(raw, Ordering::Release);
                // Unwinds the enable below (vc4_hdmi.c:3336's devm).
                hdmi_pm_guards[inst] = Some(InstGuard::new_with_data(inst, |i| {
                    pm_runtime_disable_hdmi(i);
                }));
                // vc4_hdmi.c:3336
                // SAFETY: `raw` is the bound HDMI device, held by the lookup's
                // reference until `pm_runtime_disable_hdmi`; void.
                unsafe { pigra_drm_pm_runtime_enable(raw) };
                // vc4_hdmi.c:3344. Runs the resume callback (hdmi_pm.rs).
                crate::hdmi_pm::bind_get(inst)?;
                hdmi_bind_guards[inst] = Some(InstGuard::new_with_data(inst, crate::hdmi_pm::bind_put));
                let (Some(core), Some(hd)) = (cores[inst], hds[inst]) else {
                    dev_err!(dev, "pigra-drm: HDMI{} core/hd bank not mapped: VID_CTL not read\n", inst);
                    continue;
                };
                // vc4_hdmi.c:3348-3352, under the bind's reference.
                let info = crate::mirror::pigra_hdmi::probe::probe(core, hd, vid_ctl[inst]);
                dev_verbose!(
                    dev,
                    "pigra-drm: HDMI{} vid_ctl_raw={:#010x} active_at_boot={}\n",
                    inst,
                    info.vid_ctl_raw,
                    info.vid_ctl_active_at_boot,
                );
                if info.vid_ctl_active_at_boot {
                    crate::hdmi_pm::bind_hsm_take(inst);
                    hdmi_hsm_guards[inst] =
                        Some(InstGuard::new_with_data(inst, crate::hdmi_pm::bind_hsm_release));
                }
            }
        }

        // ------------------------------------------------------------------
        // DRM device allocation (pure software, no MMIO).
        // ------------------------------------------------------------------
        let mut drm_dev = unsafe { PigraDrmDev::alloc(dev_raw) }.map_err(|e| {
            dev_err!(dev, "pigra-drm: drm_dev_alloc failed\n");
            e
        })?;

        kernel::error::to_result(unsafe { pigra_drm_modeset_init(drm_dev.as_raw(), gamma_size) })
            .map_err(|e| {
                // As `dev_err_probe` (drivers/base/core.c:5096-5099), a deferral
                // is not an error. The shim recorded its reason already (the DDC
                // adapter or the firmware driver not there yet).
                if e != EPROBE_DEFER {
                    dev_err!(dev, "pigra-drm: modeset init failed\n");
                }
                e
            })?;

        // vc4_hdmi.c:3383, the bind's `pm_runtime_put_sync` of each HDMI: connector,
        // HPD, CEC and audio are registered (:3358-3379, our
        // `pigra_drm_modeset_init`). Upstream finishes HDMI0's bind before HDMI1's;
        // here both references span the one `modeset_init`, as there is one bind for
        // both. Before the boot quiesce below, which takes its own reference
        // (vc4_crtc.c:612).
        for guard in hdmi_bind_guards.iter_mut() {
            if let Some(g) = guard.take() {
                crate::hdmi_pm::bind_put(g.dismiss());
            }
        }

        // ------------------------------------------------------------------
        // HVS setup, the quiesce of PV0, then a log of the HVS state.
        // ------------------------------------------------------------------
        let (hvs_stepping, firmware_disp0_lptrs_dwords) = {
            let hvs_acc = (*hvs).access(dev).map_err(|_| ENODEV)?;
            let bank = KernelBank::new(&hvs_acc);
            let stepping = crate::mirror::pigra_hvs::probe::detect_stepping(&bank);

            // The rest of `vc4_hvs_bind`'s HVS setup, in its order:
            // `vc6_hvs_hw_init` (vc4_hvs.c:2768-2769), both PPF filter kernels
            // (:2775-2787), then the COB below (:2789). It must be done before the
            // device registers: two heads commit in parallel, and a first commit
            // would otherwise scan kernels not yet uploaded, or write back a
            // `SCALER6_CONTROL` read before `HVS_EN` was set.
            //
            // `SCALER6_CONTROL` and the CSC slots are written only when the HVS is
            // found disabled (deviation DEV-96). Upstream writes them
            // unconditionally, but the firmware may have left a live raster (it is
            // quiesced only further down, as upstream), and rewriting
            // `SCALER6_CONTROL` under it is unsafe, see
            // `pigra_hvs::set_arbiter_priority_max`. `HVS_EN = 0` means no raster
            // to disturb, so there the whole `vc6_hvs_hw_init`
            // (vc4_hvs.c:2511-2567) runs (`hw_init_full`). With `HVS_EN = 1` only
            // `PRI_MAP` (:2522-2524, arbiter priority, safe under a live raster) is
            // written here, and the CSC slots at every modeset
            // (`mode_configure.rs`). The D0 firmware already leaves both maps at
            // 0xffffffff; on C0 the write is needed. Offsets are per stepping.
            let hvs_en = crate::mirror::pigra_hvs::read_control(&bank).hvs_en;
            if hvs_en {
                crate::mirror::pigra_hvs::set_arbiter_priority_max(&bank, stepping);
            } else {
                crate::mirror::pigra_hvs::hw_init_full(&bank, stepping);
                crate::plane_update::HVS_HW_INIT_RUNS.fetch_add(1, Ordering::Relaxed);
            }
            // Both kernels are kept for the driver's lifetime as upstream; a scaled
            // plane points its four HPPF/VPPF kernel words at the one its
            // `scaling_filter` selects (vc4_plane.c:2377-2401). Their places are
            // fixed (`dlist_ram::LINEAR_KERNEL`, `NEAREST_KERNEL`, dwords 32..54),
            // where upstream's two bind-time `drm_mm_insert_node`s land
            // (vc4_hvs.c:583). As upstream, the upload runs under a firmware raster
            // that may still be live; the firmware's own list lies above it (dword
            // 672 measured on a BCM2712 D0; the log below prints each channel's).
            crate::mirror::pigra_hvs::scaling::upload_linear_kernel(
                &bank,
                crate::plane_update::LINEAR_KERNEL_DLIST_OFFSET_DWORDS as usize,
                &crate::pigra_regs::hvs::filter::KERNEL_MITCHELL_NETRAVALI,
            );
            crate::mirror::pigra_hvs::scaling::upload_linear_kernel(
                &bank,
                crate::plane_update::NEAREST_KERNEL_DLIST_OFFSET_DWORDS as usize,
                &crate::pigra_regs::hvs::filter::KERNEL_NEAREST_NEIGHBOUR,
            );
            // Exactly one line per bind.
            dev_verbose!(
                dev,
                "pigra-drm: HVS bind-time init: {} + PPF kernels at {}/{}\n",
                if hvs_en { "PRI_MAP" } else { "hw_init_full" },
                crate::plane_update::LINEAR_KERNEL_DLIST_OFFSET_DWORDS,
                crate::plane_update::NEAREST_KERNEL_DLIST_OFFSET_DWORDS,
            );

            // Mirror of `vc4_hvs_cob_init` (vc4_hvs.c:2633-2657, the
            // VC4_GEN_6_{C,D} arm). The firmware leaves channel 0 with an empty COB
            // region (base = top = 0), too little for a 4K scanout.
            //
            // Upstream's order: the HVS binds, COB included (vc4_hvs.c:2789, from
            // component_bind_all, vc4_drv.c:418), before
            // `vc4_crtc_disable_at_boot` (vc4_drv.c:438), so the COB is
            // repartitioned under a firmware raster that may still be live, before
            // both quiesces.
            crate::mirror::pigra_hvs::configure_pi5_3_channel(&bank, stepping);
            dev_verbose!(
                dev,
                "pigra-drm: SCALER6 COB regions initialised (ch0[19216..34560], ch1[3856..19200], ch2[0..3840])\n"
            );

            // vc4_drv.c:436-439: stop the PV and its HVS channel if the firmware
            // left them running, after the HVS setup above as upstream. A PV taken
            // over while running stops raising vblank IRQs after two of them. See
            // disable_at_boot.rs. HDMI0 is PV0's encoder (encoder_sel 0,
            // vc4_crtc.c:601-607), so its post_crtc_disable and powerdown run inside
            // the quiesce when PV0 was live.
            match crate::disable_at_boot::disable_pv_if_firmware_active(
                &pv0, &bank, stepping, /*channel=*/ 0, /*hdmi_instance=*/ 0,
            ) {
                Ok(true) => dev_verbose!(dev, "pigra disable_at_boot: PV+HVS quiesced\n"),
                Ok(false) => dev_verbose!(dev, "pigra disable_at_boot: pipeline already idle\n"),
                // Logged, and the probe goes on, as for PV1 below: `vc4_drm_bind`
                // ignores `vc4_crtc_disable_at_boot`'s result for every crtc
                // (vc4_drv.c:436-439), a failed `pm_runtime_resume_and_get`
                // included (vc4_crtc.c:612-614).
                Err(crate::disable_at_boot::DisableAtBootError::HdmiPmRuntime(e)) => dev_err!(
                    dev,
                    "pigra disable_at_boot: HDMI0 pm_runtime_resume_and_get failed: {:?}\n",
                    e
                ),
            }

            // The HVS state, read only to be logged.
            let mut firmware_disp0_lptrs_dwords: u16 = 0;
            if crate::verbose::enabled() {
                let ctrl = crate::mirror::pigra_hvs::read_control(&bank);
                dev_info!(
                    dev,
                    "pigra-drm: SCALER6_CONTROL hvs_en={} pf_lines={} max_reqs={} dsp1_target={}\n",
                    ctrl.hvs_en,
                    ctrl.pf_lines,
                    ctrl.max_reqs,
                    ctrl.dsp1_target,
                );

                let cobs = crate::mirror::pigra_hvs::read_cob_partitions(&bank, stepping);
                dev_info!(
                    dev,
                    "pigra-drm: COB ch0 base={} top={} (px)\n",
                    cobs[0].base_offset_px,
                    cobs[0].top_offset_px,
                );
                dev_info!(
                    dev,
                    "pigra-drm: COB ch1 base={} top={} (px)\n",
                    cobs[1].base_offset_px,
                    cobs[1].top_offset_px,
                );
                dev_info!(
                    dev,
                    "pigra-drm: COB ch2 base={} top={} (px)\n",
                    cobs[2].base_offset_px,
                    cobs[2].top_offset_px,
                );

                for ch in 0..3usize {
                    let status = crate::mirror::pigra_hvs::read_channel_status(&bank, stepping, ch)
                        .map_err(|_| EIO)?;
                    let ctrl0 = crate::mirror::pigra_hvs::read_channel_ctrl0(&bank, stepping, ch)
                        .map_err(|_| EIO)?;
                    let lptrs = crate::mirror::pigra_hvs::read_channel_lptrs(&bank, stepping, ch)
                        .map_err(|_| EIO)?;
                    dev_info!(
                        dev,
                        "pigra-drm: ch{} STATUS mode={:?} frame_count={} empty={} ofield={} yline={}\n",
                        ch,
                        status.mode,
                        status.frame_count,
                        status.empty,
                        status.ofield,
                        status.yline,
                    );
                    dev_info!(
                        dev,
                        "pigra-drm: ch{} CTRL0 enb={} reset={} fwidth={} oneshot={} lines={}\n",
                        ch,
                        ctrl0.enb,
                        ctrl0.reset,
                        ctrl0.fwidth,
                        ctrl0.oneshot,
                        ctrl0.lines,
                    );
                    dev_info!(
                        dev,
                        "pigra-drm: ch{} LPTRS headp_dwords={}\n",
                        ch,
                        lptrs.headp_dwords,
                    );
                    if ch == 0 {
                        firmware_disp0_lptrs_dwords = lptrs.headp_dwords;
                    }
                }
            }
            (stepping, firmware_disp0_lptrs_dwords)
        };

        // ------------------------------------------------------------------
        // 4. Publish the HVS base and stepping. Probe writes no dlist and no
        //    `LPTRS`, as `vc4_hvs_bind`: the first `LPTRS` write is
        //    `vc4_hvs_install_dlist` at the first enable (vc4_hvs.c:1768,
        //    :1707-1709), here in `pigra_drm_flush_planes`, which the commit tail
        //    runs before `configure_mode` starts the channel.
        // ------------------------------------------------------------------
        {
            // For the plane_update and mode_configure callbacks; the access only
            // yields the mapped base address.
            let hvs_acc = (*hvs).access(dev).map_err(|_| ENODEV)?;
            // The base is the view's pointer: the view of `&IoMem` is
            // `Mmio::from_raw` over the IoMem's own ioremap
            // (rust/kernel/io/mem.rs:325-328), and `MmioBackend::as_ptr` of that view
            // (rust/kernel/io.rs:1286-1288) is the pointer the backend's own
            // accessors hand to `readl`/`writel` (rust/kernel/io.rs:1309-1312). The
            // generic trait calls `IoBackend::as_ptr` an implementation detail that
            // is "likely not valid" (rust/kernel/io.rs:325-327), so this relies on
            // the MMIO backend's behaviour, not on the trait's contract. It is only
            // stored here, never dereferenced; `RawPtrBank` reads it with
            // `readl`/`writel`.
            HVS_BANK_BASE.store(
                MmioBackend::as_ptr(hvs_acc.as_view()).cast::<u8>(),
                Ordering::Release,
            );
            crate::plane_update::HVS_STEPPING_RAW.store(
                match hvs_stepping {
                    crate::mirror::pigra_hvs::probe::Stepping::C0 => 0,
                    crate::mirror::pigra_hvs::probe::Stepping::D0 => 1,
                },
                Ordering::Release,
            );
            // The dlist pool may now read FRCNT and ENB (retire, sweep), and an
            // end-of-frame interrupt may start the sweep.
            crate::plane_alloc::set_hw_live(true);
            dev_verbose!(
                dev,
                "pigra-drm: firmware ch0 LPTRS={} dwords kept until the first commit\n",
                firmware_disp0_lptrs_dwords,
            );
        }

        // The same for PV1: vc4_drv.c:436-439 runs `vc4_crtc_disable_at_boot` for
        // every crtc, and that function accepts "brcm,bcm2712-pixelvalve1" as well
        // as -pixelvalve0 (vc4_crtc.c:581-588). Channel 1 is PV1's by the static map
        // upstream uses: `bcm2712_pv1_data.hvs_output = 1` (vc4_crtc.c:1346-1351)
        // through `vc4_hvs_get_fifo_from_output` (vc4_hvs.c:1347), which returns the
        // output unchanged on gen 6. A no-op unless the firmware left PV1 running,
        // i.e. drove a sink on HDMI1 at boot.
        //
        // It runs after HDMI1's banks, clocks and runtime PM are up, so that
        // HDMI1's encoder hooks run inside the quiesce (PV1's CLK_SELECT-0 encoder
        // is HDMI1, vc4_crtc.c:1355-1357), as upstream: component_bind_all binds
        // every HDMI (vc4_drv.c:418) before vc4_crtc_disable_at_boot (:436-439).
        //
        // A failure is logged and not fatal, as upstream ignores the
        // vc4_crtc_disable_at_boot result (vc4_drv.c:437-438). The one `Err` is a
        // failed HDMI1 `pm_runtime_resume_and_get`; `disable_at_boot.rs` logs its
        // VIDEN and stop_channel timeouts and goes on.
        if let Some(ref pv1_bank) = _pv1_opt {
            let hvs_acc = (*hvs).access(dev).map_err(|_| ENODEV)?;
            let bank = KernelBank::new(&hvs_acc);
            match crate::disable_at_boot::disable_pv_if_firmware_active(
                pv1_bank, &bank, hvs_stepping, /*channel=*/ 1, /*hdmi_instance=*/ 1,
            ) {
                Ok(true) => {
                    dev_verbose!(dev, "pigra disable_at_boot: PV1+HVS ch1 quiesced (HDMI1 hooks)\n")
                }
                // The usual arm with one monitor, on HDMI0.
                Ok(false) => dev_verbose!(
                    dev,
                    "pigra disable_at_boot: HDMI1: firmware PV1 inactive, boot disable skipped\n"
                ),
                Err(crate::disable_at_boot::DisableAtBootError::HdmiPmRuntime(e)) => {
                    dev_err!(
                        dev,
                        "pigra disable_at_boot: HDMI1 pm_runtime_resume_and_get failed: {:?}\n",
                        e
                    )
                }
            }
        }

        // ------------------------------------------------------------------
        // 5. PV0 vblank IRQ, after upstream's bind pair (`PV_INTEN = 0; PV_INTSTAT =
        //    VFP_START`, vc4_crtc.c:1550-1551, `irq_handler::pv_bind_clear`), as
        //    `vc4_crtc_bind` requests its IRQ (:1552) right after it. A latch raised
        //    between the pair and the request is harmless: `pv_irq` acks it and
        //    hands it to `drm_crtc_handle_vblank`, which ignores it while vblank is
        //    off (drm_vblank.c:1964-1967).
        //
        //    deviation DEV-80 (order): vc4 runs the pair in `component_bind_all`,
        //    before `vc4_kms_load` and `vc4_crtc_disable_at_boot` (vc4_drv.c:418,
        //    :432, :436-438); here it follows `pigra_drm_modeset_init` and both boot
        //    quiesces, as there is one device and no component bind. No PV IRQ is
        //    requested before it, the quiesces write no `PV_INT*`, and the device is
        //    not registered yet, so no vblank can be on.
        // ------------------------------------------------------------------
        // Frees the IRQ if a later step (`drm_dev_register`) fails.
        let pv0_irq_guard = ScopeGuard::new(|| uninstall_pv_irq(0));
        crate::irq_handler::pv_bind_clear(0);
        {
            let mut irq_num: core::ffi::c_int = 0;
            let rc = unsafe {
                pigra_foreign_irq_install(
                    pv0.np_for_irq(),
                    /*irq_index=*/ 0,
                    Some(crate::irq_handler::pigra_drm_pv0_irq_handler),
                    crate::irq_handler::IRQ_DEV_ID_SENTINEL_PV0 as *mut core::ffi::c_void,
                    IRQF_SHARED,
                    c"pigra_drm_pv0_vblank".as_ptr() as *const core::ffi::c_char,
                    &mut irq_num,
                )
            };
            pv_irq_result(dev, 0, rc)?;
            crate::irq_handler::PV_IRQ_LINUX[0].store(irq_num as u32, Ordering::Release);
            dev_verbose!(dev, "pigra-drm: PV0 vblank IRQ installed (linux irq {})\n", irq_num);
        }

        // ------------------------------------------------------------------
        // 5b. PV1 vblank IRQ, bind pair included; skipped when PV1 was not mapped.
        // ------------------------------------------------------------------
        let pv1_irq_guard = ScopeGuard::new(|| uninstall_pv_irq(1));
        if let Some(ref pv1_bank) = _pv1_opt {
            crate::irq_handler::pv_bind_clear(1);
            let mut irq_num: core::ffi::c_int = 0;
            let rc = unsafe {
                pigra_foreign_irq_install(
                    pv1_bank.np_for_irq(),
                    /*irq_index=*/ 0,
                    Some(crate::irq_handler::pigra_drm_pv1_irq_handler),
                    crate::irq_handler::IRQ_DEV_ID_SENTINEL_PV1 as *mut core::ffi::c_void,
                    IRQF_SHARED,
                    c"pigra_drm_pv1_vblank".as_ptr() as *const core::ffi::c_char,
                    &mut irq_num,
                )
            };
            pv_irq_result(dev, 1, rc)?;
            crate::irq_handler::PV_IRQ_LINUX[1].store(irq_num as u32, Ordering::Release);
            dev_verbose!(dev, "pigra-drm: PV1 vblank IRQ installed (linux irq {})\n", irq_num);
        }

        // ------------------------------------------------------------------
        // 6. drm_dev_register.
        // ------------------------------------------------------------------
        if PIGRA_DRM_ABLATE_FAIL_REGISTER {
            dev_err!(dev, "pigra-drm: test build: drm_dev_register refused on purpose\n");
            return Err(EINVAL);
        }
        // The hooks' hardware gate opens for this drm_device before userspace can
        // reach it (a commit may follow the first open at once). A register failure
        // closes it again and waits out any hook inside it, as the core closes its
        // own gate on that path (`drm_dev_synchronize_unplug`,
        // drm_drv.c:1137-1146).
        //
        // The same exit also runs PinnedDrop's teardown of what reads the HDMI
        // banks, in PinnedDrop's order. `drm_dev_register` makes the primary minor
        // openable before its error unwind (drm_drv.c:1100-1102, :1137-1151); an
        // opener in that window holds a `drm_dev_get`, so `drm_dev`'s drop below is
        // not the last put and the drmm release (HPD free, CEC stop, audio removal)
        // would run only after the banks and clocks are gone. Upstream frees these
        // through devm on the component unbind (vc4_drv.c:422, vc4_hdmi.c:3371). All
        // of them are idempotent; the late drmm release then finds nothing left to
        // free.
        // SAFETY: `drm_dev` is allocated and alive for the call.
        unsafe { pigra_drm_hw_revive(drm_dev.as_raw()) };
        drm_dev.register().map_err(|e| {
            dev_err!(dev, "pigra-drm: drm_dev_register failed\n");
            // SAFETY: void FFIs; process context, no lock held. The CEC
            // shutdown is scalar-in and range-checks `instance` in the shim.
            unsafe {
                pigra_drm_hw_kill();
            }
            // As PinnedDrop: the clock guards drop before `statics_guard`, and the
            // sweep reads the HVS.
            crate::plane_alloc::set_hw_live(false);
            // SAFETY: as above.
            unsafe {
                pigra_drm_hdmi_audio_unbind();
                pigra_drm_hdmi_hpd_free_all();
                for inst in (0..HDMI_CEC_BANK_BASE.len()).rev() {
                    pigra_drm_hdmi_cec_shutdown(inst as u32);
                }
            }
            e
        })?;
        // The one line of a successful probe that prints without `verbose`.
        dev_info!(dev, "pigra-drm: /dev/dri/card* registered, HVS stepping {:?}\n", hvs_stepping);

        // Start the in-kernel DRM client right after registration, as vc4_drm_bind
        // does (vc4_drv.c:441-445). Void upstream too: a failure is logged inside
        // drm_client_setup (clients/drm_client_setup.c:46-48) and probe goes on. It
        // is torn down by drm_dev_unregister (drm_drv.c:1182).
        // SAFETY: `drm_dev` is allocated and registered (just above) and
        // lives in the driver struct until PinnedDrop's field drop.
        unsafe { pigra_drm_client_setup(drm_dev.as_raw()) };

        // vc4's `.shutdown` (vc4_drv.c:505-508, :539): reboot and poweroff disable
        // the CRTCs as rmmod does. The Rust `platform::Driver` has no shutdown hook
        // (rust/kernel/platform.rs:75-82 sets only name, probe, remove and the match
        // tables), so the shim sets the field. No hardware write. `dev->driver` is
        // set during probe (drivers/base/dd.c:682, before dd.c:707), so the -EINVAL arm
        // is a broken invariant: logged, and probe goes on without the hook.
        // SAFETY: `dev_raw` is this probe's bound device (see its definition);
        // the shim only writes the driver struct our module owns.
        let rc = unsafe { pigra_drm_install_shutdown(dev_raw) };
        if rc != 0 {
            dev_err!(dev, "pigra-drm: platform shutdown hook not installed ({})\n", rc);
        }

        // debugfs. Probe returns the initializer, so it may not borrow a local
        // `Dir`; `Scope::dir` creates the root-level directory, and the returned
        // `Scope` owns both the data and the files.
        let dump_data = crate::hvs_debug::HvsDump {
            hvs: hvs.clone(),
            drm: drm_dev.as_raw(),
        };
        let debugfs_init = kernel::debugfs::Scope::dir(
            dump_data,
            c_str!("pigra_drm"),
            move |data, dir| {
                dir.read_callback_file(
                    c_str!("hvs_dump"),
                    data,
                    &crate::hvs_debug::dump_callback,
                );
                // HDMI register dumps, `vc4_hdmi_debugfs_regs` (vc4_hdmi.c:149-176)
                // registered as `debugfs_name` per variant (:3489, :3517). An
                // instance that was not acquired prints "hdmi<N>: unmapped".
                dir.read_callback_file(
                    c_str!("hdmi0_regs"),
                    data,
                    &crate::hdmi_debug::hdmi0_regs_callback,
                );
                dir.read_callback_file(
                    c_str!("hdmi1_regs"),
                    data,
                    &crate::hdmi_debug::hdmi1_regs_callback,
                );
                // `crtcN_regs`, the 13-register `crtc_regs` set (vc4_crtc.c:67-81)
                // registered per CRTC (:1176-1177) under the BCM2712 names (:1334,
                // :1348).
                dir.read_callback_file(
                    c_str!("crtc0_regs"),
                    data,
                    &crate::hvs_debug::crtc0_regs_callback,
                );
                dir.read_callback_file(
                    c_str!("crtc1_regs"),
                    data,
                    &crate::hvs_debug::crtc1_regs_callback,
                );
                // `vc4_hvs_debugfs_init`'s gen6 files (vc4_hvs.c:2121, :2122,
                // :2132).
                dir.read_callback_file(
                    c_str!("hvs_dlists"),
                    data,
                    &crate::hvs_debug::dlists_callback,
                );
                dir.read_callback_file(
                    c_str!("hvs_upm"),
                    data,
                    &crate::hvs_debug::upm_callback,
                );
                dir.read_callback_file(
                    c_str!("hvs_lbm"),
                    data,
                    &crate::hvs_debug::lbm_callback,
                );
                // `hvs_dlist_allocs` (vc4_hvs.c:2136, :358-386): the dlist pool's
                // nodes and its FRCNT-stamped stale lists.
                dir.read_callback_file(
                    c_str!("hvs_dlist_allocs"),
                    data,
                    &crate::hvs_debug::dlist_allocs_callback,
                );
                // vc4_hvs.c:2123-2124: only with a gamma block.
                if hvs_stepping == crate::mirror::pigra_hvs::Stepping::D0 {
                    dir.read_callback_file(
                        c_str!("gamma"),
                        data,
                        &crate::hvs_debug::gamma_callback,
                    );
                }
            },
        );

        // Nothing below can fail: this body runs inside the initializer
        // (`pin_init_scope`), i.e. after the driver data was allocated, and every
        // field below is a plain write or the infallible `debugfs::Scope::dir`. So
        // the IRQs, the runtime-PM enables and the module statics pass to
        // `PinnedDrop` here, in the reverse order of arming.
        pv1_irq_guard.dismiss();
        pv0_irq_guard.dismiss();
        for guard in Iterator::chain(hdmi_hsm_guards.into_iter(), hdmi_pm_guards).flatten() {
            guard.dismiss();
        }
        statics_guard.dismiss();

        Ok(try_pin_init!(PigraDrmDriver {
                drm: drm_dev,
                _hvs: hvs,
                _hvs_disp_clk: hvs_disp_clk.dismiss(),
                _hvs_clk: hvs_clk.dismiss(),
                _pv0: pv0,
                _hdmi0_core: hdmi0_core,
                _hdmi0_hd: hdmi0_hd,
                _hdmi0_csc: hdmi0_csc,
                _hdmi0_ram: hdmi0_ram,
                _hdmi0_dvp: hdmi0_dvp,
                _hdmi0_phy: hdmi0_phy,
                _hdmi0_rm: hdmi0_rm,
                _hdmi0_clks: hdmi0_clks,
                _pv1: _pv1_opt,
                _hdmi1_core: _hdmi1_core_opt,
                _hdmi1_hd: _hdmi1_hd_opt,
                _hdmi1_dvp: _hdmi1_dvp_opt,
                _hdmi1_phy: _hdmi1_phy_opt,
                _hdmi1_rm: _hdmi1_rm_opt,
                _hdmi1_csc: _hdmi1_csc_opt,
                _hdmi1_ram: _hdmi1_ram_opt,
                _hdmi1_clks: hdmi1_clks,
                _hdmi0_cec_bank: hdmi0_cec,
                _hdmi1_cec_bank: hdmi1_cec,
                _debugfs <- debugfs_init,
            }))
        })
    }
}
