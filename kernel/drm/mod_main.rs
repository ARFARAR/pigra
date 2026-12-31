// SPDX-License-Identifier: GPL-2.0

//! pigra-drm: the display driver of the BCM2712 (Raspberry Pi 5) in one
//! module, in place of the KMS side of the in-tree `vc4` (HVS, PV, HDMI). It
//! binds to the HVS platform node (`brcm,bcm2712-hvs`), which is the DRM parent
//! device, and acquires the banks and clocks of PV0/PV1 and HDMI0/HDMI1 as
//! foreign DT nodes (`banks.rs`, `driver.rs`). The mirror crates
//! `pigra-{hvs,pv,hdmi}` are included by `#[path]` (`mirror*.rs`).
//!
//! - `mode_configure.rs`: atomic modeset, called from the pipe enable of
//!   `modeset_shim.c`;
//! - `plane_alloc.rs`: per-commit UPM, LBM and dlist allocation at atomic_check;
//! - `plane_update.rs`: plane dlist build and flush, the HVS end-of-frame
//!   interrupt and the `EOF_FRAMES` counter;
//! - `irq_handler.rs`: PV vblank interrupts and page flip completion;
//! - `disable_at_boot.rs`: quiesce of the outputs the firmware left on;
//! - `hvs_debug.rs`, `hdmi_debug.rs`: the `hvs_dump` and `hdmi{0,1}_regs`
//!   debugfs files.
//!
//! DRM minor numbers are not fixed, they climb across insmod cycles: find the
//! card by `/sys/class/drm/card*/device/driver`.
//!
//! The driver registers a raw `bindings::drm_driver`, not a `drm::Device<T>`:
//! the Rust abstraction derives `driver_features` from `FEAT_GEM` and
//! `FEAT_RENDER` alone (rust/kernel/drm/device.rs:155-163, :192)
//! and has no setter for `DRIVER_MODESET | DRIVER_ATOMIC`.

// `try_pin_init!` over the fields of `PigraDrmDriver` exceeds the default macro
// recursion limit in the Kbuild build (edition 2021).
#![recursion_limit = "256"]

// First: its macros are visible only in the modules declared after it.
#[macro_use]
#[path = "../common/verbose.rs"]
mod verbose;
mod drm;
// The `DRM_GEM_FOPS` builder that `drm` shares with pigra_v3d. Mounted here and
// not in `drm.rs`, so that every other `#[path]` inside a module file leads to
// crates/ (`pigra_asm.rs`, `mirror.rs`), which build without the `kernel` crate.
#[path = "../common/fops_cell.rs"]
mod fops_cell;
mod driver;
mod banks;
mod mirror;
mod mmio_adapter;
mod pigra_asm;
mod pigra_regs;
mod irq_handler;
mod plane_alloc;
mod plane_update;
mod mode_configure;
mod crtc_colour;
mod disable_at_boot;
mod hvs_debug;
mod hdmi_debug;
mod hdmi_cec;
mod hdmi_audio;
mod hdmi_pm;

use crate::driver::PigraDrmDriver;
use kernel::prelude::{pin_data, try_pin_init, Error, PinInit, Result};

unsafe extern "C" {
    /// hdmi_audio_shim.c: `platform_driver_register` / `_unregister` of the
    /// `pigra-hdmi-audio` child driver. 0 / -errno.
    fn pigra_drm_hdmi_audio_driver_register() -> core::ffi::c_int;
    fn pigra_drm_hdmi_audio_driver_unregister();
    /// hdmi_pm_shim.c: `platform_driver_register` / `_unregister` of
    /// `pigra-hdmi`, the HDMI devices' runtime-PM owner.
    fn pigra_drm_hdmi_driver_register() -> core::ffi::c_int;
    fn pigra_drm_hdmi_driver_unregister();
    /// drivers/video/nomodeset.c, what `drm_firmware_drivers_only`
    /// (include/drm/drm_drv.h) returns: `nomodeset` was given.
    fn video_firmware_drivers_only() -> bool;
    /// The `verbose` module parameter (`modeset_shim.c`), read by
    /// `verbose::enabled`.
    #[link_name = "pigra_drm_verbose"]
    static VERBOSE: core::sync::atomic::AtomicBool;
}

/// The `pigra-hdmi` platform driver, registered once per module.
/// `platform_driver_register` binds the DT's HDMI devices synchronously and its
/// probe never defers, so the HVS probe normally finds both bound (it defers
/// otherwise).
struct HdmiPmDriver;

impl HdmiPmDriver {
    fn register() -> Result<Self> {
        // SAFETY: plain C call from module init; the driver struct is a
        // static of this module.
        kernel::error::to_result(unsafe { pigra_drm_hdmi_driver_register() })?;
        Ok(Self)
    }
}

impl Drop for HdmiPmDriver {
    fn drop(&mut self) {
        // SAFETY: `register` succeeded (a value of this type exists).
        unsafe { pigra_drm_hdmi_driver_unregister() };
    }
}

/// The `pigra-hdmi-audio` platform driver, registered once per module and never
/// per bind: a registration that outlived `rmmod` would leave the driver struct
/// in freed module memory.
struct HdmiAudioDriver;

impl HdmiAudioDriver {
    fn register() -> Result<Self> {
        // SAFETY: plain C call from module init; the driver struct is a
        // static of this module.
        kernel::error::to_result(unsafe { pigra_drm_hdmi_audio_driver_register() })?;
        Ok(Self)
    }
}

impl Drop for HdmiAudioDriver {
    fn drop(&mut self) {
        // SAFETY: `register` succeeded (a value of this type exists).
        unsafe { pigra_drm_hdmi_audio_driver_unregister() };
    }
}

/// The first step of `vc4_drm_register` (vc4_drv.c:551-552): with `nomodeset` on the
/// command line nothing registers, and the module does not load.
fn refuse_nomodeset() -> Result {
    // SAFETY: no arguments; reads a flag set while the command line was parsed.
    if unsafe { video_firmware_drivers_only() } {
        return Err(kernel::error::code::ENODEV);
    }
    Ok(())
}

/// `kernel::module_platform_driver!` (rust/kernel/platform.rs:156-159,
/// driver.rs:264-292) plus the audio and HDMI drivers. Fields drop in
/// declaration order: `_driver` first, since every unbind removes its audio
/// children and disables the HDMI devices' runtime PM in `PinnedDrop`; then
/// `_hdmi_audio`, with no device left on it; `_hdmi_pm` last, whose remove
/// finds runtime PM disabled. pin-init initialises in the order the initializer
/// is written: `_hdmi_pm`, `_hdmi_audio`, `_driver`, so the first probe finds
/// the HDMI devices bound and the driver its children bind to.
#[pin_data]
struct DriverModule {
    #[pin]
    _driver: kernel::driver::Registration<kernel::platform::Adapter<PigraDrmDriver>>,
    _hdmi_audio: HdmiAudioDriver,
    _hdmi_pm: HdmiPmDriver,
}

impl kernel::InPlaceModule for DriverModule {
    fn init(module: &'static kernel::ThisModule) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            _hdmi_pm: {
                refuse_nomodeset()?;
                HdmiPmDriver::register()?
            },
            _hdmi_audio: HdmiAudioDriver::register()?,
            _driver <- kernel::driver::Registration::new(
                <Self as kernel::ModuleMetadata>::NAME,
                module,
            ),
        })
    }
}

kernel::prelude::module! {
    type: DriverModule,
    name: "pigra_drm",
    authors: ["pigra-rust"],
    description: "BCM2712 display driver (HVS, PV, HDMI), the vc4 replacement (Rust)",
    license: "GPL v2",
}

#[cfg(MODULE)]
#[doc(hidden)]
#[cfg_attr(not(target_os = "macos"), link_section = ".modinfo")]
#[used(compiler)]
pub static __PIGRA_DRM_VERSION: [u8; 14] = *b"version=0.1.0\0";
