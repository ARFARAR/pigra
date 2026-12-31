// SPDX-License-Identifier: GPL-2.0

//! `pigra_hevc.ko`: the V4L2 stateless driver of the BCM2712 HEVC decoder (DT
//! node `brcm,bcm2712-hevc-dec`), a replacement of `rpi_hevc_dec`.
//!
//! - `pigra_asm`, `pigra_regs`, `mirror`: the workspace crates `pigra-asm` (its
//!   `MmioBank` trait alone), `pigra-regs` and `pigra-hevc`, mounted with
//!   `#[path]`. `mirror` programs the registers.
//! - `mmio_adapter`, `bank`: the mirror's `MmioBank` over the kernel's `IoMem`.
//! - `driver`: probe and remove. `power`: runtime PM.
//! - `submit`, `job`, `irq`: a frame from `device_run` to its completion.
//! - `v4l2`, `format`: the Rust side of `v4l2_shim.c`.

// First: its macros are visible only in the modules declared after it.
#[macro_use]
#[path = "../common/verbose.rs"]
mod verbose;
mod pigra_asm;
mod pigra_regs;
mod mirror;
mod mmio_adapter;
mod bank;
mod driver;
mod format;
mod irq;
mod job;
mod power;
mod submit;
mod v4l2;

use crate::driver::PigraHevcDriver;

unsafe extern "C" {
    /// The `verbose` module parameter (`v4l2_shim.c`), read by
    /// `verbose::enabled`.
    #[link_name = "pigra_hevc_verbose"]
    static VERBOSE: core::sync::atomic::AtomicBool;
}

kernel::module_platform_driver! {
    type: PigraHevcDriver,
    name: "pigra_hevc",
    authors: ["pigra-rust"],
    description: "BCM2712 HEVC decoder driver (V4L2 stateless), the rpi_hevc_dec replacement (Rust)",
    license: "GPL v2",
}

#[cfg(MODULE)]
#[doc(hidden)]
#[cfg_attr(not(target_os = "macos"), link_section = ".modinfo")]
#[used(compiler)]
pub static __PIGRA_HEVC_VERSION: [u8; 14] = *b"version=0.1.0\0";
