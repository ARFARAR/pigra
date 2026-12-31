// SPDX-License-Identifier: GPL-2.0

//! pigra-v3d: out-of-tree Rust kernel module wrapping the pigra-rust V3D 7.1
//! hardware mirror. Drives the BCM2712 V3D core (Raspberry Pi 5) DT node
//! `brcm,2712-v3d`, logs decoded identification via dev_info on probe,
//! registers IRQ handlers for hub and core lines, and exposes a DRM render
//! node with the 14 V3D ioctls (`drm.rs`).
//!
//! Bridge layout:
//! - `pigra_asm`  — `#[path]`-mount of `crates/pigra-asm/src/bank.rs`; provides
//!                  the `MmioBank` trait without AArch64 asm helpers.
//! - `pigra_regs` — `#[path]`-mount of `crates/pigra-regs/src/lib.rs`; provides
//!                  all V3D_* constants at `crate::pigra_regs::*`.
//! - `mirror`     — `#[path]`-mount of `crates/pigra-drm/src/lib.rs`; full mirror
//!                  surface (probe, irq, cache, sms, reset, ...).
//! - `v3d_mmu`    — `#[path]`-mount of `crates/pigra-v3d-mmu/src/lib.rs`.
//! - `mmio_adapter` — `KernelBank` adapter wrapping `&IoMem<SIZE>` as `MmioBank`.
//!
//! UAPI constants in `uapi.rs` are restated from
//! `include/uapi/drm/v3d_drm.h`, which the kernel's Rust bindings do not cover.
//! Kbuild does not consume Cargo manifests, so the workspace crates are mounted
//! by path instead of linked.

// First: its macros are visible only in the modules declared after it.
#[macro_use]
#[path = "../common/verbose.rs"]
mod verbose;
mod pigra_asm;
mod pigra_regs;
mod mirror;
mod v3d_mmu;
mod mmio_adapter;
mod bank;
mod uapi;
mod drm;
// The `DRM_GEM_FOPS` builder `drm` shares with pigra_drm.
// Mounted here, not in `drm.rs`, so that the `#[path]`s inside module files
// stay the bridges to crates/ (`pigra_asm.rs`, `mirror.rs`), which build
// without the `kernel` crate.
#[path = "../common/fops_cell.rs"]
mod fops_cell;
mod driver;
mod overflow;
mod runtime_ops;
mod perfmon;

use crate::drm::PigraV3dDriver;

unsafe extern "C" {
    /// The `verbose` module parameter (`drm_dbg_shim.c`), read by
    /// `verbose::enabled`.
    #[link_name = "pigra_v3d_verbose"]
    static VERBOSE: core::sync::atomic::AtomicBool;
}

kernel::module_platform_driver! {
    type: PigraV3dDriver,
    name: "pigra_v3d",
    authors: ["pigra-rust"],
    description: "V3D 7.1 GPU driver of the BCM2712 (DRM render node), the v3d replacement (Rust)",
    license: "GPL v2",
}

#[cfg(MODULE)]
#[doc(hidden)]
#[cfg_attr(not(target_os = "macos"), link_section = ".modinfo")]
#[used(compiler)]
pub static __PIGRA_V3D_VERSION: [u8; 14] = *b"version=0.1.0\0";
