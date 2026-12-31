// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
// Kbuild compiles the `#[path]`-mounted copy as edition 2021 (Makefile:484), where this lint's
// let-chain fix does not parse; the kernel allows it too (Makefile:497).
#![allow(clippy::collapsible_if)]
//! MMIO register definitions of the BCM2712 (Raspberry Pi 5) blocks that the pigra drivers use: V3D
//! 7.1, HVS, pixel valves, HDMI, the MOP writeback blocks, the HEVC decoder and the IOMMU.
//!
//! Values mirror the register headers of the in-tree drivers (`v3d_regs.h`, `vc4_regs.h`,
//! `vc4_hdmi_regs.h`, `hevc_d_hw.h`) and the defines in their `.c` files. `file.c:line` is a line
//! of Linux 7.4.0. The crate is data only: it does no MMIO.

pub mod argon;
pub mod csd;
pub mod ctl;
pub mod gens;
pub mod hdmi;
pub mod hub;
pub mod hvs;
pub mod iommu;
pub mod mmu;
pub mod mop;
pub mod pctr;
pub mod pv;
pub mod sms;
pub mod tfu;

// Downstream crates (for example `pigra_drm::irq`) use `pigra_regs::V3D_GEN_71` directly at the
// crate root.
pub use gens::{V3D_GEN_33, V3D_GEN_41, V3D_GEN_42, V3D_GEN_71};
