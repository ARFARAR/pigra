// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles this crate as edition 2021 (7.4 Makefile:484), where the let chain this lint
// proposes does not parse; the kernel allows it too (Makefile:497).
#![allow(clippy::collapsible_if)]
//! Hardware-side mirror of the Pi 5 Argon HEVC decoder driver
//! (`drivers/media/platform/raspberrypi/hevc_dec/`, 7.4.0). Pure register
//! operations over `pigra_asm::MmioBank`. V4L2, the interrupt handlers, the
//! firmware clock and the job queue are in the kernel module (`kernel/hevc`)
//! that uses this crate.

// This crate is built twice. Under cargo, `pigra_asm` and `pigra_regs` are the
// dependencies in Cargo.toml, re-exported here so that the sub-modules can say
// `crate::pigra_asm::*` / `crate::pigra_regs::*`. Under Kbuild, this file is
// `#[path]`-mounted at `crate::mirror::inner` of the kernel module, whose crate
// root declares its own `mod pigra_asm; mod pigra_regs;`, and the same paths
// resolve there. Only Kbuild sets the `CONFIG_RUST` cfg.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

pub mod asm_canary;
pub mod capture;
pub mod cmd_buf;
pub mod decode_slice;
pub mod error;
pub mod irq;
pub mod phase1;
pub mod phase1_writers;
pub mod phase2;
pub mod phase2_frame;
pub mod pipeline;
pub mod pools;
pub mod power;
pub mod pre_slice;
pub mod prob_init;
pub mod probe;
pub mod v4l2_hevc;
