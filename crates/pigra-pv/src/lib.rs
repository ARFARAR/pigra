// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles this crate as edition 2021 (7.4 Makefile:484), where the let chain this lint
// proposes does not parse; the kernel allows it too (Makefile:497).
#![allow(clippy::collapsible_if)]
//! Hardware-side mirror of the Pi 5 pixelvalve, the timing generator of a CRTC
//! (`drivers/gpu/drm/vc4/vc4_crtc.c`, 7.4.0). Pure register operations over
//! `pigra_asm::MmioBank`. The DRM CRTC, atomic state, page flips, the encoder
//! hooks and the IRQ registration are in the kernel module (`kernel/drm`) that
//! uses this crate.

// This crate is built twice. Under cargo, `pigra_asm` and `pigra_regs` are the
// dependencies in Cargo.toml, re-exported here so that the sub-modules can say
// `crate::pigra_asm::*` / `crate::pigra_regs::*`. Under Kbuild, this file is
// `#[path]`-mounted inside the kernel module, whose crate root declares its own
// `mod pigra_asm; mod pigra_regs;`, and the same paths resolve there. Only
// Kbuild sets the `CONFIG_RUST` cfg.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

#[cfg(feature = "asm-canary")]
pub mod asm_canary;
pub mod disable_at_boot;
pub mod error;
pub mod fifo;
pub mod irq;
pub mod probe;
pub mod reset;
pub mod runtime;
pub mod timing;

pub use error::PvError;
pub use fifo::{PvFifoLevels, PvFormat};
pub use irq::PvIrqEvents;
pub use probe::{PvInfo, PvTimingSnapshot, probe, probe_timing};
pub use reset::pixelvalve_reset;
pub use timing::{ClockSelect, PvMode, PvPpc, PvTimingInputs};
