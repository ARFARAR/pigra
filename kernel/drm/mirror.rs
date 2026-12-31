// SPDX-License-Identifier: GPL-2.0

//! The mirror crates pigra-{hvs,pv,hdmi}, included by `#[path]` so that
//! `driver.rs` can call `mirror::pigra_hvs::probe::detect_stepping`,
//! `mirror::pigra_pv::probe::probe` and `mirror::pigra_hdmi::probe::probe`.
//!
//! Each crate has its own file here (`mirror_hvs.rs`, `mirror_pv.rs`,
//! `mirror_hdmi.rs`): rustc resolves a `#[path]` inside an inline module
//! against a directory named after that module, so
//! `../../crates/pigra-{x}/src/lib.rs` is written in a file of `kernel/drm/`
//! itself.
//!
//! The mirrors' `pigra_asm::MmioBank` and `pigra_regs::*` paths resolve through
//! `mod pigra_asm` and `mod pigra_regs` of the crate root (`mod_main.rs`).
// `unused_imports`: the crate roots' `pub use` re-exports that this consumer does not name.
// `unreachable_pub`: the mirrors' `pub` API is crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]

#[path = "mirror_hvs.rs"]
pub(crate) mod pigra_hvs;

#[path = "mirror_pv.rs"]
pub(crate) mod pigra_pv;

#[path = "mirror_hdmi.rs"]
pub(crate) mod pigra_hdmi;
