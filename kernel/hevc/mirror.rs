// SPDX-License-Identifier: GPL-2.0
//! Mounts `crates/pigra-hevc/src/lib.rs` into the kernel crate with `#[path]`,
//! so the driver calls the hardware mirror directly.
//!
//! The mirror's modules name their siblings with `super::*`: under cargo that
//! is the crate root, here it is `crate::mirror::inner`. Its `pigra_asm` and
//! `pigra_regs` paths resolve through the modules of those names at this
//! crate's root (`mod_main.rs`).
// `unused_imports`: the crate root's `pub use` re-exports that this consumer does not name.
// `unreachable_pub`: the mirror's `pub` API is crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-hevc/src/lib.rs"]
pub(crate) mod inner;
pub(crate) use inner::*;
