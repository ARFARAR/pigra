// SPDX-License-Identifier: GPL-2.0
//! Bridge to `crates/pigra-drm/src/lib.rs` via `#[path]`-include. Brings the
//! full pigra-drm mirror surface into the kernel crate so driver code can
//! call any pigra_drm API (probe, irq, cache, sms, reset, ...) directly.
//!
//! pigra-drm sub-modules use `super::*` for sibling references: in cargo that
//! is the crate root, here `crate::mirror::inner`, the path-included lib.rs.
//!
//! `pigra_asm::MmioBank` and `pigra_regs::*` paths in pigra-drm source resolve
//! via the `mod pigra_asm;` and `mod pigra_regs;` declarations at the kernel
//! crate root (`mod_main.rs`).
// `unused_imports`: the crate root's `pub use` re-exports that this consumer does not name.
// `unreachable_pub`: the mirror's `pub` API is crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-drm/src/lib.rs"]
pub(crate) mod inner;
pub(crate) use inner::*;
