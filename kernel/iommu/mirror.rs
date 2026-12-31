// SPDX-License-Identifier: GPL-2.0
//! Bridge to `crates/pigra-iommu/src/lib.rs` via `#[path]`-include. Brings the
//! pigra-iommu mirror (cache / error / init / sync; `pt` is host-only,
//! `#[cfg(not(CONFIG_RUST))]`) into the kernel crate so `ffi.rs` calls it
//! directly.
//!
//! pigra-iommu sub-modules use `super::*` for sibling references: in cargo
//! that is the crate root, here `crate::mirror::inner`, the path-included
//! lib.rs. `crate::pigra_asm::MmioBank` and
//! `crate::pigra_regs::*` resolve via the `mod pigra_asm;` / `mod pigra_regs;`
//! declarations at the kernel crate root (`mod_main.rs`).
// `unused_imports`: the crate root's `pub use` re-exports that this consumer does not name.
// `unreachable_pub`: the mirror's `pub` API is crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-iommu/src/lib.rs"]
pub(crate) mod inner;
pub(crate) use inner::*;
