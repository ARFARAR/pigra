// SPDX-License-Identifier: GPL-2.0

//! `pigra-v3d-mmu` mirror mount — mirrors `crates/pigra-v3d-mmu/src/lib.rs`
//! at `crate::v3d_mmu::inner::*` exactly as `kernel/v3d/mirror.rs` mounts
//! `pigra-drm`. `pigra_asm` and `pigra_regs` path-mounts at crate root are
//! already in scope, so `use pigra_asm::…` and `use pigra_regs::mmu::…`
//! inside the mirrored source resolve to the right roots.

// Same lint set as the sibling mounts (`mirror.rs`): `unused_attributes` for the
// mounted crate-level `#![no_std]`, `unreachable_pub` for its crate-internal `pub` API.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-v3d-mmu/src/lib.rs"]
pub(crate) mod inner;

pub(crate) use inner::*;
