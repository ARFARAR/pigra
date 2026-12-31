// SPDX-License-Identifier: GPL-2.0
//! Bridge to `crates/pigra-regs/src/lib.rs` via `#[path]`-include. Brings
//! the entire pigra-regs constant tree into the kernel crate so path-included
//! mirror code can resolve `pigra_regs::*` paths exactly as in the workspace.
// `unused_imports`: re-exports below that this module's code does not name.
// `unreachable_pub`: pigra-regs' `pub` constants are crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-regs/src/lib.rs"]
mod inner;
pub(crate) use inner::{argon, csd, ctl, gens, hub, hvs, iommu, mmu, pctr, sms, tfu};
pub(crate) use inner::{V3D_GEN_33, V3D_GEN_41, V3D_GEN_42, V3D_GEN_71};
