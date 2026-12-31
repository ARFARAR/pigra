// SPDX-License-Identifier: GPL-2.0
//! `crates/pigra-regs`, included by `#[path]`, so that the mirror code resolves
//! `pigra_regs::*` exactly as in the cargo workspace. `hdmi` and `pv` are for
//! the crates `mirror.rs` includes.
// `unused_imports`: re-exports below that this module's code does not name.
// `unreachable_pub`: pigra-regs' `pub` constants are crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-regs/src/lib.rs"]
mod inner;
pub(crate) use inner::{argon, ctl, gens, hdmi, hub, hvs, iommu, mmu, mop, pv, sms};
pub(crate) use inner::{V3D_GEN_33, V3D_GEN_41, V3D_GEN_42, V3D_GEN_71};
