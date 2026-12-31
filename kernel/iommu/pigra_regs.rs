// SPDX-License-Identifier: GPL-2.0
//! Bridge to `crates/pigra-regs/src/lib.rs` via `#[path]`-include. The
//! pigra-iommu mirror only resolves `crate::pigra_regs::iommu::*`, so only
//! that module is re-exported.
// `unused_imports`: pigra-regs' root re-exports (`V3D_GEN_*`) this module never names.
// `unreachable_pub`: pigra-regs' `pub` constants are crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-regs/src/lib.rs"]
mod inner;
pub(crate) use inner::iommu;
