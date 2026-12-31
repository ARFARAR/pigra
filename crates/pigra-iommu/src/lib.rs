// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles the #[path]-mounted copy as edition 2021 (`rust_common_flags` in the kernel
// Makefile), where this lint's let-chain fix does not parse; the kernel allows the lint too.
#![allow(clippy::collapsible_if)]
//! Hardware-side mirror of `drivers/iommu/bcm2712-iommu.c` and
//! `bcm2712-iommu-cache.c` (rpi-7.4.y `29a1ac82`): pure register operations
//! over `pigra_asm::MmioBank` plus the DT aperture arithmetic. On 7.4 the page
//! table is the C generic_pt `bcm2712` format, which `kernel/iommu/iommu_shim.c`
//! calls as upstream does; allocation, locking, DT property reads and the
//! `iommu_ops` callbacks are kernel-side too and call this crate for every
//! register access.
//!
//! `pt` is a mirror of the page-table code of the 7.2 driver, kept as a
//! host-only reference with its tests and benches; it is never compiled into
//! the module.

// Dual-build alias for the workspace dependencies. In cargo, `pigra_asm` and
// `pigra_regs` come from the extern prelude (declared in Cargo.toml); we
// re-export them at our crate root so production sub-modules can use uniform
// `crate::pigra_asm::*` / `crate::pigra_regs::*` paths. In rust-for-linux
// Kbuild, this lib.rs is `#[path]`-mounted at `crate::mirror::inner` of the
// kernel-module crate, which declares its own `mod pigra_asm; mod pigra_regs;`
// at the kernel-crate root — so `crate::pigra_asm::*` resolves there
// directly. The `CONFIG_RUST` cfg flag is set by Kbuild only and never by
// cargo, making it the build-context discriminator.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

#[cfg(feature = "asm-canary")]
pub mod asm_canary;
pub mod cache;
pub mod error;
pub mod init;
#[cfg(not(CONFIG_RUST))]
pub mod pt;
pub mod sync;

pub use error::{IommuCacheError, IommuError, PtError};
pub use init::{
    DtAperture, IommuConfig, IommuInfo, attach_program, config_from_dt, decode_info, disable,
    probe_init, read_debug_info,
};
#[cfg(not(CONFIG_RUST))]
pub use pt::{
    L2Fill, L2Step, MapRequest, MapResult, PtConfig, PtCursor, iova_to_phys, iova_to_phys_with,
    link_l2_in_top, lx_pagewords_shift, map, map_begin, map_l2, unmap, unmap_begin, unmap_l2,
};
pub use sync::{SyncKind, shootdown_range, sync_tlb, tlb_clear};
