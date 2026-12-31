// SPDX-License-Identifier: GPL-2.0-only
//! V3D 7.1 inline MMU: `no_std` mirror of upstream
//! `drivers/gpu/drm/v3d/v3d_mmu.c` (identical in 7.2 and 7.4), plus the IOVA
//! allocator of the V3D address space.
//!
//! V3D 7.1 has its own internal MMU (separate from the system iommu4). Each
//! V3D BO occupies a contiguous IOVA range in the V3D address space; PTEs are
//! 32-bit entries in a 4 MiB page table allocated at probe-time
//! (`pigra_regs::mmu::V3D_PT_BYTES`). The table is shared by every BO create,
//! import, free and overflow chunk with no lock, as upstream's `v3d->pt` is
//! (`v3d_mmu.c:137`, `:159`), so `insert_ptes` / `remove_ptes` take it as
//! `&[AtomicU32]` and write with `Relaxed` stores: a shared view that may
//! coexist on several threads, where `&mut [u32]` may not. Mesa-generated
//! command lists reference V3D virtual addresses; the inline MMU translates to
//! AXI physical addresses for DRAM access.
//!
//! This crate provides the pure-logic mirror — all MMIO is via the
//! `pigra_asm::MmioBank` trait abstraction, so the same code runs against
//! `pigra_test_bank` mocks in tests and against `KernelBank` in the
//! kernel wrapper at `kernel/v3d/`.

#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles the #[path]-mounted copy as edition 2021 (`rust_common_flags` in the kernel
// Makefile), where this lint's let-chain fix does not parse; the kernel allows the lint too.
#![allow(clippy::collapsible_if)]

// Dual-build alias for the workspace deps. In cargo, `pigra_asm` and
// `pigra_regs` come from the extern prelude; we re-export them at our crate
// root so production sub-modules can use uniform `crate::pigra_asm::*` /
// `crate::pigra_regs::*` paths. In rust-for-linux Kbuild this lib.rs is
// `#[path]`-mounted at `crate::v3d_mmu::inner` of the kernel-module crate,
// which declares its own `mod pigra_asm; mod pigra_regs;` at the kernel
// crate root — so `crate::pigra_asm::*` resolves there directly.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

// `#[cfg(test)] extern crate std;` so #[cfg(test)] blocks can use HashMap
// (pigra-test-bank's StatefulBank constructor needs it).
#[cfg(test)]
extern crate std;

#[cfg(feature = "asm-canary")]
pub mod asm_canary;
pub mod error;
pub mod flush;
pub mod init;
pub mod insert;
pub mod iova;
pub mod pte;
pub mod remove;

pub use error::MmuError;

/// Test fixtures for the page-table view (`insert_ptes` / `remove_ptes`).
#[cfg(test)]
pub(crate) mod test_pt {
    use core::sync::atomic::{AtomicU32, Ordering};
    use std::vec::Vec;

    /// A page table of `len` PTEs, each `fill`.
    pub(crate) fn table(len: usize, fill: u32) -> Vec<AtomicU32> {
        (0..len).map(|_| AtomicU32::new(fill)).collect()
    }

    /// The table's PTEs as plain words, for indexing in assertions.
    pub(crate) fn words(pt: &[AtomicU32]) -> Vec<u32> {
        pt.iter().map(|w| w.load(Ordering::Relaxed)).collect()
    }
}
