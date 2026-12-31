// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
// Kbuild compiles the #[path]-mounted copy as edition 2021 (`rust_common_flags` in the kernel
// Makefile), where this lint's let-chain fix does not parse; the kernel allows the lint too.
#![allow(clippy::collapsible_if)]
//! AArch64 inline-ASM helpers for MMIO accesses and memory barriers.
//!
//! All `mmio_*` routines are `unsafe`: caller guarantees the address is a
//! valid, mapped device-memory pointer for the access width.

pub mod bank;
pub use bank::{MmioBank, MmioBankRead, MmioBankWrite};

use core::arch::asm;

/// Reads a 32-bit value from a device-memory address using a load instruction.
///
/// # Safety
///
/// `addr` must be a valid, mapped, aligned device-memory address that is
/// accessible for a 32-bit read and outlives this call.
#[inline(always)]
pub unsafe fn mmio_read32(addr: usize) -> u32 {
    let val: u32;
    unsafe {
        asm!(
            "ldr {val:w}, [{addr}]",
            val = out(reg) val,
            addr = in(reg) addr,
            options(nostack, preserves_flags),
        );
    }
    val
}

/// Writes a 32-bit value to a device-memory address using a store instruction.
///
/// # Safety
///
/// `addr` must be a valid, mapped, aligned device-memory address that is
/// accessible for a 32-bit write and outlives this call.
#[inline(always)]
pub unsafe fn mmio_write32(addr: usize, val: u32) {
    unsafe {
        asm!(
            "str {val:w}, [{addr}]",
            val = in(reg) val,
            addr = in(reg) addr,
            options(nostack, preserves_flags),
        );
    }
}

#[inline(always)]
pub fn dsb_sy() {
    // SAFETY: barrier instruction; no memory access, no side effects beyond what asm! declares as clobbers
    unsafe {
        asm!("dsb sy", options(nostack, preserves_flags));
    }
}

#[inline(always)]
pub fn dmb_sy() {
    // SAFETY: barrier instruction; no memory access, no side effects beyond what asm! declares as clobbers
    unsafe {
        asm!("dmb sy", options(nostack, preserves_flags));
    }
}

#[inline(always)]
pub fn isb() {
    // SAFETY: barrier instruction; no memory access, no side effects beyond what asm! declares as clobbers
    unsafe {
        asm!("isb", options(nostack, preserves_flags));
    }
}

/// Host `MmioBank` that maps offsets onto a fixed base address through
/// [`mmio_read32`] / [`mmio_write32`]: a bare `ldr` / `str` with no barrier,
/// unlike the kernel's `readl` / `writel` (`dmb oshld` after the load,
/// `dmb oshst` before the store, arm64 `asm/io.h`). The asm carries no
/// `nomem`, so the compiler does not move memory accesses across it; the CPU
/// may still reorder them against Normal memory. It has no callers; the
/// kernel modules use the banks of `kernel/*/mmio_adapter.rs`.
pub struct RealMmioBank {
    base: usize,
}

impl RealMmioBank {
    /// Returns a new `RealMmioBank` anchored at `base`.
    ///
    /// # Safety
    ///
    /// `base` must point at a mapped, aligned device-memory bank that
    /// outlives the returned `RealMmioBank`.
    pub const unsafe fn new(base: usize) -> Self {
        Self { base }
    }
}

impl MmioBank for RealMmioBank {
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        unsafe { crate::mmio_read32(self.base + offset) }
    }
    #[inline]
    fn write32(&self, offset: usize, val: u32) {
        unsafe { crate::mmio_write32(self.base + offset, val) }
    }
}
