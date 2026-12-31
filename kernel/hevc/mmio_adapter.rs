// SPDX-License-Identifier: GPL-2.0
//! `MmioBank` adapter wrapping a kernel-side `&IoMem<SIZE>`. Lets generic
//! mirror functions in `pigra-hevc` consume kernel MMIO without code change.
//!
//! `kernel::io::Io::write32` takes `(val, offset)`, `MmioBank::write32` takes
//! `(offset, val)`: the adapter swaps them.
// `Io` is in scope for read32/write32, `IoBase` for `as_view()`, the only way
// to `Mmio::relaxed` (rust/kernel/io.rs:1425).
use kernel::io::mem::IoMem;
use kernel::io::{Io, IoBase};
use crate::pigra_asm::MmioBank;

// 7.4: a `DevresIoMem` access yields `&'a IoMem<'a, SIZE>` (the library
// erases `'static`, rust/kernel/devres.rs:481), and `&IoMem` is an `IoBase`
// whose `Io` methods take it by value (rust/kernel/io/mem.rs:320-328,
// rust/kernel/io.rs:489, :1227).
pub(crate) struct KernelBank<'a, const SIZE: usize> {
    io: &'a IoMem<'a, SIZE>,
}

impl<'a, const SIZE: usize> KernelBank<'a, SIZE> {
    pub(crate) fn new(io: &'a IoMem<'a, SIZE>) -> Self {
        Self { io }
    }
}

// `#[inline(always)]` is required. `IoMem::write32` carries
// `build_assert!(offset_valid::<u32>(offset, SIZE))`, which the compiler can
// only remove when it sees the constant offset at the call. An outlined method
// keeps the check, references `rust_build_error` and fails MODPOST, because the
// kernel does not export that symbol. `program_phase2_frame` is such a caller:
// it computes the offsets of the 16 reference slots in a loop.
impl<'a, const SIZE: usize> MmioBank for KernelBank<'a, SIZE> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.io.read32(offset)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, val: u32) {
        self.io.write32(val, offset)
    }
    /// `writel_relaxed` (rust/kernel/io.rs:1433), upstream's `apb_write`
    /// (hevc_d_hw.h:94) for the Phase 2 setup registers; the trigger stays
    /// `write32` = `writel`, upstream's `apb_write_final` (:101). The trait's
    /// default would make every relaxed write a `writel`.
    #[inline(always)]
    fn write32_relaxed(&self, offset: usize, val: u32) {
        self.io.as_view().relaxed().write32(val, offset)
    }
}
