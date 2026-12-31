// SPDX-License-Identifier: GPL-2.0
//! `MmioBank` adapter wrapping a kernel-side `&IoMem<SIZE>`. Lets generic
//! mirror functions in `pigra-drm` consume kernel MMIO without code change.
//!
//! `kernel::io::Io::write32` takes args `(val, offset)`; `MmioBank::write32`
//! takes `(offset, val)` — the adapter swaps.
// 7.4: `Io<'a>` takes `self` by value and is implemented for `&IoMem`
// (`io.rs:489`, `io.rs:1227`; `io/mem.rs:320-328`) — needed for read32/write32.
use kernel::io::Io;
use kernel::io::mem::IoMem;
use crate::pigra_asm::MmioBank;

// 7.4: the bank holds `&'a IoMem<'a, SIZE>`, what `DevresLt::access` returns
// (`devres.rs:481`); the library does the `'static` erasure itself
// (`IoMem<'static>` exists only inside `DevresIoMem`, `io/mem.rs:263`).
pub(crate) struct KernelBank<'a, const SIZE: usize> {
    io: &'a IoMem<'a, SIZE>,
}

impl<'a, const SIZE: usize> KernelBank<'a, SIZE> {
    pub(crate) fn new(io: &'a IoMem<'a, SIZE>) -> Self {
        Self { io }
    }
}

// `#[inline(always)]` is required. `Io::write32` goes through
// `io_view_assert`, which carries a
// `build_assert!(offset_valid::<u32>(0, offset, SIZE))` (7.4 `io.rs:269`)
// that is eliminated only when the const offset is visible at the io.rs call
// site. Without forced inlining LLVM may emit the trait method as an outlined
// function with the runtime check, which references `rust_build_error` and
// breaks MODPOST (the kernel does not export that symbol).
impl<'a, const SIZE: usize> MmioBank for KernelBank<'a, SIZE> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.io.read32(offset)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, val: u32) {
        self.io.write32(val, offset)
    }
}

/// Count of PCTR accesses rejected by the runtime range check. Provably
/// unreachable (max perfmon offset `V3D_PCTR_0_PCTRX(31)` = 0x6fc, bank
/// SIZE = 16K): non-zero here means a wrong pigra-regs pctr constant.
pub(crate) static PCTR_IO_RANGE_ERRORS: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);

/// `MmioBank` adapter for the perfmon (PCTR) register block.
///
/// Unlike `KernelBank`, this maps onto the runtime-checked `try_read32` /
/// `try_write32` Io accessors. The perfmon mirror walks `SRC_X(i/4)` /
/// `PCTRX(i)` with loop-variable offsets, and the strict accessors carry a
/// `build_assert!(offset_valid)` that LLVM must eliminate by proving the
/// offset range at compile time, which it does not do on every kernel version
/// (then MODPOST fails on `rust_build_error`, as described on `KernelBank`
/// above). An out-of-range access, which cannot happen, counts into
/// [`PCTR_IO_RANGE_ERRORS`] and does nothing (a read returns 0).
pub(crate) struct PctrBank<'a, const SIZE: usize> {
    io: &'a IoMem<'a, SIZE>,
}

impl<'a, const SIZE: usize> PctrBank<'a, SIZE> {
    pub(crate) fn new(io: &'a IoMem<'a, SIZE>) -> Self {
        Self { io }
    }
}

impl<'a, const SIZE: usize> MmioBank for PctrBank<'a, SIZE> {
    fn read32(&self, offset: usize) -> u32 {
        match self.io.try_read32(offset) {
            Ok(v) => v,
            Err(_) => {
                PCTR_IO_RANGE_ERRORS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                0
            }
        }
    }
    fn write32(&self, offset: usize, val: u32) {
        if self.io.try_write32(val, offset).is_err() {
            PCTR_IO_RANGE_ERRORS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }
    }
}
