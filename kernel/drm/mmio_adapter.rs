// SPDX-License-Identifier: GPL-2.0
//! `MmioBank` over the kernel's MMIO mappings, so that the mirror functions of
//! pigra-{hvs,pv,hdmi} run on them unchanged: [`KernelBank`] over an
//! `&IoMem<SIZE>`, [`RawPtrBank`] over a raw base pointer.
//!
//! `kernel::io::Io::write32` takes `(val, offset)`, `MmioBank::write32` takes
//! `(offset, val)`: the adapter swaps them.
//!
//! The `#[inline(always)]` of `KernelBank` is required: `Io::read32` / `write32`
//! reach `io_view_assert`, which carries a `build_assert!` on the offset
//! (Linux 7.4 rust/kernel/io.rs:259-276; every step is `#[inline(always)]`,
//! io.rs:865, io.rs:1103). The constant offset must be visible at the call
//! site, or the build emits the `rust_build_error` symbol that modpost rejects.
use crate::pigra_asm::MmioBank;
use core::ffi::c_void;
// `Io<'a>` takes `self` by value and is implemented for `&IoMem` through
// `IoBase` (Linux 7.4 rust/kernel/io/mem.rs:320-328, io.rs:1227); `IoBase` must
// be in scope for `as_view()`, the only way to `Mmio::relaxed` (io.rs:1425).
use kernel::io::mem::IoMem;
use kernel::io::{Io, IoBase};

pub(crate) struct KernelBank<'a, const SIZE: usize> {
    // `DevresLt::access` hands out `&'a IoMem<'a, SIZE>` (Linux 7.4
    // rust/kernel/devres.rs:481).
    io: &'a IoMem<'a, SIZE>,
}

impl<'a, const SIZE: usize> KernelBank<'a, SIZE> {
    pub(crate) fn new(io: &'a IoMem<'a, SIZE>) -> Self {
        Self { io }
    }
}

impl<'a, const SIZE: usize> MmioBank for KernelBank<'a, SIZE> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.io.read32(offset)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, val: u32) {
        self.io.write32(val, offset)
    }
    #[inline(always)]
    fn write32_relaxed(&self, offset: usize, val: u32) {
        self.io.as_view().relaxed().write32(val, offset)
    }
}

/// Counters of the accesses [`RawPtrBank`] refused, those made through
/// `banks::ForeignBank` included. `hvs_dump` (`hvs_debug.rs`) prints them as the
/// `MMIO_OOB` line.
///
/// `MmioBank::read32` returns a plain `u32`, so a refused read cannot return an
/// error: these counters and the one-shot `pr_err_once!` below report it. A
/// non-zero `MMIO_OOB` means that a caller computed an offset outside the DT
/// `reg` window or not dword-aligned.
static MMIO_OOB_READS: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static MMIO_OOB_WRITES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

/// `(reads, writes)` refused by [`RawPtrBank`]'s bounds check. Read by
/// `hvs_debug::dump_callback`.
#[inline]
pub(crate) fn mmio_oob_counts() -> (u64, u64) {
    use core::sync::atomic::Ordering::Relaxed;
    (
        MMIO_OOB_READS.load(Relaxed),
        MMIO_OOB_WRITES.load(Relaxed),
    )
}

/// `MmioBank` over a raw `*mut u8` MMIO base. Unlike `KernelBank`, whose
/// `build_assert!` rejects runtime offsets, it takes computed offsets (dlist RAM
/// writes, for example). It serves IRQ handlers and FFI callbacks, which have
/// only a base pointer from a module static.
///
/// Each access calls the C helper that `kernel::io::Mmio` calls for `u32`
/// (`rust/kernel/io.rs:732-752`, `impl_mmio_io_capable!(Mmio, u32, readl,
/// writel)`; relaxed: `:849`), i.e. `rust_helper_readl` / `writel` /
/// `writel_relaxed` (`rust/helpers/io.c:47-50,54-57,98-101`). On arm64
/// `readl` = `__raw_readl` + `__io_ar` (`include/asm-generic/io.h:231-232`;
/// `__io_ar` = `dma_rmb()` and a control dependency, `arch/arm64/include/asm/io.h:99-114`)
/// and `writel` = `__io_bw` + `__raw_writel` (`asm-generic/io.h:292-293`;
/// `__io_bw` = `dma_wmb()`, `asm/io.h:116`). A plain volatile access would be
/// `*_relaxed`, while every vc4 register access mirrored here is a full
/// `readl` / `writel` (`vc4_drv.h:771,710`, `vc4_crtc.c:58,64`,
/// `vc4_hdmi_regs.h:698,724`).
///
/// `size` is the mapped byte length of the window: the DT `reg` size that
/// `ForeignBank` carries, or the `IoMem<N>` constant for the HVS bank. `read32`
/// and `write32` are safe functions that take runtime offsets, so the bank
/// itself checks every offset, in release builds too.
pub(crate) struct RawPtrBank {
    base: *mut u8,
    size: usize,
}

impl RawPtrBank {
    /// `base` is the ioremap'd window base, `size` its mapped byte length. A
    /// `size` of 0 refuses every access, which shows up as `MMIO_OOB`.
    #[inline]
    pub(crate) fn new(base: *mut u8, size: usize) -> Self {
        Self { base, size }
    }

    /// The bounds and alignment check of every access (`offset % 4 != 0` is
    /// refused, as by `Io`'s `offset_valid`, io.rs:149-156). Counts each refusal
    /// in `MMIO_OOB` and reports the first.
    #[inline]
    fn in_range(&self, offset: usize, is_write: bool) -> bool {
        if crate::pigra_asm::bank::offset_in_bank32(offset, self.size) {
            return true;
        }
        use core::sync::atomic::Ordering::Relaxed;
        if is_write {
            MMIO_OOB_WRITES.fetch_add(1, Relaxed);
        } else {
            MMIO_OOB_READS.fetch_add(1, Relaxed);
        }
        kernel::pr_err_once!(
            "pigra-drm: RawPtrBank misaligned or out-of-bounds {} at offset {:#x} (mapped size {:#x}) — refused\n",
            if is_write { "write" } else { "read" },
            offset,
            self.size,
        );
        false
    }
}

// SAFETY: `base` is the MMIO base of a mapping whose owner (a `ForeignBank` or
// the driver's `Devres`) outlives every use: the module static it is read from
// is cleared before the owner drops. A register access through `readl` /
// `writel` is valid from any CPU; a sequence that must not interleave is
// serialised by the lock its caller holds.
unsafe impl Send for RawPtrBank {}
unsafe impl Sync for RawPtrBank {}

impl MmioBank for RawPtrBank {
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        if !self.in_range(offset, /*is_write=*/ false) {
            return 0;
        }
        // SAFETY: base is a valid ioremap'd MMIO address for the driver
        // lifetime; `in_range` has just proven offset..offset+4 is inside the
        // mapped window. `bindings::readl` is the `Mmio` u32 read (io.rs:752).
        unsafe { kernel::bindings::readl(self.base.add(offset).cast::<c_void>()) }
    }
    #[inline]
    fn write32(&self, offset: usize, val: u32) {
        if !self.in_range(offset, /*is_write=*/ true) {
            return;
        }
        // SAFETY: same as read32; `bindings::writel` is the `Mmio` u32 write
        // (io.rs:752).
        unsafe { kernel::bindings::writel(val, self.base.add(offset).cast::<c_void>()) }
    }
    /// `writel_relaxed`, as `KernelBank::write32_relaxed` (`RelaxedMmio`,
    /// io.rs:849); without this override the trait default would issue `writel`.
    #[inline]
    fn write32_relaxed(&self, offset: usize, val: u32) {
        if !self.in_range(offset, /*is_write=*/ true) {
            return;
        }
        // SAFETY: same as write32.
        unsafe { kernel::bindings::writel_relaxed(val, self.base.add(offset).cast::<c_void>()) }
    }
}
