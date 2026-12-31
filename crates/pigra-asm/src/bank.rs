// SPDX-License-Identifier: GPL-2.0-only
//! `MmioBank` trait hierarchy — banked MMIO region abstraction split along
//! the probe-phase typestate axis. Lives in its own file so kernel modules
//! can `#[path]`-include just these traits without dragging in the AArch64
//! inline-asm helpers from `lib.rs`.
//!
//! # Read-only vs read-write split
//!
//! The driver probes write only the registers upstream's probe/bind writes
//! (`disable_at_boot`, the HVS bind-time init, v3d's `power_resume_tail`).
//! The split lets a mirror function that only reads say so in its type:
//!
//! * [`MmioBankRead`] — `read32` only. Mirror functions that only read
//!   should declare `&impl MmioBankRead`; the trait does not expose
//!   `write32`, so an accidental write is a compile error.
//! * [`MmioBank`] (and its companion alias [`MmioBankWrite`]) — full
//!   read+write. Production paths (mode_set, runtime, irq ack/clear,
//!   submit-time programming) take `&impl MmioBank`.
//!
//! Implementors only need to `impl MmioBank for Foo { ... }`; a blanket
//! impl provides `MmioBankRead`. This keeps existing call sites compiling
//! unchanged.

/// Read-only view of a banked MMIO region. Bound used by mirror functions
/// that only read, probe-time surveys among them.
///
/// The blanket impl `impl<T: MmioBank> MmioBankRead for T` means every
/// existing full-capability bank automatically satisfies this trait — code
/// only needs to import `MmioBankRead` where it wants the *tighter* bound.
pub trait MmioBankRead {
    fn read32(&self, offset: usize) -> u32;
}

/// Banked MMIO region (e.g. HUB / CORE0 / SMS). Offsets are bank-relative.
///
/// Implementors guarantee that every `read32`/`write32` ultimately becomes a
/// `volatile` 32-bit access. The kernel banks (`kernel/*/mmio_adapter.rs`:
/// `KernelBank` over the kernel crate's `Io`, `RawPtrBank`, `PctrBank`,
/// `ShimMmioBank`) map them to `readl` / `writel`. `crate::RealMmioBank` is a host bank over
/// `mmio_read32` / `mmio_write32` with no barriers and no callers. Mocks live
/// in test crates.
pub trait MmioBank {
    fn read32(&self, offset: usize) -> u32;
    fn write32(&self, offset: usize, val: u32);
    /// Relaxed (no-barrier) variant. Default delegates to `write32` — on the
    /// kernel banks `writel`, whose barrier is arm64's `dmb oshst` before the
    /// store (`__io_bw` = `dma_wmb`, `asm/io.h:116`, `asm/barrier.h:69`;
    /// `asm-generic/io.h:292-293`), not a full barrier — safe everywhere;
    /// impls that map to real MMIO can override
    /// with `writel_relaxed` for write-bursts where ordering between
    /// consecutive registers is unimportant and one final barrier (via
    /// `write32`) on a trigger register kicks the HW. Upstream pattern:
    /// `hevc_d_hw.h::apb_write` (writel_relaxed) + `apb_write_final` (writel).
    #[inline]
    fn write32_relaxed(&self, offset: usize, val: u32) {
        self.write32(offset, val);
    }
}

/// Blanket impl: every full bank is also a read-only bank. Lets probe-time
/// helpers take `&impl MmioBankRead` while production callers keep passing
/// any `MmioBank` implementor (`KernelBank`, the other kernel banks, all three
/// `pigra-test-bank` mocks) without an extra impl block.
impl<T: MmioBank + ?Sized> MmioBankRead for T {
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        <T as MmioBank>::read32(self, offset)
    }
}

/// Backward-compat alias for symmetry with [`MmioBankRead`]. Identical to
/// [`MmioBank`] — kept so new code can write `&impl MmioBankWrite` at write
/// sites to mirror the explicit `&impl MmioBankRead` at probe sites.
pub use MmioBank as MmioBankWrite;

/// Bounds predicate for raw-pointer MMIO banks: does a 32-bit access at
/// `offset` land entirely inside a `size`-byte mapping, on a dword boundary?
///
/// Lives here rather than in the kernel wrapper so the rule can be unit-tested
/// on the host — `kernel/drm/mmio_adapter.rs::RawPtrBank` is the only
/// production user and is not cargo-buildable. `checked_add` makes a
/// `usize`-overflowing offset (a corrupted register offset, not a real one)
/// fail closed instead of wrapping into range.
///
/// Same rule as the kernel's own `Io` check (`offset_valid::<u32>` in
/// `rust/kernel/io.rs`: `offset + size_of::<u32>() <= size`, dword-aligned).
/// The alignment half matters because `RawPtrBank` takes offsets computed at
/// run time (dlist-RAM words, per-channel strides, packet-RAM slots). A
/// misaligned `readl`/`writel` on arm64 device memory is an alignment fault
/// (an oops), never a torn access; refusing it lands in the same `MMIO_OOB`
/// counters and `pr_err_once` as an out-of-range offset, the `Io::try_*`
/// `EINVAL` of a bank whose accessors cannot return `Result`.
#[inline]
#[must_use]
pub const fn offset_in_bank32(offset: usize, size: usize) -> bool {
    const DWORD: usize = core::mem::size_of::<u32>();
    match offset.checked_add(DWORD) {
        Some(end) => end <= size && offset.is_multiple_of(DWORD),
        None => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Host stand-in for `kernel/drm/mmio_adapter.rs::RawPtrBank`: identical
    /// bounds discipline (read → `0`, write → skipped, both counted) over a
    /// plain byte array instead of ioremap'd device memory.
    struct BoundedBank {
        cells: core::cell::RefCell<[u32; 4]>,
        size: usize,
        oob_reads: core::cell::Cell<u32>,
        oob_writes: core::cell::Cell<u32>,
    }

    impl BoundedBank {
        fn new(size: usize) -> Self {
            Self {
                cells: core::cell::RefCell::new([0; 4]),
                size,
                oob_reads: core::cell::Cell::new(0),
                oob_writes: core::cell::Cell::new(0),
            }
        }
    }

    impl MmioBank for BoundedBank {
        fn read32(&self, offset: usize) -> u32 {
            if !offset_in_bank32(offset, self.size) {
                self.oob_reads.set(self.oob_reads.get() + 1);
                return 0;
            }
            self.cells.borrow()[offset / 4]
        }
        fn write32(&self, offset: usize, val: u32) {
            if !offset_in_bank32(offset, self.size) {
                self.oob_writes.set(self.oob_writes.get() + 1);
                return;
            }
            self.cells.borrow_mut()[offset / 4] = val;
        }
    }

    #[test]
    fn last_in_range_dword_is_accepted() {
        // size = 16 → offsets 0, 4, 8, 12 are the four legal dwords.
        assert!(offset_in_bank32(0, 16));
        assert!(offset_in_bank32(12, 16));
    }

    #[test]
    fn first_out_of_range_dword_is_rejected() {
        assert!(!offset_in_bank32(16, 16));
        // Straddling the end (13..17) must fail too, not just the aligned case.
        assert!(!offset_in_bank32(13, 16));
    }

    #[test]
    fn misaligned_in_range_offset_is_rejected() {
        // Offsets 1..=3 past a dword boundary are inside the 16-byte window
        // yet must fail, as in `io.rs` `offset_valid::<u32>`.
        for off in [1, 2, 3, 5, 10, 11] {
            assert!(!offset_in_bank32(off, 16), "offset {off}");
        }
        assert!(offset_in_bank32(4, 16));
        assert!(offset_in_bank32(8, 16));
    }

    #[test]
    fn misaligned_access_is_refused_and_counted() {
        let bank = BoundedBank::new(16);
        MmioBank::write32(&bank, 0, 0x1111_1111);
        MmioBank::write32(&bank, 2, 0xbad0_bad0); // straddles dwords 0 and 1
        assert_eq!(bank.oob_writes.get(), 1);
        assert_eq!(MmioBank::read32(&bank, 0), 0x1111_1111);
        assert_eq!(MmioBank::read32(&bank, 4), 0);
        assert_eq!(MmioBank::read32(&bank, 6), 0);
        assert_eq!(bank.oob_reads.get(), 1);
    }

    #[test]
    fn zero_size_bank_rejects_everything() {
        // A bank whose size was never stashed must refuse every access rather
        // than dereference a wild offset.
        assert!(!offset_in_bank32(0, 0));
    }

    #[test]
    fn overflowing_offset_fails_closed() {
        assert!(!offset_in_bank32(usize::MAX, usize::MAX));
        assert!(!offset_in_bank32(usize::MAX - 1, usize::MAX));
    }

    #[test]
    fn oob_write_is_a_noop_and_is_counted() {
        let bank = BoundedBank::new(8);
        MmioBank::write32(&bank, 0, 0xdead_beef);
        MmioBank::write32(&bank, 8, 0xbad0_bad0); // one dword past the end
        assert_eq!(MmioBank::read32(&bank, 0), 0xdead_beef);
        assert_eq!(bank.oob_writes.get(), 1);
        assert_eq!(bank.oob_reads.get(), 0);
        // The skipped write must not have touched the in-range neighbour.
        assert_eq!(MmioBank::read32(&bank, 4), 0);
    }

    #[test]
    fn oob_read_returns_zero_and_is_counted() {
        let bank = BoundedBank::new(8);
        assert_eq!(MmioBank::read32(&bank, 8), 0);
        assert_eq!(bank.oob_reads.get(), 1);
    }
}
