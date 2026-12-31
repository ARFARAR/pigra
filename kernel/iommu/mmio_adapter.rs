// SPDX-License-Identifier: GPL-2.0
//! `MmioBank` over an MMIO window that the C shim ioremapped
//! (`devm_platform_get_and_ioremap_resource`, `iommu_shim.c`), handed to Rust
//! as a raw `void __iomem *` + the resource size.
//!
//! Same role as `kernel/drm/mmio_adapter.rs::RawPtrBank` (runtime base,
//! runtime-checked offsets), but the accesses go through
//! `kernel::io::Mmio` over an untyped `Region` (7.4 `rust/kernel/io.rs:123`,
//! `MmioRaw::new_region` io.rs:223, `Mmio::from_raw` io.rs:1254), whose 32-bit
//! accessors are `readl` / `writel` (io.rs:1328), the accessors upstream
//! uses (`bcm2712_iommu_readl` / `_writel`, bcm2712-iommu.c:140-150; `writel`
//! and `readl_poll_timeout_atomic` in bcm2712-iommu-cache.c:40-45). On arm64
//! `writel` carries the `__iowmb()` that orders the preceding page-table
//! stores (made visible by generic_pt's `dma_sync_single_for_device`) before
//! the TLB-invalidate kick; a plain volatile store would not.
//!
//! `MmioBank::read32`/`write32` cannot return `Err`, so an out-of-window
//! offset is refused (read returns 0, write is dropped) and reported once,
//! as `RawPtrBank` does. This is not fail-closed: the busy-bit polls
//! (`TLB_CLEARING`, `SHOOTING`, `FLUSHING`) read 0 as "done", so a refused
//! poll reports success. It cannot happen: every offset the mirror uses is a `pigra_regs::iommu` constant below
//! the DT `reg` size (0x80).
use core::ffi::c_void;

use kernel::io::{Io, Mmio, MmioRaw, Region};
use kernel::pr_err_once;
use kernel::prelude::*;

use crate::pigra_asm::MmioBank;

pub(crate) struct ShimMmioBank {
    raw: MmioRaw<Region>,
}

impl ShimMmioBank {
    /// # Safety
    ///
    /// `base` must be the start of a live ioremap of at least `size` bytes
    /// that outlives the returned bank (the shim's devm mapping, released
    /// only after the platform device unbinds).
    pub(crate) unsafe fn new(base: *mut c_void, size: usize) -> Result<Self> {
        if base.is_null() {
            return Err(EINVAL);
        }
        // `new_region` refuses a base or size that is not 4-byte aligned
        // (io.rs:146); the IOMMU and IOMMUC windows are 0x80 bytes, 0x100-aligned.
        Ok(Self {
            raw: MmioRaw::new_region(base as usize, size)?,
        })
    }

    #[inline]
    fn io(&self) -> Mmio<'_, Region> {
        // SAFETY: `new`'s contract: `raw` describes a live, aligned ioremap
        // of `size()` bytes for this bank's lifetime.
        unsafe { Mmio::from_raw(self.raw) }
    }
}

impl MmioBank for ShimMmioBank {
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        match self.io().try_read32(offset) {
            Ok(v) => v,
            Err(_) => {
                pr_err_once!(
                    "pigra_iommu: MMIO read at offset {:#x} outside the {:#x}-byte window — refused\n",
                    offset,
                    self.raw.size()
                );
                0
            }
        }
    }

    #[inline]
    fn write32(&self, offset: usize, val: u32) {
        if self.io().try_write32(val, offset).is_err() {
            pr_err_once!(
                "pigra_iommu: MMIO write at offset {:#x} outside the {:#x}-byte window — refused\n",
                offset,
                self.raw.size()
            );
        }
    }
}
