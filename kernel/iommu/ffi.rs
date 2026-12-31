// SPDX-License-Identifier: GPL-2.0
//! `extern "C"` thunks called by `iommu_shim.c`. Each one is a thin wrapper
//! over the pigra-iommu mirror: the shim owns locking, allocation and the
//! generic_pt page table; every register access of the IOMMU and of the shared
//! cache happens here.
//!
//! Context: `attach_program`, `tlb_clear`, `sync_tlb`, `disable` and
//! `cache_flush` run under a `spin_lock_irqsave` in the shim: they neither
//! allocate nor sleep (the mirror is `no_std`, allocation-free, and polls with
//! upstream's bounded `readl_poll_timeout_atomic` read count, `HW_POLL_ITERS`).
//!
//! Errors are negative errnos. The hot-path thunks do not print (the shim
//! logs rate-limited, with the device); the probe-time thunks print the
//! mirror's error variant once.
//!
//! Struct layouts are shared with `iommu_shim.h`; keep them in sync.
//!
//! The thunks are `pub(crate)`: `#[no_mangle]` already exports the symbol to
//! the C object linked into the same module, and a bare `pub` trips the
//! kernel's `-Wunreachable_pub`.

use core::ffi::{c_int, c_void};

use kernel::pr_err_once;
use kernel::prelude::*;

use crate::mirror::{
    DtAperture, IommuConfig, IommuError, SyncKind, attach_program, cache, config_from_dt,
    decode_info, disable, probe_init, read_debug_info, sync_tlb, tlb_clear,
};
use crate::mmio_adapter::ShimMmioBank;
use crate::pigra_regs::iommu::HW_POLL_ITERS;

/// `struct pigra_iommu_rs_cfg` — the aperture fields of upstream's
/// `struct bcm2712_iommu` (bcm2712-iommu.c:118-125) plus `va_base`
/// (`bcm2712_iommu_va_base`, :232-236). Written by `config_from_dt` at probe,
/// read-only afterwards.
#[repr(C)]
pub(crate) struct PigraIommuRsCfg {
    aperture_base: u64,
    aperture_size: u64,
    dma_iova_offset: u64,
    // Read by the shim only (`va_base` rebases DMA addresses, :392-393,
    // :409-411, :420-422, :434-435).
    #[allow(dead_code)]
    va_base: u64,
}

impl PigraIommuRsCfg {
    fn config(&self) -> IommuConfig {
        IommuConfig {
            aperture_base: self.aperture_base,
            aperture_size: self.aperture_size,
            dma_iova_offset: self.dma_iova_offset,
        }
    }
}

/// `struct pigra_iommu_rs_dt` — `of_property_read_u64` results (:623-630).
#[repr(C)]
pub(crate) struct PigraIommuRsDt {
    has_aperture_base: bool,
    has_aperture_size: bool,
    has_dma_iova_offset: bool,
    aperture_base: u64,
    aperture_size: u64,
    dma_iova_offset: u64,
}

/// `struct pigra_iommu_rs_info` — decoded `MMMU_DEBUG_INFO` (:160-178).
#[repr(C)]
pub(crate) struct PigraIommuRsInfo {
    debug_info: u32,
    pa_width: u32,
    bigpage_lg2: u8,
    superpage_lg2: u8,
    bypass_4m: bool,
}

/// `pigra_iommu_rs_sync_tlb` success codes (the shim counts them).
const SYNC_BULK: c_int = 1;
const SYNC_LINES: c_int = 2;

fn iommu_errno(e: IommuError) -> c_int {
    match e {
        IommuError::UnsupportedVersion { .. }
        | IommuError::AddressWidthTooSmall { .. }
        | IommuError::BypassNotSupported
        | IommuError::UnsupportedPageWidth { .. } => ENODEV.to_errno(),
        // `readl_poll_timeout_atomic`'s errno (iopoll.h:108).
        IommuError::TlbClearTimeout | IommuError::ShootDownTimeout => ETIMEDOUT.to_errno(),
    }
}

/// Bank over a shim-owned ioremap, or the errno for a window that
/// `kernel::io`'s `Region` refuses (NULL, unaligned, not a multiple of 4),
/// logged once: a path upstream's `readl`/`writel` does not have (deviation DEV-105).
///
/// # Safety
///
/// Non-NULL `base` must be a live ioremap of `size` bytes for the duration of
/// the call (the shim's devm mapping).
unsafe fn shim_bank(base: *mut c_void, size: usize) -> core::result::Result<ShimMmioBank, c_int> {
    // SAFETY: forwarded from the caller.
    unsafe { ShimMmioBank::new(base, size) }.map_err(|e| {
        pr_err_once!(
            "pigra_iommu: MMIO window of {:#x} bytes refused: {:?}\n",
            size,
            e
        );
        e.to_errno()
    })
}

/// Aperture arithmetic of `bcm2712_iommu_probe` (bcm2712-iommu.c:625-643).
///
/// # Safety
///
/// `dt` readable, `out` writeable, both valid `repr(C)` layouts from
/// `iommu_shim.h`.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_config_from_dt(
    dt: *const PigraIommuRsDt,
    out: *mut PigraIommuRsCfg,
) {
    // SAFETY: caller contract.
    let dt = unsafe { &*dt };
    let prop = |has: bool, v: u64| has.then_some(v);
    let cfg = config_from_dt(DtAperture {
        aperture_base: prop(dt.has_aperture_base, dt.aperture_base),
        aperture_size: prop(dt.has_aperture_size, dt.aperture_size),
        dma_iova_offset: prop(dt.has_dma_iova_offset, dt.dma_iova_offset),
    });
    // SAFETY: caller contract.
    unsafe {
        out.write(PigraIommuRsCfg {
            aperture_base: cfg.aperture_base,
            aperture_size: cfg.aperture_size,
            dma_iova_offset: cfg.dma_iova_offset,
            va_base: cfg.va_base(),
        })
    };
}

/// The `MMMU_DEBUG_INFO` read and decode of `bcm2712_iommu_init`
/// (bcm2712-iommu.c:175-193). Read-only on the hardware. `out->debug_info` is
/// written in every case, so the shim prints upstream's line (:178) before a
/// refusal (deviation DEV-69).
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes; `out` writeable.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_read_info(
    reg: *mut c_void,
    reg_size: usize,
    out: *mut PigraIommuRsInfo,
) -> c_int {
    // SAFETY: caller contract.
    let bank = match unsafe { shim_bank(reg, reg_size) } {
        Ok(b) => b,
        Err(e) => return e,
    };
    let dbg = read_debug_info(&bank);
    let res = decode_info(dbg);
    let (pa_width, bigpage_lg2, superpage_lg2, bypass_4m) = match res {
        Ok(i) => (i.pa_width, i.bigpage_lg2, i.superpage_lg2, i.bypass_4m),
        Err(_) => (0, 0, 0, false),
    };
    // SAFETY: caller contract.
    unsafe {
        out.write(PigraIommuRsInfo {
            debug_info: dbg,
            pa_width,
            bigpage_lg2,
            superpage_lg2,
            bypass_4m,
        })
    };
    match res {
        Ok(_) => 0,
        Err(e) => {
            pr_err!("pigra_iommu: unsupported MMMU_DEBUG_INFO {:#010x}: {:?}\n", dbg, e);
            iommu_errno(e)
        }
    }
}

/// The register writes of `bcm2712_iommu_init` (bcm2712-iommu.c:180-189):
/// MMU disabled, sticky flags cleared, 2-level mode.
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_probe_init(reg: *mut c_void, reg_size: usize) -> c_int {
    // SAFETY: caller contract.
    match unsafe { shim_bank(reg, reg_size) } {
        Ok(bank) => {
            probe_init(&bank);
            0
        }
        Err(e) => e,
    }
}

/// The register programming of `bcm2712_iommu_attach_dev`
/// (bcm2712-iommu.c:250-292): `ADDR_CAP`, `PT_PA_BASE`, `BYPASS_START/END`,
/// `ILLEGAL_ADR`. `pt_base` is `pt_iommu_bcm2712_hw_info().pt_base` (:266).
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes; `cfg` readable; caller holds
/// `hw_lock`.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_attach_program(
    reg: *mut c_void,
    reg_size: usize,
    cfg: *const PigraIommuRsCfg,
    bypass_4m: bool,
    pt_base: u64,
    default_page_pa: u64,
) -> c_int {
    // SAFETY: caller contract.
    let bank = match unsafe { shim_bank(reg, reg_size) } {
        Ok(b) => b,
        Err(e) => return e,
    };
    // SAFETY: caller contract.
    let cfg = unsafe { &*cfg }.config();
    attach_program(&bank, &cfg, bypass_4m, pt_base, default_page_pa);
    0
}

/// The register half of `bcm2712_iommu_clear_and_enable`
/// (bcm2712-iommu.c:224-228): `OPERATING_FLAGS | TLB_CLEAR`, poll
/// `TLB_CLEARING`. 0 or `-ETIMEDOUT`.
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes; caller holds `hw_lock` and has
/// flushed the shared cache (:223).
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_tlb_clear(reg: *mut c_void, reg_size: usize) -> c_int {
    // SAFETY: caller contract.
    let bank = match unsafe { shim_bank(reg, reg_size) } {
        Ok(b) => b,
        Err(e) => return e,
    };
    match tlb_clear(&bank, HW_POLL_ITERS) {
        Ok(()) => 0,
        Err(e) => iommu_errno(e),
    }
}

/// The invalidation of `bcm2712_iommu_sync_range` (bcm2712-iommu.c:363-369)
/// for a live domain and `size != 0`: `SYNC_BULK` (full TLB clear from 1 MiB),
/// `SYNC_LINES` (shoot-down), or `-ETIMEDOUT`. `iova` is a page-table VA.
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes; `cfg` readable; caller holds
/// `hw_lock` and has flushed the shared cache (:223, :367).
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_sync_tlb(
    reg: *mut c_void,
    reg_size: usize,
    cfg: *const PigraIommuRsCfg,
    iova: u64,
    size: u64,
) -> c_int {
    // SAFETY: caller contract.
    let bank = match unsafe { shim_bank(reg, reg_size) } {
        Ok(b) => b,
        Err(e) => return e,
    };
    // SAFETY: caller contract.
    let aperture_base = unsafe { &*cfg }.aperture_base;
    match sync_tlb(&bank, aperture_base, iova, size, HW_POLL_ITERS) {
        Ok(SyncKind::Bulk) => SYNC_BULK,
        Ok(SyncKind::Lines) => SYNC_LINES,
        Err(e) => iommu_errno(e),
    }
}

/// `MMMU_CTRL = 0` (bcm2712-iommu.c:205, :296, :458).
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes; caller holds `hw_lock`.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_disable(reg: *mut c_void, reg_size: usize) -> c_int {
    // SAFETY: caller contract.
    match unsafe { shim_bank(reg, reg_size) } {
        Ok(bank) => {
            disable(&bank);
            0
        }
        Err(e) => e,
    }
}

/// Register part of `bcm2712_iommu_cache_flush` (bcm2712-iommu-cache.c:40-45).
/// 0 or `-ETIMEDOUT`.
///
/// # Safety
///
/// `reg` a live ioremap of `reg_size` bytes; caller holds the cache `hw_lock`.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_iommu_rs_cache_flush(
    reg: *mut c_void,
    reg_size: usize,
) -> c_int {
    // SAFETY: caller contract.
    let bank = match unsafe { shim_bank(reg, reg_size) } {
        Ok(b) => b,
        Err(e) => return e,
    };
    match cache::flush(&bank, HW_POLL_ITERS) {
        Ok(()) => 0,
        Err(_) => ETIMEDOUT.to_errno(),
    }
}
