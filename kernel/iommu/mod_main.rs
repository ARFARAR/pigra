// SPDX-License-Identifier: GPL-2.0

//! pigra-iommu: out-of-tree kernel module replacing the built-in
//! `bcm2712-iommu` + `bcm2712-iommu-cache` drivers
//! (7.4 `drivers/iommu/bcm2712-iommu{,-cache}.c`) for the
//! Pi 5 IOMMUs serving HVS (`iommu4`, `1000005200.iommu`), HEVC/PiSP-BE
//! (`iommu2`, `1000005100.iommu`) and RP1 (`iommu5`, `1000005280.iommu`),
//! plus the shared TLB cache (`iommuc`, `1000005b00.iommuc`).
//!
//! Split:
//! - `iommu_shim.c` — the kernel glue 7.4 has no Rust bindings for: both
//!   `platform_driver`s, `struct iommu_ops` / `iommu_domain_ops`, the calls
//!   into the built-in generic_pt `bcm2712` page table (as upstream makes
//!   them), the `hw_lock` spinlocks, iommu sysfs / registration, debugfs stats.
//! - `ffi.rs` — `extern "C"` thunks the shim calls for every register access
//!   of the IOMMU and the shared cache; each is a thin wrapper over the mirror.
//! - `mirror` — `#[path]`-mount of `crates/pigra-iommu/src/lib.rs`.
//! - `pigra_asm` / `pigra_regs` — `#[path]`-mounts of the trait / constants.
//! - `mmio_adapter` — `MmioBank` over the shim's ioremapped window.
//!
//! The module registers two platform drivers, which is why registration
//! lives in the shim (`platform_register_drivers`) instead of
//! `module_platform_driver!` (one driver per module).

mod ffi;
mod mirror;
mod mmio_adapter;
mod pigra_asm;
mod pigra_regs;

use core::ffi::c_int;

use kernel::prelude::*;

module! {
    type: PigraIommuModule,
    name: "pigra_iommu",
    authors: ["pigra-rust"],
    description: "BCM2712 IOMMU and IOMMU cache driver, the bcm2712-iommu replacement (Rust, C)",
    license: "GPL v2",
}

unsafe extern "C" {
    /// `iommu_shim.c`: debugfs root + `platform_register_drivers(cache, iommu)`.
    fn pigra_iommu_shim_register() -> c_int;
    /// `iommu_shim.c`: `platform_unregister_drivers` (iommu, then cache) +
    /// debugfs teardown.
    fn pigra_iommu_shim_unregister();
}

struct PigraIommuModule;

impl kernel::Module for PigraIommuModule {
    fn init(_module: &'static ThisModule) -> Result<Self> {
        // SAFETY: module init runs once, before any shim state exists; the
        // shim function has no preconditions.
        let ret = unsafe { pigra_iommu_shim_register() };
        if ret < 0 {
            pr_err!("pigra_iommu: platform driver registration failed: {}\n", ret);
            return Err(Error::from_errno(ret));
        }
        Ok(PigraIommuModule)
    }
}

impl Drop for PigraIommuModule {
    fn drop(&mut self) {
        // SAFETY: `init` succeeded (this value exists), so both drivers are
        // registered; module exit runs once.
        unsafe { pigra_iommu_shim_unregister() };
    }
}

#[cfg(MODULE)]
#[doc(hidden)]
#[cfg_attr(not(target_os = "macos"), link_section = ".modinfo")]
#[used(compiler)]
pub static __PIGRA_IOMMU_VERSION: [u8; 14] = *b"version=0.2.0\0";
