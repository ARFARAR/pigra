// SPDX-License-Identifier: GPL-2.0-only
//! BCM2712 IOMMU registers — bank `reg_base` for the main MMU, and a separate
//! single-register bank for the shared MMU cache. Mirrors `bcm2712-iommu.c`
//! `MMMU_*` defines (rpi-7.4.y: `bcm2712-iommu.c:49-107`) and
//! `bcm2712-iommu-cache.c` `MMUC_CONTROL_*` defines (`bcm2712-iommu-cache.c:30-32`).
//!
//! The page-table constants below (`pte`, `IOMMU_PAGEWORDS_SHIFT`, …) belong to `pigra_iommu::pt`,
//! which mirrors the page-table code the C driver had up to Linux 7.2. On 7.4 the table is
//! generic_pt's `bcm2712` format, called from `kernel/iommu`.

/// Main IOMMU register offsets, relative to the IOMMU bank base.
pub mod mmmu {
    pub const CTRL: usize = 0x00;
    pub const PT_PA_BASE: usize = 0x04;
    pub const HIT: usize = 0x08;
    pub const MISS: usize = 0x0C;
    pub const STALL: usize = 0x10;
    pub const ADDR_CAP: usize = 0x14;
    pub const SHOOT_DOWN: usize = 0x18;
    pub const BYPASS_START: usize = 0x1C;
    pub const BYPASS_END: usize = 0x20;
    pub const MISC: usize = 0x24;
    pub const ILLEGAL_ADR: usize = 0x30;
    pub const VIO_ADDR: usize = 0x34;
    pub const DEBUG_INFO: usize = 0x38;
}

/// `MMMU_CTRL` register field bits.
pub mod ctrl {
    pub const CAP_EXCEEDED: u32 = 1 << 27;
    pub const CAP_EXCEEDED_ABORT_EN: u32 = 1 << 26;
    pub const CAP_EXCEEDED_INT_EN: u32 = 1 << 25;
    pub const CAP_EXCEEDED_EXCEPTION_EN: u32 = 1 << 24;
    pub const PT_INVALID: u32 = 1 << 20;
    pub const PT_INVALID_ABORT_EN: u32 = 1 << 19;
    pub const PT_INVALID_INT_EN: u32 = 1 << 18;
    pub const PT_INVALID_EXCEPTION_EN: u32 = 1 << 17;
    pub const PT_INVALID_EN: u32 = 1 << 16;
    pub const WRITE_VIOLATION: u32 = 1 << 12;
    pub const WRITE_VIOLATION_ABORT_EN: u32 = 1 << 11;
    pub const WRITE_VIOLATION_INT_EN: u32 = 1 << 10;
    pub const WRITE_VIOLATION_EXCEPTION_EN: u32 = 1 << 9;
    pub const BYPASS: u32 = 1 << 8;
    pub const TLB_CLEARING: u32 = 1 << 7;
    pub const STATS_CLEAR: u32 = 1 << 3;
    pub const TLB_CLEAR: u32 = 1 << 2;
    pub const STATS_ENABLE: u32 = 1 << 1;
    pub const ENABLE: u32 = 1;

    /// `MMMU_CTRL_OPERATING_FLAGS` (bcm2712-iommu.c:70-76): the word
    /// `bcm2712_iommu_clear_and_enable` writes together with `TLB_CLEAR`
    /// (:224-225). It is `0x04090803`, the value a running IOMMU reads back.
    pub const OPERATING_FLAGS: u32 = CAP_EXCEEDED_ABORT_EN
        | PT_INVALID_ABORT_EN
        | PT_INVALID_EN
        | WRITE_VIOLATION_ABORT_EN
        | STATS_ENABLE
        | ENABLE;

    /// The probe-time word of `bcm2712_iommu_init` (:180-184): MMU disabled,
    /// sticky fault flags and the statistics cleared.
    pub const DISABLE_CLEAR_STICKY: u32 = CAP_EXCEEDED | PT_INVALID | WRITE_VIOLATION | STATS_CLEAR;
}

/// `MMMU_ADDR_CAP` register fields. Address cap is in 256 MB units.
pub mod addr_cap {
    pub const ENABLE: u32 = 1 << 31;
    /// Shift applied when converting bytes to register units. Mirrors
    /// `ADDR_CAP_SHIFT = ilog2(SZ_256M)` (bcm2712-iommu.c:82).
    pub const SHIFT: u32 = 28;
}

/// `MMMU_SHOOT_DOWN` register fields.
pub mod shoot_down {
    pub const SHOOTING: u32 = 1 << 31;
    pub const SHOOT: u32 = 1 << 30;
}

/// `MMMU_BYPASS_START` register fields.
pub mod bypass_start {
    pub const ENABLE: u32 = 1 << 31;
    pub const INVERT: u32 = 1 << 30;
}

/// `MMMU_BYPASS_END` register fields.
pub mod bypass_end {
    pub const ENABLE: u32 = 1 << 31;
}

/// `MMMU_MISC` register fields.
pub mod misc {
    pub const SINGLE_TABLE: u32 = 1 << 31;
}

/// `MMMU_ILLEGAL_ADR` register fields.
pub mod illegal_adr {
    pub const ENABLE: u32 = 1 << 31;
}

/// `MMMU_DEBUG_INFO` register fields.
pub mod debug_info {
    pub const VERSION_MASK: u32 = 0x0000_000f;
    pub const VA_WIDTH_MASK: u32 = 0x0000_00f0;
    pub const VA_WIDTH_SHIFT: u32 = 4;
    pub const PA_WIDTH_MASK: u32 = 0x0000_0f00;
    pub const PA_WIDTH_SHIFT: u32 = 8;
    pub const BIGPAGE_WIDTH_MASK: u32 = 0x000f_f000;
    pub const BIGPAGE_WIDTH_SHIFT: u32 = 12;
    pub const SUPERPAGE_WIDTH_MASK: u32 = 0x0ff0_0000;
    pub const SUPERPAGE_WIDTH_SHIFT: u32 = 20;
    pub const BYPASS_4M: u32 = 1 << 28;
    pub const BYPASS: u32 = 1 << 29;

    /// Driver minimum supported `VERSION` field value. Mirrors `WARN_ON(VERSION < 4)`.
    pub const MIN_VERSION: u32 = 4;
    /// Driver minimum supported `VA_WIDTH` / `PA_WIDTH` field value.
    /// Mirrors `WARN_ON(VA_WIDTH < 6 || PA_WIDTH < 6)`.
    pub const MIN_ADDR_WIDTH_FIELD: u32 = 6;
    /// Both width fields encode (bits - 30), so width >= 6 means >= 36-bit addressing.
    pub const ADDR_WIDTH_BIAS: u32 = 30;
}

/// PTE encoding. Bits 31:30 carry page size, bit 29 = WRITEABLE, bit 28 = VALID,
/// bits 27:0 = page-frame number. Mirrors `MMMU_PTE_*` defines.
pub mod pte {
    pub const PAGESIZE_MASK: u32 = 0xC000_0000;
    pub const PAGESIZE_SHIFT: u32 = 30;
    pub const WRITEABLE: u32 = 1 << 29;
    pub const VALID: u32 = 1 << 28;
    pub const PFN_MASK: u32 = 0x0fff_ffff;

    /// Encoded page-size values written into the `PAGESIZE` field.
    pub const SIZE_4K: u32 = 0;
    pub const SIZE_64K: u32 = 1; // bigpage (variable, queried from DEBUG_INFO)
    pub const SIZE_1M: u32 = 2; // superpage (variable)
    pub const SIZE_4M: u32 = 3; // hugepage (fixed: range covered by one L2 page)
}

/// Page-size and table-shape constants. `IOMMU_PAGE_SHIFT` is bcm2712-iommu.c:42; the others are
/// defines of the 7.2 driver (bcm2712-iommu.c:88-115 there) unless a line says otherwise.
pub const IOMMU_PAGE_SHIFT: u32 = 12;
/// `IOMMU_HUGEPAGE_SHIFT = IOMMU_PAGE_SHIFT + (IOMMU_PAGE_SHIFT - 2) = 22`.
/// Range covered by one L2 table page (4 MB). In 7.4 also `ilog2(SZ_4M)`, the
/// `BYPASS_END` shift when `DEBUG_INFO.BYPASS_4M` is set (bcm2712-iommu.c:280).
pub const IOMMU_HUGEPAGE_SHIFT: u32 = IOMMU_PAGE_SHIFT + (IOMMU_PAGE_SHIFT - 2);

/// log2 of the size of one PTE (a 4-byte word). The `- 2` in
/// `IOMMU_PAGEWORDS_SHIFT` / `LX_PAGEWORDS_SHIFT` (bcm2712-iommu.c:109, :111).
pub const PTE_WORD_SHIFT: u32 = 2;

/// Number of 4-byte words in one IOMMU (4 KiB) page: 1024 = 1 << 10. The C driver names the shift
/// `IOMMU_PAGEWORDS_SHIFT = IOMMU_PAGE_SHIFT - 2` (bcm2712-iommu.c:111). This is not the shift that
/// indexes an L2 table: tables are whole Linux pages, indexed by
/// `LX_PAGEWORDS_SHIFT = PAGE_SHIFT - 2` (bcm2712-iommu.c:109). That shift depends on the page size
/// of the running kernel (12 with 16 KiB pages, 10 with 4 KiB) and is
/// `pigra_iommu::pt::PtConfig::lx_pagewords_shift`.
pub const IOMMU_PAGEWORDS_SHIFT: u32 = IOMMU_PAGE_SHIFT - PTE_WORD_SHIFT;

/// `L1_AP_BASE_SHIFT = IOMMU_PAGE_SHIFT + 2 * IOMMU_PAGEWORDS_SHIFT = 32`
/// (7.2 bcm2712-iommu.c:113): IOVA span of one whole top-level table page. On
/// 7.4 `MMMU_PT_PA_BASE` is offset by `aperture_base >> 32`
/// (bcm2712-iommu.c:268-269): the hardware adds `IOVA >> 32` to it (:258-260).
/// Built on the IOMMU page, not the Linux page, so it is independent of
/// `PAGE_SHIFT`.
pub const L1_AP_BASE_SHIFT: u32 = IOMMU_PAGE_SHIFT + 2 * IOMMU_PAGEWORDS_SHIFT;

/// `SZ_4G` of the aperture block of `bcm2712_iommu_probe`: the default
/// `aperture_size` (bcm2712-iommu.c:635) and the upper clamp of a DT
/// `aperture-size` (:640-641). The default `aperture-base` is 0 (the
/// kzalloc'd field, left alone when the property is absent, :636). Also the
/// generic_pt `bcm2712` format's VA limit (`generic_pt/fmt/bcm2712.h:38`).
pub const DEFAULT_APERTURE_SIZE: u64 = 1 << L1_AP_BASE_SHIFT;

/// `SZ_4G`: a DT `aperture-base` is masked to a multiple of it (:624).
pub const APERTURE_BASE_ALIGN: u64 = 1 << L1_AP_BASE_SHIFT;

/// `SZ_256M`: a DT `aperture-size` is masked to a multiple of it and clamped
/// to at least one (:627-628); it is also the `ADDR_CAP` unit (:81).
pub const APERTURE_SIZE_GRANULE: u64 = 1 << addr_cap::SHIFT;

/// `timeout_us` of every busy-wait in the C drivers,
/// `readl_poll_timeout_atomic(…, 0, 50)`: bcm2712-iommu.c:226-228
/// (`TLB_CLEARING`), :339-341 (`SHOOTING`) and bcm2712-iommu-cache.c:43-45
/// (`FLUSHING`).
pub const HW_POLL_TIMEOUT_US: u32 = 50;

/// `NSEC_PER_USEC` (include/vdso/time64.h:8).
pub const NSEC_PER_USEC: u32 = 1000;

/// Reads that poll makes before it returns `-ETIMEDOUT`, passed as the
/// mirror's `max_iters`. With `delay_us = 0` the atomic poll reads no clock:
/// it starts with `timeout_us * NSEC_PER_USEC` "nanoseconds" left and counts
/// one down per read (include/linux/iopoll.h:88-89, :117-118); the read made
/// once the count is negative is the last (:99-110). So the bound is an exact
/// read count, `timeout_us * NSEC_PER_USEC + 2` = 50 002, not a time: the
/// mirror's bounded loop reproduces it read for read.
pub const HW_POLL_ITERS: u32 = HW_POLL_TIMEOUT_US * NSEC_PER_USEC + 2;

/// MMU-cache (MMUC) control register fields. The cache exposes one register;
/// `bcm2712-iommu-cache.c` only ever touches `*reg_base` at offset 0.
pub mod mmuc {
    /// Single register at offset 0, `MMUC_CONTROL`.
    pub const CONTROL: usize = 0;

    /// `MMUC_CONTROL` field bits.
    pub mod control {
        pub const ENABLE: u32 = 1;
        pub const FLUSH: u32 = 1 << 1;
        pub const FLUSHING: u32 = 1 << 2;
    }
}
