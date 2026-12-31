// SPDX-License-Identifier: GPL-2.0-only
//! IOMMU error variants.

/// Errors from `decode_info`, `tlb_clear`, `shootdown_range` and `sync_tlb`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IommuError {
    /// `MMMU_DEBUG_INFO.VERSION` below the driver minimum (4). Mirrors the C
    /// `WARN_ON` (bcm2712-iommu.c:179), as an `Err` (deviation DEV-69).
    UnsupportedVersion { found: u32, min: u32 },
    /// `VA_WIDTH` or `PA_WIDTH` field below the minimum (6 = 36-bit addressing)
    /// (:180-181).
    AddressWidthTooSmall {
        va_field: u32,
        pa_field: u32,
        min: u32,
    },
    /// `MMMU_DEBUG_INFO.BYPASS` not advertised (:166).
    BypassNotSupported,
    /// `BIGPAGE_WIDTH` or `SUPERPAGE_WIDTH` so large that upstream's
    /// `IOMMU_PAGE_SIZE << width` (:172-178) no longer fits the 64-bit
    /// `size_t` (width >= 52), so its `ilog2` (:481-484) is not
    /// `IOMMU_PAGE_SHIFT + width`. Unreachable on BCM2712 (fields 4 and 8);
    /// deviation DEV-69.
    UnsupportedPageWidth {
        bigpage_field: u32,
        superpage_field: u32,
    },
    /// `TLB_CLEARING` did not deassert within `max_iters` reads (:220-222).
    TlbClearTimeout,
    /// `SHOOTING` did not deassert within `max_iters` reads (:326-330).
    ShootDownTimeout,
}

/// Errors from `cache::flush`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IommuCacheError {
    /// MMUC `FLUSHING` did not clear within `max_iters`.
    FlushTimeout,
}

/// Page-table walker errors of the host-only 7.2 page-table mirror (`pt`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PtError {
    /// Mapping range falls outside the configured aperture.
    OutsideAperture {
        iova: u64,
        end: u64,
        aperture_base: u64,
        aperture_end: u64,
    },
    /// A required L2 table is `None` — caller must populate it before calling map.
    MissingL2Table { lxp: usize },
    /// `lxp` index falls outside the supplied L2-table array.
    L2IndexOutOfRange { lxp: usize, len: usize },
    /// PFN in PTE does not fit the 28-bit field in `MMMU_PTE_PFN_MASK`.
    PfnOverflow { pfn: u32 },
    /// Linux `PAGE_SHIFT` below `IOMMU_PAGE_SHIFT`; upstream requires
    /// `PAGE_SIZE >= IOMMU_PAGE_SIZE` (bcm2712-iommu.c:90).
    PageShiftTooSmall { page_shift: u32 },
    /// An L2 table slice is not exactly one Linux page
    /// (`1 << LX_PAGEWORDS_SHIFT` words), so `p & LX_PAGEWORDS_MASK` would
    /// not index it correctly.
    L2TableSizeMismatch {
        lxp: usize,
        len: usize,
        expected: usize,
    },
}

/// The errno a [`PtError`] surfaces as. A consumer maps the kind to its own
/// errno constant, so the variant to errno table exists once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PtErrno {
    /// `-ENOMEM`: upstream's failed `bcm2712_iommu_get_page` (:311-315).
    NoMem,
    /// `-EINVAL`: a request or table the walk refuses.
    Inval,
}

impl PtError {
    /// The one `PtError` → errno table.
    pub const fn errno(self) -> PtErrno {
        match self {
            PtError::MissingL2Table { .. } | PtError::L2IndexOutOfRange { .. } => PtErrno::NoMem,
            PtError::OutsideAperture { .. }
            | PtError::PfnOverflow { .. }
            | PtError::PageShiftTooSmall { .. }
            | PtError::L2TableSizeMismatch { .. } => PtErrno::Inval,
        }
    }
}
