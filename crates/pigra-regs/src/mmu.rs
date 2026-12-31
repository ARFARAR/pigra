// SPDX-License-Identifier: GPL-2.0-only
//! MMU registers; all offsets relative to the HUB bank base.
//! Mirrors v3d_regs.h `V3D_MMU_*`.

pub const V3D_MMU_CTL: usize = 0x01200;
pub const V3D_MMU_PT_PA_BASE: usize = 0x01204;
pub const V3D_MMU_HIT: usize = 0x01208;
pub const V3D_MMU_MISSES: usize = 0x0120c;
pub const V3D_MMU_STALLS: usize = 0x01210;
pub const V3D_MMU_VIO_ID: usize = 0x0122c;
pub const V3D_MMU_VIO_ADDR: usize = 0x01234;
pub const V3D_MMU_DEBUG_INFO: usize = 0x01238;

/// Address-cap register: captures max accessed page number. From v3d_regs.h.
pub const V3D_MMU_ADDR_CAP: usize = 0x01214;
/// Shoot-down register: triggers per-page TLB invalidation. From v3d_regs.h.
pub const V3D_MMU_SHOOT_DOWN: usize = 0x01218;
/// Bypass-region start address (in MMU pages). From v3d_regs.h.
pub const V3D_MMU_BYPASS_START: usize = 0x0121c;
/// Bypass-region end address (in MMU pages). From v3d_regs.h.
pub const V3D_MMU_BYPASS_END: usize = 0x01220;

/// `V3D_MMU_DEBUG_INFO` field layout.
pub mod debug_info {
    pub const PA_WIDTH_SHIFT: u32 = 8;
    pub const PA_WIDTH_MASK: u32 = 0xf << PA_WIDTH_SHIFT;
    pub const VA_WIDTH_SHIFT: u32 = 4;
    pub const VA_WIDTH_MASK: u32 = 0xf << VA_WIDTH_SHIFT;
    pub const VERSION_SHIFT: u32 = 0;
    pub const VERSION_MASK: u32 = 0xf;

    /// Both `VA_WIDTH` / `PA_WIDTH` fields encode `(bits - 30)`, so the
    /// actual address width is `field + ADDR_WIDTH_BIAS`.
    pub const ADDR_WIDTH_BIAS: u32 = 30;

    /// Minimum accepted `VA_WIDTH` / `PA_WIDTH` field value.
    /// `read_mmu_violation` shifts the VIO_ADDR by `(va_width - 32)`, which requires
    /// `va_width = field + 30 >= 32`, i.e. `field >= 2`.
    pub const MIN_ADDR_WIDTH_FIELD: u32 = 2;
}

pub const V3D_MMUC_CONTROL: usize = 0x01000;
pub const V3D_MMU_ILLEGAL_ADDR: usize = 0x01230;

/// Page shift for V3D MMU addresses, from v3d_drv.h `V3D_MMU_PAGE_SHIFT`.
pub const V3D_MMU_PAGE_SHIFT: u32 = 12;

/// Bytes of the V3D page table: upstream's `u32 pt_size = 4096 * 1024`
/// (`v3d_gem.c:304`), allocated once at probe (`:339`).
pub const V3D_PT_BYTES: usize = 4096 * 1024;

/// PTEs in the V3D page table, one `u32` per 4 KiB V3D page: upstream's
/// `pt_size / sizeof(u32)` (`v3d_gem.c:337`), the end of the `drm_mm`
/// range every BO's IOVA comes from.
pub const V3D_PT_WORDS: usize = V3D_PT_BYTES / core::mem::size_of::<u32>();

/// The V3D virtual address space the single-level table maps: "the V3D's 4GB
/// address space" (`v3d_mmu.c:7-10`).
pub const V3D_VA_SPACE_BYTES: u64 = 1 << 32;

// One PTE per V3D MMU page covers exactly the 4 GiB address space.
const _: () = assert!(((V3D_PT_WORDS as u64) << V3D_MMU_PAGE_SHIFT) == V3D_VA_SPACE_BYTES);
// Page indices are `u32` (upstream `u32 page`, `v3d_mmu.c:108`; the IOVA
// allocator's `end_page`), so the PTE count must fit one.
const _: () = assert!(V3D_PT_WORDS <= u32::MAX as usize);

/// `V3D_MMU_CTL_*` bit definitions, from v3d_regs.h.
pub mod ctl {
    pub const CAP_EXCEEDED: u32 = 1 << 27;
    pub const CAP_EXCEEDED_ABORT: u32 = 1 << 26;
    pub const CAP_EXCEEDED_INT: u32 = 1 << 25;
    pub const CAP_EXCEEDED_EXCEPTION: u32 = 1 << 24;
    pub const PT_INVALID: u32 = 1 << 20;
    pub const PT_INVALID_ABORT: u32 = 1 << 19;
    pub const PT_INVALID_INT: u32 = 1 << 18;
    pub const PT_INVALID_EXCEPTION: u32 = 1 << 17;
    pub const PT_INVALID_ENABLE: u32 = 1 << 16;
    pub const WRITE_VIOLATION: u32 = 1 << 12;
    pub const WRITE_VIOLATION_ABORT: u32 = 1 << 11;
    pub const WRITE_VIOLATION_INT: u32 = 1 << 10;
    pub const WRITE_VIOLATION_EXCEPTION: u32 = 1 << 9;
    pub const TLB_CLEARING: u32 = 1 << 7;
    pub const TLB_STATS_CLEAR: u32 = 1 << 3;
    pub const TLB_CLEAR: u32 = 1 << 2;
    pub const TLB_STATS_ENABLE: u32 = 1 << 1;
    pub const ENABLE: u32 = 1;
}

/// `V3D_MMU_ILLEGAL_ADDR_*` bit definitions.
pub mod illegal_addr {
    /// Enable the illegal-address trap.
    pub const ENABLE: u32 = 1 << 31;
}

/// `V3D_MMU_ADDR_CAP_*` bit definitions, from v3d_regs.h.
pub mod addr_cap {
    /// Capture-enable bit; when set, captures the max accessed page number.
    pub const ENABLE: u32 = 1 << 31;
    /// Mask for the captured MPAGE number (bits 11:0). V3D_MASK(11, 0).
    pub const MPAGE_MASK: u32 = 0xfff;
}

/// `V3D_MMU_SHOOT_DOWN_*` bit definitions, from v3d_regs.h.
pub mod shoot_down {
    /// Hardware asserts this while a shoot-down is in progress.
    pub const SHOOTING: u32 = 1 << 29;
    /// Write 1 to trigger a shoot-down of the page given in PAGE bits.
    pub const SHOOT: u32 = 1 << 28;
    /// Page number to shoot down (bits 27:0). V3D_MASK(27, 0).
    pub const PAGE_MASK: u32 = 0x0fff_ffff;
}

/// `V3D_MMUC_CONTROL_*` bit definitions, from v3d_regs.h.
pub mod muc {
    use super::super::gens::V3D_GEN_71;

    pub const FLUSHING: u32 = 1 << 2;
    pub const FLUSH: u32 = 1 << 1;
    pub const ENABLE: u32 = 1;

    /// Mirror of `V3D_MMUC_CONTROL_CLEAR(ver)`: selects the clear bit by generation.
    pub const fn clear(ver: u32) -> u32 {
        if ver >= V3D_GEN_71 { 1 << 11 } else { 1 << 3 }
    }
}

/// PTE bit positions. Mirrors `v3d_mmu.c:29-32`.
pub mod pte {
    pub const SUPERPAGE: u32 = 1 << 31;
    pub const BIGPAGE: u32 = 1 << 30;
    pub const WRITEABLE: u32 = 1 << 29;
    pub const VALID: u32 = 1 << 28;
}

/// MMU page sizes in bytes. Mirrors the `SZ_4K` / `SZ_64K` / `SZ_1M` literals
/// used by `v3d_mmu_insert_ptes`. Naming matches Linux conventions.
pub mod page_size {
    pub const SZ_4K: usize = 0x0000_1000;
    pub const SZ_64K: usize = 0x0001_0000;
    pub const SZ_1M: usize = 0x0010_0000;
}

/// Maximum PFN representable in the lower 24 bits of a PTE. Mirrors the
/// `BUG_ON(pfn + V3D_PAGE_FACTOR >= BIT(24))` check in v3d_mmu_insert_ptes.
pub const V3D_PTE_PFN_MAX: u32 = 1 << 24;

/// `V3D_PAGE_FACTOR` from v3d_drv.h: number of MMU pages per host page
/// (`PAGE_SIZE >> V3D_MMU_PAGE_SHIFT`). The Pi 5 kernel is built with `CONFIG_ARM64_16K_PAGES`, so
/// host pages are 16 KiB while MMU pages are 4 KiB: `16384 >> 12 = 4`. A kernel with another page
/// size needs another value here.
pub const V3D_PAGE_FACTOR: u32 = 4;
