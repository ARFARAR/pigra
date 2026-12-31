// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrappers that defeat LLVM's
//! aggressive inlining so per-function assembly can be extracted and
//! diffed against the output of the C reference (`pigra-cref`).
//!
//! Not part of the production API — gated behind `cfg(feature = "asm-canary")`
//! to keep the symbols out of release builds that don't need them. Enable
//! with `cargo rustc --release --features asm-canary -- --emit=asm`.
//!
//! Wrappers mirror the C ABI of `pigra_cref_iommu_pt_map` / `_unmap` /
//! `_iova_to_phys` exactly so disassembly is directly comparable. The
//! `no_std` constraint rules out `Vec`-based slice construction: the map and
//! unmap wrappers call the production walk (a raw-pointer closure for map, a
//! per-L2-table slice for unmap), and `iova_to_phys` does its lookup via raw
//! pointer arithmetic.

#![cfg(feature = "asm-canary")]

use super::error::{PtErrno, PtError};
use super::pt::{MapRequest, MapResult, PtConfig, map_with, unmap_begin, unmap_l2};
use crate::pigra_regs::iommu::{IOMMU_PAGE_SHIFT, pte};

// Errno literals mirror `CREF_EINVAL` / `CREF_ENOMEM` / `CREF_ENOENT` from
// `crates/pigra-cref/cref/iommu_pt.c`.
const ERRNO_EINVAL: i32 = -22; // CREF_EINVAL — PtErrno::Inval
const ERRNO_ENOMEM: i32 = -12; // CREF_ENOMEM — PtErrno::NoMem
const ERRNO_ENOENT: i32 = -2; // CREF_ENOENT — iova_to_phys miss

/// The variant to errno table is `PtError::errno`; this only picks the cref's
/// constant.
#[inline(always)]
fn pt_error_to_errno(e: PtError) -> i32 {
    match e.errno() {
        PtErrno::NoMem => ERRNO_ENOMEM,
        PtErrno::Inval => ERRNO_EINVAL,
    }
}

/// ABI-compatible canary for `pigra_cref_iommu_pt_map`. Uses `pt::map_with`
/// with a closure that performs bounds-checked raw-pointer PTE writes — the
/// same strategy as the cref `pigra_cref_iommu_pt_map` C function. The
/// `extern "C"` wrapper eliminates any closure-inlining across crate
/// boundaries that would conflate the two code paths in the listing.
///
/// # Safety
/// - `l2_tables` must point to an array of at least `num_l2_tables` pointers.
/// - Each non-null pointer must point to at least `l2_table_len` writeable u32s.
/// - `out_nmapped_delta` must be non-null and writeable.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_pigra_iommu_pt_map(
    l2_tables: *mut *mut u32,
    num_l2_tables: u32,
    l2_table_len: u32,
    aperture_base: u64,
    aperture_end: u64,
    bigpage_mask: u32,
    superpage_mask: u32,
    lx_pagewords_shift: u32,
    iova: u64,
    pa: u64,
    bytes: u64,
    count: u64,
    writeable: i32,
    out_nmapped_delta: *mut i32,
) -> i32 {
    let cfg = PtConfig {
        aperture_base,
        aperture_end,
        bigpage_mask,
        superpage_mask,
        lx_pagewords_shift,
    };
    let req = MapRequest {
        iova,
        pa,
        bytes,
        count,
        writeable: writeable != 0,
    };
    // SAFETY: the write_pte closure only accesses l2_tables[lxp] after
    // bounds-checking lxp < num_l2_tables and slot < l2_table_len.
    let result = unsafe {
        map_with(&cfg, req, |lxp, slot, val| {
            if lxp >= num_l2_tables as usize {
                return Err(PtError::L2IndexOutOfRange {
                    lxp,
                    len: num_l2_tables as usize,
                });
            }
            let tbl_ptr = *l2_tables.add(lxp);
            if tbl_ptr.is_null() {
                return Err(PtError::MissingL2Table { lxp });
            }
            if slot >= l2_table_len as usize {
                return Err(PtError::L2IndexOutOfRange {
                    lxp,
                    len: l2_table_len as usize,
                });
            }
            let cell = tbl_ptr.add(slot);
            let was_zero = *cell == 0;
            *cell = val;
            Ok(was_zero)
        })
    };
    match result {
        Ok(MapResult { nmapped_delta, .. }) => {
            unsafe { *out_nmapped_delta = nmapped_delta };
            0
        }
        Err(e) => pt_error_to_errno(e),
    }
}

/// ABI-compatible canary for `pigra_cref_iommu_pt_unmap`, built from the
/// production walk: [`unmap_begin`], then [`unmap_l2`] once per L2 table,
/// each table a slice of `l2_table_len` words — the per-L2 split that
/// `kernel/iommu/ffi.rs` `pigra_iommu_rs_unmap_l2` uses. The listing is
/// therefore of the code the kernel runs and the criterion row times
/// (`pt::unmap`). Refusals are production's: `bytes == 0` or outside the
/// aperture → `-EINVAL`, a table of the wrong length → `-EINVAL`, `lxp`
/// beyond `num_l2_tables` → `-ENOMEM`.
///
/// # Safety
/// - `l2_tables` must point to an array of at least `num_l2_tables` pointers.
/// - Each non-null pointer must point to at least `l2_table_len` writeable
///   u32s that nothing else accesses during the call.
/// - `out_nmapped_delta` must be non-null and writeable.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_pigra_iommu_pt_unmap(
    l2_tables: *mut *mut u32,
    num_l2_tables: u32,
    l2_table_len: u32,
    aperture_base: u64,
    aperture_end: u64,
    lx_pagewords_shift: u32,
    iova: u64,
    bytes: u64,
    out_nmapped_delta: *mut i32,
) -> i32 {
    // The page-size masks only shape map's PTEs; unmap never reads them.
    let cfg = PtConfig {
        aperture_base,
        aperture_end,
        bigpage_mask: 0,
        superpage_mask: 0,
        lx_pagewords_shift,
    };
    let mut cur = match unmap_begin(&cfg, iova, bytes) {
        Ok(c) => c,
        Err(e) => return pt_error_to_errno(e),
    };
    let mut delta: i32 = 0;
    while !cur.is_done() {
        let lxp = cur.lxp(&cfg);
        if lxp >= num_l2_tables as usize {
            return pt_error_to_errno(PtError::L2IndexOutOfRange {
                lxp,
                len: num_l2_tables as usize,
            });
        }
        // SAFETY: lxp < num_l2_tables; caller guarantees array validity.
        let tbl_ptr = unsafe { *l2_tables.add(lxp) };
        let tbl = if tbl_ptr.is_null() {
            None
        } else {
            // SAFETY: caller guarantees a non-null pointer covers
            // `l2_table_len` writeable u32s with no other access during the
            // call; the slice lives only for this `unmap_l2`.
            Some(unsafe { core::slice::from_raw_parts_mut(tbl_ptr, l2_table_len as usize) })
        };
        match unmap_l2(&cfg, &mut cur, tbl) {
            Ok(n) => delta -= n as i32,
            Err(e) => return pt_error_to_errno(e),
        }
    }
    // SAFETY: caller guarantees `out_nmapped_delta` is writeable.
    unsafe { *out_nmapped_delta = delta };
    0
}

/// ABI-compatible canary for `pigra_cref_iommu_iova_to_phys`. Implements the
/// lookup directly via raw pointer arithmetic, in the cref's shape (it does
/// not go through `pt::iova_to_phys_with`, which the kernel thunk uses).
/// Read-only: only uses `*const` pointers throughout.
///
/// # Safety
/// - `l2_tables` must point to an array of at least `num_l2_tables` const pointers.
/// - Each non-null pointer must point to at least
///   `(1 << lx_pagewords_shift)` readable u32 entries.
/// - `out_paddr` must be non-null and writeable.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_pigra_iommu_iova_to_phys(
    l2_tables: *const *const u32,
    num_l2_tables: u32,
    aperture_base: u64,
    aperture_end: u64,
    lx_pagewords_shift: u32,
    iova: u64,
    out_paddr: *mut u64,
) -> i32 {
    if iova < aperture_base || iova >= aperture_end {
        unsafe { *out_paddr = 0 };
        return ERRNO_ENOENT;
    }
    let iova_off = iova - aperture_base;
    let p = (iova_off >> IOMMU_PAGE_SHIFT) as u32;
    let lxp = (p >> lx_pagewords_shift) as usize;
    if lxp >= num_l2_tables as usize {
        unsafe { *out_paddr = 0 };
        return ERRNO_ENOENT;
    }
    // SAFETY: lxp < num_l2_tables; caller guarantees the array is valid.
    let tbl_ptr = unsafe { *l2_tables.add(lxp) };
    if tbl_ptr.is_null() {
        unsafe { *out_paddr = 0 };
        return ERRNO_ENOENT;
    }
    let slot = (p & ((1u32 << lx_pagewords_shift) - 1)) as usize;
    // SAFETY: slot < (1 << lx_pagewords_shift); caller guarantees tbl width.
    let raw = unsafe { *tbl_ptr.add(slot) };
    if raw == 0 {
        unsafe { *out_paddr = 0 };
        return ERRNO_ENOENT;
    }
    let pfn = (raw & pte::PFN_MASK) as u64;
    unsafe { *out_paddr = (pfn << IOMMU_PAGE_SHIFT) | (iova & ((1u64 << IOMMU_PAGE_SHIFT) - 1)) };
    0
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    /// `LX_PAGEWORDS_SHIFT` on a 16 KiB-page kernel.
    const SHIFT_16K: u32 = 12;
    const BASE: u64 = 40 << 30;

    fn unmap(tbl: &mut [u32], len: u32, iova: u64, bytes: u64) -> (i32, i32) {
        let words = 1u64 << SHIFT_16K;
        let mut tables = [tbl.as_mut_ptr()];
        let mut delta = 0;
        // SAFETY: one table pointer, `len` <= tbl.len() words, `delta` live.
        let r = unsafe {
            asm_pigra_iommu_pt_unmap(
                tables.as_mut_ptr(),
                1,
                len,
                BASE,
                BASE + (words << IOMMU_PAGE_SHIFT),
                SHIFT_16K,
                iova,
                bytes,
                &mut delta,
            )
        };
        (r, delta)
    }

    /// A short table and `bytes == 0` are refused before a PTE is written.
    #[test]
    fn unmap_refuses_short_table_and_empty_range() {
        let words = 1usize << SHIFT_16K;
        let span = (words as u64) << IOMMU_PAGE_SHIFT;
        let mut short = std::vec![1u32; words / 2];
        assert_eq!(
            unmap(&mut short, (words / 2) as u32, BASE, span).0,
            ERRNO_EINVAL
        );
        assert!(short.iter().all(|&w| w == 1));

        let mut full = std::vec![1u32; words];
        assert_eq!(unmap(&mut full, words as u32, BASE, 0).0, ERRNO_EINVAL);
        assert!(full.iter().all(|&w| w == 1));

        assert_eq!(
            unmap(&mut full, words as u32, BASE, span),
            (0, -(words as i32))
        );
        assert!(full.iter().all(|&w| w == 0));
    }
}
