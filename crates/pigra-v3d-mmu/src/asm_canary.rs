// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrapper around `insert::insert_ptes`
//! that gives its code a symbol to disassemble.
//!
//! What the listing shows: the PTE store of the inner loop is a `Relaxed`
//! `AtomicU32::store`, which must stay one plain `str` per slot — the same
//! instruction as C's `v3d->pt[page++] = page_address + i` (7.2
//! `v3d_mmu.c:137`) — with no barrier, exclusive pair or lock around it.
//! There is no cref counterpart: upstream's function takes a `struct v3d_bo`
//! and walks its sg table, so the listing is Rust-only.
//!
//! Not part of the production API — gated behind `cfg(feature = "asm-canary")`
//! and never mounted by Kbuild. Enable with
//! `cargo rustc --release --features asm-canary -p pigra-v3d-mmu -- --emit=asm`.

#![cfg(feature = "asm-canary")]

use core::sync::atomic::AtomicU32;

use super::insert::{SgSegment, insert_ptes};

/// Returned for any `MmuError`: the listing is about the store loop, not the
/// error variants. `-EINVAL`, as `pigra_cref`'s `CREF_EINVAL`.
const ERRNO_EINVAL: i64 = -22;

/// One-segment `insert_ptes` (the overflow chunk's shape, `kernel/v3d/overflow.rs`
/// `new_chunk`). Returns the number of PTE runs written, or `-EINVAL`.
///
/// # Safety
/// - `pt` must be non-null, aligned for `u32`, and point to `pt_len` words
///   valid for reads and writes for the duration of the call.
/// - Other threads may access those words only atomically (or not at all)
///   during the call.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_pigra_v3d_mmu_insert_ptes(
    pt: *const AtomicU32,
    pt_len: usize,
    iova_page: u32,
    num_pages: u32,
    paddr: u64,
    len: usize,
    writeable: i32,
) -> i64 {
    // SAFETY: the caller's contract above; `AtomicU32` has the size, alignment
    // and bit validity of `u32`.
    let pt = unsafe { core::slice::from_raw_parts(pt, pt_len) };
    match insert_ptes(
        pt,
        iova_page,
        num_pages,
        [SgSegment { paddr, len }],
        writeable != 0,
    ) {
        Ok(runs) => i64::from(runs),
        Err(_) => ERRNO_EINVAL,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_pt::{table, words};
    use pigra_regs::mmu::page_size::SZ_64K;
    use pigra_regs::mmu::pte::{BIGPAGE, VALID, WRITEABLE};

    #[test]
    fn canary_matches_insert_ptes() {
        let pt = table(32, 0);
        // SAFETY: `pt` is a live table of 32 words owned by this test.
        let r = unsafe {
            asm_pigra_v3d_mmu_insert_ptes(pt.as_ptr(), 32, 0, 16, 0x4001_0000, SZ_64K, 1)
        };
        assert_eq!(r, 1);
        let base = WRITEABLE | VALID | BIGPAGE | (0x4001_0000u32 >> 12);
        let pt = words(&pt);
        assert_eq!(pt[0], base);
        assert_eq!(pt[15], base + 15);
        assert_eq!(pt[16], 0);
    }

    #[test]
    fn canary_refusal_is_einval() {
        let pt = table(4, 0);
        // SAFETY: `pt` is a live table of 4 words owned by this test.
        let r =
            unsafe { asm_pigra_v3d_mmu_insert_ptes(pt.as_ptr(), 4, 0, 16, 0x4001_0000, SZ_64K, 1) };
        assert_eq!(r, ERRNO_EINVAL);
    }
}
