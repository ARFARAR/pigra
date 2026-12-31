// SPDX-License-Identifier: GPL-2.0-only
//! PTE clear on BO free. Mirrors `v3d_mmu.c::v3d_mmu_remove_ptes` (7.2 lines 152-163).

use core::sync::atomic::{AtomicU32, Ordering};

use super::error::MmuError;

/// Zero the PTE range `[iova_page .. iova_page + num_pages)`.
///
/// `pt` is the whole page table as a shared view: upstream's
/// `v3d->pt[page] = 0` (`v3d_mmu.c:158-159`) is a plain store under no lock,
/// so each slot is one `Relaxed` store — the same single `str` on AArch64.
pub fn remove_ptes(pt: &[AtomicU32], iova_page: u32, num_pages: u32) -> Result<(), MmuError> {
    let start = iova_page as usize;
    let end = start
        .checked_add(num_pages as usize)
        .ok_or(MmuError::PtAddressOutOfRange)?;
    if end > pt.len() {
        return Err(MmuError::PtAddressOutOfRange);
    }
    for slot in &pt[start..end] {
        slot.store(0, Ordering::Relaxed);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_pt::{table, words};

    #[test]
    fn zero_range() {
        let pt = table(8, 0xdeadbeef);
        remove_ptes(&pt, 2, 3).unwrap();
        let pt = words(&pt);
        assert_eq!(pt[1], 0xdeadbeef);
        assert_eq!(pt[2], 0);
        assert_eq!(pt[3], 0);
        assert_eq!(pt[4], 0);
        assert_eq!(pt[5], 0xdeadbeef);
    }

    #[test]
    fn out_of_range_returns_err() {
        let pt = table(4, 0);
        assert_eq!(remove_ptes(&pt, 2, 5), Err(MmuError::PtAddressOutOfRange));
    }

    #[test]
    fn out_of_range_writes_nothing() {
        // The bound is checked before the first store: a refused range leaves
        // every PTE as it was (the kernel's `V3D_PTE_REMOVE_REJECTED` path).
        let pt = table(4, 0xdeadbeef);
        assert_eq!(remove_ptes(&pt, 2, 5), Err(MmuError::PtAddressOutOfRange));
        assert_eq!(words(&pt), [0xdeadbeef; 4]);
    }

    #[test]
    fn zero_length_is_noop() {
        let pt = table(4, 0xdeadbeef);
        remove_ptes(&pt, 0, 0).unwrap();
        assert_eq!(words(&pt)[0], 0xdeadbeef);
    }
}
