// SPDX-License-Identifier: GPL-2.0-only
//! MMU initialization at probe. Mirrors `v3d_mmu.c::v3d_mmu_set_page_table`
//! (7.2 lines 84-102).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::mmu::{
    V3D_MMU_CTL, V3D_MMU_ILLEGAL_ADDR, V3D_MMU_PAGE_SHIFT, V3D_MMU_PT_PA_BASE, V3D_MMUC_CONTROL,
    ctl, illegal_addr, muc,
};

use super::error::MmuError;
use super::flush;

/// Exact flag set from `v3d_mmu_set_page_table` (7.2 v3d_mmu.c:87-95).
/// Upstream does not include PT_INVALID_EXCEPTION, WRITE_VIOLATION_EXCEPTION
/// or CAP_EXCEEDED_EXCEPTION.
const MMU_CTL_INIT: u32 = ctl::ENABLE
    | ctl::PT_INVALID_ENABLE
    | ctl::PT_INVALID_ABORT
    | ctl::PT_INVALID_INT
    | ctl::WRITE_VIOLATION_ABORT
    | ctl::WRITE_VIOLATION_INT
    | ctl::CAP_EXCEEDED_ABORT
    | ctl::CAP_EXCEEDED_INT;

/// Program the V3D inline MMU: set page-table physical base, set scratch
/// page (for invalid-access trap), enable, then flush.
///
/// `pt_paddr` is the physical address of the 4 MiB page-table buffer.
/// `scratch_paddr` is the physical address of a 4 KiB scratch page.
/// `wait_for` is the wait passed to `flush::flush_all`.
///
/// Mirrors the exact write sequence of `v3d_mmu_set_page_table` (7.2 v3d_mmu.c:86-101):
///   write PT_PA_BASE, write CTL, write ILLEGAL_ADDR, enable MMUC, flush.
pub fn set_page_table<B: MmioBank>(
    hub_bank: &B,
    pt_paddr: u64,
    scratch_paddr: u64,
    wait_for: impl FnMut(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), MmuError> {
    // 7.2 v3d_mmu.c:86.
    hub_bank.write32(V3D_MMU_PT_PA_BASE, (pt_paddr >> V3D_MMU_PAGE_SHIFT) as u32);
    // v3d_mmu.c:87-95.
    hub_bank.write32(V3D_MMU_CTL, MMU_CTL_INIT);
    // v3d_mmu.c:96-98.
    hub_bank.write32(
        V3D_MMU_ILLEGAL_ADDR,
        ((scratch_paddr >> V3D_MMU_PAGE_SHIFT) as u32) | illegal_addr::ENABLE,
    );
    // Upstream 7.2 v3d_mmu.c:99: write MMUC_CONTROL=ENABLE before the flush (:101).
    hub_bank.write32(V3D_MMUC_CONTROL, muc::ENABLE);

    flush::flush_all(hub_bank, wait_for)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pigra_test_bank::{StatefulBank, looks};
    use std::collections::HashMap;

    #[test]
    fn set_page_table_write_sequence() {
        // StatefulBank (not RecordingBank): flush_all's MMU_CTL RMW reads back
        // the MMU_CTL_INIT we just wrote, then ORs with TLB_CLEAR. With a
        // dummy RecordingBank that would resolve to 0 | TLB_CLEAR (wrong).
        let bank = StatefulBank::new(HashMap::new(), |_, _, v, _| v);
        set_page_table(&bank, 0x1_0000_0000, 0x2000, looks(1)).unwrap();

        let writes = bank.writes.borrow();
        // 1. PT_PA_BASE = pt_paddr >> PAGE_SHIFT = 0x1_0000_0000 >> 12 = 0x100000
        assert_eq!(writes[0], (V3D_MMU_PT_PA_BASE, 0x0010_0000));
        // 2. MMU_CTL = enable flags
        assert_eq!(writes[1], (V3D_MMU_CTL, MMU_CTL_INIT));
        // 3. ILLEGAL_ADDR = scratch_pfn | ENABLE = (0x2000 >> 12) | bit31 = 2 | bit31
        assert_eq!(writes[2], (V3D_MMU_ILLEGAL_ADDR, 2 | illegal_addr::ENABLE));
        // 4. MMUC_CONTROL = ENABLE (before flush_all)
        assert_eq!(writes[3], (V3D_MMUC_CONTROL, muc::ENABLE));
        // 5. flush_all writes: MMUC_CONTROL = FLUSH|ENABLE, then MMU_CTL = TLB_CLEAR
        assert_eq!(writes[4], (V3D_MMUC_CONTROL, muc::FLUSH | muc::ENABLE));
        assert_eq!(writes[5], (V3D_MMU_CTL, MMU_CTL_INIT | ctl::TLB_CLEAR));
    }

    /// `MMU_CTL_INIT` must be exactly the OR-chain of
    /// `v3d_mmu_set_page_table` (7.2 `v3d_mmu.c:87-95`) — no `*_EXCEPTION` bit.
    #[test]
    fn mmu_ctl_init_matches_c_or_chain() {
        let expected = ctl::ENABLE
            | ctl::PT_INVALID_ENABLE
            | ctl::PT_INVALID_ABORT
            | ctl::PT_INVALID_INT
            | ctl::WRITE_VIOLATION_ABORT
            | ctl::WRITE_VIOLATION_INT
            | ctl::CAP_EXCEEDED_ABORT
            | ctl::CAP_EXCEEDED_INT;
        assert_eq!(MMU_CTL_INIT, expected);
    }
}
