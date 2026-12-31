// SPDX-License-Identifier: GPL-2.0-only
//! TLB flush. Mirrors `v3d_mmu.c::v3d_mmu_flush_all_locked` (7.2 lines
//! 45-68), the body `v3d_mmu_flush_all` (`:70-82`) runs once runtime PM is
//! active.
//!
//! The caller passes the wait, upstream's `wait_for(COND, 100)` (7.4
//! `v3d_drv.h:562-589`): it sleeps for every caller but one, the binner OOM
//! work's second flush, which runs under a spinlock (`kernel/v3d/bank.rs`).
//!
//! Upstream writes `V3D_MMUC_CONTROL_FLUSH | V3D_MMUC_CONTROL_ENABLE` (no CLEAR
//! bit). In 7.2 `V3D_MMUC_CONTROL_CLEAR(ver)` is defined (`v3d_regs.h:155`) and
//! used nowhere; `v3d_mmu_set_page_table` writes only ENABLE (`v3d_mmu.c:99`).
//! This mirror matches upstream exactly.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::mmu::{V3D_MMU_CTL, V3D_MMUC_CONTROL, ctl, muc};

use super::error::MmuError;

/// Trigger an MMU TLB + MMUC flush and wait for completion.
///
/// `wait_for` looks at a condition until it holds (`true`) or the time is up;
/// it is called once for each of the two waits.
/// Returns `Err(MmucFlushTimeout)` if the MMUC wait gives up, `Err(TlbClearTimeout)`
/// if the TLB-clear wait does (upstream logs which: `v3d_mmu.c:55`, `:65`).
pub fn flush_all<B: MmioBank>(
    hub_bank: &B,
    mut wait_for: impl FnMut(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), MmuError> {
    // Step 1: trigger MMUC flush (7.2 v3d_mmu.c:49-50).
    hub_bank.write32(V3D_MMUC_CONTROL, muc::FLUSH | muc::ENABLE);

    // Step 2: wait for FLUSHING to clear (v3d_mmu.c:52-53).
    if !wait_for(&mut || hub_bank.read32(V3D_MMUC_CONTROL) & muc::FLUSHING == 0) {
        return Err(MmuError::MmucFlushTimeout);
    }

    // Step 3: trigger TLB clear (7.2 v3d_mmu.c:59-60).
    // Upstream ORs in TLB_CLEAR to preserve any ENABLE bits already set.
    let ctl_val = hub_bank.read32(V3D_MMU_CTL);
    hub_bank.write32(V3D_MMU_CTL, ctl_val | ctl::TLB_CLEAR);

    // Step 4: wait for TLB_CLEARING to clear (v3d_mmu.c:62-63).
    if !wait_for(&mut || hub_bank.read32(V3D_MMU_CTL) & ctl::TLB_CLEARING == 0) {
        return Err(MmuError::TlbClearTimeout);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use pigra_test_bank::{RecordingBank, StatefulBank, looks};
    use std::collections::HashMap;

    #[test]
    fn flush_completes_when_bits_already_clear() {
        // RecordingBank.read32 returns 0 → FLUSHING=0 and TLB_CLEARING=0 on
        // first read → both waits end at their first look. Writes are recorded
        // so we can verify the MMIO sequence below.
        let bank = RecordingBank::new();
        flush_all(&bank, looks(1)).unwrap();

        let writes = bank.writes.borrow();
        // First write: MMUC_CONTROL = FLUSH|ENABLE
        assert_eq!(writes[0], (V3D_MMUC_CONTROL, muc::FLUSH | muc::ENABLE));
        // Second write: MMU_CTL = TLB_CLEAR (0 | TLB_CLEAR since state starts 0)
        assert_eq!(writes[1], (V3D_MMU_CTL, ctl::TLB_CLEAR));
    }

    #[test]
    fn flush_times_out_if_flushing_stays_set() {
        // Read hook returns FLUSHING bit set for every read of MMUC_CONTROL.
        let bank = StatefulBank::new(HashMap::new(), |_, offset, v, _| {
            if offset == V3D_MMUC_CONTROL {
                v | muc::FLUSHING
            } else {
                v
            }
        });
        assert_eq!(flush_all(&bank, looks(10)), Err(MmuError::MmucFlushTimeout));
    }

    #[test]
    fn flush_times_out_if_tlb_clearing_stays_set() {
        // FLUSHING clears immediately; TLB_CLEARING stays set.
        let bank = StatefulBank::new(HashMap::new(), |_, offset, v, _| {
            if offset == V3D_MMU_CTL {
                v | ctl::TLB_CLEARING
            } else {
                v
            }
        });
        assert_eq!(flush_all(&bank, looks(10)), Err(MmuError::TlbClearTimeout));
    }
}
