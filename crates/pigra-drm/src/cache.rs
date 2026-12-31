// SPDX-License-Identifier: GPL-2.0-only
//! V3D cache maintenance — mirrors v3d_gem.c `v3d_clean_caches` (7.2 lines 213–248)
//! and the V3D >= 41 path of `v3d_invalidate_caches` (7.2 lines 261–273). Pi 5 is
//! V3D 7.1, so the V3D < 41 paths (`v3d_flush_l3`, `v3d_invalidate_l2c`) are
//! intentionally not mirrored. The caller passes the wait (`super::wait`); the
//! `mutex_lock(&v3d->cache_clean_lock)` mutual exclusion stays in the kernel
//! wrapper (`v3d_dev` lives there).

use super::error::CacheError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::ctl;

/// Mirror of `v3d_clean_caches`. Two phases:
/// 1. Write `L2TCACTL = TMUWCF`, poll until `TMUWCF` clears.
/// 2. Write `L2TCACTL = L2TFLS | FLM(CLEAN)`, poll until `L2TFLS` clears.
///
/// Phase 2 runs whatever phase 1 did: upstream logs a failed wait and goes on
/// (7.4 v3d_gem.c:233-245), so a stuck write combiner does not leave the whole
/// L2T dirty.
///
/// `wait_for` is upstream's `wait_for(COND, 100)`, one call per phase, each with
/// its own time.
pub fn clean<C: MmioBank>(
    core_bank: &C,
    mut wait_for: impl FnMut(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), CacheError> {
    // 7.4 v3d_gem.c:232.
    core_bank.write32(ctl::V3D_CTL_L2TCACTL, ctl::l2tcactl::TMUWCF);
    // :233-234.
    let tmu_flushed =
        wait_for(&mut || core_bank.read32(ctl::V3D_CTL_L2TCACTL) & ctl::l2tcactl::TMUWCF == 0);

    // 7.4 v3d_gem.c:238-240.
    let l2t_clean = ctl::l2tcactl::L2TFLS | (ctl::l2tcactl::FLM_CLEAN << ctl::l2tcactl::FLM_SHIFT);
    core_bank.write32(ctl::V3D_CTL_L2TCACTL, l2t_clean);
    // :242-243.
    let l2t_cleaned =
        wait_for(&mut || core_bank.read32(ctl::V3D_CTL_L2TCACTL) & ctl::l2tcactl::L2TFLS == 0);

    match (tmu_flushed, l2t_cleaned) {
        (true, true) => Ok(()),
        (false, true) => Err(CacheError::TmuWcfTimeout),
        (true, false) => Err(CacheError::L2tCleanTimeout),
        (false, false) => Err(CacheError::TmuWcfAndL2tCleanTimeout),
    }
}

/// Mirror of the V3D >= 41 path of `v3d_invalidate_caches`. Two writes, no polling:
/// 1. `v3d_flush_l2t`: `L2TCACTL = L2TFLS | FLM(FLUSH)`. C does not wait here.
/// 2. `v3d_invalidate_slices`: `SLCACTL = 0xf` in each of TVCCS / TDCCS / UCC / ICC.
pub fn invalidate<C: MmioBank>(core_bank: &C) {
    core_bank.write32(ctl::V3D_CTL_L2TCACTL, L2T_FLUSH);
    core_bank.write32(ctl::V3D_CTL_SLCACTL, SLC_INVALIDATE_ALL);
}

/// `L2TFLS | FLM(FLUSH)` — hoisted to a `const` so the fold is guaranteed at
/// every opt level; this runs 2× per submit (~600×/s under glmark2).
const L2T_FLUSH: u32 =
    ctl::l2tcactl::L2TFLS | (ctl::l2tcactl::FLM_FLUSH << ctl::l2tcactl::FLM_SHIFT);

/// `0xf` in each of TVCCS/TDCCS/UCC/ICC — `v3d_invalidate_slices` literal
/// `0x0f0f0f0f` composed from fields.
const SLC_INVALIDATE_ALL: u32 = (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::TVCCS_SHIFT)
    | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::TDCCS_SHIFT)
    | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::UCC_SHIFT)
    | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::ICC_SHIFT);

#[cfg(test)]
mod tests {
    extern crate std;

    use std::cell::Cell;
    use std::collections::HashMap;
    use std::rc::Rc;

    use crate::error::CacheError;
    use crate::pigra_regs::ctl;
    use pigra_test_bank::{RecordingBank, StatefulBank, looks};

    use super::{clean, invalidate};

    /// Happy path: TMUWCF clears after 2 reads; L2TFLS clears after 2 more reads.
    #[test]
    fn clean_happy_path() {
        // Counts reads of L2TCACTL, used to gate when busy bits clear.
        let read_count: Rc<Cell<u32>> = Rc::new(Cell::new(0));
        let read_count_hook = Rc::clone(&read_count);

        let bank = StatefulBank::new(HashMap::new(), move |state, offset, _cur, _global_idx| {
            if offset != ctl::V3D_CTL_L2TCACTL {
                return *state.get(&offset).unwrap_or(&0);
            }
            let stored = *state.get(&offset).unwrap_or(&0);
            let n = read_count_hook.get();
            read_count_hook.set(n + 1);
            // Phase 1: TMUWCF clears after 2 reads (reads 0, 1 keep busy; read 2 clear).
            if stored == ctl::l2tcactl::TMUWCF {
                if n < 2 {
                    stored
                } else {
                    stored & !ctl::l2tcactl::TMUWCF
                }
            } else {
                // Phase 2: L2TFLS clears after 2 more reads; reset counter per phase.
                let phase2_n = n.wrapping_sub(2);
                if phase2_n < 2 {
                    stored
                } else {
                    stored & !ctl::l2tcactl::L2TFLS
                }
            }
        });

        let result = clean(&bank, looks(16));
        assert_eq!(result, Ok(()));

        let writes = bank.writes.borrow();
        assert_eq!(writes[0], (ctl::V3D_CTL_L2TCACTL, ctl::l2tcactl::TMUWCF));
        let expected_l2t_clean =
            ctl::l2tcactl::L2TFLS | (ctl::l2tcactl::FLM_CLEAN << ctl::l2tcactl::FLM_SHIFT);
        assert_eq!(writes[1], (ctl::V3D_CTL_L2TCACTL, expected_l2t_clean));
    }

    /// TMU phase times out: TMUWCF never clears (L2TFLS always reads clear).
    #[test]
    fn clean_tmu_timeout() {
        let bank = StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == ctl::V3D_CTL_L2TCACTL {
                ctl::l2tcactl::TMUWCF
            } else {
                0
            }
        });

        let result = clean(&bank, looks(4));
        assert_eq!(result, Err(CacheError::TmuWcfTimeout));
    }

    /// L2T-clean phase times out: TMUWCF clears immediately (read returns 0
    /// because TMUWCF is not in the L2TFLS-set bit), but once L2TFLS is
    /// written, reads keep returning L2TFLS set.
    #[test]
    fn clean_l2t_clean_timeout() {
        let bank = StatefulBank::new(HashMap::new(), |state, offset, _cur, _idx| {
            if offset == ctl::V3D_CTL_L2TCACTL {
                let stored = *state.get(&offset).unwrap_or(&0);
                // Phase 1: stored == TMUWCF. Return 0 so TMUWCF appears cleared.
                // Phase 2: stored has L2TFLS set. Return stored (keeps L2TFLS set forever).
                if stored & ctl::l2tcactl::L2TFLS != 0 {
                    stored
                } else {
                    0
                }
            } else {
                0
            }
        });

        let result = clean(&bank, looks(4));
        assert_eq!(result, Err(CacheError::L2tCleanTimeout));
    }

    /// `invalidate` produces exactly the two expected register writes.
    #[test]
    fn invalidate_writes_two_regs() {
        let bank = RecordingBank::new();
        invalidate(&bank);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2);

        let expected_l2t_flush =
            ctl::l2tcactl::L2TFLS | (ctl::l2tcactl::FLM_FLUSH << ctl::l2tcactl::FLM_SHIFT);
        assert_eq!(writes[0], (ctl::V3D_CTL_L2TCACTL, expected_l2t_flush));

        let expected_slc = (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::TVCCS_SHIFT)
            | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::TDCCS_SHIFT)
            | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::UCC_SHIFT)
            | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::ICC_SHIFT);
        assert_eq!(writes[1], (ctl::V3D_CTL_SLCACTL, expected_slc));
    }

    /// Sanity: the four-field SLCACTL invalidate value equals 0x0f0f_0f0f.
    #[test]
    fn slcactl_invalidate_all_builds_expected_literal() {
        let val = (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::TVCCS_SHIFT)
            | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::TDCCS_SHIFT)
            | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::UCC_SHIFT)
            | (ctl::slcactl::INVALIDATE_ALL << ctl::slcactl::ICC_SHIFT);
        assert_eq!(val, 0x0f0f_0f0f);
    }
}
