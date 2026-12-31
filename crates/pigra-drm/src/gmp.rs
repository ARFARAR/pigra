// SPDX-License-Identifier: GPL-2.0-only
//! V3D GMP (Global Memory Protection) quiesce — mirrors the `ver >= V3D_GEN_71`
//! branch of `v3d_idle_axi` (v3d_gem.c:40-52) plus the `STOP_REQ` unwind that
//! `v3d_power_suspend` (v3d_power.c:65-67) runs when it stays active. Both
//! upstream code paths access the GMP block through `V3D_WRITE`/`V3D_READ`
//! (the HUB bank) on 7.1+ silicon; earlier V3D exposed a per-core copy at
//! 0x00800/0x00804 via `V3D_CORE_*`. We only mirror the 7.1+ branch.
//!
//! Polling uses `pigra_drm::util::poll_clear` with a finite `max_iters`
//! budget instead of upstream's `wait_for(..., 100)` millisecond spin; that
//! mapping is the same as `pigra_drm::cache` and the SMS helpers. Upstream
//! only `DRM_ERROR`s on timeout; the mirror returns `GmpError` and lets the
//! caller decide whether to log-and-continue or propagate.

use super::error::GmpError;
use super::util::poll_clear;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hub::gmp;

/// Mirror of `v3d_idle_axi` (v3d_gem.c:40-52), 7.1+ branch only.
///
/// Writes `GMP_CFG = STOP_REQ` and polls `GMP_STATUS` until every
/// outstanding-count field and `CFG_BUSY` are zero. Both registers live in
/// the HUB bank on V3D 7.1+ (v3d_regs.h:381,394), so `hub_bank` is the HUB
/// `MmioBank` and not a per-core one: with a core bank the poll would read an
/// unrelated register (a bug upstream fixed in 7.2).
///
/// `max_iters` bounds the poll loop; upstream uses 100 ms. On exhaustion,
/// returns `Err(GmpError::IdleTimeout)`. Upstream's suspend path
/// (v3d_power.c:60) discards this error and continues; our
/// runtime_suspend does the same, mirroring the same semantics with
/// explicit surfacing.
pub fn idle_axi<H: MmioBank>(hub_bank: &H, max_iters: u32) -> Result<(), GmpError> {
    hub_bank.write32(gmp::V3D_GMP_CFG, gmp::V3D_GMP_CFG_STOP_REQ);
    poll_clear(
        hub_bank,
        gmp::V3D_GMP_STATUS,
        gmp::V3D_GMP_IDLE_MASK,
        max_iters,
    )
    .map_err(|_| GmpError::IdleTimeout)
}

/// Mirror of `v3d_power_suspend`'s "stay active" unwind (v3d_power.c:65-67):
/// clear `STOP_REQ` in `GMP_CFG` when the suspend decides not to power off.
/// Read-modify-write is the exact pattern upstream uses; we do not preserve
/// any other bits we would have set (there are none — upstream never sets
/// any other CFG bit during suspend).
pub fn clear_stop_req<H: MmioBank>(hub_bank: &H) {
    let cur = hub_bank.read32(gmp::V3D_GMP_CFG);
    hub_bank.write32(gmp::V3D_GMP_CFG, cur & !gmp::V3D_GMP_CFG_STOP_REQ);
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::cell::Cell;
    use std::collections::HashMap;
    use std::rc::Rc;

    use crate::error::GmpError;
    use crate::pigra_regs::hub::gmp;
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use super::{clear_stop_req, idle_axi};

    /// Happy path: `STATUS` shows outstanding IO for a couple of reads then
    /// drains to zero — polling should exit `Ok` and the sole write must be
    /// `GMP_CFG = STOP_REQ`.
    #[test]
    fn idle_axi_happy_path() {
        let read_count: Rc<Cell<u32>> = Rc::new(Cell::new(0));
        let read_count_hook = Rc::clone(&read_count);

        let bank = StatefulBank::new(HashMap::new(), move |_state, offset, _cur, _idx| {
            if offset != gmp::V3D_GMP_STATUS {
                return 0;
            }
            let n = read_count_hook.get();
            read_count_hook.set(n + 1);
            // Reads 0,1: pretend one read and one write are still queued.
            // Read 2+: drained.
            if n < 2 {
                gmp::V3D_GMP_STATUS_CFG_BUSY | (1 << 16) | (1 << 24)
            } else {
                0
            }
        });

        assert_eq!(idle_axi(&bank, 16), Ok(()));
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (gmp::V3D_GMP_CFG, gmp::V3D_GMP_CFG_STOP_REQ));
    }

    /// Poll exhaustion: `STATUS` never drains — surface `IdleTimeout`.
    #[test]
    fn idle_axi_timeout() {
        let bank = StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == gmp::V3D_GMP_STATUS {
                gmp::V3D_GMP_STATUS_CFG_BUSY
            } else {
                0
            }
        });

        assert_eq!(idle_axi(&bank, 4), Err(GmpError::IdleTimeout));
    }

    /// Unwind: read-modify-write clears just `STOP_REQ` and preserves the
    /// rest of `GMP_CFG` (upstream never sets other bits during suspend,
    /// but the shape must be RMW so a future field setter is not stomped).
    #[test]
    fn clear_stop_req_preserves_other_bits() {
        let extra_bit: u32 = 1 << 3; // LBURSTEN (v3d_regs.h:395), unused by us.
        let mut initial = HashMap::new();
        initial.insert(gmp::V3D_GMP_CFG, gmp::V3D_GMP_CFG_STOP_REQ | extra_bit);
        let bank = StatefulBank::new(initial, |state, offset, _cur, _idx| {
            *state.get(&offset).unwrap_or(&0)
        });

        clear_stop_req(&bank);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (gmp::V3D_GMP_CFG, extra_bit));
    }

    /// A `RecordingBank`-based sanity check: with no primed reads (returns
    /// 0 for `GMP_CFG`), `clear_stop_req` still issues exactly one write
    /// with `STOP_REQ` masked off — i.e. value 0.
    #[test]
    fn clear_stop_req_from_zero_cfg_writes_zero() {
        let bank = RecordingBank::new();
        clear_stop_req(&bank);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (gmp::V3D_GMP_CFG, 0));
    }
}
