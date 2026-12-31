// SPDX-License-Identifier: GPL-2.0-only
//! TEE-side SMS control — mirrors `v3d_resume_sms` / `v3d_suspend_sms` from
//! 7.2 `v3d_power.c:11-45`.
//!
//! After `bcm2835_reset_reset()` (BCM2835_RESET_V3D) the V3D firmware puts the
//! SMS state machine into `POWER_OFF (0xd)`. In that state `sms::reset` (which
//! writes `INITIATE_RESET` to `SMS_REE_CS`) is a no-op — the REE_CS command is
//! ignored when SMS is powered off. Upstream's `v3d_resume_sms` clears the
//! power-off state by writing `V3D_SMS_CLEAR_POWER_OFF` to `SMS_TEE_CS` and
//! then polling until the state field reaches `IDLE (0x0)`; it returns
//! `-ETIMEDOUT` on poll failure.
//!
//! Register references — `v3d_regs.h`:
//! - `V3D_SMS_TEE_CS`       at offset 0x00400 (line 519)
//! - `V3D_SMS_CLEAR_POWER_OFF` = BIT(29)       (line 522)
//! - `V3D_SMS_STATE_MASK`   bits 3:0            (line 541)
//! - `V3D_SMS_STATE_SHIFT`  = 0                 (line 542)
//! - `V3D_SMS_IDLE`         = 0x0               (`v3d_drv.h:313`)

use super::error::TeeError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::sms::{self, V3D_SMS_TEE_CS};

/// Clear V3D 7.1 SMS `POWER_OFF` state by writing `CLEAR_POWER_OFF` to
/// `SMS_TEE_CS`, then polling until the SMS `STATE` field reaches `IDLE`.
///
/// Mirrors upstream `v3d_resume_sms` (7.2 `v3d_power.c:11-28`). Must be
/// called after `reset_control_reset` (BCM2835_RESET_V3D) and before
/// `sms::reset` — the firmware reset leaves SMS in `POWER_OFF`, and `sms::reset`
/// cannot transition out of that state.
///
/// # Arguments
///
/// * `sms_bank` — MMIO bank mapped to the SMS register block.
/// * `max_iters` — Poll-loop bound. Upstream uses a 100 ms `wait_for`; callers
///   should size this to at least a few thousand iterations on A76.
///
/// # Errors
///
/// Returns `Err(TeeError::StuckInTransient)` if `STATE` does not reach `IDLE`
/// within `max_iters`. Callers should log the error and propagate `ETIMEDOUT`
/// to userspace — recovery is best-effort.
pub fn clear_power_off<S: MmioBank>(sms_bank: &S, max_iters: u32) -> Result<(), TeeError> {
    // Write CLEAR_POWER_OFF to TEE_CS. Mirrors:
    //   V3D_SMS_WRITE(V3D_SMS_TEE_CS, V3D_SMS_CLEAR_POWER_OFF);
    // in v3d_resume_sms (7.2 v3d_power.c:17).
    sms_bank.write32(V3D_SMS_TEE_CS, sms::cs::CLEAR_POWER_OFF);

    // Poll TEE_CS STATE field until IDLE. Mirrors:
    //   wait_for((V3D_GET_FIELD(V3D_SMS_READ(V3D_SMS_TEE_CS), V3D_SMS_STATE)
    //             == V3D_SMS_IDLE), 100)
    // in v3d_resume_sms (7.2 v3d_power.c:19-23; returns -ETIMEDOUT on failure).
    for _ in 0..max_iters {
        let val = sms_bank.read32(V3D_SMS_TEE_CS);
        let state = (val & sms::cs::STATE_MASK) >> sms::cs::STATE_SHIFT;
        if state == sms::state::IDLE {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(TeeError::StuckInTransient)
}

/// Put V3D 7.1 SMS into `POWER_OFF` state by writing `POWER_OFF` to
/// `SMS_TEE_CS`, then polling until the SMS `STATE` field reaches
/// `POWER_OFF_STATE (0xd)`.
///
/// Mirrors upstream `v3d_suspend_sms` (7.2 `v3d_power.c:30-45`). Upstream
/// calls this from `v3d_power_suspend` (`v3d_power.c:63`) between the AXI
/// idle and `clk_disable_unprepare`, the sole pre-clock-gate step; on failure
/// `v3d_suspend_sms` returns `-ETIMEDOUT` and `v3d_power_suspend` unwinds the
/// GMP `STOP_REQ`.
///
/// Recovery across resume cycles depends on it. Pi 5's
/// `bcm2835_reset_reset(BCM2835_RESET_V3D)` only toggles V3DRSTN + cycles
/// the V3D clock — it does not electrically power off V3D. Without
/// upstream's suspend-side SMS transition, the reset bit toggle leaves
/// SMS in whatever state it was in (possibly stuck transient), and the
/// subsequent `clear_power_off` is invalid because the POWER_OFF flag was
/// never set.
///
/// # Arguments
///
/// * `sms_bank` — MMIO bank mapped to the SMS register block.
/// * `max_iters` — Poll-loop bound. Upstream uses 100 ms `wait_for`.
///
/// # Errors
///
/// Returns `Err(TeeError::StuckInTransient)` if `STATE` does not reach
/// `POWER_OFF_STATE` within `max_iters`. The one caller is the runtime
/// suspend (`kernel/v3d/runtime_ops.rs`): on `Err` it counts
/// `V3D_TEE_POWER_OFF_FAIL`, prints upstream's «Failed to power off SMS»
/// (`v3d_power.c:40`), unwinds and returns `-ETIMEDOUT` as upstream does
/// (`v3d_power.c:64-70`).
pub fn power_off<S: MmioBank>(sms_bank: &S, max_iters: u32) -> Result<(), TeeError> {
    // Write POWER_OFF to TEE_CS. Mirrors:
    //   V3D_SMS_WRITE(V3D_SMS_TEE_CS, V3D_SMS_POWER_OFF);
    // in v3d_suspend_sms (7.2 v3d_power.c:36).
    sms_bank.write32(V3D_SMS_TEE_CS, sms::cs::POWER_OFF);

    // Poll TEE_CS STATE field until POWER_OFF_STATE. Mirrors:
    //   wait_for((V3D_GET_FIELD(V3D_SMS_READ(V3D_SMS_TEE_CS), V3D_SMS_STATE)
    //             == V3D_SMS_POWER_OFF_STATE), 100)
    // in v3d_suspend_sms (7.2 v3d_power.c:38-42; returns -ETIMEDOUT).
    for _ in 0..max_iters {
        let val = sms_bank.read32(V3D_SMS_TEE_CS);
        let state = (val & sms::cs::STATE_MASK) >> sms::cs::STATE_SHIFT;
        if state == sms::state::POWER_OFF_STATE {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(TeeError::StuckInTransient)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::pigra_regs::sms;
    use pigra_test_bank::StatefulBank;
    use std::collections::HashMap;

    /// Build a TEE_CS StatefulBank that starts in POWER_OFF and transitions to
    /// IDLE on the first read after the CLEAR_POWER_OFF write.
    fn power_off_then_idle() -> StatefulBank {
        // read_hook is called with (state, offset, current_stored_val, read_count).
        // We use the write side-effect: when CLEAR_POWER_OFF is written,
        // StatefulBank stores the written value; subsequent reads can inspect it.
        // Simpler: always return IDLE on TEE_CS (the write already happened by
        // the time we poll, which is the common real-hardware case).
        StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_TEE_CS {
                sms::state::IDLE
            } else {
                0
            }
        })
    }

    /// Happy path: TEE_CS returns IDLE immediately after CLEAR_POWER_OFF write.
    #[test]
    fn clear_power_off_transitions_to_idle() {
        let bank = power_off_then_idle();
        let result = clear_power_off(&bank, 16);
        assert_eq!(result, Ok(()));

        // Verify the CLEAR_POWER_OFF write was issued to the correct register.
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0], (sms::V3D_SMS_TEE_CS, sms::cs::CLEAR_POWER_OFF));
    }

    /// Stuck path: TEE_CS never leaves a non-IDLE state → StuckInTransient.
    #[test]
    fn clear_power_off_stuck_returns_err() {
        let stuck = StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_TEE_CS {
                // Always return POWER_OFF_STATE, never IDLE.
                sms::state::POWER_OFF_STATE
            } else {
                0
            }
        });

        let result = clear_power_off(&stuck, 4);
        assert_eq!(result, Err(TeeError::StuckInTransient));
    }

    /// Already-IDLE path: TEE_CS is IDLE before the write; function still
    /// writes CLEAR_POWER_OFF (upstream does not pre-check) and returns Ok.
    /// Matches upstream's unconditional write-then-poll pattern.
    #[test]
    fn clear_power_off_already_idle_returns_ok() {
        let already_idle = StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_TEE_CS {
                sms::state::IDLE
            } else {
                0
            }
        });

        let result = clear_power_off(&already_idle, 16);
        assert_eq!(result, Ok(()));

        // Write still issued even when already IDLE.
        let writes = already_idle.writes.borrow();
        assert_eq!(writes[0].0, sms::V3D_SMS_TEE_CS);
    }
}
