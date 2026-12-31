// SPDX-License-Identifier: GPL-2.0-only
//! SMS reset — mirrors v3d_gem.c `v3d_reset_sms` (lines 114–127). V3D 7.x only.

use super::error::SmsError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::sms;

/// Mirror of `v3d_reset_sms`. Writes `STATE = RESET_REQUEST` into REE_CS, then
/// polls REE_CS until the state field leaves both transient values
/// (`ISOLATING_FOR_RESET`, `RESETTING`). `wait_for` is upstream's
/// `wait_for(COND, 100)` (:121-124, `super::wait`).
///
/// On Pi 5 (V3D 7.1) the C driver issues this unconditionally before
/// `v3d_reset_v3d`; on V3D < 71 the C driver short-circuits to a no-op, which
/// callers replicate by simply not calling this function.
pub fn reset<S: MmioBank>(
    sms_bank: &S,
    mut wait_for: impl FnMut(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), SmsError> {
    let cmd = sms::state::RESET_REQUEST << sms::cs::STATE_SHIFT;
    sms_bank.write32(sms::V3D_SMS_REE_CS, cmd);

    if wait_for(&mut || {
        let val = sms_bank.read32(sms::V3D_SMS_REE_CS);
        let state = (val & sms::cs::STATE_MASK) >> sms::cs::STATE_SHIFT;
        state != sms::state::ISOLATING_FOR_RESET && state != sms::state::RESETTING
    }) {
        Ok(())
    } else {
        Err(SmsError::ResetStuckInTransient)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::error::SmsError;
    use crate::pigra_regs::sms;
    use pigra_test_bank::{StatefulBank, looks};
    use std::cell::Cell;
    use std::collections::HashMap;
    use std::rc::Rc;

    /// Happy path: RESETTING for 2 reads, then IDLE on the 3rd.
    #[test]
    fn reset_resetting_then_idle() {
        let read_count = Rc::new(Cell::new(0u32));
        let read_count_hook = Rc::clone(&read_count);
        let bank = StatefulBank::new(HashMap::new(), move |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_REE_CS {
                let n = read_count_hook.get();
                read_count_hook.set(n + 1);
                if n < 2 {
                    sms::state::RESETTING
                } else {
                    sms::state::IDLE
                }
            } else {
                0
            }
        });

        let result = reset(&bank, looks(16));
        assert_eq!(result, Ok(()));

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(
            writes[0],
            (
                sms::V3D_SMS_REE_CS,
                sms::state::RESET_REQUEST << sms::cs::STATE_SHIFT
            )
        );

        assert!(read_count.get() >= 3);
    }

    /// Happy path: ISOLATING_FOR_RESET on first read, IDLE on second.
    #[test]
    fn reset_isolating_then_idle() {
        let read_count = Rc::new(Cell::new(0u32));
        let read_count_hook = Rc::clone(&read_count);
        let bank = StatefulBank::new(HashMap::new(), move |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_REE_CS {
                let n = read_count_hook.get();
                read_count_hook.set(n + 1);
                if n < 1 {
                    sms::state::ISOLATING_FOR_RESET
                } else {
                    sms::state::IDLE
                }
            } else {
                0
            }
        });

        let result = reset(&bank, looks(16));
        assert_eq!(result, Ok(()));
        assert!(read_count.get() >= 2);
    }

    /// Timeout: state stays RESETTING at every look.
    #[test]
    fn reset_timeout() {
        let read_count = Rc::new(Cell::new(0u32));
        let read_count_hook = Rc::clone(&read_count);
        let bank = StatefulBank::new(HashMap::new(), move |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_REE_CS {
                read_count_hook.set(read_count_hook.get() + 1);
                sms::state::RESETTING
            } else {
                0
            }
        });

        let result = reset(&bank, looks(4));
        assert_eq!(result, Err(SmsError::ResetStuckInTransient));
        assert!(read_count.get() >= 4);
    }

    /// Non-transient state (POWER_OFF_STATE) exits on the first read.
    #[test]
    fn reset_non_transient_exits_immediately() {
        let read_count = Rc::new(Cell::new(0u32));
        let read_count_hook = Rc::clone(&read_count);
        let bank = StatefulBank::new(HashMap::new(), move |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_REE_CS {
                read_count_hook.set(read_count_hook.get() + 1);
                sms::state::POWER_OFF_STATE
            } else {
                0
            }
        });

        let result = reset(&bank, looks(16));
        assert_eq!(result, Ok(()));
        assert_eq!(read_count.get(), 1);
    }
}
