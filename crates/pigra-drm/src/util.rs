// SPDX-License-Identifier: GPL-2.0-only
//! Poll helper of the test-only submit driver.

use crate::pigra_asm::MmioBank;

/// Polls `bank.read32(offset)` until `(value & bit) != 0` or `max_iters`
/// iterations have elapsed. Returns `Err(())` on timeout. Caller maps that
/// into a domain-specific error variant. Its sole caller is the test-only
/// `submit::submit_cl_sync`.
pub(crate) fn poll_set<B: MmioBank>(
    bank: &B,
    offset: usize,
    bit: u32,
    max_iters: u32,
) -> Result<(), ()> {
    for _ in 0..max_iters {
        if bank.read32(offset) & bit != 0 {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(())
}
