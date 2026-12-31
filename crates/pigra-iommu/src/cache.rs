// SPDX-License-Identifier: GPL-2.0-only
//! MMU shared cache (MMUC) flush — mirrors the register part of 7.4
//! `bcm2712_iommu_cache_flush` (bcm2712-iommu-cache.c:40-45), inside the lock
//! the kernel wrapper holds (:39). Single-register block: write `ENABLE|FLUSH`,
//! poll `FLUSHING` to clear. `max_iters` is upstream's
//! `readl_poll_timeout_atomic(…, 0, 50)` read count (pigra-regs `HW_POLL_ITERS`).

use super::error::IommuCacheError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::iommu::mmuc;

/// Flush the shared MMU cache. Returns `Err(FlushTimeout)` if `FLUSHING` does
/// not clear within `max_iters` reads.
pub fn flush<C: MmioBank + ?Sized>(cache_bank: &C, max_iters: u32) -> Result<(), IommuCacheError> {
    cache_bank.write32(mmuc::CONTROL, mmuc::control::ENABLE | mmuc::control::FLUSH);
    for _ in 0..max_iters {
        if cache_bank.read32(mmuc::CONTROL) & mmuc::control::FLUSHING == 0 {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err(IommuCacheError::FlushTimeout)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::iommu::mmuc;
    use pigra_test_bank::{RecordingBank, StatefulBank};
    use std::collections::HashMap;

    #[test]
    fn happy_path_clears_after_two_flushing_reads() {
        // Returns FLUSHING for first 2 reads, then 0.
        let bank = StatefulBank::new(HashMap::new(), |_, offset, _, idx| {
            if offset == mmuc::CONTROL && idx < 2 {
                mmuc::control::FLUSHING
            } else {
                0
            }
        });
        let result = flush(&bank, 16);
        assert_eq!(result, Ok(()));
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(
            writes[0],
            (mmuc::CONTROL, mmuc::control::ENABLE | mmuc::control::FLUSH)
        );
        assert!(bank.read_count() >= 3);
    }

    #[test]
    fn timeout_when_flushing_never_clears() {
        let bank = StatefulBank::new(HashMap::new(), |_, offset, _, _| {
            if offset == mmuc::CONTROL {
                mmuc::control::FLUSHING
            } else {
                0
            }
        });
        let result = flush(&bank, 4);
        assert_eq!(result, Err(IommuCacheError::FlushTimeout));
        assert!(bank.read_count() >= 4);
    }

    // Smoke-test that RecordingBank compiles in this module.
    #[test]
    fn recording_bank_returns_zero() {
        let bank = RecordingBank::new();
        assert_eq!(bank.read32(mmuc::CONTROL), 0);
    }
}
