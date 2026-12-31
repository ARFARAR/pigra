// SPDX-License-Identifier: GPL-2.0-only
//! HVS stepping detection. Mirrors the `SCALER6_VERSION` read in
//! `vc4_hvs_bind` (vc4_hvs.c:2680-2687). The C driver only checks
//! the D0 case explicitly; everything else is treated as C0.

use crate::pigra_asm::MmioBankRead;
use crate::pigra_regs::hvs::{SCALER6_VERSION, version};

/// BCM2712 HVS stepping. Pi 5 ships in two flavours: C0 (initial silicon)
/// and D0 (later silicon with different CSC programming layout).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stepping {
    /// Initial silicon (BCM2712 C0). `SCALER6_VERSION` low byte = 0x53.
    C0,
    /// Later silicon (BCM2712 D0). `SCALER6_VERSION` low byte = 0x54.
    D0,
}

/// Reads `SCALER6_VERSION` and decodes the chip stepping. The C driver
/// compares only the field-masked low byte against `SCALER6_VERSION_D0 = 0x54`;
/// anything else is taken as C0, here too.
pub fn detect_stepping<H: MmioBankRead>(hvs_bank: &H) -> Stepping {
    let v = hvs_bank.read32(SCALER6_VERSION) & version::FIELD_MASK;
    if v == version::D0 {
        Stepping::D0
    } else {
        Stepping::C0
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;

    use pigra_test_bank::ReadOnlyBank;

    use super::*;

    fn bank_with(offset: usize, val: u32) -> ReadOnlyBank {
        let mut m = HashMap::new();
        m.insert(offset, val);
        ReadOnlyBank::new(m)
    }

    #[test]
    fn d0_detection() {
        let bank = bank_with(SCALER6_VERSION, 0x54);
        assert_eq!(detect_stepping(&bank), Stepping::D0);
    }

    #[test]
    fn c0_default_zero() {
        let bank = bank_with(SCALER6_VERSION, 0x00);
        assert_eq!(detect_stepping(&bank), Stepping::C0);
    }

    #[test]
    fn c0_for_non_d0_value() {
        let bank = bank_with(SCALER6_VERSION, 0x12);
        assert_eq!(detect_stepping(&bank), Stepping::C0);
    }

    #[test]
    fn field_mask_trims_high_bits() {
        // High bits above byte 0 must be masked away; low byte 0x54 is D0.
        let bank = bank_with(SCALER6_VERSION, 0xffff_ff54);
        assert_eq!(detect_stepping(&bank), Stepping::D0);
    }
}
