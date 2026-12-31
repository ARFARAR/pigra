// SPDX-License-Identifier: GPL-2.0-only
//! The register half of bringing the decoder up, from 7.4 `hevc_d_hw.c`:
//! `check_version` (`:398-409`) and the interrupt enable that ends
//! `hevc_d_hw_power_on` (`:342-352`). Both need the clock on. The clock, its
//! minimum rate and the firmware's rate query are the kernel wrapper's.

use super::error::HevcError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::{V3D_ARGON_HW_VERSION, intc, phase1};

/// HW-derived identification for a probed Argon decoder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HevcInfo {
    /// `RPI_VERSION` register value.
    pub version: u32,
}

/// Mirror of `check_version` (`hevc_d_hw.c:399-409`): `RPI_VERSION` must read
/// `V3D_ARGON_HW_VERSION` (`0x202`).
pub fn check_version<H: MmioBank>(hevc_bank: &H) -> Result<HevcInfo, HevcError> {
    let version = hevc_bank.read32(phase1::RPI_VERSION);
    if version != V3D_ARGON_HW_VERSION {
        return Err(HevcError::UnexpectedHardwareVersion {
            found: version,
            expected: V3D_ARGON_HW_VERSION,
        });
    }
    Ok(HevcInfo { version })
}

/// Mirror of the ICTRL sequence of `hevc_d_hw_power_on`
/// (`hevc_d_hw.c:349-352`): enable ACTIVE1 and ACTIVE2, read back, write the
/// read-back to acknowledge what was pending. In this order, because the block
/// sets the status bits only once the interrupts are enabled (`:344-347`).
/// Call it only when no job is running: it would acknowledge that job's
/// completion.
pub fn enable_irqs<I: MmioBank>(intc_bank: &I) {
    intc_bank.write32(
        intc::ARG_IC_ICTRL,
        intc::ictrl::ACTIVE1_EN | intc::ictrl::ACTIVE2_EN,
    ); // hevc_d_hw.c:349-350
    let pending = intc_bank.read32(intc::ARG_IC_ICTRL); // :351
    intc_bank.write32(intc::ARG_IC_ICTRL, pending); // :352
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::argon::{intc::ARG_IC_ICTRL, intc::ictrl, phase1::RPI_VERSION};
    use pigra_test_bank::{ReadOnlyBank, StatefulBank};
    use std::collections::HashMap;

    fn versioned(version: u32) -> ReadOnlyBank {
        ReadOnlyBank::new(HashMap::from([(RPI_VERSION, version)]))
    }

    #[test]
    fn check_version_accepts_only_0x202() {
        assert_eq!(
            check_version(&versioned(0x202)),
            Ok(HevcInfo { version: 0x202 })
        );
        for found in [0, 0x201, 0x203, u32::MAX] {
            assert_eq!(
                check_version(&versioned(found)),
                Err(HevcError::UnexpectedHardwareVersion {
                    found,
                    expected: 0x202
                })
            );
        }
    }

    #[test]
    fn enable_irqs_enables_then_acknowledges_what_was_pending() {
        let pending =
            ictrl::ACTIVE1_INT | ictrl::ACTIVE2_INT | ictrl::ACTIVE1_EN | ictrl::ACTIVE2_EN;
        let intc_bank = StatefulBank::new(HashMap::new(), move |_, _, _, _| pending);

        enable_irqs(&intc_bank);

        assert_eq!(
            *intc_bank.writes.borrow(),
            [
                (ARG_IC_ICTRL, ictrl::ACTIVE1_EN | ictrl::ACTIVE2_EN),
                (ARG_IC_ICTRL, pending)
            ]
        );
    }
}
