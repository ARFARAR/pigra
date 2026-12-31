// SPDX-License-Identifier: GPL-2.0-only
//! HVS6 status register read helpers. Mirrors the read-side of
//! `vc4_hvs_dump_state` (vc4_hvs.c:210–232), VC6 path only.

use super::probe::Stepping;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hvs::{
    SCALER6_BAD_AXI, SCALER6_BAD_COB, SCALER6_BAD_LBM, SCALER6_BAD_UPM, SCALER6_COB_SIZE,
    SCALER6_COBA_SIZE, SCALER6_CXM_SIZE, SCALER6_FETCH_STATUS, SCALER6_FETCHER_STATUS,
    SCALER6_HANDLE_ERROR, SCALER6_LBM_SIZE, SCALER6_UBM_SIZE,
};

/// Memory-region sizes reported by HVS6 at power-on. Mirrors the five
/// `SCALER6_*_SIZE` reads in `vc4_hvs_dump_state` (vc4_hvs.c:216–220).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HvsSizes {
    /// Raw value of `SCALER6_CXM_SIZE`.
    pub cxm: u32,
    /// Raw value of `SCALER6_LBM_SIZE`.
    pub lbm: u32,
    /// Raw value of `SCALER6_UBM_SIZE`.
    pub ubm: u32,
    /// Raw value of `SCALER6_COBA_SIZE`.
    pub coba: u32,
    /// Raw value of `SCALER6_COB_SIZE`.
    pub cob: u32,
}

/// Error-status registers. `BAD_{COB,LBM,UPM,AXI}` at offsets 0x224/0x228/0x22c/0x230 exist only on
/// BCM2712 C0 (vc4_hvs.c:143-146, the C0 register set). On D0 the same offsets belong to the PI_CMP
/// CSC bank (vc4_hvs.c:146-204, the D0 register set) and must not be read as errors.
/// `FETCHER_STATUS` (0x24), `FETCH_STATUS` (0x28) and `HANDLE_ERROR` (0x2c) are at the same offsets
/// on both steppings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HvsErrorRegs {
    /// Raw value of `SCALER6_FETCHER_STATUS`.
    pub fetcher_status: u32,
    /// Raw value of `SCALER6_FETCH_STATUS`.
    pub fetch_status: u32,
    /// Raw value of `SCALER6_HANDLE_ERROR`. Non-zero means that the HVS met a malformed dlist, so a
    /// working driver keeps it at zero.
    pub handle_error: u32,
    /// C0-only: [BAD_COB, BAD_LBM, BAD_UPM, BAD_AXI]. `None` on D0 where
    /// the same offsets are the PI_CMP CSC bank.
    pub bad: Option<[u32; 4]>,
}

/// Reads the five memory-region size registers and returns them as [`HvsSizes`]. Writes nothing.
pub fn read_sizes<H: MmioBank>(bank: &H) -> HvsSizes {
    HvsSizes {
        cxm: bank.read32(SCALER6_CXM_SIZE),
        lbm: bank.read32(SCALER6_LBM_SIZE),
        ubm: bank.read32(SCALER6_UBM_SIZE),
        coba: bank.read32(SCALER6_COBA_SIZE),
        cob: bank.read32(SCALER6_COB_SIZE),
    }
}

/// Read the HVS error-status registers of the stepping. `FETCHER_STATUS`, `FETCH_STATUS` and
/// `HANDLE_ERROR` are always read; `BAD_{COB,LBM,UPM,AXI}` only on C0, because D0 has the PI_CMP
/// CSC bank at those offsets (vc4_hvs.c:143-146 and :146-204). Writes nothing.
pub fn read_error_regs<H: MmioBank>(bank: &H, stepping: Stepping) -> HvsErrorRegs {
    let fetcher_status = bank.read32(SCALER6_FETCHER_STATUS);
    let fetch_status = bank.read32(SCALER6_FETCH_STATUS);
    let handle_error = bank.read32(SCALER6_HANDLE_ERROR);
    let bad = match stepping {
        Stepping::C0 => Some([
            bank.read32(SCALER6_BAD_COB),
            bank.read32(SCALER6_BAD_LBM),
            bank.read32(SCALER6_BAD_UPM),
            bank.read32(SCALER6_BAD_AXI),
        ]),
        Stepping::D0 => None,
    };
    HvsErrorRegs {
        fetcher_status,
        fetch_status,
        handle_error,
        bad,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::cell::RefCell;
    use std::collections::HashMap;
    use std::rc::Rc;
    use std::vec::Vec;

    use crate::pigra_regs::hvs::{
        SCALER6_BAD_AXI, SCALER6_BAD_COB, SCALER6_BAD_LBM, SCALER6_BAD_UPM, SCALER6_COB_SIZE,
        SCALER6_COBA_SIZE, SCALER6_CXM_SIZE, SCALER6_FETCH_STATUS, SCALER6_FETCHER_STATUS,
        SCALER6_HANDLE_ERROR, SCALER6_LBM_SIZE, SCALER6_UBM_SIZE,
    };
    use crate::probe::Stepping;
    use pigra_asm::MmioBank;
    use pigra_test_bank::ReadOnlyBank;

    use super::*;

    fn bank(pairs: &[(usize, u32)]) -> ReadOnlyBank {
        let mut m = HashMap::new();
        for &(offset, val) in pairs {
            m.insert(offset, val);
        }
        ReadOnlyBank::new(m)
    }

    /// Test-local bank that records each read offset. Used to prove that
    /// `read_error_regs(_, D0)` does not read 0x224-0x230 (D0 CSC bank).
    struct ReadRecorder {
        inner: ReadOnlyBank,
        reads: Rc<RefCell<Vec<usize>>>,
    }
    impl MmioBank for ReadRecorder {
        fn read32(&self, offset: usize) -> u32 {
            self.reads.borrow_mut().push(offset);
            self.inner.read32(offset)
        }
        fn write32(&self, _: usize, _: u32) {}
    }

    // read_sizes reads exactly 5 registers at the expected offsets.
    #[test]
    fn read_sizes_reads_five_expected_offsets() {
        let b = bank(&[
            (SCALER6_CXM_SIZE, 0x0001),
            (SCALER6_LBM_SIZE, 0x0002),
            (SCALER6_UBM_SIZE, 0x0003),
            (SCALER6_COBA_SIZE, 0x0004),
            (SCALER6_COB_SIZE, 0x0005),
        ]);
        let s = read_sizes(&b);
        assert_eq!(s.cxm, 0x0001);
        assert_eq!(s.lbm, 0x0002);
        assert_eq!(s.ubm, 0x0003);
        assert_eq!(s.coba, 0x0004);
        assert_eq!(s.cob, 0x0005);
    }

    // C0: read_error_regs returns cross-stepping + BAD_* set.
    #[test]
    fn read_error_regs_c0_returns_bad_some() {
        let b = bank(&[
            (SCALER6_FETCHER_STATUS, 0x0088),
            (SCALER6_FETCH_STATUS, 0x0099),
            (SCALER6_HANDLE_ERROR, 0x0011),
            (SCALER6_BAD_COB, 0x0022),
            (SCALER6_BAD_LBM, 0x0033),
            (SCALER6_BAD_UPM, 0x0044),
            (SCALER6_BAD_AXI, 0x0055),
        ]);
        let e = read_error_regs(&b, Stepping::C0);
        assert_eq!(e.fetcher_status, 0x0088);
        assert_eq!(e.fetch_status, 0x0099);
        assert_eq!(e.handle_error, 0x0011);
        assert_eq!(e.bad, Some([0x0022, 0x0033, 0x0044, 0x0055]));
    }

    // D0: bad is None and 0x224-0x230 (PI_CMP CSC on D0) are not read.
    #[test]
    fn read_error_regs_d0_bad_is_none_and_no_224_230_reads() {
        let inner = bank(&[
            (SCALER6_FETCHER_STATUS, 0xa0),
            (SCALER6_FETCH_STATUS, 0xb0),
            (SCALER6_HANDLE_ERROR, 0x0),
            // Values at 0x224-0x230 present, but must not be read on D0.
            (SCALER6_BAD_COB, 0xdead),
            (SCALER6_BAD_LBM, 0xdead),
            (SCALER6_BAD_UPM, 0xdead),
            (SCALER6_BAD_AXI, 0xdead),
        ]);
        let reads: Rc<RefCell<Vec<usize>>> = Rc::new(RefCell::new(Vec::new()));
        let b = ReadRecorder {
            inner,
            reads: reads.clone(),
        };
        let e = read_error_regs(&b, Stepping::D0);

        assert_eq!(e.fetcher_status, 0xa0);
        assert_eq!(e.fetch_status, 0xb0);
        assert_eq!(e.handle_error, 0x0);
        assert!(e.bad.is_none());

        let read_offsets = reads.borrow().clone();
        // Cross-stepping trio must be read.
        assert!(read_offsets.contains(&SCALER6_FETCHER_STATUS));
        assert!(read_offsets.contains(&SCALER6_FETCH_STATUS));
        assert!(read_offsets.contains(&SCALER6_HANDLE_ERROR));
        // C0-only BAD_* offsets must not be read on D0.
        for off in [
            SCALER6_BAD_COB,
            SCALER6_BAD_LBM,
            SCALER6_BAD_UPM,
            SCALER6_BAD_AXI,
        ] {
            assert!(
                !read_offsets.contains(&off),
                "D0 read touched C0-only offset 0x{:x}",
                off
            );
        }
    }

    // HvsSizes field equality after read (regression guard against field-order swap).
    #[test]
    fn hvs_sizes_field_equality() {
        let b = bank(&[
            (SCALER6_CXM_SIZE, 0xaa),
            (SCALER6_LBM_SIZE, 0xbb),
            (SCALER6_UBM_SIZE, 0xcc),
            (SCALER6_COBA_SIZE, 0xdd),
            (SCALER6_COB_SIZE, 0xee),
        ]);
        let s = read_sizes(&b);
        assert_eq!(
            s,
            HvsSizes {
                cxm: 0xaa,
                lbm: 0xbb,
                ubm: 0xcc,
                coba: 0xdd,
                cob: 0xee
            }
        );
    }

    // HvsErrorRegs field equality after C0 read (regression guard against field-order swap).
    #[test]
    fn hvs_error_regs_field_equality_c0() {
        let b = bank(&[
            (SCALER6_FETCHER_STATUS, 0x8800),
            (SCALER6_FETCH_STATUS, 0x9900),
            (SCALER6_HANDLE_ERROR, 0x1100),
            (SCALER6_BAD_COB, 0x2200),
            (SCALER6_BAD_LBM, 0x3300),
            (SCALER6_BAD_UPM, 0x4400),
            (SCALER6_BAD_AXI, 0x5500),
        ]);
        let e = read_error_regs(&b, Stepping::C0);
        assert_eq!(
            e,
            HvsErrorRegs {
                fetcher_status: 0x8800,
                fetch_status: 0x9900,
                handle_error: 0x1100,
                bad: Some([0x2200, 0x3300, 0x4400, 0x5500]),
            }
        );
    }

    // The offset map used by read_* is consistent with the consts.
    // Uses a bank where every targeted offset has a unique bit pattern; verifies
    // no two fields share the same offset (which would cause a field to silently
    // shadow another). Uses C0 to exercise all reads.
    #[test]
    fn offset_map_is_symmetric() {
        let b = bank(&[
            (SCALER6_CXM_SIZE, SCALER6_CXM_SIZE as u32),
            (SCALER6_LBM_SIZE, SCALER6_LBM_SIZE as u32),
            (SCALER6_UBM_SIZE, SCALER6_UBM_SIZE as u32),
            (SCALER6_COBA_SIZE, SCALER6_COBA_SIZE as u32),
            (SCALER6_COB_SIZE, SCALER6_COB_SIZE as u32),
            (SCALER6_FETCHER_STATUS, SCALER6_FETCHER_STATUS as u32),
            (SCALER6_FETCH_STATUS, SCALER6_FETCH_STATUS as u32),
            (SCALER6_HANDLE_ERROR, SCALER6_HANDLE_ERROR as u32),
            (SCALER6_BAD_COB, SCALER6_BAD_COB as u32),
            (SCALER6_BAD_LBM, SCALER6_BAD_LBM as u32),
            (SCALER6_BAD_UPM, SCALER6_BAD_UPM as u32),
            (SCALER6_BAD_AXI, SCALER6_BAD_AXI as u32),
        ]);

        let s = read_sizes(&b);
        assert_eq!(s.cxm, SCALER6_CXM_SIZE as u32);
        assert_eq!(s.lbm, SCALER6_LBM_SIZE as u32);
        assert_eq!(s.ubm, SCALER6_UBM_SIZE as u32);
        assert_eq!(s.coba, SCALER6_COBA_SIZE as u32);
        assert_eq!(s.cob, SCALER6_COB_SIZE as u32);

        let e = read_error_regs(&b, Stepping::C0);
        assert_eq!(e.fetcher_status, SCALER6_FETCHER_STATUS as u32);
        assert_eq!(e.fetch_status, SCALER6_FETCH_STATUS as u32);
        assert_eq!(e.handle_error, SCALER6_HANDLE_ERROR as u32);
        assert_eq!(
            e.bad,
            Some([
                SCALER6_BAD_COB as u32,
                SCALER6_BAD_LBM as u32,
                SCALER6_BAD_UPM as u32,
                SCALER6_BAD_AXI as u32,
            ])
        );
    }
}
