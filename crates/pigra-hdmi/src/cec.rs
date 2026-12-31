// SPDX-License-Identifier: GPL-2.0-only
//! HDMI CEC register programming.
//!
//! Mirrors the register accesses of vc4_hdmi.c:
//!   - `vc4_hdmi_cec_update_clk_div`         :240-277
//!   - runtime-resume CEC block              :3228-3243
//!   - `vc4_cec_read_msg`                    :2561-2585
//!   - `vc4_cec_irq_handler_tx_bare_locked`  :2587-2610
//!   - `vc4_cec_irq_handler_rx_bare_locked`  :2624-2651
//!   - `vc4_hdmi_cec_enable`                 :2700-2765
//!   - `vc4_hdmi_cec_disable`                :2767-2801
//!   - `vc4_hdmi_cec_adap_log_addr`          :2811-2837
//!   - `vc4_hdmi_cec_adap_transmit`          :2839-2883
//!
//! BCM2712 routes CEC through the AON interrupt controller (`external_irq_controller = true`,
//! vc4_hdmi.c:3502, :3530; DT `interrupt-names = "cec-tx", "cec-rx", ...`, bcm2712.dtsi:483, :513),
//! one line per direction. The line gives the direction, so `vc4_cec_irq_handler`, which decodes
//! it from `HDMI_CEC_CPU_STATUS` and CNTRL_5 (:2665-2698), and every `HDMI_CEC_CPU_MASK_*` write
//! (:2756-2757, :2786-2787, :3238-3242) are for older chips and are not here.
//!
//! The caller does `drm_dev_enter/exit`, `hw_lock`, `pm_runtime_resume_and_get`/`put` around enable
//! and disable, the threaded halves of the interrupts (`drm_connector_hdmi_cec_received_msg`,
//! `drm_connector_hdmi_cec_transmit_done`) and `clk_get_rate(cec_clock)`.
//!
//! Bank: the `VC5_CEC_REG` region, DT `reg-names = "cec"` (index 7, bcm2712.dtsi:477, :507).

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::cec::{
    BITS_PER_BYTE, BYTES_PER_DATA_WORD, CEC_CLOCK_FREQ, CNTRL_1, CNTRL_2, CNTRL_3, CNTRL_4,
    CNTRL_5, LOG_ADDR_MASK, MAX_MSG_SIZE, RX_DATA_1, TX_DATA_1, USEC_PER_SEC, cntrl_1, cntrl_2,
    cntrl_3, cntrl_4, cntrl_5, timing_us,
};

use super::HdmiError;

/// "clock period in microseconds": `usecs = 1000000 / CEC_CLOCK_FREQ`
/// (vc4_hdmi.c:2704-2705) = 25.
const USECS: u32 = USEC_PER_SEC / CEC_CLOCK_FREQ as u32;

/// `(us / usecs) << FIELD_SHIFT` as upstream writes it (no mask,
/// vc4_hdmi.c:2733-2754). The `const` assertions below prove every count
/// fits its field, so the missing mask is never exercised.
const fn cnt(us: u32, mask: u32) -> u32 {
    (us / USECS) << mask.trailing_zeros()
}

const fn fits(us: u32, mask: u32) -> bool {
    cnt(us, mask) & !mask == 0 && (cnt(us, mask) >> mask.trailing_zeros()) == us / USECS
}

/// CNTRL_5 timing fields (vc4_hdmi.c:2733-2734).
const CNTRL_5_TIMING: u32 = cnt(timing_us::T_4700, cntrl_5::CNT_TO_4700_US_MASK)
    | cnt(timing_us::T_4500, cntrl_5::CNT_TO_4500_US_MASK);
/// CNTRL_2 (vc4_hdmi.c:2739-2744).
const CNTRL_2_WORD: u32 = cnt(timing_us::T_1500, cntrl_2::CNT_TO_1500_US_MASK)
    | cnt(timing_us::T_1300, cntrl_2::CNT_TO_1300_US_MASK)
    | cnt(timing_us::T_800, cntrl_2::CNT_TO_800_US_MASK)
    | cnt(timing_us::T_600, cntrl_2::CNT_TO_600_US_MASK)
    | cnt(timing_us::T_400, cntrl_2::CNT_TO_400_US_MASK);
/// CNTRL_3 (vc4_hdmi.c:2745-2749).
const CNTRL_3_WORD: u32 = cnt(timing_us::T_2750, cntrl_3::CNT_TO_2750_US_MASK)
    | cnt(timing_us::T_2400, cntrl_3::CNT_TO_2400_US_MASK)
    | cnt(timing_us::T_2050, cntrl_3::CNT_TO_2050_US_MASK)
    | cnt(timing_us::T_1700, cntrl_3::CNT_TO_1700_US_MASK);
/// CNTRL_4 (vc4_hdmi.c:2750-2754).
const CNTRL_4_WORD: u32 = cnt(timing_us::T_4300, cntrl_4::CNT_TO_4300_US_MASK)
    | cnt(timing_us::T_3900, cntrl_4::CNT_TO_3900_US_MASK)
    | cnt(timing_us::T_3600, cntrl_4::CNT_TO_3600_US_MASK)
    | cnt(timing_us::T_3500, cntrl_4::CNT_TO_3500_US_MASK);

const _: () = assert!(
    fits(timing_us::T_4700, cntrl_5::CNT_TO_4700_US_MASK)
        && fits(timing_us::T_4500, cntrl_5::CNT_TO_4500_US_MASK)
        && fits(timing_us::T_1500, cntrl_2::CNT_TO_1500_US_MASK)
        && fits(timing_us::T_1300, cntrl_2::CNT_TO_1300_US_MASK)
        && fits(timing_us::T_800, cntrl_2::CNT_TO_800_US_MASK)
        && fits(timing_us::T_600, cntrl_2::CNT_TO_600_US_MASK)
        && fits(timing_us::T_400, cntrl_2::CNT_TO_400_US_MASK)
        && fits(timing_us::T_2750, cntrl_3::CNT_TO_2750_US_MASK)
        && fits(timing_us::T_2400, cntrl_3::CNT_TO_2400_US_MASK)
        && fits(timing_us::T_2050, cntrl_3::CNT_TO_2050_US_MASK)
        && fits(timing_us::T_1700, cntrl_3::CNT_TO_1700_US_MASK)
        && fits(timing_us::T_4300, cntrl_4::CNT_TO_4300_US_MASK)
        && fits(timing_us::T_3900, cntrl_4::CNT_TO_3900_US_MASK)
        && fits(timing_us::T_3600, cntrl_4::CNT_TO_3600_US_MASK)
        && fits(timing_us::T_3500, cntrl_4::CNT_TO_3500_US_MASK)
);

/// Outcome of a transmit, as `vc4_cec_irq_handler_tx_bare_locked` latches it
/// in `cec_tx_ok` (vc4_hdmi.c:2605) and the thread reports it (:2528-2546: OK, or NACK after the
/// hardware's single retry).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CecTxStatus {
    /// `VC4_HDMI_CEC_TX_STATUS_GOOD` set: `CEC_TX_STATUS_OK`.
    Ok,
    /// Clear: `CEC_TX_STATUS_NACK`, nack count 2.
    Nack,
}

/// A received CEC message (`struct cec_msg` `len` + `msg[]`,
/// include/uapi/linux/cec.h:57-72). Bytes past `len` are what the RX words
/// held, exactly as upstream copies them (vc4_hdmi.c:2577-2584).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CecRxMsg {
    pub len: usize,
    pub msg: [u8; MAX_MSG_SIZE],
}

/// The CEC bit-clock divider `clk_cnt = cec_rate / CEC_CLOCK_FREQ` (vc4_hdmi.c:269), refused when
/// it is 0 or does not fit the 12-bit `DIV_CLK_CNT` field (deviation DEV-47; upstream shifts it in
/// unmasked, :270). On the Pi 5 `cec_rate` is `clk_27MHz` (bcm2712-rpi-5-b-base.dtsi:255, :261,
/// bcm2712.dtsi:757-762), which gives 675 and exactly 40 kHz.
pub fn clk_cnt(cec_rate_hz: u64) -> Result<u32, HdmiError> {
    let cnt = cec_rate_hz / CEC_CLOCK_FREQ;
    u32::try_from(cnt)
        .ok()
        .filter(|c| *c != 0 && c & !cntrl_1::DIV_CLK_CNT_MASK == 0)
        .ok_or(HdmiError::CecClockOutOfRange { hz: cec_rate_hz })
}

/// `vc4_hdmi_cec_update_clk_div` register RMW (vc4_hdmi.c:262-271). Upstream
/// calls it from runtime resume (:3236) and after every HSM rate change
/// (:1547).
pub fn update_clk_div<B: MmioBank>(cec: &B, cec_rate_hz: u64) -> Result<(), HdmiError> {
    let cnt = clk_cnt(cec_rate_hz)?;
    let value = cec.read32(CNTRL_1) & !cntrl_1::DIV_CLK_CNT_MASK; // vc4_hdmi.c:262-263
    cec.write32(CNTRL_1, value | cnt); // vc4_hdmi.c:270-271
    Ok(())
}

/// The CEC block of `vc4_hdmi_runtime_resume` (vc4_hdmi.c:3228-3243): set the
/// logical address to Unregistered (all-ones `ADDR`, :3230-3233), then
/// `vc4_hdmi_cec_update_clk_div` (:3236). The divider is computed first, so
/// an out-of-range rate writes nothing.
pub fn resume_init<B: MmioBank>(cec: &B, cec_rate_hz: u64) -> Result<(), HdmiError> {
    clk_cnt(cec_rate_hz)?;
    let value = cec.read32(CNTRL_1) | cntrl_1::ADDR_MASK; // vc4_hdmi.c:3230-3232
    cec.write32(CNTRL_1, value); // vc4_hdmi.c:3233
    update_clk_div(cec, cec_rate_hz)
}

/// `vc4_hdmi_cec_enable` register sequence (vc4_hdmi.c:2729-2754).
pub fn enable<B: MmioBank>(cec: &B) {
    let val = (cec.read32(CNTRL_5) // vc4_hdmi.c:2729
        & !(cntrl_5::TX_SW_RESET
            | cntrl_5::RX_SW_RESET
            | cntrl_5::CNT_TO_4700_US_MASK
            | cntrl_5::CNT_TO_4500_US_MASK))
        | CNTRL_5_TIMING; // vc4_hdmi.c:2730-2734
    cec.write32(CNTRL_5, val | cntrl_5::TX_SW_RESET | cntrl_5::RX_SW_RESET); // vc4_hdmi.c:2736-2737
    cec.write32(CNTRL_5, val); // vc4_hdmi.c:2738
    cec.write32(CNTRL_2, CNTRL_2_WORD); // vc4_hdmi.c:2739-2744
    cec.write32(CNTRL_3, CNTRL_3_WORD); // vc4_hdmi.c:2745-2749
    cec.write32(CNTRL_4, CNTRL_4_WORD); // vc4_hdmi.c:2750-2754
}

/// `vc4_hdmi_cec_disable` register write (vc4_hdmi.c:2789-2790): hold TX and
/// RX in software reset.
pub fn disable<B: MmioBank>(cec: &B) {
    let val = cec.read32(CNTRL_5) | cntrl_5::TX_SW_RESET | cntrl_5::RX_SW_RESET;
    cec.write32(CNTRL_5, val); // vc4_hdmi.c:2789-2790
}

/// `vc4_hdmi_cec_adap_log_addr` register RMW (vc4_hdmi.c:2828-2830).
pub fn set_log_addr<B: MmioBank>(cec: &B, log_addr: u8) {
    let val = (cec.read32(CNTRL_1) & !cntrl_1::ADDR_MASK)
        | (u32::from(log_addr & LOG_ADDR_MASK) << cntrl_1::ADDR_SHIFT);
    cec.write32(CNTRL_1, val); // vc4_hdmi.c:2828-2830
}

/// Data word `k` of a message: bytes `4k..4k+4`, little-endian
/// (vc4_hdmi.c:2864-2867).
fn pack_word(msg: &[u8; MAX_MSG_SIZE], k: usize) -> u32 {
    let i = k * BYTES_PER_DATA_WORD;
    (0..BYTES_PER_DATA_WORD).fold(0, |w, b| {
        w | (u32::from(msg[i + b]) << (BITS_PER_BYTE * b as u32))
    })
}

/// Number of data words the `for (i = 0; i < len; i += 4)` loops touch
/// (vc4_hdmi.c:2577, :2862): `ceil(len / 4)`.
fn data_words(len: usize) -> usize {
    len.div_ceil(BYTES_PER_DATA_WORD)
}

/// `vc4_hdmi_cec_adap_transmit` register sequence (vc4_hdmi.c:2852-2876):
/// fill `TX_DATA_1..`, drop `START_XMIT_BEGIN`, then write length - 1 with
/// `START_XMIT_BEGIN` set.
pub fn transmit<B: MmioBank>(
    cec: &B,
    msg: &[u8; MAX_MSG_SIZE],
    len: usize,
) -> Result<(), HdmiError> {
    if len == 0 || len > MAX_MSG_SIZE {
        return Err(HdmiError::CecMessageLengthInvalid { len });
    }
    for k in 0..data_words(len) {
        cec.write32(TX_DATA_1 + k * BYTES_PER_DATA_WORD, pack_word(msg, k)); // vc4_hdmi.c:2862-2867
    }
    let mut val = cec.read32(CNTRL_1) & !cntrl_1::START_XMIT_BEGIN; // vc4_hdmi.c:2869-2870
    cec.write32(CNTRL_1, val); // vc4_hdmi.c:2871
    // len - 1 <= 15 fits MESSAGE_LENGTH (4 bits) for len in 1..=16.
    val = (val & !cntrl_1::MESSAGE_LENGTH_MASK)
        | ((len as u32 - 1) << cntrl_1::MESSAGE_LENGTH_SHIFT)
        | cntrl_1::START_XMIT_BEGIN; // vc4_hdmi.c:2872-2874
    cec.write32(CNTRL_1, val); // vc4_hdmi.c:2876
    Ok(())
}

/// `vc4_cec_irq_handler_tx_bare_locked` (vc4_hdmi.c:2604-2607): latch the
/// status, clear `START_XMIT_BEGIN`.
pub fn irq_tx<B: MmioBank>(cec: &B) -> CecTxStatus {
    let cntrl1 = cec.read32(CNTRL_1); // vc4_hdmi.c:2604
    let status = if cntrl1 & cntrl_1::TX_STATUS_GOOD != 0 {
        CecTxStatus::Ok
    } else {
        CecTxStatus::Nack
    }; // vc4_hdmi.c:2605
    cec.write32(CNTRL_1, cntrl1 & !cntrl_1::START_XMIT_BEGIN); // vc4_hdmi.c:2606-2607
    status
}

/// `vc4_cec_irq_handler_rx_bare_locked` (vc4_hdmi.c:2635-2648) with
/// `vc4_cec_read_msg` (:2569-2584): `len = 1 + REC_WRD_CNT` (a 4-bit field,
/// so 1..=16 and the `len > 16` guard at :2572 is unreachable), copy
/// `ceil(len/4)` RX words, then pulse `CLEAR_RECEIVE_OFF`.
pub fn irq_rx<B: MmioBank>(cec: &B) -> CecRxMsg {
    let cntrl1 = cec.read32(CNTRL_1); // vc4_hdmi.c:2642
    let len = 1 + ((cntrl1 & cntrl_1::REC_WRD_CNT_MASK) >> cntrl_1::REC_WRD_CNT_SHIFT) as usize;
    let mut msg = [0u8; MAX_MSG_SIZE];
    for k in 0..data_words(len) {
        let val = cec.read32(RX_DATA_1 + k * BYTES_PER_DATA_WORD); // vc4_hdmi.c:2578
        let bytes = val.to_le_bytes(); // vc4_hdmi.c:2580-2583
        msg[k * BYTES_PER_DATA_WORD..(k + 1) * BYTES_PER_DATA_WORD].copy_from_slice(&bytes);
    }
    cec.write32(CNTRL_1, cntrl1 | cntrl_1::CLEAR_RECEIVE_OFF); // vc4_hdmi.c:2644-2645
    cec.write32(CNTRL_1, cntrl1 & !cntrl_1::CLEAR_RECEIVE_OFF); // vc4_hdmi.c:2646-2648
    CecRxMsg { len, msg }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::HashMap;
    use std::vec::Vec;

    use pigra_cref::{
        PigraCrefMmioWrite, pigra_cref_cec_enable_writes, pigra_cref_cec_log_addr_word,
        pigra_cref_cec_read_msg, pigra_cref_cec_transmit_writes, pigra_cref_cec_update_clk_div,
        pigra_cref_cec_usecs,
    };
    use pigra_regs::hdmi::cec::{CNTRL_1, CNTRL_5, RX_DATA_1, TX_DATA_1};
    use pigra_test_bank::StatefulBank;
    use proptest::prelude::*;

    use crate::HdmiError;
    use crate::cec::{
        CNTRL_2_WORD, CNTRL_3_WORD, CNTRL_4_WORD, CecTxStatus, USECS, clk_cnt, disable, enable,
        irq_rx, irq_tx, resume_init, set_log_addr, transmit, update_clk_div,
    };

    /// Pi 5 CEC clock: `clk_27MHz` (bcm2712.dtsi:757-762).
    const PI5_CEC_CLOCK: u64 = 27_000_000;
    const HSM_RATES: [u64; 6] = [
        120_000_000,
        149_985_000,
        187_481_250,
        299_970_000,
        374_962_500,
        599_940_000,
    ];

    fn bank(init: &[(usize, u32)]) -> StatefulBank {
        StatefulBank::new(
            init.iter().copied().collect::<HashMap<_, _>>(),
            |_, _, cur, _| cur,
        )
    }

    fn cref_trace(f: impl FnOnce(*mut PigraCrefMmioWrite, u32) -> u32) -> Vec<(usize, u32)> {
        let mut out = [PigraCrefMmioWrite {
            offset: 0,
            value: 0,
        }; 16];
        let n = f(out.as_mut_ptr(), out.len() as u32) as usize;
        out[..n]
            .iter()
            .map(|w| (w.offset as usize, w.value))
            .collect()
    }

    // ── clock divider ────────────────────────────────────────────────────────

    #[test]
    fn usecs_matches_cref() {
        assert_eq!(USECS, unsafe { pigra_cref_cec_usecs() });
        assert_eq!(USECS, 25);
    }

    #[test]
    fn pi5_divider_is_exactly_40khz() {
        assert_eq!(clk_cnt(PI5_CEC_CLOCK), Ok(675));
        assert_eq!(PI5_CEC_CLOCK % 675, 0);
        assert_eq!(PI5_CEC_CLOCK / 675, 40_000);
    }

    /// For every rate the driver can see whose count fits the field, the RMW word equals the C, and
    /// the tick `clk_cnt / rate` puts every programmed count inside its CEC-spec window
    /// (cec-pin.c:17-33): count·tick for each nominal and edge value against [min, max].
    #[test]
    fn divider_matches_cref_and_timings_stay_in_spec() {
        // (programmed us, spec min us, spec max us) — cec-pin.c:17-33.
        let windows: [(u32, u32, u32); 15] = [
            (4700, 4300, 4700),
            (4500, 4300, 4700),
            (4300, 4300, 4700),
            (3900, 3500, 3900),
            (3600, 3500, 3900),
            (3500, 3500, 3900),
            (2750, 2050, 2750),
            (2400, 2050, 2750),
            (2050, 2050, 2750),
            (1700, 1300, 1700),
            (1500, 1300, 1700),
            (1300, 1300, 1700),
            (800, 400, 800),
            (600, 400, 800),
            (400, 400, 800),
        ];
        let mut rates = std::vec![PI5_CEC_CLOCK];
        rates.extend_from_slice(&HSM_RATES[..2]); // <= 163.84 MHz: fits 12 bits
        for &rate in &rates {
            let cnt = clk_cnt(rate).unwrap();
            for cntrl1 in [0u32, 0xffff_ffff, 0x0000_f000] {
                let b = bank(&[(CNTRL_1, cntrl1)]);
                update_clk_div(&b, rate).unwrap();
                let c = unsafe { pigra_cref_cec_update_clk_div(cntrl1, rate) };
                assert_eq!(*b.writes.borrow(), std::vec![(CNTRL_1, c)], "rate={rate}");
            }
            // tick = cnt / rate seconds; programmed count k = us / 25.
            for (us, lo, hi) in windows {
                let k = u128::from(us / USECS);
                // actual_us = k * cnt * 1e6 / rate within [lo - 1%, hi + 1%]:
                // exact 40 kHz on the Pi 5; HSM-derived rates truncate the
                // divider, which only shortens the tick.
                let actual_x100 = k * u128::from(cnt) * 100_000_000 / u128::from(rate);
                assert!(
                    actual_x100 >= u128::from(lo) * 99 && actual_x100 <= u128::from(hi) * 101,
                    "rate={rate} us={us}: {actual_x100}/100"
                );
                if rate == PI5_CEC_CLOCK {
                    assert_eq!(actual_x100, u128::from(us) * 100);
                }
            }
        }
    }

    #[test]
    fn divider_refuses_what_would_corrupt_addr() {
        // 163.84 MHz / 40 kHz = 4096: first count that spills into ADDR.
        assert_eq!(clk_cnt(163_839_999), Ok(4095));
        assert_eq!(
            clk_cnt(163_840_000),
            Err(HdmiError::CecClockOutOfRange { hz: 163_840_000 })
        );
        // The C ORs bit 12 (ADDR) in.
        let c = unsafe { pigra_cref_cec_update_clk_div(0, 163_840_000) };
        assert_ne!(c & 0xf000, 0);
        for &hsm in &HSM_RATES[2..] {
            assert_eq!(clk_cnt(hsm), Err(HdmiError::CecClockOutOfRange { hz: hsm }));
        }
        assert_eq!(
            clk_cnt(39_999),
            Err(HdmiError::CecClockOutOfRange { hz: 39_999 })
        );
        let b = bank(&[(CNTRL_1, 0)]);
        assert!(resume_init(&b, 0).is_err());
        assert!(b.writes.borrow().is_empty());
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(20_000))]

        /// Whole valid rate domain [40 kHz, 163.84 MHz) × any prior CNTRL_1.
        #[test]
        fn divider_matches_cref_over_domain(rate in 40_000u64..163_840_000, cntrl1: u32) {
            let b = bank(&[(CNTRL_1, cntrl1)]);
            update_clk_div(&b, rate).unwrap();
            let c = unsafe { pigra_cref_cec_update_clk_div(cntrl1, rate) };
            prop_assert_eq!(b.writes.borrow().clone(), std::vec![(CNTRL_1, c)]);
        }
    }

    #[test]
    fn resume_init_sets_unregistered_then_divider() {
        let b = bank(&[(CNTRL_1, 0x0000_0123)]);
        resume_init(&b, PI5_CEC_CLOCK).unwrap();
        assert_eq!(
            *b.writes.borrow(),
            std::vec![(CNTRL_1, 0x0000_f123), (CNTRL_1, 0x0000_f000 | 675)]
        );
    }

    // ── enable / disable / log addr ──────────────────────────────────────────

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(4096))]

        #[test]
        fn enable_matches_cref(cntrl5: u32) {
            let b = bank(&[(CNTRL_5, cntrl5)]);
            enable(&b);
            let c = cref_trace(|o, cap| unsafe { pigra_cref_cec_enable_writes(cntrl5, o, cap) });
            prop_assert_eq!(b.writes.borrow().clone(), c);
        }

        #[test]
        fn log_addr_matches_cref(cntrl1: u32, la: u8) {
            let b = bank(&[(CNTRL_1, cntrl1)]);
            set_log_addr(&b, la);
            let c = unsafe { pigra_cref_cec_log_addr_word(cntrl1, la) };
            prop_assert_eq!(b.writes.borrow().clone(), std::vec![(CNTRL_1, c)]);
        }
    }

    #[test]
    fn enable_words_fixed_vector() {
        // 4700/25=188, 4500/25=180; 1500/25=60 ... (vc4_hdmi.c:2733-2754).
        assert_eq!(
            CNTRL_2_WORD,
            (60 << 24) | (52 << 17) | (32 << 11) | (24 << 5) | 16
        );
        assert_eq!(CNTRL_3_WORD, (110 << 24) | (96 << 16) | (82 << 8) | 68);
        assert_eq!(CNTRL_4_WORD, (172 << 24) | (156 << 16) | (144 << 8) | 140);
    }

    #[test]
    fn disable_sets_both_resets_only() {
        let b = bank(&[(CNTRL_5, 0x0000_1234)]);
        disable(&b);
        assert_eq!(*b.writes.borrow(), std::vec![(CNTRL_5, 0x0c00_1234)]);
    }

    // ── transmit / receive ───────────────────────────────────────────────────

    fn tx_then_rx(msg: [u8; 16], len: usize, cntrl1: u32) -> (Vec<(usize, u32)>, [u8; 16], usize) {
        let b = bank(&[(CNTRL_1, cntrl1)]);
        transmit(&b, &msg, len).unwrap();
        let tx = b.writes.borrow().clone();
        // Loop back: TX words become RX words, REC_WRD_CNT = len - 1.
        let mut init: Vec<(usize, u32)> = tx
            .iter()
            .filter(|(off, _)| (TX_DATA_1..TX_DATA_1 + 16).contains(off))
            .map(|(off, v)| (off - TX_DATA_1 + RX_DATA_1, *v))
            .collect();
        init.push((CNTRL_1, ((len as u32 - 1) << 24) | cntrl1));
        let rb = bank(&init);
        let rx = irq_rx(&rb);
        (tx, rx.msg, rx.len)
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(8192))]

        /// Round trip over every length 1..=16 with random bytes, and the
        /// transmit write trace equals the C.
        #[test]
        fn transmit_receive_round_trip(msg: [u8; 16], len in 1usize..=16, cntrl1: u32) {
            let (tx, rx, rx_len) = tx_then_rx(msg, len, cntrl1 & !0x0f00_0000);
            prop_assert_eq!(rx_len, len);
            prop_assert_eq!(&rx[..len], &msg[..len]);
            let c = cref_trace(|o, cap| unsafe {
                pigra_cref_cec_transmit_writes(msg.as_ptr(), len as u32, cntrl1 & !0x0f00_0000, o, cap)
            });
            prop_assert_eq!(tx, c);
        }

        /// The RX decode equals `vc4_cec_read_msg` for every CNTRL_1 and RX words.
        #[test]
        fn read_msg_matches_cref(cntrl1: u32, words: [u32; 4]) {
            let mut init: Vec<(usize, u32)> =
                (0..4).map(|k| (RX_DATA_1 + 4 * k, words[k])).collect();
            init.push((CNTRL_1, cntrl1));
            let rx = irq_rx(&bank(&init));
            let mut cmsg = [0u8; 16];
            let clen = unsafe { pigra_cref_cec_read_msg(cntrl1, words.as_ptr(), cmsg.as_mut_ptr()) };
            prop_assert_eq!(rx.len, clen as usize);
            prop_assert_eq!(rx.msg, cmsg);
        }
    }

    #[test]
    fn rx_len_is_always_1_to_16() {
        for cnt in 0u32..16 {
            let rx = irq_rx(&bank(&[(CNTRL_1, cnt << 24)]));
            assert_eq!(rx.len, cnt as usize + 1);
        }
    }

    #[test]
    fn transmit_fixed_vector() {
        // <Standby> broadcast from TV: header 0x0f, opcode 0x36.
        let mut msg = [0u8; 16];
        msg[0] = 0x0f;
        msg[1] = 0x36;
        let b = bank(&[(CNTRL_1, 0x0010_f2a3)]);
        transmit(&b, &msg, 2).unwrap();
        assert_eq!(
            *b.writes.borrow(),
            std::vec![
                (TX_DATA_1, 0x0000_360f),
                (CNTRL_1, 0x0000_f2a3),
                (CNTRL_1, 0x0011_f2a3),
            ]
        );
    }

    #[test]
    fn transmit_rejects_bad_len_without_writing() {
        for len in [0usize, 17] {
            let b = bank(&[]);
            assert_eq!(
                transmit(&b, &[0; 16], len),
                Err(HdmiError::CecMessageLengthInvalid { len })
            );
            assert!(b.writes.borrow().is_empty());
        }
    }

    #[test]
    fn irq_rx_pulses_clear_receive_off() {
        let b = bank(&[(CNTRL_1, 0x0120_0000)]);
        irq_rx(&b);
        assert_eq!(
            *b.writes.borrow(),
            std::vec![(CNTRL_1, 0x0120_0000), (CNTRL_1, 0x0100_0000)]
        );
    }

    #[test]
    fn irq_tx_decodes_status_and_clears_start() {
        let ok = bank(&[(CNTRL_1, 0x4010_0000)]);
        assert_eq!(irq_tx(&ok), CecTxStatus::Ok);
        assert_eq!(*ok.writes.borrow(), std::vec![(CNTRL_1, 0x4000_0000)]);
        let nack = bank(&[(CNTRL_1, 0x0010_0000)]);
        assert_eq!(irq_tx(&nack), CecTxStatus::Nack);
        assert_eq!(*nack.writes.borrow(), std::vec![(CNTRL_1, 0)]);
    }
}
