// SPDX-License-Identifier: GPL-2.0-only
//! HVS hardware init. Mirrors `vc6_hvs_hw_init` (vc4_hvs.c:2511–2566).
//!
//! `hw_init_basic` is the prologue (:2517–2524). `hw_init_full` adds the CSC matrices of the
//! stepping.

use crate::pigra_asm::{MmioBank, MmioBankRead};
use crate::pigra_regs::hvs::{SCALER6_CONTROL, control};

use super::probe::Stepping;

/// PF_LINES value the C driver hard-codes (`VC4_SET_FIELD(8, SCALER6_CONTROL_PF_LINES)`).
pub const DEFAULT_PF_LINES: u32 = 8;
/// MAX_REQS value the C driver hard-codes (`VC4_SET_FIELD(15, SCALER6_CONTROL_MAX_REQS)`).
pub const DEFAULT_MAX_REQS: u32 = 15;
/// Maximum-priority mask written to both `PRI_MAP0` and `PRI_MAP1`.
pub const MAX_PRIORITY_MASK: u32 = 0xffff_ffff;

/// Raise the HVS memory-arbiter priority to the maximum: only the `PRI_MAP` writes of the
/// `vc6_hvs_hw_init` prologue (vc4_hvs.c:2522–2524).
///
/// For the takeover of a picture the firmware left on (deviation DEV-96). `SCALER6_CONTROL` must
/// not be rewritten while the HVS scans out, but `PRI_MAP` only sets arbiter priorities and may be
/// written at any time. At priority 0 the plane fetch loses the DRAM arbitration when the HEVC
/// decoder is busy, which shows as short background flashes.
pub fn set_arbiter_priority_max<H: MmioBank>(hvs_bank: &H, stepping: Stepping) {
    // The two steppings have the registers at different offsets, upstream's `SCALER6(PRI_MAP0)`
    // macro (vc4_regs.h:824). On the D0 parts measured, the firmware leaves both maps at 0xffffffff
    // already.
    let (map0, map1) = match stepping {
        Stepping::C0 => (
            crate::pigra_regs::hvs::SCALER6_PRI_MAP0,
            crate::pigra_regs::hvs::SCALER6_PRI_MAP1,
        ),
        Stepping::D0 => (
            crate::pigra_regs::hvs::SCALER6D_PRI_MAP0,
            crate::pigra_regs::hvs::SCALER6D_PRI_MAP1,
        ),
    };
    hvs_bank.write32(map0, MAX_PRIORITY_MASK);
    hvs_bank.write32(map1, MAX_PRIORITY_MASK);
}

/// The `vc6_hvs_hw_init` prologue (vc4_hvs.c:2517–2524). Three writes: `SCALER6_CONTROL` enables
/// the HVS with PF_LINES=8 and MAX_REQS=15, then both `PRI_MAP*` registers get all ones (highest
/// arbiter priority), at the offsets of the stepping.
pub fn hw_init_basic<H: MmioBank>(hvs_bank: &H, stepping: Stepping) {
    hvs_bank.write32(
        SCALER6_CONTROL,
        control::HVS_EN | control::pf_lines(DEFAULT_PF_LINES) | control::max_reqs(DEFAULT_MAX_REQS),
    );
    set_arbiter_priority_max(hvs_bank, stepping);
}

/// Full HVS6 init: [`hw_init_basic`], then the CSC matrices of the stepping. Mirrors the whole of
/// `vc6_hvs_hw_init` (vc4_hvs.c:2511–2566).
pub fn hw_init_full<H: MmioBank>(bank: &H, stepping: Stepping) {
    hw_init_basic(bank, stepping);
    program_csc_matrices(bank, stepping);
}

/// The CSC half of `vc6_hvs_hw_init` alone: the
/// `if (hvs->vc4->gen == VC4_GEN_6_C) { ... } else { ... }` at vc4_hvs.c:2526-2564.
///
/// The mode set uses it. The firmware leaves the six plane CSC slots at zero, and an enabled YUV
/// plane would then scan out black. `SCALER6_CONTROL` (:2517-2520) is not written here, because the
/// HVS may already be scanning out (see [`set_arbiter_priority_max`]).
pub fn program_csc_matrices<H: MmioBank>(bank: &H, stepping: Stepping) {
    match stepping {
        Stepping::C0 => super::csc::program_csc_matrices_c0(bank),
        Stepping::D0 => super::csc::program_csc_matrices_d0(bank),
    }
}

/// Decoded fields of `SCALER6_CONTROL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlSnapshot {
    /// HVS enable (`control::HVS_EN`, bit 31).
    pub hvs_en: bool,
    /// Prefetch-FIFO lines field (`control::PF_LINES_MASK`, bits [22:18]).
    pub pf_lines: u8,
    /// Maximum outstanding AXI requests (`control::MAX_REQS_MASK`, bits [7:4]).
    pub max_reqs: u8,
    /// DSP1 output target selection (`control::DSP1_TARGET_MASK`, bits [13:12]).
    pub dsp1_target: u8,
}

/// Program `SCALER6_CONTROL.DSP1_TARGET`, the output mux of HVS channel 1
/// (`DSP1`). Read-modify-write of exactly that two-bit field; every other bit
/// of `SCALER6_CONTROL` is preserved, as upstream does.
///
/// Mirrors `vc6_hvs_pv_muxing_commit` (vc4_kms.c:350-396): the read at
/// vc4_kms.c:391 and the write at vc4_kms.c:392-394. `mux` is the
/// encoder-derived selector chosen at vc4_kms.c:375-389: `0` for
/// `VC4_ENCODER_TYPE_HDMI1` ([`control::DSP1_TARGET_HDMI1`]), `2` for
/// `VC4_ENCODER_TYPE_TXP1`.
///
/// Upstream runs this only for a CRTC whose `assigned_channel == 1`
/// (vc4_kms.c:370-371); enforcing that is the caller's job, as it is upstream's.
pub fn set_dsp1_target<H: MmioBank>(bank: &H, mux: u32) {
    // vc4_kms.c:391: read.
    let reg = bank.read32(SCALER6_CONTROL);
    // vc4_kms.c:392-394: clear the field, OR the new value in.
    bank.write32(
        SCALER6_CONTROL,
        (reg & !control::DSP1_TARGET_MASK) | control::dsp1_target(mux),
    );
}

/// Read `SCALER6_CONTROL` and decode its fields. Read-only.
///
/// Mirrors the register layout documented in vc4_regs.h:570-574.
pub fn read_control<H: MmioBankRead>(bank: &H) -> ControlSnapshot {
    decode_control(bank.read32(SCALER6_CONTROL))
}

/// Decode a raw `SCALER6_CONTROL` word (vc4_regs.h:569-574). Split from
/// [`read_control`] for the kernel `hvs_dump` debugfs reader, which reads the
/// register through `IoMem::try_read32` rather than an `MmioBank`.
pub fn decode_control(raw: u32) -> ControlSnapshot {
    ControlSnapshot {
        hvs_en: (raw & control::HVS_EN) != 0,
        pf_lines: ((raw & control::PF_LINES_MASK) >> control::PF_LINES_SHIFT) as u8,
        max_reqs: ((raw & control::MAX_REQS_MASK) >> control::MAX_REQS_SHIFT) as u8,
        dsp1_target: ((raw & control::DSP1_TARGET_MASK) >> control::DSP1_TARGET_SHIFT) as u8,
    }
}

#[cfg(test)]
mod tests {
    use pigra_test_bank::RecordingBank;

    use super::*;
    use crate::pigra_regs::hvs::control;

    #[test]
    fn hw_init_basic_writes_three_regs_in_order() {
        let bank = RecordingBank::new();
        hw_init_basic(&bank, Stepping::C0);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 3);

        let expected_control = control::HVS_EN
            | control::pf_lines(DEFAULT_PF_LINES)
            | control::max_reqs(DEFAULT_MAX_REQS);
        assert_eq!(writes[0], (SCALER6_CONTROL, expected_control));
        assert_eq!(
            writes[1],
            (crate::pigra_regs::hvs::SCALER6_PRI_MAP0, 0xffff_ffff)
        );
        assert_eq!(
            writes[2],
            (crate::pigra_regs::hvs::SCALER6_PRI_MAP1, 0xffff_ffff)
        );
    }

    #[test]
    fn hw_init_basic_d0_uses_d0_pri_map_offsets() {
        // The D0 stepping must use SCALER6D_PRI_MAP* (vc4_regs.h:712-713); on D0 the C0 offsets are
        // undocumented registers.
        let bank = RecordingBank::new();
        hw_init_basic(&bank, Stepping::D0);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 3);
        assert_eq!(
            writes[1],
            (crate::pigra_regs::hvs::SCALER6D_PRI_MAP0, 0xffff_ffff)
        );
        assert_eq!(
            writes[2],
            (crate::pigra_regs::hvs::SCALER6D_PRI_MAP1, 0xffff_ffff)
        );
    }

    // -----------------------------------------------------------------------
    // DSP1_TARGET is a read-modify-write of exactly two bits.
    // -----------------------------------------------------------------------
    #[test]
    fn set_dsp1_target_preserves_every_other_bit() {
        use pigra_test_bank::StatefulBank;
        extern crate std;
        use std::collections::HashMap;
        // As vc4 can leave it: channel 1 muxed to TXP1 (mux = 2)
        // with HVS_EN + PF_LINES + MAX_REQS already programmed.
        let seeded = control::HVS_EN
            | control::pf_lines(DEFAULT_PF_LINES)
            | control::max_reqs(DEFAULT_MAX_REQS)
            | control::dsp1_target(2);
        let mut state = HashMap::new();
        state.insert(SCALER6_CONTROL, seeded);
        let bank = StatefulBank::new(state, |_s, _off, cur, _idx| cur);
        set_dsp1_target(&bank, control::DSP1_TARGET_HDMI1);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].0, SCALER6_CONTROL);
        // Only the DSP1_TARGET field changed, and it now selects HDMI1.
        assert_eq!(writes[0].1, seeded & !control::DSP1_TARGET_MASK);
        assert_eq!(writes[0].1 & control::DSP1_TARGET_MASK, 0);
        assert_eq!(
            writes[0].1 & !control::DSP1_TARGET_MASK,
            seeded & !control::DSP1_TARGET_MASK
        );
    }

    #[test]
    fn set_dsp1_target_writes_txp1_selector_in_field() {
        let bank = RecordingBank::new();
        // Reads return 0, so the write is the bare field.
        set_dsp1_target(&bank, 2);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(
            writes[0],
            (SCALER6_CONTROL, 2 << control::DSP1_TARGET_SHIFT)
        );
    }

    // -----------------------------------------------------------------------
    // The CSC dispatcher must route by stepping.
    // -----------------------------------------------------------------------
    #[test]
    fn program_csc_matrices_routes_by_stepping() {
        let c0 = RecordingBank::new();
        program_csc_matrices(&c0, Stepping::C0);
        let d0 = RecordingBank::new();
        program_csc_matrices(&d0, Stepping::D0);

        let c0_writes = c0.writes.borrow();
        let d0_writes = d0.writes.borrow();
        assert!(!c0_writes.is_empty() && !d0_writes.is_empty());
        // No `SCALER6_CONTROL` write: this half must not touch the prologue.
        assert!(c0_writes.iter().all(|w| w.0 != SCALER6_CONTROL));
        assert!(d0_writes.iter().all(|w| w.0 != SCALER6_CONTROL));
        // The two steppings use disjoint register banks (CFC1 vs PI_CMP).
        assert_ne!(c0_writes[0].0, d0_writes[0].0);
    }

    // The raw decoder and the bank reader agree, and the prologue value decodes to
    // `hvs_en=1 pf_lines=8 max_reqs=15`.
    #[test]
    fn decode_control_of_upstream_prologue_is_the_gate_value() {
        let raw = control::HVS_EN
            | control::pf_lines(DEFAULT_PF_LINES)
            | control::max_reqs(DEFAULT_MAX_REQS);
        let snap = decode_control(raw);
        assert!(snap.hvs_en);
        assert_eq!(u32::from(snap.pf_lines), DEFAULT_PF_LINES);
        assert_eq!(u32::from(snap.max_reqs), DEFAULT_MAX_REQS);
        assert_eq!(snap.dsp1_target, 0);
    }

    // -----------------------------------------------------------------------
    // read_control on a zeroed bank: all-false / zero snapshot
    // -----------------------------------------------------------------------
    #[test]
    fn read_control_zeroed_bank_all_false() {
        use pigra_test_bank::ReadOnlyBank;
        use std::collections::HashMap;
        extern crate std;
        let bank = ReadOnlyBank::new(HashMap::new());
        let snap = read_control(&bank);
        assert_eq!(
            snap,
            ControlSnapshot {
                hvs_en: false,
                pf_lines: 0,
                max_reqs: 0,
                dsp1_target: 0
            }
        );
    }

    // -----------------------------------------------------------------------
    // read_control with all bits set: the largest value of each field
    // -----------------------------------------------------------------------
    #[test]
    fn read_control_all_bits_set_max_values() {
        use pigra_test_bank::ReadOnlyBank;
        use std::collections::HashMap;
        extern crate std;
        let mut m = HashMap::new();
        m.insert(SCALER6_CONTROL, 0xffff_ffffu32);
        let bank = ReadOnlyBank::new(m);
        let snap = read_control(&bank);
        assert!(snap.hvs_en);
        // PF_LINES_MASK = 0x1f << 18: 5-bit field, max = 0x1f = 31
        assert_eq!(snap.pf_lines, 0x1f);
        // MAX_REQS_MASK = 0xf << 4: 4-bit field, max = 0xf = 15
        assert_eq!(snap.max_reqs, 0xf);
        // DSP1_TARGET_MASK = 0x3 << 12: 2-bit field, max = 0x3 = 3
        assert_eq!(snap.dsp1_target, 0x3);
    }
}
