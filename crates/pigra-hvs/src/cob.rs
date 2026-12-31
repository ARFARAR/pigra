// SPDX-License-Identifier: GPL-2.0-only
//! Composite Output Buffer (COB) layout for Pi 5 (VC6). Mirrors the `VC4_GEN_6_C | VC4_GEN_6_D` arm
//! of `vc4_hvs_cob_init` (vc4_hvs.c:2633-2657). Channel 2 is at the bottom with one line of 3840
//! pixels; channels 1 and 0 sit above it with 4 lines each.

use super::probe::Stepping;
use crate::pigra_asm::{MmioBank, MmioBankRead};
use crate::pigra_regs::hvs::{cob, scaler6_dispx_cob_c0, scaler6_dispx_cob_d0};

/// Pixel width of one COB line on Pi 5. Mirrors `VC6_COB_LINE_WIDTH = 3840`.
pub const COB_LINE_WIDTH: u32 = 3840;
/// Number of COB lines per display channel (channels 0 and 1). Mirrors `VC6_COB_NUM_LINES = 4`.
pub const COB_NUM_LINES: u32 = 4;
/// Inter-channel guard pixels. Mirrors the `top + 16` padding the C code uses.
pub const COB_GUARD_PIXELS: u32 = 16;
/// Channel 2 receives a single line: top = `COB_LINE_WIDTH` (mirrors C `top = 3840`).
pub const COB_CHANNEL_2_TOP: u32 = COB_LINE_WIDTH;

/// Stepping-dispatched `SCALER6_DISPX_COB(x)` offset.
#[inline]
const fn scaler6_dispx_cob(stepping: Stepping, channel: usize) -> usize {
    match stepping {
        Stepping::C0 => scaler6_dispx_cob_c0(channel),
        Stepping::D0 => scaler6_dispx_cob_d0(channel),
    }
}

/// Mirror of the VC6 branch of `vc4_hvs_cob_init`. Programs `SCALER6_DISPX_COB`
/// for channels 2, 1, 0 in that order, as the C code does. The
/// `stepping` argument selects the C0 (0x40 stride 0x20) vs D0
/// (0x114 stride 0x40) register layout (vc4_regs.h:617-620).
pub fn configure_pi5_3_channel<H: MmioBank>(hvs_bank: &H, stepping: Stepping) {
    let mut top = COB_CHANNEL_2_TOP;
    let mut base: u32 = 0;
    hvs_bank.write32(scaler6_dispx_cob(stepping, 2), cob::pack(top, base));

    base = top + COB_GUARD_PIXELS;
    top += COB_LINE_WIDTH * COB_NUM_LINES;
    hvs_bank.write32(scaler6_dispx_cob(stepping, 1), cob::pack(top, base));

    base = top + COB_GUARD_PIXELS;
    top += COB_LINE_WIDTH * COB_NUM_LINES;
    hvs_bank.write32(scaler6_dispx_cob(stepping, 0), cob::pack(top, base));
}

/// Decoded fields of one `SCALER6_DISPX_COB` register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CobSnapshot {
    /// Base pixel offset of the channel's COB partition (`cob::BASE_MASK`, bits [15:0]).
    pub base_offset_px: u16,
    /// Top pixel offset of the channel's COB partition (`cob::TOP_MASK`, bits [31:16]).
    pub top_offset_px: u16,
}

/// Read all 3 channels' `SCALER6_DISPX_COB` registers and decode the partitions.
///
/// `stepping` selects the C0 vs D0 register layout. Returns `[ch0, ch1, ch2]`.
pub fn read_cob_partitions<H: MmioBankRead>(bank: &H, stepping: Stepping) -> [CobSnapshot; 3] {
    let mut out = [CobSnapshot {
        base_offset_px: 0,
        top_offset_px: 0,
    }; 3];
    for (ch, entry) in out.iter_mut().enumerate() {
        let raw = bank.read32(scaler6_dispx_cob(stepping, ch));
        *entry = CobSnapshot {
            base_offset_px: ((raw & cob::BASE_MASK) >> cob::BASE_SHIFT) as u16,
            top_offset_px: ((raw & cob::TOP_MASK) >> cob::TOP_SHIFT) as u16,
        };
    }
    out
}

#[cfg(test)]
mod tests {
    use pigra_test_bank::RecordingBank;

    use super::*;

    #[test]
    fn three_channel_cob_layout_matches_c_arithmetic_d0() {
        let bank = RecordingBank::new();
        configure_pi5_3_channel(&bank, Stepping::D0);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 3);

        // Channel 2: top=3840, base=0.
        let ch2_val = cob::pack(3840, 0);
        assert_eq!(writes[0], (scaler6_dispx_cob_d0(2), ch2_val));
        // Verify the packed value: (3840 << 16) | 0 = 0x0F00_0000.
        assert_eq!(ch2_val, 0x0F00_0000);

        // Channel 1: base=3840+16=3856, top=3840+3840*4=19200.
        let ch1_val = cob::pack(19200, 3856);
        assert_eq!(writes[1], (scaler6_dispx_cob_d0(1), ch1_val));
        // Verify: (19200 << 16) | 3856 = 0x4B00_0F10.
        assert_eq!(ch1_val, 0x4B00_0F10);

        // Channel 0: base=19200+16=19216, top=19200+3840*4=34560.
        let ch0_val = cob::pack(34560, 19216);
        assert_eq!(writes[2], (scaler6_dispx_cob_d0(0), ch0_val));
        // Verify: (34560 << 16) | 19216 = 0x8700_4B10.
        assert_eq!(ch0_val, 0x8700_4B10);
    }

    #[test]
    fn three_channel_cob_layout_matches_c_arithmetic_c0() {
        let bank = RecordingBank::new();
        configure_pi5_3_channel(&bank, Stepping::C0);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 3);
        // Packed values are identical to D0; only the register offsets differ.
        assert_eq!(writes[0], (scaler6_dispx_cob_c0(2), cob::pack(3840, 0)));
        assert_eq!(writes[1], (scaler6_dispx_cob_c0(1), cob::pack(19200, 3856)));
        assert_eq!(
            writes[2],
            (scaler6_dispx_cob_c0(0), cob::pack(34560, 19216))
        );
    }

    #[test]
    fn scaler6_dispx_cob_offsets_c0() {
        // vc4_regs.h:617: SCALER6_DISP0_COB = 0x40, stride = 0x20.
        assert_eq!(scaler6_dispx_cob_c0(0), 0x40);
        assert_eq!(scaler6_dispx_cob_c0(1), 0x60);
        assert_eq!(scaler6_dispx_cob_c0(2), 0x80);
    }

    #[test]
    fn scaler6_dispx_cob_offsets_d0() {
        // vc4_regs.h:742/745/756: SCALER6D_DISP{0,1,2}_COB.
        assert_eq!(scaler6_dispx_cob_d0(0), 0x114);
        assert_eq!(scaler6_dispx_cob_d0(1), 0x154);
        assert_eq!(scaler6_dispx_cob_d0(2), 0x194);
    }

    // -----------------------------------------------------------------------
    // read_cob_partitions round-trips what configure_pi5_3_channel wrote.
    // configure_pi5_3_channel writes ch2, ch1, ch0; read_cob_partitions returns [ch0, ch1, ch2].
    // -----------------------------------------------------------------------
    #[test]
    fn read_cob_partitions_roundtrip_after_configure_d0() {
        use pigra_test_bank::StatefulBank;
        use std::collections::HashMap;
        extern crate std;
        // Start with an empty bank; configure_pi5_3_channel fills ch0/1/2.
        let bank = StatefulBank::new(HashMap::new(), |state, offset, _cur, _idx| {
            *state.get(&offset).unwrap_or(&0)
        });
        configure_pi5_3_channel(&bank, Stepping::D0);
        let cobs = read_cob_partitions(&bank, Stepping::D0);

        // ch0: base=19216, top=34560
        assert_eq!(cobs[0].base_offset_px, 19216);
        assert_eq!(cobs[0].top_offset_px, 34560);
        // ch1: base=3856, top=19200
        assert_eq!(cobs[1].base_offset_px, 3856);
        assert_eq!(cobs[1].top_offset_px, 19200);
        // ch2: base=0, top=3840
        assert_eq!(cobs[2].base_offset_px, 0);
        assert_eq!(cobs[2].top_offset_px, 3840);
    }
}
