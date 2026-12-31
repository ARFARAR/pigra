// SPDX-License-Identifier: GPL-2.0-only
//! Argon HEVC/H.264/VP9 decoder registers (BCM2712 / Raspberry Pi 5).
//! Mirrors `drivers/media/platform/raspberrypi/hevc_dec/hevc_d_hw.h`.
//!
//! Two MMIO banks: HEVC core (offsets in `phase1` / `phase2` / `refregs`) and
//! the separate INTC bank (offsets in `intc`). All non-trivial buffer addresses
//! are written in 64-byte units, see [`vc_addr`] and [`vc_len`].

/// Hardware version reported in `RPI_VERSION`. Mirrors the `0x202` constant
/// hard-coded in `check_version`.
pub const V3D_ARGON_HW_VERSION: u32 = 0x202;

/// Shift applied to physical addresses when written to Argon registers
/// (addresses are in 64-byte units). Mirrors `apb_write_vc_addr`'s `>> 6`.
pub const V3D_ARGON_VC_ADDR_SHIFT: u32 = 6;

/// Convert a byte address to the value Argon expects. Mirrors
/// `apb_write_vc_addr`. Truncates to 32 bits: the caller must ensure the address
/// fits the 38-bit space (32 register bits + 6-bit shift).
pub const fn vc_addr(addr: u64) -> u32 {
    (addr >> V3D_ARGON_VC_ADDR_SHIFT) as u32
}

/// Convert a byte length to the value Argon expects (round up to 64-byte
/// units). Mirrors `apb_write_vc_len`.
pub const fn vc_len(len: u32) -> u32 {
    (len + 63) >> V3D_ARGON_VC_ADDR_SHIFT
}

/// Phase 1 (per-slice) register offsets, relative to the HEVC bank base.
/// Mirrors hevc_d_hw.h:25-54.
pub mod phase1 {
    /// SPS word 0.
    pub const RPI_SPS0: usize = 0;
    /// SPS word 1.
    pub const RPI_SPS1: usize = 4;
    /// PPS register.
    pub const RPI_PPS: usize = 8;
    /// Slice header register.
    pub const RPI_SLICE: usize = 12;
    /// Tile start coordinates.
    pub const RPI_TILESTART: usize = 16;
    /// Tile end coordinates.
    pub const RPI_TILEEND: usize = 20;
    /// Slice start.
    pub const RPI_SLICESTART: usize = 24;
    /// Decode mode flags.
    pub const RPI_MODE: usize = 28;
    /// Left-context word 0.
    pub const RPI_LEFT0: usize = 32;
    /// Left-context word 1.
    pub const RPI_LEFT1: usize = 36;
    /// Left-context word 2.
    pub const RPI_LEFT2: usize = 40;
    /// Left-context word 3.
    pub const RPI_LEFT3: usize = 44;
    /// Quantisation parameter.
    pub const RPI_QP: usize = 48;
    /// Largest SliceQpY before the bit-depth offset: the `51` of
    /// `clamp(sps_qp_bd_offset + slice_qp, 0, sps_qp_bd_offset + 51)`
    /// (hevc_d_h265.c:935-936; H.265 7.4.7.1).
    pub const QP_Y_MAX: i32 = 51;
    /// `QpBdOffsetY = 6 * bit_depth_luma_minus8` (hevc_d_h265.c:932-933;
    /// H.265 7-5).
    pub const QP_BD_OFFSET_PER_BIT: i32 = 6;
    /// Cap on both log2 weight denominators of a slice-message weight
    /// triple: `min(luma_log2_weight_denom, 7)` and `clamp(..., 0, 7)`
    /// (hevc_d_h265.c:745-748; H.265 7.4.7.3 range 0..=7).
    pub const MAX_LOG2_WEIGHT_DENOM: u8 = 7;
    /// Phase 1 control / kick register.
    pub const RPI_CONTROL: usize = 52;
    /// Phase 1 status register.
    pub const RPI_STATUS: usize = 56;
    /// Hardware version register.
    pub const RPI_VERSION: usize = 60;
    /// Bitstream-FIFO base address (in 64-byte units).
    pub const RPI_BFBASE: usize = 64;
    /// Bitstream-FIFO number of entries.
    pub const RPI_BFNUM: usize = 68;
    /// Bitstream-FIFO control.
    pub const RPI_BFCONTROL: usize = 72;
    /// Bitstream-FIFO status.
    pub const RPI_BFSTATUS: usize = 76;

    /// `RPI_BFCONTROL` bit layout: emulation-prevention and stop-bit fields.
    pub mod bfcontrol {
        /// RPI_BFCONTROL bit layout: set to 1 when the V4L2 stream carries
        /// emulation-prevention bytes (always true for V4L2 HEVC).
        pub const RPI_USE_EMU: u32 = 1;
        /// RPI_BFCONTROL bit layout: bit 7 is the stop-bit; written first to
        /// signal end-of-data before arming the EMU bit.
        pub const STOP_BIT: u32 = 1 << 7;
        /// RPI_BFCONTROL bit layout: bit position of the EMU (emulation-prevention)
        /// enable flag within the BFCONTROL register word.
        pub const EMU_SHIFT: u32 = 6;
        /// RPI_BFCONTROL bit layout: cache-line size is 64 bytes; the low 6 bits
        /// of the byte address are the within-cache-line offset written verbatim.
        pub const CACHE_LINE_MASK: u64 = 63;
    }
    /// PU-write base address.
    pub const RPI_PUWBASE: usize = 80;
    /// PU-write stride.
    pub const RPI_PUWSTRIDE: usize = 84;
    /// Coefficient-write base address.
    pub const RPI_COEFFWBASE: usize = 88;
    /// Coefficient-write stride.
    pub const RPI_COEFFWSTRIDE: usize = 92;
    /// Slice-command count.
    pub const RPI_SLICECMDS: usize = 96;
    /// Begin-tile end register.
    pub const RPI_BEGINTILEEND: usize = 100;
    /// Transfer register.
    pub const RPI_TRANSFER: usize = 104;
    /// Command-FIFO base address.
    pub const RPI_CFBASE: usize = 108;
    /// Command-FIFO entry count.
    pub const RPI_CFNUM: usize = 112;
    /// Command-FIFO status.
    pub const RPI_CFSTATUS: usize = 116;

    /// Scaling-factor buffer base, relative to the HEVC bank. The buffer is
    /// `NUM_SCALING_FACTORS` bytes packed into u32 words. Mirrors the `0x2000`
    /// literal in `write_scaling_factors` (hevc_d_h265.c:576).
    pub const SCALING_FACTORS_BASE: usize = 0x2000;

    /// Number of bytes in the scaling-factors buffer. Mirrors
    /// `#define NUM_SCALING_FACTORS 4064` in hevc_d_h265.c:127. Caller writes
    /// `NUM_SCALING_FACTORS / 4 = 1016` u32 words starting at `SCALING_FACTORS_BASE`.
    pub const NUM_SCALING_FACTORS: usize = 4064;

    /// Slice-message buffer base, relative to the HEVC bank. Each slice-message
    /// slot occupies one u32 word with the meaningful payload in the low 16 bits.
    /// Mirrors the `0x4000` literal in `program_slicecmds` (hevc_d_h265.c:717).
    pub const SLICE_MSG_BASE: usize = 0x4000;

    /// `#define NUM_REF_IDX_ACTIVE_MAX 15` (hevc_d_h265.c:134), the per-list active-reference bound
    /// (`num_ref_idx_l{0,1}_active_minus1 <= 14`, H.265 7.4.7.1), enforced by
    /// `try_ctrl_slice_params` (hevc_d_h265.c:2552, :2558).
    pub const NUM_REF_IDX_ACTIVE_MAX: usize = 15;

    /// Slice-message buffer length — `#define SLICE_MSGS_MAX
    /// (2 * NUM_REF_IDX_ACTIVE_MAX * 8 + 3)` = `2 * 15 * 8 + 3 = 243`
    /// (hevc_d_h265.c:203). Exactly what the largest admissible slice emits in `pre_slice_decode`
    /// (hevc_d_h265.c:791-866): one `cmd_slice`, per ref in each list 2 + 6 weighted-pred messages,
    /// then the deblock and QP-offset messages: `1 + 2 * 15 * 8 + 2`.
    pub const SLICE_MSGS_MAX: usize = 2 * NUM_REF_IDX_ACTIVE_MAX * 8 + 3;

    /// Offset of the i-th slice-message slot, relative to the HEVC bank.
    /// Mirrors `0x4000 + 4 * i` in the program_slicecmds inner loop.
    pub const fn slice_msg(i: usize) -> usize {
        SLICE_MSG_BASE + i * 4
    }

    /// Offset of the i-th scaling-factor u32 word, relative to the HEVC bank.
    /// Mirrors `0x2000 + i` in the write_scaling_factors inner loop (where i
    /// advances by 4 each iteration).
    pub const fn scaling_factor_word(word_idx: usize) -> usize {
        SCALING_FACTORS_BASE + word_idx * 4
    }

    /// Probability-table buffer base, relative to the HEVC bank. Mirrors
    /// `0x1000` in `write_prob` (hevc_d_h265.c:555).
    pub const PROB_BASE: usize = 0x1000;

    /// Number of meaningful probability values written per slice.
    /// Mirrors `#define RPI_PROB_VALS 154U` (hevc_d_h265.c:475).
    pub const RPI_PROB_VALS: usize = 154;

    /// Probability-array buffer size in bytes (rounded up to a multiple of 4).
    /// Mirrors `#define RPI_PROB_ARRAY_SIZE ((154 + 3) & ~3)` = 156.
    pub const RPI_PROB_ARRAY_SIZE: usize = 156;

    /// Constant written to `RPI_TRANSFER` to back up the prob array after the
    /// slice writes. Mirrors `#define PROB_BACKUP ((20 << 12) + (20 << 6) + (0 << 0))`
    /// = (20 << 12) | (20 << 6) (hevc_d_h265.c:131).
    pub const PROB_BACKUP: u32 = (20 << 12) | (20 << 6);

    /// Constant written to `RPI_TRANSFER` to reload the prob array from backup
    /// at a WPP/tile entry boundary. Mirrors
    /// `#define PROB_RELOAD ((20 << 12) + (20 << 0) + (0 << 6))`
    /// = (20 << 12) | 20 (hevc_d_h265.c:132).
    pub const PROB_RELOAD: u32 = (20 << 12) | 20;

    /// Pause-mode value for WPP (wavefront parallel processing).
    /// Written to `RPI_MODE` at WPP pause points. Mirrors
    /// `#define PAUSE_MODE_WPP 1` (hevc_d_h265.c:897).
    pub const PAUSE_MODE_WPP: u32 = 1;

    /// Pause-mode value for tile mode.
    /// Written to `RPI_MODE` at tile entry points. Mirrors
    /// `#define PAUSE_MODE_TILE 0xffff` (hevc_d_h265.c:898).
    pub const PAUSE_MODE_TILE: u32 = 0xffff;

    /// `RPI_STATUS` low-byte written by `wpp_pause`: row-done status with
    /// WPP-row-complete marker. Literal `0x25` from hevc_d_h265.c:959.
    /// Encodes: bit 0 = 1 (done), bit 2 = 1 (WPP row start), bit 5 = 1
    /// (CTB-address-valid). The exact HW encoding is opaque; constant named
    /// for its sole usage context.
    pub const WPP_STATUS_ROW_DONE: u32 = 0x25;

    /// `RPI_MODE` value written for the last CTB row of a WPP frame (all rows
    /// above the last are paused into next-row-start mode). Mirrors the literal
    /// `0x70000` in hevc_d_h265.c:963 (`ctb_row == pic_height - 1` branch).
    pub const WPP_MODE_LAST_ROW: u32 = 0x70000;

    /// `RPI_MODE` value written for non-last CTB rows during WPP pause.
    /// Mirrors the literal `0x30000` in hevc_d_h265.c:963.
    pub const WPP_MODE_PAUSE: u32 = 0x30000;

    /// Bit shift for the CTB-row field in `RPI_STATUS` and `RPI_CONTROL`.
    /// Row is placed at bits 18+ (i.e., `ctb_row << CTB_ROW_SHIFT`).
    /// Mirrors the `<< 18` literal used in hevc_d_h265.c:959,965,988.
    pub const CTB_ROW_SHIFT: u32 = 18;

    /// Bit shift for the CTB-column field in `RPI_STATUS`.
    /// Column is placed at bits 5+ (i.e., `ctb_col << CTB_COL_SHIFT`).
    /// Mirrors the `<< 5` literal used in hevc_d_h265.c:984,1116,1145.
    pub const CTB_COL_SHIFT: u32 = 5;

    /// Bit in `RPI_MODE` that marks this entry as the last column of the frame.
    /// Computed as `endx == ctb_width - 1`. Placed at bit 17.
    /// Mirrors `<< 17` in hevc_d_h265.c:941.
    pub const MODE_LAST_COL_BIT: u32 = 1 << 17;

    /// Bit in `RPI_MODE` that marks this entry as the last row of the frame.
    /// Computed as `endy == ctb_height - 1`. Placed at bit 18.
    /// Mirrors `<< 18` in hevc_d_h265.c:942.
    pub const MODE_LAST_ROW_BIT: u32 = 1 << 18;

    /// Bit in `RPI_STATUS` indicating start-of-tile (value 2, bit 1).
    /// Used in `tile_entry_fill` and `wpp_entry_fill`. Mirrors the `2` literal
    /// at hevc_d_h265.c:985,1116.
    pub const STATUS_TILE_START: u32 = 2;

    /// Bit in `RPI_STATUS` indicating end-of-slice (value 1, bit 0).
    /// Used to emit the final status at end of last slice. Mirrors the `1`
    /// literal at hevc_d_h265.c:1018,1086,1145,1203.
    pub const STATUS_SLICE_END: u32 = 1;

    /// Bit in `RPI_STATUS` set in the WPP-row / CTB-handshake marker (bit 2).
    /// Part of the `0x25 = 0b100101` composite written at hevc_d_h265.c:959
    /// (`(ctb_row << 18) | 0x25`); decomposed: bit 0 = SLICE_END,
    /// bit 2 = WPP_HANDSHAKE, bit 5 = CTB-address-valid. This bit can be set
    /// in the post-Phase-1 status read without indicating an error — it is
    /// not part of upstream's `check_status` error mask.
    pub const STATUS_WPP_HANDSHAKE: u32 = 1 << 2;

    /// Bit in `RPI_STATUS` indicating the coefficient stream output buffer
    /// overflowed during Phase 1. Mirrors `#define STATUS_COEFF_EXHAUSTED 8`
    /// at hevc_d_h265.c:1989.
    pub const STATUS_COEFF_EXHAUSTED: u32 = 8;

    /// Bit in `RPI_STATUS` indicating the prediction-unit stream output
    /// buffer overflowed during Phase 1. Mirrors
    /// `#define STATUS_PU_EXHAUSTED 16` at hevc_d_h265.c:1990.
    pub const STATUS_PU_EXHAUSTED: u32 = 16;

    // ── Phase 1 command list budget ──────────────────────────────────────
    // Upstream sizes the per-frame command list with `cmds_check_space`
    // (hevc_d_h265.c:266-291) using the `CMDS_*` counts below. The counts
    // with an upstream macro are copied verbatim; the rest are the number of
    // `p1_apb_write` calls in the cited function body (no upstream macro).

    /// Initial cmd-FIFO size in entries. `#define CMD_BUFFER_SIZE_INIT 8192`
    /// (hevc_d_h265.c:31).
    pub const CMD_BUFFER_SIZE_INIT: usize = 8192;

    /// Largest cmd-FIFO upstream will grow to, in entries; beyond it
    /// `cmds_check_space` fails with "n %u implausible" / -ENOMEM.
    /// `#define CMD_BUFFER_SIZE_MAX 0x100000` (hevc_d_h265.c:25).
    pub const CMD_BUFFER_SIZE_MAX: usize = 0x100000;

    /// `#define CMDS_WRITE_PROB ((RPI_PROB_ARRAY_SIZE / 4) + 1)`
    /// (hevc_d_h265.c:525): one word per 4 prob bytes + the TRANSFER write.
    pub const CMDS_WRITE_PROB: usize = RPI_PROB_ARRAY_SIZE / 4 + 1;

    /// Entries `write_scaling_factors` emits: one per 4 bytes (`i += 4`,
    /// hevc_d_h265.c:575-577), as upstream reserves:
    /// `#define CMDS_WRITE_SCALING_FACTORS (NUM_SCALING_FACTORS / 4)` (:569).
    pub const CMDS_WRITE_SCALING_FACTORS_EMITTED: usize = NUM_SCALING_FACTORS / 4;

    /// `#define CMDS_WRITE_BITSTREAM 4` (hevc_d_h265.c:585).
    pub const CMDS_WRITE_BITSTREAM: usize = 4;

    /// `new_slice_segment` register writes excluding the scaling upload:
    /// SPS0, SPS1, PPS, SLICESTART. The `4` of
    /// `#define CMDS_NEW_SLICE_SEGMENT (4 + CMDS_WRITE_SCALING_FACTORS)`
    /// (hevc_d_h265.c:623); the scaling upload happens only on the first
    /// slice of a picture (`!s->start_ts`, :685-688).
    pub const CMDS_NEW_SLICE_SEGMENT_REGS: usize = 4;

    /// `#define CMDS_PROGRAM_SLICECMDS (1 + SLICE_MSGS_MAX)`
    /// (hevc_d_h265.c:708).
    pub const CMDS_PROGRAM_SLICECMDS: usize = 1 + SLICE_MSGS_MAX;

    /// `#define CMDS_WRITE_SLICE 1` (hevc_d_h265.c:878).
    pub const CMDS_WRITE_SLICE: usize = 1;

    /// `#define CMDS_NEW_ENTRY_POINT (6 + CMDS_WRITE_SLICE)`
    /// (hevc_d_h265.c:904).
    pub const CMDS_NEW_ENTRY_POINT: usize = 6 + CMDS_WRITE_SLICE;

    /// `#define CMDS_WPP_PAUSE 4` (hevc_d_h265.c:956).
    pub const CMDS_WPP_PAUSE: usize = 4;

    /// STATUS + TRANSFER written per filled row/tile entry before its
    /// `new_entry_point`: the `2` of `CMDS_WPP_ENTRY_FILL_1`
    /// (hevc_d_h265.c:967) and the two writes at :1109-1111.
    pub const CMDS_ENTRY_FILL_STATUS_TRANSFER: usize = 2;

    /// `#define CMDS_WPP_ENTRY_FILL_1 (CMDS_WPP_PAUSE + 2 +
    /// CMDS_NEW_ENTRY_POINT)` (hevc_d_h265.c:967): per filled WPP row.
    pub const CMDS_WPP_ENTRY_FILL_1: usize =
        CMDS_WPP_PAUSE + CMDS_ENTRY_FILL_STATUS_TRANSFER + CMDS_NEW_ENTRY_POINT;

    /// Per filled tile entry in `tile_entry_fill` (hevc_d_h265.c:1109-1122):
    /// STATUS + TRANSFER + `new_entry_point`. Upstream reserves one more
    /// (`CMDS_NEW_ENTRY_POINT + 3`, :1105, "One more than needed here").
    pub const CMDS_TILE_ENTRY_FILL_1: usize =
        CMDS_ENTRY_FILL_STATUS_TRANSFER + CMDS_NEW_ENTRY_POINT;

    /// `wpp_end_previous_slice` tail after its row fill:
    /// `cmds_check_space(de, CMDS_WPP_PAUSE + 2)` (hevc_d_h265.c:1009).
    pub const CMDS_WPP_END_PREVIOUS_SLICE: usize = CMDS_WPP_PAUSE + CMDS_ENTRY_FILL_STATUS_TRANSFER;

    /// Last-slice WPP tail: `cmds_check_space(de, CMDS_WPP_PAUSE + 1)`
    /// (hevc_d_h265.c:1073): optional pause + final STATUS.
    pub const CMDS_WPP_LAST_SLICE_TAIL: usize = CMDS_WPP_PAUSE + 1;

    /// Most slices one request can carry: the dynamic-array bound of the
    /// `V4L2_CID_STATELESS_HEVC_SLICE_PARAMS` control, `.dims = { 600 }`
    /// (hevc_d.c:59). The kernel shim's `pigra_hevc_ctrls[]` uses the same
    /// value.
    pub const SLICE_PARAMS_MAX: usize = 600;

    /// Single STATUS write: `end_previous_slice` (hevc_d_h265.c:1138-1139)
    /// and the tile-mode last-slice tail (:1195-1197).
    pub const CMDS_STATUS: usize = 1;

    /// Offset of the i-th probability-array u32 word, relative to the HEVC bank.
    /// Mirrors `0x1000 + i` in the write_prob inner loop (where i advances by 4).
    pub const fn prob_word(word_idx: usize) -> usize {
        PROB_BASE + word_idx * 4
    }
}

/// Phase 2 (per-frame) register offsets, relative to the HEVC bank base.
/// Mirrors hevc_d_hw.h:56-74.
pub mod phase2 {
    /// PU-read base address.
    pub const RPI_PURBASE: usize = 0x8000;
    /// PU-read stride.
    pub const RPI_PURSTRIDE: usize = 0x8004;
    /// Coefficient-read base address.
    pub const RPI_COEFFRBASE: usize = 0x8008;
    /// Coefficient-read stride.
    pub const RPI_COEFFRSTRIDE: usize = 0x800c;
    /// Number of CTB rows.
    pub const RPI_NUMROWS: usize = 0x8010;
    /// Decoder configuration word 2.
    pub const RPI_CONFIG2: usize = 0x8014;
    /// Output luma base address.
    pub const RPI_OUTYBASE: usize = 0x8018;
    /// Output luma stride.
    pub const RPI_OUTYSTRIDE: usize = 0x801c;
    /// Output chroma base address.
    pub const RPI_OUTCBASE: usize = 0x8020;
    /// Output chroma stride.
    pub const RPI_OUTCSTRIDE: usize = 0x8024;
    /// Phase 2 status register.
    pub const RPI_STATUS2: usize = 0x8028;
    /// Frame width/height packed register.
    pub const RPI_FRAMESIZE: usize = 0x802c;
    /// Motion-vector base address.
    pub const RPI_MVBASE: usize = 0x8030;
    /// Motion-vector stride.
    pub const RPI_MVSTRIDE: usize = 0x8034;
    /// Collocated-data base address.
    pub const RPI_COLBASE: usize = 0x8038;
    /// Collocated-data stride.
    pub const RPI_COLSTRIDE: usize = 0x803c;
    /// Current frame POC.
    pub const RPI_CURRPOC: usize = 0x8040;
}

/// Reference-frame registers (16 entries of 4 dwords). Mirrors hevc_d_hw.h:80-85.
pub mod refregs {
    /// Stride between consecutive reference-frame entries, in bytes.
    pub const RPI_REFREGS_SIZE: usize = 16;
    /// Number of reference-frame slots.
    pub const RPI_REFREGS_COUNT: usize = 16;
    /// Reference luma base for slot 0.
    pub const RPI_REFYBASE0: usize = 0x9000;
    /// Reference luma stride for slot 0.
    pub const RPI_REFYSTRIDE0: usize = 0x9004;
    /// Reference chroma base for slot 0.
    pub const RPI_REFCBASE0: usize = 0x9008;
    /// Reference chroma stride for slot 0.
    pub const RPI_REFCSTRIDE0: usize = 0x900c;

    /// Offset of the i-th reference luma base register (i in 0..16).
    pub const fn refy_base(i: usize) -> usize {
        RPI_REFYBASE0 + i * RPI_REFREGS_SIZE
    }
    /// Offset of the i-th reference luma stride register.
    pub const fn refy_stride(i: usize) -> usize {
        RPI_REFYSTRIDE0 + i * RPI_REFREGS_SIZE
    }
    /// Offset of the i-th reference chroma base register.
    pub const fn refc_base(i: usize) -> usize {
        RPI_REFCBASE0 + i * RPI_REFREGS_SIZE
    }
    /// Offset of the i-th reference chroma stride register.
    pub const fn refc_stride(i: usize) -> usize {
        RPI_REFCSTRIDE0 + i * RPI_REFREGS_SIZE
    }
}

/// Argon interrupt-controller registers (separate MMIO bank, DT name "intc").
/// Mirrors `ARG_IC_*` defs in hevc_d_hw.h:143-284.
pub mod intc {
    /// Offset of the only ARG_IC register that matters here.
    pub const ARG_IC_ICTRL: usize = 0;

    /// `ARG_IC_ICTRL` bit fields. Pi 5's Argon block exposes four logical IRQ
    /// streams (HEVC ACTIVE1/2, H.264, VP9); only HEVC is currently driven.
    /// Bits are write-1-to-clear for INT bits, RW for EDGE/EN, RO for STATUS.
    pub mod ictrl {
        /// HEVC stream 1 interrupt pending (write 1 to clear).
        pub const ACTIVE1_INT: u32 = 1;
        /// HEVC stream 1 edge-polarity select (0=negedge, 1=posedge).
        pub const ACTIVE1_EDGE: u32 = 1 << 1;
        /// HEVC stream 1 interrupt enable.
        pub const ACTIVE1_EN: u32 = 1 << 2;
        /// HEVC stream 1 current signal status (RO).
        pub const ACTIVE1_STATUS: u32 = 1 << 3;
        /// HEVC stream 2 interrupt pending (write 1 to clear).
        pub const ACTIVE2_INT: u32 = 1 << 4;
        /// HEVC stream 2 edge-polarity select.
        pub const ACTIVE2_EDGE: u32 = 1 << 5;
        /// HEVC stream 2 interrupt enable.
        pub const ACTIVE2_EN: u32 = 1 << 6;
        /// HEVC stream 2 current signal status (RO).
        pub const ACTIVE2_STATUS: u32 = 1 << 7;
        /// Forces the argon interrupt high for test purposes.
        pub const TEST_INT: u32 = 1 << 8;
        /// Spare bit.
        pub const SPARE: u32 = 1 << 9;
        /// VP9 interrupt current signal status (RO).
        pub const VP9_INTERRUPT_STATUS: u32 = 1 << 10;
        /// OR the AIO interrupt into the Argon interrupt line.
        pub const AIO_INT_ENABLE: u32 = 1 << 20;
        /// H.264 active interrupt pending (write 1 to clear).
        pub const H264_ACTIVE_INT: u32 = 1 << 21;
        /// H.264 active edge-polarity select.
        pub const H264_ACTIVE_EDGE: u32 = 1 << 22;
        /// H.264 active interrupt enable.
        pub const H264_ACTIVE_EN: u32 = 1 << 23;
        /// H.264 active current signal status (RO).
        pub const H264_ACTIVE_STATUS: u32 = 1 << 24;
        /// H.264 interrupt pending (write 1 to clear).
        pub const H264_INTERRUPT_INT: u32 = 1 << 25;
        /// H.264 interrupt edge-polarity select.
        pub const H264_INTERRUPT_EDGE: u32 = 1 << 26;
        /// H.264 interrupt enable.
        pub const H264_INTERRUPT_EN: u32 = 1 << 27;
        /// H.264 interrupt current signal status (RO).
        pub const H264_INTERRUPT_STATUS: u32 = 1 << 28;
        /// VP9 interrupt pending (write 1 to clear).
        pub const VP9_INTERRUPT_INT: u32 = 1 << 29;
        /// VP9 interrupt edge-polarity select.
        pub const VP9_INTERRUPT_EDGE: u32 = 1 << 30;
        /// VP9 interrupt enable.
        pub const VP9_INTERRUPT_EN: u32 = 1 << 31;

        /// Bits 19:12 and 11 are reserved: read undefined, write 0.
        /// Mirrors `ARG_IC_ICTRL_SET_ZERO_MASK`.
        pub const SET_ZERO_MASK: u32 = (0xff << 12) | (1 << 11);

        /// All four logical interrupt-pending bits OR'd together. Mirrors
        /// `ARG_IC_ICTRL_ALL_IRQ_MASK`.
        pub const ALL_IRQ_MASK: u32 =
            ACTIVE1_INT | ACTIVE2_INT | H264_INTERRUPT_INT | VP9_INTERRUPT_INT;
    }
}

/// Local and H.265 7.4.3.2.1 limits checked by upstream `try_ctrl_sps` (hevc_d_h265.c:2411-2484).
/// Each value is the literal at the cited line.
pub mod sps_limits {
    /// Smallest picture width/height `try_ctrl_sps` accepts: `HEVC_D_MIN_WIDTH`
    /// / `HEVC_D_MIN_HEIGHT` = 16 (hevc_d.h:26-27, checked at hevc_d_h265.c:2447-2448).
    pub const MIN_PIC_DIM: u16 = 16;
    /// Largest picture width/height `try_ctrl_sps` accepts: `HEVC_D_MAX_WIDTH`
    /// / `HEVC_D_MAX_HEIGHT` = 4096 (hevc_d.h:30-31, checked at hevc_d_h265.c:2449-2450).
    pub const MAX_PIC_DIM: u16 = 4096;
    /// `bit_depth_luma_minus8` of an 8-bit stream (hevc_d_h265.c:2431).
    pub const BIT_DEPTH_MINUS8_8BIT: u8 = 0;
    /// `bit_depth_luma_minus8` of a 10-bit stream (hevc_d_h265.c:2432).
    pub const BIT_DEPTH_MINUS8_10BIT: u8 = 2;
    /// The only supported `chroma_format_idc`, 4:2:0 (hevc_d_h265.c:2424).
    pub const CHROMA_FORMAT_IDC_420: u8 = 1;
    /// `log2_max_pic_order_cnt_lsb_minus4 <= 12` (hevc_d_h265.c:2459).
    pub const MAX_LOG2_MAX_POC_LSB_MINUS4: u8 = 12;
    /// `sps_max_dec_pic_buffering_minus1 <= 15` (hevc_d_h265.c:2461).
    pub const MAX_DEC_PIC_BUFFERING_MINUS1: u8 = 15;
    /// `CtbLog2SizeY <= 6`, i.e. CTB at most 64x64 (hevc_d_h265.c:2466).
    pub const MAX_CTB_LOG2_SIZE_Y: u32 = 6;
    /// `MaxTbLog2SizeY <= 5`, i.e. TB at most 32x32 (hevc_d_h265.c:2468).
    pub const MAX_TB_LOG2_SIZE_Y: u32 = 5;
    /// `num_short_term_ref_pic_sets <= 64` (hevc_d_h265.c:2478).
    pub const MAX_NUM_SHORT_TERM_REF_PIC_SETS: u8 = 64;
    /// `num_long_term_ref_pics_sps <= 32` (hevc_d_h265.c:2480).
    pub const MAX_NUM_LONG_TERM_REF_PICS_SPS: u8 = 32;
    /// The `+ 3` of `log2_min_luma_coding_block_size_minus3 + 3`
    /// (hevc_d_h265.c:2417).
    pub const LOG2_MIN_CB_SIZE_BIAS: u32 = 3;
    /// The `+ 2` of `log2_min_luma_transform_block_size_minus2 + 2`
    /// (hevc_d_h265.c:2420).
    pub const LOG2_MIN_TB_SIZE_BIAS: u32 = 2;
}

/// Limits checked by upstream `try_ctrl_pps` (hevc_d_h265.c:2490-2518). Each value is the literal
/// at the cited line.
pub mod pps_limits {
    /// `log2_parallel_merge_level_minus2 <= 4` (hevc_d_h265.c:2514).
    pub const MAX_LOG2_PARALLEL_MERGE_LEVEL_MINUS2: u8 = 4;
}

/// Limits checked by upstream `try_ctrl_slice_params` (hevc_d_h265.c:2524-2564). Each value is the
/// literal at the cited line.
pub mod slice_limits {
    /// `#define NUM_REF_IDX_ACTIVE_MAX 15` (hevc_d_h265.c:134): H.265
    /// 7.4.7.1 bounds `num_ref_idx_l{0,1}_active_minus1` to 0..=14, checked
    /// as `> NUM_REF_IDX_ACTIVE_MAX - 1` (hevc_d_h265.c:2552,2565).
    /// One source of the number: [`super::phase1::NUM_REF_IDX_ACTIVE_MAX`].
    pub const NUM_REF_IDX_ACTIVE_MAX: u8 = super::phase1::NUM_REF_IDX_ACTIVE_MAX as u8;
    /// `five_minus_max_num_merge_cand <= 4` (hevc_d_h265.c:2554): at least
    /// one merge candidate.
    pub const MAX_FIVE_MINUS_MAX_NUM_MERGE_CAND: u8 = 4;
    /// Slice 0 must start the picture: `slice_segment_addr != 0` is refused
    /// (hevc_d_h265.c:2535).
    pub const FIRST_SLICE_SEGMENT_ADDR: u32 = 0;
}

/// CAPTURE frame layout of the four COL128 formats. Each value is the literal at the cited line of
/// `drivers/media/platform/raspberrypi/hevc_dec/`.
pub mod capture {
    /// Bytes per COL128 column: `ALIGN(width, 128)` (hevc_d_video.c:129,
    /// :151) and the `* 128` of every output stride / chroma offset
    /// (hevc_d_h265.c:1656, :1665, :1670, :1933).
    pub const COL128_COLUMN_BYTES: u32 = 128;
    /// 4:2:0 chroma has half the luma rows: `chroma_stride = luma_stride / 2`
    /// (hevc_d_h265.c:1659) and plane 1 `sizeimage / 2` (hevc_d_video.c:187).
    pub const CHROMA_420_ROW_DIV: u32 = 2;
    /// Planes of `NV12MT_COL128` / `NV12MT_10_COL128` (hevc_d_video.c:188;
    /// the `num_planes != 2` check, hevc_d_h265.c:1709).
    pub const TWO_PLANE_PLANES: u32 = 2;
    /// Planes of `NV12_COL128` / `NV12_10_COL128` (hevc_d_video.c:194;
    /// the `num_planes != 1` check, hevc_d_h265.c:1727).
    pub const ONE_PLANE_PLANES: u32 = 1;
}
