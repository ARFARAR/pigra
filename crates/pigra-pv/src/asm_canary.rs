// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrappers around the FIFO-level
//! computation, so that its assembly can be extracted and compared with that of
//! the C reference (`pigra-cref`).
//!
//! Not part of the production API. Build with
//! `cargo rustc --release --features asm-canary -- --emit=asm`.
//!
//! The `const` assertions below check the values too, so a listing is always
//! one of a function that still computes what upstream does.

#![cfg(feature = "asm-canary")]

use super::fifo::{PvFormat, fifo_full_level, fifo_full_level_bits};

// ---------------------------------------------------------------------------
// Expected values
// ---------------------------------------------------------------------------

/// FIFO depth of the BCM2712 pixelvalves, in bytes (vc4_crtc.c:1338, :1352).
const CANARY_FIFO_DEPTH: u32 = 64;

/// 64 - 3 * HVS_FIFO_LATENCY_PIX (vc4_crtc.c:307).
const CANARY_LEVEL_FORMAT24: u32 = 46;

/// Level 46: nothing in the high field, 46 in the low one at bit 15
/// (vc4_crtc.c:311-322).
const CANARY_LEVEL_BITS_FORMAT24: u32 = 0x0017_0000;

/// A depth that gives level 96, more than the low field holds.
const CANARY_FIFO_DEPTH_HIGH_FIELD: u32 = 114;

/// Level 96: 1 in the high field at bit 25, 32 in the low one at bit 15.
const CANARY_LEVEL_BITS_HIGH_FIELD: u32 = 0x0210_0000;

const _: () = assert!(
    fifo_full_level(PvFormat::Format24, CANARY_FIFO_DEPTH) == CANARY_LEVEL_FORMAT24,
    "fifo_full_level(Format24, 64) must stay at the upstream 46"
);

const _: () = assert!(
    fifo_full_level_bits(PvFormat::Format24, CANARY_FIFO_DEPTH) == CANARY_LEVEL_BITS_FORMAT24,
    "fifo_full_level_bits(Format24, 64) must stay at the upstream packing"
);

const _: () = assert!(
    fifo_full_level_bits(PvFormat::Format24, CANARY_FIFO_DEPTH_HIGH_FIELD)
        == CANARY_LEVEL_BITS_HIGH_FIELD,
    "fifo_full_level_bits must keep packing the FIFO_LEVEL_HIGH field"
);

/// `fifo_full_level`. `PvFormat` is `repr(u32)`, so the ABI is the one of
/// `pigra_cref_fifo_full_level(uint32_t format, uint32_t fifo_depth)`. The
/// compiler knows that the format is 0 to 4 and needs no default case, which
/// the C side has.
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_pv_fifo_full_level(format: PvFormat, fifo_depth: u32) -> u32 {
    fifo_full_level(format, fifo_depth)
}

/// `fifo_full_level_bits`, with the ABI of `pigra_cref_fifo_full_level_bits`.
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_pv_fifo_full_level_bits(format: PvFormat, fifo_depth: u32) -> u32 {
    fifo_full_level_bits(format, fifo_depth)
}
