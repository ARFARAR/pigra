// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrappers that keep LLVM from inlining, so that the
//! assembly of a function can be extracted and compared with the C reference.
//!
//! Not part of the API: the feature `asm-canary` gates it. Build with
//! `cargo rustc --release --features asm-canary -- --emit=asm`.
//!
//! `ScaleTpz` is two consecutive `u32` fields (word0, word1), the layout of the C
//! `struct cref_scale_tpz`. On aarch64 both are returned in integer registers, so the disassembly
//! of the two can be compared directly.

#![cfg(feature = "asm-canary")]

use super::scaling::{ScaleTpz, compute_tpz};

/// Wrapper for `compute_tpz` with the signature of `pigra_cref_compute_tpz` (same scalar inputs,
/// same two-word struct return).
#[inline(never)]
#[unsafe(no_mangle)]
pub extern "C" fn asm_pigra_hvs_compute_tpz(src_16_16: u32, dst: u32) -> ScaleTpz {
    // `compute_tpz` returns `Err(DlistError::ZeroDimension)` for `dst == 0` and
    // `Err(FieldOverflow)` for a scale that does not fit. The wrapper must keep the C ABI, so an
    // error becomes the all-zero word pair.
    compute_tpz(src_16_16, dst).unwrap_or(ScaleTpz { word0: 0, word1: 0 })
}
