// SPDX-License-Identifier: GPL-2.0-only
//! `#[inline(never)] #[unsafe(no_mangle)]` wrappers around the pure encoders,
//! so that their assembly can be extracted and compared with that of the C
//! reference (`pigra-cref`).
//!
//! Not part of the production API. Build with
//! `cargo rustc --release --features asm-canary -- --emit=asm`.

#![cfg(feature = "asm-canary")]

use super::phase1::{
    DecState, encode_pps, encode_slicestart, encode_sps0, encode_sps1, slice_reg_const,
};
use super::phase2::mk_config2;

/// SAFETY: caller passes a valid `*const DecState` that lives for the duration of the call.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_slice_reg_const(s: *const DecState<'_>) -> u32 {
    slice_reg_const(unsafe { &*s })
}

/// # Safety
///
/// Caller passes a valid `*const DecState` that lives for the duration of the call.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_encode_sps0(s: *const DecState<'_>) -> u32 {
    encode_sps0(unsafe { &*s })
}

/// # Safety
///
/// Caller passes a valid `*const DecState` that lives for the duration of the call.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_encode_sps1(s: *const DecState<'_>) -> u32 {
    encode_sps1(unsafe { &*s })
}

/// # Safety
///
/// Caller passes a valid `*const DecState` that lives for the duration of the call.
///
/// The `0` stands for the refused-frame leg of [`encode_pps`]
/// (`diff_cu_qp_delta_depth > log2_ctb_size`); only the `Ok` arm is of
/// interest here.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_encode_pps(s: *const DecState<'_>) -> u32 {
    encode_pps(unsafe { &*s }).unwrap_or(0)
}

/// # Safety
///
/// Caller passes a valid `*const DecState` that lives for the duration of the call.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_encode_slicestart(s: *const DecState<'_>) -> u32 {
    encode_slicestart(unsafe { &*s })
}

/// # Safety
///
/// Caller passes a valid `*const DecState` that lives for the duration of the call.
#[inline(never)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn asm_mk_config2(s: *const DecState<'_>) -> u32 {
    mk_config2(unsafe { &*s })
}
