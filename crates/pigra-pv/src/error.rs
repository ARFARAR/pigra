// SPDX-License-Identifier: GPL-2.0-only
//! Errors of the pixelvalve operations.

/// Errors of the pixelvalve operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PvError {
    /// `runtime::disable`: VIDEN was still set after `iters` reads.
    TimeoutWaitingForViden { iters: u32 },
    /// `pixel_rep` is neither 1 nor 2.
    PixelRepInvalid { pixel_rep: u8 },
    /// `total < sync_end`, `sync_end < sync_start` or `sync_start < display`,
    /// horizontally or vertically. Upstream subtracts without a check
    /// (vc4_crtc.c:383-385, :403-411) and the value wraps; in Rust that would
    /// be a panic with `CONFIG_RUST_OVERFLOW_CHECKS`. A mode that has passed
    /// `drm_mode_validate_basic` is never like that.
    TimingInvalid,
}
