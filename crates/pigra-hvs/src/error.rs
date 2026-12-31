// SPDX-License-Identifier: GPL-2.0-only
//! HVS error variants.

/// HVS-layer error conditions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HvsError {
    /// The `SCALER6_VERSION` field holds an unknown stepping byte. The C driver treats everything
    /// that is not D0 as C0; this variant gives the caller the raw value.
    UnknownStepping { raw_version: u32 },
}

/// HVS writeback / MOP transposer error variants.
///
/// Surfaces the two rejects from `vc4_txp_connector_atomic_check`
/// (vc4_txp.c:275-278, 291-292) plus a polling timeout for the
/// abort/idle path (vc4_txp.c:432-441).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WritebackError {
    /// Destination pitch was not 16-byte aligned (vc4_txp.c:290-292).
    PitchNotAligned { pitch: u32 },
    /// 24-bpp `RGB888` / `BGR888` cannot be transposed (vc4_txp.c:275-278).
    TransposeWith24bpp,
    /// `TXP_BUSY` did not clear within `max_iters` polls (vc4_txp.c:437-441).
    Timeout { iters: u32 },
}

/// Error conditions for channel-level HVS operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelError {
    /// Caller passed a channel index >= `HVS_NUM_CHANNELS` (3 on Pi 5).
    InvalidChannel { ch: usize },
    /// `stop_channel` polled STATUS but MODE never reached DISABLED within
    /// `max_iters` iterations.
    TimeoutWaitingForReset { iters: u32 },
    /// STATUS.MODE decoded to a value outside 0–3, which the two-bit field cannot hold.
    ModeUnexpected { mode_raw: u32 },
}
