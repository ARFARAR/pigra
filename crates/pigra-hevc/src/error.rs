// SPDX-License-Identifier: GPL-2.0-only
//! Argon HEVC error variants.

/// All error conditions the HEVC hardware probe can surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HevcError {
    /// `RPI_VERSION` register did not match the value `check_version` expects.
    UnexpectedHardwareVersion { found: u32, expected: u32 },
}
