// SPDX-License-Identifier: GPL-2.0-only
//! SMS (state machine) registers — bank `sms_regs`. V3D 7.x only (Pi 5 / BCM2712).
//! Mirrors v3d_regs.h `V3D_SMS_*` and v3d_drv.h state constants.

/// Offset of the REE (Rich Execution Environment) control/status register.
pub const V3D_SMS_REE_CS: usize = 0x00000;
/// Offset of the TEE (Trusted Execution Environment) control/status register.
pub const V3D_SMS_TEE_CS: usize = 0x00400;

/// `V3D_SMS_REE_CS` / `V3D_SMS_TEE_CS` field layout. The state field occupies bits 3:0.
pub mod cs {
    /// Interrupt status bit.
    pub const INTERRUPT: u32 = 1 << 31;
    /// Request power-off.
    pub const POWER_OFF: u32 = 1 << 30;
    /// Clear power-off request.
    pub const CLEAR_POWER_OFF: u32 = 1 << 29;
    /// Lock state machine.
    pub const LOCK: u32 = 1 << 28;
    /// Clear lock.
    pub const CLEAR_LOCK: u32 = 1 << 27;
    /// SVP (Secure Video Path) mode exit flag.
    pub const SVP_MODE_EXIT: u32 = 1 << 26;
    /// Clear SVP mode exit.
    pub const CLEAR_SVP_MODE_EXIT: u32 = 1 << 25;
    /// SVP mode enter flag.
    pub const SVP_MODE_ENTER: u32 = 1 << 24;
    /// Clear SVP mode enter.
    pub const CLEAR_SVP_MODE_ENTER: u32 = 1 << 23;
    /// Peer world mode exit flag.
    pub const THEIR_MODE_EXIT: u32 = 1 << 22;
    /// Peer world mode enter flag.
    pub const THEIR_MODE_ENTER: u32 = 1 << 21;
    /// Our world mode exit flag.
    pub const OUR_MODE_EXIT: u32 = 1 << 20;
    /// Clear our mode exit.
    pub const CLEAR_OUR_MODE_EXIT: u32 = 1 << 19;

    /// Shift for the 7-bit SEQ_PC field (bits 16:10).
    pub const SEQ_PC_SHIFT: u32 = 10;
    /// Mask for the SEQ_PC field.
    pub const SEQ_PC_MASK: u32 = 0x7f << SEQ_PC_SHIFT;
    /// Shift for the 2-bit HUBCORE_STATUS field (bits 9:8).
    pub const HUBCORE_STATUS_SHIFT: u32 = 8;
    /// Mask for the HUBCORE_STATUS field.
    pub const HUBCORE_STATUS_MASK: u32 = 0x3 << HUBCORE_STATUS_SHIFT;
    /// Shift for the 2-bit NEW_MODE field (bits 7:6).
    pub const NEW_MODE_SHIFT: u32 = 6;
    /// Mask for the NEW_MODE field.
    pub const NEW_MODE_MASK: u32 = 0x3 << NEW_MODE_SHIFT;
    /// Shift for the 2-bit OLD_MODE field (bits 5:4).
    pub const OLD_MODE_SHIFT: u32 = 4;
    /// Mask for the OLD_MODE field.
    pub const OLD_MODE_MASK: u32 = 0x3 << OLD_MODE_SHIFT;
    /// Shift for the 4-bit STATE field (bits 3:0).
    pub const STATE_SHIFT: u32 = 0;
    /// Mask for the STATE field.
    pub const STATE_MASK: u32 = 0xf;
}

/// SMS state values. Mirrors v3d_drv.h `V3D_SMS_*` enum-like defines.
pub mod state {
    /// SMS is idle and not transitioning.
    pub const IDLE: u32 = 0x0;
    /// Transient: isolating all clients before executing reset.
    pub const ISOLATING_FOR_RESET: u32 = 0xa;
    /// Transient: reset sequence is actively executing.
    pub const RESETTING: u32 = 0xb;
    /// Transient: isolating before power-off.
    pub const ISOLATING_FOR_POWER_OFF: u32 = 0xc;
    /// Power-off state has been reached.
    pub const POWER_OFF_STATE: u32 = 0xd;

    /// Command value written into the STATE field of REE_CS to request reset.
    /// The Linux source uses a bare `0x4` literal in `v3d_reset_sms`
    /// (v3d_gem.c:107) with no symbolic name.
    pub const RESET_REQUEST: u32 = 0x4;
}
