// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles the `#[path]`-mounted copy as edition 2021 (Makefile:484), where this lint's
// let-chain fix does not parse; the kernel allows it too (Makefile:497).
#![allow(clippy::collapsible_if)]
//! The Pi 5 HVS (Hardware Video Scaler, the display compositor): register programming, display-list
//! words, scaler and COB / LBM / UPM arithmetic. Mirrors the VC6 (GEN_6_C / GEN_6_D) paths of
//! `drivers/gpu/drm/vc4/{vc4_hvs,vc4_plane,vc4_crtc,vc4_txp}.c`.
//!
//! Pure functions and register operations over `pigra_asm::MmioBank`. Interrupts, DMA buffers and
//! KMS state belong to the kernel module. `file.c:line` is a line of Linux 7.4.0.

// Alias for the workspace dependencies that works in both builds. In cargo, `pigra_asm` and
// `pigra_regs` come from the extern prelude; they are re-exported at the crate root so that the
// sub-modules can use `crate::pigra_asm::*` / `crate::pigra_regs::*`. In Kbuild this file is
// `#[path]`-mounted at `crate::mirror::inner` of the kernel module, which declares
// `mod pigra_asm; mod pigra_regs;` at its own root, so the same paths resolve there. Only Kbuild
// sets `CONFIG_RUST`.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

#[cfg(feature = "asm-canary")]
pub mod asm_canary;
pub mod channel;
pub mod cob;
pub mod colour;
pub mod csc;
pub mod dlist;
pub mod dlist_pool;
pub mod dlist_ram;
pub mod error;
pub mod flush;
pub mod format;
pub mod init;
pub mod irq;
pub mod load;
pub mod pipeline;
pub mod probe;
pub mod range_alloc;
pub mod scaling;
pub mod scanout;
pub mod status;
pub mod upm;
pub mod writeback;

pub use channel::{
    ChannelInitParams, ChannelMode, ChannelStatus, Ctrl0Snapshot, LptrsSnapshot,
    OneshotCaptureParams, arm_oneshot_capture_channel, extract_dl_lact, install_dlist_pointer,
    read_channel_ctrl0, read_channel_lptrs, read_channel_status, read_dl, should_deliver_flip_done,
};
pub use cob::{CobSnapshot, configure_pi5_3_channel, read_cob_partitions};
pub use csc::{ColorEncoding, ColorRange};
pub use dlist::{
    BlendMode, DlistError, PlaneDlistState, PlaneHwInputs, PlaneModifier, RefusalLevel,
    RefusalReport, Rotation, ScalingMode, async_compatible, async_patch_live, async_set_fb_live,
    compute_plane_dlist, page_flip_to, ptr_paddr,
};
pub use error::{ChannelError, HvsError, WritebackError};
pub use flush::{Argb64Color, FlushError, FlushInputs, atomic_flush};
pub use format::{
    DrmFormat, FORMAT_TABLE, HvsFormatInfo, HvsPixelFormat, HvsPixelOrder, fourcc_code, lookup,
    lookup_fourcc,
};
pub use init::{
    ControlSnapshot, decode_control, hw_init_basic, hw_init_full, read_control,
    set_arbiter_priority_max,
};
pub use irq::{EofResult, handle_eof_irq};
pub use load::{
    PlaneLoad, PlaneLoadFrame, PlaneLoadInputs, mode_vrefresh, plane_calc_load, plane_load_frame,
};
pub use probe::{Stepping, detect_stepping};
pub use scanout::{
    CobAllocation, ScanoutModeTimings, ScanoutPosition, read_cob_allocation, read_scanout_position,
};
pub use status::{HvsErrorRegs, HvsSizes, read_error_regs, read_sizes};
pub use upm::{
    MAX_UPM_HANDLES, UPM_BUFF_LINES, UPM_BUFF_LINES_LOG2, UPM_DESIGN_POINT_WORDS, UPM_POOL_WORDS,
};
pub use writeback::{WritebackJob, abort, arm, build_ctrl, mean_intensity, read_progress};
