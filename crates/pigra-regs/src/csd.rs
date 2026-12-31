// SPDX-License-Identifier: GPL-2.0-only
//! V3D 7.1+ CSD (Compute Shader Dispatch) register block.
//!
//! Mirrors the `ver >= 71` branch of the `V3D_CSD_*` macros (v3d_regs.h:407-479). BCM2712 is V3D
//! 7.1, so the older 0x00904 base of the QUEUED block is not mirrored. All offsets are relative to
//! the V3D CORE bank base (`V3D_CORE_WRITE` in v3d_drv.h).

/// CSD status register (read-only). Mirrors `V3D_CSD_STATUS` v3d_regs.h:407.
pub const V3D_CSD_STATUS: usize = 0x00900;

/// CSD extended status register (read-only), V3D 7.x only. Mirrors `V3D_V7_CSD_EXT_STATUS` of
/// mainline commit d0734ce1015e (v3d_regs.h, after `V3D_CSD_STATUS`), which 7.4 does not have.
pub const V3D_V7_CSD_EXT_STATUS: usize = 0x00904;
/// Number of allocated supergroup IDs (bits 9:3): an ID is released when its supergroup completes.
/// Mirrors `V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_MASK = V3D_MASK(9, 3)`, the same commit.
pub const V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_MASK: u32 = 0x0000_03f8;
/// Shift of the same field. Mirrors `V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_SHIFT`.
pub const V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_SHIFT: u32 = 3;

/// CSD queued-job CFG0: workgroup-X count and X offset, V3D 7.1 layout. Mirrors
/// `V3D_CSD_QUEUED_CFG0(71) = 0x00930`, v3d_regs.h:415. Writing CFG0 starts the dispatch, so it is
/// written last.
pub const V3D_CSD_QUEUED_CFG0: usize = 0x00930;
/// CSD queued-job CFG1: workgroup-Y count and Y offset. v3d_regs.h:421.
pub const V3D_CSD_QUEUED_CFG1: usize = 0x00934;
/// CSD queued-job CFG2: workgroup-Z count and Z offset. v3d_regs.h:427.
pub const V3D_CSD_QUEUED_CFG2: usize = 0x00938;

/// CFG0 NUM_WGS_X field mask (bits 31:16). Mirrors
/// `V3D_CSD_QUEUED_CFG0_NUM_WGS_X_MASK = V3D_MASK(31, 16)` v3d_regs.h:416.
pub const V3D_CSD_QUEUED_CFG0_NUM_WGS_X_MASK: u32 = 0xffff_0000;
/// CFG0 NUM_WGS_X field shift. Mirrors
/// `V3D_CSD_QUEUED_CFG0_NUM_WGS_X_SHIFT` v3d_regs.h:417.
pub const V3D_CSD_QUEUED_CFG0_NUM_WGS_X_SHIFT: u32 = 16;
/// CFG0/1/2 workgroup-count shift used by the indirect-CSD CPU-job path
/// (`v3d_rewrite_csd_job_wg_counts_from_indirect`, v3d_sched.c:415-417).
/// Upstream `#define V3D_CSD_CFG012_WG_COUNT_SHIFT 16` at v3d_sched.c:31.
/// The same field as the three NUM_WGS_[XYZ]_SHIFT constants: upstream has the extra define because
/// the field is identical in CFG0, CFG1 and CFG2.
pub const V3D_CSD_CFG012_WG_COUNT_SHIFT: u32 = 16;
const _: () = assert!(V3D_CSD_CFG012_WG_COUNT_SHIFT == V3D_CSD_QUEUED_CFG0_NUM_WGS_X_SHIFT);
/// CFG1 NUM_WGS_Y field mask (bits 31:16). Mirrors
/// `V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_MASK = V3D_MASK(31, 16)` v3d_regs.h:422.
pub const V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_MASK: u32 = 0xffff_0000;
/// CFG1 NUM_WGS_Y field shift. Mirrors
/// `V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_SHIFT` v3d_regs.h:423.
pub const V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_SHIFT: u32 = 16;
/// CFG2 NUM_WGS_Z field mask (bits 31:16). Mirrors
/// `V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_MASK = V3D_MASK(31, 16)` v3d_regs.h:428.
pub const V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_MASK: u32 = 0xffff_0000;
/// CFG2 NUM_WGS_Z field shift. Mirrors
/// `V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_SHIFT` v3d_regs.h:429.
pub const V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_SHIFT: u32 = 16;

/// CSD queued-job CFG3: supergroup / batch / WG-size packing. v3d_regs.h:433.
pub const V3D_CSD_QUEUED_CFG3: usize = 0x0093c;
/// CSD queued-job CFG4: shared-memory base address. v3d_regs.h:445.
pub const V3D_CSD_QUEUED_CFG4: usize = 0x00940;
/// CSD queued-job CFG5: shader address. v3d_regs.h:448.
pub const V3D_CSD_QUEUED_CFG5: usize = 0x00944;
/// CSD queued-job CFG6: uniforms address. v3d_regs.h:451.
pub const V3D_CSD_QUEUED_CFG6: usize = 0x00948;
/// CSD queued-job CFG7: V3D 7.1-only padding word; always write 0.
/// Mirrors `V3D_V7_CSD_QUEUED_CFG7` v3d_regs.h:454.
pub const V3D_V7_CSD_QUEUED_CFG7: usize = 0x0094c;

/// CSD current-job CFG0 (read-only). Mirrors `V3D_CSD_CURRENT_CFG0(71)` v3d_regs.h:456.
pub const V3D_CSD_CURRENT_CFG0: usize = 0x00958;
/// CSD current-job CFG1 (read-only). v3d_regs.h:457.
pub const V3D_CSD_CURRENT_CFG1: usize = 0x0095c;
/// CSD current-job CFG2 (read-only). v3d_regs.h:458.
pub const V3D_CSD_CURRENT_CFG2: usize = 0x00960;
/// CSD current-job CFG3 (read-only). v3d_regs.h:459.
pub const V3D_CSD_CURRENT_CFG3: usize = 0x00964;
/// CSD current-job CFG4 (read-only). v3d_regs.h:460.
pub const V3D_CSD_CURRENT_CFG4: usize = 0x00968;
/// CSD current-job CFG5 (read-only). v3d_regs.h:461.
pub const V3D_CSD_CURRENT_CFG5: usize = 0x0096c;
/// CSD current-job CFG6 (read-only). v3d_regs.h:462.
pub const V3D_CSD_CURRENT_CFG6: usize = 0x00970;
/// CSD current-job CFG7 (read-only, V3D 7.1+ only). v3d_regs.h:464.
pub const V3D_V7_CSD_CURRENT_CFG7: usize = 0x00974;

/// CSD currently-dispatching workgroup ID (read-only). v3d_regs.h:466.
pub const V3D_CSD_CURRENT_ID0: usize = 0x00978;
/// CSD currently-dispatching workgroup ID, Y/Z half (read-only). v3d_regs.h:474.
pub const V3D_CSD_CURRENT_ID1: usize = 0x0097c;

// All three NUM_WGS fields must sit at bits 31:16 (`V3D_MASK(31, 16)`, v3d_regs.h:416-429): the
// zero-workgroup check of `submit_csd` extracts them with one shared shape. The checks are
// compile-time, so a wrong value also fails the build for the kernel target, not only a host test.
const _: () = {
    assert!(V3D_CSD_QUEUED_CFG0_NUM_WGS_X_SHIFT == 16);
    assert!(V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_SHIFT == 16);
    assert!(V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_SHIFT == 16);

    assert!(V3D_CSD_QUEUED_CFG0_NUM_WGS_X_MASK == 0xffff_0000);
    assert!(V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_MASK == 0xffff_0000);
    assert!(V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_MASK == 0xffff_0000);
};
