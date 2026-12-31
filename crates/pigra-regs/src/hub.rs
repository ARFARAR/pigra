// SPDX-License-Identifier: GPL-2.0-only
//! Hub registers, shared across V3D cores.
//! Offsets identical to `V3D_HUB_*` in v3d_regs.h.

pub const V3D_HUB_AXICFG: usize = 0x00000;
pub const V3D_HUB_UIFCFG: usize = 0x00004;
pub const V3D_HUB_IDENT0: usize = 0x00008;
pub const V3D_HUB_IDENT1: usize = 0x0000c;
pub const V3D_HUB_IDENT2: usize = 0x00010;
pub const V3D_HUB_IDENT3: usize = 0x00014;

pub const V3D_HUB_INT_STS: usize = 0x00050;
pub const V3D_HUB_INT_SET: usize = 0x00054;
pub const V3D_HUB_INT_CLR: usize = 0x00058;
pub const V3D_HUB_INT_MSK_STS: usize = 0x0005c;
pub const V3D_HUB_INT_MSK_SET: usize = 0x00060;
pub const V3D_HUB_INT_MSK_CLR: usize = 0x00064;

/// `V3D_HUB_IDENT1` field layout.
pub mod ident1 {
    pub const WITH_MSO: u32 = 1 << 19;
    pub const WITH_TSY: u32 = 1 << 18;
    pub const WITH_TFU: u32 = 1 << 17;
    pub const WITH_L3C: u32 = 1 << 16;
    pub const NHOSTS_SHIFT: u32 = 12;
    pub const NHOSTS_MASK: u32 = 0xf << NHOSTS_SHIFT;
    pub const NCORES_SHIFT: u32 = 8;
    pub const NCORES_MASK: u32 = 0xf << NCORES_SHIFT;
    pub const REV_SHIFT: u32 = 4;
    pub const REV_MASK: u32 = 0xf << REV_SHIFT;
    pub const TVER_SHIFT: u32 = 0;
    pub const TVER_MASK: u32 = 0xf;
}

/// `V3D_HUB_IDENT3` field layout. Mirrors v3d_regs.h `V3D_HUB_IDENT3_IPREV_*` / `V3D_HUB_IDENT3_IPIDX_*`.
pub mod ident3 {
    pub const IPREV_SHIFT: u32 = 8;
    pub const IPREV_MASK: u32 = 0xff << IPREV_SHIFT;
    pub const IPIDX_SHIFT: u32 = 0;
    pub const IPIDX_MASK: u32 = 0xff;
}

/// `V3D_HUB_INT_*` bit positions. `V7_GMPV` is V3D 7.x-only (BCM2712).
pub mod hub_int {
    pub const V7_GMPV: u32 = 1 << 6;
    pub const MMU_WRV: u32 = 1 << 5;
    pub const MMU_PTI: u32 = 1 << 4;
    pub const MMU_CAP: u32 = 1 << 3;
    pub const MSO: u32 = 1 << 2;
    pub const TFUC: u32 = 1 << 1;
    pub const TFUF: u32 = 1;
}

/// V3D GMP (Global Memory Protection) registers. v3d_regs.h:381, :394.
///
/// On V3D >= 7.1 these live in the HUB bank at 0x00600 / 0x00604. Older hardware has a per-core
/// copy at 0x00800 / 0x00804, which is not mirrored. On V3D 7.1 the core-bank address
/// `core + 0x604` is an unrelated register, so the bank matters.
///
/// Written by `v3d_idle_axi` (v3d_gem.c:40) with `STOP_REQ` on entry to
/// `v3d_power_suspend` (v3d_power.c:60), then polled on `STATUS` for the
/// outstanding-count fields plus `CFG_BUSY` to drain.
pub mod gmp {
    /// `V3D_GMP_STATUS(ver >= 71)` — HUB bank offset. v3d_regs.h:381.
    pub const V3D_GMP_STATUS: usize = 0x00600;
    /// `V3D_GMP_CFG(ver >= 71)` — HUB bank offset. v3d_regs.h:394.
    pub const V3D_GMP_CFG: usize = 0x00604;

    /// `V3D_GMP_STATUS_WR_COUNT_MASK` = `V3D_MASK(30, 24)`. v3d_regs.h:383.
    /// Number of outstanding writes queued on the AXI side.
    pub const V3D_GMP_STATUS_WR_COUNT_MASK: u32 = 0x7f << 24;
    /// `V3D_GMP_STATUS_RD_COUNT_MASK` = `V3D_MASK(22, 16)`. v3d_regs.h:385.
    /// Number of outstanding reads queued on the AXI side.
    pub const V3D_GMP_STATUS_RD_COUNT_MASK: u32 = 0x7f << 16;
    /// `V3D_GMP_STATUS_CFG_BUSY` = `BIT(3)`. v3d_regs.h:389.
    /// Configuration/table update in flight.
    pub const V3D_GMP_STATUS_CFG_BUSY: u32 = 1 << 3;

    /// `V3D_GMP_CFG_STOP_REQ` = `BIT(1)`. v3d_regs.h:397.
    /// Request the GMP to quiesce outstanding AXI transactions and refuse new
    /// ones; poll `STATUS` until `RD_COUNT | WR_COUNT | CFG_BUSY == 0`.
    pub const V3D_GMP_CFG_STOP_REQ: u32 = 1 << 1;

    /// The combined idle mask waited on by `v3d_idle_axi`
    /// (v3d_gem.c:45-48). Precomputed as a `const` so callers pass the
    /// polling helper a single word rather than OR-ing three at every call.
    pub const V3D_GMP_IDLE_MASK: u32 =
        V3D_GMP_STATUS_WR_COUNT_MASK | V3D_GMP_STATUS_RD_COUNT_MASK | V3D_GMP_STATUS_CFG_BUSY;

    const _: () = {
        // Bank ordering + field alignment sanity, compile-time like ctl.rs's
        // `const _: () = { assert!(...) }` idiom for compile-time invariants.
        assert!(V3D_GMP_STATUS < V3D_GMP_CFG);
        assert!(V3D_GMP_STATUS_WR_COUNT_MASK == 0x7f00_0000);
        assert!(V3D_GMP_STATUS_RD_COUNT_MASK == 0x007f_0000);
        assert!(V3D_GMP_STATUS_CFG_BUSY == 0x0000_0008);
        assert!(V3D_GMP_CFG_STOP_REQ == 0x0000_0002);
        // The three components of the idle mask must not overlap: a
        // spurious overlap would leave the poll waiting on the wrong bit.
        assert!(V3D_GMP_STATUS_WR_COUNT_MASK & V3D_GMP_STATUS_RD_COUNT_MASK == 0);
        assert!(V3D_GMP_STATUS_WR_COUNT_MASK & V3D_GMP_STATUS_CFG_BUSY == 0);
        assert!(V3D_GMP_STATUS_RD_COUNT_MASK & V3D_GMP_STATUS_CFG_BUSY == 0);
        assert!(
            V3D_GMP_IDLE_MASK
                == (V3D_GMP_STATUS_WR_COUNT_MASK
                    | V3D_GMP_STATUS_RD_COUNT_MASK
                    | V3D_GMP_STATUS_CFG_BUSY)
        );
    };
}
