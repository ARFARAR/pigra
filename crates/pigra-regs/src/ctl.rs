// SPDX-License-Identifier: GPL-2.0-only
//! Per-V3D-core control registers; offsets relative to the CORE bank base.
//! Mirrors v3d_regs.h `V3D_CTL_*`.

/// Core identification word 0. Mirrors `V3D_CTL_IDENT0` in v3d_regs.h.
pub const V3D_CTL_IDENT0: usize = 0x00000;
/// Core identification word 1. Mirrors `V3D_CTL_IDENT1` in v3d_regs.h.
pub const V3D_CTL_IDENT1: usize = 0x00004;
/// Core identification word 2. Mirrors `V3D_CTL_IDENT2` in v3d_regs.h.
pub const V3D_CTL_IDENT2: usize = 0x00008;
/// Miscellaneous configuration. Mirrors `V3D_CTL_MISCCFG` in v3d_regs.h.
pub const V3D_CTL_MISCCFG: usize = 0x00018;
/// L2T flush start address. Mirrors `V3D_CTL_L2TFLSTA` in v3d_regs.h.
pub const V3D_CTL_L2TFLSTA: usize = 0x00034;
/// L2T flush end address. Mirrors `V3D_CTL_L2TFLEND` in v3d_regs.h.
pub const V3D_CTL_L2TFLEND: usize = 0x00038;
/// Core error status. Mirrors `V3D_ERR_STAT` (`v3d_regs.h:500`), read
/// once per GPU reset for its `V3D_ERR_STAT: 0x%08x` line (`v3d_gem.c:135`).
pub const V3D_ERR_STAT: usize = 0x00f20;

/// `V3D_CTL_MISCCFG` field bits.
pub mod misccfg {
    /// Overrides the TMU output type to use the uniform config field.
    /// Mirrors `V3D_MISCCFG_OVRTMUOUT` = BIT(0).
    pub const OVRTMUOUT: u32 = 1;
}

/// L2 cache control. Mirrors `V3D_CTL_L2CACTL` in v3d_regs.h.
pub const V3D_CTL_L2CACTL: usize = 0x00020;
/// Slice cache control. Mirrors `V3D_CTL_SLCACTL` in v3d_regs.h.
pub const V3D_CTL_SLCACTL: usize = 0x00024;
/// L2T cache control. Mirrors `V3D_CTL_L2TCACTL` in v3d_regs.h.
pub const V3D_CTL_L2TCACTL: usize = 0x00030;

/// `V3D_CTL_L2CACTL` field bits. V3D < 33 only.
pub mod l2cactl {
    pub const L2CCLR: u32 = 1 << 2;
    pub const L2CDIS: u32 = 1 << 1;
    pub const L2CENA: u32 = 1;
}

/// `V3D_CTL_SLCACTL` field layout. Each 4-bit field per slice cache type.
pub mod slcactl {
    pub const TVCCS_SHIFT: u32 = 24;
    pub const TVCCS_MASK: u32 = 0xf << TVCCS_SHIFT;
    pub const TDCCS_SHIFT: u32 = 16;
    pub const TDCCS_MASK: u32 = 0xf << TDCCS_SHIFT;
    pub const UCC_SHIFT: u32 = 8;
    pub const UCC_MASK: u32 = 0xf << UCC_SHIFT;
    pub const ICC_SHIFT: u32 = 0;
    pub const ICC_MASK: u32 = 0xf;

    /// Value the C `v3d_invalidate_slices` writes into every 4-bit field
    /// (mirrors the `V3D_SET_FIELD(0xf, ...)` calls).
    pub const INVALIDATE_ALL: u32 = 0xf;
}

/// `V3D_CTL_L2TCACTL` field layout.
pub mod l2tcactl {
    /// TMU write-combiner flush. Busy bit + flush request live in the same write.
    pub const TMUWCF: u32 = 1 << 8;
    /// L2T flush busy / request bit.
    pub const L2TFLS: u32 = 1;

    pub const FLM_SHIFT: u32 = 1;
    pub const FLM_MASK: u32 = 0x3 << FLM_SHIFT;

    /// Flush mode: invalidate cache lines.
    pub const FLM_FLUSH: u32 = 0;
    /// Flush mode: remove cache lines without writing dirty lines back.
    pub const FLM_CLEAR: u32 = 1;
    /// Flush mode: write back dirty lines, mark clean, do not invalidate.
    pub const FLM_CLEAN: u32 = 2;
}

/// Interrupt status register. Mirrors `V3D_CTL_INT_STS` in v3d_regs.h.
pub const V3D_CTL_INT_STS: usize = 0x00050;
/// Interrupt set register. Mirrors `V3D_CTL_INT_SET` in v3d_regs.h.
pub const V3D_CTL_INT_SET: usize = 0x00054;
/// Interrupt clear register. Mirrors `V3D_CTL_INT_CLR` in v3d_regs.h.
pub const V3D_CTL_INT_CLR: usize = 0x00058;
/// Interrupt mask status register. Mirrors `V3D_CTL_INT_MSK_STS` in v3d_regs.h.
pub const V3D_CTL_INT_MSK_STS: usize = 0x0005c;
/// Interrupt mask set register. Mirrors `V3D_CTL_INT_MSK_SET` in v3d_regs.h.
pub const V3D_CTL_INT_MSK_SET: usize = 0x00060;
/// Interrupt mask clear register. Mirrors `V3D_CTL_INT_MSK_CLR` in v3d_regs.h.
pub const V3D_CTL_INT_MSK_CLR: usize = 0x00064;

/// `V3D_CTL_INT_*` bit positions and version-dependent helpers.
pub mod int {
    /// Mirrors `V3D_INT_GMPV` = BIT(5). Present only on V3D < 71.
    pub const GMPV: u32 = 1 << 5;
    /// Mirrors `V3D_INT_TRFB` = BIT(4).
    pub const TRFB: u32 = 1 << 4;
    /// Mirrors `V3D_INT_SPILLUSE` = BIT(3).
    pub const SPILLUSE: u32 = 1 << 3;
    /// Mirrors `V3D_INT_OUTOMEM` = BIT(2).
    pub const OUTOMEM: u32 = 1 << 2;
    /// Mirrors `V3D_INT_FLDONE` = BIT(1).
    pub const FLDONE: u32 = 1 << 1;
    /// Mirrors `V3D_INT_FRDONE` = BIT(0).
    pub const FRDONE: u32 = 1;

    /// `V3D_INT_CSDDONE(ver)`: BIT(6) on V3D >= 7.1, BIT(7) on V3D < 7.1.
    pub const fn csddone(ver: u32) -> u32 {
        if ver >= super::super::gens::V3D_GEN_71 {
            1 << 6
        } else {
            1 << 7
        }
    }

    /// `V3D_INT_PCTR(ver)`: BIT(5) on V3D >= 7.1, BIT(6) on V3D < 7.1.
    pub const fn pctr(ver: u32) -> u32 {
        if ver >= super::super::gens::V3D_GEN_71 {
            1 << 5
        } else {
            1 << 6
        }
    }
}

/// V3D CLE (Command List Executor) per-core registers; offsets relative to the CORE bank base.
/// Mirrors `V3D_CLE_*` in v3d_regs.h. `pigra_drm::submit` starts binner (CT0) and render (CT1) jobs
/// with them.
pub mod cle {
    /// `V3D_CLE_CT0QTS` — binner tile-state base + enable flag. v3d_regs.h:319.
    pub const V3D_CLE_CT0QTS: usize = 0x0015c;
    /// `V3D_CLE_CT0QBA` — binner CL base address. v3d_regs.h:321.
    pub const V3D_CLE_CT0QBA: usize = 0x00160;
    /// `V3D_CLE_CT1QBA` — render CL base address. v3d_regs.h:322.
    pub const V3D_CLE_CT1QBA: usize = 0x00164;
    /// `V3D_CLE_CT0QEA` — binner CL end address; write triggers binner. v3d_regs.h:324.
    pub const V3D_CLE_CT0QEA: usize = 0x00168;
    /// `V3D_CLE_CT1QEA` — render CL end address; write triggers render. v3d_regs.h:325.
    pub const V3D_CLE_CT1QEA: usize = 0x0016c;
    /// `V3D_CLE_CT0QMA` — binner tile-allocation memory base. v3d_regs.h:327.
    pub const V3D_CLE_CT0QMA: usize = 0x00170;
    /// `V3D_CLE_CT0QMS` — binner tile-allocation memory size. v3d_regs.h:328.
    pub const V3D_CLE_CT0QMS: usize = 0x00174;

    // Thread state registers. The drivers only read them; no upstream path writes them for a job
    // either.
    /// `V3D_CLE_CT1CS` — render thread control/status. v3d_regs.h:293.
    pub const V3D_CLE_CT1CS: usize = 0x00104;
    /// `V3D_CLE_CT0EA` — binner thread end address (live). v3d_regs.h:295.
    /// Read-only diagnostic; no submit path reads it.
    pub const V3D_CLE_CT0EA: usize = 0x00108;
    /// `V3D_CLE_CT1EA` — render thread end address (live). v3d_regs.h:296.
    /// Read-only diagnostic, printed when a render job times out.
    pub const V3D_CLE_CT1EA: usize = 0x0010c;
    /// `V3D_CLE_CT0CA` — binner thread current address (live). v3d_regs.h:298.
    pub const V3D_CLE_CT0CA: usize = 0x00110;
    /// `V3D_CLE_CT1CA` — render thread current address (live). v3d_regs.h:299.
    pub const V3D_CLE_CT1CA: usize = 0x00114;
    /// `V3D_CLE_CT0RA` — binner thread return address. v3d_regs.h:301.
    /// Read by the timeout progress gate (`v3d_sched.c:733`, `CTNRA(V3D_BIN)`).
    pub const V3D_CLE_CT0RA: usize = 0x00118;
    /// `V3D_CLE_CT1RA` — render thread return address. v3d_regs.h:302.
    pub const V3D_CLE_CT1RA: usize = 0x0011c;
    /// `V3D_CLE_CT1LC` — render thread literal counter. v3d_regs.h:305.
    pub const V3D_CLE_CT1LC: usize = 0x00124;
    /// `V3D_CLE_CT1PC` — render thread primitive counter. v3d_regs.h:307.
    pub const V3D_CLE_CT1PC: usize = 0x0012c;

    /// `V3D_CLE_CT0QTS_ENABLE` = BIT(1). v3d_regs.h:320.
    pub const CT0QTS_ENABLE: u32 = 1 << 1;

    const _: () = {
        assert!(V3D_CLE_CT0QTS < V3D_CLE_CT0QBA);
        assert!(V3D_CLE_CT0QBA < V3D_CLE_CT1QBA);
        assert!(V3D_CLE_CT1QBA < V3D_CLE_CT0QEA);
        assert!(V3D_CLE_CT0QEA < V3D_CLE_CT1QEA);
        assert!(V3D_CLE_CT1QEA < V3D_CLE_CT0QMA);
        assert!(V3D_CLE_CT0QMA < V3D_CLE_CT0QMS);
        // CT diag-only registers: ascending offsets (sanity).
        assert!(V3D_CLE_CT1CS < V3D_CLE_CT0EA);
        assert!(V3D_CLE_CT0EA < V3D_CLE_CT1EA);
        assert!(V3D_CLE_CT1EA < V3D_CLE_CT0CA);
        assert!(V3D_CLE_CT0CA < V3D_CLE_CT1CA);
        assert!(V3D_CLE_CT1CA < V3D_CLE_CT0RA);
        assert!(V3D_CLE_CT0RA < V3D_CLE_CT1RA);
        assert!(V3D_CLE_CT1RA < V3D_CLE_CT1LC);
        assert!(V3D_CLE_CT1LC < V3D_CLE_CT1PC);
        assert!(V3D_CLE_CT1PC < V3D_CLE_CT1QBA);
    };
}

/// V3D PTB (Primitive/Tile Binner) per-core registers. Mirrors `V3D_PTB_*` (v3d_regs.h:339-342).
/// `pigra_drm::submit::submit_cl_arm_bin` clears the overflow-memory tracking with them before each
/// binner job, as v3d_sched.c does. Without that write the binner still sees the overflow pool of
/// the previous job, and a second job stops at `CT0CA == CT0QBA` (seen on a BCM2712).
pub mod ptb {
    /// `V3D_PTB_BPOA` — binner overflow allocation base address. v3d_regs.h:341.
    pub const V3D_PTB_BPOA: usize = 0x00308;
    /// `V3D_PTB_BPOS` — binner overflow allocation size. v3d_regs.h:342.
    /// Writing 0 here at submit entry clears any stale overflow tracking
    /// from a previous job.
    pub const V3D_PTB_BPOS: usize = 0x0030c;

    const _: () = {
        assert!(V3D_PTB_BPOA < V3D_PTB_BPOS);
    };
}
