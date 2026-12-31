// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
#![allow(unexpected_cfgs)]
// Kbuild compiles the #[path]-mounted copy as edition 2021 (`rust_common_flags` in the kernel
// Makefile), where this lint's let-chain fix does not parse; the kernel allows the lint too.
#![allow(clippy::collapsible_if)]
//! Register logic of the V3D 7.1 GPU driver (Raspberry Pi 5), mirroring
//! upstream `drivers/gpu/drm/v3d`: probe identification, IRQ decode, cache
//! maintenance, reset, job submission, perfmon and the CPU-job executors.
//!
//! `no_std`, all MMIO through `pigra_asm::MmioBank`; no locks, runtime PM or
//! allocation. The kernel module that mounts this crate is `kernel/v3d`.

// Dual-build alias for the workspace dependencies. In cargo, `pigra_asm` and
// `pigra_regs` come from the extern prelude (declared in Cargo.toml); we
// re-export them at our crate root so production sub-modules can use uniform
// `crate::pigra_asm::*` / `crate::pigra_regs::*` paths. In rust-for-linux
// Kbuild, this lib.rs is `#[path]`-mounted at `crate::mirror::inner` of the
// kernel-module crate, which declares its own `mod pigra_asm; mod pigra_regs;`
// at the kernel-crate root — so `crate::pigra_asm::*` resolves there
// directly. The `CONFIG_RUST` cfg flag is set by Kbuild only and never by
// cargo, making it the build-context discriminator.
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_asm;
#[cfg(not(CONFIG_RUST))]
pub use ::pigra_regs;

#[cfg(feature = "asm-canary")]
pub mod asm_canary;
pub mod cache;
pub mod cpu_job;
pub mod error;
pub mod gmp;
pub mod irq;
pub mod overflow;
pub mod perfmon;
pub mod probe;
pub mod reset;
pub mod sms;
pub mod submit;
pub mod tee;
pub mod tfu;
pub mod timeout;
pub mod wait;

#[cfg(test)]
mod util;

pub use error::{
    CacheError, GmpError, MmuError, PerfmonError, ProbeError, SmsError, SubmitError, TeeError,
};
pub use irq::{
    CoreIrqEvents, HubIrqEvents, MmuViolation, MmuViolationKind, v3d4x_axi_client, v3d71_axi_client,
};
pub use perfmon::{V3D_V71_COUNTER_DESCS, perfmon_capture, perfmon_start, perfmon_stop_capture};
pub use probe::{V3dInfo, ip_rev_from_ident3, probe};
pub use reset::init_core;
pub use submit::SubmitCl;
pub use tfu::{SubmitTfu, submit_tfu_arm_v71};

use crate::pigra_regs::hub::ident1;

/// Decoded `V3D_HUB_IDENT1` view.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HubIdent1 {
    pub n_cores: u32,
    pub n_hosts: u32,
    pub revision: u32,
    pub tech_version: u32,
    pub with_mso: bool,
    pub with_tsy: bool,
    pub with_tfu: bool,
    pub with_l3c: bool,
}

impl HubIdent1 {
    pub const fn from_raw(val: u32) -> Self {
        Self {
            n_cores: (val & ident1::NCORES_MASK) >> ident1::NCORES_SHIFT,
            n_hosts: (val & ident1::NHOSTS_MASK) >> ident1::NHOSTS_SHIFT,
            revision: (val & ident1::REV_MASK) >> ident1::REV_SHIFT,
            tech_version: (val & ident1::TVER_MASK) >> ident1::TVER_SHIFT,
            with_mso: val & ident1::WITH_MSO != 0,
            with_tsy: val & ident1::WITH_TSY != 0,
            with_tfu: val & ident1::WITH_TFU != 0,
            with_l3c: val & ident1::WITH_L3C != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ident1_decodes_known_pi5_layout() {
        // Plausible Pi 5 IDENT1 word: TFU + L3C present, 1 core, 1 host, rev 0, tver 7.
        let val = ident1::WITH_TFU
            | ident1::WITH_L3C
            | (1 << ident1::NCORES_SHIFT)
            | (1 << ident1::NHOSTS_SHIFT)
            | 7;
        let d = HubIdent1::from_raw(val);
        assert_eq!(d.n_cores, 1);
        assert_eq!(d.n_hosts, 1);
        assert_eq!(d.revision, 0);
        assert_eq!(d.tech_version, 7);
        assert!(d.with_tfu && d.with_l3c);
        assert!(!d.with_mso && !d.with_tsy);
    }
}
