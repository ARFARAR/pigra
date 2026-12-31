// SPDX-License-Identifier: GPL-2.0-only
//! V3D 7.1+ TFU (Texture Format Unit) job arm.
//!
//! Mirrors the register block of upstream `v3d_tfu_job_run` (7.2
//! `v3d_sched.c:323-341`).
//! The job runs on the TFU drm_sched scheduler: its run arms the hardware via
//! `tfu_arm` (`kernel/v3d/drm.rs`), and the HUB IRQ handler signals the run's
//! hardware fence when `V3D_HUB_INT_TFUC` fires, as upstream's `v3d_hub_irq`.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::tfu;

/// Snapshot of the UAPI `struct drm_v3d_submit_tfu` fields that get written
/// directly into V3D HW. Pigra's UAPI handler copies these out of the raw
/// ioctl arg into this typed struct before arming.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SubmitTfu {
    pub icfg: u32,
    pub iia: u32,
    pub iis: u32,
    pub ica: u32,
    pub iua: u32,
    pub ioa: u32,
    pub ios: u32,
    /// V3D 7.1+ image output config (`v71.ioc` in UAPI). Ignored on pre-7.1.
    pub ioc: u32,
    pub coef: [u32; 4],
}

/// Program the TFU registers in upstream-mandated order. The final write to
/// `V3D_TFU_ICFG` (with the `ICFG_IOC` bit OR'd in) kicks off the job.
/// All writes target the HUB MMIO region (upstream `V3D_WRITE` =
/// `v3d->hub_regs`, see `v3d_drv.h:305`).
///
/// V3D 7.1+ always writes all four coefficients (upstream
/// `v3d_sched.c:321-325` predicates on `v3d->ver >= V3D_GEN_71`).
pub fn submit_tfu_arm_v71<H: MmioBank>(hub: &H, job: &SubmitTfu) {
    hub.write32(tfu::V3D_TFU_IIA, job.iia);
    hub.write32(tfu::V3D_TFU_IIS, job.iis);
    hub.write32(tfu::V3D_TFU_ICA, job.ica);
    hub.write32(tfu::V3D_TFU_IUA, job.iua);
    hub.write32(tfu::V3D_TFU_IOA, job.ioa);
    hub.write32(tfu::V3D_TFU_IOC, job.ioc);
    hub.write32(tfu::V3D_TFU_IOS, job.ios);
    hub.write32(tfu::V3D_TFU_COEF0, job.coef[0]);
    hub.write32(tfu::V3D_TFU_COEF1, job.coef[1]);
    hub.write32(tfu::V3D_TFU_COEF2, job.coef[2]);
    hub.write32(tfu::V3D_TFU_COEF3, job.coef[3]);
    hub.write32(tfu::V3D_TFU_ICFG, job.icfg | tfu::ICFG_IOC);
}

#[cfg(test)]
mod tests {
    use super::*;
    use pigra_test_bank::RecordingBank;

    fn sample_job() -> SubmitTfu {
        SubmitTfu {
            icfg: 0x0001_2340,
            iia: 0x1000_0000,
            iis: 0x0000_0080,
            ica: 0x2000_0000,
            iua: 0x3000_0000,
            ioa: 0x4000_0000,
            ios: 0x0080_0080,
            ioc: 0x0000_0001,
            coef: [0xa, 0xb, 0xc, 0xd],
        }
    }

    #[test]
    fn arms_emit_twelve_writes_in_upstream_order() {
        let bank = RecordingBank::new();
        let job = sample_job();
        submit_tfu_arm_v71(&bank, &job);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 12, "expected 12 register writes");
        assert_eq!(writes[0], (tfu::V3D_TFU_IIA, job.iia));
        assert_eq!(writes[1], (tfu::V3D_TFU_IIS, job.iis));
        assert_eq!(writes[2], (tfu::V3D_TFU_ICA, job.ica));
        assert_eq!(writes[3], (tfu::V3D_TFU_IUA, job.iua));
        assert_eq!(writes[4], (tfu::V3D_TFU_IOA, job.ioa));
        assert_eq!(writes[5], (tfu::V3D_TFU_IOC, job.ioc));
        assert_eq!(writes[6], (tfu::V3D_TFU_IOS, job.ios));
        assert_eq!(writes[7], (tfu::V3D_TFU_COEF0, job.coef[0]));
        assert_eq!(writes[8], (tfu::V3D_TFU_COEF1, job.coef[1]));
        assert_eq!(writes[9], (tfu::V3D_TFU_COEF2, job.coef[2]));
        assert_eq!(writes[10], (tfu::V3D_TFU_COEF3, job.coef[3]));
    }

    #[test]
    fn icfg_is_last_write_and_has_ioc_bit() {
        let bank = RecordingBank::new();
        let job = sample_job();
        submit_tfu_arm_v71(&bank, &job);
        let writes = bank.writes.borrow();
        let (off, val) = writes[11];
        assert_eq!(off, tfu::V3D_TFU_ICFG);
        assert_eq!(val, job.icfg | tfu::ICFG_IOC);
        assert!(val & tfu::ICFG_IOC != 0, "ICFG_IOC kick bit missing");
    }
}
