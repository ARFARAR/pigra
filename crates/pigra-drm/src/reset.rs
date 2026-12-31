// SPDX-License-Identifier: GPL-2.0-only
//! Pi 5 GPU reset orchestration — mirrors the HW-side of v3d_gem.c `v3d_reset`
//! (7.2 lines 129–155) for V3D 7.1. Kernel-only branches (`v3d_idle_gca` — V3D < 41
//! only, `v3d_reset_by_bridge` / `reset_control_reset`, `v3d_perfmon_stop`,
//! trace_v3d_reset_*) are not mirrored here. `v3d_reset_v3d`'s HW poke stays
//! in the kernel wrapper (`pigra_v3d_reset_control_reset`).

#[cfg(test)]
use super::error::SmsError;
#[cfg(test)]
use super::{irq, sms};
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::ctl;

/// Recovery reset after a job timeout, over the three MMIO banks.
///
/// Runs a reduced subset of upstream `v3d_reset` (7.2 `v3d_gem.c:130-155`):
///
/// 1. `irq::mask_all` + `irq::clear_pending` (`v3d_irq_disable`; the kernel
///    runs `synchronize_irq` between them) — masks all IRQs so no spurious
///    events arrive while state is unstable.
/// 2. `sms::reset(sms_bank, wait_for)` — V3D 7.1 SMS reset; writes
///    `STATE = RESET_REQUEST` to `SMS_REE_CS`, which is the only path that
///    clears a wedged binner/render thread after a job timeout on V3D 7.1.
/// 3. `init_core(core, ver)` — rewrites the per-core invariant registers
///    (`CTL_L2TFLSTA` ← 0, `CTL_L2TFLEND` ← `u32::MAX`).
/// 4. `irq::enable(hub, core, ver)` — re-opens the IRQ mask.
///
/// # Errors
///
/// Returns `Err(SmsError::ResetStuckInTransient)` if the SMS state-machine is
/// still in `ISOLATING_FOR_RESET` or `RESETTING` when `wait_for` gives up.
///
/// # What is skipped vs upstream `v3d_reset`
///
/// - `v3d_reset_v3d`'s `reset_control_reset` (`v3d_gem.c:106`) — a kernel
///   framework call, made by the kernel wrapper (`reset_shim.c`).
/// - `v3d_mmu_set_page_table` (mirrored in `pigra-v3d-mmu::init`) — the
///   page-table address is a kernel-side static.
/// - the two log lines and `v3d_perfmon_stop` (`:134-135`, `:152`).
///
/// Test-only: the driver's reset is `recovery_reset_with_mmu`
/// (`kernel/v3d/drm.rs`), which runs all of upstream's `v3d_reset` in its
/// order, `reset_control_reset` included; there a failed `sms::reset` is
/// logged and carried on (upstream's `void v3d_reset_sms`), where this returns
/// `Err`.
#[cfg(test)]
pub fn pi5_recovery_with_sms<H, C, S>(
    hub_bank: &H,
    core_bank: &C,
    sms_bank: &S,
    ver: u32,
    wait_for: impl FnMut(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), SmsError>
where
    H: MmioBank,
    C: MmioBank,
    S: MmioBank,
{
    irq::mask_all(hub_bank, core_bank);
    irq::clear_pending(hub_bank, core_bank, ver);
    sms::reset(sms_bank, wait_for)?;
    init_core(core_bank, ver);
    irq::enable(hub_bank, core_bank, ver);
    Ok(())
}

/// Mirror of v3d_gem.c `v3d_init_core`. Writes the per-core invariant state
/// that upstream applies in `v3d_init_hw_state` — invoked after `sms::reset`
/// and before `irq::enable` in the kernel wrapper's `recovery_reset_with_mmu`,
/// and first in `runtime_ops::power_resume_tail` (runtime resume and probe).
///
/// Pi 5 is V3D 7.1 (>= 4.1) — the MISCCFG OVRTMUOUT write for V3D < 4.1 is
/// intentionally omitted.
pub fn init_core<C: MmioBank>(core_bank: &C, _ver: u32) {
    core_bank.write32(ctl::V3D_CTL_L2TFLSTA, 0);
    core_bank.write32(ctl::V3D_CTL_L2TFLEND, u32::MAX);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::error::SmsError;
    use crate::pigra_regs::{ctl, hub, sms};
    use pigra_test_bank::{RecordingBank, StatefulBank, looks};
    use std::collections::HashMap;

    /// Builds a hub StatefulBank whose read_hook returns stored state verbatim
    /// (0 for any unwritten register), so MMUC and MMU_CTL polls see no busy bits
    /// and exit on the first iteration.
    fn hub_bank_always_idle() -> StatefulBank {
        StatefulBank::new(HashMap::new(), |state, offset, _cur, _idx| {
            *state.get(&offset).unwrap_or(&0)
        })
    }

    /// Builds an SMS StatefulBank that returns IDLE on every read of REE_CS.
    fn sms_bank_idle() -> StatefulBank {
        StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_REE_CS {
                sms::state::IDLE
            } else {
                0
            }
        })
    }

    // ---- pi5_recovery_with_sms tests ----

    /// Happy path: all 3 banks receive expected register writes in the
    /// correct sequence (mask_all → clear_pending → sms::reset → init_core →
    /// enable).
    #[test]
    fn pi5_recovery_with_sms_writes_expected_registers() {
        let hub = hub_bank_always_idle();
        let core = RecordingBank::new();
        let sms = sms_bank_idle();

        let result = pi5_recovery_with_sms(&hub, &core, &sms, 71, looks(16));
        assert_eq!(result, Ok(()));

        // SMS bank: first write = RESET_REQUEST command to REE_CS.
        let sms_writes = sms.writes.borrow();
        assert_eq!(
            sms_writes[0],
            (
                sms::V3D_SMS_REE_CS,
                sms::state::RESET_REQUEST << sms::cs::STATE_SHIFT
            )
        );

        // Core bank: first write = MSK_SET(u32::MAX) from irq::mask_all.
        let core_writes = core.writes.borrow();
        assert_eq!(core_writes[0], (ctl::V3D_CTL_INT_MSK_SET, u32::MAX));
        // Last core write = CTL_INT_MSK_CLR from irq::enable.
        assert_eq!(core_writes.last().unwrap().0, ctl::V3D_CTL_INT_MSK_CLR);

        // Hub bank: first write = MSK_SET(u32::MAX) from irq::mask_all.
        let hub_writes = hub.writes.borrow();
        assert_eq!(hub_writes[0], (hub::V3D_HUB_INT_MSK_SET, u32::MAX));
        // Last hub write = HUB_INT_MSK_CLR from irq::enable.
        assert_eq!(hub_writes.last().unwrap().0, hub::V3D_HUB_INT_MSK_CLR);
    }

    /// init_core step writes CTL_L2TFLSTA ← 0 and CTL_L2TFLEND ← u32::MAX.
    #[test]
    fn pi5_recovery_with_sms_init_core_included() {
        use crate::pigra_regs::ctl::{V3D_CTL_L2TFLEND, V3D_CTL_L2TFLSTA};

        let hub = hub_bank_always_idle();
        let core = RecordingBank::new();
        let sms = sms_bank_idle();

        pi5_recovery_with_sms(&hub, &core, &sms, 71, looks(16)).unwrap();

        let core_writes = core.writes.borrow();
        let has_l2sta = core_writes
            .iter()
            .any(|&(reg, val)| reg == V3D_CTL_L2TFLSTA && val == 0);
        let has_l2end = core_writes
            .iter()
            .any(|&(reg, val)| reg == V3D_CTL_L2TFLEND && val == u32::MAX);
        assert!(has_l2sta, "L2TFLSTA ← 0 not found in core writes");
        assert!(has_l2end, "L2TFLEND ← u32::MAX not found in core writes");
    }

    #[test]
    fn init_core_v3d_71_skips_misccfg() {
        let bank = RecordingBank::new();
        init_core(&bank, 71);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0], (ctl::V3D_CTL_L2TFLSTA, 0));
        assert_eq!(writes[1], (ctl::V3D_CTL_L2TFLEND, u32::MAX));
    }

    /// Stuck SMS state-machine causes Err(SmsError::ResetStuckInTransient).
    #[test]
    fn pi5_recovery_with_sms_propagates_sms_stuck() {
        let hub = hub_bank_always_idle();
        let core = RecordingBank::new();
        let sms_stuck = StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == sms::V3D_SMS_REE_CS {
                sms::state::RESETTING
            } else {
                0
            }
        });

        let result = pi5_recovery_with_sms(&hub, &core, &sms_stuck, 71, looks(4));
        assert_eq!(result, Err(SmsError::ResetStuckInTransient));
    }
}
