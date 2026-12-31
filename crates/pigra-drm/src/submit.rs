// SPDX-License-Identifier: GPL-2.0-only
//! V3D CL (Command List) submission — the MMIO arm writes of upstream
//! `v3d_bin_job_run` / `v3d_render_job_run` (7.2 `v3d_sched.c:194-304`).
//! Production (`kernel/v3d/drm.rs`) calls [`submit_cl_arm_bin`] and
//! [`submit_cl_arm_render`] from the BIN and RENDER scheduler jobs' run,
//! completed by the core IRQ; those two are what `pigra-cref`'s parity test
//! compares against the C reference. The synchronous poller `submit_cl_sync`
//! is test-only.

#[cfg(test)]
use super::error::SubmitError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::ctl::cle::{
    CT0QTS_ENABLE, V3D_CLE_CT0QBA, V3D_CLE_CT0QEA, V3D_CLE_CT0QMA, V3D_CLE_CT0QMS, V3D_CLE_CT0QTS,
    V3D_CLE_CT1QBA, V3D_CLE_CT1QEA,
};
#[cfg(test)]
use crate::pigra_regs::ctl::{V3D_CTL_INT_CLR, int::FLDONE};

/// Parameters of one CL submission (one bin + one render arm).
///
/// Caller-supplied V3D virtual addresses (the V3D MMU's, as upstream's
/// `drm_v3d_submit_cl` carries them). `qma`/`qms`/`qts` may be
/// zero — in that case the corresponding register writes are skipped (matches
/// upstream `v3d_bin_job_run`, 7.2 `v3d_sched.c:219-228`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubmitCl {
    pub bcl_start: u32,
    pub bcl_end: u32,
    pub rcl_start: u32,
    pub rcl_end: u32,
    pub qma: u32,
    pub qms: u32,
    pub qts: u32,
    pub flush_cache: bool,
}

/// Cache invalidate + binner trigger writes — upstream's `v3d_bin_job_run`
/// register writes after its `queue_lock` section. The BIN scheduler's job run
/// calls it; the core IRQ's FLDONE completes the run.
///
/// The `V3D_PTB_BPOS = 0` of that lock section (`v3d_sched.c:191-197`) is not
/// here: it is [`super::overflow::clear_bin_overflow`], which the kernel
/// wrapper writes under the BIN slot's spinlock when it publishes the bin,
/// i.e. before this function runs.
///
/// Write sequence (when `qma != 0` and `qts != 0`):
/// 1. `cache::invalidate(core)` — unconditional (mirrors upstream
///    `v3d_invalidate_caches` called from `v3d_bin_job_run` at
///    `v3d_sched.c:199`; the `flush_cache` field is informational only).
/// 2. `CT0QMA = qma`, `CT0QMS = qms` (if `qma != 0`).
/// 3. `CT0QTS = CT0QTS_ENABLE | qts` (if `qts != 0`).
/// 4. `CT0QBA = bcl_start`, `CT0QEA = bcl_end` (binner triggers on QEA write).
///
/// `INT_CLR` is not written here: a render may be running and its completion
/// would be lost. Upstream acks only in `v3d_irq` (`v3d_irq.c:113-115`).
///
/// `_ver` is reserved for future V3D-gen branching (Pi 5 / V3D 7.1 only).
pub fn submit_cl_arm_bin<C: MmioBank>(core: &C, _ver: u32, job: &SubmitCl) {
    // Unconditional cache invalidate: mirrors upstream `v3d_bin_job_run`
    // (v3d_sched.c:199), which calls `v3d_invalidate_caches(v3d)` without any
    // userspace flag gate. The `DRM_V3D_SUBMIT_CL_FLUSH_CACHE` flag in
    // upstream `v3d_submit.c:1166+` queues a separate post-render cache-clean
    // job (`V3D_CACHE_CLEAN`); it does not gate the per-job invalidate. That
    // clean job is the kernel's CACHE_CLEAN queue (`kernel/v3d/drm.rs`
    // `cl_clean_run`), so the `flush_cache` field is informational here.
    super::cache::invalidate(core);

    if job.qma != 0 {
        core.write32(V3D_CLE_CT0QMA, job.qma);
        core.write32(V3D_CLE_CT0QMS, job.qms);
    }
    if job.qts != 0 {
        core.write32(V3D_CLE_CT0QTS, CT0QTS_ENABLE | job.qts);
    }

    core.write32(V3D_CLE_CT0QBA, job.bcl_start);
    core.write32(V3D_CLE_CT0QEA, job.bcl_end);
}

/// Render-thread trigger writes — upstream's `v3d_render_job_run` register
/// writes. The RENDER scheduler's job run calls it; the core IRQ acks and
/// completes FRDONE.
///
/// Emits exactly four writes (mirrors upstream `v3d_render_job_run` at
/// `v3d_sched.c:275-297`): L2TCACTL flush + SLCACTL invalidate
/// (unconditional; the `flush_cache` field is informational only), then
/// `CT1QBA = rcl_start`, `CT1QEA = rcl_end`.
///
/// `_ver` is reserved for future V3D-gen branching (Pi 5 / V3D 7.1 only).
pub fn submit_cl_arm_render<C: MmioBank>(core: &C, _ver: u32, job: &SubmitCl) {
    // Unconditional cache invalidate: mirrors upstream `v3d_render_job_run`
    // (v3d_sched.c:257), which calls `v3d_invalidate_caches(v3d)` without any
    // userspace flag gate.
    // `flush_cache` is not acted on here: the post-render cache clean is a
    // polling op (`cache::clean`) run by the CACHE_CLEAN job that follows the
    // render (kernel/v3d/drm.rs `cl_clean_run`) — upstream's separate
    // V3D_CACHE_CLEAN job, not the CL arm path.
    let _ = job.flush_cache;
    super::cache::invalidate(core);
    core.write32(V3D_CLE_CT1QBA, job.rcl_start);
    core.write32(V3D_CLE_CT1QEA, job.rcl_end);
}

/// Issues one synchronous CL submission against `core`. Polls `V3D_CTL_INT_STS`
/// for `FLDONE` then `FRDONE`, acking each before returning.
///
/// Sequence (mirror of `v3d_bin_job_run` + `v3d_render_job_run`,
/// `v3d_sched.c:186-289`):
/// 0. `V3D_PTB_BPOS = 0` ([`super::overflow::clear_bin_overflow`], the bin's
///    publish section `:191-197`, which the live path writes under the BIN
///    slot's lock before the arm).
/// 1. `cache::invalidate(core)` — unconditional (mirrors upstream;
///    infallible; V3D >= 41 path, no polling).
/// 2. If `qma != 0`: write `CT0QMA = qma`, `CT0QMS = qms`.
/// 3. If `qts != 0`: write `CT0QTS = CT0QTS_ENABLE | qts`.
/// 4. Write `CT0QBA = bcl_start`, `CT0QEA = bcl_end` (binner triggers on QEA write).
/// 5. Poll INT_STS for FLDONE up to `max_iters` → `Err(BinTimeout)`.
/// 6. Ack: `INT_CLR = FLDONE`.
/// 7. `cache::invalidate(core)`, then write `CT1QBA = rcl_start`, `CT1QEA = rcl_end`
///    (render triggers on QEA write).
/// 8. Poll INT_STS for FRDONE up to `max_iters` → `Err(RenderTimeout)`. Ack `FRDONE`.
///
/// Test-only: the kernel arms the two halves from their drm_sched `run_job`
/// and completes on the IRQ, never by `INT_STS` polls. A unit-test driver for
/// the two arm functions; the `INT_CLR = FLDONE`/`FRDONE` acks below have no
/// upstream analogue (upstream acks only in `v3d_irq`, `v3d_irq.c:115`).
#[cfg(test)]
pub fn submit_cl_sync<C: MmioBank>(
    core: &C,
    ver: u32,
    job: &SubmitCl,
    max_iters: u32,
) -> Result<(), SubmitError> {
    use super::util::poll_set;
    use crate::pigra_regs::ctl::{V3D_CTL_INT_STS, int::FRDONE};

    super::overflow::clear_bin_overflow(core);
    submit_cl_arm_bin(core, ver, job);
    poll_set(core, V3D_CTL_INT_STS, FLDONE, max_iters).map_err(|_| SubmitError::BinTimeout)?;
    core.write32(V3D_CTL_INT_CLR, FLDONE);

    submit_cl_arm_render(core, ver, job);
    poll_set(core, V3D_CTL_INT_STS, FRDONE, max_iters).map_err(|_| SubmitError::RenderTimeout)?;
    core.write32(V3D_CTL_INT_CLR, FRDONE);

    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::collections::HashMap;

    use crate::error::SubmitError;
    use crate::pigra_regs::ctl::{
        V3D_CTL_INT_CLR, V3D_CTL_INT_STS,
        cle::{
            CT0QTS_ENABLE, V3D_CLE_CT0QBA, V3D_CLE_CT0QEA, V3D_CLE_CT0QMA, V3D_CLE_CT0QMS,
            V3D_CLE_CT0QTS, V3D_CLE_CT1QBA, V3D_CLE_CT1QEA,
        },
        int::{FLDONE, FRDONE},
    };
    use pigra_test_bank::{RecordingBank, StatefulBank};

    use super::*;

    fn make_job(flush_cache: bool) -> SubmitCl {
        SubmitCl {
            bcl_start: 0x1000,
            bcl_end: 0x2000,
            rcl_start: 0x3000,
            rcl_end: 0x4000,
            qma: 0xA000,
            qms: 0x1000,
            qts: 0x5000,
            flush_cache,
        }
    }

    /// Returns a StatefulBank whose INT_STS reads return FLDONE on the first
    /// read, then FRDONE on every subsequent read. Used for the happy-path tests.
    fn bank_fldone_then_frdone() -> StatefulBank {
        StatefulBank::new(HashMap::new(), |_state, offset, _cur, global_idx| {
            if offset != V3D_CTL_INT_STS {
                return 0;
            }
            // First read of INT_STS returns FLDONE so the bin poll succeeds
            // immediately; subsequent reads return FRDONE for the render poll.
            if global_idx == 0 { FLDONE } else { FRDONE }
        })
    }

    /// Full submission with `qma != 0`, `qts != 0` and the unconditional cache
    /// invalidate produces exactly 14 writes in the correct order.
    #[test]
    fn submit_full_writes_14_register_sequence_with_qma_qts_nonzero() {
        use crate::pigra_regs::ctl::{
            V3D_CTL_L2TCACTL, V3D_CTL_SLCACTL, l2tcactl, ptb::V3D_PTB_BPOS, slcactl,
        };

        let job = make_job(false); // flush_cache=false; the invalidate is unconditional
        let bank = bank_fldone_then_frdone();

        submit_cl_sync(&bank, 71, &job, 16).expect("submit_cl_sync failed");

        let writes = bank.writes.borrow();
        // BPOS(1) + bin-cache(2) + CT0QMA(1) + CT0QMS(1) + CT0QTS(1) +
        // CT0QBA(1) + CT0QEA(1) + INT_CLR-FLDONE(1) + render-cache(2) +
        // CT1QBA(1) + CT1QEA(1) + INT_CLR-FRDONE(1) = 14.
        assert_eq!(
            writes.len(),
            14,
            "expected exactly 14 writes (cache unconditional), got: {writes:?}"
        );

        let expected_l2t = l2tcactl::L2TFLS | (l2tcactl::FLM_FLUSH << l2tcactl::FLM_SHIFT);
        let expected_slc = (slcactl::INVALIDATE_ALL << slcactl::TVCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::TDCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::UCC_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::ICC_SHIFT);

        assert_eq!(writes[0], (V3D_PTB_BPOS, 0), "BPOS=0 prelude");
        assert_eq!(writes[1], (V3D_CTL_L2TCACTL, expected_l2t), "bin L2T flush");
        assert_eq!(writes[2], (V3D_CTL_SLCACTL, expected_slc), "bin SLC inv");
        assert_eq!(writes[3], (V3D_CLE_CT0QMA, 0xA000), "CT0QMA");
        assert_eq!(writes[4], (V3D_CLE_CT0QMS, 0x1000), "CT0QMS");
        assert_eq!(
            writes[5],
            (V3D_CLE_CT0QTS, CT0QTS_ENABLE | 0x5000),
            "CT0QTS"
        );
        assert_eq!(writes[6], (V3D_CLE_CT0QBA, 0x1000), "CT0QBA");
        assert_eq!(
            writes[7],
            (V3D_CLE_CT0QEA, 0x2000),
            "CT0QEA triggers binner"
        );
        assert_eq!(writes[8], (V3D_CTL_INT_CLR, FLDONE), "FLDONE ack");
        assert_eq!(
            writes[9],
            (V3D_CTL_L2TCACTL, expected_l2t),
            "render L2T flush"
        );
        assert_eq!(
            writes[10],
            (V3D_CTL_SLCACTL, expected_slc),
            "render SLC inv"
        );
        assert_eq!(writes[11], (V3D_CLE_CT1QBA, 0x3000), "CT1QBA");
        assert_eq!(
            writes[12],
            (V3D_CLE_CT1QEA, 0x4000),
            "CT1QEA triggers render"
        );
        assert_eq!(writes[13], (V3D_CTL_INT_CLR, FRDONE), "FRDONE ack");
    }

    /// When `qma == 0` and `qts == 0`, the three tile-state writes are skipped;
    /// total is 11 (BPOS=0 + bin cache + CT0QBA/QEA + FLDONE ack + render
    /// cache + CT1QBA/QEA + FRDONE ack).
    #[test]
    fn submit_skips_qma_qts_when_zero() {
        use crate::pigra_regs::ctl::{
            V3D_CTL_L2TCACTL, V3D_CTL_SLCACTL, l2tcactl, ptb::V3D_PTB_BPOS, slcactl,
        };

        let job = SubmitCl {
            bcl_start: 0x1000,
            bcl_end: 0x2000,
            rcl_start: 0x3000,
            rcl_end: 0x4000,
            qma: 0,
            qms: 0,
            qts: 0,
            flush_cache: false,
        };
        let bank = bank_fldone_then_frdone();

        submit_cl_sync(&bank, 71, &job, 16).expect("submit_cl_sync failed");

        let writes = bank.writes.borrow();
        // BPOS(1) + bin-cache(2) + CT0QBA(1) + CT0QEA(1) + INT_CLR-FLDONE(1) +
        // render-cache(2) + CT1QBA(1) + CT1QEA(1) + INT_CLR-FRDONE(1) = 11.
        assert_eq!(
            writes.len(),
            11,
            "expected 11 writes (no QMA/QMS/QTS, cache unconditional), got: {writes:?}"
        );

        let expected_l2t = l2tcactl::L2TFLS | (l2tcactl::FLM_FLUSH << l2tcactl::FLM_SHIFT);
        let expected_slc = (slcactl::INVALIDATE_ALL << slcactl::TVCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::TDCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::UCC_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::ICC_SHIFT);

        assert_eq!(writes[0], (V3D_PTB_BPOS, 0), "BPOS=0 prelude");
        assert_eq!(writes[1], (V3D_CTL_L2TCACTL, expected_l2t), "bin L2T flush");
        assert_eq!(writes[2], (V3D_CTL_SLCACTL, expected_slc), "bin SLC inv");
        assert_eq!(writes[3], (V3D_CLE_CT0QBA, 0x1000), "CT0QBA");
        assert_eq!(writes[4], (V3D_CLE_CT0QEA, 0x2000), "CT0QEA");
        assert_eq!(writes[5], (V3D_CTL_INT_CLR, FLDONE), "FLDONE ack");
        assert_eq!(
            writes[6],
            (V3D_CTL_L2TCACTL, expected_l2t),
            "render L2T flush"
        );
        assert_eq!(writes[7], (V3D_CTL_SLCACTL, expected_slc), "render SLC inv");
        assert_eq!(writes[8], (V3D_CLE_CT1QBA, 0x3000), "CT1QBA");
        assert_eq!(writes[9], (V3D_CLE_CT1QEA, 0x4000), "CT1QEA");
        assert_eq!(writes[10], (V3D_CTL_INT_CLR, FRDONE), "FRDONE ack");
    }

    /// INT_STS always returns 0 — bin poll exhausts `max_iters` and returns
    /// `BinTimeout`.
    #[test]
    fn submit_returns_bin_timeout_on_fldone_never_set() {
        let job = make_job(false);
        let bank = StatefulBank::new(HashMap::new(), |_state, _offset, _cur, _idx| 0);

        let result = submit_cl_sync(&bank, 71, &job, 4);
        assert_eq!(result, Err(SubmitError::BinTimeout));
    }

    /// INT_STS always returns FLDONE (so the bin poll succeeds immediately) but
    /// never FRDONE — render poll exhausts `max_iters` and returns `RenderTimeout`.
    #[test]
    fn submit_returns_render_timeout_on_frdone_never_set() {
        let job = make_job(false);
        // INT_STS always has FLDONE set, FRDONE never set.
        let bank = StatefulBank::new(HashMap::new(), |_state, offset, _cur, _idx| {
            if offset == V3D_CTL_INT_STS { FLDONE } else { 0 }
        });

        let result = submit_cl_sync(&bank, 71, &job, 4);
        assert_eq!(result, Err(SubmitError::RenderTimeout));
    }

    /// Cache invalidate runs in both the bin and the render half whatever
    /// `flush_cache` says (mirrors upstream `v3d_invalidate_caches` calls in
    /// `v3d_bin_job_run` at `v3d_sched.c:199` and `v3d_render_job_run` at
    /// `v3d_sched.c:257`).
    #[test]
    fn submit_runs_cache_invalidate_in_both_halves_unconditionally() {
        use crate::pigra_regs::ctl::{
            V3D_CTL_L2TCACTL, V3D_CTL_SLCACTL, l2tcactl, ptb::V3D_PTB_BPOS, slcactl,
        };

        // flush_cache=false: cache::invalidate must run all the same.
        let job = make_job(false);
        let bank = bank_fldone_then_frdone();

        submit_cl_sync(&bank, 71, &job, 16).expect("submit_cl_sync failed");

        let writes = bank.writes.borrow();
        let expected_l2t = l2tcactl::L2TFLS | (l2tcactl::FLM_FLUSH << l2tcactl::FLM_SHIFT);
        let expected_slc = (slcactl::INVALIDATE_ALL << slcactl::TVCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::TDCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::UCC_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::ICC_SHIFT);

        // Bin half: BPOS=0, L2T flush, SLC inv.
        assert_eq!(writes[0], (V3D_PTB_BPOS, 0), "BPOS=0 prelude before cache");
        assert_eq!(
            writes[1],
            (V3D_CTL_L2TCACTL, expected_l2t),
            "bin L2T flush (unconditional)"
        );
        assert_eq!(
            writes[2],
            (V3D_CTL_SLCACTL, expected_slc),
            "bin SLC inv (unconditional)"
        );

        // Render half: cache invalidate also runs unconditionally. Locate the
        // L2T flush write that follows the FLDONE ack (the bin arm writes no
        // INT_CLR, so the ack occurs once).
        let fldone_ack_idx = writes
            .iter()
            .position(|w| *w == (V3D_CTL_INT_CLR, FLDONE))
            .expect("FLDONE ack must be present");
        assert_eq!(
            writes[fldone_ack_idx + 1],
            (V3D_CTL_L2TCACTL, expected_l2t),
            "render L2T flush (unconditional)"
        );
        assert_eq!(
            writes[fldone_ack_idx + 2],
            (V3D_CTL_SLCACTL, expected_slc),
            "render SLC inv (unconditional)"
        );
    }

    /// `submit_cl_arm_bin` with `qma != 0` and `qts != 0` emits exactly 7
    /// writes, upstream's `v3d_bin_job_run` after its `queue_lock` section:
    /// L2T flush → SLC inv → CT0QMA → CT0QMS → CT0QTS → CT0QBA → CT0QEA. No
    /// BPOS: that is `overflow::clear_bin_overflow`, written under the BIN
    /// slot's lock at publish.
    #[test]
    fn arm_bin_full_emits_seven_writes_with_qma_qts() {
        use crate::pigra_regs::ctl::{
            V3D_CTL_L2TCACTL, V3D_CTL_SLCACTL, l2tcactl, ptb::V3D_PTB_BPOS, slcactl,
        };

        let job = make_job(false); // flush_cache=false; the invalidate is unconditional
        let bank = RecordingBank::new();

        submit_cl_arm_bin(&bank, 71, &job);

        let writes = bank.writes.borrow();
        // L2T(1) + SLC(1) + CT0QMA(1) + CT0QMS(1) + CT0QTS(1) + CT0QBA(1) +
        // CT0QEA(1) = 7
        assert_eq!(
            writes.len(),
            7,
            "arm_bin: expected 7 writes (cache unconditional), got: {writes:?}"
        );
        assert!(
            writes.iter().all(|&(off, _)| off != V3D_PTB_BPOS),
            "the arm writes no BPOS: {writes:?}"
        );
        let expected_l2t = l2tcactl::L2TFLS | (l2tcactl::FLM_FLUSH << l2tcactl::FLM_SHIFT);
        let expected_slc = (slcactl::INVALIDATE_ALL << slcactl::TVCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::TDCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::UCC_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::ICC_SHIFT);
        assert_eq!(writes[0], (V3D_CTL_L2TCACTL, expected_l2t), "L2T flush");
        assert_eq!(writes[1], (V3D_CTL_SLCACTL, expected_slc), "SLC invalidate");
        assert_eq!(writes[2], (V3D_CLE_CT0QMA, 0xA000), "CT0QMA");
        assert_eq!(writes[3], (V3D_CLE_CT0QMS, 0x1000), "CT0QMS");
        assert_eq!(
            writes[4],
            (V3D_CLE_CT0QTS, CT0QTS_ENABLE | 0x5000),
            "CT0QTS"
        );
        assert_eq!(writes[5], (V3D_CLE_CT0QBA, 0x1000), "CT0QBA");
        assert_eq!(
            writes[6],
            (V3D_CLE_CT0QEA, 0x2000),
            "CT0QEA triggers binner"
        );
    }

    /// `submit_cl_arm_render` emits exactly 4 writes: L2T flush, SLC inv,
    /// CT1QBA, CT1QEA.
    #[test]
    fn arm_render_emits_four_writes() {
        use crate::pigra_regs::ctl::{V3D_CTL_L2TCACTL, V3D_CTL_SLCACTL, l2tcactl, slcactl};

        let job = make_job(false);
        let bank = RecordingBank::new();

        submit_cl_arm_render(&bank, 71, &job);

        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            4,
            "arm_render: expected 4 writes (cache unconditional), got: {writes:?}"
        );
        let expected_l2t = l2tcactl::L2TFLS | (l2tcactl::FLM_FLUSH << l2tcactl::FLM_SHIFT);
        let expected_slc = (slcactl::INVALIDATE_ALL << slcactl::TVCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::TDCCS_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::UCC_SHIFT)
            | (slcactl::INVALIDATE_ALL << slcactl::ICC_SHIFT);
        assert_eq!(
            writes[0],
            (V3D_CTL_L2TCACTL, expected_l2t),
            "L2T flush first"
        );
        assert_eq!(
            writes[1],
            (V3D_CTL_SLCACTL, expected_slc),
            "SLC invalidate second"
        );
        assert_eq!(writes[2], (V3D_CLE_CT1QBA, 0x3000), "CT1QBA third");
        assert_eq!(
            writes[3],
            (V3D_CLE_CT1QEA, 0x4000),
            "CT1QEA triggers render last"
        );
    }
}
