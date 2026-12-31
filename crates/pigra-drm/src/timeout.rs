// SPDX-License-Identifier: GPL-2.0
//! Job-timeout progress gate.
//!
//! Mirrors the `timedout_job` callbacks of upstream's V3D scheduler
//! (7.2 `v3d_sched.c`):
//!
//! * `v3d_cl_job_timedout` (`:738-760`) reads `V3D_CLE_CTNCA(q)` and
//!   `V3D_CLE_CTNRA(q)`; if either differs from the value stored at the
//!   previous timeout, it stores the new pair and returns
//!   `DRM_GPU_SCHED_STAT_NO_HANG` — the timer is re-armed instead of resetting.
//! * `v3d_csd_job_timedout` (`:788-805`) does the same with
//!   `V3D_CSD_CURRENT_CFG4` (remaining batches), and with the number of
//!   supergroup IDs in `V3D_V7_CSD_EXT_STATUS`: once the last batch has started
//!   CFG4 stands still, but each supergroup that completes releases its ID. The
//!   second comparison is mainline commit d0734ce1015e, which 7.4 does not have
//!   (deviation DEV-135).
//!
//! A CL job's stored snapshot starts at zero, because upstream's job structs
//! are zero-allocated (`timedout_ctca`/`timedout_ctra`), so the first expiry of
//! a CL that has started always reads as progress. A CSD job's starts at the
//! batches it was queued with and at zero supergroup IDs, stored by every run
//! (7.4 `v3d_sched.c:371`, d0734ce1015e), so a dispatch that has started no
//! batch and holds no ID in its first period is reset at that expiry. This module holds the register reads, the pure comparison
//! ([`judge`]) and the snapshot a job keeps ([`JobProgress`]); the kernel
//! wrapper judges it from the job's drm_sched timeout handler, whose
//! scheduler re-arms the period on NO_HANG. The number of periods has no cap,
//! as upstream: it re-arms for as long as the position moves and names the
//! infinite-CL-loop case it therefore cannot catch (`v3d_sched.c:735-739`).

use core::sync::atomic::{AtomicU32, Ordering};

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::csd::{
    V3D_CSD_CURRENT_CFG4, V3D_V7_CSD_EXT_STATUS, V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_MASK,
    V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_SHIFT,
};
use crate::pigra_regs::ctl::cle::{V3D_CLE_CT0CA, V3D_CLE_CT0RA, V3D_CLE_CT1CA, V3D_CLE_CT1RA};

/// Which control-list thread a CL job runs on — upstream `enum v3d_queue`
/// `V3D_BIN` / `V3D_RENDER`, the `q` of `V3D_CLE_CTNCA(q)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClThread {
    /// CT0 — binner.
    Bin,
    /// CT1 — renderer.
    Render,
}

/// Hardware position of a job at one timeout: `(CTNCA, CTNRA)` for a CL job,
/// `(CURRENT_CFG4, allocated supergroup IDs)` for a CSD job. `Default` is the all-zero value
/// upstream's zero-allocated job starts from.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ProgressSnapshot {
    current: u32,
    ret: u32,
}

/// Outcome of one timeout expiry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeoutVerdict {
    /// Position moved since the last expiry — upstream
    /// `DRM_GPU_SCHED_STAT_NO_HANG`: keep waiting.
    NoHang,
    /// Position unchanged — upstream calls `v3d_gpu_reset_for_timeout`.
    Hang,
}

impl ProgressSnapshot {
    /// Read `V3D_CLE_CTNCA(q)` and `V3D_CLE_CTNRA(q)` (`v3d_sched.c:733-734`).
    pub fn read_cl<C: MmioBank>(core: &C, thread: ClThread) -> Self {
        let (ca, ra) = match thread {
            ClThread::Bin => (V3D_CLE_CT0CA, V3D_CLE_CT0RA),
            ClThread::Render => (V3D_CLE_CT1CA, V3D_CLE_CT1RA),
        };
        Self {
            current: core.read32(ca),
            ret: core.read32(ra),
        }
    }

    /// Read `V3D_CSD_CURRENT_CFG4` (`v3d_sched.c:782`, V3D 7.1 offset), then the
    /// count of `V3D_V7_CSD_EXT_STATUS` (`v3d_csd_job_timedout` of d0734ce1015e,
    /// deviation DEV-135).
    pub fn read_csd<C: MmioBank>(core: &C) -> Self {
        Self {
            current: core.read32(V3D_CSD_CURRENT_CFG4),
            ret: (core.read32(V3D_V7_CSD_EXT_STATUS)
                & V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_MASK)
                >> V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_SHIFT,
        }
    }
}

/// Compare `cur` against the snapshot stored at the previous expiry and
/// update it — `v3d_sched.c:741-748` (CL) / `:787-793` (CSD).
pub fn judge(prev: &mut ProgressSnapshot, cur: ProgressSnapshot) -> TimeoutVerdict {
    if *prev != cur {
        *prev = cur;
        TimeoutVerdict::NoHang
    } else {
        TimeoutVerdict::Hang
    }
}

/// The snapshot a job keeps between its expiries — upstream's
/// `timedout_ctca` / `timedout_ctra` / `timedout_batches` / `timedout_sg_ids`.
/// `Default` is the zero-allocated job.
///
/// Atomic words: the scheduler arms the timeout before it calls the job's run,
/// so nothing orders a CSD run's [`JobProgress::start_csd`] against a timeout
/// handler on another CPU. The words carry no other data, hence `Relaxed`.
#[derive(Debug, Default)]
pub struct JobProgress {
    current: AtomicU32,
    ret: AtomicU32,
}

impl JobProgress {
    /// A CSD run stores the batches it queues (`args.cfg[4]`) and zero
    /// supergroup IDs as the snapshot its first expiry compares against
    /// (7.4 `v3d_sched.c:371`; the zero is d0734ce1015e's).
    pub fn start_csd(&self, batches: u32) {
        self.current.store(batches, Ordering::Relaxed);
        self.ret.store(0, Ordering::Relaxed);
    }

    /// [`judge`] `cur` against the stored snapshot and keep the new one:
    /// `true` = progressed (NO_HANG).
    pub fn progressed(&self, cur: ProgressSnapshot) -> bool {
        let mut prev = ProgressSnapshot {
            current: self.current.load(Ordering::Relaxed),
            ret: self.ret.load(Ordering::Relaxed),
        };
        let verdict = judge(&mut prev, cur);
        self.current.store(prev.current, Ordering::Relaxed);
        self.ret.store(prev.ret, Ordering::Relaxed);
        verdict == TimeoutVerdict::NoHang
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use pigra_test_bank::ReadOnlyBank;
    use std::collections::HashMap;

    fn snap(current: u32, ret: u32) -> ProgressSnapshot {
        ProgressSnapshot { current, ret }
    }

    /// Current address moved ⇒ NoHang, and the stored snapshot follows it.
    #[test]
    fn snapshot_changed_is_no_hang() {
        let mut prev = snap(0x1000, 0x2000);
        assert_eq!(
            judge(&mut prev, snap(0x1040, 0x2000)),
            TimeoutVerdict::NoHang
        );
        assert_eq!(prev, snap(0x1040, 0x2000));
    }

    /// Only the return address moved (a branch into a sub-list) ⇒ NoHang.
    #[test]
    fn return_address_change_is_no_hang() {
        let mut prev = snap(0x1000, 0x2000);
        assert_eq!(
            judge(&mut prev, snap(0x1000, 0x3000)),
            TimeoutVerdict::NoHang
        );
    }

    /// Nothing moved between two expiries ⇒ Hang.
    #[test]
    fn snapshot_unchanged_is_hang() {
        let mut prev = snap(0x1000, 0x2000);
        assert_eq!(judge(&mut prev, snap(0x1000, 0x2000)), TimeoutVerdict::Hang);
    }

    /// Upstream parity: a CL's first expiry compares against the
    /// zero-allocated job, so a started CL gets one free period, and a stuck
    /// one is declared hung on the second. Either address moving is progress.
    #[test]
    fn cl_first_expiry_from_zero_then_hang() {
        let progress = JobProgress::default();
        assert!(progress.progressed(snap(0x1000, 0x2000)));
        assert!(!progress.progressed(snap(0x1000, 0x2000)));
        assert!(progress.progressed(snap(0x1000, 0x3000)));
        assert!(!progress.progressed(snap(0x1000, 0x3000)));
    }

    /// A second run of a CSD job (a reset's resubmit) stores its batches
    /// again and counts from zero supergroup IDs: the snapshot of the first
    /// run's expiries does not survive.
    #[test]
    fn csd_rerun_restarts_the_snapshot() {
        let progress = JobProgress::default();
        progress.start_csd(7);
        assert!(progress.progressed(snap(5, 3)));
        progress.start_csd(7);
        assert!(!progress.progressed(snap(7, 0)));
    }

    /// CFG4 stands still once the last batch has started: a changed count of
    /// supergroup IDs alone is progress, and both equal is a hang.
    #[test]
    fn csd_changed_supergroup_count_is_progress() {
        let progress = JobProgress::default();
        progress.start_csd(7);
        assert!(progress.progressed(snap(0, 16)));
        assert!(progress.progressed(snap(0, 9)));
        assert!(!progress.progressed(snap(0, 9)));
    }

    /// The CL reads hit CTNCA/CTNRA of the requested thread.
    #[test]
    fn read_cl_uses_thread_registers() {
        let bank = ReadOnlyBank::new(HashMap::from([
            (V3D_CLE_CT0CA, 1),
            (V3D_CLE_CT0RA, 2),
            (V3D_CLE_CT1CA, 3),
            (V3D_CLE_CT1RA, 4),
        ]));
        assert_eq!(ProgressSnapshot::read_cl(&bank, ClThread::Bin), snap(1, 2));
        assert_eq!(
            ProgressSnapshot::read_cl(&bank, ClThread::Render),
            snap(3, 4)
        );
    }

    /// The CSD read is CURRENT_CFG4 and bits 9:3 of EXT_STATUS, no other bit.
    #[test]
    fn read_csd_uses_current_cfg4_and_the_supergroup_count() {
        let bank = ReadOnlyBank::new(HashMap::from([
            (V3D_CSD_CURRENT_CFG4, 7),
            (0x00904, 0xffff_fc07 | (5 << 3)),
        ]));
        assert_eq!(ProgressSnapshot::read_csd(&bank), snap(7, 5));
    }
}
