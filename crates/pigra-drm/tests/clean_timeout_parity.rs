// SPDX-License-Identifier: GPL-2.0-only
//! Parity of `cache::clean` and of a CSD job's timeout progress with 7.4.0
//! `v3d_clean_caches` (v3d_gem.c:214-248), `v3d_csd_job_run` (v3d_sched.c:371)
//! and `v3d_csd_job_timedout` (v3d_sched.c:777-794), compiled from
//! `crates/pigra-cref/cref/v3d_clean_timeout.c`.

use std::cell::Cell;
use std::collections::HashMap;

use pigra_cref::{
    CrefClean, CrefCsdJob, cref_clean_errors, pigra_cref_v3d_clean_caches,
    pigra_cref_v3d_csd_job_run, pigra_cref_v3d_csd_job_timedout,
};
use pigra_drm::cache::clean;
use pigra_drm::error::CacheError;
use pigra_drm::timeout::{JobProgress, ProgressSnapshot};
use pigra_regs::csd::V3D_CSD_CURRENT_CFG4;
use pigra_regs::ctl::{V3D_CTL_L2TCACTL, l2tcactl};
use pigra_test_bank::{ReadOnlyBank, StatefulBank};
use proptest::prelude::*;

/// Poll budget of both sides.
const MAX_ITERS: u32 = 4;

/// A bank whose L2TCACTL shows the busy bit written for `busy[k]` reads after
/// the k-th write, as the reference's.
fn l2t_bank(busy: [u32; 2]) -> StatefulBank {
    let reads = Cell::new([0u32; 2]);
    StatefulBank::new(HashMap::new(), move |_, offset, cur, _| {
        assert_eq!(offset, V3D_CTL_L2TCACTL, "no other register is polled");
        let phase = usize::from(cur & l2tcactl::L2TFLS != 0);
        let mut seen = reads.get();
        seen[phase] += 1;
        reads.set(seen);
        if seen[phase] <= busy[phase] {
            cur
        } else {
            cur & !(l2tcactl::TMUWCF | l2tcactl::L2TFLS)
        }
    })
}

fn reference_clean(busy: [u32; 2]) -> CrefClean {
    let mut c = CrefClean {
        busy_reads: busy,
        ..CrefClean::default()
    };
    // SAFETY: `c` is a valid `CrefClean`.
    unsafe { pigra_cref_v3d_clean_caches(&mut c, MAX_ITERS) };
    c
}

/// The L2TCACTL writes, in order, are upstream's: a TMU write combiner that
/// never reports empty is logged and the L2T clean still runs.
#[test]
fn clean_writes_match_upstream_for_every_poll_outcome() {
    for tmu in [0, 2, MAX_ITERS] {
        for l2t in [0, 2, MAX_ITERS] {
            let c = reference_clean([tmu, l2t]);
            let expected: Vec<(usize, u32)> = c.values[..c.writes as usize]
                .iter()
                .map(|&v| (V3D_CTL_L2TCACTL, v))
                .collect();

            let bank = l2t_bank([tmu, l2t]);
            let _ = clean(&bank, MAX_ITERS);
            assert_eq!(*bank.writes.borrow(), expected, "busy reads {tmu}, {l2t}");
        }
    }
}

/// Every timeout upstream logs reaches the caller, both when both waits fail.
#[test]
fn clean_reports_every_timeout_upstream_logs() {
    for tmu in [0, MAX_ITERS] {
        for l2t in [0, MAX_ITERS] {
            let c = reference_clean([tmu, l2t]);
            let reported = match clean(&l2t_bank([tmu, l2t]), MAX_ITERS) {
                Ok(()) => 0,
                Err(CacheError::TmuWcfTimeout) => cref_clean_errors::TMU,
                Err(CacheError::L2tCleanTimeout) => cref_clean_errors::L2T,
                Err(CacheError::TmuWcfAndL2tCleanTimeout) => {
                    cref_clean_errors::TMU | cref_clean_errors::L2T
                }
            };
            assert_eq!(reported, c.errors, "busy reads {tmu}, {l2t}");
        }
    }
}

/// The verdicts of a CSD job queued with `cfg4` batches whose timeouts read
/// `batches`: `(upstream, mirror)`, `true` = GPU reset.
fn csd_verdicts(cfg4: u32, batches: &[u32]) -> (Vec<bool>, Vec<bool>) {
    let mut job = CrefCsdJob {
        cfg4,
        timedout_batches: 0,
    };
    // SAFETY: `job` is a valid `CrefCsdJob`, here and below.
    unsafe { pigra_cref_v3d_csd_job_run(&mut job) };
    let progress = JobProgress::default();
    progress.start_csd(cfg4);

    batches
        .iter()
        .map(|&now| {
            let upstream = unsafe { pigra_cref_v3d_csd_job_timedout(&mut job, now) } == 1;
            let bank = ReadOnlyBank::new(HashMap::from([(V3D_CSD_CURRENT_CFG4, now)]));
            let mirror = !progress.progressed(ProgressSnapshot::read_csd(&bank));
            (upstream, mirror)
        })
        .unzip()
}

/// A dispatch that has not finished one batch when its first period ends is
/// reset at that expiry, not one period later.
#[test]
fn csd_hung_in_its_first_batch_resets_at_the_first_expiry() {
    let (upstream, mirror) = csd_verdicts(7, &[7, 7]);
    assert_eq!(upstream, [true, true]);
    assert_eq!(mirror, upstream);
}

/// A dispatch that finished batches is not reset, down to the last one.
#[test]
fn csd_that_moves_is_never_reset() {
    let (upstream, mirror) = csd_verdicts(7, &[5, 3, 0]);
    assert_eq!(upstream, [false, false, false]);
    assert_eq!(mirror, upstream);
}

proptest! {
    /// Any expiry sequence gives upstream's verdicts. Small values make equal
    /// neighbours, and `cfg4` itself, frequent.
    #[test]
    fn csd_verdict_sequence_parity(
        cfg4 in 0u32..4,
        batches in proptest::collection::vec(0u32..4, 1..8),
    ) {
        let (upstream, mirror) = csd_verdicts(cfg4, &batches);
        prop_assert_eq!(mirror, upstream);
    }
}
