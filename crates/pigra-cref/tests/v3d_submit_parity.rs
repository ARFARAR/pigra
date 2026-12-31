// SPDX-License-Identifier: GPL-2.0-only
//! Compares the register writes of the CL submit path with the C reference.
//!
//! Rust side: `pigra_drm::submit::submit_cl_arm_bin` and `submit_cl_arm_render`,
//! which the run callbacks of the BIN and RENDER scheduler jobs call
//! (`kernel/v3d/drm.rs` `cl_bin_arm`, `cl_render_arm`), over a `RecordingBank`.
//! The trace of the bin starts with `pigra_drm::overflow::clear_bin_overflow`: the
//! driver writes `BPOS = 0` under the lock of the BIN slot when it publishes the
//! job (`kernel/v3d/sched_shim.c` `pigra_v3d_slot_publish`), before the arm. Both
//! callbacks call `pigra_drm::cache::invalidate` before the arm.
//!
//! C side: `pigra_cref_v3d_{bin,render}_job_run_writes`, the MMIO writes of
//! `v3d_bin_job_run` and `v3d_render_job_run` (Linux 7.4 v3d_sched.c:176-286).
//!
//! The two traces are aligned by their longest common subsequence, and each write
//! without a partner is a `Discrepancy`. The list must be equal to
//! `TRACE_DISCREPANCIES`, so a new difference fails the test and so does one that
//! went away. The test prints the documented list to stderr (see `report`).

use std::io::Write;

use pigra_cref::{
    PigraCrefMmioWrite, pigra_cref_v3d_bin_job_run_writes, pigra_cref_v3d_render_job_run_writes,
};
use pigra_drm::cache::invalidate;
use pigra_drm::overflow::clear_bin_overflow;
use pigra_drm::submit::{SubmitCl, submit_cl_arm_bin, submit_cl_arm_render};
use pigra_test_bank::RecordingBank;

/// Room for the C side: more than the 8 writes of the longest bin.
const CREF_CAP: u32 = 16;
/// The `ver` argument of the arm functions: V3D 7.1 (Pi 5).
const V3D_VER_71: u32 = 71;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Bin,
    Render,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Delta {
    /// Written by the Rust code, not by upstream.
    Extra,
    /// Written by upstream, not by the Rust code.
    Missing,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Discrepancy {
    phase: Phase,
    delta: Delta,
    offset: usize,
    value: u32,
}

struct Documented {
    what: &'static str,
    rationale: &'static str,
}

/// Every difference of the write traces from upstream, with its reason. There is
/// none. In particular the bin arm must not write `INT_CLR`: upstream acknowledges
/// interrupts only in `v3d_irq` (v3d_irq.c:112-115), and a write here could clear
/// the completion of a render job that is running.
const TRACE_DISCREPANCIES: &[(Discrepancy, Documented)] = &[];

/// Differences that a write trace of one thread cannot show, for the report. There
/// is none: `BPOS = 0` is written in the lock section that publishes the bin, as in
/// upstream's `queue_lock` section (v3d_sched.c:191-197), so it is ordered against
/// the BPOA and BPOS writes of the out-of-memory worker.
const NON_TRACE_DISCREPANCIES: &[Documented] = &[];

fn cref(buf_fill: impl FnOnce(*mut PigraCrefMmioWrite, u32) -> u32) -> Vec<(usize, u32)> {
    let mut buf = vec![
        PigraCrefMmioWrite {
            offset: 0,
            value: 0
        };
        CREF_CAP as usize
    ];
    let n = buf_fill(buf.as_mut_ptr(), CREF_CAP);
    assert_ne!(n, 0, "C reference refused CREF_CAP={CREF_CAP}");
    buf.truncate(n as usize);
    buf.into_iter()
        .map(|w| (w.offset as usize, w.value))
        .collect()
}

/// Aligns `rust` with `upstream` by their longest common subsequence. Every write
/// without a partner is a discrepancy, in trace order.
fn diff(phase: Phase, rust: &[(usize, u32)], upstream: &[(usize, u32)]) -> Vec<Discrepancy> {
    let (n, m) = (rust.len(), upstream.len());
    let mut lcs = vec![vec![0usize; m + 1]; n + 1];
    for i in (0..n).rev() {
        for j in (0..m).rev() {
            lcs[i][j] = if rust[i] == upstream[j] {
                lcs[i + 1][j + 1] + 1
            } else {
                lcs[i + 1][j].max(lcs[i][j + 1])
            };
        }
    }
    let mut out = Vec::new();
    let (mut i, mut j) = (0, 0);
    let mut push = |delta, (offset, value): (usize, u32)| {
        out.push(Discrepancy {
            phase,
            delta,
            offset,
            value,
        })
    };
    while i < n || j < m {
        if i < n && j < m && rust[i] == upstream[j] {
            i += 1;
            j += 1;
        } else if j == m || (i < n && lcs[i + 1][j] >= lcs[i][j + 1]) {
            push(Delta::Extra, rust[i]);
            i += 1;
        } else {
            push(Delta::Missing, upstream[j]);
            j += 1;
        }
    }
    out
}

fn live_discrepancies(job: &SubmitCl) -> Vec<Discrepancy> {
    let bin_bank = RecordingBank::new();
    clear_bin_overflow(&bin_bank);
    invalidate(&bin_bank);
    submit_cl_arm_bin(&bin_bank, V3D_VER_71, job);
    let bin_c = cref(|out, cap| unsafe {
        pigra_cref_v3d_bin_job_run_writes(
            out,
            cap,
            job.bcl_start,
            job.bcl_end,
            job.qma,
            job.qms,
            job.qts,
        )
    });

    let render_bank = RecordingBank::new();
    invalidate(&render_bank);
    submit_cl_arm_render(&render_bank, V3D_VER_71, job);
    let render_c = cref(|out, cap| unsafe {
        pigra_cref_v3d_render_job_run_writes(out, cap, job.rcl_start, job.rcl_end)
    });

    let mut d = diff(Phase::Bin, &bin_bank.writes.borrow(), &bin_c);
    d.extend(diff(Phase::Render, &render_bank.writes.borrow(), &render_c));
    d
}

/// Writes the documented list to stderr directly, so that `cargo test` shows it:
/// the test harness captures `println!` and `eprintln!` of a test that passes.
fn report() {
    let total = TRACE_DISCREPANCIES.len() + NON_TRACE_DISCREPANCIES.len();
    let mut err = std::io::stderr().lock();
    let mut line = |s: String| writeln!(err, "{s}").expect("stderr write");
    line(format!(
        "v3d live-path parity vs Linux 7.4 v3d_sched.c:176-286: {total} documented discrepancies"
    ));
    let trace = TRACE_DISCREPANCIES.iter().map(|(_, d)| ("trace", d));
    let non_trace = NON_TRACE_DISCREPANCIES.iter().map(|d| ("lock-domain", d));
    for (k, (kind, d)) in trace.chain(non_trace).enumerate() {
        line(format!("  [{}] ({kind}) {}", k + 1, d.what));
        line(format!("      why: {}", d.rationale));
    }
}

fn job(qma: u32, qts: u32) -> SubmitCl {
    SubmitCl {
        bcl_start: 0x1000,
        bcl_end: 0x2000,
        rcl_start: 0x3000,
        rcl_end: 0x4000,
        qma,
        qms: if qma != 0 { 0x1000 } else { 0 },
        qts,
        // The arm functions do not use it (the driver cleans the caches after
        // the render); both values must give the same trace.
        flush_cache: qma != 0,
    }
}

/// All four combinations of `qma` and `qts` of `v3d_bin_job_run` (:218-226).
#[test]
fn live_arm_path_matches_cref_modulo_documented() {
    let expected: Vec<Discrepancy> = TRACE_DISCREPANCIES.iter().map(|(d, _)| *d).collect();
    for (qma, qts) in [(0xA000, 0x5000), (0, 0), (0xA000, 0), (0, 0x5000)] {
        let got = live_discrepancies(&job(qma, qts));
        assert_eq!(
            got, expected,
            "live-path write trace diverges from upstream (Linux 7.4) beyond the documented \
             list (qma=0x{qma:x} qts=0x{qts:x})"
        );
    }
    report();
}

/// The alignment must report a difference: a trace without upstream's `BPOS = 0`
/// gives a `Missing` entry.
#[test]
fn diff_reports_missing_and_extra_writes() {
    let upstream = [(0x30c, 0), (0x160, 1), (0x168, 2)];
    let rust = [(0x160, 1), (0x58, 2), (0x168, 2)];
    assert_eq!(
        diff(Phase::Bin, &rust, &upstream),
        vec![
            Discrepancy {
                phase: Phase::Bin,
                delta: Delta::Missing,
                offset: 0x30c,
                value: 0
            },
            Discrepancy {
                phase: Phase::Bin,
                delta: Delta::Extra,
                offset: 0x58,
                value: 2
            },
        ]
    );
}
