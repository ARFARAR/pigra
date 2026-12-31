// SPDX-License-Identifier: GPL-2.0
//! The decisions of the two-phase decode pipeline: which job of the queue to
//! start, check or complete next. Upstream has this order in the claim queues
//! of `ic_active1` and `ic_active2` and in the callbacks of
//! hevc_d_h265.c:2042-2242.
//!
//! The IRQ thread of the kernel module (kernel/hevc/irq.rs) takes the phases of
//! the first [`MAX_DEPTH`] jobs of its queue, calls one of the functions below
//! and carries out the returned [`Action`]s in order. It holds the queue mutex
//! for the whole event, so the queue does not change in between except by these
//! actions. The functions here have no side effects.
//!
//! ### Invariants
//!
//! * At most one job is in `AwaitingP1`: the Argon runs one Phase 1 command
//!   list at a time, and starting another before ACTIVE1 has been handled
//!   would overwrite the registers of the first.
//! * At most one job is in `AwaitingP2`, and it is the head: the Argon runs one
//!   Phase 2 at a time, and frames complete in queue order.
//! * `ArmP1(i)` is never returned while a job is in `AwaitingP1`.
//! * `ArmP2Head` is only returned when `phases[0] == P1Done`.
//! * Only the head is popped.
//! * The functions see at most [`MAX_DEPTH`] entries. The kernel's queue can
//!   hold one more: `on_p1_ok` releases the last job's deferred finish while
//!   the head may still be in Phase 2, so the m2m core can add a job before the
//!   head pops. That job cannot start Phase 1 until then.
//! * A `PopComplete*` that leaves jobs in the queue is followed, in the same
//!   [`ActionList`], by `IssueDeferredFinish` for the last one (see
//!   `append_refill`).

/// Maximum number of jobs in the pipeline: one per PU/Coeff buffer pair, which
/// a job holds through both phases (`HEVC_D_P2BUF_COUNT`, hevc_d.h:47).
pub const MAX_DEPTH: usize = 3;

/// Capacity of an [`ActionList`], more than any one call returns:
///
/// * `on_p1_ok`: at most 5, `SrcDone`, `IssueDeferredFinish` and what
///   `promote` adds;
/// * `promote`: at most 3 with an errored head (`PopCompleteError`,
///   `IssueDeferredFinish`, `RearmWatchdog`), at most 2 with another one
///   (`ArmP2Head`, `ArmP1`);
/// * `on_active2`: at most 3 (`PopCompleteDone`, `IssueDeferredFinish`,
///   `RearmWatchdog`);
/// * `on_p1_exhausted`: at most 4, `ReallocRerunP1` and what `promote` adds.
pub const MAX_ACTIONS: usize = 6;

/// Phase of a queued job, one for each `JOB_STATE_*` of kernel/hevc/job.rs.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum JobPhase {
    /// The command list is built, Phase 1 has not started.
    Prepared,
    /// Phase 1 is running; the ACTIVE1 interrupt ends it.
    AwaitingP1,
    /// `CheckP1` succeeded. Phase 2 can start when the job is the head.
    P1Done,
    /// Phase 1 failed: `CheckP1` reported an error, a buffer could not be
    /// reallocated or has been too often, or Phase 1 could not be started; or
    /// the frame was refused before Phase 1 ([`on_refused`]). The job is
    /// completed with an error when it is the head. A PU or Coeff buffer that
    /// is too small is not an error in itself (`on_p1_exhausted`).
    P1Errored,
    /// Phase 2 is running; the ACTIVE2 interrupt ends it. Only the head.
    AwaitingP2,
}

/// What the kernel module must do next. `dispatch_actions` in
/// kernel/hevc/irq.rs carries it out. A `u8` is an index into the queue.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum Action {
    /// Read the result of Phase 1 of the job (`check_status`,
    /// hevc_d_h265.c:2004-2024). Before any new `ArmP1`, which would overwrite
    /// the counters.
    CheckP1(u8),
    /// Return the OUTPUT buffer of the job as done. After a successful
    /// `CheckP1`; Phase 2 does not read the bitstream.
    SrcDone(u8),
    /// Start Phase 2 of the head and set it to `AwaitingP2`. Only when
    /// `phases[0] == P1Done`.
    ArmP2Head,
    /// Start Phase 1 of the job, from `Prepared` to `AwaitingP1`, or to
    /// `P1Errored` if it cannot start. Only when no job is in `AwaitingP1`. The
    /// m2m worker also asks `promote` when it adds a job, and starts that job
    /// itself if this is the answer.
    ArmP1(u8),
    /// Pop the head, return its CAPTURE buffer as done and complete its
    /// request. Only when `phases[0] == AwaitingP2`.
    PopCompleteDone,
    /// Pop the head, return its CAPTURE buffer, and its OUTPUT buffer if that
    /// has not been returned, with an error, and complete its request. Only
    /// when `phases[0] == P1Errored`.
    PopCompleteError,
    /// Start the watchdog for the new head, after a `PopComplete*` that leaves
    /// jobs in the queue.
    RearmWatchdog,
    /// Call `v4l2_m2m_job_finish` for the job if it was deferred, as
    /// `phase1_done` does (hevc_d_h265.c:2117-2119). It is deferred when the
    /// queue was full when the job was added; otherwise it was called then
    /// (:2405-2406). The kernel module keeps that in the job, and calls it once
    /// for each job, however often this action comes.
    IssueDeferredFinish(u8),
    /// Phase 1 of the job stopped because its PU or Coeff buffer was full
    /// (`STATUS_PU_EXHAUSTED` / `STATUS_COEFF_EXHAUSTED`,
    /// hevc_d_h265.c:2001-2002). Reallocate the full buffers at
    /// `pools::realloc_size` and start Phase 1 of the same job again, as
    /// `phase1_thread` does (:2124-2167).
    ///
    /// The job stays in [`JobPhase::AwaitingP1`]: no buffer is returned, no
    /// other job can start Phase 1, and another ACTIVE1 follows.
    ReallocRerunP1(u8),
}

/// The actions of one call, at most [`MAX_ACTIONS`]. One more would be a bug
/// in this file: it is dropped, and [`ActionList::overflowed`] says so, for the
/// kernel module to log. An assert would panic the kernel.
#[derive(Copy, Clone, Debug)]
pub struct ActionList {
    buf: [Action; MAX_ACTIONS],
    len: u8,
    overflow: bool,
}

impl ActionList {
    /// Fills the unused entries, which no caller sees.
    const SENTINEL: Action = Action::ArmP2Head;

    /// Empty list.
    pub const fn new() -> Self {
        Self {
            buf: [Self::SENTINEL; MAX_ACTIONS],
            len: 0,
            overflow: false,
        }
    }

    /// Append an action. One past [`MAX_ACTIONS`] is dropped and remembered.
    pub fn push(&mut self, a: Action) {
        if (self.len as usize) < MAX_ACTIONS {
            self.buf[self.len as usize] = a;
            self.len += 1;
        } else {
            self.overflow = true;
        }
    }

    /// An action was dropped: the list is incomplete.
    pub fn overflowed(&self) -> bool {
        self.overflow
    }

    /// Number of stored actions.
    pub fn len(&self) -> usize {
        self.len as usize
    }

    /// True if no actions are stored.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Ordered slice of the stored actions.
    pub fn as_slice(&self) -> &[Action] {
        &self.buf[..self.len as usize]
    }
}

impl Default for ActionList {
    fn default() -> Self {
        Self::new()
    }
}

/// Index of the job in `AwaitingP1`, if there is one. There is at most one;
/// of several the last.
fn find_awaiting_p1(phases: &[JobPhase]) -> Option<usize> {
    let mut hit: Option<usize> = None;
    let mut i = 0;
    while i < phases.len() {
        if matches!(phases[i], JobPhase::AwaitingP1) {
            hit = Some(i);
        }
        i += 1;
    }
    hit
}

/// Find the first `Prepared` index, if any.
fn find_first_prepared(phases: &[JobPhase]) -> Option<usize> {
    let mut i = 0;
    while i < phases.len() {
        if matches!(phases[i], JobPhase::Prepared) {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// The ACTIVE1 interrupt: `[CheckP1(i)]` for the job in `AwaitingP1`, nothing
/// if there is none (a spurious interrupt).
///
/// The caller checks the job, sets it to [`JobPhase::P1Done`] or
/// [`JobPhase::P1Errored`] and calls [`on_p1_ok`] or [`on_p1_err`] with the new
/// phases, or leaves it in `AwaitingP1` and calls [`on_p1_exhausted`].
pub fn on_active1(phases: &[JobPhase]) -> ActionList {
    let mut out = ActionList::new();
    if let Some(i) = find_awaiting_p1(phases) {
        out.push(Action::CheckP1(i as u8));
    }
    out
}

pub fn on_p1_ok(phases: &[JobPhase], i: usize) -> ActionList {
    let mut out = ActionList::new();
    out.push(Action::SrcDone(i as u8));
    // Always, because the phases do not say whether the finish was deferred;
    // the kernel module knows, and does nothing if it was not.
    out.push(Action::IssueDeferredFinish(i as u8));
    append_promote(&mut out, phases);
    out
}

/// After a `CheckP1(i)` that found a full PU or Coeff buffer, upstream's
/// hevc_d_h265.c:2183-2186.
///
/// The caller leaves `phases[i]` at [`JobPhase::AwaitingP1`]. Returns
/// `ReallocRerunP1(i)` and then what [`promote`] returns: that can still start
/// Phase 2 of the head, which has other buffers, but no Phase 1, because job
/// `i` is in `AwaitingP1`.
///
/// `ReallocRerunP1(i)` comes first although the allocation sleeps and so delays
/// Phase 2 of the head: after a `PopCompleteError` from `promote` the index `i`
/// would be wrong. Only a few frames of a stream fill a buffer.
pub fn on_p1_exhausted(phases: &[JobPhase], i: usize) -> ActionList {
    let mut out = ActionList::new();
    out.push(Action::ReallocRerunP1(i as u8));
    append_promote(&mut out, phases);
    out
}

/// After a `CheckP1(i)` that failed, or found a full buffer once more than the
/// kernel module reallocates it. The caller has set `phases[i] = P1Errored`.
///
/// The same as [`promote`]. There is no `SrcDone`: `PopCompleteError` returns
/// both buffers.
pub fn on_p1_err(phases: &[JobPhase], _i: usize) -> ActionList {
    let mut out = ActionList::new();
    append_promote(&mut out, phases);
    out
}

/// The ACTIVE2 interrupt: if the head is in `AwaitingP2`, `PopCompleteDone`
/// and, if more jobs are queued, `IssueDeferredFinish` for the last one and
/// `RearmWatchdog`. Otherwise nothing (a spurious interrupt).
///
/// The caller then calls [`promote`] with the new phases.
pub fn on_active2(phases: &[JobPhase]) -> ActionList {
    let mut out = ActionList::new();
    if let Some(JobPhase::AwaitingP2) = phases.first() {
        out.push(Action::PopCompleteDone);
        append_refill(&mut out, phases.len());
        if phases.len() > 1 {
            out.push(Action::RearmWatchdog);
        }
    }
    out
}

/// What the m2m worker does with a frame it has to refuse, see [`on_refused`].
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum Refusal {
    /// Return both buffers with an error and complete the request now.
    CompleteNow,
    /// Add the frame to the queue in [`JobPhase::P1Errored`];
    /// `PopCompleteError` completes it when the older frames are gone.
    Queue,
}

/// A frame cannot be decoded, and `queued` jobs are in front of it.
///
/// Upstream sends such a frame (`HEVC_D_DECODE_ERROR_DONE`,
/// hevc_d_h265.c:1987-1990) through the claim queues like any other
/// (:2392-2408), with the `phase1_err_claimed` and `phase2_err_claimed`
/// callbacks (:2239-2242, :2094-2097), so it completes after every older frame.
pub fn on_refused(queued: usize) -> Refusal {
    if queued == 0 {
        Refusal::CompleteNow
    } else {
        Refusal::Queue
    }
}

/// After a pop: `IssueDeferredFinish` for the last job, so that the m2m core
/// can fill the free place in the queue.
///
/// `pre_pop_len` is the queue length before the pop. The action runs after it,
/// so the last job is then at `pre_pop_len - 2`.
///
/// Only the last job can have a deferred finish: it is deferred when a job
/// fills the queue, and the m2m core adds no other job before it is called.
///
/// Calling it only at the job's own ACTIVE1 would be too late. Upstream counts
/// the jobs up to the end of Phase 1 (`ctx->p1out`, hevc_d_h265.c:2118, :2405)
/// and the jobs that hold PU/Coeff buffers (`ic_active1`, hevc_d_hw.c:416)
/// separately; here one queue counts both, and a job in Phase 2 takes a place
/// in it. Without this call the queue would drain to one job every
/// [`MAX_DEPTH`] frames, and Phase 1 would then wait until the next command
/// list is built. With it a `Prepared` job is always behind the running ones.
fn append_refill(out: &mut ActionList, pre_pop_len: usize) {
    if pre_pop_len >= 2 {
        out.push(Action::IssueDeferredFinish((pre_pop_len - 2) as u8));
    }
}

/// What can start or complete now, after any change of the queue:
///
/// 1. The head:
///    * `P1Done`: `ArmP2Head`;
///    * `P1Errored`: `PopCompleteError` and, if more jobs are queued,
///      `IssueDeferredFinish` for the last one and `RearmWatchdog`.
///
/// 2. If no job is in `AwaitingP1`, `ArmP1(i)` for the first `Prepared` job.
///
/// Both can come from one call: Phase 2 of one frame then runs beside Phase 1
/// of the next. After a pop there is no `ArmP1`, because the indices have
/// changed; so the caller calls this function again until nothing changes.
///
/// There is no `SrcDone` for a `P1Done` head: [`on_p1_ok`] returned it when the
/// job got that phase.
pub fn promote(phases: &[JobPhase]) -> ActionList {
    let mut out = ActionList::new();
    append_promote(&mut out, phases);
    out
}

fn append_promote(out: &mut ActionList, phases: &[JobPhase]) {
    match phases.first() {
        Some(JobPhase::P1Done) => {
            out.push(Action::ArmP2Head);
        }
        Some(JobPhase::P1Errored) => {
            out.push(Action::PopCompleteError);
            append_refill(out, phases.len());
            if phases.len() > 1 {
                out.push(Action::RearmWatchdog);
            }
            // No ArmP1: its index would be one too high after the pop.
            return;
        }
        _ => {}
    }
    // Kbuild compiles this file as edition 2021, without the let-chain that
    // clippy asks for.
    #[allow(clippy::collapsible_if)]
    if find_awaiting_p1(phases).is_none() {
        if let Some(i) = find_first_prepared(phases) {
            out.push(Action::ArmP1(i as u8));
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::vec::Vec;

    /// The list as a Vec, for readable failure output.
    fn actions(a: &ActionList) -> Vec<Action> {
        a.as_slice().to_vec()
    }

    // ─── directed cases ───────────────────────────────────────────────

    #[test]
    fn empty_queue_all_calls_return_empty() {
        let phases: [JobPhase; 0] = [];
        assert!(on_active1(&phases).is_empty());
        assert!(on_active2(&phases).is_empty());
        assert!(promote(&phases).is_empty());
    }

    #[test]
    fn on_active1_finds_sole_awaiting_p1_head() {
        let phases = [JobPhase::AwaitingP1];
        assert_eq!(actions(&on_active1(&phases)), [Action::CheckP1(0)]);
    }

    #[test]
    fn on_active1_finds_awaiting_p1_behind_head() {
        let phases = [JobPhase::AwaitingP2, JobPhase::AwaitingP1];
        assert_eq!(actions(&on_active1(&phases)), [Action::CheckP1(1)]);
    }

    #[test]
    fn on_active1_no_awaiting_p1_is_empty() {
        let phases = [JobPhase::P1Done];
        assert!(on_active1(&phases).is_empty());
    }

    #[test]
    fn on_active2_head_awaiting_p2_pops() {
        let phases = [JobPhase::AwaitingP2];
        assert_eq!(actions(&on_active2(&phases)), [Action::PopCompleteDone]);
    }

    #[test]
    fn on_active2_head_awaiting_p2_and_tail_rearms() {
        // The pop makes room, so the last job's deferred finish comes with it.
        let phases = [JobPhase::AwaitingP2, JobPhase::AwaitingP1];
        assert_eq!(
            actions(&on_active2(&phases)),
            [
                Action::PopCompleteDone,
                Action::IssueDeferredFinish(0),
                Action::RearmWatchdog,
            ]
        );
    }

    #[test]
    fn on_active2_refill_index_is_post_pop_tail() {
        // Of 3 jobs 2 are left after the pop, the last at index 1.
        let phases = [
            JobPhase::AwaitingP2,
            JobPhase::AwaitingP1,
            JobPhase::Prepared,
        ];
        assert_eq!(
            actions(&on_active2(&phases)),
            [
                Action::PopCompleteDone,
                Action::IssueDeferredFinish(1),
                Action::RearmWatchdog,
            ]
        );
    }

    #[test]
    fn on_active2_sole_job_emits_no_refill() {
        // No job is left after the pop.
        let phases = [JobPhase::AwaitingP2];
        assert_eq!(actions(&on_active2(&phases)), [Action::PopCompleteDone]);
    }

    #[test]
    fn on_active2_head_not_awaiting_p2_is_empty() {
        let phases = [JobPhase::P1Done];
        assert!(on_active2(&phases).is_empty());
    }

    #[test]
    fn on_active2_empty_queue_is_empty() {
        let phases: [JobPhase; 0] = [];
        assert!(on_active2(&phases).is_empty());
    }

    #[test]
    fn promote_head_p1done_arms_p2() {
        let phases = [JobPhase::P1Done];
        assert_eq!(actions(&promote(&phases)), [Action::ArmP2Head]);
    }

    #[test]
    fn promote_head_p1errored_pops() {
        let phases = [JobPhase::P1Errored];
        assert_eq!(actions(&promote(&phases)), [Action::PopCompleteError]);
    }

    #[test]
    fn promote_head_p1errored_and_tail_rearms() {
        let phases = [JobPhase::P1Errored, JobPhase::AwaitingP1];
        assert_eq!(
            actions(&promote(&phases)),
            [
                Action::PopCompleteError,
                Action::IssueDeferredFinish(0),
                Action::RearmWatchdog,
            ]
        );
    }

    #[test]
    fn promote_p1errored_head_defers_tail_arm_to_next_pass() {
        // No ArmP1 beside a pop: its index would be wrong after it.
        let phases = [JobPhase::P1Errored, JobPhase::Prepared];
        let out = promote(&phases);
        assert_eq!(
            actions(&out),
            [
                Action::PopCompleteError,
                Action::IssueDeferredFinish(0),
                Action::RearmWatchdog,
            ]
        );
        assert!(out.len() <= MAX_ACTIONS);
        // The next call, after the pop.
        let phases = [JobPhase::Prepared];
        assert_eq!(actions(&promote(&phases)), [Action::ArmP1(0)]);
    }

    #[test]
    fn promote_prepared_and_no_awaiting_p1_arms_p1() {
        let phases = [JobPhase::Prepared];
        assert_eq!(actions(&promote(&phases)), [Action::ArmP1(0)]);
    }

    #[test]
    fn promote_prepared_with_awaiting_p1_does_not_arm() {
        let phases = [JobPhase::AwaitingP1, JobPhase::Prepared];
        assert!(promote(&phases).is_empty());
    }

    #[test]
    fn promote_awaiting_p2_head_with_prepared_arms_next_p1() {
        let phases = [JobPhase::AwaitingP2, JobPhase::Prepared];
        assert_eq!(actions(&promote(&phases)), [Action::ArmP1(1)]);
    }

    #[test]
    fn promote_p1done_head_with_prepared_tail_is_composed() {
        // Phase 2 of the head and Phase 1 of the next job in one call.
        let phases = [JobPhase::P1Done, JobPhase::Prepared];
        assert_eq!(
            actions(&promote(&phases)),
            [Action::ArmP2Head, Action::ArmP1(1)]
        );
    }

    #[test]
    fn on_p1_ok_emits_src_done_then_deferred_finish_then_promote() {
        let phases = [JobPhase::P1Done];
        assert_eq!(
            actions(&on_p1_ok(&phases, 0)),
            [
                Action::SrcDone(0),
                Action::IssueDeferredFinish(0),
                Action::ArmP2Head,
            ]
        );
    }

    #[test]
    fn on_p1_ok_behind_awaiting_p2_head_emits_src_done_and_deferred_finish() {
        // The head is still in Phase 2, so nothing can start.
        let phases = [JobPhase::AwaitingP2, JobPhase::P1Done];
        assert_eq!(
            actions(&on_p1_ok(&phases, 1)),
            [Action::SrcDone(1), Action::IssueDeferredFinish(1)]
        );
    }

    /// With a full queue the end of the last job's Phase 1 releases its
    /// deferred finish while the head is still in Phase 2. So the m2m core can
    /// add a job when `MAX_DEPTH` are queued, and that job must be able to take
    /// the PU/Coeff buffers of the head, which pops before the new job starts.
    #[test]
    fn on_p1_ok_full_queue_releases_finish_before_head_pops() {
        let phases = [JobPhase::AwaitingP2, JobPhase::P1Done, JobPhase::P1Done];
        assert_eq!(phases.len(), MAX_DEPTH);
        let out = on_p1_ok(&phases, 2);
        assert!(actions(&out).contains(&Action::IssueDeferredFinish(2)));
        assert!(
            !actions(&out)
                .iter()
                .any(|a| matches!(a, Action::PopCompleteDone))
        );
    }

    #[test]
    fn on_p1_ok_p1done_head_with_prepared_tail_composes_all_four() {
        let phases = [JobPhase::P1Done, JobPhase::Prepared];
        assert_eq!(
            actions(&on_p1_ok(&phases, 0)),
            [
                Action::SrcDone(0),
                Action::IssueDeferredFinish(0),
                Action::ArmP2Head,
                Action::ArmP1(1),
            ]
        );
    }

    // ─── full PU/Coeff buffer: reallocate and run Phase 1 again ───────

    #[test]
    fn on_p1_exhausted_rearms_the_same_job() {
        // The job stays in AwaitingP1; nothing completes.
        let phases = [JobPhase::AwaitingP1];
        assert_eq!(
            actions(&on_p1_exhausted(&phases, 0)),
            [Action::ReallocRerunP1(0)]
        );
    }

    #[test]
    fn on_p1_exhausted_still_arms_phase2_for_an_unrelated_head() {
        // The head has other PU/Coeff buffers, so its Phase 2 can start.
        let phases = [JobPhase::P1Done, JobPhase::AwaitingP1];
        assert_eq!(
            actions(&on_p1_exhausted(&phases, 1)),
            [Action::ReallocRerunP1(1), Action::ArmP2Head]
        );
    }

    #[test]
    fn on_p1_exhausted_never_arms_another_p1() {
        // Phase 1 is taken by the job that runs again.
        let phases = [
            JobPhase::AwaitingP2,
            JobPhase::AwaitingP1,
            JobPhase::Prepared,
        ];
        assert_eq!(
            actions(&on_p1_exhausted(&phases, 1)),
            [Action::ReallocRerunP1(1)]
        );
    }

    #[test]
    fn exhausted_then_ok_completes_normally() {
        // A full buffer, a second run, ACTIVE1 again, success: the job then
        // goes on as usual, and its OUTPUT buffer is returned once.
        let mut phases = [JobPhase::AwaitingP1];
        assert_eq!(
            actions(&on_p1_exhausted(&phases, 0)),
            [Action::ReallocRerunP1(0)]
        );
        // Still in AwaitingP1, so on_active1 finds it again.
        assert_eq!(actions(&on_active1(&phases)), [Action::CheckP1(0)]);
        phases[0] = JobPhase::P1Done;
        assert_eq!(
            actions(&on_p1_ok(&phases, 0)),
            [
                Action::SrcDone(0),
                Action::IssueDeferredFinish(0),
                Action::ArmP2Head
            ]
        );
    }

    #[test]
    fn on_p1_err_promotes_pop_error() {
        let phases = [JobPhase::P1Errored];
        assert_eq!(actions(&on_p1_err(&phases, 0)), [Action::PopCompleteError]);
    }

    #[test]
    fn on_p1_err_behind_awaiting_p2_is_empty_until_head_pops() {
        // The job with the error waits until it is the head.
        let phases = [JobPhase::AwaitingP2, JobPhase::P1Errored];
        assert!(on_p1_err(&phases, 1).is_empty());
    }

    #[test]
    fn double_p1_error_back_to_back_are_serialised() {
        // After the pop of the first, the second is the head and is popped by
        // the next call.
        let phases = [JobPhase::P1Errored];
        let out = promote(&phases);
        assert_eq!(actions(&out), [Action::PopCompleteError]);
        // Then the queue is empty.
        let phases: [JobPhase; 0] = [];
        assert!(promote(&phases).is_empty());
    }

    #[test]
    fn action_list_reports_full_capacity() {
        let mut a = ActionList::new();
        for _ in 0..MAX_ACTIONS {
            a.push(Action::ArmP2Head);
        }
        assert_eq!(a.len(), MAX_ACTIONS);
        assert!(!a.overflowed());
    }

    /// An action past the capacity is dropped and remembered, without a panic.
    #[test]
    fn action_list_overflow_is_reported() {
        let mut a = ActionList::new();
        for _ in 0..=MAX_ACTIONS {
            a.push(Action::ArmP2Head);
        }
        assert_eq!(a.len(), MAX_ACTIONS);
        assert!(a.overflowed());
    }

    // ─── simulator ────────────────────────────────────────────────────

    #[derive(Copy, Clone, PartialEq, Eq, Debug)]
    enum Event {
        Prepare,
        Active1Ok,
        Active1Err,
        Active2,
        /// ACTIVE1 with a full PU or Coeff buffer, at most once for each job.
        Active1Exhausted,
    }

    /// Carries out the `Action`s on a queue of phases. Each job has an id, to
    /// check that jobs complete in order and once.
    #[derive(Clone, Debug)]
    struct ExecState {
        queue: Vec<(u64, JobPhase)>,
        next_id: u64,
        /// Popped jobs, `true` for done and `false` for an error.
        completed: Vec<(u64, bool)>,
        /// Jobs with a `SrcDone`, at most one each.
        src_done: Vec<u64>,
        /// Jobs in the order they were added.
        push_order: Vec<u64>,
        /// Jobs with an `IssueDeferredFinish`, each once.
        deferred_finish: Vec<u64>,
        /// Jobs with a `ReallocRerunP1`, at most one each.
        reran: Vec<u64>,
    }

    impl ExecState {
        fn new() -> Self {
            Self {
                queue: Vec::new(),
                next_id: 0,
                completed: Vec::new(),
                src_done: Vec::new(),
                push_order: Vec::new(),
                deferred_finish: Vec::new(),
                reran: Vec::new(),
            }
        }

        fn phases(&self) -> Vec<JobPhase> {
            self.queue.iter().map(|(_, p)| *p).collect()
        }

        fn check_invariants(&self) {
            let ph = self.phases();
            assert!(ph.len() <= MAX_DEPTH, "queue exceeded MAX_DEPTH: {:?}", ph);
            let np1 = ph
                .iter()
                .filter(|p| matches!(p, JobPhase::AwaitingP1))
                .count();
            assert!(np1 <= 1, "≤1 AwaitingP1 violated: {:?}", ph);
            // AwaitingP2 only at the head, so at most one.
            for (i, p) in ph.iter().enumerate() {
                if matches!(p, JobPhase::AwaitingP2) {
                    assert_eq!(i, 0, "AwaitingP2 not at head: {:?}", ph);
                }
            }
            // src_done at most once per id.
            let mut seen = self.src_done.clone();
            seen.sort_unstable();
            let mut prev: Option<u64> = None;
            for id in &seen {
                assert!(Some(*id) != prev, "duplicate SrcDone for id={id}");
                prev = Some(*id);
            }
            // completed at most once per id.
            let mut cids: Vec<u64> = self.completed.iter().map(|(id, _)| *id).collect();
            cids.sort_unstable();
            let mut prev: Option<u64> = None;
            for id in &cids {
                assert!(Some(*id) != prev, "duplicate completion for id={id}");
                prev = Some(*id);
            }
        }

        /// Carry out the actions and check the invariants after each.
        fn apply(&mut self, actions: &[Action]) {
            for a in actions {
                match a {
                    Action::CheckP1(_i) => {
                        // The event functions below set the new phase.
                    }
                    Action::SrcDone(i) => {
                        let idx = *i as usize;
                        assert!(idx < self.queue.len(), "SrcDone OOB");
                        let id = self.queue[idx].0;
                        assert!(!self.src_done.contains(&id), "double SrcDone id={id}");
                        self.src_done.push(id);
                    }
                    Action::ArmP2Head => {
                        assert!(!self.queue.is_empty());
                        assert!(
                            matches!(self.queue[0].1, JobPhase::P1Done),
                            "ArmP2Head with non-P1Done head"
                        );
                        self.queue[0].1 = JobPhase::AwaitingP2;
                    }
                    Action::ArmP1(i) => {
                        let idx = *i as usize;
                        assert!(idx < self.queue.len());
                        assert!(
                            matches!(self.queue[idx].1, JobPhase::Prepared),
                            "ArmP1 target not Prepared"
                        );
                        assert!(
                            find_awaiting_p1(&self.phases()).is_none(),
                            "ArmP1 while AwaitingP1 exists"
                        );
                        self.queue[idx].1 = JobPhase::AwaitingP1;
                    }
                    Action::PopCompleteDone => {
                        assert!(!self.queue.is_empty());
                        assert!(
                            matches!(self.queue[0].1, JobPhase::AwaitingP2),
                            "PopCompleteDone with wrong head phase"
                        );
                        let id = self.queue.remove(0).0;
                        // It must be the oldest job not completed yet.
                        let expected = self.next_pending_id();
                        assert_eq!(Some(id), expected, "FIFO order violated");
                        self.completed.push((id, true));
                    }
                    Action::PopCompleteError => {
                        assert!(!self.queue.is_empty());
                        assert!(
                            matches!(self.queue[0].1, JobPhase::P1Errored),
                            "PopCompleteError with wrong head phase"
                        );
                        let id = self.queue.remove(0).0;
                        let expected = self.next_pending_id();
                        assert_eq!(Some(id), expected, "FIFO order violated");
                        self.completed.push((id, false));
                    }
                    Action::RearmWatchdog => {
                        assert!(!self.queue.is_empty(), "RearmWatchdog with empty queue");
                    }
                    Action::IssueDeferredFinish(i) => {
                        let idx = *i as usize;
                        assert!(idx < self.queue.len(), "IssueDeferredFinish OOB");
                        let id = self.queue[idx].0;
                        // It can come more than once for a job; only the first
                        // one counts.
                        if !self.deferred_finish.contains(&id) {
                            self.deferred_finish.push(id);
                        }
                    }
                    Action::ReallocRerunP1(i) => {
                        // The same job runs Phase 1 again; its phase stays.
                        let idx = *i as usize;
                        assert!(idx < self.queue.len(), "ReallocRerunP1 OOB");
                        assert!(
                            matches!(self.queue[idx].1, JobPhase::AwaitingP1),
                            "ReallocRerunP1 target not AwaitingP1"
                        );
                        let id = self.queue[idx].0;
                        assert!(
                            !self.src_done.contains(&id),
                            "re-running Phase 1 for a job whose src was completed"
                        );
                        self.reran.push(id);
                    }
                }
                self.check_invariants();
            }
        }

        fn next_pending_id(&self) -> Option<u64> {
            for id in &self.push_order {
                if !self.completed.iter().any(|(cid, _)| cid == id) {
                    return Some(*id);
                }
            }
            None
        }

        /// Add a `Prepared` job, if the queue has room.
        fn prepare(&mut self) -> bool {
            if self.queue.len() >= MAX_DEPTH {
                return false;
            }
            let id = self.next_id;
            self.next_id += 1;
            self.push_order.push(id);
            self.queue.push((id, JobPhase::Prepared));
            self.check_invariants();
            true
        }

        /// An ACTIVE1 interrupt after which `CheckP1` succeeds or fails.
        fn active1(&mut self, ok: bool) -> bool {
            let ph = self.phases();
            let out = on_active1(&ph);
            if out.is_empty() {
                return false;
            }
            let Action::CheckP1(i) = out.as_slice()[0] else {
                panic!("on_active1 returned non-CheckP1 head");
            };
            self.apply(out.as_slice());
            let idx = i as usize;
            if ok {
                self.queue[idx].1 = JobPhase::P1Done;
                let follow = on_p1_ok(&self.phases(), idx);
                self.apply(follow.as_slice());
            } else {
                self.queue[idx].1 = JobPhase::P1Errored;
                let follow = on_p1_err(&self.phases(), idx);
                self.apply(follow.as_slice());
            }
            // After a pop the new head may be ready too.
            loop {
                let ph = self.phases();
                let more = promote(&ph);
                if more.is_empty() {
                    break;
                }
                let before = self.queue.len();
                self.apply(more.as_slice());
                if self.queue.len() == before
                    && !more
                        .as_slice()
                        .iter()
                        .any(|a| matches!(a, Action::ArmP2Head | Action::ArmP1(_)))
                {
                    break;
                }
            }
            true
        }

        /// An ACTIVE1 interrupt after which `CheckP1` finds a full buffer, at
        /// most once for each job.
        fn active1_exhausted(&mut self) -> bool {
            let ph = self.phases();
            let out = on_active1(&ph);
            if out.is_empty() {
                return false;
            }
            let Action::CheckP1(i) = out.as_slice()[0] else {
                panic!("on_active1 returned non-CheckP1 head");
            };
            let idx = i as usize;
            let id = self.queue[idx].0;
            if self.reran.contains(&id) {
                return false;
            }
            self.apply(out.as_slice());
            // The job stays in AwaitingP1.
            let follow = on_p1_exhausted(&self.phases(), idx);
            self.apply(follow.as_slice());
            loop {
                let ph = self.phases();
                let more = promote(&ph);
                if more.is_empty() {
                    break;
                }
                let before = self.queue.len();
                self.apply(more.as_slice());
                if self.queue.len() == before
                    && !more
                        .as_slice()
                        .iter()
                        .any(|a| matches!(a, Action::ArmP2Head | Action::ArmP1(_)))
                {
                    break;
                }
            }
            true
        }

        fn active2(&mut self) -> bool {
            let ph = self.phases();
            let out = on_active2(&ph);
            if out.is_empty() {
                return false;
            }
            self.apply(out.as_slice());
            loop {
                let ph = self.phases();
                let more = promote(&ph);
                if more.is_empty() {
                    break;
                }
                let before = self.queue.len();
                self.apply(more.as_slice());
                if self.queue.len() == before
                    && !more
                        .as_slice()
                        .iter()
                        .any(|a| matches!(a, Action::ArmP2Head | Action::ArmP1(_)))
                {
                    break;
                }
            }
            true
        }

        fn apply_event(&mut self, e: Event) -> bool {
            match e {
                Event::Prepare => self.prepare(),
                Event::Active1Ok => self.active1(true),
                Event::Active1Err => self.active1(false),
                Event::Active2 => self.active2(),
                Event::Active1Exhausted => self.active1_exhausted(),
            }
        }
    }

    /// Every order of up to `max_trace` events that apply from `state` on, with
    /// the invariants checked after each event.
    fn dfs(state: ExecState, depth: usize, max_trace: usize) {
        if depth == max_trace {
            return;
        }
        for e in [
            Event::Prepare,
            Event::Active1Ok,
            Event::Active1Err,
            Event::Active2,
            Event::Active1Exhausted,
        ] {
            let mut next = state.clone();
            let applied = next.apply_event(e);
            if applied {
                next.check_invariants();
                dfs(next, depth + 1, max_trace);
            }
        }
    }

    #[test]
    fn exhaustive_interleavings_bounded_depth() {
        let state = ExecState::new();
        dfs(state, 0, 8);
    }

    #[test]
    fn happy_path_depth_1() {
        let mut s = ExecState::new();
        assert!(s.prepare());
        // The kernel module starts Phase 1 when it adds a job to an empty
        // queue; `prepare` does not.
        s.queue[0].1 = JobPhase::AwaitingP1;
        s.check_invariants();
        assert!(s.active1(true));
        assert_eq!(s.queue.len(), 1);
        assert!(matches!(s.queue[0].1, JobPhase::AwaitingP2));
        assert_eq!(s.src_done, [0u64]);
        assert_eq!(s.deferred_finish, [0u64]);
        assert!(s.active2());
        assert_eq!(s.queue.len(), 0);
        assert_eq!(s.completed, [(0u64, true)]);
    }

    #[test]
    fn phase1_error_path_depth_1() {
        let mut s = ExecState::new();
        assert!(s.prepare());
        s.queue[0].1 = JobPhase::AwaitingP1;
        assert!(s.active1(false));
        assert_eq!(s.queue.len(), 0);
        assert_eq!(s.completed, [(0u64, false)]);
        // PopCompleteError returns the OUTPUT buffer.
        assert!(s.src_done.is_empty());
    }

    #[test]
    fn two_consecutive_p1_errors_serialised() {
        let mut s = ExecState::new();
        assert!(s.prepare());
        s.queue[0].1 = JobPhase::AwaitingP1;
        assert!(s.active1(false));
        assert!(s.prepare());
        s.queue[0].1 = JobPhase::AwaitingP1;
        assert!(s.active1(false));
        assert_eq!(s.completed, [(0u64, false), (1u64, false)]);
    }

    // ─── pacing model ─────────────────────────────────────────────────

    /// Model of the queue together with the m2m core, which calls `device_run`
    /// once for each `v4l2_m2m_job_finish`, and of the two users of this file
    /// in the kernel module: the function that adds a job and the IRQ thread.
    ///
    /// It counts `p1_stalls`: ACTIVE1 interrupts after which no Phase 1 runs
    /// although frames are left. The hardware would then wait until the next
    /// command list is built. If the deferred finish came only at the job's own
    /// ACTIVE1, that would be one in `MAX_DEPTH` frames.
    struct PacingSim {
        /// Whether the finish is deferred, and the phase, for each queued job.
        queue: Vec<(bool, JobPhase)>,
        /// `device_run` calls that the m2m core still makes
        /// (v4l2-mem2mem.c:462).
        credits: usize,
        frames_left: usize,
        p1_stalls: usize,
        active1_events: usize,
        max_len_seen: usize,
    }

    impl PacingSim {
        fn new(frames: usize) -> Self {
            Self {
                queue: Vec::new(),
                // The first device_run comes from the queued buffer.
                credits: 1,
                frames_left: frames,
                p1_stalls: 0,
                active1_events: 0,
                max_len_seen: 0,
            }
        }

        fn phases(&self) -> Vec<JobPhase> {
            self.queue.iter().map(|(_, p)| *p).collect()
        }

        fn has_awaiting_p1(&self) -> bool {
            self.queue
                .iter()
                .any(|(_, p)| matches!(p, JobPhase::AwaitingP1))
        }

        fn apply(&mut self, list: &ActionList) {
            for a in list.as_slice() {
                match a {
                    Action::CheckP1(_) | Action::SrcDone(_) | Action::RearmWatchdog => {}
                    // The same job runs Phase 1 again; nothing else changes.
                    Action::ReallocRerunP1(i) => {
                        let idx = *i as usize;
                        assert!(idx < self.queue.len(), "ReallocRerunP1 index stale");
                        assert!(matches!(self.queue[idx].1, JobPhase::AwaitingP1));
                    }
                    Action::ArmP2Head => {
                        assert!(matches!(self.queue[0].1, JobPhase::P1Done));
                        self.queue[0].1 = JobPhase::AwaitingP2;
                    }
                    Action::ArmP1(i) => {
                        let idx = *i as usize;
                        assert!(idx < self.queue.len(), "ArmP1 index stale after pop");
                        assert!(matches!(self.queue[idx].1, JobPhase::Prepared));
                        assert!(!self.has_awaiting_p1(), "second AwaitingP1 armed");
                        self.queue[idx].1 = JobPhase::AwaitingP1;
                    }
                    Action::PopCompleteDone | Action::PopCompleteError => {
                        assert!(!self.queue.is_empty());
                        self.queue.remove(0);
                    }
                    Action::IssueDeferredFinish(i) => {
                        let idx = *i as usize;
                        assert!(
                            idx < self.queue.len(),
                            "IssueDeferredFinish index stale after pop"
                        );
                        if self.queue[idx].0 {
                            self.queue[idx].0 = false;
                            self.credits += 1;
                        }
                    }
                }
            }
        }

        fn fixed_point(&mut self) {
            for _ in 0..=MAX_DEPTH {
                let out = promote(&self.phases());
                if out.is_empty() {
                    return;
                }
                self.apply(&out);
            }
            panic!("promote fixed point did not converge");
        }

        /// One `device_run`, up to the end of `arm_async_inner`
        /// (kernel/hevc/submit.rs).
        fn push(&mut self) {
            self.credits -= 1;
            self.frames_left -= 1;
            self.queue.push((false, JobPhase::Prepared));
            assert!(
                self.queue.len() <= MAX_DEPTH,
                "queue exceeded MAX_DEPTH — credit model broken"
            );
            self.max_len_seen = self.max_len_seen.max(self.queue.len());
            let our_idx = self.queue.len() - 1;
            // It calls promote once and starts only the job it added.
            let out = promote(&self.phases());
            if out
                .as_slice()
                .iter()
                .any(|a| matches!(a, Action::ArmP1(i) if *i as usize == our_idx))
            {
                self.queue[our_idx].1 = JobPhase::AwaitingP1;
            }
            if self.queue.len() < MAX_DEPTH {
                self.credits += 1;
            } else {
                self.queue[our_idx].0 = true;
            }
        }

        fn active1_ok(&mut self) {
            let out = on_active1(&self.phases());
            let Some(Action::CheckP1(i)) = out.as_slice().first().copied() else {
                panic!("ACTIVE1 with no AwaitingP1");
            };
            let idx = i as usize;
            self.queue[idx].1 = JobPhase::P1Done;
            let follow = on_p1_ok(&self.phases(), idx);
            self.apply(&follow);
            self.fixed_point();
            self.active1_events += 1;
            if self.frames_left > 0 && !self.has_awaiting_p1() {
                self.p1_stalls += 1;
            }
        }

        fn active2(&mut self) {
            let out = on_active2(&self.phases());
            assert!(!out.is_empty(), "ACTIVE2 with non-AwaitingP2 head");
            self.apply(&out);
            self.fixed_point();
        }

        /// All pending `device_run` calls. They take no time here, so
        /// `p1_stalls` is a lower bound.
        fn kworker(&mut self) {
            while self.credits > 0 && self.frames_left > 0 {
                self.push();
            }
        }

        fn run(&mut self) {
            self.kworker();
            // Phase 2 is shorter than Phase 1 and starts before the next Phase
            // 1, so ACTIVE2 of job N comes before ACTIVE1 of job N+1.
            for _ in 0..10_000 {
                if matches!(self.queue.first(), Some((_, JobPhase::AwaitingP2))) {
                    self.active2();
                } else if self.has_awaiting_p1() {
                    self.active1_ok();
                } else {
                    return;
                }
                self.kworker();
            }
            panic!("pacing sim did not terminate");
        }
    }

    #[test]
    fn steady_state_never_starves_phase1() {
        const FRAMES: usize = 64;
        let mut s = PacingSim::new(FRAMES);
        s.run();
        assert_eq!(s.frames_left, 0, "not every frame was submitted");
        assert!(s.queue.is_empty(), "queue did not drain: {:?}", s.phases());
        assert_eq!(s.active1_events, FRAMES, "one ACTIVE1 per frame");
        assert_eq!(
            s.max_len_seen, MAX_DEPTH,
            "pipeline never reached full depth"
        );
        assert_eq!(
            s.p1_stalls, 0,
            "Phase-1 engine idled at {} of {} ACTIVE1 events",
            s.p1_stalls, FRAMES
        );
    }

    #[test]
    fn steady_state_queue_shape_is_p2_p1_prepared() {
        // Whenever a Phase 1 ends, the head goes to Phase 2, the next job to
        // Phase 1, and a prepared one is behind it, so that the next ACTIVE1
        // finds a job without the m2m worker.
        let mut s = PacingSim::new(32);
        s.kworker();
        let mut shapes_after_a1: Vec<Vec<JobPhase>> = Vec::new();
        for _ in 0..16 {
            if matches!(s.queue.first(), Some((_, JobPhase::AwaitingP2))) {
                s.active2();
            } else {
                s.active1_ok();
                shapes_after_a1.push(s.phases());
            }
            s.kworker();
        }
        let steady = [
            JobPhase::AwaitingP2,
            JobPhase::AwaitingP1,
            JobPhase::Prepared,
        ];
        assert!(shapes_after_a1.len() >= 4, "too few ACTIVE1 samples");
        // The queue is still filling at the first ACTIVE1.
        for (n, shape) in shapes_after_a1.iter().enumerate().skip(1) {
            assert_eq!(shape.as_slice(), &steady, "ACTIVE1 #{n} shape");
        }
    }

    #[test]
    fn depth_cap_holds_under_repeated_prepare() {
        let mut s = ExecState::new();
        assert!(s.prepare());
        assert!(s.prepare());
        assert!(s.prepare());
        // Fourth push must be refused.
        assert!(!s.prepare());
        assert_eq!(s.queue.len(), MAX_DEPTH);
    }

    // ─── refused frames ───────────────────────────────────────────────

    /// The kernel module's queue with the m2m core above it: refused frames,
    /// the job after a full queue, and `job_finish`, which lets the core run
    /// the next `device_run`.
    struct RefusalSim {
        queue: Vec<RefusalJob>,
        next_id: usize,
        /// The m2m core may call `device_run`: the last job's finish came.
        may_run: bool,
        /// Per job, in push order: finishes, OUTPUT and CAPTURE completions.
        finishes: Vec<u32>,
        src_done: Vec<u32>,
        dst_done: Vec<u32>,
        /// Jobs in the order their CAPTURE buffer came back.
        completed: Vec<usize>,
        refused_behind_a_frame: u32,
        longest: usize,
    }

    #[derive(Copy, Clone)]
    struct RefusalJob {
        id: usize,
        phase: JobPhase,
        finish_deferred: bool,
        src_returned: bool,
    }

    impl RefusalSim {
        fn new() -> Self {
            Self {
                queue: Vec::new(),
                next_id: 0,
                may_run: true,
                finishes: Vec::new(),
                src_done: Vec::new(),
                dst_done: Vec::new(),
                completed: Vec::new(),
                refused_behind_a_frame: 0,
                longest: 0,
            }
        }

        /// `snapshot_phases`: the first `MAX_DEPTH` jobs only.
        fn phases(&self) -> Vec<JobPhase> {
            self.queue.iter().take(MAX_DEPTH).map(|j| j.phase).collect()
        }

        fn finish(&mut self, id: usize) {
            self.finishes[id] += 1;
            assert_eq!(self.finishes[id], 1, "second job_finish of {id}");
            assert_eq!(id + 1, self.next_id, "finish of a job that is not running");
            self.may_run = true;
        }

        fn complete(&mut self, id: usize, src_returned: bool) {
            if !src_returned {
                self.src_done[id] += 1;
            }
            self.dst_done[id] += 1;
            assert_eq!(self.completed.len(), id, "frame {id} overtook an older one");
            self.completed.push(id);
        }

        /// A popped job: its buffers, then its finish if nothing issued it.
        fn retire(&mut self, j: RefusalJob) {
            self.complete(j.id, j.src_returned);
            if self.finishes[j.id] == 0 {
                self.finish(j.id);
            }
        }

        fn device_run(&mut self, refused: bool) {
            let id = self.next_id;
            self.next_id += 1;
            self.finishes.push(0);
            self.src_done.push(0);
            self.dst_done.push(0);
            self.may_run = false;
            if refused {
                self.refused_behind_a_frame += u32::from(!self.queue.is_empty());
                if on_refused(self.queue.len()) == Refusal::CompleteNow {
                    self.complete(id, false);
                    self.finish(id);
                    return;
                }
            }
            self.queue.push(RefusalJob {
                id,
                phase: if refused {
                    JobPhase::P1Errored
                } else {
                    JobPhase::Prepared
                },
                finish_deferred: false,
                src_returned: false,
            });
            self.longest = self.longest.max(self.queue.len());
            let at = self.queue.len() - 1;
            if !refused
                && promote(&self.phases())
                    .as_slice()
                    .contains(&Action::ArmP1(at as u8))
            {
                self.queue[at].phase = JobPhase::AwaitingP1;
            }
            if self.queue.len() < MAX_DEPTH {
                self.finish(id);
            } else {
                self.queue[at].finish_deferred = true;
            }
        }

        fn apply(&mut self, actions: &ActionList, realloc_ok: bool) {
            assert!(!actions.overflowed());
            for a in actions.as_slice() {
                match *a {
                    Action::CheckP1(_) | Action::RearmWatchdog => {}
                    Action::SrcDone(i) => {
                        let j = &mut self.queue[i as usize];
                        j.src_returned = true;
                        self.src_done[j.id] += 1;
                    }
                    Action::ArmP2Head => self.queue[0].phase = JobPhase::AwaitingP2,
                    Action::ArmP1(i) => self.queue[i as usize].phase = JobPhase::AwaitingP1,
                    Action::PopCompleteDone => {
                        let j = self.queue.remove(0);
                        assert_eq!(j.phase, JobPhase::AwaitingP2);
                        self.retire(j);
                    }
                    Action::PopCompleteError => {
                        let j = self.queue.remove(0);
                        assert_eq!(j.phase, JobPhase::P1Errored);
                        self.retire(j);
                    }
                    Action::IssueDeferredFinish(i) => {
                        let j = &mut self.queue[i as usize];
                        if core::mem::take(&mut j.finish_deferred) {
                            let id = j.id;
                            self.finish(id);
                        }
                    }
                    Action::ReallocRerunP1(i) => {
                        if !realloc_ok {
                            self.queue[i as usize].phase = JobPhase::P1Errored;
                        }
                    }
                }
            }
        }

        /// `fixed_point_promote`, which gives up after `MAX_DEPTH` passes.
        fn settle(&mut self) {
            for _ in 0..MAX_DEPTH {
                let out = promote(&self.phases());
                self.apply(&out, true);
            }
            let ph = self.phases();
            assert!(promote(&ph).is_empty(), "work left after the event: {ph:?}");
        }

        fn active1(&mut self, result: u32) {
            let Some(i) = find_awaiting_p1(&self.phases()) else {
                return;
            };
            let follow = match result {
                0 => {
                    self.queue[i].phase = JobPhase::P1Errored;
                    on_p1_err(&self.phases(), i)
                }
                1 | 2 => on_p1_exhausted(&self.phases(), i),
                _ => {
                    self.queue[i].phase = JobPhase::P1Done;
                    on_p1_ok(&self.phases(), i)
                }
            };
            self.apply(&follow, result == 1);
            self.settle();
        }

        fn active2(&mut self) {
            let out = on_active2(&self.phases());
            self.apply(&out, true);
            self.settle();
        }

        /// `pigra_hevc_rs_watchdog_expired`: every queued job, in order.
        fn watchdog(&mut self) {
            while !self.queue.is_empty() {
                let j = self.queue.remove(0);
                self.retire(j);
            }
        }

        /// Between events a queue with jobs waits for an interrupt.
        fn check(&self) {
            let ph = self.phases();
            assert!(self.queue.len() <= MAX_DEPTH + 1);
            assert!(
                ph.is_empty()
                    || ph.contains(&JobPhase::AwaitingP1)
                    || ph[0] == JobPhase::AwaitingP2,
                "nothing will move the queue: {ph:?}"
            );
        }
    }

    #[test]
    fn refused_frames_complete_in_order_and_once() {
        const RUNS: u64 = 2_000;
        const EVENTS: usize = 200;
        let mut behind = 0;
        let mut longest = 0;
        for seed in 1..=RUNS {
            let mut rng = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15);
            // xorshift64
            let mut roll = |n: u64| {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                (rng >> 32) % n
            };
            let mut s = RefusalSim::new();
            for _ in 0..EVENTS {
                match roll(16) {
                    0..=5 if s.may_run => s.device_run(roll(3) == 0),
                    6..=10 => s.active1(roll(8) as u32),
                    11..=14 => s.active2(),
                    15 if roll(8) == 0 => s.watchdog(),
                    _ => {}
                }
                s.check();
            }
            // STREAMOFF: no new job; the interrupts still to come empty the
            // queue.
            for _ in 0..=2 * MAX_DEPTH {
                s.active1(u32::MAX);
                s.active2();
            }
            assert!(s.queue.is_empty(), "seed {seed}: jobs left");
            assert_eq!(s.completed.len(), s.next_id);
            for per_job in [&s.finishes, &s.src_done, &s.dst_done] {
                assert!(per_job.iter().all(|&n| n == 1), "seed {seed}: {per_job:?}");
            }
            behind += s.refused_behind_a_frame;
            longest = longest.max(s.longest);
        }
        // The runs contain the cases in question.
        assert!(behind > 0);
        assert_eq!(longest, MAX_DEPTH + 1);
    }

    #[test]
    fn refused_frame_waits_only_behind_older_ones() {
        assert_eq!(on_refused(0), Refusal::CompleteNow);
        for queued in 1..=MAX_DEPTH + 1 {
            assert_eq!(on_refused(queued), Refusal::Queue);
        }
    }
}
