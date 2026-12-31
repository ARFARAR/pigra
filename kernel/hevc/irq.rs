// SPDX-License-Identifier: GPL-2.0
//
// HEVC decoder interrupt handler, hevc_d_hw.c:210-264.
//
// The hard half reads and acknowledges `ARG_IC_ICTRL` through the pigra-hevc
// mirror (`irq::handle`): the interrupt is level triggered, so it has to be
// cleared there. It counts each event in a sequence counter, so that
// back-to-back events are not lost, and wakes the thread.
//
// The thread runs the pipeline state machine of the mirror crate over the
// in-flight queue: it checks Phase 1, arms the phases and completes the jobs.
// A completion may sleep and a pool realloc does, so neither can run in
// hard-IRQ context. ACTIVE2 is serviced before ACTIVE1, so that Phase 1 can
// move on to Phase 2 without delay (hevc_d_hw.c:224-227).

use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use kernel::device::{Bound, Device};
use kernel::irq::{IrqReturn, ThreadedHandler, ThreadedIrqReturn};
use kernel::prelude::*;
use kernel::sync::Arc;

use crate::bank::IntcDevres;
use crate::mirror::irq as mirror_irq;
use crate::mmio_adapter::KernelBank;



/// Events seen by the hard half, one counter per interrupt bit. The thread
/// compares them with the `*_CONSUMED` cursors below.
pub(crate) static ACTIVE1_SEQ: AtomicU64 = AtomicU64::new(0);
pub(crate) static ACTIVE2_SEQ: AtomicU64 = AtomicU64::new(0);
/// Time from `armed_at` to the completion of each job, summed, for the log.
/// Near the run's wall clock: the hardware is the limit; far below it: it was
/// left idle.
pub(crate) static JOB_HW_US_SUM: AtomicU64 = AtomicU64::new(0);
pub(crate) static JOB_HW_N: AtomicU64 = AtomicU64::new(0);
/// The part of the sum above up to the arm of Phase 2.
pub(crate) static JOB_P1_US_SUM: AtomicU64 = AtomicU64::new(0);
/// Monotonic ns of the last ACTIVE1 hard IRQ, the end of the Phase 1 interval
/// below.
pub(crate) static A1_HARD_NS: AtomicU64 = AtomicU64::new(0);
/// Phase 1 hardware time, from the arm (`hw_armed_ns`) to ACTIVE1, summed:
/// without the time in the queue, which `JOB_P1_US_SUM` includes.
pub(crate) static P1_HW_US_SUM: AtomicU64 = AtomicU64::new(0);
pub(crate) static P1_HW_N: AtomicU64 = AtomicU64::new(0);

/// ACTIVE1 dispatches that left no job armed for Phase 1: that half of the
/// Argon is idle until the m2m worker delivers the next `prepare_job`.
/// Upstream does not have the gap, because its `ctx->p1out` credit
/// (hevc_d_h265.c:2118-2119) does not depend on the PU/Coeff slot credit
/// (hevc_d_hw.c:416, hevc_d_h265.c:2039): a prepared job always waits behind
/// the running one. Should be near 0 against `A1_DISPATCHES`, except at the
/// end of a stream (`pipeline::append_refill`).
pub(crate) static P1_IDLE_AFTER_A1: AtomicU64 = AtomicU64::new(0);
/// ACTIVE1 events that reached the dispatch (spurious ones excluded), the
/// decoded frame count.
pub(crate) static A1_DISPATCHES: AtomicU64 = AtomicU64::new(0);
/// Deferred `job_finish` calls issued by the thread. In steady state one per
/// frame.
pub(crate) static REFILL_ISSUED: AtomicU64 = AtomicU64::new(0);

/// How many of the `*_SEQ` events the thread has taken. The loop acts only on
/// new events (SEQ > CONSUMED); the job state alone is not enough. Completing
/// an `AWAITING_P2` head without a new ACTIVE2 would hand its buffers to the
/// next job while Phase 2 still runs on them, which wedges the AXI bus.
pub(crate) static ACTIVE1_CONSUMED: AtomicU64 = AtomicU64::new(0);
pub(crate) static ACTIVE2_CONSUMED: AtomicU64 = AtomicU64::new(0);

/// Start a bind with the four event cursors above at 0, as upstream's
/// `ictl_init` of its two claim queues (hevc_d_hw.c:416-417). Called by probe
/// before the IRQ is registered; the previous bind's IRQ was freed before its
/// teardown returned, so no handler can move them concurrently.
pub(crate) fn reset_irq_cursors() {
    ACTIVE1_SEQ.store(0, Ordering::Relaxed);
    ACTIVE2_SEQ.store(0, Ordering::Relaxed);
    ACTIVE1_CONSUMED.store(0, Ordering::Relaxed);
    ACTIVE2_CONSUMED.store(0, Ordering::Relaxed);
}
pub(crate) static H264_SEQ: AtomicU64 = AtomicU64::new(0);
pub(crate) static VP9_SEQ: AtomicU64 = AtomicU64::new(0);

/// Interrupts with no event bit set (upstream's `IRQ_NONE`) plus threaded
/// events with no job in the matching phase. Printed as `spurious=` on every
/// `stream WxH stopped:` line (`submit::pigra_hevc_rs_h265_stop`).
pub(crate) static SPURIOUS_COUNT: AtomicU64 = AtomicU64::new(0);

/// `Action::CheckP1` seen by `dispatch_actions`. The ACTIVE1 loop consumes
/// its own `CheckP1`, so this must stay 0; otherwise the state machine asked
/// for a Phase 1 check where there is no status to act on, and the action was
/// dropped.
pub(crate) static DISPATCH_CHECKP1: AtomicU64 = AtomicU64::new(0);

/// Interrupts handed to the thread.
pub(crate) static HANDLED_COUNT: AtomicU64 = AtomicU64::new(0);

/// Test knob, 0 = off: every Nth ACTIVE1 dispatch stalls this thread for
/// `HEVC_ABLATE_IRQ_STALL_MS` while it holds the in-flight queue, between
/// selecting the `AwaitingP1` job and checking its Phase 1. The stall outlasts
/// the head's watchdog budget, so the expiry comes in the middle of the event:
/// it must wait at the queue mutex (`submit::HEVC_WATCHDOG_WAITED`), then
/// complete the whole queue with ERROR once this thread lets go
/// (`submit::HEVC_WATCHDOG_FIRED` == stalls), and the stream must go on
/// (`ablate_stall_past_watchdog`). On healthy hardware the watchdog never
/// fires, so nothing else exercises that path. A compile-time constant: with
/// 0 the branch folds away.
pub(crate) const HEVC_ABLATE_IRQ_STALL_EVERY: u32 = 0;
/// ACTIVE1 dispatches counted while the knob above is non-zero.
pub(crate) static HEVC_ABLATE_A1_EVENTS: AtomicU32 = AtomicU32::new(0);
/// Stalls taken, printed as `stall=<every>/<stalls>` on the `stopped:` line.
pub(crate) static HEVC_ABLATE_IRQ_STALLS: AtomicU32 = AtomicU32::new(0);
/// Stall length, both knobs. The head's watchdog is armed no later than the
/// stall starts (at its push, or re-armed at the previous pop), so it
/// expires at most `HEVC_WATCHDOG_TIMEOUT_MS` into the stall; a quarter of
/// the budget on top covers the delayed-work timer slack.
const HEVC_ABLATE_IRQ_STALL_MS: i64 = HEVC_WATCHDOG_TIMEOUT_MS + HEVC_WATCHDOG_TIMEOUT_MS / 4;
/// After the stall: polls for the blocked expiry to complete the queue. It
/// acquires the mutex as soon as the stall drops it, so one watchdog budget
/// of polls only bounds the broken case.
const HEVC_ABLATE_FIRE_WAIT_POLLS: i64 = HEVC_WATCHDOG_TIMEOUT_MS / HEVC_ABLATE_FIRE_POLL_MS;
/// Poll period of the wait above: the 1 ms tick of the STREAMOFF drain
/// (`submit::pigra_hevc_rs_h265_stop`).
const HEVC_ABLATE_FIRE_POLL_MS: i64 = 1;

/// Test knob for the realloc leg, 0 = off: every Nth `ReallocRerunP1` sleeps
/// `HEVC_ABLATE_IRQ_STALL_MS` under the queue mutex between the pool realloc
/// and the Phase 1 re-arm, in place of a `dma_alloc_attrs` that sleeps past
/// the head's budget under memory pressure. The expiry that comes meanwhile
/// waits at the mutex and then finds the Argon just triggered: it must defer
/// (`submit::HEVC_WATCHDOG_DEFERRED`) and not cut that Phase 1
/// (`submit::HEVC_WATCHDOG_FIRED` stays 0, and so does the output).
pub(crate) const HEVC_ABLATE_REALLOC_STALL_EVERY: u32 = 0;
/// `ReallocRerunP1` executions counted while the knob above is non-zero.
static HEVC_ABLATE_REALLOCS: AtomicU32 = AtomicU32::new(0);
/// Realloc stalls taken, numbered in their log lines.
static HEVC_ABLATE_REALLOC_STALLS: AtomicU32 = AtomicU32::new(0);

/// Count one event (an ACTIVE1 dispatch, a realloc) on `events` and report
/// whether it is the Nth for knob value `every`. With `every` at 0 it returns
/// before touching `events`.
#[inline(always)]
fn ablate_every(every: u32, events: &AtomicU32) -> bool {
    if every == 0 {
        return false;
    }
    let n = events.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    n % every == 0
}

/// Body of `HEVC_ABLATE_IRQ_STALL_EVERY`, entered with the queue `guard` of
/// an ACTIVE1 event whose `AwaitingP1` job is selected and not checked yet:
/// 1. sleep `HEVC_ABLATE_IRQ_STALL_MS` holding the guard: the head's watchdog
///    expires inside the stall and waits at the mutex
///    (`HEVC_WATCHDOG_WAITED`);
/// 2. release the guard and poll until that expiry has completed the queue
///    (`HEVC_WATCHDOG_FIRED` moved). The caller then drops the event.
///
/// Nothing can be armed between the stall and the expiry: this thread
/// dispatches nothing until FIRED moves, `device_run` may push but never
/// arms Phase 1 while the selected job is the one in `AwaitingP1`
/// (`pipeline::promote`) and never arms Phase 2, and a Phase 2 ahead of the
/// selected job (milliseconds) finishes inside the stall. So the Argon is idle
/// for the whole stall: the expiry cuts no live DMA, and it does not defer
/// itself for a recent trigger (`submit::HEVC_LAST_ARM_NS`), which would leave
/// the kill untested. The expiry's cursor resync consumes the dropped ACTIVE1.
/// If the expiry does not come within the poll bound, the event is handed back
/// under the lock (the expiry's FIRED count and resync both happen under it)
/// so that the stream cannot hang on it, and the failure is logged.
#[cold]
fn ablate_stall_past_watchdog(
    queue: &crate::submit::InFlightQueue,
    guard: kernel::sync::MutexGuard<'_, crate::submit::InFlightJobs>,
    dev: &Device<Bound>,
) {
    let n = HEVC_ABLATE_IRQ_STALLS.fetch_add(1, Ordering::Relaxed) + 1;
    // One line per stall, to pair with the expiry's line.
    dev_warn!(
        dev,
        "pigra_hevc: ABLATE irq stall #{} ({} ms) holding the in-flight queue\n",
        n,
        HEVC_ABLATE_IRQ_STALL_MS,
    );
    let fired = crate::submit::HEVC_WATCHDOG_FIRED.load(Ordering::Acquire);
    kernel::time::delay::fsleep(kernel::time::Delta::from_millis(HEVC_ABLATE_IRQ_STALL_MS));
    drop(guard);
    for _ in 0..HEVC_ABLATE_FIRE_WAIT_POLLS {
        if crate::submit::HEVC_WATCHDOG_FIRED.load(Ordering::Acquire) != fired {
            return;
        }
        kernel::time::delay::fsleep(kernel::time::Delta::from_millis(HEVC_ABLATE_FIRE_POLL_MS));
    }
    let _relock = queue.lock();
    if crate::submit::HEVC_WATCHDOG_FIRED.load(Ordering::Acquire) == fired {
        ACTIVE1_CONSUMED.fetch_sub(1, Ordering::Relaxed);
        dev_err!(
            dev,
            "pigra_hevc: ablation stall #{}: watchdog did not fire - ACTIVE1 handed back\n",
            n,
        );
    }
}

/// Body of `HEVC_ABLATE_REALLOC_STALL_EVERY`: one line per stall, then the
/// sleep, still under the queue mutex like the `dma_alloc_attrs` it stands in
/// for. The caller re-arms Phase 1 after it.
#[cold]
fn ablate_realloc_stall(dev: &Device<Bound>) {
    let n = HEVC_ABLATE_REALLOC_STALLS.fetch_add(1, Ordering::Relaxed) + 1;
    dev_warn!(
        dev,
        "pigra_hevc: ABLATE realloc stall #{} ({} ms) before the Phase-1 re-arm\n",
        n,
        HEVC_ABLATE_IRQ_STALL_MS,
    );
    kernel::time::delay::fsleep(kernel::time::Delta::from_millis(HEVC_ABLATE_IRQ_STALL_MS));
}

/// IRQ handler state: the INTC register bank, to read and clear
/// `ARG_IC_ICTRL` in hard-IRQ context, and the bound device.
///
/// The callbacks get no device argument (`handle(&self)`,
/// `handle_threaded(&self)`, rust/kernel/irq/request.rs:277-285), so the
/// handler borrows the device for the binding lifetime `'b`: the registration
/// that owns it is a `ThreadedRegistration<'b, _>` (:377) inside
/// `PigraHevcData<'b>`, and its drop (`free_irq`, :446-458) runs before that
/// borrow ends. With it `DevresLt::access(dev)` (rust/kernel/devres.rs:481)
/// needs no revocation check.
#[pin_data]
pub(crate) struct HevcIrqHandler<'b> {
    pub(crate) dev: &'b Device<Bound>,
    pub(crate) intc: Arc<IntcDevres>,
}

impl ThreadedHandler for HevcIrqHandler<'_> {
    fn handle(&self) -> ThreadedIrqReturn {
        let dev = self.dev;
        let access = match self.intc.access(dev) {
            Ok(a) => a,
            Err(_) => return ThreadedIrqReturn::None,
        };
        let bank = KernelBank::new(&*access);
        let events = mirror_irq::handle(&bank);
        if !events.any {
            SPURIOUS_COUNT.fetch_add(1, Ordering::Relaxed);
            return ThreadedIrqReturn::None;
        }
        // ACTIVE2 before ACTIVE1 (hevc_d_hw.c:224-227). Release pairs with the
        // Acquire load in the thread.
        if events.active2 {
            ACTIVE2_SEQ.fetch_add(1, Ordering::Release);
        }
        if events.active1 {
            ACTIVE1_SEQ.fetch_add(1, Ordering::Release);
            // The end of Phase 1, taken here so that it does not include the
            // wakeup of the thread.
            // SAFETY: no arguments; reads the monotonic clock.
            A1_HARD_NS.store(unsafe { crate::v4l2::pigra_hevc_ktime_ns() }, Ordering::Relaxed);
        }
        if events.h264 {
            H264_SEQ.fetch_add(1, Ordering::Release);
        }
        if events.vp9 {
            VP9_SEQ.fetch_add(1, Ordering::Release);
        }
        HANDLED_COUNT.fetch_add(1, Ordering::Relaxed);
        // The completion helpers can sleep, so the thread does the rest
        // (deviation DEV-152).
        ThreadedIrqReturn::WakeThread
    }

    fn handle_threaded(&self) -> IrqReturn {
        let dev = self.dev;
        // Take the new events one by one, ACTIVE2 ahead of ACTIVE1
        // (hevc_d_hw.c:224-227); what each of them means for the queued jobs
        // is decided by `crate::mirror::pipeline`.
        let queue_raw = crate::submit::IN_FLIGHT_QUEUE.load(Ordering::Acquire);
        if queue_raw.is_null() {
            return IrqReturn::Handled;
        }
        // SAFETY: the lifetime rules on `submit::HEVC_DEVRES` — this thread
        // runs only while the IRQ is registered, and `free_irq` (the
        // `_hevc_irq` field drop) waits for it before `release_statics`
        // frees the queue.
        let queue: &crate::submit::InFlightQueue = unsafe { &*queue_raw };

        loop {
            // The queue mutex is taken before the event is consumed and
            // dropped only after its last action. Every job below is a borrow
            // of the locked queue (`q`), so none can be popped and freed
            // meanwhile by the watchdog, the m2m worker's unwind or teardown,
            // which all take the same mutex. Upstream has this exclusion from
            // its claim queue (a callback runs with `ictl->no_sched` raised,
            // hevc_d_hw.c:86-106). Sleeping under it is allowed (realloc
            // `dma_alloc_attrs`, the vb2/m2m/media completions); it is taken
            // outside every `Devres::try_access` RCU section. Consuming the
            // cursors under it also orders them after a watchdog's resync
            // (submit.rs `pigra_hevc_rs_watchdog_expired`).
            let mut guard = queue.lock();
            let q: &mut crate::submit::InFlightJobs = &mut guard;
            let a2_new = ACTIVE2_SEQ.load(Ordering::Acquire)
                > ACTIVE2_CONSUMED.load(Ordering::Relaxed);
            let a1_new = ACTIVE1_SEQ.load(Ordering::Acquire)
                > ACTIVE1_CONSUMED.load(Ordering::Relaxed);
            if !a2_new && !a1_new {
                break;
            }

            if a2_new {
                ACTIVE2_CONSUMED.fetch_add(1, Ordering::Relaxed);
                let (buf, n) = snapshot_phases(q);
                let out = crate::mirror::pipeline::on_active2(&buf[..n]);
                if out.is_empty() {
                    // Spurious ACTIVE2: the head is not in Phase 2.
                    SPURIOUS_COUNT.fetch_add(1, Ordering::Relaxed);
                    continue;
                }
                dispatch_actions(&out, q, dev);
                fixed_point_promote(q, dev);
                continue;
            }

            // a1_new
            ACTIVE1_CONSUMED.fetch_add(1, Ordering::Relaxed);
            let (buf, n) = snapshot_phases(q);
            let out = crate::mirror::pipeline::on_active1(&buf[..n]);
            let i = match out.as_slice().first() {
                Some(crate::mirror::pipeline::Action::CheckP1(i)) => *i as usize,
                _ => {
                    // Spurious ACTIVE1: no job is in Phase 1.
                    SPURIOUS_COUNT.fetch_add(1, Ordering::Relaxed);
                    continue;
                }
            };
            let Some(job) = q.get(i) else {
                SPURIOUS_COUNT.fetch_add(1, Ordering::Relaxed);
                continue;
            };
            // Test knob, see `HEVC_ABLATE_IRQ_STALL_EVERY`. The stall consumes
            // the guard and this event is dropped: the expiry it provokes
            // completes the queue.
            if ablate_every(HEVC_ABLATE_IRQ_STALL_EVERY, &HEVC_ABLATE_A1_EVENTS) {
                ablate_stall_past_watchdog(queue, guard, dev);
                continue;
            }
            // Register reads only, no sleeps.
            let check = crate::submit::phase1_check(job);
            match check {
                // The PU or Coeff pool ran out of space. The frame is not
                // completed here: `phase1_cb` hands the same `dec_env` to
                // `phase1_thread`, which grows the pool and re-runs Phase 1
                // (hevc_d_h265.c:2124-2186). The job stays AWAITING_P1, so no
                // other job can start Phase 1 meanwhile.
                Ok(crate::submit::P1Outcome::Exhausted(_bits)) => {
                    let nth = job.p1_realloc_count.fetch_add(1, Ordering::Relaxed);
                    if nth >= crate::submit::HEVC_P1_REALLOC_MAX_RETRIES {
                        // Upstream retries until the allocation fails; see
                        // `HEVC_P1_REALLOC_MAX_RETRIES`.
                        dev_err!(
                            dev,
                            "pigra_hevc: phase1 still exhausted after {} reallocs - failing frame\n",
                            nth,
                        );
                        job.state
                            .store(crate::job::JOB_STATE_P1_ERRORED, Ordering::Release);
                        let (buf2, n2) = snapshot_phases(q);
                        let follow = crate::mirror::pipeline::on_p1_err(&buf2[..n2], i);
                        dispatch_actions(&follow, q, dev);
                        fixed_point_promote(q, dev);
                    } else {
                        // The phase stays AwaitingP1.
                        let (buf2, n2) = snapshot_phases(q);
                        let follow =
                            crate::mirror::pipeline::on_p1_exhausted(&buf2[..n2], i);
                        dispatch_actions(&follow, q, dev);
                        fixed_point_promote(q, dev);
                    }
                }
                Ok(crate::submit::P1Outcome::Ok) => {
                    job.state
                        .store(crate::job::JOB_STATE_P1_DONE, Ordering::Release);
                    let (buf2, n2) = snapshot_phases(q);
                    let follow = crate::mirror::pipeline::on_p1_ok(&buf2[..n2], i);
                    dispatch_actions(&follow, q, dev);
                    fixed_point_promote(q, dev);
                }
                Err(_) => {
                    job.state
                        .store(crate::job::JOB_STATE_P1_ERRORED, Ordering::Release);
                    let (buf2, n2) = snapshot_phases(q);
                    let follow = crate::mirror::pipeline::on_p1_err(&buf2[..n2], i);
                    dispatch_actions(&follow, q, dev);
                    fixed_point_promote(q, dev);
                }
            }
            // By now the next job should be in Phase 1, see
            // `P1_IDLE_AFTER_A1`.
            A1_DISPATCHES.fetch_add(1, Ordering::Relaxed);
            let (buf3, n3) = snapshot_phases(q);
            if !buf3[..n3]
                .iter()
                .any(|p| matches!(p, JobPhase::AwaitingP1))
            {
                P1_IDLE_AFTER_A1.fetch_add(1, Ordering::Relaxed);
            }
        }
        IrqReturn::Handled
    }
}

use crate::mirror::pipeline::{Action, JobPhase};
use crate::submit::HEVC_WATCHDOG_TIMEOUT_MS;

/// The phases of the queued jobs, as an array and its used length, the input
/// of the pipeline state machine.
///
/// At most `pipeline::MAX_DEPTH` entries. The queue itself can hold one more:
/// the tail's deferred finish is issued when its Phase 1 completes, while the
/// head may still be in Phase 2, so the m2m core can hand `device_run` a 4th
/// job. That entry is left out, so it cannot start Phase 1 before the head
/// leaves. The caller holds the queue lock for the whole event, so the
/// snapshot and the actions see the same queue.
pub(crate) fn snapshot_phases(
    queue: &crate::submit::InFlightJobs,
) -> ([JobPhase; crate::mirror::pipeline::MAX_DEPTH], usize) {
    let mut buf = [JobPhase::Prepared; crate::mirror::pipeline::MAX_DEPTH];
    let n = queue.len().min(crate::mirror::pipeline::MAX_DEPTH);
    for i in 0..n {
        let s = queue[i].state.load(Ordering::Acquire);
        buf[i] = match s {
            crate::job::JOB_STATE_PREPARED => JobPhase::Prepared,
            crate::job::JOB_STATE_AWAITING_P1 => JobPhase::AwaitingP1,
            crate::job::JOB_STATE_P1_DONE => JobPhase::P1Done,
            crate::job::JOB_STATE_P1_ERRORED => JobPhase::P1Errored,
            crate::job::JOB_STATE_AWAITING_P2 => JobPhase::AwaitingP2,
            // No other value is ever stored.
            _ => JobPhase::Prepared,
        };
    }
    (buf, n)
}

/// Execute one batch of pipeline actions on the locked queue. The caller
/// holds the queue mutex for the whole batch, so every job an action touches
/// is borrowed from `queue` and cannot be popped or freed by another context
/// meanwhile. The steps that may sleep (the realloc's `dma_alloc_attrs`,
/// `vb2_buffer_done`, `media_request_manual_complete`, `v4l2_m2m_job_finish`)
/// run under it: none of them takes this mutex or waits for a holder of it
/// (job_finish only schedules the next `device_run`,
/// v4l2-mem2mem.c:448-463).
fn dispatch_actions(
    actions: &crate::mirror::pipeline::ActionList,
    queue: &mut crate::submit::InFlightJobs,
    dev: &Device<Bound>,
) {
    if actions.overflowed() {
        // More than MAX_ACTIONS for one event: a bug of the state machine, and
        // the action is lost. The watchdog ends a job this leaves behind.
        dev_err!(
            dev,
            "pigra_hevc: pipeline action list overflowed - an action was dropped\n"
        );
    }
    for a in actions.as_slice() {
        match a {
            Action::CheckP1(_) => {
                // Not expected: the event loop runs `phase1_check` itself and
                // dispatches what follows from it. There is no result to act
                // on here, so the action is dropped; reported once.
                if DISPATCH_CHECKP1.fetch_add(1, Ordering::Relaxed) == 0 {
                    dev_err!(
                        dev,
                        "pigra_hevc: CheckP1 reached dispatch_actions - action ignored\n"
                    );
                }
            }
            Action::SrcDone(i) => {
                if let Some(job) = queue.get(*i as usize) {
                    // SAFETY: src_vb_ptr stays valid until vb2_buffer_done
                    // consumes it, and nobody else can complete the job
                    // while this thread holds the queue.
                    unsafe {
                        crate::v4l2::pigra_hevc_c_buf_done(
                            job.src_vb_ptr,
                            crate::v4l2::VB2_BUF_STATE_DONE,
                        );
                    }
                }
            }
            Action::ArmP2Head => {
                if let Some(job) = queue.first() {
                    let us = job.armed_at.elapsed().as_micros_ceil();
                    job.p1_us
                        .store(us.clamp(0, u32::MAX as i64) as u32, Ordering::Relaxed);
                    let a1 = A1_HARD_NS.load(Ordering::Relaxed);
                    if a1 != 0 {
                        let hw = job.hw_armed_ns.load(Ordering::Acquire);
                        if hw != 0 && a1 > hw {
                            P1_HW_US_SUM.fetch_add((a1 - hw) / 1000, Ordering::Relaxed);
                            P1_HW_N.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    if let Err(_e) = crate::submit::arm_p2_head(job) {
                        dev_err!(dev, "pigra_hevc: arm_p2_head failed\n");
                    }
                }
            }
            Action::ArmP1(i) => {
                // The transition to AWAITING_P1 is the right to arm, as in the
                // push path of `arm_async_inner`.
                if let Some(job) = queue.get(*i as usize) {
                    if job.state.load(Ordering::Acquire) == crate::job::JOB_STATE_PREPARED {
                        job.state
                            .store(crate::job::JOB_STATE_AWAITING_P1, Ordering::Release);
                        if let Err(_e) = crate::submit::arm_p1_job(job) {
                            // A Phase 1 that cannot be armed is completed
                            // with ERROR at once, as by the fail leg of
                            // `phase1_claimed` (hevc_d_h265.c:2205-2206,
                            // :2235-2236), and not left for the watchdog. No
                            // `SrcDone` has run for this job, so the caller's
                            // next `fixed_point_promote` pass completes src and
                            // dst once it is at the head (`PopCompleteError`).
                            dev_err!(dev, "pigra_hevc: arm_p1_job failed\n");
                            job.state
                                .store(crate::job::JOB_STATE_P1_ERRORED, Ordering::Release);
                        }
                    }
                }
            }
            Action::PopCompleteDone => {
                // `remove` moves the KBox out: from here this thread is its
                // only owner, and dropping it at the end of the arm is the
                // one free.
                let popped = if queue.is_empty() {
                    None
                } else {
                    queue.remove(0).ok()
                };
                if let Some(job) = popped {
                    let us = job.armed_at.elapsed().as_micros_ceil();
                    if us > 0 {
                        JOB_HW_US_SUM.fetch_add(us as u64, Ordering::Relaxed);
                        JOB_HW_N.fetch_add(1, Ordering::Relaxed);
                        JOB_P1_US_SUM
                            .fetch_add(job.p1_us.load(Ordering::Relaxed) as u64, Ordering::Relaxed);
                    }
                    // Only the non-`_sync` cancel is allowed here: an expiry
                    // may be waiting on the queue mutex this thread holds
                    // (see `pigra_hevc_c_watchdog_cancel`).
                    // SAFETY: C helper is ready-gated + sleep-free.
                    unsafe { crate::v4l2::pigra_hevc_c_watchdog_cancel() };
                    crate::power::job_completed();
                    // `phase2_done` (hevc_d_h265.c:2026-2034). The src was
                    // returned by the `SrcDone` action; touching src_vb_ptr
                    // here would be a use after free.
                    // SAFETY: C handles stashed at submit; this thread owns
                    // the popped job. The helpers may sleep: only the queue
                    // mutex is held.
                    unsafe {
                        crate::v4l2::pigra_hevc_c_buf_done(
                            job.dst_vb_ptr,
                            crate::v4l2::VB2_BUF_STATE_DONE,
                        );
                        crate::v4l2::pigra_hevc_c_media_request_complete(
                            job.src_req,
                        );
                    }
                    // No-op if the early finish was issued for this job.
                    crate::submit::try_issue_finish(&job);
                }
            }
            Action::PopCompleteError => {
                // Same single-owner move as `PopCompleteDone`.
                let (popped, prev_state) = if queue.is_empty() {
                    (None, 0u32)
                } else {
                    let s = queue[0].state.load(Ordering::Acquire);
                    (queue.remove(0).ok(), s)
                };
                if let Some(job) = popped {
                    // Non-`_sync`, as in `PopCompleteDone`.
                    // SAFETY: C helper is ready-gated + sleep-free.
                    unsafe { crate::v4l2::pigra_hevc_c_watchdog_cancel() };
                    // `SrcDone` returned the src when the job went to P1_DONE,
                    // so it is still ours only in the states before that.
                    let src_still_ours = matches!(
                        prev_state,
                        crate::job::JOB_STATE_PREPARED
                            | crate::job::JOB_STATE_AWAITING_P1
                            | crate::job::JOB_STATE_P1_ERRORED,
                    );
                    // SAFETY: C handles stashed at submit; this thread owns
                    // the popped job. Helpers may sleep (queue mutex only).
                    unsafe {
                        if src_still_ours {
                            crate::v4l2::pigra_hevc_c_buf_done(
                                job.src_vb_ptr,
                                crate::v4l2::VB2_BUF_STATE_ERROR,
                            );
                        }
                        crate::v4l2::pigra_hevc_c_buf_done(
                            job.dst_vb_ptr,
                            crate::v4l2::VB2_BUF_STATE_ERROR,
                        );
                        crate::v4l2::pigra_hevc_c_media_request_complete(
                            job.src_req,
                        );
                    }
                    // No-op if the early finish was issued for this job.
                    crate::submit::try_issue_finish(&job);
                }
            }
            Action::RearmWatchdog => {
                // Schedule the watchdog for the new head, with what is left of
                // its budget, at least 1 ms.
                let head_elapsed_ms: Option<i64> =
                    queue.first().map(|j| j.armed_at.elapsed().as_millis());
                if let Some(elapsed_ms) = head_elapsed_ms {
                    let remaining = HEVC_WATCHDOG_TIMEOUT_MS - elapsed_ms;
                    let clamped = remaining
                        .max(1)
                        .min(HEVC_WATCHDOG_TIMEOUT_MS)
                        as core::ffi::c_uint;
                    // SAFETY: C helper is ready-gated + sleep-free.
                    unsafe { crate::v4l2::pigra_hevc_c_watchdog_schedule(clamped) };
                }
            }
            Action::ReallocRerunP1(i) => {
                // `phase1_thread` (hevc_d_h265.c:2124-2156): grow the exhausted
                // pools of this job's slot, take the job's base and stride from
                // the new allocation, then arm Phase 1 of the same job again
                // (`phase1_claimed(dev, de)`, :2156). No other job uses the
                // slot, see `pool_realloc_exhausted`, and none can start
                // Phase 1 meanwhile, as this one stays AWAITING_P1.
                //
                // On any failure the job becomes P1_ERRORED, and the caller's
                // `fixed_point_promote` completes it with ERROR once it is at
                // the head.
                let Some(job) = queue.get_mut(*i as usize) else {
                    continue;
                };
                if job.state.load(Ordering::Acquire) != crate::job::JOB_STATE_AWAITING_P1 {
                    continue;
                }
                // This sleeps (dma_alloc_attrs) under the queue mutex, and
                // under memory pressure it can outlast the head's 2 s budget.
                // A watchdog expiry then waits at the mutex until after the
                // re-arm below. By the head's age alone it would reset the
                // Argon under that Phase 1; it also requires a full budget
                // since the last trigger (`submit::HEVC_LAST_ARM_NS`, which
                // `arm_p1_job` sets), so it schedules itself again.
                let outcome = (|| -> Result {
                    let r = crate::submit::pool_realloc_exhausted(job)?;
                    crate::submit::apply_pool_realloc(job, &r)?;
                    // Test knob, see `HEVC_ABLATE_REALLOC_STALL_EVERY`.
                    if ablate_every(HEVC_ABLATE_REALLOC_STALL_EVERY, &HEVC_ABLATE_REALLOCS) {
                        ablate_realloc_stall(dev);
                    }
                    crate::submit::arm_p1_job(job)
                })();
                if outcome.is_err() {
                    dev_err!(dev, "pigra_hevc: phase1 pool realloc/re-arm failed\n");
                    job.state
                        .store(crate::job::JOB_STATE_P1_ERRORED, Ordering::Release);
                }
            }
            Action::IssueDeferredFinish(i) => {
                // The state machine emits this for every job; only one marked
                // by `arm_async_inner` still owes its job_finish. It lets the
                // m2m core run the next `device_run`.
                if let Some(job) = queue.get(*i as usize) {
                    if job.finish_deferred.swap(false, Ordering::AcqRel) {
                        REFILL_ISSUED.fetch_add(1, Ordering::Relaxed);
                        crate::submit::try_issue_finish(job);
                    }
                }
            }
        }
    }
}

/// Re-run `promote` until it returns no action, at most
/// [`crate::mirror::pipeline::MAX_DEPTH`] times. Each pass may pop
/// (`PopCompleteError`) or arm (`ArmP2Head` / `ArmP1`). A failed `ArmP1` costs
/// two passes (arm, then pop), so a series of failed arms can leave work for
/// the next event; the scheduled watchdog (`RearmWatchdog`) covers that. Runs
/// on the locked queue, inside the event that called it.
fn fixed_point_promote(
    queue: &mut crate::submit::InFlightJobs,
    dev: &Device<Bound>,
) {
    for _ in 0..crate::mirror::pipeline::MAX_DEPTH {
        let (buf, n) = snapshot_phases(queue);
        let out = crate::mirror::pipeline::promote(&buf[..n]);
        if out.is_empty() {
            return;
        }
        dispatch_actions(&out, queue, dev);
    }
}








