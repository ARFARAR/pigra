// SPDX-License-Identifier: GPL-2.0-only
//! Who holds the decoder's power.
//!
//! Upstream takes one runtime PM reference per OUTPUT stream (7.4
//! `hevc_d_video.c:580`, `:606`) and drops it after an unbounded wait for the
//! decoder. This driver's waits are bounded, so three events have no upstream
//! counterpart: a STREAMOFF whose drain timed out, a watchdog expiry, and an
//! unbind under open streams. [`PowerRefs`] decides what each of them does to
//! the usage count. It performs nothing: the kernel wrapper stores the word
//! and makes the runtime PM calls.
//!
//! References held = [`PowerRefs::held`], always:
//! - one per stream, from STREAMON to a STREAMOFF that saw its jobs finish;
//! - one more (the pin) from a watchdog expiry until a later job completes
//!   both phases. The expiry completes a job the decoder did not finish, so
//!   until then nothing proves the decoder idle.

/// What the caller does to the runtime PM usage count after an event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum RefChange {
    /// Nothing.
    None,
    /// Take one reference. The device is already active.
    Get,
    /// Drop one reference and let the device idle.
    Put,
}

/// [`PowerRefs::stream_stopped`] without a counted stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoStreamRef;

/// What the unbind does once runtime PM is disabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct UnbindPlan {
    /// References to drop, without an idle request.
    pub refs: u32,
    /// How many of them belonged to streams (for the log).
    pub streams: u32,
    /// Whether an active device may be powered off.
    pub power_off: bool,
}

/// The references one bind holds, packed in a word so that the wrapper can
/// keep it in an atomic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PowerRefs(u32);

/// Set while the decoder is not proven idle. The low bits count streams.
const WEDGED: u32 = 1 << 31;

impl PowerRefs {
    /// The value of a stored word.
    pub const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }

    /// The word to store.
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// Streams that hold a reference.
    pub const fn streams(self) -> u32 {
        self.0 & !WEDGED
    }

    /// Whether the pin is held.
    pub const fn wedged(self) -> bool {
        self.0 & WEDGED != 0
    }

    /// References held in total.
    pub const fn held(self) -> u32 {
        self.streams() + self.wedged() as u32
    }

    /// STREAMON succeeded with the reference it took first.
    #[must_use]
    pub const fn stream_started(self) -> Self {
        Self(self.0.wrapping_add(1))
    }

    /// STREAMOFF finished waiting for the stream's jobs. `drained`: they are
    /// gone. Otherwise the decoder may still be on one of them, so the
    /// stream's reference stays until the unbind.
    pub const fn stream_stopped(self, drained: bool) -> Result<(Self, RefChange), NoStreamRef> {
        if self.streams() == 0 {
            return Err(NoStreamRef);
        }
        if !drained {
            return Ok((self, RefChange::None));
        }
        Ok((Self(self.0 - 1), RefChange::Put))
    }

    /// The watchdog is about to complete a job the decoder did not finish.
    /// The job's stream holds a reference, so the pin needs no resume.
    pub const fn job_timed_out(self) -> (Self, RefChange) {
        if self.wedged() {
            return (self, RefChange::None);
        }
        (Self(self.0 | WEDGED), RefChange::Get)
    }

    /// A job completed both phases. An expiry empties the queue, so this job
    /// was started after it, and each phase runs one job at a time: the
    /// decoder has left the job that timed out.
    pub const fn job_completed(self) -> (Self, RefChange) {
        if !self.wedged() {
            return (self, RefChange::None);
        }
        (Self(self.0 & !WEDGED), RefChange::Put)
    }

    /// The device goes away: no stream can start or stop, no job is queued.
    /// `jobs_abandoned`: some were completed without the decoder.
    pub const fn unbound(self, jobs_abandoned: bool) -> UnbindPlan {
        UnbindPlan {
            refs: self.held(),
            streams: self.streams(),
            power_off: !self.wedged() && !jobs_abandoned,
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::collections::{HashSet, VecDeque};
    use std::vec::Vec;

    #[test]
    fn drained_streamoff_returns_the_reference() {
        let s = PowerRefs::default().stream_started();
        assert_eq!(s.held(), 1);
        assert_eq!(
            s.stream_stopped(true),
            Ok((PowerRefs::default(), RefChange::Put))
        );
    }

    #[test]
    fn timed_out_streamoff_keeps_the_reference() {
        let s = PowerRefs::default().stream_started();
        assert_eq!(s.stream_stopped(false), Ok((s, RefChange::None)));
    }

    #[test]
    fn stop_without_a_start_is_refused() {
        assert_eq!(PowerRefs::default().stream_stopped(true), Err(NoStreamRef));
        // The pin is not a stream.
        let (pinned, _) = PowerRefs::default().job_timed_out();
        assert_eq!(pinned.stream_stopped(true), Err(NoStreamRef));
    }

    #[test]
    fn watchdog_pins_once_and_a_completed_job_unpins_once() {
        let s = PowerRefs::default().stream_started();
        let (p, first) = s.job_timed_out();
        assert_eq!((p.held(), first), (2, RefChange::Get));
        assert_eq!(p.job_timed_out(), (p, RefChange::None));
        assert_eq!(p.job_completed(), (s, RefChange::Put));
        assert_eq!(s.job_completed(), (s, RefChange::None));
    }

    #[test]
    fn unbind_powers_off_only_an_idle_decoder() {
        let s = PowerRefs::default().stream_started().stream_started();
        let plan = |refs, streams, power_off| UnbindPlan {
            refs,
            streams,
            power_off,
        };
        assert_eq!(s.unbound(false), plan(2, 2, true));
        assert_eq!(s.unbound(true), plan(2, 2, false));
        assert_eq!(s.job_timed_out().0.unbound(false), plan(3, 2, false));
    }

    // ── simulator ────────────────────────────────────────────────────────
    //
    // The device, its queue and two streams, driven through every reachable
    // interleaving. The word under test decides the reference changes; the
    // model keeps the usage count, the power and what the decoder is really
    // doing, and checks them after every step.

    const STREAMS: usize = 2;
    const QUEUE_MAX: usize = 2;

    #[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
    enum Fd {
        Closed,
        Open,
        Streaming,
        /// STREAMOFF gave up on the drain: the pools are leaked, and the
        /// stream may still have jobs queued.
        TimedOut,
    }

    #[derive(Clone, PartialEq, Eq, Hash, Debug)]
    struct Sim {
        word: PowerRefs,
        /// The runtime PM usage count.
        usage: u32,
        powered: bool,
        fds: [Fd; STREAMS],
        /// Owners of the queued jobs, oldest first.
        queue: Vec<usize>,
        /// The decoder may still be running a job already completed ERROR.
        runaway: bool,
        /// A STREAMOFF timed out: later STREAMONs are refused.
        leaked: bool,
        bound: bool,
    }

    #[derive(Clone, Copy, Debug)]
    enum Event {
        Open(usize),
        Close(usize),
        StreamOn(usize),
        StreamOnFails(usize),
        Job(usize),
        JobDone,
        JobErrored,
        Timeout,
        StreamOffDrained(usize),
        StreamOffTimedOut(usize),
        /// The asynchronous suspend a put asked for.
        Suspend,
        UnbindDrained,
        UnbindJobsLeft,
    }

    impl Sim {
        fn new() -> Self {
            Sim {
                word: PowerRefs::default(),
                usage: 0,
                powered: true, // probe leaves the device active
                fds: [Fd::Closed; STREAMS],
                queue: Vec::new(),
                runaway: false,
                leaked: false,
                bound: true,
            }
        }

        fn decoder_may_run(&self) -> bool {
            self.runaway || !self.queue.is_empty()
        }

        fn get(&mut self) {
            self.usage += 1;
            self.powered = true;
        }

        fn put(&mut self) {
            assert!(self.usage > 0, "usage count underflow");
            self.usage -= 1;
        }

        fn mmio(&self) {
            assert!(self.powered, "register access while off");
        }

        fn power_off(&mut self) {
            assert!(!self.decoder_may_run(), "powered off while running");
            self.powered = false;
        }

        fn apply(&mut self, change: RefChange) {
            match change {
                RefChange::None => {}
                RefChange::Get => {
                    assert!(
                        self.powered,
                        "a get without a resume needs an active device"
                    );
                    self.usage += 1;
                }
                RefChange::Put => self.put(),
            }
        }

        /// The state after `ev`, or `None` where `ev` cannot happen.
        fn step(&self, ev: Event) -> Option<Self> {
            let mut s = self.clone();
            match ev {
                Event::Open(i) if s.bound && s.fds[i] == Fd::Closed => s.fds[i] = Fd::Open,
                // A close is a STREAMOFF first, so only a stopped fd closes.
                Event::Close(i) if matches!(s.fds[i], Fd::Open | Fd::TimedOut) => {
                    s.fds[i] = Fd::Closed;
                }
                Event::StreamOn(i) if s.bound && !s.leaked && s.fds[i] == Fd::Open => {
                    s.get();
                    s.word = s.word.stream_started();
                    s.fds[i] = Fd::Streaming;
                }
                Event::StreamOnFails(i) if s.bound && s.fds[i] == Fd::Open => {
                    s.get();
                    s.put();
                }
                Event::Job(i)
                    if s.bound && s.fds[i] == Fd::Streaming && s.queue.len() < QUEUE_MAX =>
                {
                    s.mmio();
                    s.queue.push(i);
                }
                Event::JobDone if !s.queue.is_empty() => {
                    s.mmio();
                    s.queue.remove(0);
                    s.runaway = false;
                    let (word, change) = s.word.job_completed();
                    s.word = word;
                    s.apply(change);
                }
                // Phase 1 failed: the decoder finished it, but phase 2 never
                // ran, so this proves nothing about an earlier runaway job.
                Event::JobErrored if !s.queue.is_empty() => {
                    s.mmio();
                    s.queue.remove(0);
                }
                Event::Timeout if !s.queue.is_empty() => {
                    s.mmio();
                    let (word, change) = s.word.job_timed_out();
                    s.word = word;
                    s.apply(change);
                    s.queue.clear();
                    s.runaway = true;
                }
                Event::StreamOffDrained(i)
                    if s.fds[i] == Fd::Streaming && !s.queue.contains(&i) =>
                {
                    s.fds[i] = Fd::Open;
                    if s.bound {
                        let (word, change) = s.word.stream_stopped(true).expect("counted stream");
                        s.word = word;
                        s.apply(change);
                    }
                }
                Event::StreamOffTimedOut(i)
                    if s.bound && s.fds[i] == Fd::Streaming && s.queue.contains(&i) =>
                {
                    s.fds[i] = Fd::TimedOut;
                    s.leaked = true;
                    let (word, change) = s.word.stream_stopped(false).expect("counted stream");
                    s.word = word;
                    s.apply(change);
                }
                Event::Suspend if s.bound && s.usage == 0 && s.powered => s.power_off(),
                Event::UnbindDrained if s.bound && s.queue.is_empty() => s.unbind(false),
                Event::UnbindJobsLeft if s.bound && !s.queue.is_empty() => {
                    s.queue.clear();
                    s.runaway = true;
                    s.unbind(true);
                }
                _ => return None,
            }
            Some(s)
        }

        fn unbind(&mut self, jobs_abandoned: bool) {
            let plan = self.word.unbound(jobs_abandoned);
            for _ in 0..plan.refs {
                self.put();
            }
            if self.powered && plan.power_off {
                self.power_off();
            }
            self.word = PowerRefs::default();
            self.bound = false;
            assert_eq!(self.usage, 0, "references left after the unbind");
            // Only a decoder that may still run is left on.
            assert_eq!(self.powered, self.runaway);
        }

        fn check(&self) {
            assert_eq!(self.usage, self.word.held(), "count != references held");
            if self.bound {
                assert!(self.powered || !self.decoder_may_run());
            }
        }
    }

    #[test]
    fn every_reachable_state_keeps_the_invariants() {
        let mut events = std::vec![
            Event::JobDone,
            Event::JobErrored,
            Event::Timeout,
            Event::Suspend,
            Event::UnbindDrained,
            Event::UnbindJobsLeft,
        ];
        for i in 0..STREAMS {
            events.extend([
                Event::Open(i),
                Event::Close(i),
                Event::StreamOn(i),
                Event::StreamOnFails(i),
                Event::Job(i),
                Event::StreamOffDrained(i),
                Event::StreamOffTimedOut(i),
            ]);
        }

        let mut seen = HashSet::from([Sim::new()]);
        let mut todo = VecDeque::from([Sim::new()]);
        while let Some(s) = todo.pop_front() {
            for &ev in &events {
                if let Some(next) = s.step(ev) {
                    next.check();
                    if seen.insert(next.clone()) {
                        todo.push_back(next);
                    }
                }
            }
        }

        // The search reached what it is about.
        let any = |f: &dyn Fn(&Sim) -> bool| seen.iter().any(f);
        assert!(any(
            &|s| s.fds == [Fd::Streaming; STREAMS] && s.queue == [0, 1]
        ));
        assert!(any(&|s| s.word.wedged()
            && s.word.streams() == 0
            && s.bound));
        assert!(any(&|s| s.fds.contains(&Fd::TimedOut) && s.queue.is_empty()));
        assert!(any(&|s| !s.bound && s.fds.contains(&Fd::Streaming)));
        assert!(any(&|s| !s.bound && s.powered));
        assert!(any(&|s| !s.powered
            && s.bound
            && s.fds == [Fd::Open; STREAMS]));
    }
}
