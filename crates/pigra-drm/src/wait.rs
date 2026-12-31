// SPDX-License-Identifier: GPL-2.0-only
//! The pace of upstream's `wait_for(COND, 100)` (7.4 `v3d_drv.h:562-589`), the
//! macro behind every register wait of the driver.
//!
//! The mirror functions that wait (`cache::clean`, `gmp::idle_axi`,
//! `sms::reset`, `tee::*`, and `flush` / `init` of `pigra-v3d-mmu`) take the
//! wait as a parameter: a function that looks at a condition until it holds or
//! the time is up, and says which. They stay free of clocks and sleeps, and
//! each caller passes the wait its context allows. The kernel wrapper builds
//! its two from [`wait_for`] (`kernel/v3d/bank.rs`).

/// The `MS` of every `wait_for` upstream's driver makes: 100 ms
/// (v3d_gem.c:46, :121, :233, :242; v3d_mmu.c:52, :62; v3d_power.c:19, :38).
const WAIT_LIMIT_NS: u64 = 100_000_000;
/// `Wmin` of `wait_for` (v3d_drv.h:589): the first sleep, 10 us.
const WAIT_MIN_US: u32 = 10;
/// `Wmax` of `wait_for` (v3d_drv.h:589): a sleep shorter than this is doubled
/// for the next one, so the longest is 1280 us.
const WAIT_MAX_US: u32 = 1000;

/// `__wait_for` (v3d_drv.h:562-587): look at `cond`, pause between two looks,
/// and give up once [`WAIT_LIMIT_NS`] have passed, never without one more look
/// after that, because the time may have gone to a preemption. `true` = `cond`
/// held.
///
/// `now_ns` is a monotonic clock (upstream `ktime_get_raw`), `pause_us` waits
/// for at least its argument (upstream `usleep_range(w, 2 * w)`).
///
/// The first look comes before the first clock read, where upstream reads the
/// clock twice: a register that is already idle, the usual case on the submit
/// path, costs one read of it and nothing else. The limit then runs from the
/// first look that failed.
pub fn wait_for(
    cond: &mut dyn FnMut() -> bool,
    mut now_ns: impl FnMut() -> u64,
    mut pause_us: impl FnMut(u32),
) -> bool {
    if cond() {
        return true;
    }
    let end = now_ns().saturating_add(WAIT_LIMIT_NS);
    let mut pause = WAIT_MIN_US;
    loop {
        pause_us(pause);
        if pause < WAIT_MAX_US {
            pause *= 2;
        }
        let expired = now_ns() > end;
        if cond() {
            return true;
        }
        if expired {
            return false;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::cell::{Cell, RefCell};
    use std::vec::Vec;

    /// What one wait did: its result, the looks at the condition, the reads of
    /// the clock and the pauses it asked for.
    #[derive(Debug, PartialEq, Eq)]
    struct Trace {
        held: bool,
        looks: u32,
        clock_reads: u32,
        pauses_us: Vec<u32>,
    }

    /// Runs `wait_for` over a clock that moves by `stretch` times each pause;
    /// the condition holds from look `holds_at` on (`None`: never).
    fn run(holds_at: Option<u32>, stretch: u64) -> Trace {
        let clock = Cell::new(0u64);
        let clock_reads = Cell::new(0u32);
        let pauses = RefCell::new(Vec::new());
        let mut looks = 0u32;
        let held = wait_for(
            &mut || {
                looks += 1;
                holds_at.is_some_and(|n| looks >= n)
            },
            || {
                clock_reads.set(clock_reads.get() + 1);
                clock.get()
            },
            |us| {
                pauses.borrow_mut().push(us);
                clock.set(clock.get() + u64::from(us) * 1_000 * stretch);
            },
        );
        Trace {
            held,
            looks,
            clock_reads: clock_reads.get(),
            pauses_us: pauses.into_inner(),
        }
    }

    /// An idle register costs one look: no clock read, no pause.
    #[test]
    fn a_condition_that_holds_costs_one_look() {
        assert_eq!(
            run(Some(1), 1),
            Trace {
                held: true,
                looks: 1,
                clock_reads: 0,
                pauses_us: Vec::new(),
            }
        );
    }

    /// The pauses are upstream's: 10 us, doubled while under 1000 us, then
    /// 1280 us each.
    #[test]
    fn pauses_double_up_to_the_first_one_past_wmax() {
        let t = run(Some(11), 1);
        assert!(t.held);
        assert_eq!(t.looks, 11);
        assert_eq!(
            t.pauses_us,
            [10, 20, 40, 80, 160, 320, 640, 1280, 1280, 1280]
        );
    }

    /// A condition that never holds ends after 100 ms of the clock, however
    /// many looks that is: 7 doubling pauses (1270 us) and 78 of 1280 us are the
    /// first past it (101 110 us), and one more look follows.
    #[test]
    fn the_limit_is_time_not_looks() {
        let t = run(None, 1);
        assert!(!t.held);
        assert_eq!(t.pauses_us.len(), 7 + 78);
        assert_eq!(t.looks, 7 + 78 + 1);
        let slow = run(None, 10);
        assert!(!slow.held);
        assert!(slow.looks < t.looks);
    }

    /// The caller was away for the whole limit: the condition is looked at once
    /// more before the wait fails.
    #[test]
    fn one_more_look_after_the_time_is_up() {
        let all_the_time = WAIT_LIMIT_NS;
        assert!(run(Some(2), all_the_time).held);
        let t = run(Some(3), all_the_time);
        assert_eq!((t.held, t.looks), (false, 2));
    }
}
