// SPDX-License-Identifier: GPL-2.0-only
//! The race branch of `pt::L2Fill`, executed on the host.
//!
//! A map that drops `hw_lock` around each L2-page allocation takes every
//! decision of its fill loop from `pt::L2Fill`. `Mapper::critical_section`
//! below is such a loop, over a model of `mmu->tables[]` and the top table:
//! one call is one critical
//! section, from taking `hw_lock` to dropping it. All shared state lives under
//! the lock and the allocation touches none of it, so the only points where a
//! second CPU can act are between critical sections — `explore` runs every
//! interleaving of two mappers' critical sections and checks the invariants of
//! `L2Fill` on every complete schedule. `single_mapper_equals_upstream_loop`
//! pins the race-free projection to the upstream loop (bcm2712-iommu.c:287-315).

extern crate std;

use pigra_iommu::pigra_regs::iommu::pte;
use pigra_iommu::pt::{L2Fill, L2Step, PtConfig};
use std::collections::BTreeSet;
use std::vec;
use std::vec::Vec;

/// 16 KiB kernel: 4096 PTEs per L2 table, four top entries each.
const LX_SHIFT_16K: u32 = 12;
const TOP_PER_L2: usize = 4;
/// `tables[]` length of the model; spans and pre-populated subsets range over it.
const NUM_L2: usize = 4;
/// First pfn the allocator hands to mapper `k`; pages are told apart by it.
const PFN_BASE: [u32; 2] = [0x1000, 0x2000];
/// Distance between two pages of one mapper (> TOP_PER_L2: no overlap).
const PFN_STRIDE: u32 = 0x10;
/// `bcm2712_iommu_get_page` failure (bcm2712-iommu.c:133-136).
const ALLOC_FAILED: u32 = 0;
/// A pfn whose last top-table entry carries into VALID: `link` must refuse it.
const PFN_TOO_BIG: u32 = pte::PFN_MASK - 1;

fn cfg() -> PtConfig {
    PtConfig {
        aperture_base: 40u64 << 30,
        aperture_end: 44u64 << 30,
        bigpage_mask: 0xf000,
        superpage_mask: 0xff000,
        lx_pagewords_shift: LX_SHIFT_16K,
    }
}

#[derive(Clone)]
struct World {
    /// Page published at `tables[i]` (pfn), as upstream's `mmu->tables[]`.
    tables: Vec<Option<u32>>,
    /// The top table.
    top: Vec<u32>,
    /// Indices populated before any mapper ran (linked by an earlier map).
    initial: Vec<bool>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    Walked,
    Failed,
}

/// What this mapper's n-th allocation returns.
#[derive(Clone, Copy, Debug)]
enum Fault {
    None,
    AllocFails(u32),
    PfnTooBig(u32),
}

#[derive(Clone)]
struct Mapper {
    k: usize,
    fill: L2Fill,
    first: usize,
    last: usize,
    fault: Fault,
    /// The shim's `spare` pointer (here: the page's pfn).
    spare: Option<u32>,
    /// Allocation done outside the lock, reported after the relock.
    pending: Option<u32>,
    alloc_for: Option<usize>,
    allocated: Vec<u32>,
    installed: Vec<usize>,
    freed: Vec<u32>,
    surplus: Option<u32>,
    steps: u32,
    lost_race: u32,
    reused_after_loss: u32,
    end: Option<End>,
}

impl Mapper {
    fn new(k: usize, first: usize, last: usize, fault: Fault) -> Self {
        Self {
            k,
            fill: L2Fill {
                lxp: first as u32,
                lxp_last: last as u32,
                spare_pfn: None,
            },
            first,
            last,
            fault,
            spare: None,
            pending: None,
            alloc_for: None,
            allocated: Vec::new(),
            installed: Vec::new(),
            freed: Vec::new(),
            surplus: None,
            steps: 0,
            lost_race: 0,
            reused_after_loss: 0,
            end: None,
        }
    }

    /// `pigra_iommu_get_page` outside the lock.
    fn allocate(&mut self) -> u32 {
        let n = self.allocated.len() as u32;
        let pfn = match self.fault {
            Fault::AllocFails(at) if at == n => ALLOC_FAILED,
            Fault::PfnTooBig(at) if at == n => PFN_TOO_BIG,
            _ => PFN_BASE[self.k] + n * PFN_STRIDE,
        };
        if pfn != ALLOC_FAILED {
            self.allocated.push(pfn);
        }
        pfn
    }

    /// The `:311-315` exit: unlock, free the held page, -ENOMEM.
    fn fail(&mut self) {
        self.end = Some(End::Failed);
        if let Some(p) = self.spare.take() {
            self.freed.push(p);
        }
    }

    /// One critical section of the fill loop: from `spin_lock_irqsave`
    /// (the first one, or the relock after an allocation) to the unlock.
    fn critical_section(&mut self, w: &mut World, cfg: &PtConfig) {
        if let Some(pfn) = self.pending.take() {
            // After the relock.
            if self.alloc_for.is_some_and(|i| w.tables[i].is_some()) {
                self.lost_race += 1;
            }
            if self.fill.allocated(pfn).is_err() {
                self.fail();
                return;
            }
            self.spare = Some(pfn);
        }
        loop {
            self.steps += 1;
            match self.fill.next(w.tables.len(), |i| w.tables[i].is_some()) {
                Ok(L2Step::Walk) => {
                    assert!(
                        w.tables[self.first..=self.last].iter().all(Option::is_some),
                        "Walk with a table of {}..={} missing",
                        self.first,
                        self.last
                    );
                    self.end = Some(End::Walked);
                    // After the final unlock: the l2_surplus branch.
                    if let Some(p) = self.spare.take() {
                        self.surplus = Some(p);
                        self.freed.push(p);
                    }
                    return;
                }
                Ok(L2Step::Alloc) => {
                    assert!(self.spare.is_none(), "Alloc while a page is held");
                    self.alloc_for = Some(self.fill.lxp as usize);
                    let pfn = self.allocate();
                    self.pending = Some(pfn);
                    return;
                }
                Ok(L2Step::Install { lxp, pfn }) => {
                    let i = lxp as usize;
                    assert_eq!(Some(pfn.get()), self.spare, "Install of a page not held");
                    assert!(w.tables[i].is_none(), "Install over a populated index");
                    if self.fill.link(&mut w.top, cfg).is_err() {
                        self.fail();
                        return;
                    }
                    if self.alloc_for != Some(i) {
                        self.reused_after_loss += 1;
                    }
                    w.tables[i] = self.spare.take();
                    self.installed.push(i);
                }
                Err(_) => {
                    self.fail();
                    return;
                }
            }
        }
    }
}

#[derive(Default)]
struct Tally {
    schedules: u64,
    surplus: u64,
    reused_after_loss: u64,
    lost_race: u64,
    failed: u64,
}

fn check_schedule(w: &World, ms: &[Mapper; 2], t: &mut Tally) {
    t.schedules += 1;
    let mut pages_allocated = BTreeSet::new();
    let mut pages_accounted = BTreeSet::new();
    let mut installed = BTreeSet::new();
    for m in ms {
        let k = m.last - m.first + 1;
        let end = m.end.expect("every mapper finishes");
        let faulted = !matches!(m.fault, Fault::None);
        assert!(faulted || end == End::Walked, "no fault, yet {end:?}");
        if end == End::Failed {
            t.failed += 1;
        }
        // Bounded: allocations ≤ installs + 1, next() ≤ 2K + 1.
        assert!(m.allocated.len() <= m.installed.len() + 1);
        assert!(
            m.steps as usize <= 2 * k + 1,
            "{} steps for K = {k}",
            m.steps
        );
        if let Some(p) = m.surplus {
            assert_eq!(end, End::Walked);
            assert_eq!(m.allocated.len(), m.installed.len() + 1);
            assert!(m.lost_race > 0, "a surplus page without a lost race");
            t.surplus += 1;
            assert!(
                !w.top.contains(&(pte::VALID | p)),
                "surplus page was linked"
            );
        }
        t.reused_after_loss += u64::from(m.reused_after_loss);
        t.lost_race += u64::from(m.lost_race);
        for &p in &m.allocated {
            assert!(pages_allocated.insert(p));
        }
        for &p in &m.freed {
            assert!(pages_accounted.insert(p), "page {p:#x} freed twice");
        }
        for &i in &m.installed {
            assert!(installed.insert(i), "index {i} installed twice");
        }
    }
    // Two mappers can not both end with a surplus: each would have lost its
    // last allocation to an install the other made after its own last one.
    assert!(ms.iter().filter(|m| m.surplus.is_some()).count() <= 1);
    for (i, slot) in w.tables.iter().enumerate() {
        let words = &w.top[i * TOP_PER_L2..(i + 1) * TOP_PER_L2];
        match slot {
            Some(pfn) if !w.initial[i] => {
                assert!(installed.contains(&i));
                assert!(pages_accounted.insert(*pfn), "installed page also freed");
                for (n, &word) in words.iter().enumerate() {
                    assert_eq!(word, pte::VALID | (pfn + n as u32));
                }
            }
            _ => {
                assert!(!installed.contains(&i));
                assert!(words.iter().all(|&v| v == 0), "top entries of {i} written");
            }
        }
    }
    // Conservation: every allocated page is installed or freed, exactly once.
    assert_eq!(pages_allocated, pages_accounted, "leaked or foreign page");
}

/// Every interleaving of the two mappers' critical sections.
fn explore(w: &World, ms: &[Mapper; 2], cfg: &PtConfig, t: &mut Tally) {
    let mut any = false;
    for k in 0..2 {
        if ms[k].end.is_some() {
            continue;
        }
        any = true;
        let (mut w2, mut ms2) = (w.clone(), ms.clone());
        ms2[k].critical_section(&mut w2, cfg);
        explore(&w2, &ms2, cfg, t);
    }
    if !any {
        check_schedule(w, ms, t);
    }
}

fn spans() -> Vec<(usize, usize)> {
    (0..NUM_L2)
        .flat_map(|a| (a..NUM_L2).map(move |b| (a, b)))
        .collect()
}

fn world(initial_mask: u32) -> World {
    let initial: Vec<bool> = (0..NUM_L2).map(|i| (initial_mask >> i) & 1 == 1).collect();
    World {
        // A pre-populated index holds a page no mapper allocated.
        tables: initial
            .iter()
            .map(|&p| p.then_some(pte::PFN_MASK & !0xff))
            .collect(),
        top: vec![0u32; NUM_L2 * TOP_PER_L2],
        initial,
    }
}

/// Two mappers, every pair of spans over every pre-populated subset, every
/// interleaving: the safety, no-hidden-page, conservation and bound
/// invariants hold, and both race outcomes (surplus freed, spare reused for
/// the next index) actually occur.
#[test]
fn two_mappers_every_interleaving() {
    let cfg = cfg();
    let mut t = Tally::default();
    for mask in 0..(1u32 << NUM_L2) {
        for &(a0, a1) in &spans() {
            for &(b0, b1) in &spans() {
                let ms = [
                    Mapper::new(0, a0, a1, Fault::None),
                    Mapper::new(1, b0, b1, Fault::None),
                ];
                let w = world(mask);
                explore(&w, &ms, &cfg, &mut t);
            }
        }
    }
    std::println!(
        "{} schedules: {} surplus, {} spare reused after a lost race, {} lost races",
        t.schedules,
        t.surplus,
        t.reused_after_loss,
        t.lost_race
    );
    // G1 for the test itself: the branches it exists for ran.
    assert!(t.surplus > 0, "the l2_surplus branch never ran");
    assert!(
        t.reused_after_loss > 0,
        "a lost race never reused its spare"
    );
    assert_eq!(t.failed, 0);
}

/// The same exploration with an allocation failure or an unlinkable page
/// injected into one mapper: it ends `Failed` holding nothing, every page is
/// still installed or freed, and the other mapper's walk is unaffected.
#[test]
fn two_mappers_with_faults() {
    let cfg = cfg();
    let mut t = Tally::default();
    let faults = [
        Fault::AllocFails(0),
        Fault::AllocFails(1),
        Fault::PfnTooBig(0),
        Fault::PfnTooBig(1),
    ];
    for mask in [0b0000u32, 0b0101] {
        for &(a0, a1) in &spans() {
            for &(b0, b1) in &spans() {
                for &f in &faults {
                    let ms = [
                        Mapper::new(0, a0, a1, f),
                        Mapper::new(1, b0, b1, Fault::None),
                    ];
                    explore(&world(mask), &ms, &cfg, &mut t);
                }
            }
        }
    }
    assert!(t.failed > 0, "no injected fault ever fired");
}

/// bcm2712-iommu.c:287-315, transliterated. One mapper: upstream holds
/// `hw_lock` across the allocation, so there is no race to model.
fn upstream_fill(
    tables: &mut [Option<u32>],
    top: &mut [u32],
    first: usize,
    last: usize,
    mut get_page: impl FnMut() -> u32,
) -> Result<(), ()> {
    let mut lxp = first;
    while lxp <= last {
        if tables[lxp].is_none() {
            let mut u = get_page();
            if u == ALLOC_FAILED {
                break;
            }
            tables[lxp] = Some(u);
            u |= pte::VALID;
            for slot in &mut top[lxp * TOP_PER_L2..(lxp + 1) * TOP_PER_L2] {
                *slot = u;
                u += 1;
            }
        }
        lxp += 1;
    }
    if lxp <= last { Err(()) } else { Ok(()) }
}

/// Without a racing mapper the automaton is the upstream loop: same pages at
/// the same indices, same top table, same failure point and result — for
/// every span, pre-populated subset and allocation-failure position.
#[test]
fn single_mapper_equals_upstream_loop() {
    let cfg = cfg();
    for mask in 0..(1u32 << NUM_L2) {
        for &(first, last) in &spans() {
            for fail_at in [None, Some(0u32), Some(1), Some(2)] {
                let mut up = world(mask);
                let mut n = 0u32;
                let up_res = upstream_fill(&mut up.tables, &mut up.top, first, last, || {
                    let pfn = if fail_at == Some(n) {
                        ALLOC_FAILED
                    } else {
                        PFN_BASE[0] + n * PFN_STRIDE
                    };
                    n += 1;
                    pfn
                });

                let mut w = world(mask);
                let fault = fail_at.map_or(Fault::None, Fault::AllocFails);
                let mut m = Mapper::new(0, first, last, fault);
                while m.end.is_none() {
                    m.critical_section(&mut w, &cfg);
                }
                assert_eq!(m.end == Some(End::Walked), up_res.is_ok());
                assert_eq!(w.tables, up.tables, "mask {mask:#b} span {first}..={last}");
                assert_eq!(w.top, up.top);
                assert!(m.surplus.is_none() && m.lost_race == 0);
            }
        }
    }
}
