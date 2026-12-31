// SPDX-License-Identifier: GPL-2.0

//! The performance monitors: upstream 7.4 `v3d_perfmon.c` with its state
//! (`struct v3d_perfmon`, `v3d->perfmon_state`, `v3d->global_perfmon`, 7.4
//! `v3d_drv.h:86-111`, `:182-208`, `:239`):
//!
//! - a perfmon is a refcounted object ([`Perfmon`] in a `kernel::sync::Arc`):
//!   the fd's table holds one reference, every job of a submit with a perfmon
//!   one more (7.4 `v3d_submit.c:340-344`), the global one more, and the
//!   final put frees it and drops the bind's `nperfmons` (`v3d_perfmon.c:218-224`);
//! - one device-wide IRQ-safe spinlock guards the active perfmon, the global
//!   and every perfmon's values: the kernel's Rust `SpinLockIrq`
//!   (`rust/kernel/sync/lock/spinlock.rs:270`, `new_spinlock_irq!`
//!   `spinlock.rs:151-161`), upstream's
//!   `guard(spinlock_irqsave)(&perfmon_state.lock)`. Nothing under it sleeps or
//!   copies user memory; it nests inside the slot spinlock and `submit_lock`
//!   (sched_shim.h);
//! - a job's perfmon starts at its run (7.4 `v3d_sched.c:213`, `:271`, `:376`)
//!   and stops with a capture in its hard IRQ (7.4 `v3d_irq.c:96`), so the
//!   counters count only that job's window; SET_GLOBAL arms the global at once
//!   (`v3d_perfmon.c:573-589`), CLEAR_GLOBAL stops it with a capture
//!   (`v3d_perfmon.c:550-570`), GET_VALUES captures without stopping
//!   (`v3d_perfmon.c:473-504`), and the runtime suspend / resume and the GPU
//!   reset stop and re-arm the counter file (`v3d_power.c:53`, `:97`,
//!   `v3d_gem.c:153`).
//!
//! The registers are the mirror's (`crates/pigra-drm/src/perfmon.rs`), always
//! through a [`PctrBank`] (runtime-checked offsets, `mmio_adapter.rs`); the
//! fd's table is the device registry `crate::driver::V3D_PERFMONS`, whose
//! mutex is upstream's `xa_lock` (ids: deviation DEV-94).

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::sync::atomic::{AtomicU32, Ordering};

use kernel::prelude::*;
use kernel::sizes::SZ_16K;
use kernel::sync::{Arc, ArcBorrow, Mutex, SpinLockIrq};

use crate::bank::CoreDevres;
use crate::mmio_adapter::PctrBank;
use crate::pigra_asm::MmioBank;

/// `DRM_V3D_MAX_PERF_COUNTERS` (v3d_drm.h): the width of `struct
/// v3d_perfmon`'s `counters[]` and of a perfmon's values.
pub(crate) const PERFMON_MAX_COUNTERS: usize = crate::uapi::DRM_V3D_MAX_PERF_COUNTERS;
const _: () = assert!(PERFMON_MAX_COUNTERS == crate::mirror::perfmon::MAX_ACTIVE_COUNTERS);

/// The PCTR registers' bank over the CORE region (`CoreDevres`).
pub(crate) type CorePctr<'a> = PctrBank<'a, SZ_16K>;

// C shim (kernel/v3d/sched_shim.c; contract in sched_shim.h).
unsafe extern "C" {
    /// `atomic_inc(&perfmon_state.nperfmons)` of the fd's bind (7.4
    /// v3d_perfmon.c:443); returns the bind, the object's `perfmon->v3d`.
    fn pigra_v3d_file_sched_perfmon_get(f: *mut c_void) -> *mut c_void;
    /// `atomic_dec` of the final put (7.4 v3d_perfmon.c:221). Any context.
    fn pigra_v3d_file_sched_perfmon_put(bind: *mut c_void);
    /// The C job's perfmon reference, borrowed (NULL without one).
    pub(crate) fn pigra_v3d_job_perfmon(job: *mut c_void) -> *mut c_void;
}

/// `struct v3d_perfmon` (7.4 `v3d_drv.h:86-111`) behind an `Arc` (its
/// `refcnt`).
pub(crate) struct Perfmon {
    /// `perfmon->v3d`: the bind whose `nperfmons` this object counts in
    /// (opaque `struct pigra_v3d_sched *`, drmm memory of a device every holder
    /// of this object holds: an fd, a job, the bind's [`PerfmonState`]).
    bind: *mut c_void,
    /// `perfmon->ncounters`, `1..=PERFMON_MAX_COUNTERS` (checked by CREATE).
    ncounters: usize,
    /// `perfmon->counters[]`: the event selectors; `ncounters` are live.
    counters: [u8; PERFMON_MAX_COUNTERS],
    /// `perfmon->values[]`. Read and written only through [`Perfmon::values`],
    /// i.e. with the bind's perfmon state lock held.
    values: UnsafeCell<[u64; PERFMON_MAX_COUNTERS]>,
}

// SAFETY: `bind` is only handed to the shim's atomic decrement, safe from any
// thread; `values` is reached only under the state lock (`values`); the rest
// is immutable after construction.
unsafe impl Send for Perfmon {}
// SAFETY: as above.
unsafe impl Sync for Perfmon {}

impl Perfmon {
    /// The live selectors (`perfmon->counters[0..ncounters]`).
    fn counters(&self) -> &[u8] {
        &self.counters[..self.ncounters]
    }

    /// `perfmon->values`, with the bind's perfmon state locked: `st` is the
    /// guard's data, so a `&mut` to it proves the lock is held, and the
    /// returned borrow cannot outlive the guard.
    fn values<'a>(&'a self, _st: &'a mut PerfmonState) -> &'a mut [u64; PERFMON_MAX_COUNTERS] {
        // SAFETY: every access to `values` goes through this method, whose
        // caller holds the state lock of the bind the perfmon belongs to (the
        // `&mut PerfmonState` above), so no two references to it are live at
        // once. A perfmon is reached only through its own bind (that bind's
        // registry (`find`), one of its jobs, or its own state), because the
        // registry, the state and the jobs are all per bind, and a closing fd
        // of an earlier bind takes no state lock (`close_file`).
        unsafe { &mut *self.values.get() }
    }
}

impl Drop for Perfmon {
    fn drop(&mut self) {
        // `v3d_perfmon_put`'s final put (7.4 v3d_perfmon.c:218-224): the
        // object counts no longer (`kfree` is the `Arc`'s).
        // SAFETY: `bind` came from `pigra_v3d_file_sched_perfmon_get`, alive
        // (struct doc); one decrement per object.
        unsafe { pigra_v3d_file_sched_perfmon_put(self.bind) };
    }
}

/// `v3d->perfmon_state`'s `active` and `v3d->global_perfmon` (7.4
/// `v3d_drv.h:182-208`, `:239`); `nperfmons` and the serialization fences are
/// the shim's (`struct pigra_v3d_sched`).
pub(crate) struct PerfmonState {
    /// `perfmon_state.active`: the perfmon programmed in the counter file. A
    /// reference, where upstream keeps a bare pointer: the object then
    /// outlives a job freed while its perfmon was active (the unbind's
    /// `cancel_job`), which the bare pointer would leave dangling for the next
    /// suspend. No observable difference: every normal path clears it first.
    active: Option<Arc<Perfmon>>,
    /// `v3d->global_perfmon`, with its reference (`:579`).
    global: Option<Arc<Perfmon>>,
}

impl PerfmonState {
    /// An empty state (probe; `crate::driver` publishes it).
    pub(crate) const fn new() -> Self {
        Self { active: None, global: None }
    }

    /// `perfmon == v3d->perfmon_state.active`.
    fn is_active(&self, pm: &Perfmon) -> bool {
        self.active.as_deref().is_some_and(|a| core::ptr::eq(a, pm))
    }
}

// ── event counters (the `submit_cl[#N] MODE=` / `OK=` lines of `counters`) ──

/// `PM_ARM`: counter-file arms (`v3d_perfmon_hw_start`: a job's start,
/// SET_GLOBAL, a resume or a reset's resume).
pub(crate) static V3D_PERFMON_ARMED: AtomicU32 = AtomicU32::new(0);
/// `PM_CAP`: captures that read the counter file (`v3d_perfmon_hw_capture`).
pub(crate) static V3D_PERFMON_CAPTURED: AtomicU32 = AtomicU32::new(0);
/// `PM_IRQ_STOP`: IRQ-time stops that found their job's perfmon active (7.4
/// `v3d_irq.c:96`).
pub(crate) static V3D_PERFMON_IRQ_STOPS: AtomicU32 = AtomicU32::new(0);
/// `PM_START_BUSY`: upstream's `WARN_ON_ONCE(perfmon_state.active)` in
/// `v3d_perfmon_start` (`:283-284`): a perfmon job started while another was
/// armed, i.e. the cross-queue serialization did not drain. Must read 0.
pub(crate) static V3D_PERFMON_START_BUSY: AtomicU32 = AtomicU32::new(0);
/// Captures the mirror refused (`ncounters` out of range): the counter file
/// was disarmed but not read. Unreachable through CREATE's bounds; counted.
pub(crate) static V3D_PERFMON_STOP_REJECTED: AtomicU32 = AtomicU32::new(0);
/// Fd closes / DESTROYs that stopped the active perfmon (`v3d_perfmon_delete`,
/// `stop_locked(.., false)`, 7.4 `v3d_perfmon.c:385`): `DISARMED` with the
/// block powered (`PCTR_0_EN` written 0), `MARKER_ONLY` with it suspended
/// (`active` dropped only, `:321-323`).
pub(crate) static V3D_PERFMON_CLOSE_DISARMED: AtomicU32 = AtomicU32::new(0);
pub(crate) static V3D_PERFMON_CLOSE_MARKER_ONLY: AtomicU32 = AtomicU32::new(0);
/// `PM_SG_DEFER`: SET_GLOBALs accepted without arming the counter file at
/// once: the device was not active, so the global counts only from the next
/// resume (`:582-588`, `v3d_power.c:97`). The global read right after a
/// deferred SET_GLOBAL with no job to wake the device is 0 on upstream too:
/// this count tells that case from a lost arm.
pub(crate) static V3D_PERFMON_SG_DEFERRED: AtomicU32 = AtomicU32::new(0);
/// `PM_SG_BUSY`: SET_GLOBALs refused with EBUSY because a job's perfmon was
/// counting and no global was set (`:574-577`). Transient: it lasts until
/// that job's stop (`v3d_irq.c:96`, `v3d_sched.c:709`). A leaked `active`
/// shows as `PM_START_BUSY` at the next perfmon job's start, so
/// `PM_SG_BUSY > 0` with `PM_START_BUSY = 0` is a client racing its own job,
/// not a leak.
pub(crate) static V3D_PERFMON_SG_BUSY: AtomicU32 = AtomicU32::new(0);

/// What [`stop_locked`] did.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PerfmonStop {
    /// Not the active perfmon: nothing (`:316-317`).
    Skipped,
    /// The block was suspended: `active` dropped only (`:321-323`).
    MarkerOnly,
    /// Stopped in the counter file (`:325`).
    Disarmed,
}

// ── the bind's state and registry ──

/// The bind's state lock, or `None` outside a bind.
fn state<'a>() -> Option<&'a SpinLockIrq<PerfmonState>> {
    let raw = crate::driver::V3D_PERFMON_STATE.load(Ordering::Acquire);
    // SAFETY: published by probe before the device can take an ioctl, a job
    // or a runtime-PM callback that loads it; reclaimed by
    // `crate::drm::teardown_device` only after `pigra_v3d_live_kill` (ioctls,
    // fd closes), `pigra_v3d_sched_unbind` (runs, timeouts; `cancel_job`
    // frees every pending job, whose perfmon reference goes with it), the
    // final runtime suspend (no PM callback runs after it) and the IRQ mask
    // (the suspend's callback or `gate_clock_left_enabled`: the IRQ's stop),
    // i.e. when no caller of this function is left.
    (!raw.is_null()).then(|| unsafe { &*raw })
}

/// The bind's perfmon registry (the fds' xarrays, owner-tagged).
fn registry<'a>() -> Option<&'a Mutex<KVec<crate::driver::PerfmonEntry>>> {
    let raw = crate::driver::V3D_PERFMONS.load(Ordering::Acquire);
    // SAFETY: as `state` (published and reclaimed together).
    (!raw.is_null()).then(|| unsafe { &*raw })
}

/// `pm_runtime_get_if_active(v3d->drm.dev)` (`:286`, `:303`, `:322`, `:585`) and its
/// `v3d_pm_runtime_put` (`v3d_drv.h:666-669`) as a guard: `None` when the
/// device is not active (no reference taken), as upstream's `!ret`; -EINVAL
/// (runtime PM disabled) is let through as upstream lets it through
/// (`pm_runtime_shim.c`).
fn pm_if_active() -> Option<crate::drm::PmRuntimeGuard> {
    let dev_ptr = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    if dev_ptr.is_null() {
        return None;
    }
    // SAFETY: `V3D_DEVICE_PTR` is the bound platform device, valid while any
    // caller here runs (`state`'s argument); the shim is irq-safe.
    if unsafe { crate::driver::pigra_v3d_pm_runtime_get_if_active(dev_ptr) } == 0 {
        return None;
    }
    Some(crate::drm::PmRuntimeGuard { dev_ptr })
}

/// The PCTR bank of the bound device for a caller outside the IRQ and the
/// reset (ioctls, an fd close, a CPU job's run, the global read): `None` with
/// no device or bank published.
fn with_core_pctr<R>(f: impl FnOnce(Option<&CorePctr<'_>>) -> R) -> R {
    let dev_ptr = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    let raw_c = crate::driver::V3D_CORE_DEVRES.load(Ordering::Acquire);
    if dev_ptr.is_null() || raw_c.is_null() {
        return f(None);
    }
    // SAFETY: as `state`: the device and the bank outlive every caller.
    let device: &kernel::device::Device = unsafe { kernel::device::Device::from_raw(dev_ptr) };
    // SAFETY: the device is bound while those callers run (`state`).
    let bound = unsafe { device.as_bound() };
    // SAFETY: as above: the teardown clears and frees the bank's static only
    // when none of those callers is left.
    let core: &Arc<CoreDevres> = unsafe { &*raw_c };
    match core.access(bound) {
        Ok(acc) => f(Some(&PctrBank::new(&*acc))),
        Err(_) => f(None),
    }
}

// ── v3d_perfmon_hw_* (7.4 v3d_perfmon.c:226-271) ──

/// `v3d_perfmon_hw_start` (`:226-252`).
fn hw_start<B: MmioBank>(bank: &B, pm: &Perfmon) {
    // CREATE bounds `ncounters` to 1..=32, the mirror's only refusal.
    if crate::mirror::perfmon::perfmon_start(bank, pm.counters()).is_ok() {
        V3D_PERFMON_ARMED.fetch_add(1, Ordering::Relaxed);
    }
}

/// `v3d_perfmon_hw_capture` (`:254-262`): the counters into the values, then
/// `PCTR_0_CLR` (`:261`).
fn hw_capture<B: MmioBank>(bank: &B, st: &mut PerfmonState, pm: &Perfmon) {
    let n = pm.ncounters;
    match crate::mirror::perfmon::perfmon_capture(bank, n, &mut pm.values(st)[..]) {
        Ok(()) => {
            V3D_PERFMON_CAPTURED.fetch_add(1, Ordering::Relaxed);
        }
        Err(_) => {
            let total = V3D_PERFMON_STOP_REJECTED.fetch_add(1, Ordering::Relaxed) + 1;
            kernel::pr_err_once!(
                "pigra-v3d: perfmon capture REJECTED — ncounters={} (total {})\n",
                n,
                total,
            );
        }
    }
}

/// `v3d_perfmon_hw_stop` (`:264-271`): with `capture` the capture first, then
/// `PCTR_0_EN = 0` (`:270`) whatever the capture did.
fn hw_stop<B: MmioBank>(bank: &B, st: &mut PerfmonState, pm: &Perfmon, capture: bool) {
    if capture {
        hw_capture(bank, st, pm);
    }
    crate::mirror::perfmon::perfmon_disarm(bank);
}

// ── v3d_perfmon_start / _stop / _capture / _suspend / _resume ──

/// `v3d_perfmon_start` (`:273-293`), a job's run: arms its perfmon unless a
/// global one counts (`:277-278`), or another is armed (`WARN_ON_ONCE`,
/// `:283-284`: the serialization must have drained it), or the device is not
/// active.
pub(crate) fn start<B: MmioBank>(bank: &B, pm: Option<ArcBorrow<'_, Perfmon>>) {
    let Some(st) = state() else { return };
    let mut st = st.lock();
    let Some(pm) = pm else { return };
    if st.global.is_some() {
        return;
    }
    if st.active.is_some() {
        let total = V3D_PERFMON_START_BUSY.fetch_add(1, Ordering::Relaxed) + 1;
        kernel::pr_err_once!(
            "pigra-v3d: perfmon start while another is armed: the cross-queue serialization did not drain it (upstream WARN_ON_ONCE, v3d_perfmon.c:283; total {})\n",
            total,
        );
        return;
    }
    let Some(_pm_ref) = pm_if_active() else { return };
    hw_start(bank, &pm);
    st.active = Some(Arc::from(pm));
}

/// [`start`] for the C job `job` (sched_shim.c `pigra_v3d_job_perfmon`).
///
/// # Safety
///
/// `job` is a live C job (its run): its perfmon reference outlives the call.
pub(crate) unsafe fn start_job<B: MmioBank>(bank: &B, job: *mut c_void) {
    // SAFETY: the contract above.
    let raw = unsafe { pigra_v3d_job_perfmon(job) };
    if raw.is_null() {
        return start(bank, None);
    }
    // SAFETY: `raw` came from `Arc::into_raw` (`job_ref`), and the job's
    // reference keeps the count above zero for the call.
    let pm = unsafe { ArcBorrow::<Perfmon>::from_raw(raw.cast::<Perfmon>().cast_const()) };
    start(bank, Some(pm));
}

/// `v3d_perfmon_capture_locked` (`:295-308`).
fn capture_locked<B: MmioBank>(st: &mut PerfmonState, bank: Option<&B>, pm: &Perfmon) {
    if !st.is_active(pm) {
        return;
    }
    let Some(_pm_ref) = pm_if_active() else { return };
    if let Some(bank) = bank {
        hw_capture(bank, st, pm);
    }
}

/// `v3d_perfmon_stop_locked` (`:310-327`).
fn stop_locked<B: MmioBank>(
    st: &mut PerfmonState,
    bank: Option<&B>,
    pm: &Perfmon,
    capture: bool,
) -> PerfmonStop {
    if !st.is_active(pm) {
        return PerfmonStop::Skipped;
    }
    // `active = NULL` (`:319`); `pm` is borrowed from the caller's reference,
    // so this is not the final put.
    st.active = None;
    // `:321-323`: a suspended device has stopped counting.
    let Some(_pm_ref) = pm_if_active() else {
        return PerfmonStop::MarkerOnly;
    };
    match bank {
        Some(bank) => {
            hw_stop(bank, st, pm, capture);
            PerfmonStop::Disarmed
        }
        None => PerfmonStop::MarkerOnly,
    }
}

/// `v3d_perfmon_stop` (`:329-337`) for the C job `job`'s perfmon: its IRQ
/// (with `capture`, 7.4 v3d_irq.c:96) or the timeout handler of the guilty job
/// (without, v3d_sched.c:709).
///
/// # Safety
///
/// As [`start_job`].
pub(crate) unsafe fn stop_job<B: MmioBank>(bank: &B, job: *mut c_void, capture: bool) {
    // SAFETY: the contract above.
    let raw = unsafe { pigra_v3d_job_perfmon(job) };
    // SAFETY: as in `start_job`.
    unsafe { stop_raw(bank, raw, capture) };
}

/// [`stop_job`] on the perfmon reference itself.
///
/// # Safety
///
/// `raw` is NULL or an `Arc::into_raw` of a [`Perfmon`] whose holder keeps it
/// alive for the call.
unsafe fn stop_raw<B: MmioBank>(bank: &B, raw: *mut c_void, capture: bool) -> PerfmonStop {
    if raw.is_null() {
        return PerfmonStop::Skipped;
    }
    let Some(st) = state() else { return PerfmonStop::Skipped };
    // SAFETY: the contract above.
    let pm = unsafe { ArcBorrow::<Perfmon>::from_raw(raw.cast::<Perfmon>().cast_const()) };
    let mut st = st.lock();
    stop_locked(&mut st, Some(bank), &pm, capture)
}

/// `v3d_perfmon_suspend` (`:339-348`), the runtime suspend's first step (7.4
/// v3d_power.c:53): the active perfmon's counters captured and the file
/// disarmed; `active` stays, for the resume.
pub(crate) fn suspend<B: MmioBank>(bank: &B) {
    let Some(st) = state() else { return };
    let mut st = st.lock();
    let Some(active) = st.active.clone() else { return };
    hw_stop(bank, &mut st, &active, true);
}

/// `v3d_perfmon_resume` (`:350-359`): the runtime resume's last step (7.4
/// v3d_power.c:97) and the reset's (v3d_gem.c:153): the active perfmon
/// re-armed in a counter file the power-down or the reset zeroed.
pub(crate) fn resume<B: MmioBank>(bank: &B) {
    let Some(st) = state() else { return };
    let st = st.lock();
    if let Some(active) = st.active.as_deref() {
        hw_start(bank, active);
    }
}

/// `v3d_perfmon_find` (`:361-371`): `id` of the fd at `file_addr`, with a
/// reference. The registry's mutex is the xarray's lock.
pub(crate) fn find(file_addr: usize, id: u32) -> Option<Arc<Perfmon>> {
    if id == 0 {
        return None;
    }
    registry()?
        .lock()
        .iter()
        .find(|e| e.id == id && e.owner_file == file_addr)
        .map(|e| e.perfmon.clone())
}

/// `v3d_perfmon_delete` (`:378-397`) of a perfmon already out of the fd's
/// table: stopped without a capture if active, the global's reference dropped
/// if it is the global, then the table's reference (`:396`), `pm`, dropped
/// here, after the lock.
fn delete(pm: Arc<Perfmon>) {
    let Some(st) = state() else { return };
    let stopped = with_core_pctr(|bank| {
        let mut st = st.lock();
        let r = stop_locked(&mut st, bank, &pm, false);
        if st.global.as_deref().is_some_and(|g| core::ptr::eq(g, &*pm)) {
            st.global = None;
        }
        r
    });
    match stopped {
        PerfmonStop::Disarmed => {
            V3D_PERFMON_CLOSE_DISARMED.fetch_add(1, Ordering::Relaxed);
        }
        PerfmonStop::MarkerOnly => {
            V3D_PERFMON_CLOSE_MARKER_ONLY.fetch_add(1, Ordering::Relaxed);
        }
        PerfmonStop::Skipped => {}
    }
    drop(pm);
}

/// Takes `id` out of the registry (`xa_erase`): of the fd at `owner`, or with
/// `None` whoever owns it: ids are one sequence per bind (deviation DEV-94),
/// so the id alone names the entry an fd's own list holds.
fn erase(owner: Option<usize>, id: u32) -> Option<Arc<Perfmon>> {
    let mut list = registry()?.lock();
    let i = list
        .iter()
        .position(|e| e.id == id && owner.is_none_or(|o| e.owner_file == o))?;
    let last = list.len() - 1;
    if i != last {
        list.swap(i, last);
    }
    list.pop().map(|e| e.perfmon)
}

/// `v3d_perfmon_close_file` (`:399-408`): every perfmon of the closing fd
/// (`ids`, its own list) deleted. The caller holds the live gate for the fd's
/// device (an fd of an earlier bind never gets here: its perfmons went with
/// that bind's registry).
pub(crate) fn close_file(ids: &[u32]) {
    for &id in ids {
        if let Some(pm) = erase(None, id) {
            delete(pm);
        }
    }
}

/// `v3d_perfmon_create_ioctl` (`:410-455`), after its argument checks: a new
/// perfmon of `counters`, counted on the fd's bind (`f`, its scheduler set:
/// `:443`), entered in the fd's table under `id` (`xa_alloc`, `:445-450`).
/// `owned` is the fd's own id list, reserved before the insert so that nothing
/// fails once the registry holds the entry.
pub(crate) fn create(
    f: *mut c_void,
    file_addr: usize,
    id: u32,
    counters: &[u8],
    owned: &mut KVec<u32>,
) -> Result {
    if counters.is_empty() || counters.len() > PERFMON_MAX_COUNTERS {
        return Err(EINVAL);
    }
    let reg = registry().ok_or(ENODEV)?;
    let mut sel = [0u8; PERFMON_MAX_COUNTERS];
    sel[..counters.len()].copy_from_slice(counters);
    // `refcount_set(.., 1)` + `atomic_inc(&nperfmons)` (`:442-443`): counted
    // first; a failed allocation drops the value, and its drop the count.
    // SAFETY: `f` is the ioctl's fd scheduler set, live for the call.
    let bind = unsafe { pigra_v3d_file_sched_perfmon_get(f) };
    if bind.is_null() {
        return Err(ENODEV);
    }
    let pm = Arc::new(
        Perfmon {
            bind,
            ncounters: counters.len(),
            counters: sel,
            values: UnsafeCell::new([0; PERFMON_MAX_COUNTERS]),
        },
        GFP_KERNEL,
    )?;
    owned.reserve(1, GFP_KERNEL)?;
    // A failed `xa_alloc` puts the perfmon (`:447-449`): `pm` dropped.
    reg.lock().push(
        crate::driver::PerfmonEntry {
            id,
            owner_file: file_addr,
            perfmon: pm,
        },
        GFP_KERNEL,
    )?;
    // Cannot fail: one slot is reserved.
    owned.push(id, GFP_KERNEL)?;
    Ok(())
}

/// `v3d_perfmon_destroy_ioctl` (`:457-471`): `xa_erase` (`:464`; EINVAL if
/// the fd has no such perfmon), then `v3d_perfmon_delete`.
pub(crate) fn destroy(file_addr: usize, id: u32) -> Result {
    let pm = erase(Some(file_addr), id).ok_or(EINVAL)?;
    delete(pm);
    Ok(())
}

/// `v3d_perfmon_get_values_ioctl` (`:473-504`) up to the copy: `find` (EINVAL,
/// `:487-489`), then under the lock a capture of the active perfmon (read and
/// cleared, the counter file left running) and a copy of the values
/// (`:493-496`). Returns the count and the copy; the caller copies it out and
/// the reference is put here.
pub(crate) fn get_values(file_addr: usize, id: u32) -> Result<(usize, [u64; PERFMON_MAX_COUNTERS])> {
    let pm = find(file_addr, id).ok_or(EINVAL)?;
    let st = state().ok_or(ENODEV)?;
    let n = pm.ncounters;
    let snap = with_core_pctr(|bank| {
        let mut st = st.lock();
        capture_locked(&mut st, bank, &pm);
        *pm.values(&mut st)
    });
    Ok((n, snap))
}

/// `v3d_perfmon_set_global_ioctl` (`:534-592`) after the flags check. CLEAR
/// (`:550-570`): the global stopped with a capture and its reference put
/// (EINVAL if none); SET (`:573-589`): EBUSY while a perfmon is active or a
/// global is set, else the global, armed at once when the device is active
/// (else at the next resume, `:582-588`).
pub(crate) fn set_global(file_addr: usize, id: u32, clear: bool) -> Result {
    let pm = find(file_addr, id).ok_or(EINVAL)?;
    let st = state().ok_or(ENODEV)?;
    if clear {
        // `:553-557`: the found reference is not kept.
        drop(pm);
        let old = with_core_pctr(|bank| {
            let mut st = st.lock();
            let old = st.global.take().ok_or(EINVAL)?;
            stop_locked(&mut st, bank, &old, true);
            Ok::<_, Error>(old)
        })?;
        // `v3d_perfmon_put(old)` (`:568`), after the lock.
        drop(old);
        return Ok(());
    }
    with_core_pctr(|bank| {
        let mut st = st.lock();
        if st.active.is_some() || st.global.is_some() {
            if st.global.is_none() {
                V3D_PERFMON_SG_BUSY.fetch_add(1, Ordering::Relaxed);
            }
            // `:574-577`; the found reference is put after the lock.
            return Err(EBUSY);
        }
        st.global = Some(pm.clone());
        st.active = Some(pm.clone());
        let pm_ref = pm_if_active();
        match (&pm_ref, bank) {
            (Some(_), Some(bank)) => hw_start(bank, &pm),
            // `:582-588`: armed by the next resume (`resume`).
            _ => {
                V3D_PERFMON_SG_DEFERRED.fetch_add(1, Ordering::Relaxed);
            }
        }
        Ok(())
    })
}

/// `v3d_attach_perfmon_to_jobs`' lookup (7.4 v3d_submit.c:322-339): no id, no
/// perfmon; EAGAIN while a global is set (`:330-333`), ENOENT for an id the fd
/// does not own (`:335-337`).
pub(crate) fn attach_lookup(file_addr: usize, id: u32) -> Result<Option<Arc<Perfmon>>> {
    if id == 0 {
        return Ok(None);
    }
    if state().is_some_and(|st| st.lock().global.is_some()) {
        return Err(EAGAIN);
    }
    find(file_addr, id).map(Some).ok_or(ENOENT)
}

/// One job's reference (`:343-345`), as a raw pointer the C job takes
/// (`pigra_v3d_job_attach_perfmon`); [`reclaim_job_ref`] if it refuses.
pub(crate) fn job_ref(pm: &Arc<Perfmon>) -> *mut c_void {
    Arc::into_raw(pm.clone()).cast_mut().cast()
}

/// Gives back a reference [`job_ref`] made that the C job did not take.
///
/// # Safety
///
/// `raw` came from [`job_ref`] and nothing else owns it.
pub(crate) unsafe fn reclaim_job_ref(raw: *mut c_void) {
    // SAFETY: the contract above.
    drop(unsafe { Arc::<Perfmon>::from_raw(raw.cast::<Perfmon>().cast_const()) });
}

/// RESET_PERFORMANCE_QUERY's body for one perfmon id (7.4 v3d_sched.c:556-567):
/// `find` (upstream's line when not found), stopped without a capture, its
/// values zeroed. Under the lock here, where upstream's `memset` follows its
/// stop unlocked (a race the lock closes; nothing observable changes).
pub(crate) fn reset_query(dev: &kernel::device::Device, file_addr: usize, id: u32) {
    let Some(pm) = find(file_addr, id) else {
        crate::driver::drm_dbg(dev, format_args!("Failed to find perfmon."));
        return;
    };
    let Some(st) = state() else { return };
    with_core_pctr(|bank| {
        let mut st = st.lock();
        stop_locked(&mut st, bank, &pm, false);
        let n = pm.ncounters;
        pm.values(&mut st)[..n].fill(0);
    });
}

/// COPY_PERFORMANCE_QUERY's read of one perfmon (7.4 v3d_sched.c:591-603):
/// `find` (upstream's line when not found), stopped with a capture, its values
/// copied under the lock (upstream reads them after the unlock). `None` when
/// not found.
pub(crate) fn copy_query(
    dev: &kernel::device::Device,
    file_addr: usize,
    id: u32,
) -> Option<(usize, [u64; PERFMON_MAX_COUNTERS])> {
    let Some(pm) = find(file_addr, id) else {
        crate::driver::drm_dbg(dev, format_args!("Failed to find perfmon."));
        return None;
    };
    let st = state()?;
    let n = pm.ncounters;
    let snap = with_core_pctr(|bank| {
        let mut st = st.lock();
        stop_locked(&mut st, bank, &pm, true);
        *pm.values(&mut st)
    });
    Some((n, snap))
}

/// Upstream's `v3d->global_perfmon` test under `perfmon_state.lock` in
/// `v3d_serialize_for_perfmon` (7.4 v3d_submit.c:376-379), for the C shim's
/// submit, which calls it under the bind's submit lock (this spinlock nests
/// inside submit_lock, sched_shim.h).
///
/// # Safety
///
/// No precondition: no arguments; takes the bind's state spinlock (irqs off),
/// no user memory, no sleep.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_v3d_rs_global_perfmon() -> bool {
    state().is_some_and(|st| st.lock().global.is_some())
}

/// `v3d_perfmon_stop(v3d, job->perfmon, true)` of a job's hard IRQ (7.4
/// `v3d_irq.c:96`), from `pigra_v3d_sched_irq_done` under the slot spinlock.
///
/// # Safety
///
/// `pctr` points to the IRQ handler's live [`CorePctr`] (`driver.rs`
/// `CoreIrqHandler::handle`); `perfmon` is the slot job's reference, which the
/// job keeps until its release passes the slot lock this caller holds.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_perfmon_irq_stop(pctr: *mut c_void, perfmon: *mut c_void) {
    if pctr.is_null() {
        return;
    }
    // SAFETY: the contract above.
    let bank = unsafe { &*pctr.cast::<CorePctr<'_>>() };
    // SAFETY: as above.
    if unsafe { stop_raw(bank, perfmon, true) } != PerfmonStop::Skipped {
        V3D_PERFMON_IRQ_STOPS.fetch_add(1, Ordering::Relaxed);
    }
}

/// `v3d_perfmon_put` (7.4 `v3d_perfmon.c:218-224`) of a job's reference, from
/// its release (`pigra_v3d_job_release`); the final put frees the object.
///
/// # Safety
///
/// `perfmon` is a reference [`job_ref`] made and the C job took, put exactly
/// once. Any context (`Perfmon::drop` is one atomic op and the `Arc`'s free).
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_perfmon_put(perfmon: *mut c_void) {
    if perfmon.is_null() {
        return;
    }
    // SAFETY: the contract above.
    unsafe { reclaim_job_ref(perfmon) };
}
