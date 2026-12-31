// SPDX-License-Identifier: GPL-2.0

//! `PigraV3dDriver`: `platform::Driver` impl for the BCM2712 V3D core. Probe
//! maps all three MMIO regions (hub / core0 / sms), reads identification via
//! `bank::probe_v3d_info`, registers two IRQ handlers (hub + core), and
//! registers a DRM render node exposing the 14 V3D ioctls (`drm.rs`).

use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, Ordering};

use kernel::bindings;
use kernel::c_str;
use kernel::clk::OptionalClk;
use kernel::device::{Bound, Core, Device};
use kernel::dma::Coherent;
use kernel::drm;
use kernel::irq::{self, Flags, IrqReturn};
use kernel::of;
use kernel::platform;
use kernel::prelude::*;
use kernel::sizes::SZ_16K;
use kernel::sync::{Arc, Mutex, SpinLockIrq, new_mutex, new_spinlock_irq};

use crate::bank::{
    CoreDevres, HubDevres, SmsDevres, handle_core_irq, handle_hub_irq, probe_v3d_info,
    read_hub_mmu_violation,
};
use crate::drm::{PigraV3dBind, PigraV3dData, PigraV3dDriver};
use crate::mirror::irq::{CoreIrqEvents, HubIrqEvents};

/// Module-static pointer to the V3D core MMIO Devres, published by
/// `PigraV3dDriver::probe` before the DRM device is registered and cleared by
/// `crate::drm::teardown_device`. Used by the ioctl handlers and the job
/// callbacks in `drm.rs` to reach the core bank: the kernel's Rust API gives
/// no driver data in ioctl context (`drvdata_borrow` is `CoreInternal`-only),
/// and an `Arc<Devres>` in the `drm::Device` data would deadlock the unbind
/// (see `PigraV3dData`).
///
/// Safety invariants:
/// - An open fd holds the module (`fops.owner`), so no ioctl runs in unloaded
///   code. It does not hold the bind: an ioctl past an unbind is refused by the
///   live gate, and the teardown clears this pointer only after the gate is
///   closed, every job has ended and the final runtime suspend has run.
/// - Single instance: only one `brcm,2712-v3d` node exists on Pi 5. The
///   static represents at most one device at a time.
pub(crate) static V3D_CORE_DEVRES: AtomicPtr<Arc<CoreDevres>> =
    AtomicPtr::new(core::ptr::null_mut());

/// Mirror of `V3D_CORE_DEVRES` for the V3D hub MMIO bank: the interrupt masks,
/// the MMU, the TFU and the hub identity registers.
///
/// Lifecycle and safety invariants identical to `V3D_CORE_DEVRES`.
pub(crate) static V3D_HUB_DEVRES: AtomicPtr<Arc<HubDevres>> =
    AtomicPtr::new(core::ptr::null_mut());

/// Mirror of `V3D_CORE_DEVRES` for the V3D SMS MMIO bank. Read by the runtime
/// PM callbacks (`runtime_ops`: `v3d_resume_sms` / `v3d_suspend_sms`) and by
/// every GPU reset (`runtime_ops::reset_sms`; upstream's `v3d_reset` calls
/// `v3d_reset_sms`, `v3d_gem.c:146`). SMS is the V3D 7.1 system-management
/// block: `sms::reset` writes `STATE = RESET_REQUEST` to `SMS_REE_CS`.
///
/// Safety invariants as `V3D_CORE_DEVRES`; published earlier, before the
/// first runtime resume, whose callback needs it.
pub(crate) static V3D_SMS_DEVRES: AtomicPtr<Arc<SmsDevres>> =
    AtomicPtr::new(core::ptr::null_mut());

/// Raw `*mut bindings::device` published by probe. Lets the ioctls, the job
/// callbacks and the GPU reset call the C shims without threading
/// `&Device<Bound>` through every path. The pointer is valid for the lifetime
/// of the bound device; cleared by `crate::drm::teardown_device`.
///
/// Safe to read with `Acquire`: a null read means "no device bound" (treat
/// as ENODEV).
pub(crate) static V3D_DEVICE_PTR: AtomicPtr<bindings::device> =
    AtomicPtr::new(core::ptr::null_mut());

/// This bind's V3D clock (`fw-clk-v3d`, `clocks = <&firmware_clocks 5>`,
/// `bcm2712-ds.dtsi:302`), upstream's `v3d->clk`. Runtime PM is its only
/// enable owner, as upstream: `prepare_enable` in
/// `pigra_v3d_runtime_resume_impl` (`v3d_power.c:83`, given back on a failed
/// resume, `:89`), `disable_unprepare` in `pigra_v3d_runtime_suspend_impl`
/// (`:72`). Probe neither enables nor disables it. Teardown gives the enable
/// back only when its final suspend left the device active
/// (`crate::runtime_ops::gate_clock_left_enabled`, deviation DEV-115), so that
/// the page table is never freed under a clocked V3D (a bus error) and the
/// next bind starts at enable count 0. Published by probe before
/// `devm_pm_runtime_enable` (the first resume needs it before its first MMIO
/// access), reclaimed by `crate::drm::teardown_device` after the final
/// synchronous suspend; runtime PM callbacks run only inside that window.
/// Nothing else gates it: every GPU reset (`crate::drm::sched_recovery_reset`)
/// pulses the reset line (`reset_shim.c`), which cycles the V3D domain's own
/// ASB clock inside bcm2835-power, never this one.
///
/// It is the bind's only consumer of `fw-clk-v3d`, as upstream's
/// `devm_clk_get_optional(dev, NULL)` (`v3d_drv.c:367`): `OptionalClk`, so an
/// absent clock is a NULL clock whose enable and gate are no-ops.
pub(crate) static V3D_CLK: AtomicPtr<OptionalClk> = AtomicPtr::new(core::ptr::null_mut());

/// "No IRQ registered": upstream's `if (v3d->irq[i])` test in
/// `v3d_irq_disable` (7.2 `v3d_irq.c:335`) treats 0 the same way.
pub(crate) const V3D_IRQ_NONE: u32 = 0;

/// Linux IRQ numbers of the hub (DT index 0) and core0 (DT index 1) lines,
/// stored at probe after each `irq::Registration::new` succeeds. Upstream
/// keeps them in `v3d->irq[]` (7.2 `v3d_irq.c:262,270`) for `synchronize_irq`
/// in `v3d_irq_disable`; the `irq::Registration` handles live in
/// `PigraV3dBind`, out of reach of the reset and suspend paths, so the raw
/// numbers are stashed here instead. Cleared (`V3D_IRQ_NONE`) by
/// `crate::drm::teardown_device` on unbind and on a failed probe, so a later
/// probe in the same module load never starts from a previous probe's
/// numbers; upstream's `v3d->irq[]` dies with its `v3d_dev`.
/// `synchronize_irq` on a number whose handler was freed would only be a
/// no-op wait (7.2 `kernel/irq/manage.c:145-151`).
pub(crate) static V3D_HUB_IRQ: AtomicU32 = AtomicU32::new(V3D_IRQ_NONE);
/// See [`V3D_HUB_IRQ`].
pub(crate) static V3D_CORE_IRQ: AtomicU32 = AtomicU32::new(V3D_IRQ_NONE);

/// Mirror of the middle of `v3d_irq_disable` (7.2 `v3d_irq.c:333-337`):
/// "Finish any interrupt handler still in flight." Call between
/// `irq::mask_all` and `irq::clear_pending`, so a handler that already
/// entered `handle_core` cannot ack-and-latch after our `INT_CLR`.
/// Both handlers are hard-IRQ (no mutex, no sleep), so calling this from a
/// reset item on the bind's ordered reset_wq (sched_shim.h) or from the
/// runtime suspend cannot deadlock.
pub(crate) fn synchronize_v3d_irqs() {
    for line in [&V3D_HUB_IRQ, &V3D_CORE_IRQ] {
        let irq = line.load(Ordering::Acquire);
        if irq != V3D_IRQ_NONE {
            // SAFETY: `synchronize_irq` accepts any IRQ number; for an
            // unmapped one `irq_to_desc` is NULL and it returns
            // (7.2 `kernel/irq/manage.c:145-151`). Same binding the kernel's
            // `Registration::synchronize` uses (7.4 `rust/kernel/irq/request.rs:219`).
            unsafe { bindings::synchronize_irq(irq) };
        }
    }
}

// FFI shim from `kernel/v3d/reset_shim.c`. The reset handle is devm-taken once
// per bind by `pigra_v3d_reset_get` (probe, upstream `v3d_drv.c:354`) and
// unpublished by `pigra_v3d_reset_forget` (`teardown_device`, before devres
// puts it); a reset acts only for the device of the live bind and returns 0 on
// success, -ENODEV if `dev` is not that device, or a negative errno from the
// framework.
//
// Safety: `dev` must be a valid non-null `struct device` for the call. Pass
// what `V3D_DEVICE_PTR.load(Ordering::Acquire)` returns when it is not null,
// i.e. between its publication by probe and the teardown, or probe's own
// device. `pigra_v3d_reset_forget` has no device argument; `teardown_device`
// calls it right after the pointer is cleared.
// `*mut bindings::device` triggers improper_ctypes because `struct device`
// contains opaque fields like `lockdep_map`; the kernel allows the lint
// crate-wide for its own bindgen externs (7.2 `rust/bindings/lib.rs:21`).
unsafe extern "C" {
    /// Probe only: devm-takes this bind's reset handle and publishes it to
    /// the calls below. 0, or the negative errno probe must fail with
    /// (already logged via `dev_err_probe`).
    // `improper_ctypes` judges the pointee of an extern pointer argument:
    // `bindings::device` reaches `lockdep_map`, which bindgen emits with no
    // fields under CONFIG_LOCKDEP=n. The argument itself is a plain data
    // pointer, ABI-identical to the C prototype's `struct device *`.
    #[allow(improper_ctypes)]
    pub(crate) fn pigra_v3d_reset_get(dev: *mut bindings::device) -> core::ffi::c_int;
    /// `teardown_device` only: unpublishes the handle before devres puts
    /// it. No-op when nothing was published.
    pub(crate) fn pigra_v3d_reset_forget();
    /// Probe only: upstream's `dev_err_probe(dev, err, "Failed to get V3D
    /// clock\n")` (`v3d_drv.c:368-369`): `%pe` errno, quiet for
    /// -EPROBE_DEFER, deferred-probe reason recorded. Returns `err`.
    // `improper_ctypes`: as at `pigra_v3d_reset_get` above.
    #[allow(improper_ctypes)]
    pub(crate) fn pigra_v3d_clk_err_probe(
        dev: *mut bindings::device,
        err: core::ffi::c_int,
    ) -> core::ffi::c_int;
    /// Probe only: reserves the hub, core0 and sms register ranges for this
    /// bind, as upstream's `map_regs` does before it maps them. 0, or the
    /// negative errno probe must fail with (already logged).
    // `improper_ctypes`: as at `pigra_v3d_reset_get` above.
    #[allow(improper_ctypes)]
    pub(crate) fn pigra_v3d_request_regs(dev: *mut bindings::device) -> core::ffi::c_int;
    /// Every GPU reset (`crate::drm::recovery_reset_with_mmu`, upstream
    /// `v3d_reset_v3d`, `v3d_gem.c:106`). Process context, never under
    /// `Devres::try_access` (`reset_shim.c` header).
    pub(crate) fn pigra_v3d_reset_control_reset(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;

    // FFI shim from `kernel/v3d/pm_runtime_shim.c`. Mirrors upstream
    // `v3d_drv.c:388,423-424,434-435,460` and `v3d_submit.c:152,283`. The
    // physical power is genpd's (bcm2835-power
    // BCM2835_POWER_DOMAIN_GRAFX_V3D), cycled by the autosuspend.
    pub(crate) fn pigra_v3d_devm_pm_runtime_enable(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    pub(crate) fn pigra_v3d_pm_runtime_resume_and_get(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    /// `pm_runtime_get_if_active` unchanged: 1 if a pm_runtime ref was taken
    /// because the device was already active; 0 if it was not active; -EINVAL
    /// if runtime PM is disabled; no ref is taken on either of the last two.
    /// Never resumes. Callers test `== 0`, upstream's `!ret` around its perfmon
    /// stop and MMU flush (`v3d_perfmon.c:279`, `v3d_mmu.c:75`), so -EINVAL
    /// goes on as upstream's does (`pm_runtime_shim.c`).
    pub(crate) fn pigra_v3d_pm_runtime_get_if_active(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    pub(crate) fn pigra_v3d_pm_runtime_set_autosuspend_delay(
        dev: *mut bindings::device,
        delay: core::ffi::c_int,
    ) -> core::ffi::c_int;
    pub(crate) fn pigra_v3d_pm_runtime_use_autosuspend(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    pub(crate) fn pigra_v3d_pm_runtime_mark_last_busy(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    pub(crate) fn pigra_v3d_pm_runtime_put_autosuspend(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    pub(crate) fn pigra_v3d_pm_runtime_suspend(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    /// `pm_runtime_put_sync_suspend` for the probe unwind (upstream
    /// `runtime_pm_put:`, v3d_drv.c:457-458).
    pub(crate) fn pigra_v3d_pm_runtime_put_sync_suspend(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
    /// Non-zero iff the runtime PM status is `RPM_SUSPENDED`
    /// (`pm_runtime_status_suspended`). `teardown_device` reads it after the
    /// final suspend. By `V3D_CLK`'s contract the clock enable is held exactly
    /// while the status is not suspended.
    // `improper_ctypes`: as at `pigra_v3d_reset_get` above.
    #[allow(improper_ctypes)]
    pub(crate) fn pigra_v3d_pm_runtime_status_suspended(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;

    /// FFI shim from `kernel/v3d/pm_ops_shim.c`. Installs the dev_pm_ops
    /// struct on `dev->driver->pm` so that pm_runtime_resume_and_get fires
    /// our `runtime_resume` callback (defined in `runtime_ops.rs`).
    /// Mirrors upstream `v3d_drv.c:487-498` (DEFINE_RUNTIME_DEV_PM_OPS +
    /// .pm = pm_ptr(&v3d_pm_ops)).
    pub(crate) fn pigra_v3d_install_pm_ops(
        dev: *mut bindings::device,
    ) -> core::ffi::c_int;
}

/// Cache-maintenance gate. Mirrors upstream's `v3d->cache_clean_lock`
/// (`v3d_drv.h:228`), taken around the single `L2TCACTL` write in
/// `v3d_flush_l2t` (`v3d_gem.c:199`) and around the write + completion poll
/// in `v3d_clean_caches` (`v3d_gem.c:236`). Upstream's own comment
/// (`v3d_gem.c:208-212`) states the reason: the clean polls `L2TCACTL` for
/// its own completion, so a concurrent invalidate writing the same register
/// "confuses our are-we-done checks": the clean can observe someone else's
/// flush clearing `L2TFLS`, return `Ok`, and never have cleaned, and the
/// stores in the TMU write combiner stay invisible to the CPU. Bin and render
/// overlap, so this happens without the lock.
///
/// Lock order (sched_shim.h): a reset item of the bind's ordered reset_wq
/// takes CACHE, and no holder of CACHE waits on reset_wq. The reset bracket's
/// end resubmits, and `drm_sched_resubmit_jobs` runs a resubmitted bin, render
/// or CSD (which takes CACHE) in the handler's own task (sched_main.c:549).
/// The BIN and RENDER schedulers' `credit_limit = 1` (`v3d_sched.c:836`)
/// serialises their runs, and the ordered reset_wq orders every reset.
///
/// Lifecycle: the pointee is allocated and published by probe and reclaimed
/// via `KBox::from_raw` in `teardown_device`. No ioctl takes the lock; its
/// takers (the schedulers' runs and the runtime suspend) are all over by the
/// reclaim (`pigra_v3d_sched_unbind` and the final suspend run first;
/// `with_cache_lock`'s SAFETY note), so the reclaim does not rely on an open
/// fd's module reference. The inner `Mutex<()>` is heap-pinned by
/// `KBox::pin_init`, so its memory address is stable for the lifetime of the
/// static.
pub(crate) static V3D_CACHE_LOCK: AtomicPtr<Mutex<()>> =
    AtomicPtr::new(core::ptr::null_mut());

/// No DMA address published: `u64::MAX` cannot be the base of an allocation of
/// one byte or more, so it never collides with a real `dma_addr_t`.
pub(crate) const V3D_DMA_NONE: u64 = u64::MAX;

/// DMA address of the 4 MiB V3D MMU page table (upstream `v3d->pt_paddr`,
/// 7.4 `v3d_gem.c:340`), or [`V3D_DMA_NONE`]. Published at probe after
/// the allocation, cleared by `crate::drm::teardown_device`; read by every MMU
/// reprogram (`crate::drm::reprogram_mmu_after_reset_logged`).
///
/// The allocation itself is a `Coherent<'bound, [u8]>` that holds
/// `&'bound Device<Bound>` (7.4 `rust/kernel/dma.rs:597-603`), so a `'static`
/// static cannot own it. It is a field of the bind's driver data
/// (`crate::drm::PigraV3dBind::_pt`), freed after `PinnedDrop`'s
/// `teardown_device`: the clock is gated first, then the table is freed. Only
/// these scalars are published.
pub(crate) static V3D_PT_DMA: AtomicU64 = AtomicU64::new(V3D_DMA_NONE);

/// DMA address of the 4 KiB scratch page (invalid-PTE trap; upstream
/// `v3d->mmu_scratch_paddr`, 7.4 `v3d_drv.c:377`), or [`V3D_DMA_NONE`]. Same
/// lifecycle as [`V3D_PT_DMA`]; the allocation is `PigraV3dBind::_scratch`.
pub(crate) static V3D_SCRATCH_DMA: AtomicU64 = AtomicU64::new(V3D_DMA_NONE);

/// Raw `*mut u32` CPU virtual address of the MMU page table buffer
/// (`V3D_PT_BYTES`). Published by probe with `V3D_PT_DMA`, cleared by
/// `crate::drm::teardown_device`. CREATE_BO, PRIME import, the BO `.free` hook
/// and the overflow work turn it into a view with [`pt_view`].
///
/// Lifetime: as `V3D_CORE_DEVRES`: cleared only when no ioctl, GEM free or
/// overflow work of the bind is left.
/// Concurrency: upstream's `v3d->pt` (`v3d_gem.c:339`) is written with plain
/// stores and no lock by BO create, free and the overflow work
/// (`v3d_mmu.c:137`, `:159`; `mm_lock` covers only `drm_mm`,
/// `v3d_bo.c:56-58`, `:127-135`). This driver does the same through a shared
/// `&[AtomicU32]` view with `Relaxed` stores, which may coexist on several
/// threads; a `&mut [u32]` over the whole table could not, even with every
/// writer on its own IOVA range.
pub(crate) static V3D_PT_CPU_PTR: AtomicPtr<u32> = AtomicPtr::new(core::ptr::null_mut());

/// The page table as a shared view of `V3D_PT_WORDS` PTEs, or `None` before
/// probe published it / after the teardown cleared it.
///
/// Every PTE access goes through `AtomicU32::{load,store}`, so the view may be
/// held by any number of threads at once (CREATE_BO, PRIME import, GEM free,
/// the overflow work) while V3D reads the table by DMA. Only `load` / `store`:
/// the table is a Normal-NC mapping (V3D is not `dma-coherent`), as upstream's
/// `dma_alloc_wc` one is, so no `fetch_*` / CAS.
///
/// # Safety
///
/// `pt_cpu` is a value of `V3D_PT_CPU_PTR` read by a caller for which the
/// table stays allocated for `'a`: an ioctl or a GEM free inside its live
/// section, or the overflow work before the teardown's `cancel_sync` (each
/// site names its reason). Which PTEs a caller may write is a logic contract
/// (the IOVA allocator hands each range to one owner), not a memory-safety one.
pub(crate) unsafe fn pt_view<'a>(pt_cpu: *mut u32) -> Option<&'a [AtomicU32]> {
    if pt_cpu.is_null() {
        return None;
    }
    // SAFETY: the contract above: `pt_cpu` points at the `V3D_PT_BYTES`
    // buffer, page-aligned, live for `'a`; `AtomicU32` has the size,
    // alignment and bit validity of `u32`, and every access through the view
    // is atomic, so shared views on several threads do not alias a `&mut`.
    Some(unsafe {
        core::slice::from_raw_parts(
            pt_cpu.cast::<AtomicU32>(),
            crate::pigra_regs::mmu::V3D_PT_WORDS,
        )
    })
}

/// IOVA allocator covering V3D virtual pages `[1, V3D_PT_WORDS)`, placing as
/// upstream's `DRM_MM_INSERT_BEST` (`crates/pigra-v3d-mmu/src/iova.rs`).
///
/// Page 0 is reserved as the invalid-PTE trap target (scratch page), matching
/// upstream `drm_mm_init(&v3d->mm, 1, pt_size / sizeof(u32) - 1)`
/// (7.4 `v3d_gem.c:337`). `IovaAllocator::new` is `const fn` so this is a true
/// static with no heap allocation; its state sits behind its own spin lock, so
/// it is safe to share. The `as u32` cannot truncate: `pigra-regs` asserts
/// `V3D_PT_WORDS <= u32::MAX` at compile time.
pub(crate) static V3D_IOVA_ALLOC: crate::v3d_mmu::iova::IovaAllocator =
    crate::v3d_mmu::iova::IovaAllocator::new(1, crate::pigra_regs::mmu::V3D_PT_WORDS as u32);

/// Count of `V3D_IOVA_ALLOC.free` calls the allocator refused
/// (`IovaOutOfRange` / `IovaOverlap` / `FreeListFull`).
///
/// Every one of them means the pages did not go back to the pool, which is a
/// permanent IOVA leak, so the refusal is counted and logged. The first two
/// are a bug in the caller's free bookkeeping; the third is the free list's
/// fixed capacity (deviation DEV-131).
pub(crate) static V3D_IOVA_FREE_REJECTED: AtomicU32 = AtomicU32::new(0);

/// Return `[page, page + num_pages)` to `V3D_IOVA_ALLOC`, surfacing a refusal.
///
/// Every free site is a teardown/rollback path with no error channel of its
/// own, so "fail the operation" here means: do not pretend the range came
/// back. Bump `V3D_IOVA_FREE_REJECTED` and log once per occurrence.
pub(crate) fn iova_free_checked(page: u32, num_pages: u32) {
    use crate::v3d_mmu::MmuError;

    if let Err(e) = V3D_IOVA_ALLOC.free(page, num_pages) {
        let reason: &str = match e {
            MmuError::IovaOutOfRange => "range outside the IOVA pool",
            MmuError::IovaOverlap => "overlaps an already-free range (double free)",
            MmuError::FreeListFull => "free-list slots exhausted",
            _ => "unexpected allocator error",
        };
        let total = V3D_IOVA_FREE_REJECTED.fetch_add(1, Ordering::Relaxed) + 1;
        pr_err!(
            "pigra-v3d: IOVA free [{}, {}) REJECTED — {} (leaked; total {})\n",
            page,
            page.saturating_add(num_pages),
            reason,
            total,
        );
    }
}

/// Count of `v3d_mmu::remove::remove_ptes` calls the mirror refused.
///
/// `remove_ptes` returns `Err(MmuError::PtAddressOutOfRange)` when
/// `iova_page + num_pages` overflows or exceeds the page-table slice
/// (`crates/pigra-v3d-mmu/src/remove.rs`), upstream's implicit bound in
/// `v3d_mmu_remove_ptes` (`v3d_mmu.c:152-163`, the `for` at `:158-159`), where
/// the range always comes from a `drm_mm` node the allocator handed out. Every
/// refusal means the PTEs were not zeroed: the V3D MMU keeps translating an
/// address whose backing pages are about to be freed, and the IOVA range is
/// handed back to the allocator right afterwards.
///
/// `V3D_PTE_REMOVE_REJECTED` of the `submit_cl[#N]` line (`counters` debugfs
/// file); must read 0.
pub(crate) static V3D_PTE_REMOVE_REJECTED: AtomicU32 = AtomicU32::new(0);

/// Zero the PTEs for `[iova_page, iova_page + num_pages)`, surfacing a refusal.
///
/// Same shape and rationale as [`iova_free_checked`]: every call site is a
/// teardown/rollback path with no error channel of its own, so "handle it"
/// means: count it, name the range, and never let it read as a completed
/// unmap. Upstream's `v3d_mmu_remove_ptes` is `void` and continues
/// (`v3d_mmu.c:150-160`), so the caller's flow is unchanged.
pub(crate) fn remove_ptes_checked(pt: &[AtomicU32], iova_page: u32, num_pages: u32) {
    use crate::v3d_mmu::MmuError;

    if let Err(e) = crate::v3d_mmu::remove::remove_ptes(pt, iova_page, num_pages) {
        let reason: &str = match e {
            MmuError::PtAddressOutOfRange => "range outside the page table",
            _ => "unexpected MMU error",
        };
        let total = V3D_PTE_REMOVE_REJECTED.fetch_add(1, Ordering::Relaxed) + 1;
        pr_err!(
            "pigra-v3d: PTE remove [{}, {}) REJECTED — {} (still mapped; total {})\n",
            iova_page,
            iova_page.saturating_add(num_pages),
            reason,
            total,
        );
    }
}

/// `insert_ptes` calls refused with `PageCountMismatch`: upstream's
/// `WARN_ON_ONCE(page - bo->node.start != shmem_obj->base.size >>
/// V3D_MMU_PAGE_SHIFT)` (7.2 `v3d_mmu.c:145-146`), which the mirror turns into
/// an `Err`. Non-zero means an sg table that does not cover its BO exactly: a
/// short one leaves unmapped PTEs (V3D fault), a long one would have
/// overwritten the next BO's PTEs. `PTE_COUNT_MISMATCH` of the
/// `submit_cl[#N]` line; must read 0.
pub(crate) static V3D_PTE_COUNT_MISMATCH: AtomicU32 = AtomicU32::new(0);
/// Successful `insert_ptes` calls (BOs mapped: CREATE_BO, PRIME import,
/// overflow chunks): the denominator of `PTE_SEGMENTS_PER_BO`.
pub(crate) static V3D_PTE_BOS: AtomicU64 = AtomicU64::new(0);
/// PTE runs written by those calls, one per iteration of upstream's
/// `while (len > 0)` (`v3d_mmu.c:117-142`), i.e. one 4 KiB, 64 KiB or 1 MiB
/// PTE group. The numerator of `PTE_SEGMENTS_PER_BO`.
pub(crate) static V3D_PTE_SEGMENTS: AtomicU64 = AtomicU64::new(0);

/// Install the PTEs of one BO, counting and unwinding on refusal.
///
/// Wraps `v3d_mmu::insert::insert_ptes` for every caller (CREATE_BO, PRIME
/// import, overflow chunk). On `Ok` it feeds
/// `PTE_SEGMENTS_PER_BO`; on `Err` it logs what failed, bumps
/// `V3D_PTE_COUNT_MISMATCH` for the `v3d_mmu.c:145-146` case, and unwinds the
/// PTEs it may have written the way upstream releases a mapping:
/// `v3d_mmu_remove_ptes` zeroes the range and then flushes
/// (`v3d_mmu.c:158-162`). The
/// IOVA range is still the caller's to free, after this returns, matching
/// `v3d_free_object`'s order (`v3d_bo.c:49` remove_ptes, then `:57`
/// `drm_mm_remove_node`): the range must not be re-handed out while its old
/// translations can still sit in the TLB.
pub(crate) fn insert_ptes_checked<I>(
    pt: &[AtomicU32],
    iova_page: u32,
    num_pages: u32,
    segments: I,
    writeable: bool,
) -> Result<(), crate::v3d_mmu::MmuError>
where
    I: IntoIterator<Item = crate::v3d_mmu::insert::SgSegment>,
{
    use crate::v3d_mmu::MmuError;

    match crate::v3d_mmu::insert::insert_ptes(pt, iova_page, num_pages, segments, writeable) {
        Ok(runs) => {
            V3D_PTE_SEGMENTS.fetch_add(u64::from(runs), Ordering::Relaxed);
            V3D_PTE_BOS.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }
        Err(e) => {
            if let MmuError::PageCountMismatch { expected, actual } = e {
                let total = V3D_PTE_COUNT_MISMATCH.fetch_add(1, Ordering::Relaxed) + 1;
                pr_err!(
                    "pigra-v3d: PTE insert [{}, {}) page count mismatch — sg walk reached {} pages, BO has {} (v3d_mmu.c:145 WARN_ON_ONCE; total {})\n",
                    iova_page,
                    iova_page.saturating_add(num_pages),
                    actual,
                    expected,
                    total,
                );
            } else {
                pr_err!(
                    "pigra-v3d: PTE insert [{}, {}) refused — {:?}\n",
                    iova_page,
                    iova_page.saturating_add(num_pages),
                    e,
                );
            }
            // `PtAddressOutOfRange` is refused before any write (the range
            // itself is outside the table), so there is nothing to unwind and
            // `remove_ptes` would only refuse the same range again.
            if e != MmuError::PtAddressOutOfRange {
                remove_ptes_checked(pt, iova_page, num_pages);
                crate::drm::flush_tlb_best_effort();
            }
            Err(e)
        }
    }
}

/// Side-table mapping shmem-imported GEM object pointers to their V3D IOVA
/// allocation. Each entry is `(gem_obj_ptr_as_usize, iova_start_page, num_pages)`.
/// Few imports are alive at a time, so it is scanned linearly.
///
/// Allocated and published by probe, reclaimed via `KBox::from_raw` in
/// `teardown_device` before `V3D_PT_CPU_PTR` is cleared: a `.free` past the
/// unbind sees a null table and leaves the page table alone.
pub(crate) static V3D_BO_IOVA_TABLE: AtomicPtr<Mutex<KVec<(usize, u32, u32)>>> =
    AtomicPtr::new(core::ptr::null_mut());

/// The bind's binner-overflow work and chunk pool. Published last by probe and
/// taken first of the statics by `teardown_device`, so `cancel_work_sync` runs
/// before the register banks go away (the work reads `V3D_DEVICE_PTR` and its
/// `Arc<CoreDevres>`).
pub(crate) static V3D_OVERFLOW_WORK: AtomicPtr<Arc<crate::overflow::OverflowWork>> =
    AtomicPtr::new(core::ptr::null_mut());

// FFI shim from `kernel/v3d/wq_shim.c`: the system per-CPU workqueue (see
// `overflow_system_queue`).
unsafe extern "C" {
    pub(crate) fn pigra_v3d_wq_system_percpu() -> *mut bindings::workqueue_struct;
}

/// The system per-CPU workqueue the binner-overflow work runs on: upstream
/// posts it with `schedule_work(&v3d->overflow_mem_work)` (7.2
/// `v3d_irq.c:123`), and `schedule_work` means
/// `queue_work(system_percpu_wq, ...)` (7.2 `include/linux/workqueue.h:762`).
///
/// It is not `kernel::workqueue::system()`: that returns `system_wq`, which
/// 7.2 allocates with `__WQ_DEPRECATED` (`kernel/workqueue.c:8055`), documents
/// as "use system_percpu_wq, this will be removed"
/// (`include/linux/workqueue.h:465`) and warns about on an enqueue
/// (`pr_warn_once` in `__queue_work`, `kernel/workqueue.c:2286-2289`).
/// `system_unbound()` is a different (unbound) queue, and `system_unbound_wq`
/// carries the same flag (`kernel/workqueue.c:8060`).
pub(crate) fn overflow_system_queue() -> &'static kernel::workqueue::Queue {
    // SAFETY: `system_percpu_wq` is a kernel global initialised by
    // `workqueue_init_early()`, long before any module probe, and it is never
    // torn down, so a `&'static Queue` is the correct lifetime.
    unsafe { kernel::workqueue::Queue::from_raw(pigra_v3d_wq_system_percpu()) }
}

// FFI shim from `kernel/v3d/stats_shim.c`: device-global per-queue `v3d_stats`
// and the sysfs `gpu_stats` file (upstream v3d_sysfs.c). seqcount_t /
// local_clock / DEVICE_ATTR_RO have no Rust abstraction.
unsafe extern "C" {
    /// Initialise the device-global seqcounts; once, from probe.
    pub(crate) fn pigra_v3d_stats_init();
    /// `sysfs_create_group` of the `gpu_stats` group on `dev`; 0 or -errno.
    pub(crate) fn pigra_v3d_sysfs_init(dev: *mut bindings::device) -> core::ffi::c_int;
    /// `sysfs_remove_group` of the same group.
    pub(crate) fn pigra_v3d_sysfs_destroy(dev: *mut bindings::device);
}

// ---------------------------------------------------------------------------
// Perfmon module statics (the object model is in `crate::perfmon`).
//
// - `V3D_PERFMONS`: the bind's perfmon table, `Mutex<KVec<PerfmonEntry>>`:
//   every fd's xarray (`v3d_priv->perfmons`, 7.4 `v3d_perfmon.c:373-376`) in
//   one list whose entries carry their fd (`owner_file`); its mutex is the
//   xarray's lock. Each entry holds the table's reference on its perfmon.
// - `V3D_PERFMON_STATE`: `v3d->perfmon_state`'s spinlock with `active` and
//   `v3d->global_perfmon` (7.4 `v3d_drv.h:182-208`, `:239`), an IRQ-safe
//   `SpinLockIrq` (7.4 `rust/kernel/sync/lock/spinlock.rs:270`), taken by the
//   job's IRQ, its run, the ioctls, the runtime PM callbacks and the reset.
// - `PERFMON_NEXT_ID`: monotonic id generator, starts at 1 so 0 means "no
//   perfmon" everywhere (matches the `perfmon_id == 0` convention in
//   `struct drm_v3d_submit_cl` at v3d_drm.h:218). Upstream allocates per fd
//   from 1 (`XA_FLAGS_ALLOC1`, `v3d_perfmon.c:375`); one sequence per device
//   keeps the ids of different fds apart in the one table (deviation DEV-94).
// ---------------------------------------------------------------------------

/// One entry of the bind's perfmon table: an fd's id and the table's
/// reference on the perfmon (upstream's xarray slot).
pub(crate) struct PerfmonEntry {
    /// Unique id assigned by `PERFMON_CREATE`. Non-zero.
    pub(crate) id: u32,
    /// Owning drm_file pointer as an opaque `usize`: only compared, so a
    /// foreign fd's DESTROY / GET_VALUES / SET_GLOBAL / submit cannot find it
    /// (upstream: another fd's xarray).
    pub(crate) owner_file: usize,
    /// The table's reference (`refcount_set(.., 1)`, 7.4 `v3d_perfmon.c:442`).
    pub(crate) perfmon: Arc<crate::perfmon::Perfmon>,
}

/// The bind's perfmon table. Published by probe; reclaimed by
/// `teardown_device` after the final runtime suspend.
pub(crate) static V3D_PERFMONS: AtomicPtr<Mutex<KVec<PerfmonEntry>>> =
    AtomicPtr::new(core::ptr::null_mut());

/// The bind's perfmon state lock. Published by probe with `V3D_PERFMONS`,
/// reclaimed with it, after the final runtime suspend (whose callback reads
/// it, 7.4 `v3d_power.c:53`).
pub(crate) static V3D_PERFMON_STATE: AtomicPtr<SpinLockIrq<crate::perfmon::PerfmonState>> =
    AtomicPtr::new(core::ptr::null_mut());

/// Monotonic perfmon-id generator. Starts at 1 so 0 means "no perfmon"
/// per the UAPI convention (`drm_v3d_submit_cl::perfmon_id == 0` skips).
pub(crate) static PERFMON_NEXT_ID: AtomicU32 = AtomicU32::new(1);

/// Core IRQ event counters: cumulative over the module's life.
pub(crate) static CORE_IRQ_COUNT: AtomicU32 = AtomicU32::new(0);
pub(crate) static CORE_IRQ_BIN: AtomicU32 = AtomicU32::new(0);
pub(crate) static CORE_IRQ_RENDER: AtomicU32 = AtomicU32::new(0);
pub(crate) static CORE_IRQ_OOM: AtomicU32 = AtomicU32::new(0);
pub(crate) static CORE_IRQ_CSD: AtomicU32 = AtomicU32::new(0);
pub(crate) static CORE_IRQ_GMP: AtomicU32 = AtomicU32::new(0);

/// The core IRQs printed to `dmesg` under `verbose` (`core IRQ[#0]` to `[#4]`:
/// enough to see that the GPU's interrupts arrive); every later one is counted
/// only, and read from the `counters` debugfs file ([`counters_callback`]).
const CORE_IRQ_DMESG_FIRST: u32 = 5;

/// One `core IRQ[#N]` line: the first IRQs' `dev_verbose!` and the `counters`
/// file print it, so the text has one source. `n`: the IRQ's index in
/// `CORE_IRQ_COUNT` (`dmesg`), or the count so far (the file); `events`: that
/// IRQ's, or none (every per-event field `false`) on a read of the file.
struct CoreIrqLine {
    n: u32,
    events: CoreIrqEvents,
}

impl kernel::fmt::Display for CoreIrqLine {
    fn fmt(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        let e = &self.events;
        write!(
            f,
            "pigra-v3d: core IRQ[#{}] — bin={} render={} csd={} oom={} gmp={} (cum: BIN={} RND={} OOM={} CSD={} GMP={})",
            self.n,
            e.bin_done,
            e.render_done,
            e.csd_done,
            e.out_of_memory,
            e.gmp_violation,
            CORE_IRQ_BIN.load(Ordering::Relaxed),
            CORE_IRQ_RENDER.load(Ordering::Relaxed),
            CORE_IRQ_OOM.load(Ordering::Relaxed),
            CORE_IRQ_CSD.load(Ordering::Relaxed),
            CORE_IRQ_GMP.load(Ordering::Relaxed),
        )
    }
}

/// Read callback of `/sys/kernel/debug/pigra_v3d/counters`. The counters are
/// in a file and not in `dmesg`, because a periodic print costs time on the
/// submit path and turns the log ring over in about a second under load. The
/// lines, N = that path's count so far: the `submit_cl[#N]` lines,
/// `submit_tfu`, `submit_csd`, `submit_cpu`
/// (`crate::drm::write_submit_counters`), then `core IRQ[#N]`, whose per-event
/// fields print `false` (a read has no "this IRQ"). Reads module statics and
/// the bind's overflow registry, which outlives the file
/// (`crate::drm::PigraV3dBind::counters_debugfs`); no V3D register, which may
/// be unpowered.
fn counters_callback(_data: &(), f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    crate::drm::write_submit_counters(f)?;
    let line = CoreIrqLine {
        n: CORE_IRQ_COUNT.load(Ordering::Relaxed),
        events: CoreIrqEvents::default(),
    };
    f.write_fmt(fmt!("{}\n", line))
}

/// Returns `true` if any core IRQ event flag is set.
fn events_any(e: &CoreIrqEvents) -> bool {
    e.bin_done || e.render_done || e.csd_done || e.out_of_memory || e.gmp_violation
}

/// Returns `true` if any hub IRQ event flag is set.
fn hub_events_any(e: &HubIrqEvents) -> bool {
    e.tfu_done || e.gmp_violation_v7 || e.mmu.any()
}

// The handler holds the bind's `&'b Device<Bound>` itself
// (`irq::Handler::handle(&self)` has no device argument, 7.4
// `rust/kernel/irq/request.rs:35-44`), so it uses the zero-cost
// `Devres::access(dev)`, with no RCU section in hard IRQ. `'b` is the probe's
// `'bound`: the `irq::Registration<'b, _>` that owns the handler is tied to
// the same borrow (`IrqRequest<'b>`, `platform.rs:410`) and frees the IRQ
// before the bind's data goes (`request.rs:228-237`).
#[pin_data]
pub(crate) struct CoreIrqHandler<'b> {
    dev: &'b Device<Bound>,
    core: Arc<CoreDevres>,
    /// Not read: the first IRQs are logged by `CORE_IRQ_COUNT`
    /// ([`CORE_IRQ_DMESG_FIRST`]).
    #[allow(dead_code)]
    seen: AtomicBool,
    /// Arc clone of the per-device overflow handler. Enqueued from hard-IRQ
    /// context when `V3D_INT_OUTOMEM` is observed; the workqueue dedups by
    /// `work_struct` pointer so concurrent enqueues are idempotent.
    overflow: Arc<crate::overflow::OverflowWork>,
}

impl irq::Handler for CoreIrqHandler<'_> {
    fn handle(&self) -> IrqReturn {
        let dev = self.dev;
        match handle_core_irq(dev, &self.core) {
            Ok(events) => {
                // The PCTR bank the shim hands to the done job's
                // perfmon stop (7.4 v3d_irq.c:96). `access` is the zero-cost
                // bound-device proof `handle_core_irq` just used.
                let core_acc = self.core.access(dev).ok();
                let pctr = core_acc.map(crate::mmio_adapter::PctrBank::new);
                let pctr_ptr = pctr.as_ref().map_or(core::ptr::null_mut(), |p| {
                    core::ptr::from_ref(p).cast_mut().cast::<core::ffi::c_void>()
                });
                // V3D binner OOM first, as upstream `v3d_irq` (v3d_irq.c:117-125):
                // defer chunk-allocation to process context (schedule_work).
                // Enqueue is idempotent (workqueue dedups by work_struct
                // pointer); safe to invoke from hard-IRQ context.
                if events.out_of_memory {
                    match overflow_system_queue().enqueue(self.overflow.clone()) {
                        Ok(()) => {}
                        // Already pending and not yet running: that run
                        // serves this OOM too. Upstream discards
                        // `schedule_work`'s identical `false` return
                        // (`v3d_irq.c:123`). The returned clone is not the
                        // last reference (`self.overflow` holds one), so
                        // dropping it here frees nothing in hard IRQ.
                        Err(_already_queued) => {}
                    }
                    CORE_IRQ_OOM.fetch_add(1, Ordering::Relaxed);
                }
                // Signal the running bin / render job's hardware fence
                // (upstream `v3d_irq` calls `v3d_irq_signal_fence`,
                // v3d_irq.c:127-135); the scheduler then signals the job's
                // finished fence and runs its queue's next job.
                // SAFETY (both): hard-IRQ safe (sched_shim.c: one irqsave
                // spinlock, the perfmon stop under it, then
                // dma_fence_signal); any queue number is accepted; `pctr_ptr`
                // is NULL or `pctr`, alive to the end of this handler.
                if events.bin_done {
                    unsafe { crate::drm::pigra_v3d_sched_irq_done(crate::drm::V3D_QUEUE_BIN_SCHED, pctr_ptr) };
                    CORE_IRQ_BIN.fetch_add(1, Ordering::Relaxed);
                }
                if events.render_done {
                    unsafe { crate::drm::pigra_v3d_sched_irq_done(crate::drm::V3D_QUEUE_RENDER_SCHED, pctr_ptr) };
                    CORE_IRQ_RENDER.fetch_add(1, Ordering::Relaxed);
                }
                if events.csd_done {
                    // The running CSD job's hardware fence
                    // (`v3d_irq_signal_fence(v3d, V3D_CSD, ...)`,
                    // v3d_irq.c:137-140).
                    // SAFETY: as for bin / render above.
                    unsafe { crate::drm::pigra_v3d_sched_irq_done(crate::drm::V3D_QUEUE_CSD_SCHED, pctr_ptr) };
                    CORE_IRQ_CSD.fetch_add(1, Ordering::Relaxed);
                }
                if events.gmp_violation {
                    CORE_IRQ_GMP.fetch_add(1, Ordering::Relaxed);
                }
                if events_any(&events) {
                    // Only the first few are printed; the steady state is
                    // read from the `counters` debugfs file.
                    let n = CORE_IRQ_COUNT.fetch_add(1, Ordering::Relaxed);
                    if n < CORE_IRQ_DMESG_FIRST {
                        dev_verbose!(dev, "{}\n", CoreIrqLine { n, events });
                    }
                    IrqReturn::Handled
                } else {
                    IrqReturn::None
                }
            }
            _ => IrqReturn::None,
        }
    }
}

/// The bind's device is a field, as in [`CoreIrqHandler`].
#[pin_data]
pub(crate) struct HubIrqHandler<'b> {
    dev: &'b Device<Bound>,
    hub: Arc<HubDevres>,
    /// One-shot latch of the `first hub IRQ` line only; violations are
    /// reported per event, never under it.
    seen: AtomicBool,
    va_width: u32,
}

/// Slots of [`V3D_MMU_VIOLATIONS`]: one per `v3d71_axi_ids[]` row, then one
/// for an AXI ID no row owns.
const V3D_MMU_VIO_SLOTS: usize = crate::mirror::irq::V3D71_AXI_IDS.len() + 1;
/// The no-row slot; upstream prints such a client as `?` (v3d_irq.c:204).
const V3D_MMU_VIO_UNKNOWN_SLOT: usize = crate::mirror::irq::V3D71_AXI_IDS.len();
/// Client part of the no-row slot's field name (`?` cannot stand in a
/// `NAME=value` field that scripts grep by name).
const V3D_MMU_VIO_UNKNOWN_CLIENT: &str = "UNKNOWN";
/// The client the field `V3D_MMU_PTB_VIOLATION` counts (the binner,
/// `{0x38, 0x39, "PTB"}`, v3d_irq.c:196).
pub(crate) const V3D_MMU_PTB_CLIENT: &str = "PTB";

/// HUB MMU violations per AXI client since insmod: slot `i` counts row `i`
/// of `v3d71_axi_ids[]` (7.2 `v3d_irq.c:193-203` = `irq::V3D71_AXI_IDS`,
/// same order), [`V3D_MMU_VIO_UNKNOWN_SLOT`] the IDs no row owns. One bump
/// per hub IRQ carrying an MMU violation bit: exactly the events upstream
/// prints one `drm_dbg` line for (`:174-176`, `:232-239`). The module drives
/// V3D 7.1 only (`bank::handle_hub_irq` passes `V3D_GEN_71`), so the 7.1 table
/// is the index. Expected 0 under Mesa: non-zero means a client touched an
/// unmapped or read-only page, which upstream only reports.
pub(crate) static V3D_MMU_VIOLATIONS: [AtomicU32; V3D_MMU_VIO_SLOTS] =
    [const { AtomicU32::new(0) }; V3D_MMU_VIO_SLOTS];

/// One read of [`V3D_MMU_VIOLATIONS`] for the `submit_cl[#N]` lines of the
/// `counters` debugfs file (`crate::drm::write_cl_counters`), so every field
/// printed from it comes from the same instant.
///
/// The `MODE=` line carries the total (`V3D_MMU_VIOLATION=`) and the PTB
/// field. The per-client split (`Display`: every slot as
/// `V3D_MMU_<client>_VIOLATION=<n>`, table order, `V3D_MMU_UNKNOWN_VIOLATION`
/// last) is a line of its own, printed only when the total is non-zero.
pub(crate) struct MmuViolationCounts([u32; V3D_MMU_VIO_SLOTS]);

impl MmuViolationCounts {
    /// Reads every slot. `Relaxed` is enough: the slots are monotonic event
    /// counts that order nothing else.
    pub(crate) fn snapshot() -> Self {
        let mut counts = [0u32; V3D_MMU_VIO_SLOTS];
        for (snap, slot) in counts.iter_mut().zip(V3D_MMU_VIOLATIONS.iter()) {
            *snap = slot.load(Ordering::Relaxed);
        }
        Self(counts)
    }

    /// All violations since insmod, every client.
    pub(crate) fn total(&self) -> u64 {
        self.0.iter().map(|&n| u64::from(n)).sum()
    }

    /// Violations of the table row named `client`; 0 if no row is.
    pub(crate) fn of(&self, client: &str) -> u32 {
        crate::mirror::irq::V3D71_AXI_IDS
            .iter()
            .zip(self.0.iter())
            .find(|(row, _)| row.client == client)
            .map_or(0, |(_, &n)| n)
    }
}

impl kernel::fmt::Display for MmuViolationCounts {
    fn fmt(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        // Spelled `Iterator::chain`: the prelude's `pin_init::Init` has a
        // `chain` too, and method syntax is ambiguous between them (E0034).
        let clients = Iterator::chain(
            crate::mirror::irq::V3D71_AXI_IDS.iter().map(|row| row.client),
            core::iter::once(V3D_MMU_VIO_UNKNOWN_CLIENT),
        );
        let mut sep = "";
        for (client, n) in clients.zip(self.0.iter()) {
            write!(f, "{}V3D_MMU_{}_VIOLATION={}", sep, client, n)?;
            sep = " ";
        }
        Ok(())
    }
}

// FFI shim from `kernel/v3d/drm_dbg_shim.c`: `drm_dbg` of a Rust
// `fmt::Arguments`. The kernel's Rust API has no `drm_dbg`, and its `dev_dbg!`
// prints only under `debug_assertions` (7.2 `rust/kernel/device.rs:389-394`),
// which `RUST_DEBUG_ASSERTIONS=n` compiles out. `dev` is `c_void`
// (the C side takes `const struct device *`): a `bindings::device` pointer
// in an `extern` block draws an `improper_ctypes` warning for the field-less
// `lockdep_map` inside it, as the reset shim block above does.
unsafe extern "C" {
    fn pigra_v3d_drm_dbg(dev: *const core::ffi::c_void, args: *const core::ffi::c_void);
}

/// `drm_dbg(&v3d->drm, ...)` (7.2 `drm_print.h:672`): printed at KERN_DEBUG
/// only while `drm.debug` has bit 1 (`DRM_UT_DRIVER`) set, the bit tested
/// before any formatting (`drm_print.c:340`). Not rate-limited, as upstream's
/// is not. Callable from hard IRQ, as upstream's call from `v3d_hub_irq` is:
/// the shim is one printk (its header has the call chain).
pub(crate) fn drm_dbg(dev: &Device, args: core::fmt::Arguments<'_>) {
    // SAFETY: `Device` is `#[repr(transparent)]` over `Opaque<bindings::device>`
    // (7.2 `rust/kernel/device.rs:165-166`; probe casts it the same way for
    // the pm shims), and `dev` is live for this call. `args` lives on this
    // frame until the shim returns, and is the `fmt::Arguments` that the
    // shim's `%pA` hands to `rust_fmt_argument` (`rust/kernel/print.rs:24-35`).
    unsafe {
        pigra_v3d_drm_dbg(
            core::ptr::from_ref(dev).cast::<core::ffi::c_void>(),
            core::ptr::from_ref(&args).cast::<core::ffi::c_void>(),
        )
    };
}

impl irq::Handler for HubIrqHandler<'_> {
    fn handle(&self) -> IrqReturn {
        let dev = self.dev;
        match handle_hub_irq(dev, &self.hub) {
            Ok(events) if hub_events_any(&events) => {
                if events.tfu_done {
                    // The running TFU job's hardware fence (upstream
                    // `v3d_hub_irq` calls `v3d_irq_signal_fence`,
                    // v3d_irq.c:169-172); the scheduler then signals the
                    // job's finished fence and runs the next TFU job.
                    // SAFETY: hard-IRQ safe (sched_shim.c: one irqsave
                    // spinlock, then dma_fence_signal); any queue number is
                    // accepted. No PCTR bank: a TFU job carries no perfmon
                    // (7.4 v3d_submit.c attaches none to it).
                    unsafe {
                        crate::drm::pigra_v3d_sched_irq_done(crate::drm::V3D_QUEUE_TFU_SCHED, core::ptr::null_mut())
                    };
                }
                if !self.seen.swap(true, Ordering::Relaxed) {
                    dev_verbose!(
                        dev,
                        "pigra-v3d: first hub IRQ — tfu={} gmp_v7={} mmu={}\n",
                        events.tfu_done,
                        events.gmp_violation_v7,
                        events.mmu.any(),
                    );
                }
                // An MMU violation is only acked and reported: upstream
                // `v3d_hub_irq` (7.2 `v3d_irq.c:174-240`) never schedules
                // `overflow_mem_work`; the one `schedule_work` is the core
                // `V3D_INT_OUTOMEM` arm (`:117-125`). Its registers are read
                // here, after the TFU fence, as upstream reads them.
                let mmu = events.mmu.any().then(|| {
                    read_hub_mmu_violation(dev, &self.hub, self.va_width, events.mmu)
                });
                if let Some(Ok(ref mmu)) = mmu {
                    // Every violation is counted under its client and
                    // reported in upstream's words at upstream's level (7.2
                    // `v3d_irq.c:231-239`, `drm_dbg`).
                    let slot = crate::mirror::irq::v3d71_axi_client_row(mmu.axi_id)
                        .unwrap_or(V3D_MMU_VIO_UNKNOWN_SLOT);
                    if let Some(count) = V3D_MMU_VIOLATIONS.get(slot) {
                        count.fetch_add(1, Ordering::Relaxed);
                    }
                    drm_dbg(dev, format_args!("{}\n", mmu));
                }
                // 7.2 `v3d_irq.c:243-246`: `drm_err` on every GMP violation
                // (= `dev_err` with this prefix, `drm_print.h:614-628`).
                if events.gmp_violation_v7 {
                    dev_err!(dev, "[drm] *ERROR* GMP Violation\n");
                }
                IrqReturn::Handled
            }
            _ => IrqReturn::None,
        }
    }
}

/// The `fail:` arm of `v3d_irq_init` (v3d_irq.c:297-300) for a refused
/// `request_irq`; quiet for -EPROBE_DEFER, as upstream's.
fn irq_setup_failed(dev: &Device, e: &Error) {
    if *e != EPROBE_DEFER {
        dev_err!(dev, "IRQ setup failed: {}\n", e.to_errno());
    }
}

// The macro emits the modpost alias itself (7.4 `rust/kernel/of.rs:51-55`,
// `device_id.rs:180-197`).
kernel::of_device_table!(
    OF_TABLE,
    <PigraV3dDriver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c_str!("brcm,2712-v3d")), ())]
);

/// Fault injection for a test build: `true` fails probe with `ENODEV` just
/// before the DRM registration, i.e. after every static, queue and lock, the
/// `gpu_stats` sysfs group and the `counters` debugfs file have been
/// published: the widest unwind `ProbeUnwind` can be asked to do. After it no
/// `gpu_stats` may be left in the device's sysfs folder, and an insmod of the
/// normal build must succeed.
const PROBE_INJECT_FAIL_BEFORE_PM_PUT: bool = false;

/// The runtime-PM autosuspend delay probe sets, upstream's
/// `pm_runtime_set_autosuspend_delay(dev, 50)` (7.4 v3d_drv.c:439).
const V3D_AUTOSUSPEND_DELAY_MS: core::ffi::c_int = 50;

/// Probe's unwind: armed right after the clock handle is taken, disarmed
/// (`core::mem::forget`) only once probe can no longer fail. Any `?` in
/// between drops it, and its drop runs `crate::drm::teardown_device`, the same
/// release sequence as `PinnedDrop`, which never runs for a probe that
/// returned `Err`. So the sysfs group, every module static stashed so far, the
/// pm_runtime usage count (whose final suspend hands the clock enable back)
/// and the clock handle are all given back and the next insmod starts clean.
/// Declared before every other probe resource, so it drops after them: the IRQ
/// registrations (freed first) can no longer reach the statics it releases.
///
/// Upstream's equivalent is the `goto` ladder of `v3d_platform_drm_probe`
/// (7.4 `v3d_drv.c:455-463`: `drm_unregister`, `runtime_pm_put`,
/// `gem_destroy`, `dma_free`). This guard does not unregister the DRM device,
/// so the registration (`V3dDrmRegistration::register`) is probe's last
/// fallible step: this guard can only fire while no DRM device is visible to
/// userspace.
struct ProbeUnwind {
    /// Null until `pm_runtime_resume_and_get` succeeds; then the device whose
    /// usage count the unwind must drop (`runtime_pm_put:`).
    pm_dev: *mut bindings::device,
}

impl Drop for ProbeUnwind {
    fn drop(&mut self) {
        crate::drm::teardown_device(self.pm_dev, true, None);
    }
}

/// [`ProbeUnwind`] once the page table and the scratch page exist: they are
/// `Coherent<'bound>` values (7.4 `rust/kernel/dma.rs:597-603`) that end in
/// [`PigraV3dBind`], not module statics the teardown frees. No `Drop` of its
/// own, so its fields drop in declaration order: the teardown first (its final
/// suspend, or `gate_clock_left_enabled` after it, gates the clock), then the
/// table, then the scratch page. That is upstream's ladder: `gem_destroy`
/// frees the table (7.4 `v3d_gem.c:389-390`, from `v3d_drv.c:459-460`), then
/// `dma_free` the scratch page (`:461-462`). Probe takes it apart once it can
/// no longer fail. Bound after the hub / core / SMS bank `Arc`s, it drops
/// before those three locals: the teardown reaches the banks only through
/// their statics, so the locals only keep each `Devres` alive until after it.
/// The IRQ registrations, the overflow work and `drm_unreg` are bound later
/// and drop before it.
struct ProbeUnwindTables<'b> {
    unwind: ProbeUnwind,
    pt: Coherent<'b, [u8]>,
    scratch: Coherent<'b, [u8]>,
}

impl platform::Driver for PigraV3dDriver {
    type IdInfo = ();
    // The bind's data borrows the bound device (7.4
    // `rust/kernel/platform.rs:218`).
    type Data<'bound> = PigraV3dBind<'bound>;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    // Probe returns a pin-initializer for `Data<'bound>`
    // (samples/rust/rust_driver_platform.rs). `Result<T, Error>` implements
    // `PinInit<T, Error>`, so the body uses `?` and ends with a plain
    // `Ok(PigraV3dBind { .. })`.
    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let dev = pdev.as_ref();
        // The bound device for this bind's IRQ handlers and DMA allocations
        // (`Core` derefs to `Bound`, 7.4 `rust/kernel/device.rs:682-685`).
        let bound: &'bound Device<Bound> = dev;

        // Device-global `v3d_stats` seqcounts (upstream allocates them in
        // `v3d_gem_init`, v3d_gem.c:310). Re-run on every bind (probe runs
        // once per bind, not once per insmod); no HW access.
        // SAFETY: no arguments; initialises module-static seqcounts only.
        unsafe { pigra_v3d_stats_init() };

        // The V3D clock. DT entry `bcm2712-ds.dtsi::v3d` has `clocks =
        // <&firmware_clocks 5>` and a typo `clocks-names` (plural) instead of
        // the standard `clock-names` (`bcm2712-ds.dtsi:302-303`), so
        // name-based lookup fails: pass `None` (the first and only clock), as
        // in-tree v3d's `devm_clk_get_optional(dev, NULL)` (`v3d_drv.c:367`).
        //
        // Probe does not enable it. Runtime PM owns the enable, as upstream:
        // the `pm_runtime_resume_and_get` below runs
        // `pigra_v3d_runtime_resume_impl`, whose first step is
        // `prepare_enable` (`v3d_power.c:83`), and every MMIO access of this
        // probe comes after that call. An access to an unclocked V3D raises an
        // SError. Published before `devm_pm_runtime_enable`, so the first
        // resume finds it.
        //
        // A lookup error goes through upstream's own `dev_err_probe` call
        // (`v3d_drv.c:368-369`; `pigra_v3d_clk_err_probe` in `reset_shim.c`):
        // quiet for -EPROBE_DEFER and recorded as the deferred-probe reason.
        let v3d_clk = match OptionalClk::get(dev, None) {
            Ok(clk) => KBox::new(clk, GFP_KERNEL)?,
            Err(e) => {
                // SAFETY: `Device<Core>` is `#[repr(transparent)]` over
                // `Opaque<bindings::device>` (the cast of the stashes below);
                // the device outlives this call. The shim returns `err`.
                let rc = unsafe {
                    pigra_v3d_clk_err_probe(
                        dev as *const Device<Core<'_>> as *mut bindings::device,
                        e.to_errno(),
                    )
                };
                return Err(Error::from_errno(rc));
            }
        };
        // From here on every early exit is undone.
        let mut unwind = ProbeUnwind {
            pm_dev: core::ptr::null_mut(),
        };
        let prev_clk = V3D_CLK.swap(KBox::into_raw(v3d_clk), Ordering::AcqRel);
        // SAFETY: a non-null previous value came from `KBox::into_raw` above in
        // an earlier probe whose `teardown_device` did not run; no runtime PM
        // callback can hold it (pm_runtime is not enabled for this bind yet).
        // Reclaim it defensively, as the other statics below do.
        if !prev_clk.is_null() {
            drop(unsafe { KBox::from_raw(prev_clk) });
        }

        pr_verbose!(
            "pigra-v3d: probe entry — V3D_IOVA_ALLOC.next={}\n",
            V3D_IOVA_ALLOC.snapshot_next(),
        );

        // Reserve the three register ranges (upstream `map_regs`,
        // v3d_drv.c:305-310: `devm_platform_ioremap_resource_byname` reserves
        // and maps), then map them below. Not `iomap_exclusive_sized`: it
        // reserves under the platform device's own resource, which for a
        // device-tree device is not in `/proc/iomem`'s tree, and releases from
        // the root, so the range would stay taken after the unbind.
        // SAFETY: `Device<Core>` is `#[repr(transparent)]` over
        // `Opaque<bindings::device>` (same cast as the stashes below); the
        // device outlives this call. The shim logs its own failure.
        let rc = unsafe {
            pigra_v3d_request_regs(dev as *const Device<Core<'_>> as *mut bindings::device)
        };
        if rc != 0 {
            return Err(Error::from_errno(rc));
        }

        // Map all three MMIO banks. DT `reg-names = "hub", "core0", "sms"`:
        // index 0 / 1 / 2 in declaration order. A missing one is upstream's
        // -EINVAL (`devm_ioremap_resource`, lib/devres.c:134-137).
        let hub_req = pdev.io_request_by_index(0).ok_or(EINVAL)?;
        // SZ_16K matches DT reg size 0x4000 for v3d hub/core
        let hub: Arc<HubDevres> = Arc::new(hub_req.iomap_sized::<SZ_16K>()?.into_devres()?, GFP_KERNEL)?;

        let core_req = pdev.io_request_by_index(1).ok_or(EINVAL)?;
        // SZ_16K matches DT reg size 0x4000 for v3d hub/core
        let core: Arc<CoreDevres> =
            Arc::new(core_req.iomap_sized::<SZ_16K>()?.into_devres()?, GFP_KERNEL)?;

        // SMS bank: the runtime PM callbacks and every GPU reset
        // (`runtime_ops::reset_sms`) read and write SMS_REE_CS through
        // `V3D_SMS_DEVRES`. The Devres action lives in the device's devres
        // list and tears down on unbind regardless of the Arc refcount.
        let sms_req = pdev.io_request_by_index(2).ok_or(EINVAL)?;
        let sms: Arc<SmsDevres> =
            Arc::new(sms_req.iomap_sized::<{ crate::bank::SMS_REG_SIZE }>()?.into_devres()?, GFP_KERNEL)?;

        // Publish the SMS Devres before install_pm_ops and
        // pm_runtime_resume_and_get, so the runtime_resume callback can load
        // it and run tee::clear_power_off + sms::reset on the first resume.
        // Without it the callback leaves SMS powered off, V3D stays isolated
        // although genpd powered the domain on, and probe_v3d_info reads zeros
        // from HUB IDENT.
        let sms_for_static: KBox<Arc<SmsDevres>> = KBox::new(Arc::clone(&sms), GFP_KERNEL)?;
        let raw_s = KBox::into_raw(sms_for_static);
        let prev_s = V3D_SMS_DEVRES.swap(raw_s, Ordering::AcqRel);
        // SAFETY: a non-null previous value came from `KBox::into_raw` in an
        // earlier probe whose teardown did not run; reclaim it defensively.
        if !prev_s.is_null() {
            drop(unsafe { KBox::from_raw(prev_s) });
        }

        // This bind's reset handle for every GPU reset, taken where upstream
        // takes it (after the register maps, before pm_runtime: 7.2
        // `v3d_drv.c:354`, then `:388`) and devm-owned by this bind. `teardown_device` unpublishes it next to
        // `V3D_DEVICE_PTR`, on unbind and on this probe's own unwind alike,
        // before devres puts it. No HW access.
        // SAFETY: `Device<Core>` is `#[repr(transparent)]` over
        // `Opaque<bindings::device>` (same cast as the stashes below); the
        // device outlives this call. The shim logs its own failure.
        let rc = unsafe {
            pigra_v3d_reset_get(dev as *const Device<Core<'_>> as *mut bindings::device)
        };
        if rc != 0 {
            return Err(Error::from_errno(rc));
        }

        // pm_runtime probe bracket, upstream v3d_drv.c:388-392.
        // devm_pm_runtime_enable installs devres cleanup that calls
        // pm_runtime_disable on unbind, so the teardown has no explicit
        // disable. `dev` is `&Device<Core>` here; `Device<T>` is
        // repr(transparent) over Opaque<bindings::device>.
        //
        // SAFETY: `dev` is the bound device handed in by the platform core;
        // it outlives this probe call. The shim returns 0 on success, negative
        // errno on failure.
        let dev_raw_pm: *mut bindings::device =
            dev as *const Device<Core<'_>> as *mut bindings::device;
        let rc = unsafe { pigra_v3d_devm_pm_runtime_enable(dev_raw_pm) };
        if rc != 0 {
            dev_err!(dev, "pigra-v3d: devm_pm_runtime_enable failed ({})\n", rc);
            return Err(Error::from_errno(rc));
        }
        // Install dev_pm_ops.runtime_resume/runtime_suspend callbacks on
        // dev->driver->pm. Mirrors upstream v3d_drv.c:496 (.pm = pm_ptr(...)).
        // Must happen before the first pm_runtime_resume_and_get, so the
        // runtime_resume callback (which calls tee::clear_power_off + sms::reset
        // via V3D_SMS_DEVRES) runs inside that resume and takes SMS out of
        // POWER_OFF_STATE, where a previous module load's autosuspend left it.
        // Upstream gets this from its static platform_driver.pm.
        let rc = unsafe { pigra_v3d_install_pm_ops(dev_raw_pm) };
        if rc != 0 {
            dev_err!(dev, "pigra-v3d: pigra_v3d_install_pm_ops failed ({})\n", rc);
            return Err(Error::from_errno(rc));
        }
        dev_verbose!(dev, "pigra-v3d: dev_pm_ops callbacks registered\n");

        let rc = unsafe { pigra_v3d_pm_runtime_resume_and_get(dev_raw_pm) };
        if rc < 0 {
            dev_err!(dev, "pigra-v3d: pm_runtime_resume_and_get failed ({})\n", rc);
            return Err(Error::from_errno(rc));
        }
        // The usage count is held from here; a later failure must drop it
        // (upstream `goto runtime_pm_put`, v3d_drv.c:457-458).
        unwind.pm_dev = dev_raw_pm;
        dev_verbose!(dev, "pigra-v3d: pm_runtime enabled (devm) + resumed\n");

        // Probe identification.
        let info = probe_v3d_info(dev, &hub)?;
        dev_info!(
            dev,
            "pigra-v3d: V3D {} (rev {}), {} core(s), VA={}b PA={}b\n",
            info.ver,
            info.rev,
            info.cores,
            info.va_width,
            info.pa_width,
        );

        // DMA addressing from the MMU's own PA width, upstream 7.2
        // `v3d_drv.c:403-409`, run at the same point (after
        // `pm_runtime_resume_and_get`, before the first DMA allocation, which
        // is the page table below):
        //   mmu_debug = V3D_READ(V3D_MMU_DEBUG_INFO);
        //   mask = DMA_BIT_MASK(30 + V3D_GET_FIELD(mmu_debug, V3D_MMU_PA_WIDTH));
        //   dma_set_mask_and_coherent(dev, mask);
        //   dma_set_max_seg_size(&pdev->dev, UINT_MAX);
        // `info.pa_width` is already `30 + PA_WIDTH` (`probe.rs`, same
        // `MMU_DEBUG_INFO` read). `try_new` takes the runtime value and
        // refuses a width > 64.
        //
        // SAFETY: probe is single-threaded and no DMA allocation or mapping
        // for this device has been made yet (`dma::Device` contract,
        // `rust/kernel/dma.rs:60-65`, `:115-120`).
        unsafe {
            use kernel::dma::{Device as _, DmaMask};
            pdev.dma_set_mask_and_coherent(DmaMask::try_new(info.pa_width)?)?;
            pdev.dma_set_max_seg_size(u32::MAX);
        }

        // Capture va_width before `info` is moved into PigraV3dData.
        let hub_va_width = info.va_width;

        // ── V3D MMU bring-up ─────────────────────────────────────────────────
        // Allocate the 4 MiB page table (`V3D_PT_WORDS` u32 PTEs, covering
        // the 4 GiB V3D virtual address space; upstream `pt_size`,
        // `v3d_gem.c:304`, `:339`) and a 4 KiB scratch page (invalid-PTE
        // trap). Both are this bind's (`PigraV3dBind::_pt` / `::_scratch`,
        // freed after `teardown_device`); only their addresses are published
        // (`V3D_PT_DMA`, `V3D_SCRATCH_DMA`, `V3D_PT_CPU_PTR`).
        //
        // `zeroed_slice` ORs in `__GFP_ZERO` (7.2 `rust/kernel/dma.rs:883-889`),
        // so both buffers start zeroed: every PTE is invalid.
        let pt_alloc =
            Coherent::<u8>::zeroed_slice(bound, crate::pigra_regs::mmu::V3D_PT_BYTES, GFP_KERNEL)
                .inspect_err(|_| {
                    // v3d_gem.c:343-344.
                    dev_err!(
                        dev,
                        "Failed to allocate page tables. Please ensure you have DMA enabled.\n"
                    );
                })?;
        let scratch_alloc =
            Coherent::<u8>::zeroed_slice(bound, 4096, GFP_KERNEL).inspect_err(|_| {
                // v3d_drv.c:380.
                dev_err!(dev, "Failed to allocate MMU scratch page\n");
            })?;
        // From here a failure frees them only after the teardown.
        let unwind = ProbeUnwindTables {
            unwind,
            pt: pt_alloc,
            scratch: scratch_alloc,
        };

        let pt_paddr: u64 = unwind.pt.dma_address();

        // `as_mut_ptr()` on a slice allocation yields a fat `*mut [u8]`, so
        // cast to a thin pointer.
        //
        // The pointer points at the 4 MiB DMA-coherent buffer; it remains
        // valid while the allocation lives (`PigraV3dBind::_pt`, freed after
        // the teardown clears `V3D_PT_CPU_PTR`).
        let pt_cpu_u8: *mut u8 = unwind.pt.as_mut_ptr().cast::<u8>();
        let pt_cpu_ptr: *mut u32 = pt_cpu_u8.cast::<u32>();

        // The MMU is programmed from the published PT / scratch statics by the
        // resume tail further down (`power_resume_tail`, upstream
        // `v3d_power.c:94`), once, in upstream's order.

        // Publish the two DMA addresses for every MMU reprogram.
        V3D_PT_DMA.store(pt_paddr, Ordering::Release);
        V3D_SCRATCH_DMA.store(unwind.scratch.dma_address(), Ordering::Release);

        // Publish the CPU pointer for `pt_view`'s callers.
        V3D_PT_CPU_PTR.store(pt_cpu_ptr, Ordering::Release);

        // PigraV3dData holds only cached scalars, no Arc<Devres<IoMem>>: see
        // its doc comment for the rmmod deadlock that would cause.
        let data = try_pin_init!(PigraV3dData { info });

        // Set `owner = THIS_MODULE` in the driver's own fops before the DRM
        // device is allocated: the kernel's Rust template leaves it NULL, and
        // then an open fd or an exported dma-buf does not hold the module.
        // `THIS_MODULE` is `this_module::<LocalModule>()` (7.4
        // `rust/kernel/module.rs:52`, `macros/module.rs:503-523`).
        crate::drm::pigra_v3d_fops_init_owner(kernel::module::this_module::<crate::LocalModule>());

        // A device is first created as an `UnregisteredDevice` (7.4
        // `rust/kernel/drm/device.rs:204-207`, from the parent bus device),
        // then registered at the end of probe by
        // `V3dDrmRegistration::register`: `drm_dev_register`, as upstream v3d.
        let drm_unreg = drm::UnregisteredDevice::<PigraV3dDriver>::new(pdev, data)?;

        // Replace the kernel-stored `(*drm_dev).driver` with a writable copy
        // whose `fops` carries `owner = THIS_MODULE` and which has this
        // driver's `gem_prime_import_sg_table`. Must run before
        // `V3dDrmRegistration::register`, which exposes the device to
        // userspace.
        // SAFETY: drm::Device<T, C> is repr(C) with `Opaque<drm_device>` as
        // its first field, so the cast yields the embedded `drm_device`;
        // `drm_unreg` holds the only reference and is alive through this block.
        let drm_dev_raw = &*drm_unreg as *const drm::Device<PigraV3dDriver, drm::Normal>
            as *mut bindings::drm_device;
        unsafe { crate::drm::pigra_v3d_install_writable_driver(drm_dev_raw) };
        // Until the registration at the end of probe `drm_unreg` is private: a
        // `?` below drops it (`drm_dev_put`, 7.4
        // rust/kernel/drm/device.rs:489-495) and nothing reached userspace.

        // Register IRQ handlers. DT order: index 0 = hub (SPI 250),
        // index 1 = core0 (SPI 249), where v3d_irq_init() requests core 0 first
        // (v3d_irq.c:267-290).
        let hub_irq_req = pdev.irq_by_index(0)?;
        let hub_irq_num = hub_irq_req.irq();
        let hub_for_handler = hub.clone();
        let hub_handler_init = try_pin_init!(HubIrqHandler {
            dev: bound,
            hub: hub_for_handler,
            seen: AtomicBool::new(false),
            va_width: hub_va_width,
        });
        let hub_irq: Arc<irq::Registration<'bound, HubIrqHandler<'bound>>> = Arc::pin_init(
            // SAFETY: the registration is never `mem::forget`-ed (7.4
            // `rust/kernel/irq/request.rs:176-184`): it ends in
            // `PigraV3dBind::_hub_irq` (never cloned) or is dropped by a
            // failed probe, and either drop runs `free_irq`
            // (`request.rs:228-237`). The one `mem::forget` of this probe is
            // of the `ProbeUnwind` guard.
            unsafe {
                irq::Registration::new(
                    hub_irq_req,
                    Flags::SHARED,
                    c_str!("pigra_v3d_hub"),
                    hub_handler_init,
                )
            },
            GFP_KERNEL,
        )
        .inspect_err(|e| irq_setup_failed(dev, e))?;

        // Construct the binner-overflow work before the core IRQ handler, which
        // holds an Arc clone of it and enqueues it on every `V3D_INT_OUTOMEM`.
        let overflow = crate::overflow::OverflowWork::new(core.clone())?;

        let core_irq_req = pdev.irq_by_index(1)?;
        let core_irq_num = core_irq_req.irq();
        let core_for_handler = core.clone();
        let overflow_for_handler = overflow.clone();
        let core_handler_init = try_pin_init!(CoreIrqHandler {
            dev: bound,
            core: core_for_handler,
            seen: AtomicBool::new(false),
            overflow: overflow_for_handler,
        });
        let core_irq: Arc<irq::Registration<'bound, CoreIrqHandler<'bound>>> = Arc::pin_init(
            // SAFETY: as for `hub_irq` above (`PigraV3dBind::_core_irq`).
            unsafe {
                irq::Registration::new(
                    core_irq_req,
                    Flags::SHARED,
                    c_str!("pigra_v3d_core0"),
                    core_handler_init,
                )
            },
            GFP_KERNEL,
        )
        .inspect_err(|e| irq_setup_failed(dev, e))?;

        // Both registrations succeeded: publish the numbers for
        // `synchronize_v3d_irqs` (upstream `v3d->irq[]`, 7.2 v3d_irq.c:262,270).
        // `swap`, so the line below shows whether the previous probe's
        // teardown cleared them: `stale` must read 0/0 on every probe.
        let stale_hub = V3D_HUB_IRQ.swap(hub_irq_num, Ordering::AcqRel);
        let stale_core = V3D_CORE_IRQ.swap(core_irq_num, Ordering::AcqRel);
        dev_verbose!(
            dev,
            "pigra-v3d: hub+core IRQ handlers registered (hub={} core={} stale={}/{} ioctl_after_dead={})\n",
            hub_irq_num,
            core_irq_num,
            stale_hub,
            stale_core,
            // Refusals by the earlier binds' live gate (cumulative over the
            // module's life, live_shim.c).
            // SAFETY: no arguments; reads an atomic.
            unsafe { crate::drm::pigra_v3d_live_ioctl_after_dead() }
        );

        // Publish an Arc clone of the hub Devres for the paths that have no
        // `&Device<Bound>` (see `V3D_CORE_DEVRES`); the teardown reclaims it.
        let hub_for_static: KBox<Arc<HubDevres>> = KBox::new(Arc::clone(&hub), GFP_KERNEL)?;
        let raw_h = KBox::into_raw(hub_for_static);
        let prev_h = V3D_HUB_DEVRES.swap(raw_h, Ordering::AcqRel);
        // SAFETY: as for the SMS Devres above.
        if !prev_h.is_null() {
            drop(unsafe { KBox::from_raw(prev_h) });
        }

        // The same for the core Devres. The boxed Arc keeps the pointee's
        // address stable.
        let core_for_static: KBox<Arc<CoreDevres>> = KBox::new(Arc::clone(&core), GFP_KERNEL)?;
        let raw = KBox::into_raw(core_for_static);
        let prev = V3D_CORE_DEVRES.swap(raw, Ordering::AcqRel);
        // SAFETY: as for the SMS Devres above.
        if !prev.is_null() {
            drop(unsafe { KBox::from_raw(prev) });
        }

        // The tail of upstream's probe-time resume. Upstream's
        // `pm_runtime_resume_and_get` (7.2 `v3d_drv.c:392`) runs all of
        // `v3d_power_resume` (`v3d_init_hw_state`, `v3d_mmu_set_page_table`,
        // `v3d_irq_enable`, `v3d_power.c:93-95`), since its page table exists
        // by then (`v3d_gem_init`, `v3d_drv.c:384`). Here the resume runs
        // before the page table and the core/hub banks are published, so it
        // stops after the SMS steps (`runtime_ops.rs`, the probe-time branch),
        // and probe runs the rest: without it a job before the first
        // autosuspend would meet the post-SMS-reset IRQ masks and L2T flush
        // range. The device stays active (probe holds the usage count until
        // `put_autosuspend` below), so no PM callback runs concurrently.
        //
        // Upstream's probe-time `v3d_irq_enable` runs while `v3d->cores` is
        // still 0 (set at `v3d_drv.c:433`, after the resume at `:392`), so its
        // per-core loops (`v3d_irq.c:309`, `:314`) are empty and only the hub's
        // clear and masks run (`v3d_irq.c:311`, `:319-320`); core 0 opens at
        // the first runtime resume (`cores` = 1), or at a GPU reset's
        // `v3d_irq_reset` (`v3d_gem.c:150`). `V3dCores::Zero` runs exactly
        // that. As upstream, `v3d_mmu_set_page_table`'s result is not a probe
        // failure (`v3d_power.c:94` drops it; its flush timeout logs
        // upstream's line, `v3d_mmu.c:55` / `:65`).
        {
            let core_acc = core.access(dev).map_err(|_| ENODEV)?;
            let hub_acc = hub.access(dev).map_err(|_| ENODEV)?;
            crate::runtime_ops::power_resume_tail(
                dev,
                &crate::mmio_adapter::KernelBank::new(&*core_acc),
                &crate::perfmon::CorePctr::new(&*core_acc),
                &crate::mmio_adapter::KernelBank::new(&*hub_acc),
                crate::runtime_ops::V3dCores::Zero,
            );
        }
        dev_verbose!(
            dev,
            "pigra-v3d: probe: v3d_power_resume tail done (L2T flush range, MMU PT 4 MiB at dma=0x{:x}, hub IRQs unmasked; core 0 at the first runtime resume)\n",
            pt_paddr,
        );

        // The raw device pointer for every GPU reset's
        // `pigra_v3d_reset_control_reset` and the other shims.
        // `Device<Core>` is `#[repr(transparent)]` over
        // `Opaque<bindings::device>`, so a pointer to the Device is a pointer
        // to the underlying `bindings::device`. The platform device outlives
        // the bind; `teardown_device` clears the published pointer before the
        // unbind completes.
        let dev_raw: *mut bindings::device = dev as *const Device<Core<'_>> as *mut bindings::device;
        // sysfs `gpu_stats`. Upstream calls `v3d_sysfs_init(dev)` (7.4
        // v3d_drv.c:446) after `drm_dev_register` (:442) and on failure jumps
        // to `drm_unregister:` (:447-448, :455-456). `ProbeUnwind` does not
        // unregister the DRM device, whose registration is probe's last
        // fallible step, so sysfs runs before it: same set of steps, and a
        // failure here has no registration to take back. Removed by
        // `teardown_device` before `V3D_DEVICE_PTR` is cleared; created before
        // it is published, so a failure here leaves it unset. A failure fails
        // probe, as upstream's.
        // SAFETY: `dev_raw` is this probe's live platform device (see above).
        let rc_sysfs = unsafe { pigra_v3d_sysfs_init(dev_raw) };
        if rc_sysfs != 0 {
            dev_err!(dev, "pigra-v3d: gpu_stats sysfs init failed: {}\n", rc_sysfs);
            return Err(Error::from_errno(rc_sysfs));
        }
        V3D_DEVICE_PTR.store(dev_raw, Ordering::Release);

        // Allocate the shmem-import IOVA side-table. The teardown takes it
        // before it clears V3D_PT_CPU_PTR, while the page table is alive.
        let iova_table_pinned: Pin<KBox<Mutex<KVec<(usize, u32, u32)>>>> =
            KBox::pin_init(new_mutex!(KVec::new(), "pigra_v3d_iova_table"), GFP_KERNEL)?;
        let iova_table_box: KBox<Mutex<KVec<(usize, u32, u32)>>> =
            unsafe { Pin::into_inner_unchecked(iova_table_pinned) };
        let raw_iova_table: *mut Mutex<KVec<(usize, u32, u32)>> =
            KBox::into_raw(iova_table_box);
        let prev_iova_table = V3D_BO_IOVA_TABLE.swap(raw_iova_table, Ordering::AcqRel);
        if !prev_iova_table.is_null() {
            drop(unsafe { KBox::from_raw(prev_iova_table) });
        }

        // Allocate the cache-maintenance mutex. `KBox::pin_init` heap-pins the
        // inner `Mutex<()>`; its address is stable for the lifetime of the
        // allocation.
        let cache_lock_pinned: Pin<KBox<Mutex<()>>> =
            KBox::pin_init(new_mutex!((), "pigra_v3d_cache"), GFP_KERNEL)?;
        // SAFETY: the wrapped `Mutex<()>` is not moved out; the raw pointer
        // keeps pointing at the same heap allocation; the teardown reconstructs
        // it via `KBox::from_raw`.
        let cache_lock_box: KBox<Mutex<()>> =
            unsafe { Pin::into_inner_unchecked(cache_lock_pinned) };
        let raw_cache: *mut Mutex<()> = KBox::into_raw(cache_lock_box);
        let prev_cache = V3D_CACHE_LOCK.swap(raw_cache, Ordering::AcqRel);
        // SAFETY: as for the SMS Devres above.
        if !prev_cache.is_null() {
            drop(unsafe { KBox::from_raw(prev_cache) });
        }

        // The six schedulers and the reset queue of upstream `v3d_sched_init`
        // (v3d_sched.c:849-891, from `v3d_gem_init`, v3d_drv.c:384, before
        // `drm_dev_register` :442). A failure fails the probe as upstream's
        // does; after a later failure `ProbeUnwind`'s teardown finalises them
        // (`pigra_v3d_sched_unbind`). The bind's reference on the device keeps
        // the bind's drmm state, with the schedulers in it as upstream's
        // queue[], alive although `drm_unreg` is dropped first.
        // SAFETY: `drm_dev_raw` is `drm_unreg`'s embedded `drm_device`, alive and
        // not yet registered; the shim allocates the bind's state with drmm on it.
        let rc_sched = unsafe { crate::drm::pigra_v3d_sched_init(drm_dev_raw.cast()) };
        if rc_sched != 0 {
            dev_err!(dev, "pigra-v3d: drm_sched init failed: {}\n", rc_sched);
            return Err(Error::from_errno(rc_sched));
        }

        // The perfmon table and state, published before the overflow work. The
        // teardown reclaims them after its final runtime suspend (whose
        // callback reads the state, `crate::perfmon::suspend`) and after the
        // overflow work, so no IRQ, run, ioctl or PM callback can still reach
        // them. Neither holds a Devres. A perfmon that
        // outlives the table (a job's or the global's reference) is freed by
        // its last holder; its count goes to the bind's drmm state.
        let perfmons_pinned: Pin<KBox<Mutex<KVec<crate::driver::PerfmonEntry>>>> =
            KBox::pin_init(new_mutex!(KVec::new(), "pigra_v3d_perfmons"), GFP_KERNEL)?;
        // SAFETY: as the cache lock: the wrapped Mutex is not moved; the raw
        // pointer keeps addressing the same heap allocation and the teardown
        // reconstructs the box via KBox::from_raw.
        let perfmons_box: KBox<Mutex<KVec<crate::driver::PerfmonEntry>>> =
            unsafe { Pin::into_inner_unchecked(perfmons_pinned) };
        let raw_perfmons: *mut Mutex<KVec<crate::driver::PerfmonEntry>> =
            KBox::into_raw(perfmons_box);
        let prev_perfmons = V3D_PERFMONS.swap(raw_perfmons, Ordering::AcqRel);
        if !prev_perfmons.is_null() {
            // SAFETY: as for the SMS Devres above.
            drop(unsafe { KBox::from_raw(prev_perfmons) });
        }
        // The perfmon state lock (`spin_lock_init(&v3d->perfmon_state.lock)`,
        // 7.4 v3d_gem.c:322), with no active perfmon and no global.
        let state_pinned: Pin<KBox<SpinLockIrq<crate::perfmon::PerfmonState>>> = KBox::pin_init(
            new_spinlock_irq!(crate::perfmon::PerfmonState::new(), "pigra_v3d_perfmon_state"),
            GFP_KERNEL,
        )?;
        // SAFETY: as the table above: never moved; reclaimed with
        // `KBox::from_raw` by `teardown_device`.
        let raw_state = KBox::into_raw(unsafe { Pin::into_inner_unchecked(state_pinned) });
        let prev_state = V3D_PERFMON_STATE.swap(raw_state, Ordering::AcqRel);
        if !prev_state.is_null() {
            // SAFETY: as for the SMS Devres above.
            drop(unsafe { KBox::from_raw(prev_state) });
        }
        // Ids restart per bind.
        PERFMON_NEXT_ID.store(1, Ordering::Release);

        // Publish the overflow work last; the teardown takes it first
        // (`cancel_work_sync` before the banks and the device pointer go).
        let overflow_for_static: KBox<Arc<crate::overflow::OverflowWork>> =
            KBox::new(overflow, GFP_KERNEL)?;
        let raw_o = KBox::into_raw(overflow_for_static);
        let prev_o = V3D_OVERFLOW_WORK.swap(raw_o, Ordering::AcqRel);
        // SAFETY: as for the SMS Devres above.
        if !prev_o.is_null() {
            drop(unsafe { KBox::from_raw(prev_o) });
        }

        // `/sys/kernel/debug/pigra_v3d/counters`, once every static its read
        // reaches is published (the overflow work just above, for `OOM_POOL`).
        // Bound after `unwind`, so a failure below drops it (removing the
        // file, waiting out a read) before `ProbeUnwind`'s teardown frees what
        // a read reaches; the unbind drops it first too
        // (`PigraV3dBind::counters_debugfs`). The directory and the file
        // cannot fail (the kernel's Rust API keeps a debugfs error dentry and
        // removes it as a no-op); the box can.
        let counters_debugfs: Pin<KBox<kernel::debugfs::Scope<()>>> = KBox::pin_init(
            kernel::debugfs::Scope::dir((), c_str!("pigra_v3d"), |data, dir| {
                dir.read_callback_file(c_str!("counters"), data, &counters_callback);
            }),
            GFP_KERNEL,
        )?;

        if PROBE_INJECT_FAIL_BEFORE_PM_PUT {
            dev_err!(dev, "pigra-v3d: probe failure injected (PROBE_INJECT_FAIL_BEFORE_PM_PUT)\n");
            return Err(ENODEV);
        }

        // Expose the device to userspace last, as upstream does:
        // `drm_dev_register` (v3d_drv.c:442) follows IRQs (:371), GEM/queue
        // init (:384) and pm_runtime get (:392); after it upstream has one
        // fallible step, sysfs (:446), which ran above. Every statement
        // after this one is infallible (four pm_runtime calls whose return
        // upstream ignores too, :423-424/:450-451; `forget`; `Ok`), so no
        // `ProbeUnwind` can run `teardown_device` while an fd is open.
        // If this call itself fails, nothing stays registered:
        // `drm_dev_register` undoes its own minors before returning the error
        // (7.4 `drm_drv.c:1137-1150`), and `register` puts its reference.
        // Open the live gate for this device before any fd can exist on it. A
        // failure below leaves no fd behind (the device never reached
        // userspace) and the `ProbeUnwind` teardown closes the gate again.
        // SAFETY: `drm_dev_raw` is `drm_unreg`'s embedded `drm_device`, alive
        // here; the shim only stores the pointer for comparison.
        unsafe { crate::drm::pigra_v3d_live_revive(drm_dev_raw) };
        let drm_reg = crate::drm::V3dDrmRegistration::register(drm_unreg)?;
        dev_verbose!(dev, "pigra-v3d: DRM render node registered\n");

        // Configure autosuspend and release the initial usage count, upstream
        // 7.4 v3d_drv.c:439-440, :450-451. After this V3D autosuspends after
        // `V3D_AUTOSUSPEND_DELAY_MS` of idle, and genpd powers the domain down
        // (bcm2835-power).
        // SAFETY: `dev_raw_pm` is this probe's live device.
        unsafe {
            pigra_v3d_pm_runtime_set_autosuspend_delay(dev_raw_pm, V3D_AUTOSUSPEND_DELAY_MS);
            pigra_v3d_pm_runtime_use_autosuspend(dev_raw_pm);
            pigra_v3d_pm_runtime_mark_last_busy(dev_raw_pm);
            pigra_v3d_pm_runtime_put_autosuspend(dev_raw_pm);
        }
        // Nothing below can fail: disarm the unwind. From now on `PinnedDrop`
        // owns the release (`teardown_device`, which also reclaims `V3D_CLK`),
        // and the bind's fields own the page table and the scratch page.
        let ProbeUnwindTables { unwind, scratch, pt } = unwind;
        core::mem::forget(unwind);
        dev_verbose!(dev, "pigra-v3d: pm_runtime autosuspend armed ({} ms)\n", V3D_AUTOSUSPEND_DELAY_MS);

        Ok(PigraV3dBind {
            counters_debugfs: Some(counters_debugfs),
            _pt: pt,
            _scratch: scratch,
            _hub_irq: hub_irq,
            _core_irq: core_irq,
            _drm: drm_reg,
        })
    }
}
