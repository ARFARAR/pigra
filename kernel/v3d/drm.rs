// SPDX-License-Identifier: GPL-2.0

//! DRM driver impl for `pigra_v3d`. Registers a DRM render node and exposes
//! upstream's 14 V3D ioctls, in the order of `v3d_drm_ioctls[]`
//! (`v3d_drv.c:252-267`); the table is `IOCTLS_TABLE` below. Five of them:
//!
//! * `DRM_V3D_SUBMIT_CL`: binner+render CL submission, pushed as bin and
//!   render jobs onto their drm_sched schedulers (`sched_shim.c`), whose runs
//!   arm via `submit_cl_arm_bin` / `submit_cl_arm_render`; the FLDONE/FRDONE
//!   IRQ signals each run's hardware fence. Validates BO handles, copies them
//!   from userspace and validates CL address ranges first. CLE addresses are
//!   V3D virtual addresses (IOVA × 4 KiB): the V3D MMU maps them to the BO's
//!   shmem pages, whose PTEs CREATE_BO (or the PRIME import) installed.
//! * `DRM_V3D_GET_PARAM`: reads an identification register live under a
//!   runtime-PM reference, as upstream does, or returns a V3D 7.1 capability
//!   flag.
//! * `DRM_V3D_CREATE_BO`: allocates a shmem GEM object (`drm_gem_shmem_create`,
//!   upstream `v3d_bo_create`, `v3d_bo.c:157`) and inserts its PTEs into the
//!   4 MiB V3D MMU page table. `args.offset` returns the 32-bit V3D virtual
//!   address (IOVA << PAGE_SHIFT). `mmap(2)` of the MMAP_BO offset is served by
//!   the shmem helper (`drm_gem_shmem_object_mmap`,
//!   `drm_gem_shmem_helper.c:50`).
//! * `DRM_V3D_WAIT_BO`: waits for every fence on the BO's reservation
//!   (`pigra_v3d_gem_resv_wait`).
//! * `DRM_V3D_MMAP_BO`: returns the DRM mmap offset for a GEM handle.
//!
//! Every BO, own or PRIME-imported, is a `drm_gem_shmem_object` with the shmem
//! helper's funcs. The `DrmIoctlDescriptor` array is constructed manually (not
//! via `declare_drm_ioctls!{}`) because `v3d_drm.h` is not in `uapi_helper.h`.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, Ordering};

use kernel::bindings;
use kernel::c_str;
use kernel::dma::Coherent;
use kernel::drm;
use kernel::drm::gem;
use kernel::prelude::*;
use kernel::sync::{Arc, Mutex};
use kernel::sync::aref::ARef;

use kernel::scatterlist;
use kernel::uaccess::{UserPtr, UserSlice};

use crate::bank::{
    CoreDevres, HubDevres, SmsDevres, V3dInfo, wait_for_100ms, wait_for_100ms_atomic,
};
use crate::mmio_adapter::{KernelBank, PctrBank};
use crate::pigra_asm::MmioBank;

use crate::uapi::DRM_V3D_SUBMIT_CL_FLUSH_CACHE;
use crate::uapi::{
    DrmV3dCreateBo, DrmV3dGetBoOffset, DrmV3dGetParam, DrmV3dMmapBo, DrmV3dSubmitCl,
    DrmV3dSubmitCsd, DrmV3dSubmitTfu, DrmV3dWaitBo, DRM_IOCTL_V3D_CREATE_BO,
    DRM_IOCTL_V3D_GET_BO_OFFSET, DRM_IOCTL_V3D_GET_PARAM, DRM_IOCTL_V3D_MMAP_BO,
    DRM_IOCTL_V3D_SUBMIT_CL, DRM_IOCTL_V3D_SUBMIT_CSD, DRM_IOCTL_V3D_SUBMIT_TFU,
    DRM_IOCTL_V3D_WAIT_BO, DRM_V3D_SUBMIT_EXTENSION,
};
use crate::uapi::{
    DRM_V3D_PARAM_CONTEXT_RESET_COUNTER, DRM_V3D_PARAM_GLOBAL_RESET_COUNTER,
    DRM_V3D_PARAM_MAX_PERF_COUNTERS, DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH,
    DRM_V3D_PARAM_SUPPORTS_CPU_QUEUE, DRM_V3D_PARAM_SUPPORTS_CSD,
    DRM_V3D_PARAM_SUPPORTS_MULTISYNC_EXT, DRM_V3D_PARAM_SUPPORTS_PERFMON,
    DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES, DRM_V3D_PARAM_SUPPORTS_TFU, DRM_V3D_PARAM_V3D_CORE0_IDENT0,
    DRM_V3D_PARAM_V3D_CORE0_IDENT1, DRM_V3D_PARAM_V3D_CORE0_IDENT2, DRM_V3D_PARAM_V3D_HUB_IDENT1,
    DRM_V3D_PARAM_V3D_HUB_IDENT2, DRM_V3D_PARAM_V3D_HUB_IDENT3, DRM_V3D_PARAM_V3D_UIFCFG,
};

unsafe extern "C" {
    /// `drm_gem_shmem_prime_import_sg_table` from
    /// `drivers/gpu/drm/drm_gem_shmem_helper.c:808`. EXPORT_SYMBOL_GPL.
    /// Accepts a non-contiguous sg_table; the caller installs the pages' PTEs
    /// first, so V3D reaches them through its virtual address space.
    fn drm_gem_shmem_prime_import_sg_table(
        dev: *mut bindings::drm_device,
        attach: *mut bindings::dma_buf_attachment,
        sgt: *mut bindings::sg_table,
    ) -> *mut bindings::drm_gem_object;

    /// `drm_gem_shmem_create` from `drm_gem_shmem_helper.c:131`.
    /// EXPORT_SYMBOL_GPL. Allocates a shmem-backed BO (anonymous pages, not
    /// CMA). Returns `struct drm_gem_shmem_object *`, whose first field is
    /// `struct drm_gem_object base`, so it is cast-compatible; an ERR_PTR on
    /// failure.
    ///
    /// Mirrors upstream 7.2 `v3d_bo.c:157`, `drm_gem_shmem_create(dev,
    /// unaligned_size)`. Huge-page backing is behind `drm_gem_get_huge_mnt(dev)`
    /// (`v3d_bo.c:118`, `v3d_gem.c:290`, `v3d_drv.c:122`); this driver never
    /// calls `drm_gem_huge_mnt_create`, so `dev->huge_mnt` is NULL and the
    /// pages are plain anonymous shmem.
    fn drm_gem_shmem_create(
        dev: *mut bindings::drm_device,
        size: usize,
    ) -> *mut bindings::drm_gem_object;

    /// `drm_gem_shmem_get_pages_sgt` from `drm_gem_shmem_helper.c:790`.
    /// EXPORT_SYMBOL_GPL. Pins the shmem pages and returns a long-lived sg_table.
    /// Mirrors v3d_bo.c:114. Returned sg_table lives as long as the BO.
    fn drm_gem_shmem_get_pages_sgt(obj: *mut bindings::drm_gem_object) -> *mut bindings::sg_table;

    /// `drm_gem_dma_resv_wait(file, handle, true, jiffies)`
    /// (kernel/v3d/resv_wait_shim.c), the WAIT_BO ioctl's per-BO fence wait.
    /// Returns 0 on success, -ETIME on timeout, -EINVAL for a bad handle,
    /// -ERESTARTSYS if interrupted.
    fn pigra_v3d_gem_resv_wait(
        file: *mut bindings::drm_file,
        handle: u32,
        timeout_ns: u64,
    ) -> core::ffi::c_long;

    /// `drm_gem_handle_create` from `drm_gem.c:522`. EXPORT_SYMBOL. Bumps
    /// `obj`'s refcount and inserts it into `file_priv`'s handle table.
    /// Returns 0 + writes handle on success, negative errno on failure.
    fn drm_gem_handle_create(
        file_priv: *mut bindings::drm_file,
        obj: *mut bindings::drm_gem_object,
        handlep: *mut u32,
    ) -> core::ffi::c_int;
}

/// Upstream's own line for a flush that timed out, `v3d_mmu_flush_all_locked`
/// (7.2 `v3d_mmu.c:45-68`): `dev_err(v3d->drm.dev, "MMUC flush wait idle
/// failed\n")` (`:54-55`) when the MMUC flush never went idle, else
/// `"MMU TLB clear wait idle failed\n"` (`:64-65`). Printed on every timeout,
/// by every caller of the flush: a BO's PTE insert / remove and the binner OOM
/// work's second flush (`v3d_irq.c:79`) ([`flush_tlb_best_effort`]), a GPU
/// reset's and a resume's `v3d_mmu_set_page_table` (`v3d_mmu.c:101`,
/// [`reprogram_mmu_after_reset_logged`]).
///
/// The mirror names the wait that expired (`crates/pigra-v3d-mmu/src/flush.rs`:
/// `MmucFlushTimeout` = the MMUC wait, `v3d_mmu.c:52-53`; `TlbClearTimeout` =
/// the TLB-clear wait, `:62-63`), so no register is read back to tell them
/// apart. `flush_all` returns no other error; any other is printed as a line
/// of this driver rather than dropped.
pub(crate) fn log_mmu_flush_timeout(dev: &kernel::device::Device, e: crate::v3d_mmu::MmuError) {
    use crate::v3d_mmu::MmuError;
    match e {
        MmuError::MmucFlushTimeout => dev_err!(dev, "MMUC flush wait idle failed\n"),
        MmuError::TlbClearTimeout => dev_err!(dev, "MMU TLB clear wait idle failed\n"),
        other => dev_err!(dev, "pigra-v3d: MMU flush failed: {:?}\n", other),
    }
}

/// Best-effort TLB flush after a PTE write or rollback. Sleeps while it waits,
/// as upstream's: only from process context with no spinlock held, else
/// [`flush_tlb_atomic`]. Logs on failure but does not propagate: a stale TLB
/// entry produces a V3D page fault on first access, not a silent wrong result.
///
/// This is the mirror of upstream's outer `v3d_mmu_flush_all` (7.2
/// `v3d_mmu.c:70-82`), not of the `_locked` inner form: the outer one opens
/// with `/* Flush the PTs only if we're already awake */` +
/// `if (!pm_runtime_get_if_active(v3d->drm.dev)) return 0;` (`v3d_mmu.c:73-75`)
/// and closes with `v3d_pm_runtime_put(v3d)` (`:80`). The `_locked` form
/// documents in its own comment that "the caller must already know that V3D is
/// reachable" (`v3d_mmu.c:41-43`) and is used only from the runtime-resume path
/// and from `v3d_mmu_set_page_table` (`:101`).
///
/// No caller holds a pm reference of its own (CREATE_BO, PRIME import, the
/// BO-free paths), and in a power-gated `GRAFX_V3D` domain every read returns
/// 0: both of `flush_all`'s poll loops would see their FLUSHING / TLB_CLEARING
/// bit clear and report success without a flush. A suspended device is skipped
/// instead: a powered-off TLB holds nothing to invalidate, and the resume path
/// rewrites the page table ([`reprogram_mmu_after_reset_logged`], upstream
/// `v3d_power.c:94`).
pub(crate) fn flush_tlb_best_effort() {
    flush_tlb(wait_for_100ms)
}

/// [`flush_tlb_best_effort`] under a spinlock: the binner OOM attach
/// (`crate::overflow::OomAttach::attach`), whose two waits spin, each for the
/// same 100 ms at most.
pub(crate) fn flush_tlb_atomic() {
    flush_tlb(wait_for_100ms_atomic)
}

/// The body of the two flushes above; `wait_for` is their only difference.
fn flush_tlb(wait_for: impl FnMut(&mut dyn FnMut() -> bool) -> bool) {
    let dev_ptr = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    if dev_ptr.is_null() {
        // Before probe published it nothing is mapped through the MMU, and probe's own
        // `set_page_table` issues the unconditional `_locked` flush itself.
        return;
    }
    // SAFETY: `V3D_DEVICE_PTR` is the raw `*mut bindings::device` published by
    // probe; valid until the teardown clears it, which follows every ioctl,
    // GEM free and job of the bind.
    //
    // Return convention of the shim (`pm_runtime_get_if_active`,
    // `drivers/base/power/runtime.c:1228-1249`): 1 = ref taken, 0 = not active
    // and no ref taken, -EINVAL = runtime PM disabled (also no ref). Upstream
    // tests `!ret`, i.e. only the 0 case skips (`v3d_mmu.c:75`); the same test
    // here and in the perfmon guard (`crate::perfmon::pm_if_active`).
    if unsafe { crate::driver::pigra_v3d_pm_runtime_get_if_active(dev_ptr) } == 0 {
        V3D_TLB_FLUSH_SKIPPED_SUSPENDED.fetch_add(1, Ordering::Relaxed);
        return;
    }
    // Releases the ref on every path below, upstream `v3d_pm_runtime_put`
    // (`v3d_mmu.c:80`).
    let _pm_guard = PmRuntimeGuard { dev_ptr };

    let raw_h = crate::driver::V3D_HUB_DEVRES.load(Ordering::Acquire);
    if raw_h.is_null() {
        return;
    }
    // SAFETY: the teardown clears and frees this static only when none of the
    // callers named above is left.
    let hub_arc: &Arc<HubDevres> = unsafe { &*raw_h };
    // SAFETY: `dev_ptr` is non-null (checked above) and valid for the
    // bound-device lifetime (`V3D_DEVICE_PTR`'s contract).
    let dev: &kernel::device::Device = unsafe { kernel::device::Device::from_raw(dev_ptr) };
    // SAFETY: the same contract: the device stays bound until the teardown has
    // waited out every caller of this function. `access` takes no RCU read
    // lock, under which the wait could not sleep.
    let bound = unsafe { dev.as_bound() };
    if let Ok(hub_acc) = hub_arc.access(bound) {
        let hub_bank = KernelBank::new(&*hub_acc);
        if let Err(e) = crate::v3d_mmu::flush::flush_all(&hub_bank, wait_for) {
            // `MmucFlushTimeout` / `TlbClearTimeout` = one of the two waits
            // never saw its bit clear. Upstream logs every one, twice:
            // `v3d_mmu_flush_all_locked`'s own line
            // ([`log_mmu_flush_timeout`]) and its callers'
            // `drm_err(&v3d->drm, "MMU flush timeout\n")` at the tail of
            // `v3d_mmu_insert_ptes` / `v3d_mmu_remove_ptes` (`v3d_mmu.c:148-149`,
            // `:161-162`). This function's callers are those two (BO create,
            // PRIME import / BO free) and the binner OOM work's second flush
            // (`v3d_irq.c:79`, `overflow.rs` `OomAttach::attach`), whose result
            // upstream ignores: there upstream prints only the first line, this
            // function both. They have no error channel here, so the counter
            // also carries the multiplicity: field `V3D_TLB_FLUSH_TIMEOUT` on
            // the `submit_cl[#N]` line of the `counters` debugfs file.
            V3D_TLB_FLUSH_TIMEOUT.fetch_add(1, Ordering::Relaxed);
            log_mmu_flush_timeout(dev, e);
            dev_err!(dev, "[drm] *ERROR* MMU flush timeout\n");
        }
        V3D_TLB_FLUSH_DONE.fetch_add(1, Ordering::Relaxed);
    }
}

/// PRIME import via `drm_gem_shmem_prime_import_sg_table`. Accepts
/// non-contiguous sg_tables: it installs per-page PTEs into the V3D MMU page
/// table before delegating to the shmem helper, so the V3D CLE can address the
/// imported pages through its virtual address space.
///
/// # Safety
///
/// Caller is drm core inside `drm_gem_prime_import_dev_internal`; `dev`,
/// `attach`, `sgt` are valid for the call duration. Same contract as the
/// upstream helper.
unsafe extern "C" fn pigra_v3d_prime_import_sg_table(
    dev: *mut bindings::drm_device,
    attach: *mut bindings::dma_buf_attachment,
    sgt: *mut bindings::sg_table,
) -> *mut bindings::drm_gem_object {
    let dmabuf_size: usize = unsafe { (*(*attach).dmabuf).size };
    pr_verbose!(
        "pigra-v3d: shmem prime_import dmabuf_size={}\n",
        dmabuf_size as u64,
    );

    // Compute page count. Reject if it overflows u32 (V3D PT is 1M entries).
    let num_pages_usize = dmabuf_size.div_ceil(4096);
    let num_pages: u32 = match u32::try_from(num_pages_usize) {
        Ok(n) => n,
        Err(_) => {
            pr_verbose!("pigra-v3d: shmem prime_import ERR_PTR(EINVAL) — page count overflow\n");
            return EINVAL.to_ptr::<bindings::drm_gem_object>();
        }
    };

    // Walk the sg_table.
    // SAFETY: `sgt` is valid for the call duration per drm core contract.
    let sgt_ref = unsafe { scatterlist::SGTable::from_raw(sgt) };
    let mut segments: KVec<crate::v3d_mmu::insert::SgSegment> = KVec::new();
    for entry in sgt_ref.iter() {
        let paddr = entry.dma_address() as u64;
        let len = entry.dma_len() as usize;
        if segments
            .push(crate::v3d_mmu::insert::SgSegment { paddr, len }, GFP_KERNEL)
            .is_err()
        {
            pr_verbose!("pigra-v3d: shmem prime_import ERR_PTR(ENOMEM) — segment alloc\n");
            return ENOMEM.to_ptr::<bindings::drm_gem_object>();
        }
    }

    // Allocate the IOVA range as `v3d_bo_create_finish` does for
    // `v3d_prime_import_sg_table` (7.2 `v3d_bo.c:186`, `:118-134`), same
    // alignment rule as CREATE_BO.
    let align_pages = crate::v3d_mmu::iova::bo_align_pages(dmabuf_size, V3D_HUGE_MNT);
    let iova_start = match crate::driver::V3D_IOVA_ALLOC.alloc_aligned(num_pages, align_pages) {
        Ok(v) => v,
        Err(_) => {
            // No hole fits: drm_mm_insert_node_generic's -ENOSPC, returned as is
            // (v3d_bo.c:132-137). The line counts what the pool held.
            let alloc_n = V3D_BO_TOTAL_ALLOC.load(Ordering::Relaxed);
            let free_n = V3D_BO_TOTAL_FREE.load(Ordering::Relaxed);
            let prime_in = V3D_BO_PRIME_IMPORTS.load(Ordering::Relaxed);
            let prime_out = V3D_BO_PRIME_FREES.load(Ordering::Relaxed);
            let live = alloc_n.saturating_sub(free_n) + prime_in.saturating_sub(prime_out);
            pr_verbose!(
                "pigra-v3d: BO ENOSPC (prime_import iova num_pages={}) — alloc={} free={} live={} prime_in={} prime_out={} iova_hwm={} iova_cap={}\n",
                num_pages as u64,
                alloc_n,
                free_n,
                live,
                prime_in,
                prime_out,
                crate::driver::V3D_IOVA_ALLOC.high_water_mark() as u64,
                crate::driver::V3D_IOVA_ALLOC.pool_capacity_pages() as u64,
            );
            return ENOSPC.to_ptr::<bindings::drm_gem_object>();
        }
    };

    // Install PTEs.
    let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
    // SAFETY: `pt_view`'s contract: V3D_PT_CPU_PTR points at the 4 MiB PT,
    // valid between its publication by probe and the teardown, and this import
    // runs inside that window. The view is shared: concurrent imports,
    // CREATE_BOs, frees and the overflow work hold their own (stores to their
    // own IOVA ranges).
    let Some(pt_slice) = (unsafe { crate::driver::pt_view(pt_cpu) }) else {
        crate::driver::iova_free_checked(iova_start, num_pages);
        pr_verbose!("pigra-v3d: shmem prime_import ERR_PTR(ENODEV) — PT not initialised\n");
        return ENODEV.to_ptr::<bindings::drm_gem_object>();
    };
    // On refusal the helper has already removed the partial PTEs and flushed
    // (`v3d_mmu.c:158-162`); only then is the IOVA returned.
    if crate::driver::insert_ptes_checked(
        pt_slice,
        iova_start,
        num_pages,
        segments.iter().copied(),
        true,
    )
    .is_err()
    {
        crate::driver::iova_free_checked(iova_start, num_pages);
        pr_verbose!("pigra-v3d: shmem prime_import ERR_PTR(EINVAL) — insert_ptes\n");
        return EINVAL.to_ptr::<bindings::drm_gem_object>();
    }

    // Best-effort: a missed flush causes a fault on the first V3D access, not a
    // silent wrong result.
    flush_tlb_best_effort();

    // Delegate to upstream shmem helper. On failure roll back PTEs + IOVA.
    let obj = unsafe { drm_gem_shmem_prime_import_sg_table(dev, attach, sgt) };
    // SAFETY: IS_ERR is always safe to call on a raw pointer.
    let is_err = unsafe { bindings::IS_ERR(obj.cast::<core::ffi::c_void>()) };
    if is_err || obj.is_null() {
        // Upstream order (`v3d_free_object`, `v3d_bo.c:49`, then `:57`):
        // `v3d_mmu_remove_ptes` = zero + flush (`v3d_mmu.c:158-162`) before
        // the range goes back to the allocator, so no concurrent CREATE_BO /
        // import can be handed this IOVA while the TLB still maps it.
        crate::driver::remove_ptes_checked(pt_slice, iova_start, num_pages);
        flush_tlb_best_effort();
        crate::driver::iova_free_checked(iova_start, num_pages);
        if obj.is_null() {
            pr_verbose!("pigra-v3d: shmem prime_import NULL from upstream\n");
        } else {
            // SAFETY: IS_ERR returned true; PTR_ERR is defined for ERR_PTR values.
            let e = unsafe { bindings::PTR_ERR(obj.cast::<core::ffi::c_void>()) };
            pr_verbose!(
                "pigra-v3d: shmem prime_import ERR_PTR({}) from upstream\n",
                (-e) as u64
            );
        }
        return obj;
    }

    // Patch the imported object's funcs so the .free hook releases the V3D MMU
    // range when the GEM refcount hits zero.
    // SAFETY: `obj` is non-null, non-ERR, freshly returned by
    // drm_gem_shmem_prime_import_sg_table; its funcs is valid for read.
    unsafe { ensure_import_funcs_patched(obj) };

    // Register the IOVA in the side-table, so resolve_bo_addr_size can find it
    // and pigra_v3d_imported_gem_free can look up the range to unmap and free.
    // Losing the record would leak the IOVA range and leave its PTEs live until
    // the module is unloaded, so a failed record is a failed import: unwind and
    // return `ERR_PTR(-ENOMEM)`.
    //
    // Unwind order = reverse of the install, matching upstream's two halves:
    // `v3d_free_object` releases the MMU range before the DRM-MM node
    // (`v3d_bo.c:49` `v3d_mmu_remove_ptes`, then `:57` `drm_mm_remove_node`),
    // and `v3d_prime_import_sg_table` drops the imported object and returns
    // `ERR_PTR(ret)` when its post-import finish step fails
    // (`v3d_bo.c:187-190`).
    let record_ok = {
        let raw_table = crate::driver::V3D_BO_IOVA_TABLE.load(Ordering::Acquire);
        if raw_table.is_null() {
            false
        } else {
            // SAFETY: the import runs inside an ioctl admitted by the live
            // gate; the teardown frees the table only after those ended.
            let table_mutex: &Mutex<KVec<(usize, u32, u32)>> = unsafe { &*raw_table };
            let mut guard = table_mutex.lock();
            let pushed = guard
                .push((obj as usize, iova_start, num_pages), GFP_KERNEL)
                .is_ok();
            if pushed {
                // An import is a v3d BO for `bo_stats` too:
                // upstream counts it in `v3d_bo_create_finish` (v3d_bo.c:139-143),
                // which `v3d_prime_import_sg_table` calls (:186). Counted iff
                // recorded, so the free hook's matching sub is exact.
                // SAFETY: plain counter update under the shim's own mutex.
                unsafe { pigra_v3d_bo_stats_add(num_pages) };
            }
            pushed
        }
    };
    if !record_ok {
        V3D_BO_IOVA_TABLE_FULL.fetch_add(1, Ordering::Relaxed);
        crate::driver::remove_ptes_checked(pt_slice, iova_start, num_pages);
        flush_tlb_best_effort();
        crate::driver::iova_free_checked(iova_start, num_pages);
        // Disown the attachment's sg_table before dropping the object
        // (deviation DEV-4: upstream `v3d_bo.c:188` frees it with the table
        // still set).
        //
        // `drm_gem_prime_import_dev` sets `obj->import_attach = attach`
        // (`drm_prime.c:1008`) only after this callback returns non-ERR
        // (`:1002-1015`), while `drm_gem_shmem_prime_import_sg_table` already
        // stored the attachment's table as `shmem->sgt`
        // (`drm_gem_shmem_helper.c:931`). So a `.free` from here reaches
        // `drm_gem_shmem_release` with `drm_gem_is_imported(obj) == false`
        // (`drm_gem_shmem_helper.c:196`) and takes the native branch:
        // `__drm_gem_shmem_free_sgt_locked` dma-unmaps, `sg_free_table`s and
        // `kfree`s a table it does not own (`drm_gem_shmem_helper.c:203-204`,
        // `:174-182`). `drm_gem_prime_import_dev` then unmaps the same table
        // again at its `fail_unmap` label (`drm_prime.c:1013`): a double
        // dma-unmap and a use-after-free of `sgt`.
        //
        // Clearing `sgt` first makes the native branch skip the table
        // (`if (shmem->sgt)`, `drm_gem_shmem_helper.c:203`) and leaves the
        // unmap to `drm_prime`, which is the owner. `shmem->pages` needs no
        // such care: the import path allocates through
        // `__drm_gem_shmem_create(dev, size, /*private=*/true)`
        // (`drm_gem_shmem_helper.c:927`), this driver supplies no
        // `gem_create_object` (`rust/kernel/drm/gem/mod.rs:380`), so the object
        // comes from `kzalloc_obj` (`drm_gem_shmem_helper.c:130`) and `pages`
        // is NULL.
        //
        // SAFETY: `obj` is non-null and non-ERR, and it is the `base` field of
        // a `drm_gem_shmem_object` that sits at offset 0 of that struct
        // (`include/drm/drm_gem_shmem_helper.h:23-27`). Nothing else
        // holds a reference to it yet (no handle has been created) and no
        // other CPU can observe it, so the write is unsynchronised by
        // construction.
        unsafe {
            (*(obj as *mut bindings::drm_gem_shmem_object)).sgt = core::ptr::null_mut();
        }
        // Drops the last reference taken by
        // `drm_gem_shmem_prime_import_sg_table` above, running the patched
        // free hook (which finds no table entry, so it does not double-free
        // the range) and then the shmem helper's own `.free`, upstream
        // `v3d_bo.c:188 drm_gem_shmem_free`.
        // SAFETY: as above; the object is exclusively ours until it is put.
        unsafe { pigra_v3d_drm_gem_object_put(obj) };
        pr_err!(
            "pigra-v3d: shmem prime_import ERR_PTR(ENOMEM) — IOVA side-table push failed; rolled back iova=0x{:x} pages={} dmabuf_size={}\n",
            (iova_start as u64) << 12,
            num_pages,
            dmabuf_size as u64,
        );
        return ENOMEM.to_ptr::<bindings::drm_gem_object>();
    }

    // Counted for the allocation-failure messages.
    V3D_BO_PRIME_IMPORTS.fetch_add(1, Ordering::Relaxed);

    pr_verbose!(
        "pigra-v3d: shmem prime_import OK iova=0x{:x} pages={}\n",
        (iova_start as u64) << 12,
        num_pages,
    );
    obj
}

/// RAII release of a runtime-PM reference the caller already took:
/// `pm_runtime_mark_last_busy` + `pm_runtime_put_autosuspend` on drop, i.e.
/// upstream's `v3d_pm_runtime_put`. Two of its users take the reference with
/// `pm_runtime_get_if_active`, the TLB flush (`flush_tlb_best_effort`,
/// upstream `v3d_mmu_flush_all`, `v3d_mmu.c:75-80`) and the perfmon stop
/// (`crate::perfmon`, 7.4 `v3d_perfmon.c:286`, `:303`, `:322`), and GET_PARAM's
/// register read with `pm_runtime_resume_and_get` (`get_param_reg`, 7.4
/// `v3d_drv.c:83-94`), so every early return of theirs gives the reference back.
/// (Jobs take and drop theirs in the scheduler shim, as upstream's
/// `v3d_submit_add_job` / `v3d_job_free`.)
///
/// Construct only after the reference was taken, never from a null dev_ptr.
pub(crate) struct PmRuntimeGuard {
    pub(crate) dev_ptr: *mut bindings::device,
}

impl Drop for PmRuntimeGuard {
    fn drop(&mut self) {
        // SAFETY: dev_ptr was non-null at acquire (constructor invariant), and
        // the device stays bound while a holder of this guard runs: the
        // teardown waits out every ioctl, GEM free and job first.
        if !self.dev_ptr.is_null() {
            unsafe {
                crate::driver::pigra_v3d_pm_runtime_mark_last_busy(self.dev_ptr);
                crate::driver::pigra_v3d_pm_runtime_put_autosuspend(self.dev_ptr);
            }
        }
    }
}

/// DRM device type alias.
pub(crate) type PigraV3dDevice = drm::Device<PigraV3dDriver>;

/// The V3D platform device as a generic `device::Device`.
///
/// `drm::Device::as_ref` returns the parent bus device,
/// `&T::ParentDevice<Normal>` = `&platform::Device` (7.4
/// `rust/kernel/drm/device.rs:498-508`); one more `as_ref` gives the
/// `&device::Device` (`rust/kernel/platform.rs:549`).
pub(crate) fn parent_dev(drm_dev: &PigraV3dDevice) -> &kernel::device::Device {
    AsRef::<kernel::platform::Device>::as_ref(drm_dev).as_ref()
}

/// Data stored inside the DRM device, accessed by ioctl handlers.
///
/// No `Arc<Devres<IoMem>>` fields here: they would deadlock the unbind. The
/// last `drm_dev_put` can run inside the devres release of the parent device;
/// it drops this data, and the drop of the last `Arc<Devres>` waits for a
/// completion that only a later entry of the same devres batch can signal, so
/// rmmod sleeps for ever. Live MMIO access goes through the module statics of
/// `driver.rs` (`crate::driver::V3D_CORE_DEVRES`).
///
/// `#[pin_data]` is required because `probe()` constructs this via
/// `try_pin_init!{}`, which expands to `Self::__pin_data()`.
#[pin_data]
pub(crate) struct PigraV3dData {
    pub(crate) info: V3dInfo,
}

/// The `drm::Driver::Object` data type: required by the trait, never
/// constructed.
///
/// Every v3d BO is a `drm_gem_shmem_object`: own BOs from
/// `drm_gem_shmem_create` (`create_bo`, as upstream `v3d_bo_create`,
/// `v3d_bo.c:157`) and imports from `drm_gem_shmem_prime_import_sg_table`.
/// Nothing calls `gem::Object::<Self>::new`, and no code path may cast a live
/// BO to `gem::Object<Self>`. The trait demands this type,
/// `DriverObject::new` below and `PigraV3dDriver::Object`. The kernel has a
/// typed shmem object
/// (`rust/kernel/drm/gem/shmem.rs`), but it is gated on the hidden
/// `CONFIG_RUST_DRM_GEM_SHMEM_HELPER` (`drivers/gpu/drm/Kconfig:278`), which
/// only a selecting in-tree driver turns on, so it is not relied on here.
///
/// Zero-sized, so `Sync + Send` (`gem/mod.rs:88`) hold without an
/// `unsafe impl`.
pub(crate) struct PigraV3dGemObject;

impl gem::DriverObject for PigraV3dGemObject {
    type Driver = PigraV3dDriver;

    // The PRIME import callback lives in the sealed `AllocImpl::ALLOC_OPS`,
    // which is `None` for `gem::Object<T>`, so
    // `pigra_v3d_prime_import_sg_table` is installed into the writable
    // `drm_driver` copy (`pigra_v3d_install_writable_driver`).

    /// No per-object construction arguments.
    type Args = ();

    /// Only `gem::Object::new` calls this (7.2 `rust/kernel/drm/gem/mod.rs:
    /// 284-292`), and nothing in this driver calls that: BOs are created by
    /// the shmem helper (see the type doc). Fails loudly instead of building
    /// a second, unaccounted BO pipeline. `Result<T, E>` is itself a
    /// `PinInit<T, E>` (`rust/pin-init/src/lib.rs:1397`).
    fn new(
        _dev: &drm::Device<PigraV3dDriver>,
        _size: usize,
        _args: Self::Args,
    ) -> impl PinInit<Self, Error> {
        pr_err!("pigra-v3d: gem::Object::new reached — every v3d BO is shmem-backed\n");
        Err::<Self, Error>(ENODEV)
    }
}

/// Per-drm-file state.
///
/// Tracks the perfmon ids created via this fd so `PERFMON_DESTROY` /
/// `_GET_VALUES` can reject foreign-fd requests, and so close-time cleanup
/// can free them if the process exited without an explicit DESTROY.
/// `DriverFile` has no `close` hook, but the `Pin<KBox<Self>>` returned from
/// `open` is dropped in the postclose path (`rust/kernel/drm/file.rs`: the
/// KBox pointer is stored in `drm_file.driver_priv`). The `Drop` impl runs
/// there and deletes every perfmon in `owned_perfmon_ids`
/// (`crate::perfmon::close_file`, 7.4 `v3d_perfmon_close_file`).
#[pin_data(PinnedDrop)]
pub(crate) struct PigraV3dFile {
    /// Owned perfmon ids, in creation order. Populated by PERFMON_CREATE,
    /// entries removed by PERFMON_DESTROY. An fd has only a few.
    #[pin]
    pub(crate) owned_perfmon_ids: kernel::sync::Mutex<KVec<u32>>,
    /// This fd's per-queue `v3d_stats` (upstream `v3d_priv->stats[]`,
    /// allocated in `v3d_open`, v3d_drv.c:152-157), read by
    /// `pigra_v3d_show_fdinfo` and cloned into every job this fd submits.
    /// Also carries the fd's guilty-reset counter that
    /// `DRM_V3D_PARAM_CONTEXT_RESET_COUNTER` returns (upstream's
    /// per-fd-per-queue `reset_counter`, v3d_drv.h:61, v3d_drv.c:127-131).
    client_stats: ClientStats,
    /// This fd's scheduler entities, one per queue (`FileSched`).
    sched: FileSched,
    /// Address of the `drm_device` this fd was opened on, for
    /// `LiveSection::enter` in the drop below: an fd of an earlier bind
    /// must not touch the current bind's statics. An address, not a pointer:
    /// only ever compared, never dereferenced.
    dev: usize,
}

impl drm::file::DriverFile for PigraV3dFile {
    type Driver = PigraV3dDriver;

    fn open(dev: &PigraV3dDevice) -> Result<Pin<KBox<Self>>> {
        // Upstream `v3d_open` fails the open with ENOMEM (v3d_drv.c:153-157).
        let client_stats = ClientStats::alloc()?;
        // `drm::Device` is `#[repr(C)]` with the `drm_device` first
        // (rust/kernel/drm/device.rs:283-288), the same cast probe makes.
        let drm = core::ptr::from_ref(dev).cast::<bindings::drm_device>().cast_mut();
        // Upstream `v3d_open` fails the open if an entity cannot be made
        // (v3d_drv.c:159-164); ours also refuses an open racing the unbind.
        let sched = FileSched::open(drm)?;
        let dev = drm as usize;
        KBox::try_pin_init(
            try_pin_init!(PigraV3dFile {
                owned_perfmon_ids <- kernel::new_mutex!(KVec::new(), "pigra_v3d_file_perfmons"),
                client_stats,
                sched,
                dev,
            }),
            GFP_KERNEL,
        )
    }
}

// Close-time cleanup for perfmons owned by this file: upstream
// `v3d_perfmon_close_file` deletes each (7.4 `v3d_perfmon.c:399-408`,
// `:378-397`): an active one is stopped without a capture (the counter file
// disarmed when the block is powered, only `active` dropped when it is
// suspended, `:321-323`) under the perfmon state lock; the global's reference
// is dropped if it is one of them; the table's references go last.
//
// Plain `//` comments, not rustdoc: the `#[pinned_drop]` proc-macro asserts
// that the first token of the annotated item is `impl`, and a doc comment
// desugars to a leading `#[doc]` attribute.
#[pinned_drop]
impl PinnedDrop for PigraV3dFile {
    fn drop(self: Pin<&mut Self>) {
        // The scheduler entities first, ahead of the perfmons, as
        // `v3d_postclose` destroys its entities before anything else
        // (v3d_drv.c:189-194: entity destroy, then stats put, then perfmons).
        self.sched.close();
        // Snapshot owned ids under the file-local mutex; then take the
        // device-scoped registry lock separately to avoid nesting.
        let ids: KVec<u32> = {
            let mut owned = self.owned_perfmon_ids.lock();
            let take: KVec<u32> = core::mem::replace(&mut *owned, KVec::new());
            take
        };
        if ids.is_empty() {
            return;
        }
        // Touch the registry only while this fd's device is the bound one. If
        // refused, `teardown_device` has freed (or is about to
        // free, after this section could have run) the registry with every
        // id in it, or a later bind owns a registry these ids never were in.
        let Some(_live) = LiveSection::enter(self.dev as *const bindings::drm_device) else {
            return;
        };
        // `v3d_perfmon_close_file` (7.4 v3d_perfmon.c:399-408).
        crate::perfmon::close_file(&ids);
    }
}

// ---------------------------------------------------------------------------
// GEM funcs patching. Every BO, own (`drm_gem_shmem_create`) or PRIME-imported
// (`drm_gem_shmem_prime_import_sg_table`), carries the shmem helper's
// `drm_gem_shmem_funcs` (7.2 `drm_gem_shmem_helper.c:42-52`, installed at
// `:61`), whose `.mmap`/`.vm_ops` are already correct (`:50-51`). The only
// override is `.free`, in a copy of that table made by
// `ensure_import_funcs_patched` (single-writer CAS into
// `PIGRA_V3D_IMPORT_FUNCS_CELL`).
// ---------------------------------------------------------------------------

/// Newtype wrapper around `UnsafeCell<MaybeUninit<drm_gem_object_funcs>>` so
/// we can implement `Sync` without an orphan impl.  Written exactly once
/// under `IMPORT_FUNCS_PATCHED` CAS, then read-only for the module lifetime.
struct FuncsCell(UnsafeCell<MaybeUninit<bindings::drm_gem_object_funcs>>);

// SAFETY: Written exactly once under the CAS guard in
// `ensure_import_funcs_patched`, before any concurrent reader can see a
// non-null IMPORT_FUNCS_PTR.  Afterwards the
// cell is strictly read-only for the module lifetime.
unsafe impl Sync for FuncsCell {}

/// BO counts printed when an IOVA allocation fails: what the pool held.
static V3D_BO_TOTAL_ALLOC: AtomicU64 = AtomicU64::new(0);
static V3D_BO_TOTAL_FREE: AtomicU64 = AtomicU64::new(0);
static V3D_BO_PRIME_IMPORTS: AtomicU64 = AtomicU64::new(0);
static V3D_BO_PRIME_FREES: AtomicU64 = AtomicU64::new(0);

/// Upstream's `drm_gem_get_huge_mnt(obj->dev) != NULL`, the input of the BO
/// alignment ladder in `v3d_bo_create_finish` (7.2 `v3d_bo.c:118-125`, mirrored
/// by `v3d_mmu::iova::bo_align_pages`). `false` because this driver never
/// calls `drm_gem_huge_mnt_create` (`v3d_huge_mnt_init`, `v3d_gem.c:283-298`,
/// needs `CONFIG_TRANSPARENT_HUGEPAGE`); upstream on a kernel without it
/// aligns every BO to 4 KiB too. Same fact
/// `DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES = 0` reports (`v3d_drv.c:122`).
const V3D_HUGE_MNT: bool = false;

/// Storage cell for the patched funcs table.
///
/// Own BOs (`drm_gem_shmem_create`) and PRIME imports
/// (`drm_gem_shmem_prime_import_sg_table`) both arrive with the shmem helper's
/// funcs table installed; this one patched copy (only `.free` replaced) serves
/// both.
static PIGRA_V3D_IMPORT_FUNCS_CELL: FuncsCell = FuncsCell(UnsafeCell::new(MaybeUninit::uninit()));

/// Published pointer into `PIGRA_V3D_IMPORT_FUNCS_CELL`. Null = not yet patched.
static IMPORT_FUNCS_PTR: AtomicPtr<bindings::drm_gem_object_funcs> =
    AtomicPtr::new(core::ptr::null_mut());

/// CAS guard for `IMPORT_FUNCS_PTR` single-writer init.
static IMPORT_FUNCS_PATCHED: AtomicBool = AtomicBool::new(false);

/// Saved shmem-helper-default `.free` for imported BOs. Captured the first
/// time `ensure_import_funcs_patched` runs; our import-free hook chains to it
/// after releasing the V3D MMU range.
static PIGRA_V3D_ORIG_IMPORTED_FREE: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

/// Local mirror of `struct drm_gem_dma_object` from
/// 7.2 `include/drm/drm_gem_dma_helper.h:21-30`.
///
/// `<drm/drm_gem_dma_helper.h>` is not in `bindings_helper.h`, so this
/// repr(C) shadow is needed to access `dma_addr` of a BO imported via the
/// DMA-helper path (fallback in `bo_addr_size`). The layout must match: base
/// at offset 0, then `dma_addr_t`. sgt/vaddr/map_noncoherent are not read.
#[repr(C)]
struct DrmGemDmaObject {
    base: bindings::drm_gem_object,
    dma_addr: bindings::dma_addr_t,
    sgt: *mut bindings::sg_table,
    vaddr: *mut core::ffi::c_void,
    map_noncoherent: bool,
}

/// `drm_gem_object_put` (static inline in drm_gem.h) and the other GEM helpers
/// of the C shim `kernel/v3d/prime_shim.c`. `pigra_v3d_shmem_set_map_wc` marks
/// a fresh shmem BO as write-combining (upstream v3d_bo.c:96): without it
/// userspace's CPU writes stay in the CPU cache and V3D reads stale data.
unsafe extern "C" {
    fn pigra_v3d_drm_gem_object_put(obj: *mut bindings::drm_gem_object);
    fn pigra_v3d_drm_gem_object_get(obj: *mut bindings::drm_gem_object);
    fn pigra_v3d_shmem_set_map_wc(obj: *mut bindings::drm_gem_object);
    /// `shmem->pages_mark_dirty_on_put = true`, 7.2 `v3d_bo.c:60-61`.
    fn pigra_v3d_shmem_set_pages_mark_dirty_on_put(obj: *mut bindings::drm_gem_object);
    /// `.status` hook, `v3d_gem_status` (7.2 `v3d_bo.c:26-35`).
    fn pigra_v3d_gem_status(obj: *mut bindings::drm_gem_object) -> bindings::drm_gem_object_status;
}

// ---------------------------------------------------------------------------
// drm_syncobj FFI shim, kernel/v3d/syncobj_shim.c.
//
// The kernel's Rust API has no `drm_syncobj_*`, so the DRM_V3D_EXT_ID_
// MULTI_SYNC out-sync path resolves and installs fences via a small C shim
// mirroring upstream v3d_get_multisync_post_deps (v3d_submit.c:608-613). No
// job runs inside its ioctl: out-syncs take the job's finished fence
// (`attach_fence`), and so do TIMESTAMP_QUERY's per-query syncs
// (v3d_sched.c:459-460).
// ---------------------------------------------------------------------------
unsafe extern "C" {
    /// Resolve a userspace syncobj handle (in `file`'s handle table) to a
    /// kernel `drm_syncobj *`, refcount bumped. Returns NULL on invalid handle.
    fn pigra_v3d_syncobj_get(
        file: *mut bindings::drm_file,
        handle: core::ffi::c_uint,
    ) -> *mut core::ffi::c_void;

    /// Drop the reference obtained via `pigra_v3d_syncobj_get` without
    /// signalling: error paths after resolve.
    fn pigra_v3d_syncobj_put_only(sobj: *mut core::ffi::c_void);

    /// Install a `dma_fence` on `sobj` via `drm_syncobj_replace_fence`, then
    /// drop the reference obtained via `pigra_v3d_syncobj_get`. Takes no
    /// ownership of `fence`: the caller's own reference on it is untouched.
    fn pigra_v3d_syncobj_attach_fence_and_put(
        sobj: *mut core::ffi::c_void,
        fence: *mut core::ffi::c_void,
    );

    /// Probe availability of a resolved syncobj's fence without consuming
    /// the reference. Returns 1 iff a fence is attached and signalled.
    /// Mirrors v3d_sched.c:525-526 / :622-623.
    fn pigra_v3d_syncobj_is_signaled(sobj: *mut core::ffi::c_void) -> core::ffi::c_int;

    /// Reset (`drm_syncobj_replace_fence(sobj, NULL)`) and put the reference
    /// obtained via `pigra_v3d_syncobj_get`. Success path for
    /// RESET_TIMESTAMP_QUERY / RESET_PERFORMANCE_QUERY.
    fn pigra_v3d_syncobj_reset_and_put(sobj: *mut core::ffi::c_void);
}

// ---------------------------------------------------------------------------
// shmem vmap FFI shim, kernel/v3d/shmem_shim.c (SUBMIT_CPU path).
// Mirrors upstream `v3d_get_bo_vaddr` / `v3d_put_bo_vaddr` (v3d_bo.c:195-207).
// ---------------------------------------------------------------------------
unsafe extern "C" {
    /// CPU vmap of a shmem BO with `PAGE_KERNEL | writecombine`. Returns NULL
    /// on imported PRIME BOs (no `shmem->pages`) or vmap failure.
    fn pigra_shmem_vmap_pages(obj: *mut bindings::drm_gem_object) -> *mut core::ffi::c_void;
    /// Tolerates NULL. Mirrors `vunmap` (v3d_bo.c:203-207).
    fn pigra_shmem_vunmap_pages(vaddr: *mut core::ffi::c_void);
}

// FFI shim from `kernel/v3d/fence_shim.c`: puts the finished fence that
// `pigra_v3d_submit` hands back. Every job's user-visible fence is its
// scheduler's finished fence (sched_shim.h).
unsafe extern "C" {
    /// Drops one reference (dma_fence_put). Tolerates NULL.
    fn pigra_v3d_fence_put(f: *mut core::ffi::c_void);
}

// FFI shim from `kernel/v3d/stats_shim.c`: per-fd `v3d_stats` and
// upstream's `v3d_show_fdinfo` body. The device-global half and the sysfs
// file are declared in driver.rs.
unsafe extern "C" {
    /// One ref on a fresh per-fd stats set (all six queues), or NULL.
    fn pigra_v3d_file_stats_alloc() -> *mut core::ffi::c_void;
    /// Takes one more ref and returns `fs`. Tolerates NULL.
    fn pigra_v3d_file_stats_get(fs: *mut core::ffi::c_void) -> *mut core::ffi::c_void;
    /// Drops one ref; frees on the last. Tolerates NULL.
    fn pigra_v3d_file_stats_put(fs: *mut core::ffi::c_void);
    /// Per-fd `reset_counter` inc (v3d_sched.c:715) and the
    /// CONTEXT_RESET_COUNTER read (v3d_drv.c:128-131). Tolerate NULL.
    fn pigra_v3d_file_stats_reset_inc(fs: *mut core::ffi::c_void);
    fn pigra_v3d_file_stats_reset_count(fs: *mut core::ffi::c_void) -> u32;
    /// Body of upstream `v3d_show_fdinfo` (v3d_drv.c:212-238).
    fn pigra_v3d_stats_show_fdinfo(
        p: *mut bindings::drm_printer,
        file: *mut bindings::drm_file,
        fs: *mut core::ffi::c_void,
    );
    /// `v3d->bo_stats` add / sub under `bo_lock`
    /// (v3d_bo.c:139-143 / :51-54), in V3D MMU pages.
    fn pigra_v3d_bo_stats_add(pages: u32);
    fn pigra_v3d_bo_stats_sub(pages: u32);
    /// `.debugfs_init`, `v3d_debugfs_init` (v3d_debugfs.c:305-309), `bo_stats` only.
    fn pigra_v3d_debugfs_init(minor: *mut bindings::drm_minor);
}

// FFI shim from `kernel/v3d/sched_shim.c`: the bind's six schedulers and every
// fd's entities. Contract in sched_shim.h. `drm` is a `struct drm_device *`
// passed as `c_void` (a `bindings::drm_device` pointer draws
// `improper_ctypes`).
unsafe extern "C" {
    /// Probe, before the device is registered: 0 or a negative errno.
    pub(crate) fn pigra_v3d_sched_init(drm: *mut core::ffi::c_void) -> core::ffi::c_int;
    /// Teardown, after `pigra_v3d_live_kill` and before the final runtime
    /// suspend: entities, drain, the unbind's reset item, `drm_sched_fini` × 6
    /// (sched_shim.h); a no-op with no bind published.
    fn pigra_v3d_sched_unbind();
    /// Open: the fd's six entities into `*out`; 0, -ENOMEM or -ENODEV.
    fn pigra_v3d_file_sched_open(
        drm: *mut core::ffi::c_void,
        out: *mut *mut core::ffi::c_void,
    ) -> core::ffi::c_int;
    /// Postclose: destroys the entities unless the unbind finished them, frees
    /// the set. Tolerates NULL.
    fn pigra_v3d_file_sched_close(f: *mut core::ffi::c_void);
    /// A job on the fd's entity of `queue` (`SchedJob`) and, after it in the
    /// same allocation, a zeroed `PAYLOAD_ALIGN`-aligned area of
    /// `payload_size` bytes at `*payload`, freed only with the job; 0,
    /// -EINVAL, -ENODEV or -ENOMEM. `file` is a `struct drm_file *` and `bos`
    /// an array of `struct drm_gem_object *`, as `c_void`.
    fn pigra_v3d_job_init(
        f: *mut core::ffi::c_void,
        file: *mut core::ffi::c_void,
        queue: core::ffi::c_uint,
        payload_size: usize,
        fs: *mut core::ffi::c_void,
        out: *mut *mut core::ffi::c_void,
        payload: *mut *mut core::ffi::c_void,
    ) -> core::ffi::c_int;
    /// Syncobj `handle`'s fence as a dependency (handle 0 ignored, any
    /// other failure returned: 7.4); 1 pending, 0, or -errno.
    fn pigra_v3d_job_add_syncobj(
        job: *mut core::ffi::c_void,
        file: *mut core::ffi::c_void,
        handle: u32,
    ) -> core::ffi::c_int;
    /// The job takes one perfmon reference (`perfmon`, from
    /// `crate::perfmon::job_ref`), put by its release; 0, or -EINVAL with
    /// nothing taken.
    fn pigra_v3d_job_attach_perfmon(
        job: *mut core::ffi::c_void,
        perfmon: *mut core::ffi::c_void,
    ) -> core::ffi::c_int;
    /// A chain of `n` jobs and `nsets` BO sets: lock, each set's implicit
    /// dependencies (`SchedBoSet::implicit`), arm all, chain, serialize, push
    /// all, the last fence on every BO; 0 (`*pushed` = n, `*done` one reference)
    /// or -errno: `*pushed` = 0 (nothing armed, every job the caller's) or n
    /// (every job pushed carrying the error, none runs).
    fn pigra_v3d_submit(
        jobs: *mut *mut core::ffi::c_void,
        rs: *mut *mut core::ffi::c_void,
        n: core::ffi::c_uint,
        sets: *mut SchedBoSet,
        nsets: core::ffi::c_uint,
        pushed: *mut core::ffi::c_uint,
        done: *mut *mut core::ffi::c_void,
    ) -> core::ffi::c_int;
    /// The job's finished fence, borrowed (no reference): valid inside
    /// its own run.
    fn pigra_v3d_job_done_fence(job: *mut core::ffi::c_void) -> *mut core::ffi::c_void;
    /// `v3d_job_start_stats` of a hardware job, from its own run: opens the
    /// interval its IRQ closes, or the shim, when the run returns an error.
    fn pigra_v3d_job_start_run_stats(job: *mut core::ffi::c_void);
    /// The binner OOM work's attach under the BIN slot lock (1 attached).
    pub(crate) fn pigra_v3d_sched_bin_overflow(ctx: *mut core::ffi::c_void) -> core::ffi::c_int;
    /// Releases a job that was never pushed. Tolerates NULL.
    fn pigra_v3d_job_abort(job: *mut core::ffi::c_void);
    /// `queue`'s hardware completion, from its hard IRQ handler; `pctr` is the
    /// handler's `crate::mmio_adapter::PctrBank` (NULL from the hub IRQ), for
    /// the job's perfmon stop.
    pub(crate) fn pigra_v3d_sched_irq_done(queue: core::ffi::c_uint, pctr: *mut core::ffi::c_void);
    /// The reset bracket of a timed-out job (no lock: the handler's ordered
    /// reset_wq serialises it); `begin` true is paired with `end(bad)`.
    fn pigra_v3d_sched_reset_begin(bad: *mut core::ffi::c_void) -> bool;
    fn pigra_v3d_sched_reset_end(bad: *mut core::ffi::c_void);
    /// Teardown, before `pigra_v3d_live_kill`: postclose flushes end.
    fn pigra_v3d_sched_unbind_begin();
    /// One event counter of `queue` (`SCHED_CTR_*`).
    fn pigra_v3d_sched_counter(queue: core::ffi::c_uint, which: core::ffi::c_uint) -> u32;
}

/// The TFU queue of the scheduler shim: `PIGRA_V3D_QUEUE_TFU` (fence_shim.h),
/// upstream's `enum v3d_queue` value, which the UAPI's `wait_stage` shares.
pub(crate) const V3D_QUEUE_TFU_SCHED: core::ffi::c_uint = crate::uapi::V3D_QUEUE_TFU;

/// The CL queues of the scheduler shim: `PIGRA_V3D_QUEUE_BIN`, `_RENDER`,
/// `_CACHE_CLEAN` (fence_shim.h), upstream's `enum v3d_queue` values.
pub(crate) const V3D_QUEUE_BIN_SCHED: core::ffi::c_uint = crate::uapi::V3D_QUEUE_BIN;
pub(crate) const V3D_QUEUE_RENDER_SCHED: core::ffi::c_uint = crate::uapi::V3D_QUEUE_RENDER;
const V3D_QUEUE_CLEAN_SCHED: core::ffi::c_uint = crate::uapi::V3D_QUEUE_CACHE_CLEAN;

/// The CSD and CPU queues of the scheduler shim:
/// `PIGRA_V3D_QUEUE_CSD`, `_CPU` (fence_shim.h).
pub(crate) const V3D_QUEUE_CSD_SCHED: core::ffi::c_uint = crate::uapi::V3D_QUEUE_CSD;
const V3D_QUEUE_CPU_SCHED: core::ffi::c_uint = crate::uapi::V3D_QUEUE_CPU;

/// `PIGRA_V3D_SCHED_CTR_*` (sched_shim.h): the event counters of a queue.
const SCHED_CTR_PUSHED: core::ffi::c_uint = 0;
const SCHED_CTR_RUN: core::ffi::c_uint = 1;
const SCHED_CTR_RESUBMIT: core::ffi::c_uint = 2;
const SCHED_CTR_DONE: core::ffi::c_uint = 3;
const SCHED_CTR_RESET: core::ffi::c_uint = 4;
const SCHED_CTR_CANCEL: core::ffi::c_uint = 5;
const SCHED_CTR_ESRCH: core::ffi::c_uint = 6;
const SCHED_CTR_FREED: core::ffi::c_uint = 7;
const SCHED_CTR_BIN_IN_RND: core::ffi::c_uint = 8;
// Perfmon serialization (sched_shim.h `PIGRA_V3D_SCHED_CTR_PM_*`).
const SCHED_CTR_PM_SERIAL: core::ffi::c_uint = 9;
const SCHED_CTR_PM_BEHIND: core::ffi::c_uint = 10;
const SCHED_CTR_PM_MERGED: core::ffi::c_uint = 11;
const SCHED_CTR_PM_ENOMEM: core::ffi::c_uint = 12;
/// The six scheduler queues (`PIGRA_V3D_SCHED_QUEUES`, sched_shim.c), upstream's
/// `V3D_MAX_QUEUES` (7.4 v3d_drv.h:26).
const SCHED_QUEUES: core::ffi::c_uint = crate::uapi::V3D_QUEUE_CPU + 1;

/// An fd's scheduler entities, one per queue: upstream's
/// `v3d_priv->sched_entity[]` (`v3d_open`, v3d_drv.c:159-162).
/// Closed exactly once: by `PigraV3dFile`'s drop, before the perfmons, as
/// `v3d_postclose` destroys its entities before anything else
/// (v3d_drv.c:189-190), or by this type's own drop when the open fails after
/// the set was made.
struct FileSched(AtomicPtr<core::ffi::c_void>);

impl FileSched {
    fn open(drm: *mut bindings::drm_device) -> Result<Self> {
        let mut f: *mut core::ffi::c_void = core::ptr::null_mut();
        // SAFETY: `drm` is the device being opened, alive for this call; `f`
        // is a valid out-pointer.
        let rc = unsafe { pigra_v3d_file_sched_open(drm.cast(), &mut f) };
        if rc != 0 {
            return Err(Error::from_errno(rc));
        }
        Ok(FileSched(AtomicPtr::new(f)))
    }

    /// The fd's scheduler set, for the shim calls of its ioctls (NULL once
    /// the fd closed); the set lives until `close`.
    fn raw(&self) -> *mut core::ffi::c_void {
        self.0.load(Ordering::Acquire)
    }

    fn close(&self) {
        let f = self.0.swap(core::ptr::null_mut(), Ordering::AcqRel);
        // SAFETY: `f` came from `pigra_v3d_file_sched_open` and the swap hands
        // it to exactly one caller; NULL is tolerated. Process context
        // (postclose or a failed open), so the shim may sleep.
        unsafe { pigra_v3d_file_sched_close(f) };
    }
}

impl Drop for FileSched {
    fn drop(&mut self) {
        self.close();
    }
}

/// One reference on a per-fd `struct pigra_v3d_file_stats` (stats_shim.c):
/// upstream's `v3d_priv->stats[]` (v3d_drv.c:153) collapsed into one
/// refcounted set. The fd holds one; every queued job holds its own
/// (`clone_ref`), because a job outlives its fd exactly as upstream's
/// `job->client_stats = v3d_stats_get(...)` does (v3d_submit.c:281).
/// Null is legal only transiently (never constructed null: `alloc` fails
/// with ENOMEM instead) and every shim call tolerates it.
pub(crate) struct ClientStats(*mut core::ffi::c_void);

// SAFETY: the pointee is a kref-counted C object; its counters are written
// only under the one-writer-per-queue discipline documented in stats_shim.h
// (seqcount-protected, readable from any thread), and the kref is atomic.
unsafe impl Send for ClientStats {}
unsafe impl Sync for ClientStats {}

impl ClientStats {
    fn alloc() -> Result<Self> {
        // SAFETY: no arguments; returns an owned ref or NULL.
        let p = unsafe { pigra_v3d_file_stats_alloc() };
        if p.is_null() {
            return Err(ENOMEM);
        }
        Ok(ClientStats(p))
    }

    /// A second, independently-dropped reference to the same set.
    fn clone_ref(&self) -> Self {
        // SAFETY: `self.0` is a live ref held by `self`.
        ClientStats(unsafe { pigra_v3d_file_stats_get(self.0) })
    }

    /// Upstream `atomic_inc(&job->client_stats->reset_counter)`
    /// (7.2 v3d_sched.c:715): call on the guilty job's stats at every
    /// timeout recovery, next to the global `V3D_RESET_COUNTER` bump.
    fn reset_inc(&self) {
        // SAFETY: `self.0` is a live ref held by `self`.
        unsafe { pigra_v3d_file_stats_reset_inc(self.0) };
    }

    /// This fd's guilty-reset count, `DRM_V3D_PARAM_CONTEXT_RESET_COUNTER`.
    fn reset_count(&self) -> u32 {
        // SAFETY: as `reset_inc`.
        unsafe { pigra_v3d_file_stats_reset_count(self.0) }
    }
}

/// A read-side section of the live gate (`live_shim.c`),
/// `drm_dev_enter`/`drm_dev_exit` shaped: `enter` succeeds
/// only while `dev` is the bound device, and `teardown_device` frees no
/// static before every section that entered has dropped. Two users that are
/// not ioctls: `PigraV3dFile`'s drop and the GEM `.free` hook.
struct LiveSection(core::ffi::c_int);

impl LiveSection {
    fn enter(dev: *const bindings::drm_device) -> Option<Self> {
        // SAFETY: the shim only compares `dev`, never dereferences it.
        let idx = unsafe { pigra_v3d_live_enter(dev) };
        // Not `then_some`: that would build (and drop, i.e. exit) a section
        // for a refused enter too.
        if idx < 0 {
            None
        } else {
            Some(LiveSection(idx))
        }
    }
}

impl Drop for LiveSection {
    fn drop(&mut self) {
        // SAFETY: `self.0` came from a successful `pigra_v3d_live_enter`
        // and is released exactly once, here.
        unsafe { pigra_v3d_live_exit(self.0) };
    }
}

impl Drop for ClientStats {
    fn drop(&mut self) {
        // SAFETY: drops exactly the one ref this value owns.
        unsafe { pigra_v3d_file_stats_put(self.0) };
    }
}

/// `drm_driver.show_fdinfo` (upstream `.show_fdinfo = v3d_show_fdinfo`,
/// v3d_drv.c:287). The kernel's `drm::Driver` has no hook for it (7.2
/// `rust/kernel/drm/device.rs:191` hard-codes `show_fdinfo: None`), so it is
/// patched into `PIGRA_V3D_DRIVER_MIRROR` (the writable copy of the
/// `drm_driver`) next to `gem_prime_import_sg_table`, and `drm_show_fdinfo` into
/// `PIGRA_V3D_FOPS_CELL` (upstream `v3d_drm_fops`, v3d_drv.c:240-244).
///
/// # Safety
///
/// Called only by `drm_show_fdinfo` (drm_file.c:974-1004) with a live
/// `drm_printer` and an open `drm_file` of this driver, inside
/// `drm_dev_enter`; `driver_priv` was set by `drm::File`'s `open_callback`.
unsafe extern "C" fn pigra_v3d_show_fdinfo(
    p: *mut bindings::drm_printer,
    raw_file: *mut bindings::drm_file,
) {
    // SAFETY: see the function contract: an open file of this driver, whose
    // `driver_priv` is a `PigraV3dFile` for the duration of this call.
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    let fs = file.inner().get_ref().client_stats.0;
    // SAFETY: `p`/`raw_file` live per the contract; `fs` is the fd's own ref.
    unsafe { pigra_v3d_stats_show_fdinfo(p, raw_file, fs) };
}

fn resolve_bo_addr_size(file: &drm::File<PigraV3dFile>, handle: u32) -> Result<(u32, u32)> {
    if handle == 0 {
        return Err(ENOENT);
    }
    // SAFETY: casting `&drm::File<T>` back to `*mut drm_file` is sound because
    // `File<T>` is repr(transparent) over `Opaque<drm_file>` (same address),
    // and `from_raw` performs the identical cast in reverse. The pointer is
    // valid for the duration of this ioctl call.
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    let gem_obj = unsafe { bindings::drm_gem_object_lookup(raw_file, handle) };
    if gem_obj.is_null() {
        return Err(ENOENT);
    }

    let raw_table = crate::driver::V3D_BO_IOVA_TABLE.load(Ordering::Acquire);
    let result = if raw_table.is_null() {
        bo_addr_size(gem_obj, None)
    } else {
        // SAFETY: the ioctl was admitted by the live gate; the teardown frees
        // the table only after every such ioctl ended.
        let table_mutex: &Mutex<KVec<(usize, u32, u32)>> = unsafe { &*raw_table };
        bo_addr_size(gem_obj, Some(&table_mutex.lock()))
    };

    // SAFETY: gem_obj came from drm_gem_object_lookup, which returns a
    // refcount-incremented pointer.
    unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
    result
}

/// `resolve_bo_addr_size` for a GEM object the caller holds, `table` the
/// locked `V3D_BO_IOVA_TABLE` (`None` when the device has none): its V3D
/// address and size, `ENOENT` for an own BO with no record, `EINVAL` outside
/// the 32-bit window the CLE addresses.
fn bo_addr_size(
    gem_obj: *mut bindings::drm_gem_object,
    table: Option<&KVec<(usize, u32, u32)>>,
) -> Result<(u32, u32)> {
    // SAFETY: the caller holds a reference on `gem_obj`, so it is live.
    let import_attach = unsafe { (*gem_obj).import_attach };
    let raw_size = unsafe { (*gem_obj).size };
    let size_u32 = u32::try_from(raw_size).map_err(|_| EINVAL)?;

    // Own and imported BOs both register their V3D IOVA in V3D_BO_IOVA_TABLE,
    // keyed by the gem_obj pointer.
    let shmem_iova = table
        .and_then(|t| t.iter().find(|(p, _, _)| *p == gem_obj as usize))
        .map(|&(_, iova_start, _)| iova_start);

    let dma_u64: u64 = match shmem_iova {
        Some(iova_start) => (iova_start as u64) << crate::pigra_regs::mmu::V3D_MMU_PAGE_SHIFT,
        None => {
            // Fallback for a BO imported through the DMA helper (contiguous
            // sg_table, no side-table entry).
            if !import_attach.is_null() {
                // SAFETY: cast-safe because drm_gem_dma_prime_import_sg_table
                // returns &dma_obj->base: gem_obj is the embedded base of a
                // DrmGemDmaObject. Layout mirrored in DrmGemDmaObject above.
                let dma_obj = gem_obj.cast::<DrmGemDmaObject>();
                unsafe { (*dma_obj).dma_addr as u64 }
            } else {
                // An own BO with no side-table entry: should not happen
                // (create_bo always records it).
                return Err(ENOENT);
            }
        }
    };

    if dma_u64 >> 32 != 0 {
        // Outside the 32-bit window the V3D CLE can address.
        return Err(EINVAL);
    }
    Ok((dma_u64 as u32, size_u32))
}

unsafe extern "C" fn pigra_v3d_imported_gem_free(obj: *mut bindings::drm_gem_object) {
    // The side table, page table and IOVA allocator below are module statics
    // that `teardown_device` frees; touch them only inside the live gate for
    // this object's device. If refused, the device is being or has been torn
    // down: its record (if any) stays in the table, and the teardown subtracts
    // its `bo_stats` when it frees the table, so every record is still counted
    // off exactly once; the page table and the IOVA allocator's state go with
    // the bind. This hook also runs outside every fop
    // (an importer dropping the last dma-buf ref), hence its own section.
    // SAFETY: `obj` is the live object whose last reference is going.
    let live = LiveSection::enter(unsafe { (*obj).dev });
    // Look up the side-table entry registered at prime_import time.
    let mut entry: Option<(u32, u32)> = None;
    let raw_table = if live.is_some() {
        crate::driver::V3D_BO_IOVA_TABLE.load(Ordering::Acquire)
    } else {
        core::ptr::null_mut()
    };
    if !raw_table.is_null() {
        // SAFETY: `live` holds the gate's read side for this object's
        // device; `teardown_device` frees the table only after
        // `pigra_v3d_live_kill` has waited out every such section.
        let table_mutex: &Mutex<KVec<(usize, u32, u32)>> = unsafe { &*raw_table };
        let mut guard = table_mutex.lock();
        let key = obj as usize;
        let mut idx: Option<usize> = None;
        for (i, e) in guard.iter().enumerate() {
            if e.0 == key {
                idx = Some(i);
                break;
            }
        }
        if let Some(i) = idx {
            let e = guard[i];
            entry = Some((e.1, e.2));
            // `bo_stats` sub, v3d_free_object (v3d_bo.c:51-54): pairs with
            // the add made when this record was pushed.
            // SAFETY: plain counter update under the shim's own mutex.
            unsafe { pigra_v3d_bo_stats_sub(e.2) };
            // Swap-remove: swap with the last entry, then pop.
            let last = guard.len() - 1;
            if i != last {
                let tmp = guard[last];
                guard[i] = tmp;
            }
            let _ = guard.pop();
        }
    }

    if let Some((iova_start, num_pages)) = entry {
        if num_pages > 0 {
            let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
            // SAFETY: `pt_view`'s contract: V3D_PT_CPU_PTR is valid between its
            // publication by probe and the teardown, and `live` keeps the
            // teardown from clearing it here. The view is shared with every
            // other PTE writer; this free stores only its own range.
            if let Some(pt_slice) = unsafe { crate::driver::pt_view(pt_cpu) } {
                crate::driver::remove_ptes_checked(pt_slice, iova_start, num_pages);
                flush_tlb_best_effort();
            }
            crate::driver::iova_free_checked(iova_start, num_pages);
            // Counted apart, like the allocation side: own BOs
            // (`V3D_BO_TOTAL_ALLOC`) and PRIME imports
            // (`V3D_BO_PRIME_IMPORTS`). `import_attach` is set only for
            // imports (`drm_prime.c:1008`) and is still set here: `.free` runs
            // before the attachment is torn down.
            // SAFETY: `obj` is the live object whose last reference is going.
            if unsafe { (*obj).import_attach.is_null() } {
                V3D_BO_TOTAL_FREE.fetch_add(1, Ordering::Relaxed);
            } else {
                V3D_BO_PRIME_FREES.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    // No static the teardown frees is touched below.
    drop(live);

    // "GPU execution may have dirtied any pages in the BO.": upstream
    // `v3d_free_object` sets this after `v3d_mmu_remove_ptes` and right
    // before `drm_gem_shmem_free` (7.2 `v3d_bo.c:49,59-62`); same order here.
    // Every object reaching this hook is shmem-backed (own BOs from
    // `drm_gem_shmem_create`, imports from `drm_gem_shmem_prime_import_sg_table`).
    // SAFETY: `obj` is the `base` of a live `drm_gem_shmem_object` whose last
    // reference is being dropped; no other CPU can touch it.
    unsafe { pigra_v3d_shmem_set_pages_mark_dirty_on_put(obj) };

    // Chain to the shmem helper's original .free so it can release the
    // imported sg_table + dmabuf attachment.
    let raw = PIGRA_V3D_ORIG_IMPORTED_FREE.load(Ordering::Acquire);
    if !raw.is_null() {
        // SAFETY: PIGRA_V3D_ORIG_IMPORTED_FREE was stored by
        // ensure_import_funcs_patched from the shmem helper's funcs.free
        // pointer, which has this signature.
        let orig: unsafe extern "C" fn(*mut bindings::drm_gem_object) =
            unsafe { core::mem::transmute(raw) };
        unsafe { orig(obj) };
    }
}

/// Patch a BO's `drm_gem_object_funcs` so this driver's `.free` runs first (to
/// release V3D MMU state) before chaining to the shmem helper's default.
///
/// Single-writer CAS: copies the shmem helper's funcs table into
/// `PIGRA_V3D_IMPORT_FUNCS_CELL` once per module life, saves the original
/// `.free` into `PIGRA_V3D_ORIG_IMPORTED_FREE`, then patches the cell. Every
/// later object has `obj.funcs` re-pointed at the same cell. The object must
/// not have a handle yet, so nobody else reads its `funcs`.
///
/// # Safety
///
/// `raw_obj` must be a valid `*mut drm_gem_object` just returned by the shmem
/// helper (`drm_gem_shmem_create` or `drm_gem_shmem_prime_import_sg_table`),
/// i.e. `funcs` is non-null and points to its static funcs table.
unsafe fn ensure_import_funcs_patched(raw_obj: *mut bindings::drm_gem_object) {
    let mut ptr = IMPORT_FUNCS_PTR.load(Ordering::Acquire);
    if ptr.is_null() {
        if IMPORT_FUNCS_PATCHED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            // SAFETY: caller guarantees obj.funcs points to a valid
            // drm_gem_object_funcs (the shmem helper's static table); cell is
            // uninitialised under the CAS slot we just claimed.
            let src: *const bindings::drm_gem_object_funcs = unsafe { (*raw_obj).funcs };
            if src.is_null() {
                // Nothing sensible to patch; leave IMPORT_FUNCS_PTR null and
                // unwind the CAS so a later import can retry.
                IMPORT_FUNCS_PATCHED.store(false, Ordering::Release);
                return;
            }
            unsafe {
                let cell_ptr = PIGRA_V3D_IMPORT_FUNCS_CELL.0.get();
                core::ptr::copy_nonoverlapping(src, (*cell_ptr).as_mut_ptr(), 1);
                let orig_free_ptr: *mut () = match (*src).free {
                    Some(f) => f as *mut (),
                    None => core::ptr::null_mut(),
                };
                PIGRA_V3D_ORIG_IMPORTED_FREE.store(orig_free_ptr, Ordering::Release);
                (*(*cell_ptr).as_mut_ptr()).free = Some(pigra_v3d_imported_gem_free);
                // Upstream `v3d_gem_funcs.status = v3d_gem_status` (7.2
                // `v3d_bo.c:75`), which fdinfo's `drm-resident-*` needs; the
                // shmem helper's table has none.
                (*(*cell_ptr).as_mut_ptr()).status = Some(pigra_v3d_gem_status);
            }
            let published: *mut bindings::drm_gem_object_funcs =
                // SAFETY: We just wrote the MaybeUninit value above.
                unsafe { (*PIGRA_V3D_IMPORT_FUNCS_CELL.0.get()).as_mut_ptr() };
            IMPORT_FUNCS_PTR.store(published, Ordering::Release);
            ptr = published;
        } else {
            loop {
                ptr = IMPORT_FUNCS_PTR.load(Ordering::Acquire);
                if !ptr.is_null() {
                    break;
                }
                core::hint::spin_loop();
            }
        }
    }
    // Re-point this object's funcs to the patched copy.
    // SAFETY: `raw_obj` is valid and has no handle yet, so this is its only
    // user.
    unsafe { (*raw_obj).funcs = ptr as *const _ };
}

// ---------------------------------------------------------------------------
// The owner of the fops. The kernel's `drm::Device::<T>::VTABLE` is `const`
// and its `fops` field points at `GEM_FOPS = drm::gem::create_fops()`, which
// leaves `fops.owner = NULL`: an open fd would not hold this module, and
// `dma_buf_export` would not pin it, so an rmmod could unmap the code and the
// `drm_driver` that a later close or dma-buf release still uses.
//
// So after `drm::Device::new` the kernel-stored `(*raw_dev).driver` (which is
// `&Self::VTABLE`, a static drm_driver) is copied into a writable static cell,
// the cell's `fops` is pointed at the owner-patched fops cell, and
// `(*raw_dev).driver` is re-pointed at the cell. The other fields stay as the
// kernel's Rust API filled them.
// ---------------------------------------------------------------------------

// The table: `DRM_GEM_FOPS` (include/drm/drm_gem.h:475-485) from the builder
// shared with pigra_drm (`kernel/common/fops_cell.rs`), plus `show_fdinfo`:
// upstream `v3d_drm_fops` (v3d_drv.c:240-244) slot by slot; `owner` patched at
// probe.
use crate::fops_cell::{drm_gem_fops, FopsCell, FopsGate};

// The live gate (`kernel/v3d/live_shim.c`). Every entry point of this driver
// reachable from an fd goes through `PIGRA_V3D_FOPS_CELL` below; the three
// that reach statics the teardown frees are `unlocked_ioctl` and
// `compat_ioctl` (every ioctl thunk, from 64- and 32-bit callers) and
// `release` (`PigraV3dFile`'s drop, the GEM `.free` hook via
// `drm_gem_release`), and all three are wrapped: `FopsGate` takes them without
// `Option`, so leaving one out does not compile. The other slots reach none:
// `open` (`PigraV3dFile::open` allocates a per-fd stats object and takes the
// fd's entities under the scheduler shim's own lock, which refuses a device
// that is not the bound one), `poll`/`read`/`llseek` (DRM core only), `mmap`
// (`drm_gem_mmap`, shmem helper `vm_ops`, drm_gem_shmem_helper.c:50-51),
// `get_unmapped_area` (`drm_gem_get_unmapped_area`, drm_gem.c:1341-1360: the
// same offset lookup and `drm_gem_object_put` as `drm_gem_mmap`, then the
// shmem/mm area search) and `show_fdinfo` (per-fd kref'd stats +
// `pigra_v3d_gem_status`, which reads only the BO). A GEM `.free` reached
// outside any gated fop (a last put from `mmap`/`get_unmapped_area`, or the
// last dma-buf ref dropped by an importer) is gated on its own device in
// `pigra_v3d_imported_gem_free`.
unsafe extern "C" {
    /// `drm_ioctl` for the live device, `-ENODEV` otherwise (live_shim.c).
    fn pigra_v3d_ioctl(
        filp: *mut bindings::file,
        cmd: kernel::ffi::c_uint,
        arg: kernel::ffi::c_ulong,
    ) -> kernel::ffi::c_long;
    /// `drm_release` inside the gate's SRCU read side, never refused.
    fn pigra_v3d_release(
        inode: *mut bindings::inode,
        filp: *mut bindings::file,
    ) -> kernel::ffi::c_int;
    /// `drm_dev_enter` shape: SRCU index (>= 0, read side held) when `dev`
    /// is the live device, else `-ENODEV` with nothing held.
    fn pigra_v3d_live_enter(dev: *const bindings::drm_device) -> kernel::ffi::c_int;
    /// `drm_dev_exit` shape: drops what a successful `pigra_v3d_live_enter` took.
    fn pigra_v3d_live_exit(idx: kernel::ffi::c_int);
    /// Probe: publish `dev` as the live device, before registering it.
    pub(crate) fn pigra_v3d_live_revive(dev: *mut bindings::drm_device);
    /// Teardown: no device is live, then `synchronize_srcu`.
    fn pigra_v3d_live_kill();
    /// Cumulative count of ioctls `pigra_v3d_ioctl` and
    /// `pigra_v3d_compat_ioctl` refused.
    pub(crate) fn pigra_v3d_live_ioctl_after_dead() -> kernel::ffi::c_int;
}

// `drm_compat_ioctl` for the live device, `-ENODEV` otherwise (live_shim.c);
// `CONFIG_COMPAT` only, as `drm_compat_ioctl`. The allow: a pointer-only
// signature; the lint looks through `*mut file` into `lockdep_map`, empty
// without CONFIG_LOCKDEP.
#[cfg(CONFIG_COMPAT)]
#[allow(improper_ctypes)]
unsafe extern "C" {
    fn pigra_v3d_compat_ioctl(
        filp: *mut bindings::file,
        cmd: kernel::ffi::c_uint,
        arg: kernel::ffi::c_ulong,
    ) -> kernel::ffi::c_long;
}

static PIGRA_V3D_FOPS_CELL: FopsCell = FopsCell::new({
    // Gated wrappers around `drm_release`, `drm_ioctl` and
    // `drm_compat_ioctl`.
    let mut fops = drm_gem_fops(FopsGate {
        release: pigra_v3d_release,
        unlocked_ioctl: pigra_v3d_ioctl,
        #[cfg(CONFIG_COMPAT)]
        compat_ioctl: pigra_v3d_compat_ioctl,
    });
    // Upstream `v3d_drm_fops.show_fdinfo = drm_show_fdinfo`
    // (v3d_drv.c:243), which prints the common keys and then calls
    // `drm_driver.show_fdinfo` (drm_file.c:974-1004).
    fops.show_fdinfo = Some(bindings::drm_show_fdinfo);
    fops
});

/// Address of `PIGRA_V3D_FOPS_CELL` interior, used as `drm_driver.fops`.
pub(crate) const PIGRA_V3D_FOPS_PTR: *const bindings::file_operations =
    PIGRA_V3D_FOPS_CELL.as_ptr();

/// Patch `PIGRA_V3D_FOPS_CELL.owner = THIS_MODULE`. Must be called from
/// `probe` before `drm::Device::new`, so that the kernel reads the patched
/// owner when later calling `try_module_get` on every fd open and on
/// `dma_buf_export`. A second call is a no-op (CAS).
pub(crate) fn pigra_v3d_fops_init_owner(module: &'static kernel::ThisModule) {
    PIGRA_V3D_FOPS_CELL.init_owner(module);
}

/// Writable copy of `drm::Device::<PigraV3dDriver>::VTABLE`, filled after the
/// allocation from `(*raw_dev).driver`, with the `fops` field then patched to
/// `PIGRA_V3D_FOPS_PTR`.
#[repr(transparent)]
pub(crate) struct V3dDriverCell(UnsafeCell<MaybeUninit<bindings::drm_driver>>);

// SAFETY: single-writer at first probe (CAS-guarded by `PIGRA_V3D_DRIVER_INSTALLED`);
// kernel-side reads through `(*raw_dev).driver` race with no writer post-install.
unsafe impl Sync for V3dDriverCell {}

pub(crate) static PIGRA_V3D_DRIVER_MIRROR: V3dDriverCell =
    V3dDriverCell(UnsafeCell::new(MaybeUninit::uninit()));

/// Single-writer guard for `pigra_v3d_install_writable_driver`.
static PIGRA_V3D_DRIVER_INSTALLED: AtomicBool = AtomicBool::new(false);

/// Copy the kernel's stored `drm_driver` template
/// (which is `&Device::<PigraV3dDriver>::VTABLE`, set inside `__drm_dev_alloc`)
/// into `PIGRA_V3D_DRIVER_MIRROR`, patch the copy, and re-point
/// `(*raw_dev).driver` at it.
///
/// Sound because:
/// * `Device::<T>::VTABLE` is a `'static` `drm_driver` with no embedded
///   lifetimes, so byte-copying it is fine.
/// * Every other field (`gem_create_object`, `prime_handle_to_fd`, `release`,
///   `name`, `desc`, ioctls, ...) is preserved by the copy; only `fops`
///   (an equivalent table whose `owner` is non-null) and the fields listed in
///   the body are patched.
/// * Re-probe re-overwrites `(*raw_dev).driver` on a fresh allocation; the
///   CAS makes the mirror-init itself idempotent.
///
/// # Safety
///
/// `raw_dev` must be a valid pointer to a `bindings::drm_device` whose
/// `driver` field was set by `__drm_dev_alloc` to a valid `drm_driver`
/// template (i.e. immediately after `drm::Device::new` succeeds).
pub(crate) unsafe fn pigra_v3d_install_writable_driver(raw_dev: *mut bindings::drm_device) {
    // SAFETY: caller guarantees `raw_dev` points at a fully-initialised
    // `drm_device`; its `driver` field is non-null and points at the static
    // `Device::<T>::VTABLE`.
    let src: *const bindings::drm_driver = unsafe { (*raw_dev).driver };

    if PIGRA_V3D_DRIVER_INSTALLED
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
    {
        // SAFETY: single-writer at first probe; the mirror is uninit until
        // this write completes. `src` is a valid `drm_driver` (see above).
        unsafe {
            let dst = PIGRA_V3D_DRIVER_MIRROR.0.get() as *mut bindings::drm_driver;
            core::ptr::write(dst, core::ptr::read(src));
            (*dst).fops = PIGRA_V3D_FOPS_PTR;
            // The callback comes from the sealed `AllocImpl::ALLOC_OPS`, which
            // is `None` for `gem::Object<T>`. Patched before
            // `V3dDrmRegistration::register`, so no dmabuf import can race the
            // store.
            (*dst).gem_prime_import_sg_table = Some(pigra_v3d_prime_import_sg_table);
            // Upstream `.show_fdinfo = v3d_show_fdinfo` (v3d_drv.c:287); the
            // kernel's Rust API hard-codes it to `None` (7.2
            // rust/kernel/drm/device.rs:191).
            (*dst).show_fdinfo = Some(pigra_v3d_show_fdinfo);
            // Upstream `.debugfs_init = v3d_debugfs_init` (v3d_drv.c:278),
            // also hard-coded to `None` (7.2 rust/kernel/drm/device.rs:179);
            // `drm_debugfs_register` calls it from `drm_dev_register`.
            (*dst).debugfs_init = Some(pigra_v3d_debugfs_init);
            // Upstream v3d declares `DRIVER_GEM | DRIVER_RENDER |
            // DRIVER_SYNCOBJ` (v3d_drv.c:270-272), but the kernel's
            // `compute_features()` sets only `DRIVER_GEM` (and `DRIVER_RENDER`
            // via the trait const). Without the bit `DRM_IOCTL_SYNCOBJ_*`
            // returns EOPNOTSUPP and Mesa's V3D driver fails
            // `eglCreateContext` with EGL_BAD_ALLOC.
            (*dst).driver_features |= bindings::drm_driver_feature_DRIVER_SYNCOBJ;
        }
    }

    // SAFETY: `raw_dev` is valid (caller). The mirror has been initialised
    // (either above, or by a prior probe). Pointing `driver` at the
    // mirror is a single pointer-store; the kernel only reads it.
    unsafe {
        (*raw_dev).driver = PIGRA_V3D_DRIVER_MIRROR.0.get() as *const bindings::drm_driver;
    }
}

const INFO: drm::DriverInfo = drm::DriverInfo {
    major: 1,
    minor: 0,
    patchlevel: 0,
    // Upstream's name, by which Mesa finds its driver. The in-tree v3d must
    // not be loaded beside this module: both bind the same device.
    name: c_str!("v3d"),
    desc: c_str!("Broadcom V3D graphics (pigra-rust)"), // v3d_drv.c:39 + the stack marker (deviation DEV-109)
};

// ---------------------------------------------------------------------------
// Ioctl thunks, constructed manually (declare_drm_ioctls! is unavailable here
// because v3d_drm.h is not in uapi_helper.h, so kernel::uapi::drm_v3d_get_param
// does not exist).
// ---------------------------------------------------------------------------

/// Ioctl thunk. Shape mirrors the expansion of `declare_drm_ioctls!{}` (6.18
/// `rust/kernel/drm/ioctl.rs:121-155`).
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to a 16-byte
/// buffer whose layout matches `DrmV3dGetParam`.
unsafe extern "C" fn get_param_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: The DRM core ensures the device lives while callbacks are being
    // called, and the device is registered when an ioctl is dispatched.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: The ioctl buffer has size `_IOC_SIZE(DRM_IOCTL_V3D_GET_PARAM)` == 16,
    // which matches `size_of::<DrmV3dGetParam>()` (checked in uapi.rs). All bit
    // patterns of a UAPI struct are valid. The buffer is exclusively owned for
    // the duration of this call.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dGetParam>()) };
    // SAFETY: same contract as the other file-taking thunks: the DRM core
    // passes a live `drm_file` for the call duration. Needed for the
    // per-fd CONTEXT_RESET_COUNTER.
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    match get_param(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Ioctl thunk for CREATE_BO. File pointer is needed for `create_handle`.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to a 16-byte
/// buffer whose layout matches `DrmV3dCreateBo`.
unsafe extern "C" fn create_bo_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: The DRM core ensures the device lives while callbacks are being called.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: `raw_file` is a valid pointer to an open `struct drm_file` opened
    // through `PigraV3dFile::open`.
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: The ioctl buffer has size `_IOC_SIZE(DRM_IOCTL_V3D_CREATE_BO)` == 16,
    // which matches `size_of::<DrmV3dCreateBo>()` (checked in uapi.rs).
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dCreateBo>()) };
    match create_bo(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Ioctl thunk for MMAP_BO. File pointer is needed for `drm_gem_object_lookup`.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to a 16-byte
/// buffer whose layout matches `DrmV3dMmapBo`.
unsafe extern "C" fn mmap_bo_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: The DRM core ensures the device lives while callbacks are being called.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: `raw_file` is a valid pointer to an open `struct drm_file` opened
    // through `PigraV3dFile::open`.
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: The ioctl buffer has size `_IOC_SIZE(DRM_IOCTL_V3D_MMAP_BO)` == 16,
    // which matches `size_of::<DrmV3dMmapBo>()` (checked in uapi.rs).
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dMmapBo>()) };
    match mmap_bo(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Ioctl thunk for SUBMIT_CL. File pointer is needed for BO handle lookup.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to a 72-byte
/// buffer whose layout matches `DrmV3dSubmitCl`.
unsafe extern "C" fn submit_cl_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: The DRM core ensures the device lives while callbacks are being called.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: `raw_file` is a valid pointer to an open `struct drm_file` opened
    // through `PigraV3dFile::open`.
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: The ioctl buffer has size `_IOC_SIZE(DRM_IOCTL_V3D_SUBMIT_CL)` == 72,
    // which matches `size_of::<DrmV3dSubmitCl>()` (checked in uapi.rs).
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dSubmitCl>()) };
    match submit_cl(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// RAII guard for a parse-time resolved list of `drm_syncobj *` out-sync
/// pointers, or the legacy single one. On drop, drops each reference without
/// signalling: error paths after the out-syncs resolved but the
/// ioctl later fails. `attach_fence` (a job's finished fence) and `reset_all`
/// consume the guard on success paths: they take both fields, so the drop
/// that follows finds nothing.
///
/// Mirrors upstream's error-path `v3d_submit_put_post_deps` (7.4
/// v3d_submit.c:563-577): the single `sync_out` put, each list entry put,
/// the list freed (`kvfree`, :576), here the `KVVec`'s own drop. Nothing is
/// allocated, and so nothing freed, unless a user-sized list was resolved: an
/// empty `KVVec`'s drop would still call the allocator
/// (`kvrealloc(NULL, 0)`, 7.4 `rust/kernel/alloc/kvec.rs:1027`).
struct OutSyncGuard {
    /// Resolved `drm_syncobj *` pointers (refcount already bumped by
    /// `pigra_v3d_syncobj_get`). Non-null. `kvmalloc`-backed: a CPU job's
    /// query syncs are sized by a user count with no cap of its own, as
    /// upstream's `kvmalloc_objs` arrays. `None` until a non-zero user count is
    /// resolved (MULTI_SYNC `out_syncs`, `v3d_get_multisync_post_deps`,
    /// :591-597: no array for a count of 0; or a CPU job's query syncs), so a
    /// submit without one allocates and frees nothing here.
    ptrs: Option<KVVec<*mut core::ffi::c_void>>,
    /// The legacy `out_sync` of SUBMIT_CL, TFU and CSD, resolved (refcount
    /// bumped by `pigra_v3d_syncobj_get`), or `None`: upstream's one pointer
    /// `sync_out` (7.4 v3d_submit.c:1085, :1113-1117; TFU :1236-1240, CSD
    /// :1340-1344), no allocation. Set only without MULTI_SYNC, so never
    /// together with `ptrs`.
    single: Option<core::ptr::NonNull<core::ffi::c_void>>,
}

impl OutSyncGuard {
    /// An empty guard: no out-sync resolved, nothing allocated.
    const fn new() -> Self {
        Self {
            ptrs: None,
            single: None,
        }
    }

    /// Consume the guard on the success path for RESET_TIMESTAMP_QUERY and
    /// RESET_PERFORMANCE_QUERY: replace each syncobj's fence with NULL, then
    /// drop the resolve-time reference. Mirrors the reset path at
    /// v3d_sched.c:480 (reset timestamp queries) and :570 (reset perf
    /// queries). Takes both fields, so the guard's drop puts nothing again.
    fn reset_all(mut self) {
        if let Some(p) = self.single.take() {
            // SAFETY: `p` was obtained from `pigra_v3d_syncobj_get`; `take`
            // hands its one reference to the shim and leaves `None`.
            unsafe { pigra_v3d_syncobj_reset_and_put(p.as_ptr()) };
        }
        if let Some(ptrs) = self.ptrs.take() {
            for &p in ptrs.iter() {
                if !p.is_null() {
                    // SAFETY: `p` was obtained from `pigra_v3d_syncobj_get`;
                    // the list left the guard by `take`, so this is its one put.
                    unsafe { pigra_v3d_syncobj_reset_and_put(p) };
                }
            }
            // `ptrs` drops here: the list's free.
        }
    }

    /// Probe the i-th resolved syncobj's fence availability without
    /// consuming the reference. Returns false if `i` is out of range or no
    /// list was resolved. Mirrors v3d_sched.c:525-526 / :622-623. Called
    /// per query in the CPU-job copy paths, whose query syncs are
    /// `ptrs` (`single` stays `None` there).
    fn is_signaled(&self, i: usize) -> bool {
        match self.ptrs.as_deref().and_then(|ptrs| ptrs.get(i)) {
            Some(&p) if !p.is_null() => {
                // SAFETY: a non-null entry is a live `drm_syncobj *` we own a
                // reference to (`pigra_v3d_syncobj_get`).
                (unsafe { pigra_v3d_syncobj_is_signaled(p) }) != 0
            }
            _ => false,
        }
    }

    /// Consume the guard on the success path: install `fence` on every syncobj
    /// (`drm_syncobj_replace_fence`) and drop the resolve-time reference,
    /// upstream's `v3d_submit_process_post_deps` (7.4 v3d_submit.c:440-469):
    /// the single `sync_out` replaced, then put (:453-455), or each list entry
    /// replaced, then put (:462-466), and the list freed (`kvfree`, :467).
    /// Takes no ownership of `fence`: `drm_syncobj_replace_fence` acquires its
    /// own reference per syncobj; the caller's reference on `fence` is untouched
    /// and must still be dropped by the caller. Takes both fields, so the
    /// guard's drop puts nothing again.
    fn attach_fence(mut self, fence: *mut core::ffi::c_void) {
        if let Some(p) = self.single.take() {
            // SAFETY: `p` was obtained from `pigra_v3d_syncobj_get`
            // (refcount-bumped `drm_syncobj *`); `take` hands its one
            // reference to the shim and leaves `None`. `fence` is a live
            // `dma_fence *` owned by the caller for at least the duration of
            // this call. The shim consumes exactly the syncobj reference
            // (`drm_syncobj_replace_fence` + `drm_syncobj_put`), taking its
            // own ref on `fence`.
            unsafe { pigra_v3d_syncobj_attach_fence_and_put(p.as_ptr(), fence) };
        }
        if let Some(ptrs) = self.ptrs.take() {
            for &p in ptrs.iter() {
                if !p.is_null() {
                    // SAFETY: as for `single`: `p` came from
                    // `pigra_v3d_syncobj_get`, the list left the guard by
                    // `take`, so this is its one put; `fence` is live.
                    unsafe { pigra_v3d_syncobj_attach_fence_and_put(p, fence) };
                }
            }
            // `ptrs` drops here: upstream's `kvfree(se->out_syncs)` (:467).
        }
    }
}

impl Drop for OutSyncGuard {
    fn drop(&mut self) {
        if let Some(p) = self.single {
            // SAFETY: a `single` still in the guard is a `drm_syncobj *` we
            // own a reference to (`pigra_v3d_syncobj_get`); `attach_fence`
            // and `reset_all` take it before their own put.
            unsafe { pigra_v3d_syncobj_put_only(p.as_ptr()) };
        }
        if let Some(ptrs) = &self.ptrs {
            for &p in ptrs.iter() {
                if !p.is_null() {
                    // SAFETY: every non-null entry of a list still in the
                    // guard is a `drm_syncobj *` we own a reference to
                    // (`pigra_v3d_syncobj_get`); `attach_fence` and
                    // `reset_all` take the list before their own puts.
                    unsafe { pigra_v3d_syncobj_put_only(p) };
                }
            }
        }
        // The list, if any, is freed after this, with the field.
    }
}

/// Snapshot of the wait-half of a MULTI_SYNC extension. Read from userspace
/// once by `read_multisync_ext`; every submit ioctl (CL, TFU, CSD, CPU)
/// honours it for its own `wait_stage`.
struct MultiSyncWaits {
    in_syncs: u64,
    in_sync_count: u32,
    wait_stage: u32,
}

/// Each `in_syncs` handle of a MULTI_SYNC extension, copied from userspace
/// one `DrmV3dSem` at a time as `v3d_job_add_syncobjs` does
/// (v3d_submit.c:218-235), handed to `add`, which makes each one a dependency
/// of its scheduler job. It does not check
/// `wait_stage`: each caller matches it against its own queue first
/// (`se->wait_stage == job->queue`, :220). Any `in_sync_count`, as upstream:
/// one handle copied per step, nothing allocated by the count; the walk ends
/// at the first copy that faults (-EFAULT). An empty list touches no user
/// memory.
fn for_each_multisync_wait(
    dev: &kernel::device::Device,
    w: &MultiSyncWaits,
    mut add: impl FnMut(u32) -> Result,
) -> Result {
    if w.in_sync_count == 0 {
        return Ok(());
    }
    let count = w.in_sync_count as usize;
    let sem_bytes = count
        .checked_mul(core::mem::size_of::<crate::uapi::DrmV3dSem>())
        .ok_or(EINVAL)?;
    let sem_user_ptr = UserPtr::from_addr(w.in_syncs as usize);
    let mut sem_reader = UserSlice::new(sem_user_ptr, sem_bytes).reader();
    for _ in 0..count {
        let sem: crate::uapi::DrmV3dSem = sem_reader.read().inspect_err(|_| {
            // 7.2 v3d_submit.c:226-228 (`v3d_job_add_syncobjs`), -EFAULT.
            crate::driver::drm_dbg(dev, format_args!("Failed to copy wait dep handle.\n"));
        })?;
        add(sem.handle)?;
    }
    Ok(())
}

/// Parse a single MULTI_SYNC extension at `ext_uptr`. Populates `out` with
/// the resolved out-sync `drm_syncobj *` pointers (refcount-bumped) and
/// returns the wait snapshot. Fails EINVAL on `pad != 0`, empty extension or
/// an unresolvable out-sync handle, ENOMEM when the out-sync array cannot be
/// allocated, EFAULT on a faulting copy. All already-resolved syncobjs are
/// put by `OutSyncGuard::Drop` on Err.
///
/// Mirrors `v3d_get_multisync_submit_deps` (v3d_submit.c:630-667), with its
/// `drm_dbg` lines on `dev`.
///
/// # Safety
///
/// `raw_file` must be a live `*mut drm_file` for the calling ioctl.
fn read_multisync_ext(
    dev: &kernel::device::Device,
    raw_file: *mut bindings::drm_file,
    ext_uptr: u64,
    out: &mut OutSyncGuard,
) -> Result<MultiSyncWaits> {
    // Re-read the full 48-B multisync struct from the extension's base
    // address. Its first 16 B is the DrmV3dExtension header the caller
    // already inspected; upstream re-reads it too (`copy_from_user`,
    // v3d_submit.c:645).
    let ms_user_ptr = UserPtr::from_addr(ext_uptr as usize);
    let mut ms_reader = UserSlice::new(
        ms_user_ptr,
        core::mem::size_of::<crate::uapi::DrmV3dMultiSync>(),
    )
    .reader();
    let ms: crate::uapi::DrmV3dMultiSync = ms_reader.read()?;

    if ms.pad != 0 {
        // v3d_submit.c:648-649.
        return Err(EINVAL);
    }

    // Reject empty multisync (7.2 v3d_submit.c:651-654).
    if ms.in_sync_count == 0 && ms.out_sync_count == 0 {
        crate::driver::drm_dbg(dev, format_args!("Empty multisync extension\n"));
        return Err(EINVAL);
    }

    // Resolve out-syncs. Mirrors v3d_get_multisync_post_deps
    // (v3d_submit.c:579-625). Parse-time resolve so an invalid handle
    // returns EINVAL before any HW work is queued.
    if ms.out_sync_count != 0 {
        let count = ms.out_sync_count as usize;
        // No cap, as upstream: one `kvmalloc` array of `count` pointers before
        // the first copy, `kvmalloc_objs(struct v3d_submit_outsync, count)`
        // (:592-595). A count too large to allocate is ENOMEM (past INT_MAX bytes after
        // kvmalloc's WARN, `mm/slub.c:6926-6928`, as upstream's). The list
        // exists only from here, for a non-zero count (:591-592).
        let ptrs = out.ptrs.get_or_insert_with(KVVec::new);
        ptrs.reserve(count, GFP_KERNEL)?;

        let sem_bytes = count
            .checked_mul(core::mem::size_of::<crate::uapi::DrmV3dSem>())
            .ok_or(EINVAL)?;
        let sem_user_ptr = UserPtr::from_addr(ms.out_syncs as usize);
        let mut sem_reader = UserSlice::new(sem_user_ptr, sem_bytes).reader();

        for _ in 0..count {
            let sem: crate::uapi::DrmV3dSem = sem_reader.read().inspect_err(|_| {
                // 7.2 v3d_submit.c:602-605 (`v3d_get_multisync_post_deps`), -EFAULT.
                crate::driver::drm_dbg(dev, format_args!("Failed to copy post dep handles\n"));
            })?;
            // SAFETY: raw_file is a live drm_file for the ioctl duration; the
            // shim resolves via drm_syncobj_find with a refcount bump.
            let sobj = unsafe { pigra_v3d_syncobj_get(raw_file, sem.handle) };
            if sobj.is_null() {
                // v3d_submit.c:610-613: NULL is -EINVAL; OutSyncGuard::Drop
                // puts the already-resolved entries on return.
                return Err(EINVAL);
            }
            ptrs.push(sobj, GFP_KERNEL).map_err(|e| {
                // SAFETY: sobj just returned non-null from
                // pigra_v3d_syncobj_get; we own its ref.
                unsafe { pigra_v3d_syncobj_put_only(sobj) };
                e
            })?;
        }
    }

    Ok(MultiSyncWaits {
        in_syncs: ms.in_syncs,
        in_sync_count: ms.in_sync_count,
        wait_stage: ms.wait_stage,
    })
}

/// Parse the DRM_V3D_SUBMIT_EXTENSION chain starting at `ext_ptr` (a userspace
/// pointer stored in `args.extensions`) and return the resolved `OutSyncGuard`
/// carrying every out-sync's `drm_syncobj *`, along with the wait snapshot
/// from the (at most one) MULTI_SYNC extension the chain contains, or
/// `None` if no MULTI_SYNC was present.
///
/// As upstream `v3d_get_extensions` (v3d_submit.c:1008-1063):
///
/// - Chain length: no count of its own, as upstream's `while (user_ext)`
///   (v3d_submit.c:1023). The refusals bound the walk: every link but a
///   first MULTI_SYNC returns `EINVAL`, so at most two links are read, a
///   cyclic chain included.
/// - MULTI_SYNC id (0x01): read by `read_multisync_ext` and returned alongside
///   the out-syncs; every caller applies the waits whose `wait_stage` matches
///   its own queue (`v3d_job_add_syncobjs`, v3d_submit.c:218-235).
/// - Other ids return `EINVAL` (upstream's default arm,
///   v3d_submit.c:1053-1055). CPU-job extensions (INDIRECT_CSD,
///   TIMESTAMP_QUERY, ...) are only valid on SUBMIT_CPU: see
///   `parse_cpu_submit_extensions`.
/// - Refusal lines: upstream's `drm_dbg` text on `dev` for each refusal that
///   has one; the caller adds "Failed to get extensions." as upstream's
///   ioctls do.
///
/// # Safety
///
/// `raw_file` must be a valid `*mut drm_file` for the calling ioctl; the
/// DRM core guarantees it lives across the ioctl.
fn parse_submit_extensions(
    dev: &kernel::device::Device,
    raw_file: *mut bindings::drm_file,
    ext_ptr: u64,
) -> Result<(OutSyncGuard, Option<MultiSyncWaits>)> {
    let mut out = OutSyncGuard::new();
    let mut waits: Option<MultiSyncWaits> = None;
    let mut next_uptr: u64 = ext_ptr;

    // Terminates: an iteration that does not return moves `waits` from
    // `None` to `Some` (the duplicate check refuses a second MULTI_SYNC,
    // v3d_submit.c:640-643), so the second link read at the latest returns.
    while next_uptr != 0 {
        let user_ptr = UserPtr::from_addr(next_uptr as usize);
        let mut reader = UserSlice::new(
            user_ptr,
            core::mem::size_of::<crate::uapi::DrmV3dExtension>(),
        )
        .reader();
        let ext: crate::uapi::DrmV3dExtension = reader.read().inspect_err(|_| {
            // 7.2 v3d_submit.c:1026-1029, -EFAULT.
            crate::driver::drm_dbg(dev, format_args!("Failed to copy submit extension\n"));
        })?;

        match ext.id {
            crate::uapi::DRM_V3D_EXT_ID_MULTI_SYNC => {
                if waits.is_some() {
                    // v3d_submit.c:640-643, upstream's text verbatim (no "\n").
                    crate::driver::drm_dbg(
                        dev,
                        format_args!("Two multisync extensions were added to the same job."),
                    );
                    return Err(EINVAL);
                }
                let w = read_multisync_ext(dev, raw_file, next_uptr, &mut out)?;
                waits = Some(w);
            }
            id if crate::uapi::cpu_job_type_from_ext_id(id).is_some() => {
                // CPU-job extension IDs 0x02..=0x07 on a GPU submit: upstream
                // reaches `v3d_validate_cpu_job(file_priv, NULL)` through its
                // `v3d_get_cpu_*_params` arm (v3d_submit.c:1035-1052), which
                // refuses at v3d_submit.c:676-679.
                crate::driver::drm_dbg(
                    dev,
                    format_args!("CPU job extension was attached to a GPU job.\n"),
                );
                return Err(EINVAL);
            }
            id => {
                // v3d_submit.c:1053-1055 default arm.
                crate::driver::drm_dbg(
                    dev,
                    format_args!("Unknown V3D extension ID: {}\n", id as i32),
                );
                return Err(EINVAL);
            }
        }

        next_uptr = ext.next;
    }

    Ok((out, waits))
}

/// 7.2 `v3d_submit.c:1269-1272`: the TFU ioctl's line for a BO handle that
/// does not resolve: its index in `bo_handles`, then the handle (`%d`).
fn tfu_lookup_dbg(drm_dev: &PigraV3dDevice, index: usize, handle: u32) {
    crate::driver::drm_dbg(
        parent_dev(drm_dev),
        format_args!("Failed to look up GEM BO {}: {}\n", index, handle as i32),
    );
}

/// The `submit_tfu[#N]` line of `/sys/kernel/debug/pigra_v3d/counters`
/// (`crate::driver::counters_callback`): N = the entries so far.
fn write_tfu_counters(f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    let entry_n = SUBMIT_TFU_ENTRIES.load(Ordering::Relaxed);
    let sched = |which| {
        // SAFETY: a counter read; any queue / counter index is accepted.
        unsafe { pigra_v3d_sched_counter(V3D_QUEUE_TFU_SCHED, which) }
    };
    f.write_fmt(fmt!(
        "pigra-v3d: submit_tfu[#{}] OK={} FLAGS={} SYNC={} ENODEV={} TIMEOUT={} MSYNC={} OUT_SYNC={} DEP_J={} DEP_F={} IMPL_F={} PUSHED={} RUN={} DONE={} RESET={} RESUBMIT={} CANCEL={} ESRCH={} FREED={}\n",
        entry_n,
        SUBMIT_TFU_OK.load(Ordering::Relaxed),
        SUBMIT_TFU_VALID_FLAGS.load(Ordering::Relaxed),
        SUBMIT_TFU_VALID_SYNC.load(Ordering::Relaxed),
        SUBMIT_TFU_ERR_ENODEV.load(Ordering::Relaxed),
        SUBMIT_TFU_ERR_TIMEOUT.load(Ordering::Relaxed),
        SUBMIT_CL_MULTISYNC_OK.load(Ordering::Relaxed),
        SUBMIT_TFU_LEGACY_OUT_SYNC.load(Ordering::Relaxed),
        SUBMIT_TFU_DEP_JOBS.load(Ordering::Relaxed),
        SUBMIT_TFU_DEP_FENCES.load(Ordering::Relaxed),
        SUBMIT_TFU_IMPL_FENCES.load(Ordering::Relaxed),
        // The TFU scheduler's event counters, sched_shim.h.
        sched(SCHED_CTR_PUSHED),
        sched(SCHED_CTR_RUN),
        sched(SCHED_CTR_DONE),
        sched(SCHED_CTR_RESET),
        sched(SCHED_CTR_RESUBMIT),
        sched(SCHED_CTR_CANCEL),
        sched(SCHED_CTR_ESRCH),
        sched(SCHED_CTR_FREED),
    ))
}

/// SUBMIT_TFU on the TFU scheduler: upstream's `v3d_submit_tfu_ioctl`
/// (7.2 `v3d_submit.c:1102-1181`) step for step: flags, extensions, the job
/// on the fd's TFU entity (`v3d_submit_add_job`), its in-syncs
/// (`v3d_job_add_syncobjs`), the BO lookup, then one shim call that locks the
/// BOs, adds their implicit dependencies, arms and pushes the job and attaches
/// its finished fence (`v3d_submit_lock_reservations` + `v3d_submit_jobs`),
/// and the out-syncobjs get that fence before the return (`:366-385`). The
/// hardware half is the scheduler's: `pigra_v3d_rs_run` arms the TFU, the
/// HUB IRQ signals the run's hardware fence (`pigra_v3d_sched_irq_done`),
/// `pigra_v3d_rs_timedout` resets after the scheduler's timeout without it
/// (`PIGRA_V3D_SCHED_TIMEOUT_MS`, sched_shim.c), `pigra_v3d_rs_free` drops
/// the job's BOs.
fn submit_tfu(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dSubmitTfu,
) -> Result {
    // The `submit_tfu[#N]` line's N ([`write_tfu_counters`]).
    SUBMIT_TFU_ENTRIES.fetch_add(1, Ordering::Relaxed);

    // Upstream v3d_submit.c:1222-1225 (v3d_submit_tfu_ioctl):
    //     if (args->flags && !(args->flags & DRM_V3D_SUBMIT_EXTENSION))
    //         return -EINVAL;
    // Then `if (args->flags & DRM_V3D_SUBMIT_EXTENSION)` walks the chain
    // (v3d_submit.c:1119-1125).
    if args.flags != 0 && (args.flags & DRM_V3D_SUBMIT_EXTENSION) == 0 {
        SUBMIT_TFU_VALID_FLAGS.fetch_add(1, Ordering::Relaxed);
        // 7.2 v3d_submit.c:1223.
        crate::driver::drm_dbg(
            parent_dev(drm_dev),
            format_args!("invalid flags: {}\n", args.flags as i32),
        );
        return Err(EINVAL);
    }
    // No `v71_pad != 0` check: upstream `v3d_submit_tfu_ioctl`
    // (7.2 `v3d_submit.c:1102-1181`) validates only `flags` (`:1222-1225`) and
    // copies the rest of `args` verbatim (`:1252`).
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    let (mut out_syncs, waits) = if args.flags & DRM_V3D_SUBMIT_EXTENSION != 0 {
        let (g, w) =
            parse_submit_extensions(parent_dev(drm_dev), raw_file, args.extensions).map_err(|e| {
                SUBMIT_TFU_VALID_SYNC.fetch_add(1, Ordering::Relaxed);
                // 7.2 v3d_submit.c:1230.
                crate::driver::drm_dbg(
                    parent_dev(drm_dev),
                    format_args!("Failed to get extensions.\n"),
                );
                e
            })?;
        SUBMIT_CL_MULTISYNC_OK.fetch_add(1, Ordering::Relaxed);
        (g, w)
    } else {
        (OutSyncGuard::new(), None)
    };
    // The legacy single out-sync, which Mesa's gallium v3d sets on every TFU
    // blit. 7.4 `v3d_submit_tfu_ioctl` looks it up right after the
    // extensions, before the job, and refuses a handle that does not resolve
    // with -ENOENT (v3d_submit.c:1235-1240); without MULTI_SYNC it gets the
    // done fence. Kept in `out_syncs.single`, upstream's one `sync_out`
    // pointer, so `attach_fence` below attaches it before the ioctl returns
    // and every earlier error return puts it via `OutSyncGuard::Drop`.
    let mut legacy_out_sync = false;
    if waits.is_none() && args.out_sync != 0 {
        // SAFETY: `raw_file` live for the ioctl; `drm_syncobj_find`.
        let sobj = unsafe { pigra_v3d_syncobj_get(raw_file, args.out_sync) };
        if sobj.is_null() {
            // upstream-silent: 7.4 v3d_submit.c:1238-1239 returns -ENOENT with no line.
            return Err(ENOENT);
        }
        out_syncs.single = core::ptr::NonNull::new(sobj);
        legacy_out_sync = true;
    }

    // v3d_submit_add_job (v3d_submit.c:1242): the job on the fd's TFU entity.
    // Dropped before its push, it is aborted (`SchedJob`).
    let fd = file.inner().get_ref();
    let job = SchedJob::init::<TfuRun>(&fd.sched, raw_file, &fd.client_stats)
        .inspect_err(|e| {
            if *e == ENODEV {
                SUBMIT_TFU_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
            }
        })?;

    // v3d_job_add_syncobjs (7.4 v3d_submit.c:1248, :204-242): without a
    // MULTI_SYNC extension the legacy `in_sync` is the one dependency
    // (:212-217; a handle that does not resolve is -ENOENT); with
    // one, the extension's `in_syncs` apply iff `wait_stage == V3D_QUEUE_TFU`
    // (:220-239, handle 0 skipped).
    let mut explicit: u32 = 0;
    if waits.is_none() && args.in_sync != 0 {
        explicit += job.add_syncobj(raw_file, args.in_sync)?;
    }
    if let Some(ref w) = waits {
        if w.wait_stage == crate::uapi::V3D_QUEUE_TFU {
            for_each_multisync_wait(parent_dev(drm_dev), w, |handle| {
                explicit += job.add_syncobj(raw_file, handle)?;
                Ok(())
            })?;
        }
    }

    // BO refs (v3d_submit.c:1259-1276, `break` on the first zero at
    // :1265-1266, so handles after a zero are never looked up): the job owns
    // them until its free (upstream `job->bo[]`, put by `v3d_job_free`).
    let mut bo_guards: KVec<GemObjGuard> = KVec::new();
    for (i, &h) in args.bo_handles.iter().enumerate() {
        if h == 0 {
            break;
        }
        // SAFETY: `raw_file` is live for the ioctl.
        let obj = unsafe { bindings::drm_gem_object_lookup(raw_file, h) };
        if obj.is_null() {
            tfu_lookup_dbg(drm_dev, i, h);
            return Err(ENOENT);
        }
        // Move the pointer into a guard so a later push() failure still
        // drops the ref.
        bo_guards.push(GemObjGuard(obj), GFP_KERNEL).map_err(|e| {
            // SAFETY: `obj` just came from drm_gem_object_lookup.
            unsafe { pigra_v3d_drm_gem_object_put(obj) };
            e
        })?;
    }
    // The shim's BO list: the payload's own array, which `run` takes below.
    let bos = BoList::of(&bo_guards);

    // The payload in the job's own area.
    let run = job.write(TfuRun {
        tfu: crate::mirror::tfu::SubmitTfu {
            icfg: args.icfg,
            iia: args.iia,
            iis: args.iis,
            ica: args.ica,
            iua: args.iua,
            ioa: args.ioa,
            ios: args.ios,
            ioc: args.ioc,
            coef: args.coef,
        },
        _bo_guards: bo_guards,
        client_stats: fd.client_stats.clone_ref(),
        forced: AtomicBool::new(false),
    });
    // v3d_submit_lock_reservations + v3d_submit_jobs (7.4 v3d_submit.c:1279-1285).
    // On an error before the arm the payload is dropped and the job aborted;
    // after it the job is pushed failed and its hardware never runs
    // (`submit_chain`).
    let mut chain = SchedChain::new();
    chain.push(run)?;
    let (done, implicit) = submit_chain(chain, &[BoSet { bos, dep_job: 0 }])?;
    let implicit = implicit[0];
    // Diagnostic sum only: `explicit` is bounded by nothing but the user's
    // `in_sync_count`, so saturate rather than overflow.
    let deps = explicit.saturating_add(implicit);
    if deps > 0 {
        SUBMIT_TFU_DEP_JOBS.fetch_add(1, Ordering::Relaxed);
    }
    SUBMIT_TFU_DEP_FENCES.fetch_add(deps, Ordering::Relaxed);
    SUBMIT_TFU_IMPL_FENCES.fetch_add(implicit, Ordering::Relaxed);

    // v3d_attach_fences_and_unlock_reservation's out-syncobjs
    // (v3d_submit.c:366-385): every out-syncobj, and the legacy out_sync,
    // carries the job's finished fence before the return, so Mesa's
    // `spin_wait_for_sync_file` (vk_drm_syncobj.c:238-279) finds a pending
    // fence. Takes no ownership of `done`; each syncobj takes its own.
    out_syncs.attach_fence(done);
    if legacy_out_sync {
        SUBMIT_TFU_LEGACY_OUT_SYNC.fetch_add(1, Ordering::Relaxed);
    }
    // SAFETY: the reference `pigra_v3d_submit` handed over for this.
    unsafe { pigra_v3d_fence_put(done) };
    Ok(())
}

// ---------------------------------------------------------------------------
// Perfmon: the 5 ioctl handlers of 7.4 v3d_perfmon.c over the object model in
// `kernel/v3d/perfmon.rs`.
// ---------------------------------------------------------------------------

use crate::uapi::{
    DRM_IOCTL_V3D_PERFMON_CREATE, DRM_IOCTL_V3D_PERFMON_DESTROY,
    DRM_IOCTL_V3D_PERFMON_GET_COUNTER, DRM_IOCTL_V3D_PERFMON_GET_VALUES,
    DRM_IOCTL_V3D_PERFMON_SET_GLOBAL, DRM_V3D_MAX_PERF_COUNTERS,
    DRM_V3D_PERFCNT_MAX_CATEGORY, DRM_V3D_PERFCNT_MAX_DESCRIPTION,
    DRM_V3D_PERFCNT_MAX_NAME, DRM_V3D_PERFMON_CLEAR_GLOBAL, DrmV3dPerfmonCreate,
    DrmV3dPerfmonDestroy, DrmV3dPerfmonGetCounter, DrmV3dPerfmonGetValues,
    DrmV3dPerfmonSetGlobal,
};

/// `v3d_perfmon_create_ioctl` (7.4 v3d_perfmon.c:410-455): the counts and
/// selectors checked (`:421-430`), then the object made, counted on the fd's
/// bind and entered in its table (`crate::perfmon::create`). The id is one
/// sequence per device (deviation DEV-94).
fn perfmon_create(
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dPerfmonCreate,
) -> Result<()> {
    let ncounters = args.ncounters as usize;
    if ncounters == 0 || ncounters > DRM_V3D_MAX_PERF_COUNTERS {
        return Err(EINVAL);
    }
    // Validate each requested counter index against the v71 table size.
    let max = crate::pigra_regs::pctr::V3D_V71_PERF_COUNTERS;
    for i in 0..ncounters {
        if (args.counters[i] as u32) >= max {
            return Err(EINVAL);
        }
    }
    if crate::driver::V3D_PERFMONS.load(Ordering::Acquire).is_null() {
        return Err(ENODEV);
    }

    // Allocate the id (guaranteed non-zero: PERFMON_NEXT_ID starts at 1
    // and wraps only after 2^32-1 creates; deviation DEV-94).
    let id = crate::driver::PERFMON_NEXT_ID.fetch_add(1, Ordering::AcqRel);
    if id == 0 {
        // Wrap-around ate the "0 == none" sentinel. Bump past it and
        // return EAGAIN; realistic runtimes cannot hit this.
        crate::driver::PERFMON_NEXT_ID.store(1, Ordering::Release);
        return Err(EAGAIN);
    }

    let fd = file.inner().get_ref();
    let file_addr = file as *const drm::File<PigraV3dFile> as usize;
    // Registered atomically, as upstream's one fallible insert (`xa_alloc`).
    // The fd's own list is held across the registry insert, so nothing can
    // fail once the registry holds the entry. Lock order: `owned_perfmon_ids`,
    // then `V3D_PERFMONS`; no path takes an `owned` lock while it holds the
    // registry.
    let mut owned = fd.owned_perfmon_ids.lock();
    crate::perfmon::create(fd.sched.raw(), file_addr, id, &args.counters[..ncounters], &mut owned)?;
    drop(owned);
    args.id = id;
    Ok(())
}

/// `v3d_perfmon_destroy_ioctl` (7.4 v3d_perfmon.c:457-471): an id the fd does
/// not own is EINVAL (upstream's `xa_erase` of the fd's own xarray finds
/// nothing); else out of the table and `v3d_perfmon_delete`: stopped without
/// a capture if active, the global's reference dropped if it is the global
/// (`:378-397`, `crate::perfmon::destroy`).
fn perfmon_destroy(
    file: &drm::File<PigraV3dFile>,
    args: &DrmV3dPerfmonDestroy,
) -> Result<()> {
    let fd = file.inner().get_ref();
    let file_addr = file as *const drm::File<PigraV3dFile> as usize;
    {
        let mut owned = fd.owned_perfmon_ids.lock();
        let i = owned.iter().position(|&id| id == args.id).ok_or(EINVAL)?;
        let last = owned.len() - 1;
        if i != last {
            owned.swap(i, last);
        }
        let _ = owned.pop();
    }
    crate::perfmon::destroy(file_addr, args.id)
}

/// `v3d_perfmon_get_values_ioctl` (7.4 v3d_perfmon.c:473-504): `pad` (EINVAL, `:484-485`),
/// `find` (EINVAL), the active perfmon captured without stopping and the
/// values copied under the lock (`crate::perfmon::get_values`), then
/// `copy_to_user` outside it (EFAULT, `:498-499`).
fn perfmon_get_values(
    file: &drm::File<PigraV3dFile>,
    args: &DrmV3dPerfmonGetValues,
) -> Result<()> {
    if args.pad != 0 {
        return Err(EINVAL);
    }
    let file_addr = file as *const drm::File<PigraV3dFile> as usize;
    let (ncounters, snap) = crate::perfmon::get_values(file_addr, args.id)?;

    // Copy `ncounters * u64` to userspace.
    let byte_count = ncounters
        .checked_mul(core::mem::size_of::<u64>())
        .ok_or(EINVAL)?;
    let user_ptr = UserPtr::from_addr(args.values_ptr as usize);
    // Repack the fixed [u64; 32] into a byte slice of the live prefix.
    // SAFETY: `snap` is a valid local [u64; 32]; the byte view is
    // `ncounters * 8` bytes and stays live until write_slice returns.
    let bytes: &[u8] = unsafe {
        core::slice::from_raw_parts(snap.as_ptr().cast::<u8>(), byte_count)
    };
    let mut w = UserSlice::new(user_ptr, byte_count).writer();
    w.write_slice(bytes)?;

    Ok(())
}

fn perfmon_get_counter(args: &mut DrmV3dPerfmonGetCounter) -> Result<()> {
    // `reserved[7]` must all be zero (upstream v3d_perfmon.c:513-516).
    for &b in args.reserved.iter() {
        if b != 0 {
            return Err(EINVAL);
        }
    }
    let idx = args.counter as usize;
    let table = &crate::mirror::perfmon::V3D_V71_COUNTER_DESCS;
    if idx >= table.len() {
        return Err(EINVAL);
    }
    let (category, name, description) = table[idx];

    // strscpy-equivalent: copy bytes then NUL-terminate; zero-fill tail.
    fn strscpy_fill(dst: &mut [u8], src: &str) {
        for b in dst.iter_mut() {
            *b = 0;
        }
        let bytes = src.as_bytes();
        let n = core::cmp::min(bytes.len(), dst.len().saturating_sub(1));
        dst[..n].copy_from_slice(&bytes[..n]);
        // dst[n] is already 0 from the fill.
    }
    strscpy_fill(&mut args.name[..], name);
    strscpy_fill(&mut args.category[..], category);
    strscpy_fill(&mut args.description[..], description);
    // Compile-time sanity: fixed sizes match the UAPI header.
    const _: () = assert!(DRM_V3D_PERFCNT_MAX_NAME == 64);
    const _: () = assert!(DRM_V3D_PERFCNT_MAX_CATEGORY == 32);
    const _: () = assert!(DRM_V3D_PERFCNT_MAX_DESCRIPTION == 256);
    Ok(())
}

/// `v3d_perfmon_set_global_ioctl` (7.4 v3d_perfmon.c:534-592): unknown flags
/// EINVAL (:542-543), `find` EINVAL (both paths name a perfmon the fd owns,
/// :545-547); CLEAR stops the global with a capture (EINVAL if none,
/// :550-570), SET is EBUSY while a perfmon is active or a global is set and
/// arms the global at once (:573-589).
fn perfmon_set_global(
    file: &drm::File<PigraV3dFile>,
    args: &DrmV3dPerfmonSetGlobal,
) -> Result<()> {
    if args.flags & !DRM_V3D_PERFMON_CLEAR_GLOBAL != 0 {
        return Err(EINVAL);
    }
    let file_addr = file as *const drm::File<PigraV3dFile> as usize;
    crate::perfmon::set_global(file_addr, args.id, args.flags & DRM_V3D_PERFMON_CLEAR_GLOBAL != 0)
}


// -- Thunks -------------------------------------------------------------------

/// # Safety
/// Called by the DRM core with valid pointers; `raw_data` is a 40-byte
/// buffer matching `DrmV3dPerfmonCreate`.
unsafe extern "C" fn perfmon_create_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    let _dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: _IOC_SIZE matches sizeof(DrmV3dPerfmonCreate)=40, statically
    // checked in uapi.rs.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dPerfmonCreate>()) };
    match perfmon_create(file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// # Safety
/// Called by the DRM core with valid pointers; `raw_data` is a 4-byte
/// buffer matching `DrmV3dPerfmonDestroy`.
unsafe extern "C" fn perfmon_destroy_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    let _dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: _IOC_SIZE matches sizeof(DrmV3dPerfmonDestroy)=4.
    let args = unsafe { &*(raw_data.cast::<DrmV3dPerfmonDestroy>()) };
    match perfmon_destroy(file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// # Safety
/// Called by the DRM core with valid pointers; `raw_data` is a 16-byte
/// buffer matching `DrmV3dPerfmonGetValues`.
unsafe extern "C" fn perfmon_get_values_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    let _dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: _IOC_SIZE matches sizeof(DrmV3dPerfmonGetValues)=16.
    let args = unsafe { &*(raw_data.cast::<DrmV3dPerfmonGetValues>()) };
    match perfmon_get_values(file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// # Safety
/// Called by the DRM core with valid pointers; `raw_data` is a 360-byte
/// buffer matching `DrmV3dPerfmonGetCounter`.
unsafe extern "C" fn perfmon_get_counter_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    _raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    let _dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: _IOC_SIZE matches sizeof(DrmV3dPerfmonGetCounter)=360.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dPerfmonGetCounter>()) };
    match perfmon_get_counter(args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// # Safety
/// Called by the DRM core with valid pointers; `raw_data` is an 8-byte
/// buffer matching `DrmV3dPerfmonSetGlobal`.
unsafe extern "C" fn perfmon_set_global_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    let _dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: _IOC_SIZE matches sizeof(DrmV3dPerfmonSetGlobal)=8.
    let args = unsafe { &*(raw_data.cast::<DrmV3dPerfmonSetGlobal>()) };
    match perfmon_set_global(file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// Ioctl thunk for SUBMIT_TFU.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to an 88-byte
/// buffer whose layout matches `DrmV3dSubmitTfu`.
unsafe extern "C" fn submit_tfu_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: same invariants as `submit_cl_thunk`.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: `_IOC_SIZE(DRM_IOCTL_V3D_SUBMIT_TFU) == 88 == size_of::<DrmV3dSubmitTfu>()`,
    // statically checked in `uapi.rs`.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dSubmitTfu>()) };
    match submit_tfu(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// The entry count of the `submit_csd[#N]` line ([`write_csd_counters`]), once
/// per CSD job set up: by SUBMIT_CSD, and by the INDIRECT_CSD SUBMIT_CPU that
/// chains one.
fn csd_entry_diag() {
    SUBMIT_CSD_ENTRIES.fetch_add(1, Ordering::Relaxed);
}

/// The `submit_csd[#N]` line of `/sys/kernel/debug/pigra_v3d/counters`
/// (`crate::driver::counters_callback`): N = [`csd_entry_diag`]'s count.
/// Fields are parsed by name; new ones go last. `OK`, `ZERO_WGS` and `TIMEOUT`
/// are counted by the CSD job's free, run and timeout on its scheduler, so a
/// line read while jobs are still queued lags them. The CSD and cache-clean
/// schedulers' event counters (sched_shim.h) follow, the clean ones CL's and
/// CSD's together.
fn write_csd_counters(f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    let entry_n = SUBMIT_CSD_ENTRIES.load(Ordering::Relaxed);
    let sched = |queue, which| {
        // SAFETY: a counter read; any queue / counter index is accepted.
        unsafe { pigra_v3d_sched_counter(queue, which) }
    };
    f.write_fmt(fmt!(
        "pigra-v3d: submit_csd[#{}] OK={} PAD={} FLAGS={} EXT={} ENODEV={} TIMEOUT={} MSYNC={} ZERO_WGS={} DEP_WAITS={} OUT_SYNC={} DEP_F={} IMPL_F={} CSD_PUSHED={} CSD_RUN={} CSD_RESUBMIT={} CSD_DONE={} CSD_FREED={} CLN_PUSHED={} CLN_FREED={} PERFMON={}\n",
        entry_n,
        SUBMIT_CSD_OK.load(Ordering::Relaxed),
        SUBMIT_CSD_VALID_PAD.load(Ordering::Relaxed),
        SUBMIT_CSD_VALID_FLAGS.load(Ordering::Relaxed),
        SUBMIT_CSD_VALID_EXT.load(Ordering::Relaxed),
        SUBMIT_CSD_ERR_ENODEV.load(Ordering::Relaxed),
        SUBMIT_CSD_ERR_TIMEOUT.load(Ordering::Relaxed),
        SUBMIT_CL_MULTISYNC_OK.load(Ordering::Relaxed),
        SUBMIT_CSD_SKIPPED_ZERO_WGS.load(Ordering::Relaxed),
        SUBMIT_CSD_DEP_WAITS.load(Ordering::Relaxed),
        SUBMIT_CSD_LEGACY_OUT_SYNC.load(Ordering::Relaxed),
        SUBMIT_CSD_DEP_FENCES.load(Ordering::Relaxed),
        SUBMIT_CSD_IMPL_FENCES.load(Ordering::Relaxed),
        sched(V3D_QUEUE_CSD_SCHED, SCHED_CTR_PUSHED),
        sched(V3D_QUEUE_CSD_SCHED, SCHED_CTR_RUN),
        sched(V3D_QUEUE_CSD_SCHED, SCHED_CTR_RESUBMIT),
        sched(V3D_QUEUE_CSD_SCHED, SCHED_CTR_DONE),
        sched(V3D_QUEUE_CSD_SCHED, SCHED_CTR_FREED),
        sched(V3D_QUEUE_CLEAN_SCHED, SCHED_CTR_PUSHED),
        sched(V3D_QUEUE_CLEAN_SCHED, SCHED_CTR_FREED),
        // The perfmon refusals, apart from `EXT`.
        SUBMIT_CSD_VALID_PERFMON.load(Ordering::Relaxed),
    ))
}

/// The dependencies of a CSD job, counted at its submission as the TFU's and
/// CL's are: `DEP_WAITS` (the line's `DEP_J`) a job with any pending one,
/// `DEP_F` all of them, `IMPL_F` the implicit ones alone. The dependency of
/// INDIRECT_CSD's CSD job on its own CPU job is not among them.
fn csd_count_deps(explicit: u32, implicit: u32) {
    // Diagnostic sum only: `explicit` is bounded by nothing but the user's
    // `in_sync_count`, so saturate rather than overflow.
    let deps = explicit.saturating_add(implicit);
    if deps > 0 {
        SUBMIT_CSD_DEP_WAITS.fetch_add(1, Ordering::Relaxed);
    }
    SUBMIT_CSD_DEP_FENCES.fetch_add(deps, Ordering::Relaxed);
    SUBMIT_CSD_IMPL_FENCES.fetch_add(implicit, Ordering::Relaxed);
}

/// SUBMIT_CSD on the CSD and CACHE_CLEAN schedulers: upstream's
/// `v3d_submit_csd_ioctl`
/// (7.2 `v3d_submit.c:1192-1249`) step for step: pad and flags, extensions,
/// the CSD job and the cache-clean job after it with its own BO references
/// (`v3d_setup_csd_jobs_and_bos`, `:532-561`), the perfmon (`:1350`), then one
/// shim call that locks the BOs, adds the CSD job's implicit dependencies
/// (`has_implicit_dep`, `:252-253`), pushes csd, then clean, and attaches
/// the clean job's finished fence to every BO (`v3d_submit_lock_reservations`
/// + `v3d_submit_jobs`, `:1232-1236`); the out-syncobjs get that fence before
/// the return (`:366-385`). The hardware half is the schedulers': `csd_run`
/// dispatches, the core IRQ's CSDDONE signals the run's hardware fence
/// (`pigra_v3d_sched_irq_done`), `csd_timedout` resets when the dispatch no
/// longer progresses, and the clean job runs `cl_clean_run`.
///
/// The CSD job's dependencies: the legacy `args.in_sync`, or the MULTI_SYNC
/// `in_syncs` iff `wait_stage == V3D_QUEUE_CSD`, and the BOs' implicit fences.
///
/// Out-syncs: the MULTI_SYNC `out_syncs`, or without a MULTI_SYNC the legacy
/// `args.out_sync`, get the clean job's finished fence before the ioctl
/// returns (upstream's user-visible fence: `last_job`, `v3d_submit.c:424`),
/// and so does every job BO.
///
/// A CSD may run beside a bin, a render and a TFU, as upstream.
fn submit_csd(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dSubmitCsd,
) -> Result {
    csd_entry_diag();

    // Upstream v3d_submit.c:1318-1337 (v3d_submit_csd_ioctl):
    //     if (args->pad) return -EINVAL;
    //     if (!v3d_has_csd(v3d)) return -EINVAL;      // V3D 7.1 always has CSD
    //     if (args->flags && !(args->flags & DRM_V3D_SUBMIT_EXTENSION))
    //         return -EINVAL;
    //     if (args->flags & DRM_V3D_SUBMIT_EXTENSION) v3d_get_extensions(...)
    // `perfmon_id` (7.4 v3d_submit.c:1350) is checked after the job setup, as
    // upstream; the CSD job's run starts the perfmon before the CFG writes.
    if args.pad != 0 {
        // upstream-silent: v3d_submit.c:1318-1319 refuses `pad` with no line.
        SUBMIT_CSD_VALID_PAD.fetch_add(1, Ordering::Relaxed);
        return Err(EINVAL);
    }
    if args.flags != 0 && (args.flags & DRM_V3D_SUBMIT_EXTENSION) == 0 {
        SUBMIT_CSD_VALID_FLAGS.fetch_add(1, Ordering::Relaxed);
        // 7.2 v3d_submit.c:1327.
        crate::driver::drm_dbg(
            parent_dev(drm_dev),
            format_args!("invalid flags: {}\n", args.flags as i32),
        );
        return Err(EINVAL);
    }
    // Walk the extension chain if the flag says so. CPU-job extensions
    // (INDIRECT_CSD and the timestamp/perf pairs) only belong on
    // SUBMIT_CPU; on this ioctl they are rejected by parse_submit_extensions
    // (default arm, mirrors v3d_submit.c:1053-1055).
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    let (mut out_syncs, waits) = if args.flags & DRM_V3D_SUBMIT_EXTENSION != 0 {
        let (g, w) =
            parse_submit_extensions(parent_dev(drm_dev), raw_file, args.extensions).map_err(|e| {
                SUBMIT_CSD_VALID_EXT.fetch_add(1, Ordering::Relaxed);
                // 7.2 v3d_submit.c:1334.
                crate::driver::drm_dbg(
                    parent_dev(drm_dev),
                    format_args!("Failed to get extensions.\n"),
                );
                e
            })?;
        SUBMIT_CL_MULTISYNC_OK.fetch_add(1, Ordering::Relaxed);
        (g, w)
    } else {
        (OutSyncGuard::new(), None)
    };

    // The legacy single out-sync. 7.4 `v3d_submit_csd_ioctl` looks it up
    // right after the extensions, before any job, iff no MULTI_SYNC extension
    // is present, and refuses a handle that does not resolve with -ENOENT
    // (v3d_submit.c:1339-1344); `v3d_submit_process_post_deps` installs the
    // done fence on it (:440-469). Kept in the same guard the MULTI_SYNC
    // out-syncs use, as its `single` (upstream's one `sync_out` pointer,
    // :1340-1344), so the one
    // `attach_fence` below covers both and every earlier error return puts it
    // unsignalled (upstream never replaces the fence on `fail:`).
    let mut legacy_out_sync = false;
    if waits.is_none() && args.out_sync != 0 {
        // SAFETY: `raw_file` live for the ioctl; the shim is
        // `drm_syncobj_find`, which bumps the refcount on success.
        let sobj = unsafe { pigra_v3d_syncobj_get(raw_file, args.out_sync) };
        if sobj.is_null() {
            // upstream-silent: 7.4 v3d_submit.c:1342-1343 returns -ENOENT with no line.
            return Err(ENOENT);
        }
        out_syncs.single = core::ptr::NonNull::new(sobj);
        legacy_out_sync = true;
    }

    // v3d_setup_csd_jobs_and_bos (v3d_submit.c:1346, :532-561). An error
    // before the submit's arm aborts the jobs and drops the payloads.
    let cfg = Arc::new(CsdWords::new(&args.cfg), GFP_KERNEL)?;
    let CsdSetup {
        csd,
        clean,
        bos,
        explicit,
    } = csd_setup_jobs_and_bos(drm_dev, file, args, waits.as_ref(), cfg)?;
    // v3d_attach_perfmon_to_jobs (7.4 :1350, :322-346), at upstream's place:
    // after the jobs and their BOs, before the reservations, so a submit
    // invalid twice over gets upstream's errno. The CSD and the clean job each
    // hold a reference (:340-344); the CSD's run starts it, its IRQ stops it.
    let file_addr = file as *const drm::File<PigraV3dFile> as usize;
    match crate::perfmon::attach_lookup(file_addr, args.perfmon_id) {
        Ok(None) => {}
        Ok(Some(pm)) => {
            csd.attach_perfmon(&pm)?;
            clean.attach_perfmon(&pm)?;
        }
        Err(e) => {
            // upstream-silent: v3d_submit.c:330-337 refuses with -EAGAIN
            // (a global perfmon) or -ENOENT (not the fd's) and no line.
            SUBMIT_CSD_VALID_PERFMON.fetch_add(1, Ordering::Relaxed);
            return Err(e);
        }
    }
    let mut chain = SchedChain::new();
    chain.push(csd)?;
    chain.push(clean)?;
    // v3d_submit_lock_reservations + v3d_submit_jobs (7.4 v3d_submit.c:1354-1360):
    // the CSD job's implicit dependencies, the clean job's fence on the BOs.
    let (done, implicit) = submit_chain(chain, &[BoSet { bos, dep_job: 0 }])?;
    csd_count_deps(explicit, implicit[0]);

    // v3d_attach_fences_and_unlock_reservation's out-syncobjs
    // (v3d_submit.c:366-385), before the return, so Mesa's
    // `spin_wait_for_sync_file` (vk_drm_syncobj.c:238-279) finds a pending
    // fence. Takes no ownership of `done`; each syncobj takes its own.
    out_syncs.attach_fence(done);
    if legacy_out_sync {
        SUBMIT_CSD_LEGACY_OUT_SYNC.fetch_add(1, Ordering::Relaxed);
    }
    // SAFETY: the reference `pigra_v3d_submit` handed over for this.
    unsafe { pigra_v3d_fence_put(done) };
    Ok(())
}

/// What `csd_setup_jobs_and_bos` sets up for one CSD dispatch, nothing of it
/// pushed yet: the CSD job and the cache-clean job chained after it with
/// their payloads (upstream's `v3d_setup_csd_jobs_and_bos`,
/// v3d_submit.c:532-561), the CSD job's BOs for the shim's lock and implicit
/// dependencies (the CSD payload's own array, `BoList`) and how many of its
/// explicit in-syncs were pending.
struct CsdSetup {
    csd: ChainJob,
    clean: ChainJob,
    bos: BoList,
    explicit: u32,
}

/// Upstream `v3d_setup_csd_jobs_and_bos` (7.2 `v3d_submit.c:532-561`), shared
/// by SUBMIT_CSD and INDIRECT_CSD's chained CSD (`:1321-1323`, `se == NULL`
/// there, so `waits` is `None` and its `in_sync` is the dependency): the CSD
/// job on the fd's CSD entity (`:541`) with its in-syncs (`:545`) and BOs
/// (`:549-552`), its payload dispatching `cfg` (`job->args = *args`, `:554`),
/// and the cache-clean job (`:556`) with its own references on the same BOs
/// (`v3d_job_reference_bos`, `:560`, `:114-128`: the caches are cleaned after
/// the CSD, so no BO may go before the clean). The caller attaches the
/// perfmon, if any (`v3d_attach_perfmon_to_jobs`). Every user copy of the job
/// is here, before the shim
/// takes any lock. Dropped before `submit_chain` pushes them, the jobs are
/// aborted, a written payload dropped first (`ChainJob`).
fn csd_setup_jobs_and_bos(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &DrmV3dSubmitCsd,
    waits: Option<&MultiSyncWaits>,
    cfg: Arc<CsdWords>,
) -> Result<CsdSetup> {
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    let fd = file.inner().get_ref();
    let enodev = |e: &Error| {
        if *e == ENODEV {
            SUBMIT_CSD_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        }
    };
    // v3d_submit_add_job (v3d_submit.c:541): the job on the fd's CSD entity.
    let csd = SchedJob::init::<CsdRun>(&fd.sched, raw_file, &fd.client_stats)
        .inspect_err(enodev)?;
    // `v3d_job_add_syncobjs` (7.4 v3d_submit.c:204-242), as upstream calls it
    // for the CSD job: without a
    // MULTI_SYNC the legacy `args.in_sync` is the one dependency (:212-217;
    // a handle that does not resolve is -ENOENT); with one, its
    // `in_syncs` apply iff `wait_stage == V3D_CSD` (:220-239, handle 0
    // skipped).
    let mut explicit: u32 = 0;
    match waits {
        None if args.in_sync != 0 => explicit += csd.add_syncobj(raw_file, args.in_sync)?,
        Some(w) if w.wait_stage == crate::uapi::V3D_QUEUE_CSD => {
            for_each_multisync_wait(parent_dev(drm_dev), w, |handle| {
                explicit += csd.add_syncobj(raw_file, handle)?;
                Ok(())
            })?;
        }
        _ => {}
    }
    // Upstream `v3d_setup_csd_jobs_and_bos` calls
    // `v3d_lookup_bos` right after `v3d_job_add_syncobjs` (7.2
    // `v3d_submit.c:545-552`), and it rejects an empty list:
    // `drm_warn(..., "Rendering requires BOs\n"); return -EINVAL;` (`:93-96`).
    if args.bo_handle_count == 0 {
        dev_warn!(parent_dev(drm_dev), "[drm] Rendering requires BOs\n");
        return Err(EINVAL);
    }
    // `v3d_lookup_bos` (v3d_submit.c:87-103), as `submit_cl`: one
    // `drm_gem_objects_lookup` (drm_gem.c:835-870) copies the handle array
    // from userspace (`vmemdup_array_user`, :851) and resolves every handle
    // under one `table_lock`, ENOENT for one that does not resolve (zero
    // included), -EFAULT for an array it cannot copy. It runs before the shim
    // takes any lock, so a slow-to-fault `bo_handles` page stalls only this
    // ioctl. The job's BOs are held until it ends (upstream `job->bo[]`, put
    // in `v3d_job_free`, v3d_submit.c:136-140).
    let count = args.bo_handle_count as usize;
    // Upstream passes `job->bo_count` (u32) as the callee's `int count`
    // (v3d_submit.c:100-102); a count past `int` cannot be allocated there (ENOMEM).
    let count_int = core::ffi::c_int::try_from(count).map_err(|_| ENOMEM)?;
    let mut objs: *mut *mut bindings::drm_gem_object = core::ptr::null_mut();
    // SAFETY: `raw_file` is live for the ioctl; `bo_handles` is the
    // userspace array the callee copies (`vmemdup_array_user`); `objs` is a
    // valid out-pointer.
    let rc = unsafe {
        bindings::drm_gem_objects_lookup(
            raw_file,
            args.bo_handles as usize as *mut c_void,
            count_int,
            &mut objs,
        )
    };
    if rc != 0 {
        return Err(Error::from_errno(rc));
    }
    // SAFETY: on success `objs` is a `kvmalloc` array of `count` live GEM
    // objects with one lookup reference each (drm_gem.c:847-857); `KVmalloc`
    // frees it with `kvrealloc(.., 0)`, i.e. `kvfree`, as the callee asks;
    // `GemObjGuard` is `repr(transparent)` over the pointer and puts each
    // reference on drop.
    let bo_guards: KVVec<GemObjGuard> = unsafe { KVVec::from_raw_parts(objs.cast(), count, count) };
    // The shim's BO list: the CSD payload's own array, which `run` takes
    // below.
    let bos = BoList::of(&bo_guards);

    // v3d_submit_add_job(V3D_CACHE_CLEAN) (7.2 v3d_submit.c:556) and
    // v3d_job_reference_bos (:560, :114-128): the clean job's own references
    // on the same BOs.
    let clean = SchedJob::init::<ClClean>(&fd.sched, raw_file, &fd.client_stats)
        .inspect_err(enodev)?;
    let mut clean_bos: KVec<GemObjGuard> = KVec::with_capacity(count, GFP_KERNEL)?;
    for &GemObjGuard(obj) in bo_guards.iter() {
        // SAFETY: `obj` is live (`bo_guards` holds it).
        unsafe { pigra_v3d_drm_gem_object_get(obj) };
        // Cannot fail: the capacity is `count`.
        clean_bos.push(GemObjGuard(obj), GFP_KERNEL)?;
    }
    // Both payloads in their jobs' own areas, the CSD's
    // after the clean job's references are taken from its array: the writes
    // cannot fail, so the errnos keep upstream's order.
    let run = csd.write(CsdRun {
        cfg,
        _bo_guards: bo_guards,
        client_stats: fd.client_stats.clone_ref(),
        progress: Default::default(),
        forced: AtomicBool::new(false),
    });
    let clean_run = clean.write(ClClean { _bo_guards: clean_bos });
    Ok(CsdSetup {
        csd: run,
        clean: clean_run,
        bos,
        explicit,
    })
}

/// Ioctl thunk for SUBMIT_CSD.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to an 88-byte
/// buffer whose layout matches `DrmV3dSubmitCsd`.
unsafe extern "C" fn submit_csd_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: same invariants as `submit_cl_thunk` / `submit_tfu_thunk`.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: `_IOC_SIZE(DRM_IOCTL_V3D_SUBMIT_CSD) == 88 == size_of::<DrmV3dSubmitCsd>()`,
    // statically checked in `uapi.rs`.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dSubmitCsd>()) };
    match submit_csd(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

// ---------------------------------------------------------------------------
// SUBMIT_CPU: the CPU jobs of Mesa's Vulkan driver (v3dv).
// Mirrors upstream `v3d_submit_cpu_ioctl` (v3d_submit.c:1270-1402) + the
// `cpu_job_function[]` executors (v3d_sched.c:418-696). Every type runs on the
// CPU scheduler (`CpuRun`, `run_cpu_job`), and INDIRECT_CSD's chained CSD and
// cache clean on theirs (`CsdRun`, `ClClean`);
// MULTI_SYNC `in_syncs` with `wait_stage == V3D_CPU` are the CPU job's
// dependencies, and the out-syncs get its finished fence (INDIRECT_CSD: the
// chained clean job's) before the ioctl returns.
// ---------------------------------------------------------------------------

/// One resolved CPU-job specification. Owns every resource the ioctl-side
/// parser resolved on behalf of the executor.
enum CpuJobSpec {
    IndirectCsd {
        /// Copy of the userspace inner submit, the chained CSD job's args:
        /// its words seed the `CsdWords` the CPU job rewrites when it runs.
        submit: crate::uapi::DrmV3dSubmitCsd,
        /// The indirect uniform BO (v3d_drm.h:406-409), looked up at parse
        /// time as upstream's `info->indirect` (7.4 v3d_submit.c:718-720);
        /// `submit_cpu_jobs` moves the reference into the run's
        /// `IndirectRun` (held until the job's free, as `v3d_cpu_job_free`
        /// puts it, :181-182), leaving a null guard here.
        indirect_bo: GemObjGuard,
        /// Offset within the workgroup-count BO where the [x,y,z] triple lives.
        offset: u32,
        /// Workgroup size (dispatch group size, unrelated to compute
        /// invocations).
        wg_size: u32,
        /// Uniform-stream slot indices to rewrite (or WG_UNIFORM_REWRITE_NONE).
        wg_uniform_offsets: [u32; 3],
    },
    TimestampQuery {
        offsets: KVVec<u32>,
        syncs: OutSyncGuard,
    },
    ResetTimestampQuery {
        offset: u32,
        count: u32,
        syncs: OutSyncGuard,
    },
    CopyTimestampQuery {
        layout: crate::mirror::cpu_job::CopyQueryLayout,
        offsets: KVVec<u32>,
        syncs: OutSyncGuard,
    },
    ResetPerformanceQuery {
        nperfmons: u32,
        syncs: OutSyncGuard,
        /// `syncs.len()` outer entries, `nperfmons` inner ids each.
        kperfmon_ids: KVVec<KVVec<u32>>,
    },
    CopyPerformanceQuery {
        layout: crate::mirror::cpu_job::CopyQueryLayout,
        nperfmons: u32,
        ncounters: u32,
        syncs: OutSyncGuard,
        kperfmon_ids: KVVec<KVVec<u32>>,
    },
}

impl CpuJobSpec {
    /// Return the corresponding `CpuJobType`, for BO count validation and
    /// per-type OK counter indexing.
    fn job_type(&self) -> crate::mirror::cpu_job::CpuJobType {
        use crate::mirror::cpu_job::CpuJobType;
        match self {
            CpuJobSpec::IndirectCsd { .. } => CpuJobType::IndirectCsd,
            CpuJobSpec::TimestampQuery { .. } => CpuJobType::TimestampQuery,
            CpuJobSpec::ResetTimestampQuery { .. } => CpuJobType::ResetTimestampQuery,
            CpuJobSpec::CopyTimestampQuery { .. } => CpuJobType::CopyTimestampQuery,
            CpuJobSpec::ResetPerformanceQuery { .. } => CpuJobType::ResetPerformanceQuery,
            CpuJobSpec::CopyPerformanceQuery { .. } => CpuJobType::CopyPerformanceQuery,
        }
    }
}

/// Aggregated parse-time result for one SUBMIT_CPU. `waits` is `Some` iff
/// the extension chain contained a MULTI_SYNC extension; the ioctl honours
/// its `in_syncs` when `wait_stage == V3D_QUEUE_CPU`.
struct CpuSubmit {
    out_syncs: OutSyncGuard,
    waits: Option<MultiSyncWaits>,
    /// `None`: the chain parsed but carried no CPU-job extension. Upstream's
    /// `v3d_get_extensions` succeeds there too and the ioctl refuses after it
    /// (v3d_submit.c:1537-1542), with its own line.
    job: Option<CpuJobSpec>,
}

/// Guard for a `drm_gem_object *` obtained via `drm_gem_object_lookup`: puts
/// the reference on drop. A null pointer is an empty guard.
/// `repr(transparent)`: the submits adopt `drm_gem_objects_lookup`'s pointer
/// array as their guards and hand them to the shim as the BO list
/// (`BoList::of`).
#[repr(transparent)]
struct GemObjGuard(*mut bindings::drm_gem_object);

impl Drop for GemObjGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: `.0` came from `drm_gem_object_lookup` (refcount
            // bumped); shim decrements exactly once.
            unsafe { pigra_v3d_drm_gem_object_put(self.0) };
        }
    }
}

/// RAII vmap guard: vunmap on drop. NULL is tolerated.
struct VmapGuard {
    vaddr: *mut core::ffi::c_void,
    len: usize,
}

impl VmapGuard {
    /// vmap `obj` via `pigra_shmem_vmap_pages`; returns `None` on failure
    /// (imported PRIME BO or vmap OOM).
    fn map(obj: *mut bindings::drm_gem_object) -> Option<Self> {
        // SAFETY: `obj` is a valid drm_gem_object for this ioctl; shim
        // handles the NULL-`pages` case by returning NULL itself.
        let vaddr = unsafe { pigra_shmem_vmap_pages(obj) };
        if vaddr.is_null() {
            return None;
        }
        // SAFETY: `obj` alive; `.size` set by shmem create/import.
        let len = unsafe { (*obj).size } as usize;
        Some(Self { vaddr, len })
    }

    /// Byte-slice view into the mapped BO.
    ///
    /// # Safety
    ///
    /// The caller must not retain the slice past `Self::drop`.
    unsafe fn as_bytes_mut(&self) -> &mut [u8] {
        // SAFETY: vmap returns a page-aligned kernel VA covering `len` bytes;
        // writes go through PAGE_KERNEL | writecombine, safe for u8 access.
        unsafe { core::slice::from_raw_parts_mut(self.vaddr as *mut u8, self.len) }
    }

    /// u32-slice view into the mapped BO. vmap returns a page-aligned VA, so
    /// u32 access is aligned.
    unsafe fn as_u32_mut(&self) -> &mut [u32] {
        let words = self.len / core::mem::size_of::<u32>();
        // SAFETY: the vmap VA is PAGE_SIZE-aligned, which satisfies u32's 4-byte alignment; `words * 4`
        // bytes fit inside `self.len`.
        unsafe { core::slice::from_raw_parts_mut(self.vaddr as *mut u32, words) }
    }
}

impl Drop for VmapGuard {
    fn drop(&mut self) {
        if !self.vaddr.is_null() {
            // SAFETY: `vaddr` was returned by `pigra_shmem_vmap_pages`; shim
            // tolerates NULL.
            unsafe { pigra_shmem_vunmap_pages(self.vaddr) };
            self.vaddr = core::ptr::null_mut();
        }
    }
}

/// Read a userspace `u32[count]` array into a `kvmalloc` buffer of `count`
/// entries, one element per copy as upstream's `get_user` loops
/// (v3d_submit.c:758-779, :815-830, :872-892, :920-962). No cap of its own,
/// as upstream: a count too large to allocate is ENOMEM, as upstream's
/// `kvmalloc_objs` / `kvmalloc_array` (:750, :808, :864, :901, :990, :1030);
/// the first element that faults is -EFAULT.
fn read_user_u32_array(uptr: u64, count: usize) -> Result<KVVec<u32>> {
    if count == 0 {
        return Ok(KVVec::new());
    }
    let byte_count = count
        .checked_mul(core::mem::size_of::<u32>())
        .ok_or(EINVAL)?;
    let mut out: KVVec<u32> = KVVec::with_capacity(count, GFP_KERNEL)?;
    let mut reader = UserSlice::new(UserPtr::from_addr(uptr as usize), byte_count).reader();
    for _ in 0..count {
        // Cannot fail to grow: the capacity is `count`.
        out.push(reader.read::<u32>()?, GFP_KERNEL)?;
    }
    Ok(out)
}

/// Walk the SUBMIT_CPU extension chain. Exactly one CPU-job extension is
/// required (v3d_submit.c:1537-1542, checked by `submit_cpu` on the
/// returned `job`); MULTI_SYNC is optional. Mirrors
/// `v3d_get_extensions` (v3d_submit.c:1011-1065). Duplicate MULTI_SYNC or
/// a second CPU ext is EINVAL (v3d_validate_cpu_job at :681-684), each with
/// upstream's `drm_dbg` line on `dev`.
///
/// # Safety
///
/// `raw_file` must be a live `*mut drm_file` for the calling ioctl.
fn parse_cpu_submit_extensions(
    dev: &kernel::device::Device,
    raw_file: *mut bindings::drm_file,
    ext_ptr: u64,
) -> Result<CpuSubmit> {
    let mut out = OutSyncGuard::new();
    let mut have_multisync = false;
    let mut waits: Option<MultiSyncWaits> = None;
    let mut job: Option<CpuJobSpec> = None;
    let mut next_uptr: u64 = ext_ptr;

    // No count of its own, as upstream's `while (user_ext)`
    // (v3d_submit.c:1023). Terminates: an iteration that does not return moves
    // `have_multisync` or `job` from unset to set, and a second of either is
    // refused (:640-643, :681-684), so the third link read at the latest
    // returns, a cyclic chain included.
    while next_uptr != 0 {
        let user_ptr = UserPtr::from_addr(next_uptr as usize);
        let mut reader = UserSlice::new(
            user_ptr,
            core::mem::size_of::<crate::uapi::DrmV3dExtension>(),
        )
        .reader();
        let ext: crate::uapi::DrmV3dExtension = reader.read().inspect_err(|_| {
            // 7.2 v3d_submit.c:1026-1029, -EFAULT.
            crate::driver::drm_dbg(dev, format_args!("Failed to copy submit extension\n"));
        })?;

        if ext.id == crate::uapi::DRM_V3D_EXT_ID_MULTI_SYNC {
            if have_multisync {
                // v3d_submit.c:640-643, upstream's text verbatim (no "\n").
                crate::driver::drm_dbg(
                    dev,
                    format_args!("Two multisync extensions were added to the same job."),
                );
                return Err(EINVAL);
            }
            have_multisync = true;
            waits = Some(read_multisync_ext(dev, raw_file, next_uptr, &mut out)?);
            next_uptr = ext.next;
            continue;
        }

        // CPU-job extension. `v3d_validate_cpu_job` rejects a second CPU
        // ext on the same job (v3d_submit.c:681-684).
        let kind = match crate::uapi::cpu_job_type_from_ext_id(ext.id) {
            Some(k) => k,
            None => {
                // v3d_submit.c:1053-1055 default arm.
                crate::driver::drm_dbg(
                    dev,
                    format_args!("Unknown V3D extension ID: {}\n", ext.id as i32),
                );
                return Err(EINVAL);
            }
        };
        if job.is_some() {
            crate::driver::drm_dbg(
                dev,
                format_args!("Two CPU job extensions were added to the same CPU job.\n"),
            );
            return Err(EINVAL);
        }

        // Body-specific parse: copy the full concrete struct from the same
        // user address (mirrors upstream `copy_from_user(&kind_struct, ext,
        // sizeof(kind_struct))` at each `v3d_get_cpu_*_params`).
        use crate::mirror::cpu_job::CpuJobType;
        let spec = match kind {
            CpuJobType::IndirectCsd => {
                let mut r = UserSlice::new(
                    UserPtr::from_addr(next_uptr as usize),
                    core::mem::size_of::<crate::uapi::DrmV3dIndirectCsd>(),
                )
                .reader();
                let ic: crate::uapi::DrmV3dIndirectCsd = r.read()?;
                // `v3d_get_cpu_indirect_csd_params` (7.4 v3d_submit.c:718-720):
                // the indirect BO at parse time, ENOENT if it does not resolve
                // (handle 0 included), before the BO-count check and the
                // submit-time bound check that reads its size (:1565).
                // SAFETY: `raw_file` live for the ioctl.
                let ind_obj = unsafe { bindings::drm_gem_object_lookup(raw_file, ic.indirect) };
                if ind_obj.is_null() {
                    // upstream-silent: 7.4 v3d_submit.c:719-720 returns -ENOENT with no line.
                    return Err(ENOENT);
                }
                CpuJobSpec::IndirectCsd {
                    submit: ic.submit,
                    indirect_bo: GemObjGuard(ind_obj),
                    offset: ic.offset,
                    wg_size: ic.wg_size,
                    wg_uniform_offsets: ic.wg_uniform_offsets,
                }
            }
            CpuJobType::TimestampQuery => {
                let mut r = UserSlice::new(
                    UserPtr::from_addr(next_uptr as usize),
                    core::mem::size_of::<crate::uapi::DrmV3dTimestampQuery>(),
                )
                .reader();
                let ts: crate::uapi::DrmV3dTimestampQuery = r.read()?;
                if ts.pad != 0 {
                    // v3d_submit.c:742.
                    return Err(EINVAL);
                }
                let count = ts.count as usize;
                let offsets = read_user_u32_array(ts.offsets, count)?;
                let mut syncs = OutSyncGuard::new();
                resolve_syncs_array(raw_file, ts.syncs, count, &mut syncs)?;
                CpuJobSpec::TimestampQuery { offsets, syncs }
            }
            CpuJobType::ResetTimestampQuery => {
                let mut r = UserSlice::new(
                    UserPtr::from_addr(next_uptr as usize),
                    core::mem::size_of::<crate::uapi::DrmV3dResetTimestampQuery>(),
                )
                .reader();
                let rt: crate::uapi::DrmV3dResetTimestampQuery = r.read()?;
                let count = rt.count as usize;
                let mut syncs = OutSyncGuard::new();
                resolve_syncs_array(raw_file, rt.syncs, count, &mut syncs)?;
                CpuJobSpec::ResetTimestampQuery {
                    offset: rt.offset,
                    count: rt.count,
                    syncs,
                }
            }
            CpuJobType::CopyTimestampQuery => {
                let mut r = UserSlice::new(
                    UserPtr::from_addr(next_uptr as usize),
                    core::mem::size_of::<crate::uapi::DrmV3dCopyTimestampQuery>(),
                )
                .reader();
                let ct: crate::uapi::DrmV3dCopyTimestampQuery = r.read()?;
                if ct.pad != 0 {
                    // v3d_submit.c:838.
                    return Err(EINVAL);
                }
                let count = ct.count as usize;
                let offsets = read_user_u32_array(ct.offsets, count)?;
                let mut syncs = OutSyncGuard::new();
                resolve_syncs_array(raw_file, ct.syncs, count, &mut syncs)?;
                let layout = crate::mirror::cpu_job::CopyQueryLayout {
                    do_64bit: ct.do_64bit != 0,
                    do_partial: ct.do_partial != 0,
                    availability_bit: ct.availability_bit != 0,
                    offset: ct.offset,
                    stride: ct.stride,
                };
                CpuJobSpec::CopyTimestampQuery {
                    layout,
                    offsets,
                    syncs,
                }
            }
            CpuJobType::ResetPerformanceQuery => {
                let mut r = UserSlice::new(
                    UserPtr::from_addr(next_uptr as usize),
                    core::mem::size_of::<crate::uapi::DrmV3dResetPerformanceQuery>(),
                )
                .reader();
                let rp: crate::uapi::DrmV3dResetPerformanceQuery = r.read()?;
                let count = rp.count as usize;
                let nperfmons = rp.nperfmons as usize;
                let mut syncs = OutSyncGuard::new();
                resolve_syncs_array(raw_file, rp.syncs, count, &mut syncs)?;
                let kperfmon_ids =
                    read_kperfmon_ids(rp.kperfmon_ids, count, nperfmons)?;
                CpuJobSpec::ResetPerformanceQuery {
                    nperfmons: rp.nperfmons,
                    syncs,
                    kperfmon_ids,
                }
            }
            CpuJobType::CopyPerformanceQuery => {
                let mut r = UserSlice::new(
                    UserPtr::from_addr(next_uptr as usize),
                    core::mem::size_of::<crate::uapi::DrmV3dCopyPerformanceQuery>(),
                )
                .reader();
                let cp: crate::uapi::DrmV3dCopyPerformanceQuery = r.read()?;
                if cp.pad != 0 {
                    // v3d_submit.c:976.
                    return Err(EINVAL);
                }
                let count = cp.count as usize;
                let nperfmons = cp.nperfmons as usize;
                let mut syncs = OutSyncGuard::new();
                resolve_syncs_array(raw_file, cp.syncs, count, &mut syncs)?;
                let kperfmon_ids =
                    read_kperfmon_ids(cp.kperfmon_ids, count, nperfmons)?;
                let layout = crate::mirror::cpu_job::CopyQueryLayout {
                    do_64bit: cp.do_64bit != 0,
                    do_partial: cp.do_partial != 0,
                    availability_bit: cp.availability_bit != 0,
                    offset: cp.offset,
                    stride: cp.stride,
                };
                CpuJobSpec::CopyPerformanceQuery {
                    layout,
                    nperfmons: cp.nperfmons,
                    ncounters: cp.ncounters,
                    syncs,
                    kperfmon_ids,
                }
            }
        };
        job = Some(spec);

        next_uptr = ext.next;
    }

    // A chain without a CPU ext parses (`job == None`); `submit_cpu` refuses
    // it with v3d_submit.c:1538-1542, "CPU job must have a CPU job user
    // extension", after the parse as upstream does.
    Ok(CpuSubmit {
        out_syncs: out,
        waits,
        job,
    })
}

/// Resolve `count` syncobj handles from `u32[count]` at `syncs_uptr` into
/// `out` (parse-time). Like the out-sync resolve of `read_multisync_ext`, but
/// for `u32` (not `DrmV3dSem`), the element of the CPU-job extensions'
/// per-query syncs arrays.
fn resolve_syncs_array(
    raw_file: *mut bindings::drm_file,
    syncs_uptr: u64,
    count: usize,
    out: &mut OutSyncGuard,
) -> Result {
    if count == 0 {
        return Ok(());
    }
    let handles = read_user_u32_array(syncs_uptr, count)?;
    // The list exists only from here, for a non-zero count.
    let ptrs = out.ptrs.get_or_insert_with(KVVec::new);
    ptrs.reserve(count, GFP_KERNEL)?;
    for &h in handles.iter() {
        // SAFETY: raw_file live for the ioctl; shim resolves via
        // drm_syncobj_find with refcount bump.
        let sobj = unsafe { pigra_v3d_syncobj_get(raw_file, h) };
        if sobj.is_null() {
            // Upstream v3d_submit.c:775-777 (and analogous sites): a missing
            // syncobj is ENOENT.
            return Err(ENOENT);
        }
        ptrs.push(sobj, GFP_KERNEL).map_err(|e| {
            // SAFETY: sobj just returned non-null; own its ref.
            unsafe { pigra_v3d_syncobj_put_only(sobj) };
            e
        })?;
    }
    Ok(())
}

/// Read the `kperfmon_ids` two-level user array: outer `u64[count]` of user
/// pointers, each inner `u32[nperfmons]`. Mirrors upstream
/// `v3d_copy_query_info` (v3d_submit.c:920-962): one outer pointer per copy,
/// a `kvmalloc` buffer of `count` entries (`kvmalloc_objs`, :990 / :1030) with
/// no cap of its own. Each inner array is a `kvmalloc` buffer of `nperfmons`
/// entries, unbounded as upstream's `kvmalloc_array(nperfmons, ...)`
/// (:900-902).
fn read_kperfmon_ids(
    outer_uptr: u64,
    count: usize,
    nperfmons: usize,
) -> Result<KVVec<KVVec<u32>>> {
    if count == 0 {
        return Ok(KVVec::new());
    }
    let byte_count = count
        .checked_mul(core::mem::size_of::<u64>())
        .ok_or(EINVAL)?;
    let mut reader = UserSlice::new(UserPtr::from_addr(outer_uptr as usize), byte_count).reader();
    let mut out: KVVec<KVVec<u32>> = KVVec::with_capacity(count, GFP_KERNEL)?;
    for _ in 0..count {
        let inner_uptr: u64 = reader.read()?;
        // Cannot fail to grow: the capacity is `count`.
        out.push(read_user_u32_array(inner_uptr, nperfmons)?, GFP_KERNEL)?;
    }
    Ok(out)
}

/// Look up `handle_count` GEM handles from the user array at
/// `handles_uptr` (a `u32[handle_count]`) and return a KVec of live
/// `GemObjGuard`s (each carrying one refcount bumped by
/// `drm_gem_object_lookup`).
fn lookup_bo_handles(
    raw_file: *mut bindings::drm_file,
    handles_uptr: u64,
    handle_count: usize,
) -> Result<KVec<GemObjGuard>> {
    if handle_count == 0 {
        return Ok(KVec::new());
    }
    let handles = read_user_u32_array(handles_uptr, handle_count)?;
    let mut out: KVec<GemObjGuard> = KVec::with_capacity(handle_count, GFP_KERNEL)?;
    for &h in handles.iter() {
        // SAFETY: `raw_file` is live for the ioctl.
        let obj = unsafe { bindings::drm_gem_object_lookup(raw_file, h) };
        if obj.is_null() {
            return Err(ENOENT);
        }
        // Move the pointer into a guard so a later push() failure still
        // drops the ref.
        out.push(GemObjGuard(obj), GFP_KERNEL).map_err(|e| {
            // SAFETY: `obj` just came from drm_gem_object_lookup.
            unsafe { pigra_v3d_drm_gem_object_put(obj) };
            e
        })?;
    }
    Ok(out)
}

/// Execute the RESET_PERFORMANCE_QUERY body in the CPU job's run. Mirrors
/// `v3d_reset_performance_queries` (7.4 v3d_sched.c:546-571): each id of the
/// fd at `file_addr` (`CpuRun::file_addr`; `v3d_perfmon_find` on the job's
/// `file_priv`; here the registry's owner tag, as the job may outlive the fd)
/// stopped without a capture and its values zeroed
/// (`crate::perfmon::reset_query`), then each query's fence replaced with NULL.
fn cpu_job_reset_perf(
    dev: &kernel::device::Device,
    file_addr: usize,
    nperfmons: u32,
    syncs: OutSyncGuard,
    kperfmon_ids: KVVec<KVVec<u32>>,
) {
    for i in 0..kperfmon_ids.len() {
        let inner = &kperfmon_ids[i];
        for j in 0..(nperfmons as usize).min(inner.len()) {
            crate::perfmon::reset_query(dev, file_addr, inner[j]);
        }
    }
    // v3d_sched.c:570: replace each fence with NULL, then put the ref.
    syncs.reset_all();
}

/// Execute the COPY_PERFORMANCE_QUERY body for one destination row, on the
/// CPU job's run (`v3d_write_performance_query_result`, 7.4
/// v3d_sched.c:574-605): each perfmon of the fd stopped with a capture and its
/// values written at its stride (`crate::perfmon::copy_query`); one not found
/// is skipped with upstream's line.
fn cpu_job_write_perf_row(
    dev: &kernel::device::Device,
    file_addr: usize,
    row: &mut [u8],
    inner_ids: &[u32],
    nperfmons: u32,
    layout: &crate::mirror::cpu_job::CopyQueryLayout,
) -> Result {
    for j in 0..(nperfmons as usize).min(inner_ids.len()) {
        let Some((n, vals)) = crate::perfmon::copy_query(dev, file_addr, inner_ids[j]) else {
            continue;
        };
        crate::mirror::cpu_job::write_perfmon_values(
            row,
            j,
            layout.do_64bit,
            &vals[..n],
        )
        .map_err(|_| EINVAL)?;
    }
    Ok(())
}

/// 7.2 `v3d_submit.c:1538-1542`: SUBMIT_CPU without a CPU-job extension.
/// `submit_cpu` meets it twice: no `DRM_V3D_SUBMIT_EXTENSION` flag at all,
/// or a chain without a CPU-job extension; one text for both.
fn cpu_no_job_dbg(drm_dev: &PigraV3dDevice) {
    crate::driver::drm_dbg(
        parent_dev(drm_dev),
        format_args!("CPU job must have a CPU job user extension.\n"),
    );
}

/// The `submit_cpu[#N]` line of `/sys/kernel/debug/pigra_v3d/counters`
/// (`crate::driver::counters_callback`): N = the entries so far.
fn write_cpu_counters(f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    let entry_n = SUBMIT_CPU_ENTRIES.load(Ordering::Relaxed);
    let sched = |which| {
        // SAFETY: a counter read; any queue / counter index is accepted.
        unsafe { pigra_v3d_sched_counter(V3D_QUEUE_CPU_SCHED, which) }
    };
    f.write_fmt(fmt!(
        "pigra-v3d: submit_cpu[#{}] OK={} FLAGS={} EXT={} BOC={} VMAP={} T[CSD/TSQ/RTS/CTS/RPQ/CPQ]={}/{}/{}/{}/{}/{} DEP_J={} DEP_F={} IMPL_F={} CPU_PUSHED={} CPU_RUN={} CPU_DONE={} CPU_FREED={} CPU_ESRCH={}\n",
        entry_n,
        SUBMIT_CPU_OK.load(Ordering::Relaxed),
        SUBMIT_CPU_VALID_FLAGS.load(Ordering::Relaxed),
        SUBMIT_CPU_VALID_EXT.load(Ordering::Relaxed),
        SUBMIT_CPU_VALID_BO_COUNT.load(Ordering::Relaxed),
        SUBMIT_CPU_ERR_VMAP.load(Ordering::Relaxed),
        SUBMIT_CPU_OK_BY_TYPE[0].load(Ordering::Relaxed),
        SUBMIT_CPU_OK_BY_TYPE[1].load(Ordering::Relaxed),
        SUBMIT_CPU_OK_BY_TYPE[2].load(Ordering::Relaxed),
        SUBMIT_CPU_OK_BY_TYPE[3].load(Ordering::Relaxed),
        SUBMIT_CPU_OK_BY_TYPE[4].load(Ordering::Relaxed),
        SUBMIT_CPU_OK_BY_TYPE[5].load(Ordering::Relaxed),
        // Fields are parsed by name; new ones go last.
        SUBMIT_CPU_DEP_JOBS.load(Ordering::Relaxed),
        SUBMIT_CPU_DEP_FENCES.load(Ordering::Relaxed),
        SUBMIT_CPU_IMPL_FENCES.load(Ordering::Relaxed),
        sched(SCHED_CTR_PUSHED),
        sched(SCHED_CTR_RUN),
        sched(SCHED_CTR_DONE),
        sched(SCHED_CTR_FREED),
        sched(SCHED_CTR_ESRCH),
    ))
}

fn submit_cpu(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut crate::uapi::DrmV3dSubmitCpu,
) -> Result {
    // The `submit_cpu[#N]` line's N ([`write_cpu_counters`]).
    SUBMIT_CPU_ENTRIES.fetch_add(1, Ordering::Relaxed);

    // v3d_submit.c:1520-1523: only `DRM_V3D_SUBMIT_EXTENSION` is a valid flag.
    if args.flags != 0 && (args.flags & DRM_V3D_SUBMIT_EXTENSION) == 0 {
        SUBMIT_CPU_VALID_FLAGS.fetch_add(1, Ordering::Relaxed);
        // 7.2 v3d_submit.c:1521 (capital "I" in this ioctl's text).
        crate::driver::drm_dbg(
            parent_dev(drm_dev),
            format_args!("Invalid flags: {}\n", args.flags as i32),
        );
        return Err(EINVAL);
    }
    // A CPU submit must carry the extension flag: the chain is where the job
    // type lives (v3d_submit.c:1537-1542 rejects a chainless CPU submit as
    // "must have a CPU job user extension").
    if (args.flags & DRM_V3D_SUBMIT_EXTENSION) == 0 {
        SUBMIT_CPU_VALID_EXT.fetch_add(1, Ordering::Relaxed);
        cpu_no_job_dbg(drm_dev);
        return Err(EINVAL);
    }

    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;

    // Parse the extension chain. Every resource (out-syncs, per-query syncs,
    // kperfmon_ids) is resolved here and carried in `CpuSubmit`.
    let cpu =
        parse_cpu_submit_extensions(parent_dev(drm_dev), raw_file, args.extensions).map_err(|e| {
            SUBMIT_CPU_VALID_EXT.fetch_add(1, Ordering::Relaxed);
            // 7.2 v3d_submit.c:1532.
            crate::driver::drm_dbg(
                parent_dev(drm_dev),
                format_args!("Failed to get extensions.\n"),
            );
            e
        })?;
    // v3d_submit.c:1537-1542: a chain without a CPU-job extension, refused
    // after the chain parsed (upstream's order and line).
    let CpuSubmit {
        out_syncs,
        waits,
        job,
    } = cpu;
    let Some(job) = job else {
        SUBMIT_CPU_VALID_EXT.fetch_add(1, Ordering::Relaxed);
        cpu_no_job_dbg(drm_dev);
        return Err(EINVAL);
    };

    // v3d_submit.c:1544-1548: bo_handle_count must match the table.
    let job_type = job.job_type();
    if args.bo_handle_count != job_type.bo_handle_count() {
        SUBMIT_CPU_VALID_BO_COUNT.fetch_add(1, Ordering::Relaxed);
        // 7.2 v3d_submit.c:1545.
        crate::driver::drm_dbg(
            parent_dev(drm_dev),
            format_args!("This CPU job was not submitted with the proper number of BOs.\n"),
        );
        return Err(EINVAL);
    }

    // Every type is pushed onto the CPU scheduler, as upstream does (7.4
    // v3d_submit.c:1585-1592). The BOs are looked up and bound-checked there,
    // after the in-syncs, at upstream's place (:1552-1568).
    submit_cpu_jobs(drm_dev, file, job, out_syncs, waits.as_ref(), args.bo_handles, args.bo_handle_count)
}

/// `v3d_cpu_job_bounds_check` (7.4 v3d_submit.c:1410-1499) for a parsed CPU
/// job and its BOs (`bos[k]` = upstream's `job->base.bo[k]`): the mirror's
/// `cpu_job_bounds_check` over the BOs' sizes, `-EINVAL` with upstream's
/// line on a refusal (:1402, :1497).
fn cpu_job_bounds_check(
    drm_dev: &PigraV3dDevice,
    spec: &CpuJobSpec,
    bos: &[GemObjGuard],
) -> Result {
    use crate::mirror::cpu_job::{BoundsError, CpuJobBounds};
    // SAFETY (each read): the guard holds a lookup reference on the live
    // object; `size` is fixed at its init (`drm_gem_object_init`).
    let size = |obj: *mut bindings::drm_gem_object| unsafe { (*obj).size } as u64;
    let mut sizes = [0u64; crate::mirror::cpu_job::CPU_JOB_BOS_MAX];
    // Unreachable past the ioctl's BO-count check.
    let sizes = sizes.get_mut(..bos.len()).ok_or(EINVAL)?;
    for (slot, bo) in sizes.iter_mut().zip(bos.iter()) {
        *slot = size(bo.0);
    }
    let job = match spec {
        CpuJobSpec::TimestampQuery { offsets, .. } => CpuJobBounds::Timestamp { offsets },
        CpuJobSpec::ResetTimestampQuery { offset, count, .. } => {
            CpuJobBounds::ResetTimestamp { offset: *offset, count: *count }
        }
        CpuJobSpec::CopyTimestampQuery { layout, offsets, .. } => {
            CpuJobBounds::CopyTimestamp { offsets, layout }
        }
        CpuJobSpec::CopyPerformanceQuery {
            layout,
            nperfmons,
            ncounters,
            kperfmon_ids,
            ..
        } => CpuJobBounds::CopyPerformance {
            layout,
            // `performance_query.count`, the parsed query count (:1048).
            count: u32::try_from(kperfmon_ids.len()).map_err(|_| EINVAL)?,
            nperfmons: *nperfmons,
            ncounters: *ncounters,
        },
        CpuJobSpec::IndirectCsd {
            offset,
            wg_uniform_offsets,
            indirect_bo,
            ..
        } => CpuJobBounds::IndirectCsd {
            offset: *offset,
            wg_uniform_offsets: *wg_uniform_offsets,
            indirect_size: size(indirect_bo.0),
        },
        CpuJobSpec::ResetPerformanceQuery { .. } => CpuJobBounds::None,
    };
    crate::mirror::cpu_job::cpu_job_bounds_check(&job, sizes).map_err(|e| {
        let line = match e {
            BoundsError::CopyExtent => "CPU job copy buffer exceeds the destination BO.\n",
            BoundsError::QueryOffset => "CPU job query offset exceeds the BO.\n",
            // Unreachable: the ioctl checked the BO count.
            BoundsError::MissingBo => "CPU job without the BOs its type needs.\n",
        };
        crate::driver::drm_dbg(parent_dev(drm_dev), format_args!("{}", line));
        EINVAL
    })
}

/// Ioctl thunk for SUBMIT_CPU.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, and `raw_file`
/// pointers for the duration of the call. `raw_data` points to a 24-byte
/// buffer whose layout matches `DrmV3dSubmitCpu` (`_IOC_SIZE(DRM_IOCTL_
/// V3D_SUBMIT_CPU) == 24`, statically checked in `uapi.rs`).
unsafe extern "C" fn submit_cpu_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: same invariants as the other submit thunks.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    // SAFETY: static size assert in uapi.rs.
    let args = unsafe { &mut *(raw_data.cast::<crate::uapi::DrmV3dSubmitCpu>()) };
    match submit_cpu(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

unsafe extern "C" fn wait_bo_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: The DRM core ensures the device lives while callbacks are being
    // called, and the device is registered when an ioctl is dispatched.
    let _dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: The ioctl buffer has size `_IOC_SIZE(DRM_IOCTL_V3D_WAIT_BO)` == 16,
    // which matches `size_of::<DrmV3dWaitBo>()` (checked in uapi.rs). All bit
    // patterns of a UAPI struct are valid. The buffer is exclusively owned for
    // the duration of this call.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dWaitBo>()) };
    // Upstream v3d_bo.c:287: pad must be 0.
    if args.pad != 0 {
        return EINVAL.to_errno();
    }

    // Mirrors upstream `v3d_wait_bo_ioctl` (v3d_bo.c:274-309): a wait on the
    // BO's `dma_resv`, to which every submit attaches a job's finished fence
    // (sched_shim.c `pigra_v3d_submit`, upstream's
    // `v3d_attach_fences_and_unlock_reservation`).
    let start = kernel::time::Instant::<kernel::time::Monotonic>::now();
    // Every timeout, 0 included, goes through the one wait, converted as 7.4's
    // `v3d_wait_bo_ioctl` does with `drm_timeout_rel_to_jiffies`
    // (v3d_bo.c:284-285; drm_timeout.c:74-94). It maps 0 to 0 jiffies, so a
    // busy BO under a 0 timeout is tested once and returns -ETIME without
    // sleeping (`dma_resv_wait_timeout`, dma-resv.c:677-699). Mesa's BO cache
    // polls with 0 (`v3d_bo_wait(bo, 0, NULL)`, gallium v3d_bufmgr.c:104).
    //
    // SAFETY: `raw_file` is the live `drm_file *` the DRM core passed this
    // ioctl; `args.handle` and `args.timeout_ns` are plain integers copied
    // from the UAPI struct above.
    let ret: core::ffi::c_long =
        unsafe { pigra_v3d_gem_resv_wait(raw_file, args.handle, args.timeout_ns) };

    // Decrement the user's timeout by however long the wait actually took,
    // saturating at 0: this is what makes an interrupted ioctl restartable
    // (mirrors v3d_bo.c:300-304).
    let elapsed_ns = start.elapsed().as_nanos().max(0) as u64;
    args.timeout_ns = args.timeout_ns.saturating_sub(elapsed_ns);

    // Asked to wait beyond jiffy/scheduler precision? Retry instead of
    // reporting "still busy" while time remains on the clock (v3d_bo.c:306-307).
    // Mesa's v3d_bo_wait (v3d_bufmgr.c:486-494) aborts on any errno except
    // -ETIME, but never observes this -EAGAIN: Mesa reaches this ioctl
    // through libdrm's drmIoctl (v3d_util.h:114-121), which retries on
    // EINTR/EAGAIN internally.
    if ret == -(ETIME_ERRNO as core::ffi::c_long) && args.timeout_ns != 0 {
        return EAGAIN.to_errno();
    }
    ret as core::ffi::c_int
}

/// `ETIME` (62), Mesa's "BO still busy" errno contract for WAIT_BO
/// (drm_gem.c:872; v3d_bufmgr.c:485-490 aborts on anything else).
/// The raw value (include/uapi/asm-generic/errno.h), compared with the C
/// shim's return.
const ETIME_ERRNO: core::ffi::c_int = 62;

/// `DRM_V3D_GET_BO_OFFSET` ioctl thunk, see `get_bo_offset`.
///
/// # Safety
///
/// Called by the DRM core with valid `raw_dev`, `raw_data`, `raw_file`
/// pointers for the call duration. `raw_data` points to an 8-byte buffer
/// matching `DrmV3dGetBoOffset` (handle: u32, offset: u32).
unsafe extern "C" fn get_bo_offset_thunk(
    raw_dev: *mut bindings::drm_device,
    raw_data: *mut c_void,
    raw_file: *mut bindings::drm_file,
) -> core::ffi::c_int {
    // SAFETY: DRM core holds the device alive while the callback runs.
    let dev = unsafe { PigraV3dDevice::from_raw(raw_dev) };
    // SAFETY: ioctl buffer is 8 bytes, matches DrmV3dGetBoOffset layout.
    let args = unsafe { &mut *(raw_data.cast::<DrmV3dGetBoOffset>()) };
    // SAFETY: drm_file is non-null for the call duration; opened through
    // PigraV3dFile::open.
    let file = unsafe { drm::File::<PigraV3dFile>::from_raw(raw_file) };
    match get_bo_offset(dev, file, args) {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// `drm_dbg(dev, "Failed to look up GEM BO %d\n", args->handle)`: the line
/// both MMAP_BO (7.2 v3d_bo.c:246) and GET_BO_OFFSET (v3d_bo.c:265) print
/// for a handle that does not resolve.
fn bo_lookup_dbg(dev: &PigraV3dDevice, handle: u32) {
    crate::driver::drm_dbg(
        parent_dev(dev),
        format_args!("Failed to look up GEM BO {}\n", handle as i32),
    );
}

/// `DRM_V3D_GET_BO_OFFSET` ioctl implementation.
///
/// Returns the V3D virtual address of the BO referenced by `args.handle`,
/// upstream's `bo->node.start << V3D_MMU_PAGE_SHIFT` (7.2
/// `v3d_bo.c::v3d_get_bo_offset_ioctl`, :269): the V3D inline MMU is on
/// (page table set up at probe, programmed by `set_page_table` at every
/// resume), and `resolve_bo_addr_size` shifts the BO's recorded IOVA start by
/// `V3D_MMU_PAGE_SHIFT`. A handle that does not resolve is refused with
/// upstream's line (v3d_bo.c:263-267).
fn get_bo_offset(
    dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dGetBoOffset,
) -> Result<()> {
    let (dma_u32, _size_u32) = resolve_bo_addr_size(file, args.handle).inspect_err(|&e| {
        if e == ENOENT {
            bo_lookup_dbg(dev, args.handle);
        }
    })?;
    args.offset = dma_u32;
    Ok(())
}

/// Timeout streaks: cleared by every successful `SUBMIT_CL`, printed as
/// `consecutive=` on the bin / render timeout lines, gating nothing. No
/// refusal state may outlive a timeout: as upstream, each one resets the GPU
/// and the device carries on (`v3d_gpu_reset_for_timeout`, 7.2
/// v3d_sched.c:714-746).
/// `V3D_RESET_COUNTER` is `DRM_V3D_PARAM_GLOBAL_RESET_COUNTER`
/// (7.2 `include/uapi/drm/v3d_drm.h:297-298`), upstream's
/// `v3d->reset_counter` (v3d_drv.h:241-242, read at v3d_drv.c:124-125) that
/// Mesa compares. All three are per bind, as in upstream's
/// `v3d_dev` that every probe allocates (`devm_drm_dev_alloc`,
/// v3d_drv.c:323): `teardown_device` zeroes them next to `V3D_DEVICE_PTR`.
pub(crate) static CONSECUTIVE_RENDER_TIMEOUTS: AtomicU32 = AtomicU32::new(0);
pub(crate) static CONSECUTIVE_BIN_TIMEOUTS: AtomicU32 = AtomicU32::new(0);
pub(crate) static V3D_RESET_COUNTER: AtomicU32 = AtomicU32::new(0);
/// `reset_control_reset` calls of this bind, one per GPU reset
/// (`recovery_reset_with_mmu`, upstream `v3d_reset_v3d`, v3d_gem.c:106), a
/// timeout's or the unbind's (deviation DEV-66), and how many of them
/// returned an errno. `sched_recovery_reset` moves the first and
/// `V3D_RESET_COUNTER` together, so they are equal at every teardown, which
/// prints all three (`GPU resets this bind`) and zeroes them.
pub(crate) static V3D_RESET_CONTROL_RESETS: AtomicU32 = AtomicU32::new(0);
pub(crate) static V3D_RESET_CONTROL_FAILED: AtomicU32 = AtomicU32::new(0);

/// Diagnostic counters of SUBMIT_CL, cleared only by a module reload.
pub(crate) static SUBMIT_CL_ENTRIES: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_OK: AtomicU32 = AtomicU32::new(0);
/// Sub-buckets for validation rejects (each maps 1:1 to a `return Err(...)`
/// site in submit_cl). Lets a read of the `counters` debugfs file identify
/// which UAPI invariant Mesa is tripping.
pub(crate) static SUBMIT_CL_VALID_EXT: AtomicU32 = AtomicU32::new(0);
/// The `pad` refusal and the perfmon refusals (`EAGAIN` under a global
/// perfmon, `ENOENT` for an id the fd does not own), counted apart from `EXT`.
/// `PAD=` / `PERFMON=` on the `OK=` line.
pub(crate) static SUBMIT_CL_VALID_PAD: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_VALID_PERFMON: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_VALID_FLAGS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_VALID_BO_COUNT: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_ERR_ENODEV: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_ERR_BIN_TIMEOUT: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_ERR_RENDER_TIMEOUT: AtomicU32 = AtomicU32::new(0);
/// Count of jobs whose extension chain was successfully parsed as a
/// DRM_V3D_EXT_ID_MULTI_SYNC. Shared by submit_cl / submit_tfu / submit_csd
/// (single MSYNC column in each of their `counters` lines).
pub(crate) static SUBMIT_CL_MULTISYNC_OK: AtomicU32 = AtomicU32::new(0);

/// Submits with a trailing cache-clean job, whose finished fence is then the
/// user-visible one (upstream's trailing `V3D_CACHE_CLEAN` job,
/// `v3d_submit.c:1166-1176`). It exists only for a submit that sets
/// `DRM_V3D_SUBMIT_CL_FLUSH_CACHE`, which Mesa does only when the job dirtied
/// the TMU (mesa `src/gallium/drivers/v3d/v3d_job.c:693-695` for GL,
/// `src/broadcom/vulkan/v3dv_queue.c:976-978` for Vulkan). A run in which
/// `F1_FLUSH` stays 0 says nothing about this path.
///
/// `F1_FLUSH` counts submits carrying the flag; `F1_CLEAN` counts those whose
/// clean job was set up. They differ only by a submit that failed in
/// between.
pub(crate) static SUBMIT_CL_FLUSH_CACHE_JOBS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CL_CLEAN_FENCE_JOBS: AtomicU32 = AtomicU32::new(0);

/// Submits whose bin phase was skipped because `bcl_start == bcl_end`
/// (upstream creates no bin job, 7.2 `v3d_submit.c:1119`). Mesa never emits
/// an empty BCL (`v3dx_draw.c:55`, `v3dv_queue.c:966-968`), so this stays 0
/// under every desktop workload; it rises only under a crafted SUBMIT_CL.
pub(crate) static V3D_BIN_SKIPPED_EMPTY_BCL: AtomicU32 = AtomicU32::new(0);

/// CL submits whose bin or render job got at least one pending dependency
/// (explicit in-syncs, or the render's implicit BO fences), and the total
/// number of those dependencies (`DEP_J` / `DEP_F` on the `submit_cl[#N]
/// MODE=` line, counted in `submit_cl` once the chain is pushed).
pub(crate) static V3D_DEP_WAIT_JOBS: AtomicU32 = AtomicU32::new(0);
pub(crate) static V3D_DEP_WAIT_FENCES: AtomicU32 = AtomicU32::new(0);
/// Timeout expiries deferred because the job's position moved:
/// upstream's `DRM_GPU_SCHED_STAT_NO_HANG` returns (`v3d_sched.c:731-736`,
/// `:777-781`), counted over bin, render and CSD. Upstream's first comparison
/// of a bin or render is against a zero snapshot, so every CL job that
/// outlives one 500 ms period adds 1 here, hung or not:
/// `V3D_TO_PROGRESSED - (BIN_TO + RND_TO)` is the number of extensions granted
/// to live jobs. A CSD starts from the batches it queued (7.4
/// v3d_sched.c:371) and adds 1 only when it finished a batch. Field
/// `V3D_TO_PROGRESSED` on the `submit_cl[#N] MODE=` line.
pub(crate) static V3D_TO_PROGRESSED: AtomicU32 = AtomicU32::new(0);
// The perfmon counters (`PM_ARM`, `PM_CAP`, `PM_IRQ_STOP`,
// `PM_START_BUSY`, `V3D_PERFMON_STOP_REJECTED`, the close witnesses) live
// with the perfmon model, `crate::perfmon`.

// The counters below are printed on the `submit_cl[#N] MODE=` line of the
// `counters` debugfs file.

/// TLB flushes that actually issued MMIO because the device was runtime-active
/// ([`flush_tlb_best_effort`], upstream `v3d_mmu.c:77`).
pub(crate) static V3D_TLB_FLUSH_DONE: AtomicU32 = AtomicU32::new(0);
/// TLB flushes skipped because `pm_runtime_get_if_active` reported the domain
/// suspended: upstream's `return 0` at `v3d_mmu.c:75`.
pub(crate) static V3D_TLB_FLUSH_SKIPPED_SUSPENDED: AtomicU32 = AtomicU32::new(0);
/// PRIME imports rolled back because the `(obj, iova, pages)` side-table push
/// failed. 0 on a healthy run.
pub(crate) static V3D_BO_IOVA_TABLE_FULL: AtomicU32 = AtomicU32::new(0);
/// [`reprogram_mmu_after_reset_logged`] failures. Upstream `v3d_reset` ignores
/// `v3d_mmu_set_page_table`'s return (`v3d_gem.c:149-150`), so the reset path
/// continues to `irq::enable`; the failure is logged and counted here.
pub(crate) static V3D_MMU_REPROGRAM_FAIL: AtomicU32 = AtomicU32::new(0);
/// runtime_resume callbacks that ran all of upstream's post-SMS steps
/// (`v3d_power.c:93-95`: `init_core`, `set_page_table`, `irq::enable`).
pub(crate) static V3D_RESUME_FULL: AtomicU32 = AtomicU32::new(0);
/// runtime_resume callbacks that reached the post-probe path and could not run
/// those steps (a core / hub bank revoked). 0 on a healthy run: upstream has
/// no partial success (`v3d_power.c:93-95` is three unconditional calls). A
/// `set_page_table` flush timeout is not one (it counts in
/// `V3D_MMU_REPROGRAM_FAIL`; upstream drops it, `:94`).
pub(crate) static V3D_RESUME_PARTIAL: AtomicU32 = AtomicU32::new(0);

// The next two are 0 on a healthy run: each marks a piece of hardware that
// did not stop or answer.

/// MMU flush timeouts inside [`flush_tlb_best_effort`]: upstream's two
/// `dev_err` arms in `v3d_mmu_flush_all_locked` (`v3d_mmu.c:54`, `:65`) and
/// the `drm_err "MMU flush timeout"` at `v3d_mmu_remove_ptes`' tail (`:161`).
pub(crate) static V3D_TLB_FLUSH_TIMEOUT: AtomicU32 = AtomicU32::new(0);
/// SMS `POWER_OFF` timeouts: upstream's `v3d_suspend_sms` failure, "Failed
/// to power off SMS" (`v3d_power.c:38-42`), counted by the runtime suspend
/// (`runtime_ops::runtime_suspend_clocked`).
pub(crate) static V3D_TEE_POWER_OFF_FAIL: AtomicU32 = AtomicU32::new(0);

/// Test knob: force a render timeout on every Nth render arm, to test that a
/// render-timeout reset does not kill the neighbouring bin. A healthy build
/// has no natural render timeouts.
///
/// The Nth render run is left unarmed (`cl_render_arm`), so no FRDONE comes
/// and the render scheduler's own timeout fires; the reset then lands while a
/// peer's bin may be on CT0. As upstream, the reset bracket stops every
/// scheduler, the reset ends the live runs, the innocent ones are resubmitted
/// (`B_RESUBMIT` grows) and only the forced render is cancelled.
///
/// A run with this non-zero must show `RND_TO` growing by about `submits / N`
/// and `BIN_TO` staying at zero.
///
/// `0` = off, which const-folds the whole branch away. Never ship non-zero.
pub(crate) const V3D_ABLATE_FORCE_RND_TO_EVERY: u32 = 0;
/// Render arms seen while `V3D_ABLATE_FORCE_RND_TO_EVERY` is non-zero, the
/// modulo base for the knob above. Reads 0 in a shipping build.
pub(crate) static V3D_ABLATE_RENDER_ARMS: AtomicU32 = AtomicU32::new(0);
/// Render phases that actually took the forced-timeout branch. Reported as
/// `ABL_RTO=<every>/<forced>` on the `submit_cl[#N] MODE=` line, so the
/// `counters` file shows whether the knob was live.
pub(crate) static V3D_ABLATE_FORCED_RND_TO: AtomicU32 = AtomicU32::new(0);
/// The CSD analog of `V3D_ABLATE_FORCE_RND_TO_EVERY`: the Nth CSD run is left
/// without its CFG writes (`csd_run`), so no CSDDONE comes and the CSD
/// scheduler's timeout resets. `0` ships.
pub(crate) const V3D_ABLATE_FORCE_CSD_TO_EVERY: u32 = 0;
/// CSD dispatches seen while the knob above is non-zero (its modulo base).
pub(crate) static V3D_ABLATE_CSD_ARMS: AtomicU32 = AtomicU32::new(0);
/// The TFU analog: the Nth run is left unarmed (`tfu_arm`), so the scheduler's
/// own timeout fires and `tfu_timedout` runs its reset. `0` ships.
pub(crate) const V3D_ABLATE_FORCE_TFU_TO_EVERY: u32 = 0;
/// TFU arms seen while the knob above is non-zero (its modulo base).
pub(crate) static V3D_ABLATE_TFU_ARMS: AtomicU32 = AtomicU32::new(0);
/// The bin analog. The Nth bin run is
/// published but left unarmed (`cl_bin_arm`), so no FLDONE comes and the bin
/// scheduler's timeout resets; its render then fails on the bin's error
/// without touching the hardware (deviation DEV-8). Its timeout line ends
/// with `forced=`. `0` ships.
pub(crate) const V3D_ABLATE_FORCE_BIN_TO_EVERY: u32 = 0;
/// Bin arms seen while the knob above is non-zero (its modulo base).
pub(crate) static V3D_ABLATE_BIN_ARMS: AtomicU32 = AtomicU32::new(0);
/// Test knob: the unbind's drain bound in ms. Non-zero replaces
/// `PIGRA_V3D_SCHED_UNBIND_DRAIN_MS` (`sched_shim.c`
/// `pigra_v3d_sched_unbind`), so that an unbind under load finds a run still
/// on the hardware and takes its GPU reset (deviation DEV-66), rarely reached
/// at the shipping bound; the probe then prints `ABLATION: unbind drain bound
/// <n> ms`. `0` ships.
pub(crate) const V3D_ABLATE_UNBIND_DRAIN_MS: u32 = 0;
/// The knob above, for the C shim.
///
/// # Safety
///
/// No precondition: no arguments, returns a constant; any context.
#[unsafe(no_mangle)]
pub(crate) extern "C" fn pigra_v3d_rs_ablate_unbind_drain_ms() -> u32 {
    V3D_ABLATE_UNBIND_DRAIN_MS
}
/// The shared body of the four `V3D_ABLATE_FORCE_*_TO_EVERY` knobs (render,
/// CSD, TFU, bin): count this arm on `arms` and report whether it is the Nth. With
/// `every` at its shipping `0` it returns `false` before touching `arms`, so
/// the counter reads 0 in a shipping build and the call const-folds away.
#[inline(always)]
fn ablate_force_timeout(every: u32, arms: &AtomicU32) -> bool {
    if every == 0 {
        return false;
    }
    let arm_n = arms.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    arm_n % every == 0
}

// SUBMIT_TFU diagnostic counters, same shape as the SUBMIT_CL block.
pub(crate) static SUBMIT_TFU_ENTRIES: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_TFU_OK: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_TFU_VALID_FLAGS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_TFU_VALID_SYNC: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_TFU_ERR_ENODEV: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_TFU_ERR_TIMEOUT: AtomicU32 = AtomicU32::new(0);
/// TFU jobs submitted with at least one pending dependency, and those
/// dependencies: `DEP_J`/`DEP_F` on the `submit_tfu[#N]` line, counted by
/// `submit_tfu` as the job's in-syncs and its BOs' implicit fences are added
/// (`SchedJob::add_syncobj`, `pigra_v3d_submit`).
pub(crate) static SUBMIT_TFU_DEP_JOBS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_TFU_DEP_FENCES: AtomicU32 = AtomicU32::new(0);
/// The implicit dependencies alone, `IMPL_F` on the `submit_tfu[#N]` line: the
/// pending fences on the job's BOs, of every producer. `DEP_J`/`DEP_F` also
/// count the explicit in-syncs, so only this field shows that the implicit
/// path added a fence.
pub(crate) static SUBMIT_TFU_IMPL_FENCES: AtomicU32 = AtomicU32::new(0);

// SUBMIT_CSD diagnostic counters, same shape as the SUBMIT_TFU block.
pub(crate) static SUBMIT_CSD_ENTRIES: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CSD_OK: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CSD_VALID_PAD: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CSD_VALID_FLAGS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CSD_VALID_EXT: AtomicU32 = AtomicU32::new(0);
/// SUBMIT_CSD's perfmon refusals, apart from `EXT`
/// (as `SUBMIT_CL_VALID_PERFMON`). `PERFMON=` on the `submit_csd[#N]` line.
pub(crate) static SUBMIT_CSD_VALID_PERFMON: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CSD_ERR_ENODEV: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CSD_ERR_TIMEOUT: AtomicU32 = AtomicU32::new(0);
// Not an error: a legitimately empty dispatch (some workgroup count == 0,
// per the `v3d_sched.c` 7.2 guard mirrored in `pigra_v3d_rs_csd_dispatches`),
// counted so the skip is observable rather than silent.
pub(crate) static SUBMIT_CSD_SKIPPED_ZERO_WGS: AtomicU32 = AtomicU32::new(0);
/// CSD jobs with at least one pending dependency (legacy `in_sync` or
/// MULTI_SYNC `wait_stage == V3D_CSD`, and the BOs' implicit fences), counted
/// at submission as they are added (`csd_count_deps`; an INDIRECT_CSD's
/// dependency on its own CPU job is not counted).
pub(crate) static SUBMIT_CSD_DEP_WAITS: AtomicU32 = AtomicU32::new(0);
/// Those dependencies, `DEP_F` on the `submit_csd[#N]` line (`DEP_WAITS` is
/// that line's `DEP_J`).
pub(crate) static SUBMIT_CSD_DEP_FENCES: AtomicU32 = AtomicU32::new(0);
/// `SUBMIT_TFU_IMPL_FENCES` for SUBMIT_CSD: the implicit half of `DEP_F`,
/// `IMPL_F` on the `submit_csd[#N]` line.
pub(crate) static SUBMIT_CSD_IMPL_FENCES: AtomicU32 = AtomicU32::new(0);
/// SUBMIT_CSD calls whose legacy `args.out_sync` (no MULTI_SYNC) resolved to a
/// syncobj and got the clean job's finished fence before the return: upstream
/// `v3d_attach_fences_and_unlock_reservation` (7.2 `v3d_submit.c:368-374`).
/// Rises under gallium compute (`submit.out_sync = v3d->out_sync`, mesa
/// `v3dx_draw.c:1572`); v3dv always uses MULTI_SYNC.
pub(crate) static SUBMIT_CSD_LEGACY_OUT_SYNC: AtomicU32 = AtomicU32::new(0);
/// SUBMIT_CL calls whose legacy `args.out_sync` (no MULTI_SYNC) resolved and
/// got the job's user-visible fence attached (7.2 `v3d_submit.c:1078`,
/// `:367-375`). Rises under any gallium GL client (mesa `v3d_job.c:674`);
/// v3dv uses MULTI_SYNC.
pub(crate) static SUBMIT_CL_LEGACY_OUT_SYNC: AtomicU32 = AtomicU32::new(0);
/// Same for SUBMIT_TFU (7.2 `v3d_submit.c:1168`); rises under gallium TFU
/// blits / mipmap generation (mesa `v3dx_tfu.c:101`).
pub(crate) static SUBMIT_TFU_LEGACY_OUT_SYNC: AtomicU32 = AtomicU32::new(0);

// ---------------------------------------------------------------------------
// SUBMIT_CPU counters, printed on the `submit_cpu[#N]` line of the `counters`
// debugfs file. `SUBMIT_CPU_OK_BY_TYPE[t-1]` covers t in 1..=6 (CpuJobType
// repr).
// ---------------------------------------------------------------------------
pub(crate) static SUBMIT_CPU_ENTRIES: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_OK: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_VALID_FLAGS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_VALID_EXT: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_VALID_BO_COUNT: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_ERR_VMAP: AtomicU32 = AtomicU32::new(0);
/// CPU jobs with at least one pending dependency and those dependencies:
/// `DEP_J`/`DEP_F` on the `submit_cpu[#N]` line, counted at submission as they
/// are added (`submit_cpu_jobs`),
/// the MULTI_SYNC in-syncs of `wait_stage == V3D_CPU` and the BOs' implicit
/// fences.
pub(crate) static SUBMIT_CPU_DEP_JOBS: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_DEP_FENCES: AtomicU32 = AtomicU32::new(0);
/// `SUBMIT_TFU_IMPL_FENCES` for SUBMIT_CPU: `IMPL_F` on
/// the `submit_cpu[#N]` line, the implicit half of `DEP_F`, counted in
/// `submit_cpu_jobs`.
pub(crate) static SUBMIT_CPU_IMPL_FENCES: AtomicU32 = AtomicU32::new(0);
pub(crate) static SUBMIT_CPU_OK_BY_TYPE: [AtomicU32; 6] = [
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
];

/// One-shot guard: a single `dev_verbose!` of `args.*` on the first validation
/// reject of a module load.
static SUBMIT_CL_VALID_FIRST_DUMP: AtomicBool = AtomicBool::new(false);

fn maybe_dump_first_valid_reject(drm_dev: &PigraV3dDevice, args: &DrmV3dSubmitCl, path: &str) {
    if !SUBMIT_CL_VALID_FIRST_DUMP.swap(true, Ordering::AcqRel) {
        // SAFETY: the live gate keeps the device bound for the ioctl.
        let bound = unsafe { parent_dev(drm_dev).as_bound() };
        dev_verbose!(
            bound,
            "pigra-v3d: submit_cl FIRST validation reject [{}]: bo_handle_count={} bcl=[0x{:x},0x{:x}] rcl=[0x{:x},0x{:x}] qma=0x{:x} qms={} qts=0x{:x} flags=0x{:x} extensions=0x{:x} perfmon_id={} pad={}\n",
            path,
            args.bo_handle_count,
            args.bcl_start, args.bcl_end,
            args.rcl_start, args.rcl_end,
            args.qma, args.qms, args.qts,
            args.flags, args.extensions, args.perfmon_id, args.pad,
        );
    }
}

/// The `MODE=` value of the second `submit_cl[#N]` line: a constant, kept as
/// the anchor by which a parser tells that line from the first.
const CL_DIAG_MODE: u32 = 4;

/// Runs `f()` with `V3D_CACHE_LOCK` held, serialising the caller against
/// every other `cache::clean`/`cache::invalidate` call site. Mirrors
/// upstream's `mutex_lock(&v3d->cache_clean_lock)` bracket around
/// `v3d_flush_l2t` and `v3d_clean_caches` (`v3d_gem.c:199`, `:220`); see
/// `V3D_CACHE_LOCK` in `driver.rs` for the reason.
///
/// If the lock is not allocated (before probe publishes it, or after the
/// teardown), `f()` runs unlocked.
pub(crate) fn with_cache_lock<R>(f: impl FnOnce() -> R) -> R {
    let raw = crate::driver::V3D_CACHE_LOCK.load(Ordering::Acquire);
    if raw.is_null() {
        return f();
    }
    // SAFETY: allocated at probe-end via `KBox::pin_init`, reclaimed only in
    // `teardown_device`. No ioctl calls this: the callers are the schedulers'
    // runs (the bin, render and CSD arms, the cache-clean job), which
    // `pigra_v3d_sched_unbind` (`drm_sched_fini`) ends before the reclaim,
    // and the runtime suspend, whose final call precedes the reclaim (after
    // it the PM core runs no callback, see the clock note in
    // `teardown_device`). So a non-null read here stays valid for the rest
    // of this call.
    let cache_mutex: &Mutex<()> = unsafe { &*raw };
    let _cache_guard = cache_mutex.lock();
    f()
}

/// Program the MMU again (`v3d_mmu_set_page_table`). An SMS reset or
/// `reset_control_reset` wipes the V3D MMU configuration (the hub MMU
/// registers then read back 0), so upstream's `v3d_reset` makes this call too.
/// It must follow every reset (a timeout's or the unbind's) before the next
/// job can fetch through the MMU: a CSD job dispatched without it never
/// completes.
///
/// Every caller (a GPU reset, a runtime resume and probe's resume tail)
/// carries on afterwards, as upstream: `v3d_reset` and `v3d_power_resume` drop
/// `v3d_mmu_set_page_table`'s return and go on to `v3d_irq_reset` /
/// `v3d_irq_enable` (`v3d_gem.c:149-150`, `v3d_power.c:94-95`). Aborting here
/// would leave the IRQ masks closed.
///
/// Neither failure is silent. A flush timeout prints upstream's own line,
/// naming the wait that expired ([`log_mmu_flush_timeout`], `v3d_mmu.c:55` /
/// `:65`, reached from `:101`). A page table not yet published has no upstream
/// twin (upstream's exists from `v3d_gem_init`, `v3d_drv.c:384`, before any
/// resume) and has a line of its own; the MMU is then left as the caller found
/// it.
/// `V3D_MMU_REPROGRAM_FAIL` counts both.
pub(crate) fn reprogram_mmu_after_reset_logged(
    dev: &kernel::device::Device,
    hub_bank: &impl crate::pigra_asm::MmioBank,
) {
    let pt_dma = crate::driver::V3D_PT_DMA.load(Ordering::Acquire);
    let scratch_dma = crate::driver::V3D_SCRATCH_DMA.load(Ordering::Acquire);
    if pt_dma == crate::driver::V3D_DMA_NONE || scratch_dma == crate::driver::V3D_DMA_NONE {
        V3D_MMU_REPROGRAM_FAIL.fetch_add(1, Ordering::Relaxed);
        dev_err!(
            dev,
            "pigra-v3d: MMU reprogram after reset failed (page table not published) — next job may fault\n"
        );
        return;
    }
    // Only the DMA addresses are published; the allocations are fields of the bind's `PigraV3dBind`, freed after the
    // teardown that clears these scalars.
    if let Err(e) = crate::v3d_mmu::init::set_page_table(
        hub_bank,
        pt_dma,
        scratch_dma,
        wait_for_100ms,
    ) {
        V3D_MMU_REPROGRAM_FAIL.fetch_add(1, Ordering::Relaxed);
        log_mmu_flush_timeout(dev, e);
    }
}

/// Upstream `v3d_reset` (7.4 `v3d_gem.c:130-156`), step for step: its two
/// lines (:134-135), `v3d_irq_disable` (:143), `v3d_idle_gca` (:145, nothing
/// for V3D 4.1 and later, `:67-68`), `v3d_reset_sms` (:146, logged and carried
/// on, [`crate::runtime_ops::reset_sms`]), `v3d_reset_v3d` (:147, `:102-111`:
/// `reset_control_reset`, then `v3d_init_hw_state`), `v3d_mmu_set_page_table`
/// (:149), `v3d_irq_reset` (:150, nothing but `v3d_irq_enable`,
/// `v3d_irq.c:348-351`) and `v3d_perfmon_resume` (`v3d_gem.c:153`: the active
/// perfmon re-armed in the counter file the reset zeroed).
/// `trace_v3d_reset_begin` / `_end` (:137, :155) are not mirrored.
///
/// The page-table write comes before `irq::enable`, where upstream has it, so
/// no MMU-violation interrupt is taken against a page table not yet written
/// back. The MMU step cannot live inside the mirror crate: the page-table and
/// scratch DMA addresses are module statics of this driver (see
/// `reprogram_mmu_after_reset_logged`).
///
/// Process context on the bind's ordered reset_wq (the callers' contract):
/// `reset_control_reset` is process-context only (`reset_shim.c`),
/// `synchronize_irq` and the overflow work's cancel sleep, and every bank
/// here is reached through `Devres::access` (a bound-device proof, no RCU
/// section), never `try_access`, whose guard is an RCU read section in which
/// nothing may sleep.
fn recovery_reset_with_mmu(
    bound: &kernel::device::Device<kernel::device::Bound>,
    hub_bank: &impl crate::pigra_asm::MmioBank,
    core_bank: &impl crate::pigra_asm::MmioBank,
    pctr: &crate::perfmon::CorePctr<'_>,
    sms_bank: &impl crate::pigra_asm::MmioBank,
) {
    // `v3d_gem.c:134-135`: `drm_err` = `dev_err` on the platform device with
    // the `[drm] *ERROR* ` prefix (`drm_print.h:614-615`, `:627-628`), so the
    // line reads as upstream's, byte for byte after the driver name. One read
    // of `V3D_ERR_STAT` (core 0), a register upstream reads here (no write).
    dev_err!(bound, "[drm] *ERROR* Resetting GPU for hang.\n");
    dev_err!(
        bound,
        "[drm] *ERROR* V3D_ERR_STAT: 0x{:08x}\n",
        core_bank.read32(crate::pigra_regs::ctl::V3D_ERR_STAT)
    );
    // `v3d_irq_disable` (7.2 `v3d_irq.c:324-344`) split at its
    // `synchronize_irq` seam (`:334-337`): mask, drain in-flight handlers,
    // then clear; otherwise a handler already inside `handle_core` could
    // write `INT_CLR` and set a latch after this clear.
    crate::mirror::irq::mask_all(hub_bank, core_bank);
    crate::driver::synchronize_v3d_irqs();
    crate::mirror::irq::clear_pending(hub_bank, core_bank, crate::pigra_regs::V3D_GEN_71);
    // Tail of `v3d_irq_disable`: `cancel_work_sync(&v3d->overflow_mem_work)`
    // (7.2 `v3d_irq.c:344`), so an OOM queued before the mask cannot program
    // BPOA/BPOS into the binner being reset. Deadlock-free: the work takes the
    // pool's mutex and then the BIN slot's spinlock, and no holder of either
    // waits on the reset_wq a reset runs on. The other pool-mutex holder, a
    // render's free (`OverflowPool::release`), frees that render's chunks
    // under it (PTE zeroing, an MMU flush that takes no lock, the IOVA
    // allocator's spin guard, the DMA free) and takes no lock a reset holds,
    // whether it runs on the free work, inside `drm_sched_stop` or on
    // system_wq.
    crate::overflow::cancel_bind_work();
    // `v3d_reset_sms` (`v3d_gem.c:146`, `:113-127`): RESET_REQUEST written to
    // REE_CS (`:119`), polled; a timeout logs upstream's line and the reset
    // goes on.
    crate::runtime_ops::reset_sms(bound, sms_bank);
    // `v3d_reset_v3d` (`:147`, `:102-111`): `reset_control_reset(v3d->reset)`
    // (`:106`). Its return is dropped upstream; here every call is counted
    // (`V3D_RESET_CONTROL_RESETS`) and an errno logged, then the reset carries
    // on as upstream (deviation DEV-89).
    V3D_RESET_CONTROL_RESETS.fetch_add(1, Ordering::Relaxed);
    let dev_raw = bound as *const kernel::device::Device<kernel::device::Bound> as *mut bindings::device;
    // SAFETY: `Device<Bound>` is `#[repr(transparent)]` over
    // `Opaque<bindings::device>` (the cast `driver.rs` probe uses), and
    // `bound` is the live bind's device, which the shim checks it against.
    // Process context, no spinlock and no RCU section held (doc above).
    let rc = unsafe { crate::driver::pigra_v3d_reset_control_reset(dev_raw) };
    if rc != 0 {
        V3D_RESET_CONTROL_FAILED.fetch_add(1, Ordering::Relaxed);
        dev_err!(bound, "pigra-v3d: reset_control_reset failed ({}); the reset goes on, as upstream's\n", rc);
    }
    // `v3d_reset_v3d` tail (`:110`): `v3d_init_hw_state` = `v3d_init_core(v3d,
    // 0)` (`:277-280`): L2TFLSTA = 0, L2TFLEND = ~0 (`:35-36`).
    crate::mirror::reset::init_core(core_bank, crate::pigra_regs::V3D_GEN_71);
    // `:149`: return dropped, as upstream; a flush timeout logs upstream's line.
    reprogram_mmu_after_reset_logged(bound, hub_bank);
    // `:150` `v3d_irq_reset`, i.e. `v3d_irq_enable` (`v3d_irq.c:303-321`) with
    // `v3d->cores` = 1: core 0's clear and masks, then the hub's.
    crate::mirror::irq::enable(hub_bank, core_bank, crate::pigra_regs::V3D_GEN_71);
    // 7.4 `v3d_gem.c:153`: `v3d_perfmon_resume` on the PCTR bank, whose
    // offsets the mirror computes at run time (`mmio_adapter::PctrBank`).
    crate::perfmon::resume(pctr);
}

/// The `submit_cl[#N]` lines of `/sys/kernel/debug/pigra_v3d/counters`
/// (`crate::driver::counters_callback`): N = the entries so far. Fields are
/// parsed by name; new ones go last.
fn write_cl_counters(f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    let entry_n = SUBMIT_CL_ENTRIES.load(Ordering::Relaxed);
    // One snapshot of the MMU violation counts feeds both
    // records. The per-client split is a record of its own
    // (`MmuViolationCounts` says why), printed only when there is one and
    // ahead of `OK=`, so the CL lines still end `OK=` + `MODE=`.
    let mmu_vio = crate::driver::MmuViolationCounts::snapshot();
    if mmu_vio.total() != 0 {
        f.write_fmt(fmt!("pigra-v3d: submit_cl[#{}] {}\n", entry_n, mmu_vio))?;
    }
    // The CL schedulers' job counters, and the overflow registry's live
    // chunks / those a render owns (each chunk is freed with its render, so
    // both return to 0 when idle). A record of its own, ahead of `OK=` like
    // the MMU split above.
    let sched = |queue, which| {
        // SAFETY: a counter read; any queue / counter index is accepted.
        unsafe { pigra_v3d_sched_counter(queue, which) }
    };
    let (pool_chunks, pool_owned) = crate::overflow::pool_snapshot();
    f.write_fmt(fmt!(
        "pigra-v3d: submit_cl[#{}] SCHED B_PUSHED={} B_RUN={} B_RESUBMIT={} B_DONE={} B_FREED={} R_PUSHED={} R_RUN={} R_RESUBMIT={} R_DONE={} R_FREED={} C_PUSHED={} C_FREED={} OOM_POOL={} OOM_OWNED={}\n",
        entry_n,
        sched(V3D_QUEUE_BIN_SCHED, SCHED_CTR_PUSHED),
        sched(V3D_QUEUE_BIN_SCHED, SCHED_CTR_RUN),
        sched(V3D_QUEUE_BIN_SCHED, SCHED_CTR_RESUBMIT),
        sched(V3D_QUEUE_BIN_SCHED, SCHED_CTR_DONE),
        sched(V3D_QUEUE_BIN_SCHED, SCHED_CTR_FREED),
        sched(V3D_QUEUE_RENDER_SCHED, SCHED_CTR_PUSHED),
        sched(V3D_QUEUE_RENDER_SCHED, SCHED_CTR_RUN),
        sched(V3D_QUEUE_RENDER_SCHED, SCHED_CTR_RESUBMIT),
        sched(V3D_QUEUE_RENDER_SCHED, SCHED_CTR_DONE),
        sched(V3D_QUEUE_RENDER_SCHED, SCHED_CTR_FREED),
        sched(V3D_QUEUE_CLEAN_SCHED, SCHED_CTR_PUSHED),
        sched(V3D_QUEUE_CLEAN_SCHED, SCHED_CTR_FREED),
        pool_chunks,
        pool_owned,
    ))?;
    // The perfmon serialization of every queue's submits
    // (sched_shim.h `PIGRA_V3D_SCHED_CTR_PM_*`), summed over the six; a
    // record of its own. A perfmon-free run reads 0
    // throughout; a live perfmon makes PM_MERGED grow with every submit.
    let pm = |which| (0..SCHED_QUEUES).map(|q| sched(q, which)).fold(0u32, u32::wrapping_add);
    f.write_fmt(fmt!(
        "pigra-v3d: submit_cl[#{}] SCHED_PM PM_SERIAL={} PM_BEHIND={} PM_MERGED={} PM_ENOMEM={}\n",
        entry_n,
        pm(SCHED_CTR_PM_SERIAL),
        pm(SCHED_CTR_PM_BEHIND),
        pm(SCHED_CTR_PM_MERGED),
        pm(SCHED_CTR_PM_ENOMEM),
    ))?;
    f.write_fmt(fmt!(
        "pigra-v3d: submit_cl[#{}] OK={} EXT={} FLAGS={} BO_COUNT={} ENODEV={} BIN_TO={} RND_TO={} MSYNC={} OUT_SYNC={} PAD={} PERFMON={} PM_CLOSE_DISARM={} PM_CLOSE_MARKER={}\n",
        entry_n,
        SUBMIT_CL_OK.load(Ordering::Relaxed),
        SUBMIT_CL_VALID_EXT.load(Ordering::Relaxed),
        SUBMIT_CL_VALID_FLAGS.load(Ordering::Relaxed),
        SUBMIT_CL_VALID_BO_COUNT.load(Ordering::Relaxed),
        SUBMIT_CL_ERR_ENODEV.load(Ordering::Relaxed),
        SUBMIT_CL_ERR_BIN_TIMEOUT.load(Ordering::Relaxed),
        SUBMIT_CL_ERR_RENDER_TIMEOUT.load(Ordering::Relaxed),
        SUBMIT_CL_MULTISYNC_OK.load(Ordering::Relaxed),
        SUBMIT_CL_LEGACY_OUT_SYNC.load(Ordering::Relaxed),
        SUBMIT_CL_VALID_PAD.load(Ordering::Relaxed),
        SUBMIT_CL_VALID_PERFMON.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_CLOSE_DISARMED.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_CLOSE_MARKER_ONLY.load(Ordering::Relaxed),
    ))?;
    let pte_segments = crate::driver::V3D_PTE_SEGMENTS.load(Ordering::Relaxed);
    let pte_bos = crate::driver::V3D_PTE_BOS.load(Ordering::Relaxed);
    // A line of its own, apart from the exit codes above; `MODE=` is its
    // anchor (`CL_DIAG_MODE`).
    f.write_fmt(fmt!(
        "pigra-v3d: submit_cl[#{}] MODE={} BIN_IN_RND={} DEP_J={} DEP_F={} PM_ARM={} PM_CAP={} ABL_RTO={}/{} F1_FLUSH={} F1_CLEAN={} TLB_FLUSH_DONE={} TLB_FLUSH_SKIPPED_SUSPENDED={} V3D_BO_IOVA_TABLE_FULL={} MMU_REPROG_FAIL={} RESUME_FULL={} RESUME_PARTIAL={} V3D_PTE_REMOVE_REJECTED={} V3D_TLB_FLUSH_TIMEOUT={} V3D_PERFMON_STOP_REJECTED={} V3D_TEE_POWER_OFF_FAIL={} V3D_BIN_SKIPPED_EMPTY_BCL={} V3D_OOM_NO_ACTIVE_JOB={} V3D_TO_PROGRESSED={} V3D_IOVA_FREE_REJECTED={} PTE_COUNT_MISMATCH={} PTE_SEGMENTS={} PTE_BOS={} PTE_SEGMENTS_PER_BO={} V3D_OOM_CHUNKS_PER_BIN_MAX={} V3D_MMU_PTB_VIOLATION={} V3D_MMU_VIOLATION={} PM_START_BUSY={} PM_IRQ_STOP={} PM_SG_DEFER={} PM_SG_BUSY={} V3D_IOVA_RANGES_MAX={}\n",
        entry_n,
        CL_DIAG_MODE,
        // Bins armed while a render ran (sched_shim.c).
        // SAFETY: a counter read.
        unsafe { pigra_v3d_sched_counter(V3D_QUEUE_BIN_SCHED, SCHED_CTR_BIN_IN_RND) },
        V3D_DEP_WAIT_JOBS.load(Ordering::Relaxed),
        V3D_DEP_WAIT_FENCES.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_ARMED.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_CAPTURED.load(Ordering::Relaxed),
        // `<every>/<forced>`; `0/0` in a shipping build.
        V3D_ABLATE_FORCE_RND_TO_EVERY,
        V3D_ABLATE_FORCED_RND_TO.load(Ordering::Relaxed),
        SUBMIT_CL_FLUSH_CACHE_JOBS.load(Ordering::Relaxed),
        SUBMIT_CL_CLEAN_FENCE_JOBS.load(Ordering::Relaxed),
        V3D_TLB_FLUSH_DONE.load(Ordering::Relaxed),
        V3D_TLB_FLUSH_SKIPPED_SUSPENDED.load(Ordering::Relaxed),
        V3D_BO_IOVA_TABLE_FULL.load(Ordering::Relaxed),
        V3D_MMU_REPROGRAM_FAIL.load(Ordering::Relaxed),
        V3D_RESUME_FULL.load(Ordering::Relaxed),
        V3D_RESUME_PARTIAL.load(Ordering::Relaxed),
        crate::driver::V3D_PTE_REMOVE_REJECTED.load(Ordering::Relaxed),
        V3D_TLB_FLUSH_TIMEOUT.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_STOP_REJECTED.load(Ordering::Relaxed),
        V3D_TEE_POWER_OFF_FAIL.load(Ordering::Relaxed),
        V3D_BIN_SKIPPED_EMPTY_BCL.load(Ordering::Relaxed),
        crate::overflow::V3D_OOM_NO_ACTIVE_JOB.load(Ordering::Relaxed),
        V3D_TO_PROGRESSED.load(Ordering::Relaxed),
        // `PTE_SEGMENTS_PER_BO` is the integer quotient of the two raw
        // totals printed before it.
        crate::driver::V3D_IOVA_FREE_REJECTED.load(Ordering::Relaxed),
        crate::driver::V3D_PTE_COUNT_MISMATCH.load(Ordering::Relaxed),
        pte_segments,
        pte_bos,
        pte_segments.checked_div(pte_bos).unwrap_or(0),
        // Per-bin chunk high-water (`MAX_CHUNKS` sizing).
        crate::overflow::V3D_OOM_CHUNKS_PER_BIN_MAX.load(Ordering::Relaxed),
        // The PTB's MMU violations, then those of every client.
        mmu_vio.of(crate::driver::V3D_MMU_PTB_CLIENT),
        mmu_vio.total(),
        // The 7.4 start's WARN_ON_ONCE(active) (must be 0) and the stops
        // from the job's hard IRQ.
        crate::perfmon::V3D_PERFMON_START_BUSY.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_IRQ_STOPS.load(Ordering::Relaxed),
        // SET_GLOBAL's deferred arms (device not active,
        // v3d_perfmon.c:582-588) and its EBUSYs on a job's active perfmon
        // (:574-577).
        crate::perfmon::V3D_PERFMON_SG_DEFERRED.load(Ordering::Relaxed),
        crate::perfmon::V3D_PERFMON_SG_BUSY.load(Ordering::Relaxed),
        // Deviation DEV-131: the most free ranges the IOVA
        // list held this bind, of its fixed capacity drm_mm does not have.
        crate::driver::V3D_IOVA_ALLOC.free_ranges_peak(),
    ))
}

/// Every submit queue's lines of `/sys/kernel/debug/pigra_v3d/counters`, in
/// the file's order: the CL block, then TFU, CSD and CPU
/// (`crate::driver::counters_callback` adds the core IRQ line).
pub(crate) fn write_submit_counters(f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    write_cl_counters(f)?;
    write_tfu_counters(f)?;
    write_csd_counters(f)?;
    write_cpu_counters(f)
}

fn submit_cl(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dSubmitCl,
) -> Result {
    // The `submit_cl[#N]` lines' N ([`write_cl_counters`]).
    SUBMIT_CL_ENTRIES.fetch_add(1, Ordering::Relaxed);
    // `pad` must be zero (upstream v3d_submit.c:1094-1095 EINVAL). `perfmon_id`
    // is checked after the job setup, at upstream's place; extensions are
    // walked below.
    if args.pad != 0 {
        // upstream-silent: v3d_submit.c:1094-1095 refuses `pad` with no line.
        SUBMIT_CL_VALID_PAD.fetch_add(1, Ordering::Relaxed);
        maybe_dump_first_valid_reject(drm_dev, args, "PAD");
        return Err(EINVAL);
    }
    // Upstream v3d_submit.c:1097-1102: flags must be a subset of
    // (FLUSH_CACHE | SUBMIT_EXTENSION); anything else is EINVAL.
    if args.flags & !(DRM_V3D_SUBMIT_CL_FLUSH_CACHE | DRM_V3D_SUBMIT_EXTENSION) != 0 {
        SUBMIT_CL_VALID_FLAGS.fetch_add(1, Ordering::Relaxed);
        maybe_dump_first_valid_reject(drm_dev, args, "FLAGS");
        // 7.2 v3d_submit.c:1100: every refusal, not only the first one per
        // load that the dump above reports.
        crate::driver::drm_dbg(
            parent_dev(drm_dev),
            format_args!("invalid flags: {}\n", args.flags as i32),
        );
        return Err(EINVAL);
    }

    // Extension chain walk. As upstream (7.4 v3d_submit.c:1104-1110),
    // `args->extensions` set without the flag is silently ignored.
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    let (mut out_syncs, waits) = if args.flags & DRM_V3D_SUBMIT_EXTENSION != 0 {
        let (g, w) =
            parse_submit_extensions(parent_dev(drm_dev), raw_file, args.extensions).map_err(|e| {
                SUBMIT_CL_VALID_EXT.fetch_add(1, Ordering::Relaxed);
                maybe_dump_first_valid_reject(drm_dev, args, "EXT");
                // 7.2 v3d_submit.c:1107.
                crate::driver::drm_dbg(
                    parent_dev(drm_dev),
                    format_args!("Failed to get extensions.\n"),
                );
                e
            })?;
        // The waits become the bin's or the render's scheduler dependencies
        // below (`SchedJob::add_syncobj`; upstream's `se->wait_stage ==
        // job->queue`, v3d_submit.c:218-235); a wait in the client's thread
        // would defeat the bin/render overlap.
        SUBMIT_CL_MULTISYNC_OK.fetch_add(1, Ordering::Relaxed);
        (g, w)
    } else {
        (OutSyncGuard::new(), None)
    };
    // The legacy single out-sync, looked up right after the extensions and
    // before any job (7.4 v3d_submit.c:1112-1117): a handle that does not
    // resolve is -ENOENT. Ignored under MULTI_SYNC (:1112-1113). Kept in the
    // out-syncs as their `single`, upstream's one pointer `sync_out` (:1085),
    // so the one `attach_fence` below gives it the last fence and every
    // earlier error return puts it unsignalled (`v3d_submit_put_post_deps`,
    // :563-577).
    let mut legacy_out_sync = false;
    if waits.is_none() && args.out_sync != 0 {
        // SAFETY: `raw_file` is live for the ioctl; `drm_syncobj_find`.
        let sobj = unsafe { pigra_v3d_syncobj_get(raw_file, args.out_sync) };
        if sobj.is_null() {
            // upstream-silent: 7.4 v3d_submit.c:1115-1116 returns -ENOENT with no line.
            return Err(ENOENT);
        }
        out_syncs.single = core::ptr::NonNull::new(sobj);
        legacy_out_sync = true;
    }

    // The CL as upstream's chain of drm_sched jobs, `v3d_submit_cl_ioctl`
    // step for step. A bin job only when `bcl_start != bcl_end` (:1119); its
    // in-syncs, then the render job's (`v3d_job_add_syncobjs`, :201-238:
    // legacy `in_sync_bcl` / `in_sync_rcl`, or MULTI_SYNC's `in_syncs` for the
    // job whose queue is `wait_stage`); the BOs belong to the render (:1148-1155; no implicit dependency for the
    // bin); a cache-clean job with its own BO references when FLUSH_CACHE
    // (:1157-1166).
    let fd = file.inner().get_ref();
    let has_bin = args.bcl_start != args.bcl_end;
    let cl = crate::mirror::submit::SubmitCl {
        bcl_start: args.bcl_start,
        bcl_end: args.bcl_end,
        rcl_start: args.rcl_start,
        rcl_end: args.rcl_end,
        qma: args.qma,
        qms: args.qms,
        qts: args.qts,
        flush_cache: args.flags & DRM_V3D_SUBMIT_CL_FLUSH_CACHE != 0,
    };
    let render_id = V3D_NEXT_RENDER_ID.fetch_add(1, Ordering::Relaxed);
    let enodev = |e: &Error| {
        if *e == ENODEV {
            SUBMIT_CL_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        }
    };
    let mut explicit: u32 = 0;
    let bin_job = if has_bin {
        let job = SchedJob::init::<ClBin>(&fd.sched, raw_file, &fd.client_stats)
            .inspect_err(enodev)?;
        match &waits {
            None if args.in_sync_bcl != 0 => explicit += job.add_syncobj(raw_file, args.in_sync_bcl)?,
            Some(w) if w.wait_stage == crate::uapi::V3D_QUEUE_BIN => {
                for_each_multisync_wait(parent_dev(drm_dev), w, |handle| {
                    explicit += job.add_syncobj(raw_file, handle)?;
                    Ok(())
                })?;
            }
            _ => {}
        }
        Some(job)
    } else {
        V3D_BIN_SKIPPED_EMPTY_BCL.fetch_add(1, Ordering::Relaxed);
        None
    };
    let render_job = SchedJob::init::<ClRender>(&fd.sched, raw_file, &fd.client_stats)
        .inspect_err(enodev)?;
    match &waits {
        None if args.in_sync_rcl != 0 => explicit += render_job.add_syncobj(raw_file, args.in_sync_rcl)?,
        Some(w) if w.wait_stage == crate::uapi::V3D_QUEUE_RENDER => {
            for_each_multisync_wait(parent_dev(drm_dev), w, |handle| {
                explicit += render_job.add_syncobj(raw_file, handle)?;
                Ok(())
            })?;
        }
        _ => {}
    }

    // Require at least one BO: upstream `v3d_lookup_bos` (7.4
    // v3d_submit.c:93-96), after the in-syncs (:1132-1133, :1151): a dangling
    // in-sync is refused first. No upper bound beyond the allocation of the
    // lookup below, which returns ENOMEM.
    if args.bo_handle_count == 0 {
        SUBMIT_CL_VALID_BO_COUNT.fetch_add(1, Ordering::Relaxed);
        maybe_dump_first_valid_reject(drm_dev, args, "BO_COUNT");
        // `drm_warn(&job->v3d->drm, ...)` (v3d_submit.c:93-95).
        dev_warn!(parent_dev(drm_dev), "[drm] Rendering requires BOs\n");
        return Err(EINVAL);
    }

    // v3d_lookup_bos (v3d_submit.c:87-103): the render job's references,
    // held until its free (`v3d_job_free`, v3d_submit.c:136-140), from one
    // `drm_gem_objects_lookup` (drm_gem.c:835-870): the handle array copied
    // from userspace and every handle resolved under one `table_lock`,
    // ENOENT for one that does not resolve (zero included), silently as
    // upstream.
    let count = args.bo_handle_count as usize;
    // Upstream passes `job->bo_count` (u32) as the callee's `int count`
    // (v3d_submit.c:100-102); a count past `int` cannot be allocated there (ENOMEM).
    let count_int = core::ffi::c_int::try_from(count).map_err(|_| ENOMEM)?;
    let mut objs: *mut *mut bindings::drm_gem_object = core::ptr::null_mut();
    // SAFETY: `raw_file` is live for the ioctl; `bo_handles` is the
    // userspace array the callee copies (`vmemdup_array_user`); `objs` is a
    // valid out-pointer.
    let rc = unsafe {
        bindings::drm_gem_objects_lookup(
            raw_file,
            args.bo_handles as usize as *mut c_void,
            count_int,
            &mut objs,
        )
    };
    if rc != 0 {
        return Err(Error::from_errno(rc));
    }
    // SAFETY: on success `objs` is a `kvmalloc` array of `count` live GEM
    // objects with one lookup reference each (drm_gem.c:847-857); `KVmalloc`
    // frees it with `kvrealloc(.., 0)`, i.e. `kvfree`, as the callee asks;
    // `GemObjGuard` is `repr(transparent)` over the pointer and puts each
    // reference on drop.
    let bo_guards: KVVec<GemObjGuard> = unsafe { KVVec::from_raw_parts(objs.cast(), count, count) };
    // The shim's BO list: the render payload's own array, which `render`
    // takes below.
    let bos = BoList::of(&bo_guards);

    // v3d_job_reference_bos (v3d_submit.c:114-129): the clean job's own
    // references on the same BOs.
    let clean = if cl.flush_cache {
        SUBMIT_CL_FLUSH_CACHE_JOBS.fetch_add(1, Ordering::Relaxed);
        let job = SchedJob::init::<ClClean>(&fd.sched, raw_file, &fd.client_stats)
            .inspect_err(enodev)?;
        let mut clean_bos: KVec<GemObjGuard> = KVec::with_capacity(count, GFP_KERNEL)?;
        for &GemObjGuard(obj) in bo_guards.iter() {
            // SAFETY: `obj` is live (the render's guard above holds it).
            unsafe { pigra_v3d_drm_gem_object_get(obj) };
            // Cannot fail: the capacity is `count`.
            clean_bos.push(GemObjGuard(obj), GFP_KERNEL)?;
        }
        SUBMIT_CL_CLEAN_FENCE_JOBS.fetch_add(1, Ordering::Relaxed);
        // The payload in the job's own area.
        Some(job.write(ClClean { _bo_guards: clean_bos }))
    } else {
        None
    };

    // v3d_attach_perfmon_to_jobs (7.4 v3d_submit.c:1178, :322-346), at
    // upstream's place: after the BOs and the clean job, before the
    // reservations, so a submit invalid twice over gets upstream's errno.
    // Every job of the submit (bin, render and clean) holds a reference
    // (:340-344); the bin's and the render's run start it, their IRQs stop
    // it.
    let file_addr = file as *const drm::File<PigraV3dFile> as usize;
    match crate::perfmon::attach_lookup(file_addr, args.perfmon_id) {
        Ok(None) => {}
        Ok(Some(pm)) => {
            if let Some(job) = &bin_job {
                job.attach_perfmon(&pm)?;
            }
            render_job.attach_perfmon(&pm)?;
            if let Some(job) = &clean {
                job.attach_perfmon(&pm)?;
            }
        }
        Err(e) => {
            // upstream-silent: v3d_submit.c:330-337 refuses with -EAGAIN
            // (a global perfmon) or -ENOENT (not the fd's) and no line.
            SUBMIT_CL_VALID_PERFMON.fetch_add(1, Ordering::Relaxed);
            maybe_dump_first_valid_reject(drm_dev, args, "PERFMON");
            return Err(e);
        }
    }
    // The bin's and the render's payloads in their jobs' own areas:
    // upstream's `v3d_bin_job` / `v3d_render_job` fields.
    let mut chain = SchedChain::new();
    if let Some(job) = bin_job {
        chain.push(job.write(ClBin {
            cl,
            render_id,
            client_stats: fd.client_stats.clone_ref(),
            progress: Default::default(),
            forced: AtomicBool::new(false),
        }))?;
    }
    let render_index = chain.len();
    chain.push(render_job.write(ClRender {
        cl,
        render_id,
        _bo_guards: bo_guards,
        client_stats: fd.client_stats.clone_ref(),
        overflow: crate::overflow::pool_of_bind(),
        progress: Default::default(),
        forced: AtomicBool::new(false),
        armed_ns: AtomicU64::new(0),
    }))?;
    if let Some(job) = clean {
        chain.push(job)?;
    }

    // v3d_submit_lock_reservations + v3d_submit_jobs (7.4 v3d_submit.c:1182-1188):
    // the render's implicit dependencies, the last job's fence on the BOs.
    let (done, implicit) = submit_chain(chain, &[BoSet { bos, dep_job: render_index }])?;
    let implicit = implicit[0];
    // Diagnostic sum only: `explicit` is bounded by nothing but the user's
    // `in_sync_count`, so saturate rather than overflow.
    let deps = explicit.saturating_add(implicit);
    if deps > 0 {
        V3D_DEP_WAIT_JOBS.fetch_add(1, Ordering::Relaxed);
    }
    V3D_DEP_WAIT_FENCES.fetch_add(deps, Ordering::Relaxed);

    // v3d_submit_process_post_deps (7.4 v3d_submit.c:440-469): the last
    // job's finished fence in every out-syncobj, and, without MULTI_SYNC, in
    // the legacy `out_sync` resolved at entry, before the return, so Mesa's
    // `spin_wait_for_sync_file` (vk_drm_syncobj.c:238-279) finds a pending
    // fence.
    out_syncs.attach_fence(done);
    if legacy_out_sync {
        SUBMIT_CL_LEGACY_OUT_SYNC.fetch_add(1, Ordering::Relaxed);
    }
    // SAFETY: the reference `pigra_v3d_submit` handed over for this.
    unsafe { pigra_v3d_fence_put(done) };
    Ok(())
}

/// The next render job's id, the owner tag of
/// the overflow chunks its bin consumes (`overflow.rs`); 0 is the registry's
/// "no owner yet". Per module, monotonic: an id is never reused, so a render freed
/// after a rebind cannot release another bind's chunk.
static V3D_NEXT_RENDER_ID: AtomicU64 = AtomicU64::new(1);

// ---------------------------------------------------------------------------
// SUBMIT_CPU on the schedulers: upstream's
// `v3d_submit_cpu_ioctl` (v3d_submit.c:1269-1402) pushes the CPU job on the
// V3D_CPU queue (and, for INDIRECT_CSD, the chained CSD and CACHE_CLEAN jobs
// behind it, :1350-1373), and `v3d_cpu_job_run` (v3d_sched.c:675-696) runs
// the CPU function on the CPU scheduler, synchronously.

/// What an INDIRECT_CSD CPU job's run needs besides its spec: upstream's
/// `job->indirect_csd` (`.job`, `.indirect`; v3d_drv.h:436-441,
/// v3d_submit.c:718, :1331-1333): the dispatch words of the chained CSD job,
/// which it rewrites (`v3d_rewrite_csd_job_wg_counts_from_indirect`,
/// v3d_sched.c:400-444), the `indirect` uniform BO (looked up in the ioctl,
/// v3d_submit.c:718-720) and the core's IPREV for the batches-minus-one gate
/// (v3d_sched.c:426). The words are a cell the two payloads share, not a
/// pointer into the other job as upstream's `indirect_csd.job`: the lives of
/// the two C jobs are not tied (a CSD job killed by an entity kill is freed
/// later, from system_wq).
struct IndirectRun {
    cfg: Arc<CsdWords>,
    indirect_bo: GemObjGuard,
    rev: u32,
}

/// INDIRECT_CSD's chained CSD, set up in the ioctl before the shim takes any
/// lock: upstream `v3d_setup_csd_jobs_and_bos(&indirect_submit, &args,
/// NULL)` (v3d_submit.c:1320-1325): its CSD and clean jobs (`setup`) and what
/// the CPU job's run needs (`run`).
struct IndirectCsdPrep {
    setup: CsdSetup,
    run: IndirectRun,
}

/// Set up INDIRECT_CSD's chained CSD (see `IndirectCsdPrep`). `submit` is the
/// extension's inner `drm_v3d_submit_csd`: upstream ignores its out-sync,
/// extensions, flags and perfmon (`se == NULL`, no
/// `v3d_attach_perfmon_to_jobs` for it, its fences attached with
/// `out_sync = 0`, :1369-1371, :1429) and keeps its `in_sync`
/// (`csd_setup_jobs_and_bos` with `waits = None`).
fn indirect_csd_prepare(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    submit: &crate::uapi::DrmV3dSubmitCsd,
    indirect_bo: GemObjGuard,
) -> Result<IndirectCsdPrep> {
    // The chained CSD is a CSD job: counted on the `submit_csd[#N]` line.
    csd_entry_diag();
    // `indirect_bo`: looked up at parse time (`parse_cpu_submit_extensions`,
    // 7.4 v3d_submit.c:718-720).
    let cfg = Arc::new(CsdWords::new(&submit.cfg), GFP_KERNEL)?;
    let setup = csd_setup_jobs_and_bos(drm_dev, file, submit, None, cfg.clone())?;
    Ok(IndirectCsdPrep {
        setup,
        run: IndirectRun {
            cfg,
            indirect_bo,
            // `rev` is HUB_IDENT3.IPREV (upstream `v3d->rev =
            // V3D_GET_FIELD(ident3, V3D_HUB_IDENT3_IPREV)`, v3d_drv.c:436-437),
            // not HUB_IDENT1.REV, which is the ".1" already folded into
            // `ver = tver * 10 + rev = 71` (v3d_drv.c:413-415). On BCM2712
            // IDENT1.REV is 1 and IPREV is 10; the wrong one would select
            // `num_batches - 1` and drop the last batch of every indirect
            // dispatch. `info.rev` is that field, decoded once at probe by
            // `crate::mirror::probe` (`ip_rev_from_ident3`), as upstream's
            // probe sets `v3d->rev` once.
            rev: drm_dev.info.rev,
        },
    })
}

/// SUBMIT_CPU's jobs: upstream's `v3d_submit_cpu_ioctl` after its parse
/// (7.4 `v3d_submit.c:1510-1602`): the CPU job on the fd's CPU entity
/// (`:1525`; no runtime-PM reference, `:283-289`), its in-syncs (`:1552`: no
/// legacy one, the MULTI_SYNC `in_syncs` iff `wait_stage == V3D_CPU`), its
/// BOs and their bound check (`:1559-1568`), for INDIRECT_CSD the chained CSD
/// and clean jobs (`:1570-1583`), then one shim call (one
/// `v3d_submit_lock_reservations` and one `v3d_submit_jobs`, `:1585-1592`)
/// that locks every BO, adds the implicit dependencies of the CPU job's BOs
/// to it and of the CSD's BOs to the CSD job (`has_implicit_dep`,
/// `:244-255`), arms, chains and pushes cpu (then csd and clean) atomically
/// and attaches the last job's finished fence to every BO (`:421-438`). The
/// out-syncobjs get that fence (the CPU job's, or INDIRECT_CSD's clean job's)
/// before the return.
fn submit_cpu_jobs(
    drm_dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    mut job_spec: CpuJobSpec,
    out_syncs: OutSyncGuard,
    waits: Option<&MultiSyncWaits>,
    bo_handles: u64,
    bo_handle_count: u32,
) -> Result {
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    let fd = file.inner().get_ref();
    // v3d_submit_add_job (v3d_submit.c:1525): the job on the fd's CPU entity.
    // Dropped before its push, it is aborted (`SchedJob`).
    let cpu_job = SchedJob::init::<CpuRun>(&fd.sched, raw_file, &fd.client_stats)?;
    // v3d_job_add_syncobjs(&cpu_job->base, file_priv, 0, &se) (7.4 :1552,
    // :204-242): the in_sync is 0 (ignored, :214), so only a MULTI_SYNC
    // extension's `in_syncs` apply, iff `wait_stage == V3D_CPU` (:220); a
    // nonzero one that does not resolve is -ENOENT (:231-237).
    let mut explicit: u32 = 0;
    if let Some(w) = waits {
        if w.wait_stage == crate::uapi::V3D_QUEUE_CPU {
            for_each_multisync_wait(parent_dev(drm_dev), w, |handle| {
                explicit += cpu_job.add_syncobj(raw_file, handle)?;
                Ok(())
            })?;
        }
    }

    // Look up bo_handles (u32[bo_handle_count]) via drm_gem_object_lookup
    // (upstream `v3d_lookup_bos`, 7.4 v3d_submit.c:1559-1563), then refuse a
    // query or indirect offset outside its BO (`v3d_cpu_job_bounds_check`,
    // :1565-1567), both only with BOs (:1559). A CPU job touches at most 2
    // BOs (COPY_TIMESTAMP has dst + timestamp source; every other type has 1
    // or 0); the job holds them until it ends.
    let bo_guards = lookup_bo_handles(raw_file, bo_handles, bo_handle_count as usize)?;
    if bo_handle_count != 0 {
        cpu_job_bounds_check(drm_dev, &job_spec, &bo_guards)?;
    }

    // INDIRECT_CSD's chained CSD job and its clean (7.4 :1570-1583): one
    // submit with the CPU job.
    let indirect = match &mut job_spec {
        CpuJobSpec::IndirectCsd {
            submit, indirect_bo, ..
        } => {
            let bo = core::mem::replace(indirect_bo, GemObjGuard(core::ptr::null_mut()));
            Some(indirect_csd_prepare(drm_dev, file, submit, bo)?)
        }
        _ => None,
    };
    let (indirect_run, csd_setup) = match indirect {
        Some(p) => (Some(p.run), Some(p.setup)),
        None => (None, None),
    };

    // The shim's list of the CPU job's BOs: the CPU payload's own array,
    // which `run` takes below.
    let cpu_bos = BoList::of(&bo_guards);
    let job_type = job_spec.job_type();
    // The payload in the job's own area.
    let run = cpu_job.write(CpuRun {
        spec: Some(job_spec),
        job_type,
        bo_guards,
        file_addr: file as *const drm::File<PigraV3dFile> as usize,
        indirect: indirect_run,
    });
    let mut chain = SchedChain::new();
    chain.push(run)?;
    // One v3d_submit_lock_reservations and one v3d_submit_jobs over the whole
    // chain (7.4 v3d_submit.c:1585-1592): the last job's fence on every BO,
    // the CPU job's included. On an error nothing was armed, or every job was
    // pushed failed and none runs (sched_shim.h).
    let (done, implicit) = match csd_setup {
        None => submit_chain(chain, &[BoSet { bos: cpu_bos, dep_job: 0 }])?,
        Some(CsdSetup {
            csd,
            clean,
            bos: csd_bos,
            explicit: csd_explicit,
        }) => {
            chain.push(csd)?;
            chain.push(clean)?;
            let sets = [
                BoSet { bos: cpu_bos, dep_job: 0 },
                BoSet { bos: csd_bos, dep_job: 1 },
            ];
            let r = submit_chain(chain, &sets)?;
            csd_count_deps(csd_explicit, r.1[1]);
            r
        }
    };
    let implicit = implicit[0];
    // Diagnostic sum only: `explicit` is bounded by nothing but the user's
    // `in_sync_count`, so saturate rather than overflow.
    let deps = explicit.saturating_add(implicit);
    if deps > 0 {
        SUBMIT_CPU_DEP_JOBS.fetch_add(1, Ordering::Relaxed);
    }
    SUBMIT_CPU_DEP_FENCES.fetch_add(deps, Ordering::Relaxed);
    SUBMIT_CPU_IMPL_FENCES.fetch_add(implicit, Ordering::Relaxed);

    // Before the return: Mesa's `spin_wait_for_sync_file`
    // (vk_drm_syncobj.c:238-279) finds a pending fence (v3d_submit.c:368-385).
    // Takes no ownership of `done`; each syncobj takes its own.
    out_syncs.attach_fence(done);
    // SAFETY: the reference `pigra_v3d_submit` handed over for this.
    unsafe { pigra_v3d_fence_put(done) };
    Ok(())
}

/// The Rust half of one TFU job on the TFU
/// scheduler: what `v3d_tfu_job_run` writes (`job->args`, v3d_sched.c:313-328),
/// the BO references the job holds (upstream `job->bo[]`, put by
/// `v3d_job_free`, v3d_submit.c:136-140) and the fd's stats, charged when the
/// job's timeout resets the GPU (v3d_sched.c:715). Built by `submit_tfu`,
/// owned by the C job (`struct pigra_v3d_job`, sched_shim.c) from its push to
/// `pigra_v3d_rs_free`; the scheduler calls the job's ops one at a time.
struct TfuRun {
    tfu: crate::mirror::tfu::SubmitTfu,
    /// Held, never read: dropped with the payload.
    _bo_guards: KVec<GemObjGuard>,
    client_stats: ClientStats,
    /// `V3D_ABLATE_FORCE_TFU_TO_EVERY` left this run unarmed, so its
    /// timeout was forced (printed by the timeout's line).
    forced: AtomicBool,
}

/// One CL's bin job (`struct v3d_bin_job`):
/// the control-list arguments `v3d_bin_job_run` writes (v3d_sched.c:230-246),
/// its perfmon and the id of its render job, which owns the overflow chunks
/// this bin's OOMs get (`v3d_overflow_mem_work`, v3d_irq.c:76).
struct ClBin {
    cl: crate::mirror::submit::SubmitCl,
    render_id: u64,
    client_stats: ClientStats,
    progress: crate::mirror::timeout::JobProgress,
    /// `V3D_ABLATE_FORCE_BIN_TO_EVERY` left this run unarmed.
    forced: AtomicBool,
}

/// One CL's render job (`struct v3d_render_job`):
/// the arguments of `v3d_render_job_run` (v3d_sched.c:289-299), the job's BO
/// references, and the overflow chunks its bin consumed, freed by this job's
/// free (`OverflowPool::release`), upstream's `unref_list` (v3d_submit.c:153-165).
struct ClRender {
    cl: crate::mirror::submit::SubmitCl,
    render_id: u64,
    /// Held, never read: dropped with the payload.
    _bo_guards: KVVec<GemObjGuard>,
    client_stats: ClientStats,
    overflow: Option<Arc<crate::overflow::OverflowPool>>,
    progress: crate::mirror::timeout::JobProgress,
    /// `V3D_ABLATE_FORCE_RND_TO_EVERY` left this run unarmed.
    forced: AtomicBool,
    /// `ktime_get` at the last run's arm, for `elapsed_ms=` of the render
    /// timeout's line.
    armed_ns: AtomicU64,
}

/// The cache-clean job of a FLUSH_CACHE CL or of a CSD job
/// (`csd_setup_jobs_and_bos`): its own references on that job's BOs
/// (`v3d_job_reference_bos`, v3d_submit.c:114-129), so no BO is freed before
/// the clean that writes its lines back.
struct ClClean {
    /// Held, never read: dropped with the payload.
    _bo_guards: KVec<GemObjGuard>,
}

/// The dispatch words of one CSD job: upstream's
/// `csd_job->args.cfg` (`job->args = *args`, v3d_submit.c:554), which an
/// INDIRECT_CSD CPU job rewrites when it runs (v3d_sched.c:400-444) before
/// the CSD job, which depends on that job's finished fence, reads them
/// (`v3d_csd_job_run`, :374-409). Shared by the two payloads (`Arc`), atomic
/// words so neither side takes a lock: the write and the read are ordered by
/// the CPU job's fence signal, the scheduler's dependency callback and the
/// CSD job's run (`load`). A resubmitted CSD run reads the same words again.
struct CsdWords([AtomicU32; crate::mirror::cpu_job::CSD_CFG_WORDS]);

impl CsdWords {
    fn new(words: &[u32; crate::mirror::cpu_job::CSD_CFG_WORDS]) -> Self {
        CsdWords((*words).map(AtomicU32::new))
    }

    /// The words as a CSD run reads them. The CPU job's `store` happens
    /// before its finished fence signals, and the CSD job runs only after
    /// that signal reached the CSD scheduler (through the dependency
    /// callback, under the fence lock, then the run work's queue_work, or,
    /// already signalled, through `dma_fence_add_callback`'s fence lock),
    /// so the rewritten words are visible here. The Acquire fence is
    /// redundant with that chain and kept as its explicit statement.
    fn load(&self) -> [u32; crate::mirror::cpu_job::CSD_CFG_WORDS] {
        core::sync::atomic::fence(Ordering::Acquire);
        core::array::from_fn(|i| self.0[i].load(Ordering::Relaxed))
    }

    /// INDIRECT_CSD's rewrite, by the CPU job's run before its fence signals.
    fn store(&self, words: &[u32; crate::mirror::cpu_job::CSD_CFG_WORDS]) {
        for (cell, &word) in self.0.iter().zip(words.iter()) {
            cell.store(word, Ordering::Relaxed);
        }
    }
}

/// The Rust half of one CSD job on the CSD scheduler:
/// what `v3d_csd_job_run` writes (`job->args`, v3d_sched.c:378-391) and its
/// perfmon (`:394`), the BO references the job holds (upstream `job->bo[]`,
/// put by `v3d_job_free`, v3d_submit.c:136-140), the fd's stats (charged when
/// the job's timeout resets the GPU, v3d_sched.c:705) and the progress its
/// timeout judges (`job->timedout_batches`, 7.4 v3d_sched.c:371, :777-794).
struct CsdRun {
    cfg: Arc<CsdWords>,
    /// Held, never read: dropped with the payload (`csd_setup_jobs_and_bos`
    /// takes the clean job's references before it moves here).
    /// `drm_gem_objects_lookup`'s array, adopted, and the shim's BO list
    /// (`BoList`).
    _bo_guards: KVVec<GemObjGuard>,
    client_stats: ClientStats,
    progress: crate::mirror::timeout::JobProgress,
    /// `V3D_ABLATE_FORCE_CSD_TO_EVERY` left this run without its CFG writes.
    forced: AtomicBool,
}

/// The Rust half of one CPU job on the CPU scheduler:
/// upstream's `struct v3d_cpu_job` (v3d_drv.h:523-535): the parsed job,
/// taken by its one run (`v3d_cpu_job_run`, v3d_sched.c:675-696; a run that
/// returns no hardware fence is never re-run, sched_main.c:421-452), its type
/// (counted on success), the job's BOs (`job->base.bo[]`, which the CPU
/// functions map), the submitting fd's address (`job->base.file_priv`, for
/// the performance queries' perfmon lookup; compared, never dereferenced:
/// the job may outlive the fd) and INDIRECT_CSD's run-time state.
struct CpuRun {
    spec: Option<CpuJobSpec>,
    job_type: crate::mirror::cpu_job::CpuJobType,
    bo_guards: KVec<GemObjGuard>,
    file_addr: usize,
    indirect: Option<IndirectRun>,
}

/// A job's payload type. Its queue is the entity its job is on and the
/// dispatch key (`pigra_v3d_rs_run`, `JobPayload::from_raw`), its size that of
/// the area `pigra_v3d_job_init` allocates after the C job:
/// upstream's job type per queue (`v3d_job_types`, 7.4 v3d_submit.c:244-255),
/// so no job carries another queue's payload.
trait Payload {
    /// `PIGRA_V3D_QUEUE_*` (fence_shim.h) of the job that carries it.
    const QUEUE: core::ffi::c_uint;
}

impl Payload for TfuRun {
    const QUEUE: core::ffi::c_uint = V3D_QUEUE_TFU_SCHED;
}

impl Payload for ClBin {
    const QUEUE: core::ffi::c_uint = V3D_QUEUE_BIN_SCHED;
}

impl Payload for ClRender {
    const QUEUE: core::ffi::c_uint = V3D_QUEUE_RENDER_SCHED;
}

impl Payload for ClClean {
    const QUEUE: core::ffi::c_uint = V3D_QUEUE_CLEAN_SCHED;
}

impl Payload for CsdRun {
    const QUEUE: core::ffi::c_uint = V3D_QUEUE_CSD_SCHED;
}

impl Payload for CpuRun {
    const QUEUE: core::ffi::c_uint = V3D_QUEUE_CPU_SCHED;
}

/// `PIGRA_V3D_PAYLOAD_ALIGN` (sched_shim.h): the payload area's alignment.
/// `SchedJob::init` refuses, at compile time, a payload type that needs more.
const PAYLOAD_ALIGN: usize = 8;

/// A value owned in place: the payload, not its memory,
/// which is its C job's and goes with the job (`pigra_v3d_job_release`'s one
/// `kfree`). Dropping it runs the value's drop (`drop_in_place`) and frees
/// nothing.
struct InPlace<T>(*mut T);

impl<T> InPlace<T> {
    /// # Safety
    ///
    /// `p` holds a live `T` that nothing else owns, in memory that outlives
    /// the returned value.
    unsafe fn from_raw(p: *mut T) -> Self {
        InPlace(p)
    }
}

impl<T> core::ops::Deref for InPlace<T> {
    type Target = T;

    fn deref(&self) -> &T {
        // SAFETY: a live `T` this value owns, in memory that outlives it
        // (`from_raw`).
        unsafe { &*self.0 }
    }
}

impl<T> Drop for InPlace<T> {
    fn drop(&mut self) {
        // SAFETY: a live `T` this value owns (`from_raw`), dropped once,
        // here; its memory stays, the job's.
        unsafe { core::ptr::drop_in_place(self.0) };
    }
}

/// A job's Rust payload, by queue, in its C job's own area (`NewJob::write`).
/// Taken by `pigra_v3d_rs_free` after the push, or, for a job never pushed, by
/// `ChainJob`'s drop; either drops it in place.
enum JobPayload {
    Tfu(InPlace<TfuRun>),
    Bin(InPlace<ClBin>),
    Render(InPlace<ClRender>),
    Clean(InPlace<ClClean>),
    Csd(InPlace<CsdRun>),
    Cpu(InPlace<CpuRun>),
}

impl JobPayload {
    /// # Safety
    ///
    /// `rs` holds the payload of `queue` that `NewJob::write` placed in its
    /// job's area, nothing else owns it, and the job (its memory) outlives
    /// the returned value.
    unsafe fn from_raw(queue: core::ffi::c_uint, rs: *mut core::ffi::c_void) -> Option<Self> {
        // SAFETY: the caller's contract: `rs` holds a live value of that type.
        unsafe {
            match queue {
                V3D_QUEUE_TFU_SCHED => Some(JobPayload::Tfu(InPlace::from_raw(rs.cast()))),
                V3D_QUEUE_BIN_SCHED => Some(JobPayload::Bin(InPlace::from_raw(rs.cast()))),
                V3D_QUEUE_RENDER_SCHED => Some(JobPayload::Render(InPlace::from_raw(rs.cast()))),
                V3D_QUEUE_CLEAN_SCHED => Some(JobPayload::Clean(InPlace::from_raw(rs.cast()))),
                V3D_QUEUE_CSD_SCHED => Some(JobPayload::Csd(InPlace::from_raw(rs.cast()))),
                V3D_QUEUE_CPU_SCHED => Some(JobPayload::Cpu(InPlace::from_raw(rs.cast()))),
                _ => None,
            }
        }
    }
}

/// A job between `pigra_v3d_job_init` and its push (`sched_shim.h`). Dropped before
/// `submit_chain` pushes it, it is aborted (`pigra_v3d_job_abort`): upstream's
/// `v3d_submit_cleanup_jobs` (v3d_submit.c:314-319) on the ioctl's error path.
/// The abort frees the job's payload area too: a payload written there is
/// dropped first (`ChainJob`).
struct SchedJob(*mut core::ffi::c_void);

impl SchedJob {
    /// `v3d_submit_add_job` (v3d_submit.c:257-305) on the fd's entity of
    /// `T::QUEUE`, with the area for its `T` in the same allocation (`:268`):
    /// ENODEV once the unbind finished the fd's entities.
    fn init<T: Payload>(
        sched: &FileSched,
        file: *mut bindings::drm_file,
        stats: &ClientStats,
    ) -> Result<NewJob<T>> {
        // The area is `PAYLOAD_ALIGN`-aligned (sched_shim.h): a payload type
        // that needs more is refused here, at compile time.
        const { assert!(core::mem::align_of::<T>() <= PAYLOAD_ALIGN) };
        let mut job: *mut core::ffi::c_void = core::ptr::null_mut();
        let mut area: *mut core::ffi::c_void = core::ptr::null_mut();
        // SAFETY: `sched` is the fd's entity set (live while the fd is, and
        // the ioctl holds the fd); `file` is the ioctl's `drm_file`, live for
        // its duration; `stats.0` is a live reference the shim takes its own on; `job`
        // and `area` are valid out-pointers.
        let rc = unsafe {
            pigra_v3d_job_init(
                sched.0.load(Ordering::Acquire),
                file.cast(),
                T::QUEUE,
                core::mem::size_of::<T>(),
                stats.0,
                &mut job,
                &mut area,
            )
        };
        if rc != 0 {
            return Err(Error::from_errno(rc));
        }
        Ok(NewJob {
            job: SchedJob(job),
            area: area.cast(),
        })
    }

    /// One in-sync (`drm_sched_job_add_syncobj_dependency`): handle 0 is
    /// ignored, a handle that does not resolve is -ENOENT (7.4
    /// v3d_submit.c:213-217, :231-237); 1 if it added a pending fence, else 0.
    fn add_syncobj(&self, file: *mut bindings::drm_file, handle: u32) -> Result<u32> {
        // SAFETY: `self.0` is an unpushed job this ioctl owns; `file` as in `init`.
        let rc = unsafe { pigra_v3d_job_add_syncobj(self.0, file.cast(), handle) };
        if rc < 0 {
            return Err(Error::from_errno(rc));
        }
        Ok(rc as u32)
    }

    /// `v3d_attach_perfmon_to_jobs`'s `jobs[i]->perfmon = perfmon` with a
    /// reference per job (7.4 v3d_submit.c:340-344): the job's run starts the
    /// perfmon, its IRQ stops it, the submit serializes it
    /// (`v3d_serialize_for_perfmon`, :364-419), and its free puts the
    /// reference. Once per job.
    fn attach_perfmon(&self, pm: &Arc<crate::perfmon::Perfmon>) -> Result {
        let raw = crate::perfmon::job_ref(pm);
        // SAFETY: `self.0` is an unpushed job this ioctl owns; `raw` is one
        // reference, the job's on success.
        let rc = unsafe { pigra_v3d_job_attach_perfmon(self.0, raw) };
        if rc != 0 {
            // SAFETY: `raw` came from `job_ref` and the job did not take it.
            unsafe { crate::perfmon::reclaim_job_ref(raw) };
            return Err(Error::from_errno(rc));
        }
        Ok(())
    }
}

impl Drop for SchedJob {
    fn drop(&mut self) {
        // SAFETY: an unpushed job of this ioctl (`submit_chain` forgets the
        // pushed ones); a payload written in its area was dropped before
        // (`ChainJob`), so the abort's free ends nothing live.
        unsafe { pigra_v3d_job_abort(self.0) };
    }
}

/// A job of `T::QUEUE` from `SchedJob::init`, its payload
/// area not written yet. Dropped so, the job is aborted and nothing is
/// dropped in the area.
struct NewJob<T: Payload> {
    job: SchedJob,
    /// `size_of::<T>()` bytes after the C job, `PAYLOAD_ALIGN`-aligned,
    /// zeroed, freed only with the job (`pigra_v3d_job_init`).
    area: *mut T,
}

impl<T: Payload> NewJob<T> {
    /// `SchedJob::add_syncobj`.
    fn add_syncobj(&self, file: *mut bindings::drm_file, handle: u32) -> Result<u32> {
        self.job.add_syncobj(file, handle)
    }

    /// `SchedJob::attach_perfmon`.
    fn attach_perfmon(&self, pm: &Arc<crate::perfmon::Perfmon>) -> Result {
        self.job.attach_perfmon(pm)
    }

    /// The payload into the job's own area: upstream's fields of the queue's
    /// job type, in the job's one allocation (7.4 v3d_submit.c:268). Cannot
    /// fail.
    fn write(self, payload: T) -> ChainJob {
        let NewJob { job, area } = self;
        // SAFETY: `area` is this unpushed job's own area (`SchedJob::init`):
        // `size_of::<T>()` bytes, aligned for `T` (`PAYLOAD_ALIGN`, checked
        // there at compile time), alive until the job's release and never
        // written before, so nothing is overwritten without its drop.
        unsafe { area.write(payload) };
        ChainJob {
            job,
            rs: area.cast(),
            queue: T::QUEUE,
        }
    }
}

/// A job with its payload in place (`NewJob::write`), for `submit_chain`, not
/// pushed yet. Its payload is dropped exactly once: by `pigra_v3d_rs_free`
/// once the job is pushed (`submit_chain` forgets it), else here: in place,
/// then the job aborted, whose release frees the memory both live in.
struct ChainJob {
    job: SchedJob,
    /// The payload `NewJob::write` placed in the job's area.
    rs: *mut core::ffi::c_void,
    queue: core::ffi::c_uint,
}

impl ChainJob {
    /// `SchedJob::attach_perfmon`.
    fn attach_perfmon(&self, pm: &Arc<crate::perfmon::Perfmon>) -> Result {
        self.job.attach_perfmon(pm)
    }
}

impl Drop for ChainJob {
    fn drop(&mut self) {
        // SAFETY: never pushed (`submit_chain` forgets the pushed ones), so
        // `rs` holds the payload of `queue` `NewJob::write` placed, which only
        // this value owns; it is dropped once, here, before `self.job` drops
        // (after this body) and its abort frees the memory.
        drop(unsafe { JobPayload::from_raw(self.queue, self.rs) });
    }
}

/// The longest chain one ioctl submits: SUBMIT_CL's bin, render and cache
/// clean (`v3d_submit_cl_ioctl`, 7.4 v3d_submit.c:1119-1176), INDIRECT_CSD's
/// cpu, csd and clean (:1570-1584). `PIGRA_V3D_SCHED_CHAIN_MAX` (sched_shim.h).
const SCHED_CHAIN_MAX: usize = 3;

/// A chain's jobs (with their payloads) on the stack: at most
/// `SCHED_CHAIN_MAX`, in push order, so a submit makes no allocation for it.
/// Items drop in push order, as a `KVec`'s do: a `ChainJob` never
/// pushed by the shim still drops its payload and aborts its job.
struct SchedChain<T> {
    /// `items[..len]` are `Some`, the rest `None`.
    items: [Option<T>; SCHED_CHAIN_MAX],
    len: usize,
}

impl<T> SchedChain<T> {
    fn new() -> Self {
        SchedChain {
            items: [const { None }; SCHED_CHAIN_MAX],
            len: 0,
        }
    }

    /// Appends `item`. A full chain refuses it with `submit_chain`'s errno
    /// for a chain past `SCHED_CHAIN_MAX`, EINVAL, and drops it.
    fn push(&mut self, item: T) -> Result {
        let slot = self.items.get_mut(self.len).ok_or(EINVAL)?;
        *slot = Some(item);
        self.len += 1;
        Ok(())
    }

    fn len(&self) -> usize {
        self.len
    }

    /// The items in push order, borrowed.
    fn iter(&self) -> impl Iterator<Item = &T> + '_ {
        self.items.iter().flatten()
    }
}

/// The most BO sets one chain has: INDIRECT_CSD's CPU job's and CSD job's
/// (7.4 v3d_submit.c:1559-1568, :1570-1575). `PIGRA_V3D_SCHED_BO_SETS_MAX`.
const SCHED_BO_SETS_MAX: usize = 2;

/// `struct pigra_v3d_bo_set` (sched_shim.h), the layout the shim reads: the
/// BOs as `struct drm_gem_object **` (as `c_void`), the job that
/// takes their implicit dependencies, and (out) how many implicit
/// dependencies were added. Every set gets the last job's finished fence (7.4
/// `v3d_submit_attach_object_fences`, v3d_submit.c:421-438).
#[repr(C)]
#[derive(Clone, Copy)]
struct SchedBoSet {
    bos: *mut *mut core::ffi::c_void,
    nbos: core::ffi::c_uint,
    dep_job: core::ffi::c_uint,
    implicit: core::ffi::c_uint,
}

/// A job's BOs as the shim's list, without a copy, as upstream hands
/// `job->bo` itself to the lock (7.4 v3d_submit.c:36-37): `len` object
/// pointers at `ptr`, a payload's own guards (`GemObjGuard` is
/// `repr(transparent)` over the pointer). Raw, not a slice: the payload is the
/// scheduler's from its job's push on and may free the array inside
/// `submit_chain`, so no reference to it may live across that push. The
/// array lives until then (no one frees a payload before its push), and the
/// shim reads it only before it (`sched_shim.h`).
#[derive(Clone, Copy)]
struct BoList {
    ptr: *const *mut bindings::drm_gem_object,
    len: usize,
}

impl BoList {
    /// The list of `guards`, taken before they move into their payload.
    fn of(guards: &[GemObjGuard]) -> Self {
        BoList {
            ptr: guards.as_ptr().cast(),
            len: guards.len(),
        }
    }
}

/// One BO set of a chain for `submit_chain`: `bos` give `chain[dep_job]`
/// their implicit dependencies (upstream `has_implicit_dep`) and get the last
/// job's finished fence.
struct BoSet {
    bos: BoList,
    dep_job: usize,
}

/// `pigra_v3d_submit` for a chain of jobs in order (each with its payload) and its BO sets, atomic as 7.4
/// `v3d_submit_jobs` (v3d_submit.c:471-530). `Ok` holds one reference on the
/// last job's finished fence (the caller puts it) and the number of implicit
/// dependencies of each set, in `sets` order. On `Err` either nothing was
/// armed (the payloads are dropped and the jobs aborted here, `ChainJob`), or
/// every job was pushed carrying the error and none runs (the scheduler frees
/// them).
fn submit_chain(
    chain: SchedChain<ChainJob>,
    sets: &[BoSet],
) -> Result<(*mut core::ffi::c_void, [u32; SCHED_BO_SETS_MAX])> {
    let n = chain.len();
    if n == 0
        || n > SCHED_CHAIN_MAX
        || sets.len() > SCHED_BO_SETS_MAX
        || sets.iter().any(|set| set.dep_job >= n)
    {
        return Err(EINVAL);
    }
    let mut c_sets = [SchedBoSet {
        bos: core::ptr::null_mut(),
        nbos: 0,
        dep_job: 0,
        implicit: 0,
    }; SCHED_BO_SETS_MAX];
    for (c_set, set) in c_sets.iter_mut().zip(sets.iter()) {
        *c_set = SchedBoSet {
            bos: set.bos.ptr.cast_mut().cast(),
            nbos: core::ffi::c_uint::try_from(set.bos.len).map_err(|_| EINVAL)?,
            // Cannot truncate: below `n`, at most `SCHED_CHAIN_MAX`.
            dep_job: set.dep_job as core::ffi::c_uint,
            implicit: 0,
        };
    }
    // The C arrays are read off the chain, which keeps the jobs.
    let mut jobs = [core::ptr::null_mut::<core::ffi::c_void>(); SCHED_CHAIN_MAX];
    let mut rs = [core::ptr::null_mut::<core::ffi::c_void>(); SCHED_CHAIN_MAX];
    for (i, job) in chain.iter().enumerate() {
        jobs[i] = job.job.0;
        rs[i] = job.rs;
    }
    let mut pushed: core::ffi::c_uint = 0;
    let mut done: *mut core::ffi::c_void = core::ptr::null_mut();
    // SAFETY: `jobs[..n]` are unpushed jobs this ioctl owns, `rs[..n]` their
    // payloads, each in its job's own area; every set's `bos` are `nbos` live
    // GEM objects, held by their payloads, in a payload's own array
    // (`BoList`), which no one frees before that payload's push and the shim
    // reads only before its push (the `drm_exec` lock and the implicit
    // dependencies). The fence attach after the push walks `drm_exec`'s
    // list, whose own reference on every locked object (7.4 drm_exec.c:169)
    // holds it until `drm_exec_fini`, so a pushed job that ends and drops its
    // payload first frees neither the objects nor anything the shim still
    // reads; the shim writes only `c_sets[..].implicit`; out-pointers valid.
    let rc = unsafe {
        pigra_v3d_submit(
            jobs.as_mut_ptr(),
            rs.as_mut_ptr(),
            n as core::ffi::c_uint,
            c_sets.as_mut_ptr(),
            sets.len() as core::ffi::c_uint,
            &mut pushed,
            &mut done,
        )
    };
    // `pushed` is 0 or `n`: the shim's all-or-nothing push (7.4
    // v3d_submit.c:503-504, :521-522). Pushed, the jobs and their payloads
    // are the scheduler's: no abort, and `pigra_v3d_rs_free` drops each
    // payload. Not pushed, each payload is dropped in place, then its job
    // aborted (`ChainJob`). Only 0 counts as not pushed: never abort a job
    // the shim may have pushed.
    if pushed == 0 {
        drop(chain);
    } else {
        core::mem::forget(chain);
    }
    if rc != 0 {
        return Err(Error::from_errno(rc));
    }
    Ok((done, c_sets.map(|set| set.implicit)))
}

/// `pigra_v3d_sched_reset_begin` / `_end`
/// (sched_shim.h) across a timeout's GPU reset, on the bind's ordered
/// reset_wq: every scheduler stopped, `bad` cancelled, the other jobs that
/// were on the hardware run again (upstream `v3d_gpu_reset_for_timeout`, 7.4
/// v3d_sched.c:696-725). The shim refuses a NULL `bad` (a WARN). No mutex:
/// the ordered queue serialises it with every other reset, the unbind's
/// included, as in 7.4 upstream. `None` when the bind takes no reset
/// any more (the unbind's reset item has run, deviation DEV-114).
struct SchedResetBracket(*mut core::ffi::c_void);

impl SchedResetBracket {
    fn begin(bad: *mut core::ffi::c_void) -> Option<Self> {
        // SAFETY: `bad` is the job whose timeout handler calls this (live:
        // the scheduler holds it across the handler).
        unsafe { pigra_v3d_sched_reset_begin(bad) }.then_some(SchedResetBracket(bad))
    }
}

impl Drop for SchedResetBracket {
    fn drop(&mut self) {
        // SAFETY: paired with the `begin` that returned true; same handler,
        // whose job `self.0` is alive across it.
        unsafe { pigra_v3d_sched_reset_end(self.0) };
    }
}

/// The bound device in a job's run, timeout or free: the
/// scheduler's process context. `teardown_device` clears `V3D_DEVICE_PTR` and
/// the banks only after `pigra_v3d_sched_unbind`, whose `drm_sched_fini`
/// stops the schedulers and waits for a run or timeout in progress.
fn sched_device<'a>() -> Result<&'a kernel::device::Device<kernel::device::Bound>> {
    let raw_dev = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    if raw_dev.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: non-null and live for the op's run (above).
    let device: &kernel::device::Device = unsafe { kernel::device::Device::from_raw(raw_dev) };
    // SAFETY: as above.
    Ok(unsafe { device.as_bound() })
}

/// The CORE bank's `Devres`, under `sched_device`'s argument.
fn sched_core_devres<'a>() -> Result<&'a Arc<CoreDevres>> {
    let raw_c = crate::driver::V3D_CORE_DEVRES.load(Ordering::Acquire);
    if raw_c.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: see `sched_device`.
    Ok(unsafe { &*raw_c })
}

/// Run of a job (sched_shim.c `pigra_v3d_run_job`): the register writes of
/// upstream's run_job (bin, render, TFU, CSD, v3d_sched.c:187-406), or the
/// whole cache clean or CPU job (:675-712). 0 or a negative errno. The
/// scheduler's process context; for a hardware queue the shim has published
/// the run's hardware fence before this call, and the IRQ signals it
/// (`pigra_v3d_sched_irq_done`). `job` is the C job (a CPU job's
/// TIMESTAMP_QUERY puts its finished fence into the query syncobjs).
///
/// No reset exclusion: a timeout's reset stops the schedulers first
/// (`SchedResetBracket`), which waits for a run in progress; the unbind's
/// reset (`pigra_v3d_rs_unbind_reset`) stops none, but runs only after every
/// entity is finished and the drain found a run still on the hardware, so
/// no run starts under it. A reset and these writes never interleave.
///
/// # Safety
///
/// `rs` is the payload of a pushed job of `queue` (`submit_chain`), not yet
/// dropped (`pigra_v3d_rs_free`), and `job` the C job that holds it in its
/// own area (alive across the op); only the shim's ops call this.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_run(
    queue: core::ffi::c_uint,
    rs: *mut core::ffi::c_void,
    job: *mut core::ffi::c_void,
) -> core::ffi::c_int {
    // SAFETY (each arm): `rs` is that queue's live payload (contract above).
    // The CPU arm's `&mut`: the scheduler runs a CPU job once (its run
    // returns no hardware fence, so no reset re-runs it, sched_main.c:421-452)
    // and no other op dereferences its payload meanwhile: its timeout returns
    // NO_HANG without touching it (`pigra_v3d_rs_timedout`), its free comes
    // after the run.
    let r = match queue {
        V3D_QUEUE_TFU_SCHED => tfu_arm(unsafe { &*rs.cast::<TfuRun>() }, job),
        V3D_QUEUE_BIN_SCHED => cl_bin_arm(unsafe { &*rs.cast::<ClBin>() }, job),
        V3D_QUEUE_RENDER_SCHED => cl_render_arm(unsafe { &*rs.cast::<ClRender>() }, job),
        V3D_QUEUE_CSD_SCHED => csd_run(unsafe { &*rs.cast::<CsdRun>() }, job),
        V3D_QUEUE_CLEAN_SCHED => cl_clean_run(),
        V3D_QUEUE_CPU_SCHED => cpu_run(unsafe { &mut *rs.cast::<CpuRun>() }, job),
        _ => Err(EINVAL),
    };
    match r {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// The zero-workgroup test of `v3d_csd_job_run` (v3d_sched.c:349-357) for
/// the CSD job whose payload is `rs`, from the shim's run before the job's
/// hardware fence and slot: the hardware takes a 0 in any of X/Y/Z as 65536
/// while userspace's maximum is 65535, so a 0 means no workgroups and nothing
/// is dispatched. `false` counts `SUBMIT_CSD_SKIPPED_ZERO_WGS`; it is not an
/// error: the job completes, and its cache clean still runs. The words are
/// read as the run reads them (`CsdWords::load`: INDIRECT_CSD's rewrite).
///
/// # Safety
///
/// `rs` is the payload of a pushed CSD job (`submit_chain`), not yet dropped
/// (`pigra_v3d_rs_free`); only the shim's run calls this.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_csd_dispatches(rs: *mut core::ffi::c_void) -> bool {
    // SAFETY: the contract above.
    let run = unsafe { &*rs.cast::<CsdRun>() };
    let cfg = run.cfg.load();
    let num_wgs_x = (cfg[0] & crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG0_NUM_WGS_X_MASK)
        >> crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG0_NUM_WGS_X_SHIFT;
    let num_wgs_y = (cfg[1] & crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_MASK)
        >> crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG1_NUM_WGS_Y_SHIFT;
    let num_wgs_z = (cfg[2] & crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_MASK)
        >> crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG2_NUM_WGS_Z_SHIFT;
    if num_wgs_x == 0 || num_wgs_y == 0 || num_wgs_z == 0 {
        SUBMIT_CSD_SKIPPED_ZERO_WGS.fetch_add(1, Ordering::Relaxed);
        return false;
    }
    true
}

/// `v3d_tfu_job_run` (7.4 v3d_sched.c:288-341) after its fence: the job's time
/// started, then the register writes.
fn tfu_arm(run: &TfuRun, job: *mut core::ffi::c_void) -> Result {
    let bound = sched_device().inspect_err(|_| {
        SUBMIT_TFU_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
    })?;
    // TFU registers are HUB registers (`V3D_WRITE`, v3d_drv.h:305).
    let raw_h = crate::driver::V3D_HUB_DEVRES.load(Ordering::Acquire);
    if raw_h.is_null() {
        SUBMIT_TFU_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        return Err(ENODEV);
    }
    // SAFETY: see `sched_device`.
    let hub_arc: &Arc<HubDevres> = unsafe { &*raw_h };
    let hub_acc = hub_arc.access(bound).map_err(|_| {
        SUBMIT_TFU_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        ENODEV
    })?;
    let hub_bank = KernelBank::new(&*hub_acc);
    // SAFETY: `job` is the C job whose run this is (`pigra_v3d_rs_run`).
    unsafe { pigra_v3d_job_start_run_stats(job) };
    // Test knob: the Nth run is left unarmed, so no IRQ comes and the
    // scheduler's timeout takes `pigra_v3d_rs_timedout`.
    // `forced` describes this run: a resubmitted run is armed again.
    let forced = ablate_force_timeout(V3D_ABLATE_FORCE_TFU_TO_EVERY, &V3D_ABLATE_TFU_ARMS);
    run.forced.store(forced, Ordering::Relaxed);
    if forced {
        return Ok(());
    }
    crate::mirror::tfu::submit_tfu_arm_v71(&hub_bank, &run.tfu);
    Ok(())
}

/// What the bin, render and CSD runs do between their slot and their register
/// writes, in upstream's order (7.4 v3d_sched.c:199, :212-213; :257, :270-271;
/// :361, :375-376): `v3d_invalidate_caches`, so the engine reads no stale L2T
/// or slice line, under `V3D_CACHE_LOCK` (`cache_clean_lock`), then
/// `v3d_job_start_stats`, then `v3d_perfmon_start` of the job's own perfmon, if
/// no global one counts. Neither the job's time nor its counters include the
/// invalidate.
///
/// # Safety
///
/// `job` is the C job whose run calls this.
unsafe fn invalidate_and_start(
    core_bank: &impl MmioBank,
    pctr: &crate::perfmon::CorePctr<'_>,
    job: *mut core::ffi::c_void,
) {
    with_cache_lock(|| crate::mirror::cache::invalidate(core_bank));
    // SAFETY: the contract above.
    unsafe { pigra_v3d_job_start_run_stats(job) };
    // SAFETY: as above.
    unsafe { crate::perfmon::start_job(pctr, job) };
}

/// `v3d_bin_job_run` (7.4 v3d_sched.c:176-237) after its slot section: the
/// cache invalidate (:199), the job's time and perfmon started (:212-213), then
/// `submit_cl_arm_bin`: QMA/QMS/QTS, QBA, QEA (:218-229). `BPOS = 0` (:196) is
/// not here: the shim writes it under the BIN slot's lock when it publishes
/// the bin (`pigra_v3d_slot_publish`). `INT_CLR` is not written here, as
/// upstream writes it only in its IRQ handler: a render may be running, and
/// its completion would be lost.
fn cl_bin_arm(bin: &ClBin, job: *mut core::ffi::c_void) -> Result {
    let bound = sched_device().inspect_err(|_| {
        SUBMIT_CL_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
    })?;
    let core_acc = sched_core_devres()?.access(bound).map_err(|_| {
        SUBMIT_CL_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        ENODEV
    })?;
    let core_bank = KernelBank::new(&*core_acc);
    // SAFETY: `job` is the C job whose run this is (`pigra_v3d_rs_run`).
    unsafe { invalidate_and_start(&core_bank, &PctrBank::new(&*core_acc), job) };
    // Test knob: the Nth bin is published but left unarmed (no write of the
    // arm, CT0QBA/CT0QEA included), so no FLDONE comes and the bin's timeout
    // fires.
    // `forced` describes this run: a resubmitted run is armed again.
    let forced = ablate_force_timeout(V3D_ABLATE_FORCE_BIN_TO_EVERY, &V3D_ABLATE_BIN_ARMS);
    bin.forced.store(forced, Ordering::Relaxed);
    if forced {
        return Ok(());
    }
    crate::mirror::submit::submit_cl_arm_bin(&core_bank, crate::pigra_regs::V3D_GEN_71, &bin.cl);
    Ok(())
}

/// `v3d_render_job_run` (7.4 v3d_sched.c:239-287): the cache invalidate
/// (:257), the job's time and perfmon started (:270-271), then
/// `submit_cl_arm_render`: QBA, QEA (:278-279). A render whose bin failed never
/// reaches this (sched_shim.c, deviation DEV-8).
fn cl_render_arm(render: &ClRender, job: *mut core::ffi::c_void) -> Result {
    let bound = sched_device().inspect_err(|_| {
        SUBMIT_CL_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
    })?;
    let core_acc = sched_core_devres()?.access(bound).map_err(|_| {
        SUBMIT_CL_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        ENODEV
    })?;
    let core_bank = KernelBank::new(&*core_acc);
    // SAFETY: `ktime_get` has no preconditions.
    render.armed_ns.store(unsafe { bindings::ktime_get() } as u64, Ordering::Relaxed);
    // SAFETY: as in `cl_bin_arm`.
    unsafe { invalidate_and_start(&core_bank, &PctrBank::new(&*core_acc), job) };
    // Test knob: the Nth render is left unarmed, so no FRDONE comes and the
    // render's timeout fires.
    // `forced` describes this run: a resubmitted run is armed again.
    let forced = ablate_force_timeout(V3D_ABLATE_FORCE_RND_TO_EVERY, &V3D_ABLATE_RENDER_ARMS);
    render.forced.store(forced, Ordering::Relaxed);
    if forced {
        V3D_ABLATE_FORCED_RND_TO.fetch_add(1, Ordering::Relaxed);
        return Ok(());
    }
    crate::mirror::submit::submit_cl_arm_render(&core_bank, crate::pigra_regs::V3D_GEN_71, &render.cl);
    Ok(())
}

/// `v3d_clean_caches` (v3d_gem.c:214-248) under `V3D_CACHE_LOCK`, with
/// upstream's line for each wait that gave up (`:235`, `:244`), both when both
/// did; the caller goes on, as upstream's (a `void`). Sleeps.
pub(crate) fn clean_caches(dev: &kernel::device::Device, core_bank: &impl MmioBank) {
    use crate::mirror::error::CacheError;
    let r = with_cache_lock(|| crate::mirror::cache::clean(core_bank, wait_for_100ms));
    if matches!(r, Err(CacheError::TmuWcfTimeout | CacheError::TmuWcfAndL2tCleanTimeout)) {
        dev_err!(dev, "[drm] *ERROR* Timeout waiting for TMU write combiner flush\n");
    }
    if matches!(r, Err(CacheError::L2tCleanTimeout | CacheError::TmuWcfAndL2tCleanTimeout)) {
        dev_err!(dev, "[drm] *ERROR* Timeout waiting for L2T clean\n");
    }
}

/// `v3d_cache_clean_job_run` (v3d_sched.c:698-712), the clean itself
/// (`v3d_clean_caches`, v3d_gem.c:194-215) under `V3D_CACHE_LOCK`; the shim
/// stamps the stats around it. A clean that does not finish is reported and
/// does not fail the job, as upstream's. The clean job of a FLUSH_CACHE CL
/// and of every CSD (`v3d_submit.c:556-560`).
fn cl_clean_run() -> Result {
    let bound = sched_device().inspect_err(|_| {
        pr_err!("pigra-v3d: cache clean with no bound device; job failed\n");
    })?;
    let core_acc = sched_core_devres()?.access(bound).map_err(|_| {
        dev_err!(bound, "pigra-v3d: cache clean with the CORE bank revoked; job failed\n");
        ENODEV
    })?;
    let core_bank = KernelBank::new(&*core_acc);
    clean_caches(bound, &core_bank);
    Ok(())
}

/// `v3d_csd_job_run` (v3d_sched.c:347-406) after its fence and the
/// zero-workgroup test (`pigra_v3d_rs_csd_dispatches`): the cache invalidate
/// (:361), the job's time and perfmon started (:375-376), then CFG1..6,
/// CFG7 = 0 and CFG0 last (:378-391) from the job's words.
///
/// A CSD runs beside bin, render and TFU, so every shared-register write here
/// is one upstream's run makes, under the lock upstream holds for it:
/// `L2TCACTL`/`SLCACTL` only through `cache::invalidate`, under
/// `V3D_CACHE_LOCK` as every other writer (`cache_clean_lock`,
/// v3d_gem.c:199, :220); PCTR only through `crate::perfmon`, under its state
/// spinlock; no `INT_CLR` (the IRQ acks, v3d_irq.c:115); the CFG registers are
/// the CSD's alone. A second run of the job (a reset's resubmit,
/// v3d_sched.c:717-722) writes the same words again, as upstream's
/// resubmitted run does.
fn csd_run(run: &CsdRun, job: *mut core::ffi::c_void) -> Result {
    let bound = sched_device().inspect_err(|_| {
        SUBMIT_CSD_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
    })?;
    // CSD registers are CORE registers (`V3D_CORE_WRITE`, v3d_sched.c:378-391).
    let core_acc = sched_core_devres()?.access(bound).map_err(|_| {
        SUBMIT_CSD_ERR_ENODEV.fetch_add(1, Ordering::Relaxed);
        ENODEV
    })?;
    let core_bank = KernelBank::new(&*core_acc);
    let cfg = run.cfg.load();
    // `job->timedout_batches = job->args.cfg[4]` (7.4 v3d_sched.c:371) and
    // `job->timedout_sg_ids = 0` (mainline d0734ce1015e, deviation DEV-135):
    // the first timeout compares against the batches queued and no supergroup.
    // Both hardware counts move when the first batch starts, so a dispatch
    // hung in it is still reset at the second timeout, about 1 s after it
    // (measured with the C driver and with this one).
    run.progress.start_csd(cfg[4]);
    // SAFETY: as in `cl_bin_arm`.
    unsafe { invalidate_and_start(&core_bank, &PctrBank::new(&*core_acc), job) };
    // Test knob: the Nth run is left without its CFG writes, so no CSDDONE
    // comes and the CSD's timeout fires.
    // `forced` describes this run: a resubmitted run is armed again.
    let forced = ablate_force_timeout(V3D_ABLATE_FORCE_CSD_TO_EVERY, &V3D_ABLATE_CSD_ARMS);
    run.forced.store(forced, Ordering::Relaxed);
    if forced {
        return Ok(());
    }
    // Upstream's write sequence (7.4 `v3d_sched.c:378-391` for ver 71), which
    // must not be reordered:
    //   1. CFG1..CFG6 (:379-380)
    //   2. CFG7 = 0 (V3D 7.1 only, :387-388)
    //   3. CFG0 last, the write that starts the dispatch (:391)
    let csd_cfg_base = crate::pigra_regs::csd::V3D_CSD_QUEUED_CFG0;
    for i in 1u32..=6 {
        core_bank.write32(csd_cfg_base + 4 * (i as usize), cfg[i as usize]);
    }
    core_bank.write32(crate::pigra_regs::csd::V3D_V7_CSD_QUEUED_CFG7, 0);
    core_bank.write32(csd_cfg_base, cfg[0]);
    Ok(())
}

/// `v3d_cpu_job_run` (v3d_sched.c:675-696) inside the shim's stats span: the
/// job's CPU function (`cpu_job_function[]`, :641-648; `run_cpu_job`), once
/// (`spec` is taken; the scheduler never runs a CPU job twice, see
/// `pigra_v3d_rs_run`). Success counts `SUBMIT_CPU_OK` and the type's
/// `SUBMIT_CPU_OK_BY_TYPE` at the run, before the job's fence signals. `job`
/// is the C job, whose finished fence TIMESTAMP_QUERY puts into its query
/// syncobjs.
fn cpu_run(run: &mut CpuRun, job: *mut core::ffi::c_void) -> Result {
    let Some(spec) = run.spec.take() else {
        pr_err!("pigra-v3d: CPU job run a second time; failed EINVAL\n");
        return Err(EINVAL);
    };
    // SAFETY: `job` is the C job whose run calls this, live across it.
    let done = unsafe { pigra_v3d_job_done_fence(job) };
    let r = run_cpu_job(spec, &run.bo_guards, run.file_addr, run.indirect.as_ref(), done);
    match r {
        Ok(()) => {
            SUBMIT_CPU_OK.fetch_add(1, Ordering::Relaxed);
            let type_idx = run.job_type as u32;
            if (1..=6).contains(&type_idx) {
                SUBMIT_CPU_OK_BY_TYPE[(type_idx - 1) as usize].fetch_add(1, Ordering::Relaxed);
            }
        }
        // Upstream's CPU functions are `void` (7.4 v3d_sched.c:400-464);
        // these fail on a vmap or the indirect workgroup arithmetic
        // (deviation DEV-1). The user's offsets are bound-checked at submit
        // (`cpu_job_bounds_check`), so the executors' own checks are
        // unreachable. The error reaches only this job's finished fence (an
        // INDIRECT_CSD's CSD then skips the hardware, sched_shim.c). Debug
        // level, as upstream refuses user arguments (v3d_submit.c:1100).
        Err(e) => {
            if let Ok(dev) = sched_device() {
                crate::driver::drm_dbg(
                    dev,
                    format_args!("CPU job type {} failed: {}\n", run.job_type as u32, e.to_errno()),
                );
            }
        }
    }
    r
}

/// Timeout of a job (sched_shim.c `pigra_v3d_timedout_job`): bin, render and
/// CSD reset only without progress (`v3d_cl_job_timedout`,
/// v3d_sched.c:727-749; `v3d_csd_job_timedout`, :777-794), the TFU always
/// (:769-775); a cache clean and a CPU job run synchronously and have no
/// timeout upstream (:820-828; deviation DEV-116): NO_HANG, their payload
/// untouched. On the timeout queue (`pigra_v3d_reset`, ordered). `true` once
/// its reset bracket ran (the job is cancelled); `false` (NO_HANG: the job
/// goes back on the pending list) when it progressed, or when the unbind
/// leaves no bind to reset (`drm_sched_fini` cancels it).
///
/// # Safety
///
/// `rs` as in `pigra_v3d_rs_run`; `job` is the C job that holds it, which the
/// scheduler keeps alive across its timeout handler.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_timedout(
    queue: core::ffi::c_uint,
    rs: *mut core::ffi::c_void,
    job: *mut core::ffi::c_void,
) -> bool {
    // SAFETY (each arm): `rs` is that queue's live payload (contract above).
    match queue {
        V3D_QUEUE_TFU_SCHED => tfu_timedout(unsafe { &*rs.cast::<TfuRun>() }, job),
        V3D_QUEUE_BIN_SCHED => cl_bin_timedout(unsafe { &*rs.cast::<ClBin>() }, job),
        V3D_QUEUE_RENDER_SCHED => cl_render_timedout(unsafe { &*rs.cast::<ClRender>() }, job),
        V3D_QUEUE_CSD_SCHED => csd_timedout(unsafe { &*rs.cast::<CsdRun>() }, job),
        _ => false,
    }
}

/// The reset every timeout shares: upstream's `v3d_gpu_reset_for_timeout`
/// (7.4 v3d_sched.c:696-725), charged to `stats`'s fd: the bracket (every
/// scheduler stopped, this job's karma raised, :703-707), the guilty job's
/// perfmon stopped without a capture (:709), the reset and both counters
/// (`sched_recovery_reset`, :712-715), then the bracket's end (the slots' runs
/// ended, every scheduler's jobs resubmitted and restarted, :717-722).
/// `report` prints the queue's line before the bracket ends.
///
/// No other reset can end this handler's run before its bracket:
/// - the six timeout handlers run one at a time on the ordered
///   `pigra_v3d_reset` queue, as upstream's on `reset_wq` (v3d_sched.c:838);
/// - a bracket's `drm_sched_stop` cancels the handler of every other queue
///   that has not started yet (`cancel_delayed_work`, sched_main.c:464;
///   `drm_sched_start` re-arms it, sched_main.c:507), so no timeout's
///   reset lands between a run and its own handler's bracket;
/// - the unbind's reset is one item on the same ordered queue that marks the
///   bind no longer resettable (deviation DEV-114), resets and ends the slots
///   (sched_shim.c `pigra_v3d_sched_unbind_reset_work`, deviation DEV-66): a
///   handler that runs after it finds no bind to reset (`None`, NO_HANG), and
///   `drm_sched_fini` cancels the job. No reset ran, so that path prints its
///   own line naming `queue` instead of `report`'s.
fn sched_timeout_reset(
    bound: &kernel::device::Device<kernel::device::Bound>,
    job: *mut core::ffi::c_void,
    stats: &ClientStats,
    queue: &str,
    report: impl Fn(),
) -> bool {
    let Some(bracket) = SchedResetBracket::begin(job) else {
        dev_err!(
            bound,
            "pigra-v3d: {} timed out during the unbind; no reset, left for drm_sched_fini\n",
            queue
        );
        return false;
    };
    sched_recovery_reset(bound, Some(stats), job);
    // Before the bracket ends: its end completes this cancelled job and
    // restarts the free work (drm_sched_start), which may free the payload
    // `report` reads before this handler returns.
    report();
    // Ends the bracket: this job cancelled, the schedulers restarted.
    drop(bracket);
    true
}

/// TFU timeout: always a reset (`v3d_tfu_job_timedout`, v3d_sched.c:769-775).
fn tfu_timedout(run: &TfuRun, job: *mut core::ffi::c_void) -> bool {
    SUBMIT_TFU_ERR_TIMEOUT.fetch_add(1, Ordering::Relaxed);
    let Ok(bound) = sched_device() else {
        pr_err!("pigra-v3d: TFU timed out with no bound device; left for drm_sched_fini\n");
        return false;
    };
    let tfu = &run.tfu;
    let forced = run.forced.load(Ordering::Relaxed);
    let stats = &run.client_stats;
    // The armed job, so a TFU config that hangs is identifiable (icfg selects
    // formats; iia/ioa are input/output IOVAs). `context_reset_counter` is
    // the fd's after this incident.
    sched_timeout_reset(bound, job, stats, "TFU", || {
        dev_err!(
            bound,
            "pigra-v3d: TFU timed out: icfg={:#x} iia={:#x} iis={:#x} ica={:#x} iua={:#x} ioa={:#x} ios={:#x} ioc={:#x} forced={} context_reset_counter={}\n",
            tfu.icfg,
            tfu.iia,
            tfu.iis,
            tfu.ica,
            tfu.iua,
            tfu.ioa,
            tfu.ios,
            tfu.ioc,
            forced,
            stats.reset_count(),
        );
    })
}

/// The CORE bank's progress snapshot of a CL thread, for a timeout's judge.
fn cl_progress_now(
    bound: &kernel::device::Device<kernel::device::Bound>,
    thread: crate::mirror::timeout::ClThread,
) -> Option<crate::mirror::timeout::ProgressSnapshot> {
    let core_acc = sched_core_devres().ok()?.access(bound).ok()?;
    let core_bank = KernelBank::new(&*core_acc);
    Some(crate::mirror::timeout::ProgressSnapshot::read_cl(&core_bank, thread))
}

/// The CORE bank's progress snapshot of the CSD (`V3D_CSD_CURRENT_CFG4`, the
/// batches left, v3d_sched.c:782, and the supergroup IDs in use of
/// `V3D_V7_CSD_EXT_STATUS`, deviation DEV-135), for its timeout's judge.
fn csd_progress_now(
    bound: &kernel::device::Device<kernel::device::Bound>,
) -> Option<crate::mirror::timeout::ProgressSnapshot> {
    let core_acc = sched_core_devres().ok()?.access(bound).ok()?;
    let core_bank = KernelBank::new(&*core_acc);
    Some(crate::mirror::timeout::ProgressSnapshot::read_csd(&core_bank))
}

/// CSD timeout (`v3d_csd_job_timedout`, 7.4 v3d_sched.c:777-794): NO_HANG
/// while the batches left or the supergroup IDs in use move, the first
/// comparison being against the batches the run queued (:371) and zero IDs,
/// else the shared reset. The IDs are mainline commit d0734ce1015e, which 7.4
/// does not have (deviation DEV-135). Neither CL streak moves:
/// `consecutive=` belongs to the CL lines; upstream keeps none.
fn csd_timedout(run: &CsdRun, job: *mut core::ffi::c_void) -> bool {
    let Ok(bound) = sched_device() else {
        pr_err!("pigra-v3d: CSD timed out with no bound device; left for drm_sched_fini\n");
        return false;
    };
    if let Some(cur) = csd_progress_now(bound) {
        if run.progress.progressed(cur) {
            V3D_TO_PROGRESSED.fetch_add(1, Ordering::Relaxed);
            return false;
        }
    }
    SUBMIT_CSD_ERR_TIMEOUT.fetch_add(1, Ordering::Relaxed);
    let forced = run.forced.load(Ordering::Relaxed);
    let stats = &run.client_stats;
    // `context_reset_counter` is the fd's after this incident (the reset,
    // when this handler runs one, comes first).
    sched_timeout_reset(bound, job, stats, "CSD", || {
        dev_err!(
            bound,
            "pigra-v3d: CSD timed out forced={} context_reset_counter={}\n",
            forced,
            stats.reset_count(),
        );
    })
}

/// Bin timeout (`v3d_bin_job_timedout`, v3d_sched.c:751-757): NO_HANG while
/// CT0CA/CT0RA move, else the shared reset. The line ends with `forced=`
/// (`V3D_ABLATE_FORCE_BIN_TO_EVERY`).
fn cl_bin_timedout(bin: &ClBin, job: *mut core::ffi::c_void) -> bool {
    let Ok(bound) = sched_device() else {
        pr_err!("pigra-v3d: binner timed out with no bound device; left for drm_sched_fini\n");
        return false;
    };
    if let Some(cur) = cl_progress_now(bound, crate::mirror::timeout::ClThread::Bin) {
        if bin.progress.progressed(cur) {
            V3D_TO_PROGRESSED.fetch_add(1, Ordering::Relaxed);
            return false;
        }
    }
    SUBMIT_CL_ERR_BIN_TIMEOUT.fetch_add(1, Ordering::Relaxed);
    // This timeout's place in the streak, before the reset decision, so the
    // branch taken leaves `consecutive=` unchanged.
    let n_bin = CONSECUTIVE_BIN_TIMEOUTS.fetch_add(1, Ordering::AcqRel) + 1;
    let forced = bin.forced.load(Ordering::Relaxed);
    let stats = &bin.client_stats;
    let (chunks, owned) = crate::overflow::pool_snapshot();
    sched_timeout_reset(bound, job, stats, "binner", || {
        dev_err!(
            bound,
            "pigra-v3d: binner timed out; ran recovery reset (consecutive={}) bcl=0x{:x}..0x{:x} oom_cum={} chunks={} owned={} oom_no_bin={} context_reset_counter={} forced={}\n",
            n_bin,
            bin.cl.bcl_start,
            bin.cl.bcl_end,
            crate::driver::CORE_IRQ_OOM.load(Ordering::Relaxed),
            chunks,
            owned,
            crate::overflow::V3D_OOM_NO_ACTIVE_JOB.load(Ordering::Relaxed),
            stats.reset_count(),
            forced,
        );
    })
}

/// Render timeout (`v3d_render_job_timedout`, v3d_sched.c:759-765): NO_HANG
/// while CT1CA/CT1RA move, else the timeout's diagnostic line and the shared
/// reset.
fn cl_render_timedout(render: &ClRender, job: *mut core::ffi::c_void) -> bool {
    let Ok(bound) = sched_device() else {
        pr_err!("pigra-v3d: render timed out with no bound device; left for drm_sched_fini\n");
        return false;
    };
    let forced = render.forced.load(Ordering::Relaxed);
    if let Some(cur) = cl_progress_now(bound, crate::mirror::timeout::ClThread::Render) {
        if render.progress.progressed(cur) {
            V3D_TO_PROGRESSED.fetch_add(1, Ordering::Relaxed);
            return false;
        }
    }
    SUBMIT_CL_ERR_RENDER_TIMEOUT.fetch_add(1, Ordering::Relaxed);
    // As the bin's: this timeout's place in the streak.
    let n = CONSECUTIVE_RENDER_TIMEOUTS.fetch_add(1, Ordering::AcqRel) + 1;
    // SAFETY: `ktime_get` has no preconditions.
    let now_ns = unsafe { bindings::ktime_get() } as u64;
    let elapsed_ms = now_ns.saturating_sub(render.armed_ns.load(Ordering::Relaxed))
        / kernel::time::NSEC_PER_MSEC as u64;
    let (chunks, owned) = crate::overflow::pool_snapshot();
    dev_err!(
        bound,
        "pigra-v3d: render timeout state: forced={} elapsed_ms={} rcl_end=0x{:x} oom_cum={} chunks={} owned={}\n",
        forced,
        elapsed_ms,
        render.cl.rcl_end,
        crate::driver::CORE_IRQ_OOM.load(Ordering::Relaxed),
        chunks,
        owned,
    );
    let stats = &render.client_stats;
    sched_timeout_reset(bound, job, stats, "render", || {
        dev_err!(
            bound,
            "pigra-v3d: render timed out; ran recovery reset (consecutive={}) context_reset_counter={}\n",
            n,
            stats.reset_count()
        );
    })
}

/// The reset of a timeout (`v3d_reset`, 7.4 v3d_sched.c:712), and of the
/// unbind, both items of the bind's ordered reset_wq: the guilty job `bad`'s
/// perfmon stopped without a capture (`v3d_perfmon_stop(v3d, job->perfmon,
/// false)`, :709; NULL `bad` for the unbind's reset, which has no guilty
/// job), `recovery_reset_with_mmu` (upstream's `v3d_reset`) and the counters
/// (`V3D_RESET_COUNTER`, the guilty fd's, :714-715; no fd for the unbind's
/// reset). `V3D_RESET_COUNTER` and `V3D_RESET_CONTROL_RESETS` move together:
/// both only past the bank checks below.
fn sched_recovery_reset(
    bound: &kernel::device::Device<kernel::device::Bound>,
    stats: Option<&ClientStats>,
    bad: *mut core::ffi::c_void,
) {
    let raw_h = crate::driver::V3D_HUB_DEVRES.load(Ordering::Acquire);
    let raw_c = crate::driver::V3D_CORE_DEVRES.load(Ordering::Acquire);
    let raw_s = crate::driver::V3D_SMS_DEVRES.load(Ordering::Acquire);
    if raw_h.is_null() || raw_c.is_null() || raw_s.is_null() {
        pr_err!("pigra-v3d: timeout reset with a bank unpublished; no reset\n");
        return;
    }
    // SAFETY: published by probe and freed by the teardown only after
    // `pigra_v3d_sched_unbind`, whose `drm_sched_fini` waits for the timeout
    // handler calling this.
    let hub_arc: &Arc<HubDevres> = unsafe { &*raw_h };
    // SAFETY: as above.
    let core_arc: &Arc<CoreDevres> = unsafe { &*raw_c };
    // SAFETY: as above.
    let sms_arc: &Arc<SmsDevres> = unsafe { &*raw_s };
    let (Ok(hub_acc), Ok(core_acc), Ok(sms_acc)) =
        (hub_arc.access(bound), core_arc.access(bound), sms_arc.access(bound))
    else {
        pr_err!("pigra-v3d: timeout reset with a bank revoked; no reset\n");
        return;
    };
    let hub_bank = KernelBank::new(&*hub_acc);
    let core_bank = KernelBank::new(&*core_acc);
    let pctr = PctrBank::new(&*core_acc);
    let sms_bank = KernelBank::new(&*sms_acc);
    if !bad.is_null() {
        // 7.4 v3d_sched.c:709, before the reset.
        // SAFETY: `bad` is the timed-out job, alive across its handler.
        unsafe { crate::perfmon::stop_job(&pctr, bad, false) };
    }
    // v3d_sched.c:712. A failed SMS reset is logged and the reset goes on, as
    // `v3d_reset_sms` (`void`).
    recovery_reset_with_mmu(bound, &hub_bank, &core_bank, &pctr, &sms_bank);
    V3D_RESET_COUNTER.fetch_add(1, Ordering::Relaxed);
    // And to the guilty fd only (v3d_sched.c:714-715).
    if let Some(stats) = stats {
        stats.reset_inc();
    }
}

/// The unbind's reset (sched_shim.c `pigra_v3d_sched_unbind`), deviation
/// DEV-66: a run still on the hardware after the unbind's drain is ended
/// before `drm_sched_fini` cancels and frees the jobs, so no free puts BOs or
/// overflow chunks under a running engine. Upstream's remove leaves such a run
/// on the engine with its BOs (`v3d_gem_destroy`, v3d_gem.c:374-381:
/// `v3d_sched_fini`, then only a WARN on `active_job`); an unbind under GL
/// load that did so hung a Pi 5. The same reset as a timeout's
/// (`sched_recovery_reset`); no fd is charged.
///
/// # Safety
///
/// Called by the unbind's reset item only, on the bind's ordered reset_wq,
/// in process context, while the GPU is powered (before the final runtime
/// suspend): the queue orders it with every timeout's reset.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_unbind_reset() {
    let Ok(bound) = sched_device() else {
        pr_err!("pigra-v3d: unbind reset with no bound device; the run is left to drm_sched_fini\n");
        return;
    };
    sched_recovery_reset(bound, None, core::ptr::null_mut());
}

/// Free of a job (sched_shim.c `pigra_v3d_job_free`, upstream `v3d_job_free`
/// / `v3d_render_job_free` / `v3d_cpu_job_free`, v3d_submit.c:130-187): the
/// payload, its BO references with it (a CPU job's query syncobjs too, when
/// it never ran); a render's overflow chunks are freed. `error` is
/// the job's finished-fence error: 0 counts a TFU in `SUBMIT_TFU_OK`, a render
/// in `SUBMIT_CL_OK` and a CSD in `SUBMIT_CSD_OK`. Process context: the
/// scheduler's, `drm_sched_fini`'s (its `cancel_job` path), or system_wq's
/// for a job an entity kill dropped (sched_entity.c:244-281). The payload is
/// dropped in place: its memory is the job's, freed by the job's release
/// after this returns.
///
/// # Safety
///
/// `rs` is a pushed job's payload of `queue`, in that job's own area, passed
/// by that job's free exactly once while the job is alive; nothing uses it
/// afterwards.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_free(
    queue: core::ffi::c_uint,
    rs: *mut core::ffi::c_void,
    error: core::ffi::c_int,
) {
    // SAFETY: the contract above.
    match unsafe { JobPayload::from_raw(queue, rs) } {
        Some(JobPayload::Tfu(run)) => {
            if error == 0 {
                SUBMIT_TFU_OK.fetch_add(1, Ordering::Relaxed);
            }
            drop(run);
        }
        Some(JobPayload::Render(render)) => {
            if error == 0 {
                SUBMIT_CL_OK.fetch_add(1, Ordering::Relaxed);
                // A CL success ends both timeout streaks.
                CONSECUTIVE_RENDER_TIMEOUTS.store(0, Ordering::Release);
                CONSECUTIVE_BIN_TIMEOUTS.store(0, Ordering::Release);
            }
            if let Some(ref pool) = render.overflow {
                pool.release(render.render_id);
            }
            drop(render);
        }
        Some(JobPayload::Csd(run)) => {
            if error == 0 {
                SUBMIT_CSD_OK.fetch_add(1, Ordering::Relaxed);
            }
            drop(run);
        }
        // The other payloads have no outcome to count: dropped in place.
        Some(JobPayload::Bin(p)) => drop(p),
        Some(JobPayload::Clean(p)) => drop(p),
        Some(JobPayload::Cpu(p)) => drop(p),
        None => pr_err!("pigra-v3d: free of a job of queue {}: no payload type; leaked\n", queue),
    }
}

/// The binner OOM work's attach, called by `pigra_v3d_sched_bin_overflow`
/// under the BIN slot's spinlock with the running bin's payload: the chunk the
/// work prepared gets this bin's render as its owner, the MMU is flushed and the
/// chunk goes into BPOA/BPOS (`v3d_irq.c:76`, `:79`, `:81-82`).
///
/// # Safety
///
/// `ctx` is the work's `crate::overflow::OomAttach`, `bin_rs` the payload of
/// the bin job in the BIN slot (alive while it is there); nothing here may
/// sleep.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_bin_overflow(
    ctx: *mut core::ffi::c_void,
    bin_rs: *mut core::ffi::c_void,
) {
    // SAFETY: the contract above.
    let (attach, bin) = unsafe { (&mut *ctx.cast::<crate::overflow::OomAttach<'_>>(), &*bin_rs.cast::<ClBin>()) };
    attach.attach(bin.render_id);
}

/// The bound device for a CPU job body that reaches the perfmon registry or
/// PCTR (`crate::perfmon`). `V3D_DEVICE_PTR` is cleared by `teardown_device`
/// only after `pigra_v3d_sched_unbind`, whose `drm_sched_fini` waits for a CPU
/// job's run in progress, so it is live while a job runs; ENODEV if not.
fn cpu_job_device<'a>() -> Result<&'a kernel::device::Device> {
    let raw_dev = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    if raw_dev.is_null() {
        pr_err!("pigra-v3d: CPU job ran with no bound device; failed ENODEV\n");
        return Err(ENODEV);
    }
    // SAFETY: non-null and live for the job's run (see above).
    Ok(unsafe { kernel::device::Device::from_raw(raw_dev) })
}

/// Body of every CPU-job type, in the CPU job's run on its scheduler:
/// `cpu_job_function[]` (v3d_sched.c:641-648). `job` is taken by value so
/// the arms can consume their `OutSyncGuard`s (`syncs.attach_fence(done)` /
/// `syncs.reset_all()` / `drop(syncs)`); `bo_guards` is borrowed: the payload
/// keeps them until the job's free. `file_addr` is the submitting fd's
/// (`CpuRun::file_addr`), `indirect` INDIRECT_CSD's run-time state, `done`
/// the job's own finished fence (borrowed, live across the run).
fn run_cpu_job(
    job: CpuJobSpec,
    bo_guards: &KVec<GemObjGuard>,
    file_addr: usize,
    indirect: Option<&IndirectRun>,
    done: *mut core::ffi::c_void,
) -> Result {
    match job {
        CpuJobSpec::TimestampQuery { offsets, syncs } => {
            // Mirrors v3d_timestamp_query (v3d_sched.c:446-464).
            let written = (|| -> Result {
                let bo0 = bo_guards.get(0).ok_or(EINVAL)?;
                let vmap0 = VmapGuard::map(bo0.0).ok_or_else(|| {
                    SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                    EINVAL
                })?;
                // SAFETY: slice not retained past this scope.
                let bytes = unsafe { vmap0.as_bytes_mut() };
                // v3d_sched.c:457: ktime_get_ns() at start of the job body.
                let now_ns = (unsafe { bindings::ktime_get() }) as u64;
                crate::mirror::cpu_job::write_timestamp_queries(bytes, &offsets[..], now_ns)
                    .map_err(|_| EINVAL)
            })();
            // v3d_sched.c:459-460: each query's syncobj gets the job's own
            // finished fence (`job->base.done_fence`), still pending here:
            // the scheduler signals it when this run returns
            // (sched_main.c:1075-1077), so a query reads available once the
            // job is done, as upstream's. Upstream's loop cannot fail; this
            // write can (a vmap; an offset past the BO is refused at submit):
            // every syncobj still gets the fence, which then carries this
            // job's error, so no query wait stays on its old fence.
            syncs.attach_fence(done);
            written
        }
        CpuJobSpec::ResetTimestampQuery {
            offset,
            count,
            syncs,
        } => {
            // Mirrors v3d_reset_timestamp_queries (v3d_sched.c:466-484).
            let bo0 = bo_guards.get(0).ok_or(EINVAL)?;
            let vmap0 = VmapGuard::map(bo0.0).ok_or_else(|| {
                SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                EINVAL
            })?;
            let bytes = unsafe { vmap0.as_bytes_mut() };
            crate::mirror::cpu_job::reset_timestamp_queries(bytes, offset, count)
                .map_err(|_| EINVAL)?;
            drop(vmap0);
            syncs.reset_all();
            Ok(())
        }
        CpuJobSpec::CopyTimestampQuery {
            layout,
            offsets,
            syncs,
        } => {
            // Mirrors v3d_copy_query_results (v3d_sched.c:505-544).
            let bo0 = bo_guards.get(0).ok_or(EINVAL)?;
            let bo1 = bo_guards.get(1).ok_or(EINVAL)?;
            let vmap_dst = VmapGuard::map(bo0.0).ok_or_else(|| {
                SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                EINVAL
            })?;
            let vmap_ts = VmapGuard::map(bo1.0).ok_or_else(|| {
                SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                EINVAL
            })?;
            let dst = unsafe { vmap_dst.as_bytes_mut() };
            let ts = unsafe { vmap_ts.as_bytes_mut() };
            for (i, &q_off) in offsets.iter().enumerate() {
                let available = syncs.is_signaled(i);
                let row = crate::mirror::cpu_job::query_row(dst, &layout, i)
                    .map_err(|_| EINVAL)?;
                crate::mirror::cpu_job::copy_timestamp_query(row, ts, q_off, available, &layout)
                    .map_err(|_| EINVAL)?;
            }
            drop(vmap_ts);
            drop(vmap_dst);
            // syncs drops via `OutSyncGuard::Drop` (put only: this path
            // reads availability but neither signals nor resets).
            drop(syncs);
            Ok(())
        }
        CpuJobSpec::IndirectCsd {
            offset,
            wg_size,
            wg_uniform_offsets,
            ..
        } => {
            // Mirrors v3d_rewrite_csd_job_wg_counts_from_indirect
            // (v3d_sched.c:400-444), writing into the chained CSD job's
            // words (upstream `&indirect_csd->job->args`, :406); that job
            // depends on this one's finished fence and reads them in its run
            // (`CsdWords`). bo_guards[0] is the workgroup-count BO
            // (`job->base.bo[0]`, :404).
            let ind = indirect.ok_or_else(|| {
                pr_err!("pigra-v3d: INDIRECT_CSD CPU job without its CSD job; failed EINVAL\n");
                EINVAL
            })?;
            let bo_wg = bo_guards.get(0).ok_or(EINVAL)?;
            let vmap_wg = VmapGuard::map(bo_wg.0).ok_or_else(|| {
                SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                EINVAL
            })?;
            // SAFETY: slice not retained past `vmap_wg`.
            let wg_bytes = unsafe { vmap_wg.as_bytes_mut() };
            let wg_counts =
                crate::mirror::cpu_job::read_wg_counts(wg_bytes, offset).map_err(|_| EINVAL)?;
            drop(vmap_wg);

            // (ver, rev) for the mirror's batches-minus-one gate
            // (v3d_sched.c:426); `rev` is IPREV (`IndirectRun::rev`). The
            // words go back whole, cfg[0..3] even for a zero count (:415-420).
            let mut words = ind.cfg.load();
            let apply_uniforms = crate::mirror::cpu_job::rewrite_csd_wg_counts(
                &mut words,
                wg_counts,
                wg_size,
                crate::pigra_regs::V3D_GEN_71,
                ind.rev,
            )
            .map_err(|_| EINVAL)?;
            ind.cfg.store(&words);

            if apply_uniforms {
                // The `indirect` uniform BO (v3d_sched.c:433-439).
                let vmap_ind = VmapGuard::map(ind.indirect_bo.0).ok_or_else(|| {
                    SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                    EINVAL
                })?;
                // SAFETY: slice not retained past `vmap_ind`.
                let words = unsafe { vmap_ind.as_u32_mut() };
                crate::mirror::cpu_job::rewrite_wg_uniforms(words, wg_uniform_offsets, wg_counts)
                    .map_err(|_| EINVAL)?;
                drop(vmap_ind);
            }
            Ok(())
        }
        CpuJobSpec::ResetPerformanceQuery {
            nperfmons,
            syncs,
            kperfmon_ids,
        } => {
            cpu_job_reset_perf(cpu_job_device()?, file_addr, nperfmons, syncs, kperfmon_ids);
            Ok(())
        }
        CpuJobSpec::CopyPerformanceQuery {
            layout,
            nperfmons,
            ncounters,
            syncs,
            kperfmon_ids,
        } => {
            // Mirrors v3d_copy_performance_query (v3d_sched.c:607-639).
            let dev = cpu_job_device()?;
            let bo0 = bo_guards.get(0).ok_or(EINVAL)?;
            let vmap_dst = VmapGuard::map(bo0.0).ok_or_else(|| {
                SUBMIT_CPU_ERR_VMAP.fetch_add(1, Ordering::Relaxed);
                EINVAL
            })?;
            // SAFETY: slice not retained past `vmap_dst`.
            let dst = unsafe { vmap_dst.as_bytes_mut() };
            for i in 0..kperfmon_ids.len() {
                let available = syncs.is_signaled(i);
                let row = crate::mirror::cpu_job::query_row(dst, &layout, i)
                    .map_err(|_| EINVAL)?;
                if available || layout.do_partial {
                    cpu_job_write_perf_row(
                        dev,
                        file_addr,
                        row,
                        &kperfmon_ids[i][..],
                        nperfmons,
                        &layout,
                    )?;
                }
                crate::mirror::cpu_job::write_perf_availability(
                    row,
                    ncounters as usize,
                    available,
                    &layout,
                )
                .map_err(|_| EINVAL)?;
            }
            drop(vmap_dst);
            // syncs drops via Drop (put only).
            drop(syncs);
            Ok(())
        }
    }
}

/// The ioctl table: 14 entries (indices 0..=13), one per v3d command nr
/// in 0x00..=0x0d.
///
/// `drm::ioctl::internal::drm_ioctl_desc` is `bindings::drm_ioctl_desc`
/// (re-exported in 6.18 `rust/kernel/drm/ioctl.rs:72`).
const IOCTLS_TABLE: [drm::ioctl::DrmIoctlDescriptor; 14] = [
    // index 0: DRM_V3D_SUBMIT_CL (nr - DRM_COMMAND_BASE = 0x40 - 0x40 = 0).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_SUBMIT_CL,
        func: Some(submit_cl_thunk),
        // 7.2 v3d_drv.c:246-251 explains why this ioctl stays DRM_AUTH.
        flags: drm::ioctl::RENDER_ALLOW | drm::ioctl::AUTH,
        name: c_str!("V3D_SUBMIT_CL").as_ptr(),
    },
    // index 1: DRM_V3D_WAIT_BO (nr - DRM_COMMAND_BASE = 0x41 - 0x40 = 1).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_WAIT_BO,
        func: Some(wait_bo_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_WAIT_BO").as_ptr(),
    },
    // index 2: DRM_V3D_CREATE_BO (nr - DRM_COMMAND_BASE = 0x42 - 0x40 = 2).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_CREATE_BO,
        func: Some(create_bo_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_CREATE_BO").as_ptr(),
    },
    // index 3: DRM_V3D_MMAP_BO (nr - DRM_COMMAND_BASE = 0x43 - 0x40 = 3).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_MMAP_BO,
        func: Some(mmap_bo_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_MMAP_BO").as_ptr(),
    },
    // index 4: DRM_V3D_GET_PARAM (nr - DRM_COMMAND_BASE = 0x44 - 0x40 = 4).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_GET_PARAM,
        func: Some(get_param_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_GET_PARAM").as_ptr(),
    },
    // index 5: DRM_V3D_GET_BO_OFFSET (nr - DRM_COMMAND_BASE = 0x45 - 0x40 = 5).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_GET_BO_OFFSET,
        func: Some(get_bo_offset_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_GET_BO_OFFSET").as_ptr(),
    },
    // index 6: DRM_V3D_SUBMIT_TFU (nr - DRM_COMMAND_BASE = 0x46 - 0x40 = 6).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_SUBMIT_TFU,
        func: Some(submit_tfu_thunk),
        // 7.2 v3d_drv.c:246-251 explains why this ioctl stays DRM_AUTH.
        flags: drm::ioctl::RENDER_ALLOW | drm::ioctl::AUTH,
        name: c_str!("V3D_SUBMIT_TFU").as_ptr(),
    },
    // index 7: DRM_V3D_SUBMIT_CSD (nr - DRM_COMMAND_BASE = 0x47 - 0x40 = 7).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_SUBMIT_CSD,
        func: Some(submit_csd_thunk),
        // 7.2 v3d_drv.c:246-251 explains why this ioctl stays DRM_AUTH.
        flags: drm::ioctl::RENDER_ALLOW | drm::ioctl::AUTH,
        name: c_str!("V3D_SUBMIT_CSD").as_ptr(),
    },
    // index 8: DRM_V3D_PERFMON_CREATE (nr = 0x48).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_PERFMON_CREATE,
        func: Some(perfmon_create_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_PERFMON_CREATE").as_ptr(),
    },
    // index 9: DRM_V3D_PERFMON_DESTROY (nr = 0x49).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_PERFMON_DESTROY,
        func: Some(perfmon_destroy_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_PERFMON_DESTROY").as_ptr(),
    },
    // index 10: DRM_V3D_PERFMON_GET_VALUES (nr = 0x4a).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_PERFMON_GET_VALUES,
        func: Some(perfmon_get_values_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_PERFMON_GET_VALUES").as_ptr(),
    },
    // index 11: DRM_V3D_SUBMIT_CPU (nr = 0x4b). Mesa's v3dv requires it.
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: crate::uapi::DRM_IOCTL_V3D_SUBMIT_CPU,
        func: Some(submit_cpu_thunk),
        // 7.2 v3d_drv.c:246-251 explains why this ioctl stays DRM_AUTH.
        flags: drm::ioctl::RENDER_ALLOW | drm::ioctl::AUTH,
        name: c_str!("V3D_SUBMIT_CPU").as_ptr(),
    },
    // index 12: DRM_V3D_PERFMON_GET_COUNTER (nr = 0x4c).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_PERFMON_GET_COUNTER,
        func: Some(perfmon_get_counter_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_PERFMON_GET_COUNTER").as_ptr(),
    },
    // index 13: DRM_V3D_PERFMON_SET_GLOBAL (nr = 0x4d).
    drm::ioctl::internal::drm_ioctl_desc {
        cmd: DRM_IOCTL_V3D_PERFMON_SET_GLOBAL,
        func: Some(perfmon_set_global_thunk),
        flags: drm::ioctl::RENDER_ALLOW,
        name: c_str!("V3D_PERFMON_SET_GLOBAL").as_ptr(),
    },
];

/// The pigra-v3d DRM driver marker type.
///
/// Both `platform::Driver` (in `driver.rs`) and `drm::Driver` (below) are
/// implemented on this same type, as the tyr driver does
/// (`drivers/gpu/drm/tyr/driver.rs`). The bind's state is
/// `platform::Driver::Data<'bound>` = [`PigraV3dBind`], because it borrows the
/// bound device (the IRQ registrations, `rust/kernel/irq/request.rs:157`, and
/// the page-table allocations, `rust/kernel/dma.rs:597-603`), and a
/// `drm::Driver` type cannot carry that lifetime.
pub(crate) struct PigraV3dDriver;

/// The DRM device's userspace registration: raw `drm_dev_register` /
/// `drm_dev_unregister`, as upstream v3d (7.4 `v3d_drv.c:442`, `:474`), not
/// the kernel's `drm::Registration`, whose drop is `drm_dev_unplug` (7.4
/// `rust/kernel/drm/driver.rs:221-236`, vc4's model). The unbind unregisters
/// at upstream's place, right after the sysfs group and before anything else
/// of the teardown, the final `pm_runtime_suspend` included (7.4
/// `v3d_drv.c:472-476`; `teardown_device`'s first steps, called with
/// [`Self::unregister`]); the reference is put last, with [`PigraV3dBind`]'s
/// last field. The drop unregisters only a device nobody unregistered, which
/// does not happen: probe never fails after `register`.
pub(crate) struct V3dDrmRegistration {
    drm: ARef<PigraV3dDevice>,
    registered: bool,
}

impl V3dDrmRegistration {
    /// Expose `unreg` to userspace (`drm_dev_register(drm, 0)`, 7.4
    /// `v3d_drv.c:442`). On failure the device was never visible and the
    /// reference taken here is put on return.
    pub(crate) fn register(unreg: drm::UnregisteredDevice<PigraV3dDriver>) -> Result<Self> {
        let drm: ARef<PigraV3dDevice> = (&*unreg).into();
        // End `UnregisteredDevice`'s "not registered while it lives"
        // invariant before registering (7.4 `drm/device.rs:140-144`).
        drop(unreg);
        // `drm::Device<T, C>` is `repr(C)` with `Opaque<drm_device>` first
        // (7.4 `drm/device.rs:274-281`), so the cast yields its `drm_device`.
        let raw = &*drm as *const PigraV3dDevice as *mut bindings::drm_device;
        // SAFETY: `raw` is live (`drm` holds a reference) and was never
        // registered (it came from an `UnregisteredDevice`); process context.
        kernel::error::to_result(unsafe { bindings::drm_dev_register(raw, 0) })?;
        Ok(Self { drm, registered: true })
    }

    /// `drm_dev_unregister(drm)` (7.4 `v3d_platform_drm_remove`,
    /// `v3d_drv.c:474`), once: the minors go, open fds stay (their ioctls meet
    /// the live gate, deviation DEV-91). Process context.
    pub(crate) fn unregister(&mut self) {
        if !core::mem::replace(&mut self.registered, false) {
            return;
        }
        // As in `register`.
        let raw = &*self.drm as *const PigraV3dDevice as *mut bindings::drm_device;
        // SAFETY: `raw` was registered by `register`, and `registered` makes
        // this the one unregister; process context (unbind).
        unsafe { bindings::drm_dev_unregister(raw) };
    }
}

impl Drop for V3dDrmRegistration {
    fn drop(&mut self) {
        self.unregister();
    }
}

/// One bind's driver data (`platform::Driver::Data<'bound>`).
#[pin_data(PinnedDrop)]
pub(crate) struct PigraV3dBind<'bound> {
    // Field order matters for Drop. Rust drops fields in declaration order,
    // after `PinnedDrop::drop` (`teardown_device`, which also unregisters the
    // DRM device first, as upstream's remove). The page table and the scratch
    // page go first, after the final suspend gated the clock: the table, then
    // the scratch page, as upstream's remove frees them (`v3d_gem_destroy`,
    // 7.4 `v3d_gem.c:389-390`, then `v3d_drv.c:484`). Then the IRQ handlers
    // are freed (upstream: devres, after remove), and the DRM device's
    // reference is released last. The V3D clock is not a field: runtime PM
    // owns its enable and `teardown_device` reclaims its handle,
    // `crate::driver::V3D_CLK`.
    /// `/sys/kernel/debug/pigra_v3d/counters`
    /// (`crate::driver::counters_callback`), this bind's: `PinnedDrop` takes
    /// and drops it before `teardown_device`, because the removal waits for a
    /// read in flight (`debugfs_remove`, 7.4 `fs/debugfs/inode.c:754`) and a
    /// read reaches the overflow registry the teardown frees
    /// (`crate::overflow::pool_snapshot`). `Some` from probe to that `take`.
    pub(crate) counters_debugfs: Option<Pin<KBox<kernel::debugfs::Scope<()>>>>,
    /// The 4 MiB MMU page table (upstream `v3d->pt`, 7.4 `v3d_gem.c:340`);
    /// published as `V3D_PT_DMA` / `V3D_PT_CPU_PTR`.
    pub(crate) _pt: Coherent<'bound, [u8]>,
    /// The 4 KiB scratch page (upstream `v3d->mmu_scratch`, 7.4
    /// `v3d_drv.c:377`); its DMA address is `crate::driver::V3D_SCRATCH_DMA`.
    pub(crate) _scratch: Coherent<'bound, [u8]>,
    pub(crate) _hub_irq:
        Arc<kernel::irq::Registration<'bound, crate::driver::HubIrqHandler<'bound>>>,
    pub(crate) _core_irq:
        Arc<kernel::irq::Registration<'bound, crate::driver::CoreIrqHandler<'bound>>>,
    /// DRM device: unregistered first (`teardown_device`), released last.
    pub(crate) _drm: V3dDrmRegistration,
}

#[pinned_drop]
impl PinnedDrop for PigraV3dBind<'_> {
    fn drop(self: Pin<&mut Self>) {
        // Unbind: probe ended with `pm_runtime_put_autosuspend`, so no usage
        // count is held; upstream `v3d_platform_drm_remove` suspends
        // (v3d_drv.c:476).
        let dev_ptr = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
        let this = self.project();
        // The `counters` file first (the field says why).
        drop(this.counters_debugfs.take());
        teardown_device(dev_ptr, false, Some(this._drm));
    }
}

/// Everything probe publishes outside `PigraV3dBind`'s own fields (the
/// module statics: queues, locks, tables, Devres bridges, page table, clock
/// handle; the sysfs group; and the pm_runtime state, whose final suspend
/// gives the clock enable back, or, if it leaves the device active,
/// `runtime_ops::gate_clock_left_enabled` does), released in one order for
/// both exits:
///
/// - unbind (`PinnedDrop` above; upstream `v3d_platform_drm_remove`,
///   7.2 `v3d_drv.c:466-485`): `pm_ref_held = false`, `pm_dev` =
///   `V3D_DEVICE_PTR`;
/// - failed probe (`driver.rs` `ProbeUnwind`; upstream's
///   `goto drm_unregister / runtime_pm_put / gem_destroy / dma_free` ladder,
///   `v3d_drv.c:455-463`): `pm_ref_held` = whether probe's
///   `pm_runtime_resume_and_get` had succeeded, dropped with
///   `pm_runtime_put_sync_suspend` as at `runtime_pm_put:`.
///
/// Every step is gated on the static it releases being non-null, so it is
/// correct at any point of a partial probe. A failed probe that is not undone
/// leaves the sysfs group behind (the next insmod's `sysfs_create_group`
/// fails EEXIST) and leaks every static stashed before the failure.
pub(crate) fn teardown_device(
    pm_dev: *mut bindings::device,
    pm_ref_held: bool,
    drm: Option<&mut V3dDrmRegistration>,
) {
    // Upstream `v3d_platform_drm_remove`'s first two steps, in its order:
    // `v3d_sysfs_destroy` (7.4 v3d_drv.c:472) while the device pointer is
    // valid, then `drm_dev_unregister` (:474), before
    // any of the teardown below and before the final `pm_runtime_suspend`
    // (:476). A failed probe passes no registration (its unwind runs only
    // before `register`, probe's last fallible step).
    let dev_ptr = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    if !dev_ptr.is_null() {
        // SAFETY: `dev_ptr` is the probe's live platform device; the group
        // was created in probe before this pointer was published.
        unsafe { crate::driver::pigra_v3d_sysfs_destroy(dev_ptr) };
    }
    if let Some(drm) = drm {
        drm.unregister();
    }
    // A postclose's entity flush, inside the gate `live_kill` waits out, stops
    // waiting for the fd's queued jobs (whose dependencies may never signal);
    // its `drm_sched_entity_fini` kills them. Before `live_kill`, or the
    // unbind waits for that release, and the release for the jobs.
    // SAFETY: no arguments; process context (unbind / failed probe).
    unsafe { pigra_v3d_sched_unbind_begin() };
    // Close the liveness gate and wait out every ioctl /
    // release / gated GEM free already inside it (live_shim.c). The device is
    // unregistered (above) but an fd opened earlier can still call in; from
    // here on every such ioctl returns ENODEV (deviation DEV-91) and nothing
    // below races a reader.
    // SAFETY: no arguments; process context.
    unsafe { pigra_v3d_live_kill() };
    // Every open fd's entities are finished; a later open of this device fails
    // ENODEV and a later postclose finds its entities done. After `live_kill`:
    // no ioctl is admitted any more, so none can init or push a job on an
    // entity being finished. It still waits for a postclose already destroying
    // its entities, with no timeout and none needed: that postclose's flush
    // ended at the `_begin` above, and its `drm_sched_entity_fini` waits only
    // for `entity_idle`, i.e. for `run_job` to return
    // (sched_main.c:1062-1063), which waits on nothing the unbind holds here
    // (it holds nothing). Then, on the still powered GPU, the drain of the
    // hardware slots and, for a run that outlives it, a GPU reset (one item on
    // the bind's ordered reset_wq, which first marks the bind not resettable;
    // deviations DEV-66, DEV-114), and the six `drm_sched_fini`, whose
    // `cancel_job` frees every job still pending: past it no job runs, no
    // timeout handler is left, and no job holds its runtime-PM, device or
    // module reference. Before the final runtime suspend (deviation DEV-111:
    // upstream finalises its schedulers after it, 7.4 v3d_drv.c:476-482): the
    // drain needs a powered GPU, and the freed jobs' references are what let
    // the suspend succeed. In upstream's order a run can stay on the engine,
    // the suspend is refused (-EAGAIN) and the next bind's hub reads zeros. A
    // job an entity kill dropped may still be freed later, from system_wq
    // (sched_shim.c header); it never ran, holds no PM reference (deviation
    // DEV-7), and its free reaches no per-bind static.
    // SAFETY: no arguments; process context.
    unsafe { pigra_v3d_sched_unbind() };
    // From here upstream `v3d_platform_drm_remove`'s order: the
    // final suspend (7.4 v3d_drv.c:476), then the rest of `v3d_gem_destroy`
    // (:482: the page table, `PigraV3dBind::_pt`), then the scratch page
    // (:484).
    //
    // "Unique consumer" in the SAFETY notes below means this function: for
    // one probe it runs from exactly one of `PinnedDrop` (unbind) or
    // `ProbeUnwind` (failed probe, which never builds `Self`, so `PinnedDrop`
    // never runs for it), and every pointer is taken with `swap(null)`, so a
    // second call would find nothing to free.
    {
        // pm_runtime suspend: mirrors upstream v3d_drv.c:476 (pm_runtime_suspend
        // in v3d_platform_drm_remove). Synchronously transitions V3D to suspended
        // state, triggering genpd_power_off via bcm2835-power so V3D is physically
        // powered down before unbind completes. Must run before V3D_DEVICE_PTR is
        // cleared (the FFI shim needs a valid dev pointer).
        //
        // devm_pm_runtime_enable (called at probe) installs devres cleanup that
        // calls pm_runtime_disable on unbind.
        //
        // Every job that ran was freed by `pigra_v3d_sched_unbind` above (the
        // scheduler's free, or `cancel_job` + `free_job` in `drm_sched_fini`)
        // and put its runtime-PM reference (deviation DEV-7), so no job holds
        // the usage count here and the suspend succeeds, also for an unbind
        // under load. Upstream's suspend is refused by a job still holding its
        // reference from the ioctl (7.4 v3d_drv.c:476, result ignored). What can
        // still leave V3D active is outside the jobs: `power/control` = `on`,
        // a `runtime_error`, a failed suspend callback; then
        // `gate_clock_left_enabled` below (deviation DEV-115).
        let mut left_active = false;
        if !pm_dev.is_null() {
            // SAFETY: `pm_dev` is the probe's live platform device (the caller
            // passes `V3D_DEVICE_PTR`, or probe's own pointer on its unwind);
            // valid until `V3D_DEVICE_PTR` is cleared below. Both shims return
            // 0 or errno; either way the teardown goes on.
            let rc = unsafe {
                if pm_ref_held {
                    crate::driver::pigra_v3d_pm_runtime_put_sync_suspend(pm_dev)
                } else {
                    crate::driver::pigra_v3d_pm_runtime_suspend(pm_dev)
                }
            };
            // A successful suspend gates the clock in its callback
            // (`v3d_power.c:72`). A suspend that leaves the device
            // runtime-active leaves the enable held: its callback failed,
            // `runtime_error` was already set, or a usage count is held
            // (`power/control` = `on`). Upstream's remove ignores that case
            // (`v3d_drv.c:476`). Here it is reported, the IRQs masked and the
            // enable given back before the page table is freed (deviation
            // DEV-115).
            // SAFETY: as above.
            if unsafe { crate::driver::pigra_v3d_pm_runtime_status_suspended(pm_dev) } == 0 {
                pr_err!(
                    "pigra-v3d: teardown: final runtime suspend failed ({}) — V3D still active; masking its IRQs and gating fw-clk-v3d before the page table is freed\n",
                    rc
                );
                left_active = true;
            }
        }
        // Deviation DEV-115: the schedulers are finalised above, so no
        // timeout handler can meet the gated clock. `gate_clock_left_enabled`
        // runs `v3d_irq_disable` (mask, `synchronize_irq`, clear,
        // `cancel_work_sync` of the OOM work, 7.4 v3d_irq.c:323-345), then
        // `clk_disable_unprepare`: no IRQ handler and no OOM work runs after
        // it, and a V3D whose clock is gated issues no bus transaction.
        if left_active {
            crate::runtime_ops::gate_clock_left_enabled(pm_dev);
        }
        // The binner's OOM work, after upstream's `v3d_irq_disable` order
        // (mask, `synchronize_irq`, clear, then `cancel_work_sync`, 7.4
        // `v3d_irq.c:323-345`), which the final suspend above ran in its
        // callback (`runtime_ops::irq_disable`), or, if the device was already
        // suspended, the last suspend did with no resume since (none runs
        // after `pigra_v3d_sched_unbind`), or `gate_clock_left_enabled` did
        // just above. With every interrupt masked and every handler finished
        // before that cancel, no OOM interrupt can queue the work again, so
        // the `cancel_sync` here only meets an idle work; it runs before
        // `V3D_DEVICE_PTR` is cleared below, which the work loads.
        let raw_o = crate::driver::V3D_OVERFLOW_WORK.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_o.is_null() {
            // SAFETY: stored via KBox::into_raw in probe; `teardown_device`
            // is the unique consumer.
            let arc_box = unsafe { KBox::from_raw(raw_o) };
            crate::overflow::cancel_sync(&arc_box);
            // Release per-chunk V3D MMU ranges (PTEs + IOVA) before dropping
            // the Arc: the helper relies on V3D_PT_CPU_PTR + V3D_HUB_DEVRES
            // still being live, and this function clears those only further
            // below. No run is on the binner: `pigra_v3d_sched_unbind`'s drain
            // and, past it, its reset (deviation DEV-66) ended every one, so
            // the chunks are freed. Only a final suspend that still left V3D
            // active (deviation DEV-115: `power/control` = `on`, a callback
            // error) leaks them instead (`free_all_chunks`, deviation DEV-77).
            crate::overflow::free_all_chunks(&arc_box, left_active);
            drop(arc_box);
        }

        // The perfmon table and state: after the final suspend,
        // whose callback reads the state (`crate::perfmon::suspend`, 7.4
        // `v3d_power.c:53`), so no runtime PM callback is left to reach them;
        // the live gate (ioctls, fd closes), `pigra_v3d_sched_unbind` (runs,
        // timeouts) and the IRQ mask (the IRQ's stop: the suspend's callback
        // or `gate_clock_left_enabled`) were closed above. The table's and
        // the state's references go; a perfmon a killed job still holds is
        // freed by that job's free, and counts on the bind's drmm state.
        let raw_state =
            crate::driver::V3D_PERFMON_STATE.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_state.is_null() {
            // SAFETY: from `KBox::into_raw` in probe; `teardown_device` is the
            // unique consumer.
            drop(unsafe { KBox::from_raw(raw_state) });
        }
        let raw_perfmons =
            crate::driver::V3D_PERFMONS.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_perfmons.is_null() {
            // SAFETY: pointer originated from `KBox::into_raw` in probe;
            // `teardown_device` is the unique consumer.
            drop(unsafe { KBox::from_raw(raw_perfmons) });
        }

        // The clock must be gated before the page table is freed (with
        // `PigraV3dBind::_pt`, after this function returns; on a failed probe
        // with `ProbeUnwindTables`' fields, after its call of this function),
        // or V3D may fetch a PTE from a freed page: a bus error, then a
        // watchdog reset (seen on BCM2712). A successful final suspend gates
        // it in its callback (7.2 `v3d_power.c:72`); one that leaves the device
        // active is followed by `gate_clock_left_enabled` above. Either way the
        // clock is off and the enable count is back where probe found it, so
        // this function only drops this bind's handle (`clk_put`). No PM
        // callback can use the handle afterwards. The device is suspended, or
        // the PM core refuses its callbacks (`runtime_error`, or the usage
        // count that kept it active) until `pm_runtime_reinit`, and a resume
        // forced from sysfs finds `V3D_CLK` null and fails before any MMIO. A
        // `power/control` write that races this unbind is outside this
        // argument, as it is for upstream's remove.
        let raw_clk = crate::driver::V3D_CLK.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_clk.is_null() {
            // SAFETY: stored via `KBox::into_raw` in probe; `teardown_device`
            // is the unique consumer.
            drop(unsafe { KBox::from_raw(raw_clk) });
        }

        // Clear the raw device pointer first so that any in-progress or future
        // FFI shim calls see null and bail out safely. This happens before the
        // Devres handles are released, ensuring no dangling pointer can be
        // passed to `pigra_v3d_reset_control_reset`.
        // SAFETY: storing null_mut is always safe for an AtomicPtr.
        crate::driver::V3D_DEVICE_PTR.store(core::ptr::null_mut(), Ordering::Release);
        // Unpublish this bind's reset handle with the device pointer. Devres
        // puts it only after this function has returned (the driver core drops
        // the driver data from `post_unbind_rust`, then `devres_release_all`:
        // 7.2 `dd.c:596-598`; a failed probe unwinds here before
        // `really_probe`'s cleanup), so a published handle never outlives its
        // bind; the next probe publishes its own.
        // SAFETY: no arguments; process context. No reset can be running:
        // the ioctl gate is closed and the schedulers are finalised above
        // (`drm_sched_fini` waits for a timeout handler in progress; the
        // unbind's own reset ran inside `pigra_v3d_sched_unbind`).
        unsafe { crate::driver::pigra_v3d_reset_forget() };
        // Forget this probe's IRQ numbers with the device (the schedulers are
        // finalised above, so no reset path can still call
        // `synchronize_v3d_irqs`); the next probe publishes its own.
        crate::driver::V3D_HUB_IRQ.store(crate::driver::V3D_IRQ_NONE, Ordering::Release);
        crate::driver::V3D_CORE_IRQ.store(crate::driver::V3D_IRQ_NONE, Ordering::Release);
        // The device reset count and both timeout streaks belong to this bind:
        // upstream keeps the count in the `v3d_dev` every probe allocates
        // afresh (v3d_drv.h:241-242, v3d_drv.c:323), so the next bind's
        // GET_PARAM GLOBAL_RESET_COUNTER starts at 0. Race free here: every
        // writer is a timeout handler or the unbind's reset, both done once
        // `pigra_v3d_sched_unbind` returned, and GET_PARAM is behind the
        // closed gate. First the bind's totals are printed (`verbose`);
        // `reset_control_reset=` equals `global=` by construction
        // (`sched_recovery_reset`). No `dev_*` form: `dev_ptr` may be null on a
        // failed probe's unwind.
        pr_verbose!(
            "pigra-v3d: teardown: GPU resets this bind global={} reset_control_reset={} reset_control_fail={}\n",
            V3D_RESET_COUNTER.load(Ordering::Acquire),
            V3D_RESET_CONTROL_RESETS.load(Ordering::Acquire),
            V3D_RESET_CONTROL_FAILED.load(Ordering::Acquire),
        );
        V3D_RESET_COUNTER.store(0, Ordering::Release);
        V3D_RESET_CONTROL_RESETS.store(0, Ordering::Release);
        V3D_RESET_CONTROL_FAILED.store(0, Ordering::Release);
        CONSECUTIVE_RENDER_TIMEOUTS.store(0, Ordering::Release);
        CONSECUTIVE_BIN_TIMEOUTS.store(0, Ordering::Release);

        // Reverse of the order in which probe published them: CACHE after the
        // IOVA side-table, so it is reclaimed before it. No one holds it
        // here, open fds or not: its takers are the schedulers' runs, ended by
        // `pigra_v3d_sched_unbind` above (`drm_sched_fini`), and the runtime
        // suspend, whose final call ran above (the clock note covers later PM
        // callbacks); no ioctl takes it.
        let raw_ch = crate::driver::V3D_CACHE_LOCK.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_ch.is_null() {
            // SAFETY: pointer originated from `KBox::into_raw` in probe;
            // `teardown_device` is the unique consumer.
            drop(unsafe { KBox::from_raw(raw_ch) });
        }

        // Reclaim the IOVA side-table, before the PT pointer is cleared: a
        // `.free` hook that still runs finds the table gone first.
        let raw_iova_table =
            crate::driver::V3D_BO_IOVA_TABLE.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_iova_table.is_null() {
            // SAFETY: pointer originated from `KBox::into_raw` in probe;
            // `teardown_device` is the unique consumer.
            let table = unsafe {
                KBox::from_raw(raw_iova_table as *mut kernel::sync::Mutex<KVec<(usize, u32, u32)>>)
            };
            // A record still here is a BO that outlives this device (an fd or
            // dma-buf still holds it). Its `.free` hook will find the table
            // gone and cannot sub, so `bo_stats` (module-static, unlike
            // upstream's per-device `v3d->bo_stats`, v3d_drv.h:230-233, zeroed
            // with the `v3d_dev` allocation) would carry it into the next bind. Each record was counted exactly once on push
            // (`create_bo`, PRIME import), so subtracting every one leaves the
            // counters at 0 for the next probe.
            for e in table.lock().iter() {
                // SAFETY: plain counter update under the shim's own mutex
                // (`stats_shim.c` `pigra_v3d_bo_stats_sub`); sleeping is
                // allowed here, teardown runs in process context.
                unsafe { pigra_v3d_bo_stats_sub(e.2) };
            }
            drop(table);
        }

        // Unpublish the MMU page table and the scratch page: no CREATE_BO
        // ioctl, GEM free or MMU reprogram can race a table about to go. The
        // memory itself is a `Coherent<'bound>` the bind owns
        // (`PigraV3dBind::_pt` / `::_scratch`, freed in that order after this
        // function returns; `ProbeUnwindTables`' on a failed probe), not a
        // static.
        crate::driver::V3D_PT_CPU_PTR.store(core::ptr::null_mut(), Ordering::Release);
        crate::driver::V3D_SCRATCH_DMA.store(crate::driver::V3D_DMA_NONE, Ordering::Release);
        crate::driver::V3D_PT_DMA.store(crate::driver::V3D_DMA_NONE, Ordering::Release);

        // Reset the IOVA allocator, a module static, for the next bind.
        crate::driver::V3D_IOVA_ALLOC.reset();

        // SMS was stashed last among the Devres handles, so it is released
        // before HUB and CORE.
        let raw_s = crate::driver::V3D_SMS_DEVRES.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_s.is_null() {
            // SAFETY: `raw_s` was stored via `KBox::into_raw` in probe; only
            // `teardown_device` ever consumes it (paired with probe).
            drop(unsafe { KBox::from_raw(raw_s) });
        }
        // Reclaim hub next (hub was stashed before core in probe).
        let raw_h = crate::driver::V3D_HUB_DEVRES.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw_h.is_null() {
            // SAFETY: `raw_h` was stored via `KBox::into_raw` in probe; only
            // `teardown_device` ever consumes it (paired with probe).
            drop(unsafe { KBox::from_raw(raw_h) });
        }
        let raw = crate::driver::V3D_CORE_DEVRES.swap(core::ptr::null_mut(), Ordering::AcqRel);
        if !raw.is_null() {
            // SAFETY: `raw` was stored via `KBox::into_raw` in probe; only
            // `teardown_device` ever consumes it (paired with probe). Reconstruct and
            // drop to balance the allocation and decrement the Arc refcount.
            drop(unsafe { KBox::from_raw(raw) });
        }
    }
    // The counter moves only when an fd outlived the gate and called in.
    pr_verbose!(
        "pigra-v3d: teardown: live_kill done, ioctl_after_dead={}\n",
        // SAFETY: no arguments; reads an atomic.
        unsafe { pigra_v3d_live_ioctl_after_dead() }
    );
}

#[vtable]
impl drm::Driver for PigraV3dDriver {
    type Data = PigraV3dData;
    // DRIVER_RENDER (upstream v3d_drv.c:269-294).
    const FEAT_RENDER: bool = true;
    type File = PigraV3dFile;
    type Object = gem::Object<PigraV3dGemObject>;
    // 7.4 (`rust/kernel/drm/driver.rs:118`, `:127`): the registration owns no
    // data (the ioctl thunks are hand-built and use no `RegistrationGuard`)
    // and the parent is the platform device. `RegistrationData` is read only
    // by `registration_data_with`, which no code here calls; the device is
    // registered with the raw `drm_dev_register` (`V3dDrmRegistration`), so
    // the pointer `UnregisteredDevice::new` leaves dangling
    // (`drm/device.rs:253`) is never dereferenced.
    type RegistrationData<'a> = ();
    type ParentDevice<Ctx: kernel::device::DeviceContext> = kernel::platform::Device<Ctx>;

    const INFO: drm::DriverInfo = INFO;
    const IOCTLS: &'static [drm::ioctl::DrmIoctlDescriptor] = &IOCTLS_TABLE;
}

// ---------------------------------------------------------------------------
// GET_PARAM logic: mirrors 7.4 v3d_get_param_ioctl (v3d_drv.c:51-136).
// The seven register params read their register live, under a runtime-PM
// reference, as upstream (v3d_drv.c:75-97): `get_param_reg`.
// ---------------------------------------------------------------------------

/// One register param of GET_PARAM, the register at `OFFSET` read as upstream
/// reads it (7.4 `v3d_drv.c:78-96`). A non-zero input `value` is -EINVAL
/// (`v3d_drv.c:80-81`; the cap-flag params do not check it, as upstream; every
/// Mesa caller zero-initialises the struct:
/// `v3d_device_info.c:36-50`, `v3dv_device.c:802-804`, `v3d_context.c:372-375`).
/// Then `v3d_pm_runtime_get` (`v3d_drv.c:83-85`; `pm_runtime_resume_and_get`
/// of `v3d->drm.dev`, `v3d_drv.h:661-664`), whose error is returned with no
/// reference held (7.4 `pm_runtime.h:548-559`); the read, `V3D_READ(offset)`
/// of the hub or `V3D_CORE_READ(0, offset)` of core 0 (`v3d_drv.c:87-92`;
/// `devres` is `V3D_HUB_DEVRES` or `V3D_CORE_DEVRES`, one type,
/// `DevresIoMem<SZ_16K>`, `bank.rs`); and `v3d_pm_runtime_put`
/// (`v3d_drv.c:94`; `pm_runtime_put_autosuspend`, `v3d_drv.h:666-669`), by
/// `PmRuntimeGuard` on every return. Only the read is under the bank's
/// `try_access` guard, an RCU read section: the resume, which may sleep, comes
/// before it and the put after it. The register is read in upstream's power
/// state, runtime-active: a V3D read in another state can raise an SError.
///
/// The device is `V3D_DEVICE_PTR`, the platform device that is upstream's
/// `v3d->drm.dev`. Every driver ioctl runs inside the live gate (`live_shim.c`
/// `pigra_v3d_ioctl`), which admits only an fd of the live bind: probe
/// publishes the pointer and both banks before it opens the gate
/// (`pigra_v3d_live_revive`), and `teardown_device` clears them only after
/// `pigra_v3d_live_kill` has waited out every admitted ioctl. So they are the
/// bind of this fd for the whole call, an fd of an earlier bind gets -ENODEV
/// at the gate (deviation DEV-91), and the reference is put before the
/// unbind's final runtime suspend.
///
/// `OFFSET` is a const parameter so that every instance reads a constant
/// offset, which `Io::read32`'s `build_assert!` needs (`mmio_adapter.rs`).
fn get_param_reg<const OFFSET: usize>(
    args: &mut DrmV3dGetParam,
    devres: &AtomicPtr<Arc<HubDevres>>,
) -> Result {
    if args.value != 0 {
        return Err(EINVAL);
    }
    let dev_ptr = crate::driver::V3D_DEVICE_PTR.load(Ordering::Acquire);
    let raw = devres.load(Ordering::Acquire);
    if dev_ptr.is_null() || raw.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: `dev_ptr` is the live bind's platform device for this call
    // (above); the shim returns 0 or a negative errno.
    let rc = unsafe { crate::driver::pigra_v3d_pm_runtime_resume_and_get(dev_ptr) };
    if rc != 0 {
        return Err(Error::from_errno(rc));
    }
    let _pm = PmRuntimeGuard { dev_ptr };
    // SAFETY: the bank is the live bind's for this call (above).
    let devres: &Arc<HubDevres> = unsafe { &*raw };
    let value = {
        let io = devres.try_access().ok_or(ENODEV)?;
        KernelBank::new(&*io).read32(OFFSET)
    };
    args.value = u64::from(value);
    Ok(())
}

fn get_param(
    dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dGetParam,
) -> Result {
    // Mirrors 7.4 v3d_drv.c:68-69: `pad != 0` is -EINVAL on entry.
    if args.pad != 0 {
        return Err(EINVAL);
    }

    // Register-map params 0..=6: upstream's `reg_map[]` (7.4 v3d_drv.c:57-65),
    // CORE0_IDENT0 (param 0) admitted by name as upstream does
    // (v3d_drv.c:71-77); the hub's bank for UIFCFG and HUB_IDENT1-3, core 0's
    // for CORE0_IDENT0-2 (v3d_drv.c:87-92). Each offset is the `pigra-regs`
    // constant of the `v3d_regs.h` define `reg_map[]` names.
    // Cap-flag arms mirror v3d_drv.c lines 99-133.
    use crate::driver::{V3D_CORE_DEVRES, V3D_HUB_DEVRES};
    use crate::pigra_regs::{ctl, hub};
    match args.param {
        // v3d_drv.c:58
        DRM_V3D_PARAM_V3D_UIFCFG => get_param_reg::<{ hub::V3D_HUB_UIFCFG }>(args, &V3D_HUB_DEVRES),
        // v3d_drv.c:59
        DRM_V3D_PARAM_V3D_HUB_IDENT1 => {
            get_param_reg::<{ hub::V3D_HUB_IDENT1 }>(args, &V3D_HUB_DEVRES)
        }
        // v3d_drv.c:60
        DRM_V3D_PARAM_V3D_HUB_IDENT2 => {
            get_param_reg::<{ hub::V3D_HUB_IDENT2 }>(args, &V3D_HUB_DEVRES)
        }
        // v3d_drv.c:61
        DRM_V3D_PARAM_V3D_HUB_IDENT3 => {
            get_param_reg::<{ hub::V3D_HUB_IDENT3 }>(args, &V3D_HUB_DEVRES)
        }
        // v3d_drv.c:62
        DRM_V3D_PARAM_V3D_CORE0_IDENT0 => {
            get_param_reg::<{ ctl::V3D_CTL_IDENT0 }>(args, &V3D_CORE_DEVRES)
        }
        // v3d_drv.c:63
        DRM_V3D_PARAM_V3D_CORE0_IDENT1 => {
            get_param_reg::<{ ctl::V3D_CTL_IDENT1 }>(args, &V3D_CORE_DEVRES)
        }
        // v3d_drv.c:64
        DRM_V3D_PARAM_V3D_CORE0_IDENT2 => {
            get_param_reg::<{ ctl::V3D_CTL_IDENT2 }>(args, &V3D_CORE_DEVRES)
        }

        // V3D 7.1 cap flags, v3d_drv.c:99-133.
        DRM_V3D_PARAM_SUPPORTS_TFU => {
            args.value = 1;
            Ok(())
        }
        DRM_V3D_PARAM_SUPPORTS_CSD => {
            args.value = 1;
            Ok(())
        }
        DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH => {
            args.value = 1;
            Ok(())
        }
        DRM_V3D_PARAM_SUPPORTS_PERFMON => {
            args.value = 1;
            Ok(())
        }
        DRM_V3D_PARAM_SUPPORTS_MULTISYNC_EXT => {
            args.value = 1;
            Ok(())
        }

        // Mesa's v3dv requires this to be 1: without it, driver init returns
        // VK_ERROR_INITIALIZATION_FAILED.
        DRM_V3D_PARAM_SUPPORTS_CPU_QUEUE => {
            args.value = 1;
            Ok(())
        }
        DRM_V3D_PARAM_MAX_PERF_COUNTERS => {
            // The V3D 7.1 counter-table size (v3d_perfmon.c:99-193).
            args.value = crate::pigra_regs::pctr::V3D_V71_PERF_COUNTERS as u64;
            Ok(())
        }
        DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES => {
            // Upstream 7.2 v3d_drv.c:122 returns
            // `!!drm_gem_get_huge_mnt(dev)`. This driver never calls
            // `drm_gem_huge_mnt_create` (`V3D_HUGE_MNT`), so the same
            // expression is 0 here.
            args.value = 0;
            Ok(())
        }
        // v3d_drv.c:124-126: this bind's reset counter (zeroed by
        // `teardown_device`, as upstream's is per `v3d_dev`).
        DRM_V3D_PARAM_GLOBAL_RESET_COUNTER => {
            args.value = V3D_RESET_COUNTER.load(Ordering::Relaxed) as u64;
            Ok(())
        }
        DRM_V3D_PARAM_CONTEXT_RESET_COUNTER => {
            // v3d_drv.c:127-131: the sum of this fd's per-queue
            // `reset_counter`s, i.e. resets its own jobs caused (one per-fd
            // counter holds that sum).
            args.value = file.inner().get_ref().client_stats.reset_count() as u64;
            Ok(())
        }

        // Unknown params, with upstream's `drm_dbg` (v3d_drv.c:133).
        _ => {
            crate::driver::drm_dbg(
                parent_dev(dev),
                format_args!("Unknown parameter {}\n", args.param as i32),
            );
            Err(EINVAL)
        }
    }
}

// ---------------------------------------------------------------------------
// CREATE_BO logic: mirrors v3d_create_bo_ioctl (7.2 v3d_bo.c:208-230):
// a shmem BO (`v3d_bo_create`, :149-165), its V3D virtual range reserved
// (`drm_mm_insert_node_generic`, :117-133) and its PTEs installed
// (`v3d_mmu_insert_ptes`, :144); `args.offset` is upstream's
// `bo->node.start << V3D_MMU_PAGE_SHIFT` (:224).
// ---------------------------------------------------------------------------

fn create_bo(
    dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dCreateBo,
) -> Result {
    // Mirrors v3d_bo.c v3d_create_bo_ioctl lines 215-218.
    if args.flags != 0 {
        // v3d_bo.c:217.
        crate::driver::drm_dbg(
            parent_dev(dev),
            format_args!("unknown create_bo flags: {}\n", args.flags as i32),
        );
        return Err(EINVAL);
    }
    if args.size == 0 {
        return Err(EINVAL);
    }

    // PAGE_ALIGN: drm_gem_shmem_create has a BUG_ON for a size that is not
    // PAGE_SIZE-aligned (drm_gem.c:182).
    let page_size = bindings::PAGE_SIZE as u32;
    let aligned_size = args
        .size
        .checked_next_multiple_of(page_size)
        .ok_or(EINVAL)?;

    // The V3D MMU works in 4 KiB pages whatever the kernel's PAGE_SIZE is.
    // num_pages is the V3D-MMU-page count for V3D_IOVA_ALLOC and the PTE
    // install; a count of 16 KiB kernel pages would be 4 times too small and
    // give overlapping IOVA ranges.
    const V3D_PAGE_SIZE_BYTES: usize = 1usize << crate::pigra_regs::mmu::V3D_MMU_PAGE_SHIFT;
    let num_pages =
        u32::try_from(aligned_size as usize / V3D_PAGE_SIZE_BYTES).map_err(|_| EINVAL)?;

    // A shmem-backed BO, as `v3d_bo_create` (7.2 v3d_bo.c:150-166,
    // drm_gem_shmem_create at :156).
    //
    // SAFETY: drm::Device<T> is repr(transparent) over Opaque<drm_device>,
    // so the cast yields a pointer to the embedded drm_device. The pointee
    // is alive for `dev`'s borrow, which spans this entire ioctl.
    let raw_dev = dev as *const drm::Device<PigraV3dDriver> as *mut bindings::drm_device;

    // SAFETY: drm_gem_shmem_create is EXPORT_SYMBOL_GPL; raw_dev is valid;
    // size is PAGE_ALIGN'd per the kernel's BUG_ON contract.
    let gem_obj = unsafe { drm_gem_shmem_create(raw_dev, aligned_size as usize) };
    if gem_obj.is_null() {
        return Err(ENOMEM);
    }
    // SAFETY: IS_ERR is always callable on a raw pointer.
    if unsafe { bindings::IS_ERR(gem_obj.cast::<core::ffi::c_void>()) } {
        // SAFETY: IS_ERR returned true; PTR_ERR is defined for ERR_PTR values.
        let e = unsafe { bindings::PTR_ERR(gem_obj.cast::<core::ffi::c_void>()) };
        pr_verbose!(
            "pigra-v3d: shmem_create returned ERR_PTR({})\n",
            (-e) as u64
        );
        return Err(Error::from_errno(e as i32));
    }

    // Mark BO as write-combining before pinning pages, so the helper picks
    // up WC for its sg_table mapping. Mirrors v3d_bo.c:96.
    // SAFETY: gem_obj is a fresh shmem object; no concurrent access yet.
    unsafe { pigra_v3d_shmem_set_map_wc(gem_obj) };

    // Pin pages + get sg_table. Mirrors v3d_bo.c:114.
    // SAFETY: gem_obj is a valid shmem-backed drm_gem_object just created.
    let sgt = unsafe { drm_gem_shmem_get_pages_sgt(gem_obj) };
    // SAFETY: IS_ERR is always callable on a raw pointer.
    if unsafe { bindings::IS_ERR(sgt.cast::<core::ffi::c_void>()) } {
        // SAFETY: IS_ERR returned true; PTR_ERR is defined for ERR_PTR values.
        let e = unsafe { bindings::PTR_ERR(sgt.cast::<core::ffi::c_void>()) };
        // Drop the BO: the put of its only reference chains to the shmem
        // helper's .free, which releases the unbacked shmem object.
        unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
        // `return PTR_ERR(sgt)` (v3d_bo.c:114-116).
        return Err(Error::from_errno(e as i32));
    }

    // Walk sg_table into segments for V3D PT install. Same shape as
    // pigra_v3d_prime_import_sg_table.
    // SAFETY: sgt is a valid sg_table returned by shmem helper.
    let sgt_ref = unsafe { scatterlist::SGTable::from_raw(sgt) };
    let mut segments: KVec<crate::v3d_mmu::insert::SgSegment> = KVec::new();
    for entry in sgt_ref.iter() {
        let paddr = entry.dma_address() as u64;
        let len = entry.dma_len() as usize;
        if segments
            .push(crate::v3d_mmu::insert::SgSegment { paddr, len }, GFP_KERNEL)
            .is_err()
        {
            unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
            return Err(ENOMEM);
        }
    }

    // Reserve V3D virtual-address range: `drm_mm_insert_node_generic(...,
    // align >> V3D_MMU_PAGE_SHIFT, ...)` (7.2 `v3d_bo.c:118-134`).
    let align_pages = crate::v3d_mmu::iova::bo_align_pages(aligned_size as usize, V3D_HUGE_MNT);
    let iova_start = match crate::driver::V3D_IOVA_ALLOC.alloc_aligned(num_pages, align_pages) {
        Ok(v) => v,
        Err(_) => {
            let alloc_n = V3D_BO_TOTAL_ALLOC.load(Ordering::Relaxed);
            let free_n = V3D_BO_TOTAL_FREE.load(Ordering::Relaxed);
            pr_verbose!(
                "pigra-v3d: BO ENOSPC (shmem-create iova num_pages={}) — alloc={} free={} hwm={} cap={}\n",
                num_pages as u64, alloc_n, free_n,
                crate::driver::V3D_IOVA_ALLOC.high_water_mark() as u64,
                crate::driver::V3D_IOVA_ALLOC.pool_capacity_pages() as u64,
            );
            unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
            // drm_mm_insert_node_generic's -ENOSPC (v3d_bo.c:132-137).
            return Err(ENOSPC);
        }
    };

    // Install PTEs.
    let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
    // SAFETY: `pt_view`'s contract: V3D_PT_CPU_PTR points at the 4 MiB PT,
    // valid between its publication by probe and the teardown, which clears it
    // only after the live gate has waited out this ioctl. The view is shared
    // with every other PTE writer, as upstream's `v3d_mmu_insert_ptes` runs
    // after `mm_lock` is dropped (`v3d_bo.c:145`).
    let Some(pt_slice) = (unsafe { crate::driver::pt_view(pt_cpu) }) else {
        crate::driver::iova_free_checked(iova_start, num_pages);
        unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
        return Err(ENODEV);
    };
    // Refusal: helper already removed + flushed (`v3d_mmu.c:158-162`).
    if crate::driver::insert_ptes_checked(
        pt_slice,
        iova_start,
        num_pages,
        segments.iter().copied(),
        true,
    )
    .is_err()
    {
        crate::driver::iova_free_checked(iova_start, num_pages);
        unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
        return Err(EINVAL);
    }
    flush_tlb_best_effort();

    // Patch the BO's funcs.free so the hook releases the V3D MMU mapping
    // before chaining to the shmem helper's default .free. Own and imported
    // BOs share the same cell (PIGRA_V3D_IMPORT_FUNCS_CELL).
    // SAFETY: gem_obj is a freshly-created shmem object; its funcs points to
    // shmem-helper's static funcs table; write access is exclusive until
    // drm_gem_handle_create publishes it.
    unsafe { ensure_import_funcs_patched(gem_obj) };

    // Register IOVA in side-table so the .free hook can recover (iova, pages).
    let raw_table = crate::driver::V3D_BO_IOVA_TABLE.load(Ordering::Acquire);
    if !raw_table.is_null() {
        // SAFETY: published by probe; the teardown frees it only after the
        // live gate has waited out this ioctl.
        let table_mutex: &Mutex<KVec<(usize, u32, u32)>> = unsafe { &*raw_table };
        let mut guard = table_mutex.lock();
        if guard
            .push((gem_obj as usize, iova_start, num_pages), GFP_KERNEL)
            .is_err()
        {
            drop(guard);
            crate::driver::remove_ptes_checked(pt_slice, iova_start, num_pages);
            flush_tlb_best_effort();
            crate::driver::iova_free_checked(iova_start, num_pages);
            unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
            return Err(ENOMEM);
        }
        // `bo_stats` (v3d_bo.c:139-143). Counted iff recorded, so
        // `pigra_v3d_imported_gem_free`'s matching sub is exact.
        // SAFETY: plain counter update under the shim's own mutex.
        unsafe { pigra_v3d_bo_stats_add(num_pages) };
    }

    V3D_BO_TOTAL_ALLOC.fetch_add(1, Ordering::Relaxed);

    // Create userspace handle. drm_gem_handle_create increments refcount;
    // the local ref is dropped afterwards, so the file table holds the only
    // one.
    let mut handle: u32 = 0;
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    // SAFETY: raw_file + gem_obj valid; handlep is a writable u32 on stack.
    let rc = unsafe { drm_gem_handle_create(raw_file, gem_obj, &mut handle as *mut u32) };
    if rc != 0 {
        // Drop the local ref: the .free hook will run and clean up side-table
        // entry + iova + PTEs through pigra_v3d_imported_gem_free.
        unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
        return Err(Error::from_errno(rc));
    }
    unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };

    args.handle = handle;
    args.offset = iova_start << crate::pigra_regs::mmu::V3D_MMU_PAGE_SHIFT;
    Ok(())
}

// ---------------------------------------------------------------------------
// MMAP_BO logic: mirrors v3d_mmap_bo_ioctl (7.2 v3d_bo.c:231-252).
// Untyped `drm_gem_object` path, as upstream. Every v3d BO is a
// `drm_gem_shmem_object` whose fake mmap offset was already created by
// `__drm_gem_shmem_init` (7.2 `drm_gem_shmem_helper.c:74`, own BOs and
// PRIME imports alike), so, like upstream, this only reads it. mmap(2) on
// the offset is served by `drm_gem_shmem_object_mmap` (`:50`), which hands
// imports to `dma_buf_mmap` (`drm_gem_shmem_helper.c:757-772`).
// ---------------------------------------------------------------------------

fn mmap_bo(
    dev: &PigraV3dDevice,
    file: &drm::File<PigraV3dFile>,
    args: &mut DrmV3dMmapBo,
) -> Result {
    // v3d_bo.c:238-241, with its `drm_dbg` (v3d_bo.c:240).
    if args.flags != 0 {
        crate::driver::drm_dbg(
            parent_dev(dev),
            format_args!("unknown mmap_bo flags: {}\n", args.flags as i32),
        );
        return Err(EINVAL);
    }
    // SAFETY: casting `&drm::File<T>` back to `*mut drm_file` is sound because
    // `File<T>` is repr(transparent) over `Opaque<drm_file>` (same address).
    let raw_file = file as *const drm::File<PigraV3dFile> as *mut bindings::drm_file;
    // v3d_bo.c:243-247: `drm_gem_object_lookup` (drm_gem.h, exported
    // `drm_gem.c`) returns a referenced object or NULL (handle 0 included).
    // SAFETY: raw_file is a valid drm_file for the ioctl duration.
    let gem_obj = unsafe { bindings::drm_gem_object_lookup(raw_file, args.handle) };
    if gem_obj.is_null() {
        // v3d_bo.c:246.
        bo_lookup_dbg(dev, args.handle);
        return Err(ENOENT);
    }
    // v3d_bo.c:249: `drm_vma_node_offset_addr` (rust/helpers/drm.c:20; the
    // same call the kernel's `create_mmap_offset` makes, gem/mod.rs:231).
    // SAFETY: `gem_obj` is live (lookup ref held until the put below).
    args.offset = unsafe { bindings::drm_vma_node_offset_addr(&raw mut (*gem_obj).vma_node) };
    // v3d_bo.c:250.
    // SAFETY: ref was taken by drm_gem_object_lookup above.
    unsafe { pigra_v3d_drm_gem_object_put(gem_obj) };
    Ok(())
}
