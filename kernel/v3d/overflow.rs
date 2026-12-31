// SPDX-License-Identifier: GPL-2.0
//
// V3D binner overflow-memory handler (kernel-side).
//
// Mirrors upstream `v3d_overflow_mem_work` (7.4 v3d_irq.c:40-86): on every
// `V3D_INT_OUTOMEM` IRQ a fresh 256 KiB chunk is allocated (`v3d_bo_create`,
// :46) and goes into `V3D_PTB_BPOA` / `V3D_PTB_BPOS` (:81-82). Hard-IRQ
// context defers the allocation to process context via a workqueue, as
// upstream's `schedule_work(&v3d->overflow_mem_work)` (`v3d_irq.c:117-125`).
//
// A chunk lives as long as the render job that reads its tile lists, as
// upstream: the chunk goes onto `bin_job->render->unref_list` of the bin
// running at the OOM (`v3d_irq.c:62-76`) and is freed with that render job
// (`v3d_render_job_free`, `v3d_submit.c:153-165`); an OOM that finds no bin
// frees its chunk at once (`goto out`, `v3d_irq.c:71-72`, :85). The bind keeps
// a registry of live chunks (`OverflowPool`): each chunk carries its owner,
// the id of the render job (`drm.rs` `ClRender::render_id`), in place of
// upstream's `unref_list` membership, and that render's free
// (`OverflowPool::release`, from `drm.rs` `pigra_v3d_rs_free`) frees its
// chunks; the teardown frees what is left. The bin's publish writes
// `BPOS = 0` under the BIN slot's lock (`pigra_v3d_rs_bin_clear_overflow`,
// `v3d_sched.c:191-197`).
//
// Two MMU flushes per OOM, as upstream: one at the end of the PTE insert
// (`v3d_mmu.c:148`, inside `v3d_bo_create`; `new_chunk`) and one after the
// attach, right before BPOA/BPOS (`v3d_irq.c:79`; `OomAttach::attach`).
//
// Differences from upstream: the chunk is DMA-coherent memory from CMA, not a
// shmem BO (`v3d_bo.c:157`), deviation DEV-77; the second flush and BPOA/BPOS
// run under the BIN slot's lock, where upstream runs them after its unlock
// (`v3d_irq.c:77-82`), deviation DEV-79.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use kernel::alloc::KVec;
use kernel::alloc::flags::GFP_KERNEL;
use kernel::bindings;
use kernel::device::{Bound, Device};
use kernel::dma::Coherent;
use kernel::prelude::*;
use kernel::sizes::SZ_16K;
use kernel::sync::{Arc, Mutex, new_mutex};
use kernel::workqueue::{Work, WorkItem, impl_has_work, new_work};

use crate::bank::CoreDevres;
use crate::driver::V3D_DEVICE_PTR;
use crate::mirror::overflow::{CHUNK_BYTES, clear_bin_overflow, program_chunk};
use crate::mmio_adapter::KernelBank;
use crate::pigra_regs::mmu::V3D_MMU_PAGE_SHIFT;

/// One-shot `dev_verbose!` latch: fires on the first chunk installed into the
/// binner.
static OVERFLOW_FIRST_INSTALL: AtomicBool = AtomicBool::new(false);
/// OOM work items that found no bin on the hardware, upstream's
/// `if (!bin_job) goto out` (`v3d_irq.c:67-73`). Rises on a workload whose
/// binner raises a late OOM ("the HW signals OOM before it's fully OOM",
/// `v3d_irq.c:59-60`), such as glmark2 `refract`. The test is the BIN slot of
/// the scheduler shim (`pigra_v3d_sched_bin_overflow`).
/// Field `V3D_OOM_NO_ACTIVE_JOB` on the `submit_cl[#N] MODE=` line (`counters` debugfs).
pub(crate) static V3D_OOM_NO_ACTIVE_JOB: AtomicU32 = AtomicU32::new(0);
/// Most overflow chunks one render job has owned since insmod, counted at each
/// attach. Field `V3D_OOM_CHUNKS_PER_BIN_MAX` on the `submit_cl[#N] MODE=`
/// line.
pub(crate) static V3D_OOM_CHUNKS_PER_BIN_MAX: AtomicU32 = AtomicU32::new(0);

/// The owner of a chunk no render job holds yet: the OOM work's own chunk,
/// from its allocation to its attach (in the registry only between its entry
/// and the attach, both under the pool's mutex).
const CHUNK_FREE: u64 = 0;

/// One overflow chunk: upstream's 256 KiB `v3d_bo` of `v3d_overflow_mem_work`.
struct Chunk {
    /// The chunk's DMA memory; dropping it frees the memory.
    ///
    /// In 7.4 a `Coherent<'a, T>` holds `&'a Device<Bound>`
    /// (7.4 `rust/kernel/dma.rs:597-603`) and its drop frees through it
    /// (`:919-935`). The chunk lives in a registry a render job may still
    /// reach after the unbind, so `'a` is erased to `'static` in `new_chunk`
    /// under the teardown-frees-all invariant stated there.
    mem: Coherent<'static, [u8]>,
    /// First V3D MMU page of the chunk's IOVA range (`bo->node.start`).
    iova_page: u32,
    /// Pages of that range.
    num_pages: u32,
    /// The render job that frees the chunk (`render->unref_list`,
    /// `v3d_irq.c:76`), or `CHUNK_FREE`.
    owner: u64,
}

/// The bind's live chunks, under the pool's mutex.
struct PoolState {
    /// Every chunk entered and not yet freed; outside one hold of the mutex
    /// by the OOM work, each is owned by a render job.
    chunks: KVec<Chunk>,
    /// The teardown freed (or leaked) every chunk: a late release (a render
    /// job freed after the unbind) finds nothing to free.
    dead: bool,
    /// Chunks the OOM work entered in this bind (one it frees before entering,
    /// for a dead registry or no slot, is not counted). At the teardown, which
    /// prints the counts, this is the sum of the four below.
    allocated: u64,
    /// Freed by their render's free (`release`).
    freed_with_render: u64,
    /// Freed by the OOM work that found no bin (`v3d_irq.c:71-72`).
    freed_no_bin: u64,
    /// Freed by the teardown.
    freed_at_unbind: u64,
    /// Left allocated by the teardown, never freed: only when its final
    /// suspend still left V3D active after the drain (`free_all_chunks`).
    leaked_at_unbind: u64,
}

/// The chunk registry of one bind, shared with every render job that may own
/// chunks (`ClRender::overflow`), so a render freed after the unbind still
/// reaches its (dead) registry. Holds no free chunk between two OOMs.
#[pin_data]
pub(crate) struct OverflowPool {
    #[pin]
    state: Mutex<PoolState>,
}

impl OverflowPool {
    /// The render job `render_id` was freed: so are its chunks
    /// (`v3d_render_job_free`, v3d_submit.c:153-165: one
    /// `drm_gem_object_put` per BO of its `unref_list`, :164-165, each one
    /// `v3d_free_object`, v3d_bo.c:41-63). Process context: the scheduler's
    /// free, a reset bracket's `drm_sched_stop`, `drm_sched_fini` (its
    /// `cancel_job` path), or an entity kill's work.
    pub(crate) fn release(&self, render_id: u64) {
        let mut st = self.state.lock();
        if st.dead {
            return;
        }
        let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
        while let Some(i) = st.chunks.iter().position(|c| c.owner == render_id) {
            match st.chunks.remove(i) {
                Ok(chunk) => {
                    free_chunk(pt_cpu, chunk);
                    st.freed_with_render = st.freed_with_render.saturating_add(1);
                }
                Err(_) => {
                    pr_err!(
                        "pigra-v3d: overflow chunk {} of render {} could not be taken out of the registry; leaked\n",
                        i,
                        render_id,
                    );
                    return;
                }
            }
        }
    }
}

#[pin_data]
pub(crate) struct OverflowWork {
    #[pin]
    work: Work<OverflowWork>,
    pub(crate) pool: Arc<OverflowPool>,
    core: Arc<CoreDevres>,
}

impl_has_work! {
    impl HasWork<Self> for OverflowWork { self.work }
}

impl OverflowWork {
    pub(crate) fn new(core: Arc<CoreDevres>) -> Result<Arc<Self>> {
        let pool = Arc::pin_init(
            pin_init!(OverflowPool {
                state <- new_mutex!(PoolState {
                    chunks: KVec::new(),
                    dead: false,
                    allocated: 0,
                    freed_with_render: 0,
                    freed_no_bin: 0,
                    freed_at_unbind: 0,
                    leaked_at_unbind: 0,
                }),
            }),
            GFP_KERNEL,
        )?;
        Arc::pin_init(
            pin_init!(Self {
                work <- new_work!("pigra_v3d::OverflowWork"),
                pool,
                core,
            }),
            GFP_KERNEL,
        )
    }
}

/// What the OOM work hands the BIN slot (`pigra_v3d_sched_bin_overflow`, then
/// `drm.rs` `pigra_v3d_rs_bin_overflow`): the chunk's owner cell in the pool
/// (the work holds the pool's mutex across the call) and the CORE bank. Runs
/// under the slot's spinlock: field writes, one MMU flush and two MMIO writes,
/// nothing that sleeps.
pub(crate) struct OomAttach<'a> {
    owner: &'a mut u64,
    core: &'a KernelBank<'a, SZ_16K>,
    v3d_virt: u32,
    attached_to: u64,
}

impl OomAttach<'_> {
    /// The running bin's render job `render_id` owns the chunk from now on
    /// (`list_add_tail(…, &bin_job->render->unref_list)`, `v3d_irq.c:76`);
    /// the MMU is flushed (:79) and the binner gets it (:81-82).
    pub(crate) fn attach(&mut self, render_id: u64) {
        *self.owner = render_id;
        // Upstream's second `v3d_mmu_flush_all` (`v3d_irq.c:79`), after the
        // link and before BPOA, only when a bin took the chunk. Upstream has
        // dropped its `queue_lock` by then and sleeps in it; this runs under
        // the slot's spinlock with interrupts off (deviation DEV-79), so the
        // flush spins: as long as the MMU needs, or upstream's 100 ms for each
        // of its two waits when it never answers. Its runtime-PM get/put are
        // the atomic-context helpers.
        crate::drm::flush_tlb_atomic();
        program_chunk(self.core, self.v3d_virt, CHUNK_BYTES as u32);
        self.attached_to = render_id;
    }
}

impl WorkItem for OverflowWork {
    type Pointer = Arc<OverflowWork>;

    fn run(this: Arc<OverflowWork>) {
        let raw_dev = V3D_DEVICE_PTR.load(Ordering::Acquire);
        if raw_dev.is_null() {
            return;
        }
        // SAFETY: `teardown_device` cancels this work before it clears
        // `V3D_DEVICE_PTR`, after upstream's `v3d_irq_disable` order (7.4
        // `v3d_irq.c:323-345`: mask, `synchronize_irq`, clear, then
        // `cancel_work_sync`, `runtime_ops::irq_disable`): with every
        // interrupt masked and every handler finished before the cancel, no
        // OOM interrupt can queue this work again after it. The order alone
        // proves it; no precondition on the binner.
        let device: &Device = unsafe { Device::from_raw(raw_dev) };
        // SAFETY: as above.
        let bound: &Device<Bound> = unsafe { device.as_bound() };

        let core_acc = match this.core.access(bound) {
            Ok(a) => a,
            Err(_) => {
                dev_err!(bound, "pigra-v3d: overflow work — core Devres revoked\n");
                return;
            }
        };
        let core_bank = KernelBank::new(&*core_acc);

        // `v3d_bo_create` per OOM (`v3d_irq.c:46`): a fresh chunk, never a
        // reused one, allocated, zeroed, mapped and flushed with no lock held:
        // upstream's runs before its `queue_lock` and holds nothing
        // `v3d_render_job_free` takes. Safe without the pool's mutex: the IOVA
        // range is this chunk's alone (the allocator's own spin guard,
        // `pigra-v3d-mmu` `IovaAllocator`), so its PTE writes touch no index
        // another writer touches (CREATE_BO and PRIME import write theirs
        // concurrently), and the MMU flush takes no lock anywhere
        // (`flush_tlb_best_effort`; upstream `v3d_mmu_flush_all`,
        // v3d_mmu.c:70-82, is called unlocked from every BO create and free).
        let Some(chunk) = new_chunk(bound) else {
            // `v3d_irq.c:52-55`.
            dev_err!(bound, "[drm] *ERROR* Couldn't allocate binner overflow mem\n");
            return;
        };
        let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
        let iova_page_start = chunk.iova_page;
        let v3d_virt: u32 = iova_page_start << V3D_MMU_PAGE_SHIFT;
        // 7.4: `dma_handle()` is `dma_address()` (`rust/kernel/dma.rs:626`).
        let dma_handle = chunk.mem.dma_address();

        // The mutex covers only the registry entry, the attach and the counts.
        let mut st = this.pool.state.lock();
        if st.dead {
            drop(st);
            free_chunk(pt_cpu, chunk);
            return;
        }
        if st.chunks.reserve(1, GFP_KERNEL).is_err() {
            drop(st);
            free_chunk(pt_cpu, chunk);
            dev_err!(bound, "pigra-v3d: overflow work — KVec reserve failed; chunk freed\n");
            return;
        }
        if let Err(e) = st.chunks.push_within_capacity(chunk) {
            // Reserved just above, so not expected; the error hands the chunk
            // back.
            drop(st);
            free_chunk(pt_cpu, e.0);
            dev_err!(bound, "pigra-v3d: overflow work — KVec push past the reserved slot; chunk freed\n");
            return;
        }
        st.allocated = st.allocated.saturating_add(1);
        let idx = st.chunks.len() - 1;

        let mut attach = OomAttach {
            owner: &mut st.chunks[idx].owner,
            core: &core_bank,
            v3d_virt,
            attached_to: CHUNK_FREE,
        };
        // SAFETY: `attach` lives across the call; the shim calls
        // `pigra_v3d_rs_bin_overflow` with it under the BIN slot's lock, and
        // only while a bin job is in that slot.
        let attached = unsafe {
            crate::drm::pigra_v3d_sched_bin_overflow(core::ptr::from_mut(&mut attach).cast())
        } != 0;
        let render_id = attach.attached_to;
        if !attached {
            V3D_OOM_NO_ACTIVE_JOB.fetch_add(1, Ordering::Relaxed);
            // `goto out`, `drm_gem_object_put(obj)` (`v3d_irq.c:71-72`, :85):
            // no render took a reference, so the chunk is freed now, out of
            // the registry under the mutex, freed after it.
            let removed = st.chunks.remove(idx);
            match removed {
                Ok(chunk) => {
                    st.freed_no_bin = st.freed_no_bin.saturating_add(1);
                    drop(st);
                    free_chunk(pt_cpu, chunk);
                }
                Err(_) => {
                    dev_err!(
                        bound,
                        "pigra-v3d: overflow work — unattached chunk {} not in the registry; left to the teardown\n",
                        idx,
                    );
                }
            }
            return;
        }
        let owned = st.chunks.iter().filter(|c| c.owner == render_id).count();
        V3D_OOM_CHUNKS_PER_BIN_MAX.fetch_max(u32::try_from(owned).unwrap_or(u32::MAX), Ordering::Relaxed);
        if !OVERFLOW_FIRST_INSTALL.swap(true, Ordering::Relaxed) {
            dev_verbose!(
                bound,
                "pigra-v3d: overflow chunk INSTALLED chunk_idx={} iova_page_start={} v3d_virt=0x{:x} dma_handle=0x{:x} CHUNK_BYTES={}\n",
                idx,
                iova_page_start,
                v3d_virt,
                dma_handle,
                CHUNK_BYTES,
            );
        }
    }
}

/// `V3D_PTB_BPOS = 0` of the bin's publish (`v3d_bin_job_run`,
/// v3d_sched.c:191-197): called by `pigra_v3d_slot_publish`
/// (`sched_shim.c`) under the BIN slot's spinlock, right after the bin is
/// put in the slot. That is the lock under which the OOM work looks for the
/// bin (`pigra_v3d_sched_bin_overflow`), so a chunk handed out goes either to
/// the previous bin before this write, or to this bin after it. A
/// forced-timeout bin (`V3D_ABLATE_FORCE_BIN_TO_EVERY`) gets it too: it is the
/// publish's write, not the arm's.
///
/// # Safety
///
/// Called only from the BIN run's publish, in the scheduler's run of a bin
/// job: the device is bound (the teardown clears `V3D_DEVICE_PTR` and the
/// CORE bank only after `pigra_v3d_sched_unbind`, whose `drm_sched_fini` waits
/// for a run in progress) and runtime-active (`pigra_v3d_run_job` holds the
/// job's PM reference before it publishes). Hard-IRQ-off context: nothing here
/// sleeps (`Devres::access` takes no lock and no RCU section).
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_v3d_rs_bin_clear_overflow() {
    let raw_dev = V3D_DEVICE_PTR.load(Ordering::Acquire);
    let raw_core = crate::driver::V3D_CORE_DEVRES.load(Ordering::Acquire);
    if raw_dev.is_null() || raw_core.is_null() {
        // The bin's arm fails ENODEV right after (`drm.rs` `cl_bin_arm`).
        pr_err!("pigra-v3d: bin publish with no bound device: BPOS = 0 not written\n");
        return;
    }
    // SAFETY: non-null and live for the run (the contract above).
    let device: &Device = unsafe { Device::from_raw(raw_dev) };
    // SAFETY: as above.
    let bound: &Device<Bound> = unsafe { device.as_bound() };
    // SAFETY: as above; the teardown clears and frees the bank's static only
    // after `pigra_v3d_sched_unbind`.
    let core: &Arc<CoreDevres> = unsafe { &*raw_core };
    match core.access(bound) {
        Ok(acc) => clear_bin_overflow(&KernelBank::new(&*acc)),
        Err(_) => pr_err!("pigra-v3d: bin publish with the CORE bank revoked: BPOS = 0 not written\n"),
    }
}

/// Free one chunk as upstream frees its BO (`v3d_free_object`,
/// v3d_bo.c:41-63): its PTEs zeroed and the MMU flushed
/// (`v3d_mmu_remove_ptes`, v3d_mmu.c:152-163, at :48), its IOVA range given
/// back (`drm_mm_remove_node`, :56), then its memory (:62). With no page
/// table (`pt_cpu` null) only the range and the memory go. Called with or
/// without the pool's mutex (the OOM work frees its own chunk after dropping
/// it); the chunk is already out of the registry, so its range is the
/// caller's alone.
fn free_chunk(pt_cpu: *mut u32, chunk: Chunk) {
    // SAFETY: `pt_view`'s contract: `pt_cpu` is `V3D_PT_CPU_PTR`, read by a
    // caller for which the table stays live: the OOM work (the teardown clears
    // the pointer only after `cancel_sync` of this work) or a holder of the
    // pool's mutex on a registry not yet dead (the teardown clears it only
    // after `free_all_chunks`). The view is shared with CREATE_BO, PRIME
    // import and GEM free; the chunk's range is its own (the IOVA allocator
    // hands each range to one owner), so no other writer stores to it.
    if let Some(pt) = unsafe { crate::driver::pt_view(pt_cpu) } {
        crate::driver::remove_ptes_checked(pt, chunk.iova_page, chunk.num_pages);
        crate::drm::flush_tlb_best_effort();
    }
    crate::driver::iova_free_checked(chunk.iova_page, chunk.num_pages);
    drop(chunk);
}

/// A new chunk, owned by nobody and not yet in the registry: 256 KiB of DMA
/// memory, an IOVA range, its PTEs and a TLB flush (`v3d_bo_create`,
/// `v3d_irq.c:46`, whose PTE insert ends with `v3d_mmu_flush_all`,
/// `v3d_mmu.c:148`). Takes no lock of the pool (see the OOM work). `None` when
/// any step fails (the caller prints upstream's one line, `verbose` names the
/// step); nothing is left half-installed.
fn new_chunk(bound: &Device<Bound>) -> Option<Chunk> {
    let alloc = match Coherent::<u8>::zeroed_slice(bound, CHUNK_BYTES, GFP_KERNEL) {
        Ok(a) => a,
        Err(_) => {
            dev_verbose!(bound, "pigra-v3d: overflow work — alloc_coherent failed\n");
            return None;
        }
    };
    let num_pages: u32 = (CHUNK_BYTES / 4096) as u32;
    let iova_page_start = match crate::driver::V3D_IOVA_ALLOC.alloc(num_pages) {
        Ok(v) => v,
        Err(_) => {
            dev_verbose!(bound, "pigra-v3d: overflow work — V3D_IOVA_ALLOC exhausted\n");
            return None;
        }
    };
    let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
    // SAFETY: `pt_view`'s contract: read by the OOM work, valid until the
    // teardown clears it after cancelling this work. The view is shared with
    // the other PTE writers; `[iova_page_start, +num_pages)` was just handed
    // to this chunk alone by the IOVA allocator.
    let Some(pt) = (unsafe { crate::driver::pt_view(pt_cpu) }) else {
        crate::driver::iova_free_checked(iova_page_start, num_pages);
        dev_verbose!(bound, "pigra-v3d: overflow work — PT not initialised\n");
        return None;
    };
    let seg = crate::v3d_mmu::insert::SgSegment {
        paddr: alloc.dma_address(),
        len: CHUNK_BYTES,
    };
    if crate::driver::insert_ptes_checked(pt, iova_page_start, num_pages, [seg], true).is_err() {
        crate::driver::iova_free_checked(iova_page_start, num_pages);
        dev_verbose!(bound, "pigra-v3d: overflow work — insert_ptes failed\n");
        return None;
    }
    // The first of upstream's two flushes per OOM: the tail of
    // `v3d_mmu_insert_ptes` (`v3d_mmu.c:148`). The second follows the attach
    // (`v3d_irq.c:79`, `OomAttach::attach`).
    crate::drm::flush_tlb_best_effort();
    // SAFETY: `Coherent<'a, _>` and `Coherent<'static, _>` differ only in a
    // lifetime, so the layout is the same. The erased
    // `&'a Device<Bound>` is dereferenced only by the chunk's drop
    // (`dma_free_attrs`, 7.4 `rust/kernel/dma.rs:919-935`), and the
    // teardown-frees-all invariant puts every drop inside the bind. A chunk is
    // dropped only by `free_chunk`, from (1) this work (`run`: a dead
    // registry, a failed reserve or push, no bin) or (2) a holder of the
    // pool's mutex while the registry is not `dead` (`OverflowPool::release`,
    // `free_all_chunks`). No chunk exists before probe publishes
    // `V3D_OVERFLOW_WORK`: the core IRQ that queues this work stays masked
    // through probe (`runtime_ops::V3dCores::Zero`; probe holds the runtime-PM
    // usage count, so no resume opens it). The teardown
    // (`crate::drm::teardown_device`) runs `cancel_sync` of this work and then
    // `free_all_chunks`, which frees every chunk still entered and sets `dead`
    // under that mutex, before it clears `V3D_DEVICE_PTR` and returns, i.e.
    // while the device is bound (the driver data is dropped from
    // `post_unbind_rust`, before `devres_release_all`, 7.4
    // `drivers/base/dd.c:596-598`; a failed probe unwinds inside its probe).
    // Once `dead`, `release` frees nothing and `run` never enters a chunk. So
    // no chunk outlives the `'a` it came from. No new OOM reaches a freed
    // chunk: the cancel follows the IRQ mask and `synchronize_irq` (upstream's
    // `v3d_irq_disable` order, `run`'s SAFETY). A leaked chunk
    // (`free_all_chunks` with the device left active) is never dropped, so its
    // erased reference is never used at all. That is the whole CPU-side
    // argument: the CPU never touches a freed chunk, and nothing here depends
    // on the binner. The hardware half (DEV-77) is a DMA question, not one of
    // Rust soundness: no binner may still write through a chunk's IOVA once it
    // is freed. `pigra_v3d_sched_unbind`'s drain and, past it, its reset
    // (deviation DEV-66) end every run before the teardown frees the chunks,
    // and the final suspend that follows succeeds (every job freed, its PM
    // reference put). Only if that suspend still leaves V3D active (DEV-115)
    // are the chunks leaked instead, after the clock gate; upstream frees its
    // page table under a running engine (`v3d_gem.c:389-390`).
    let alloc: Coherent<'static, [u8]> =
        unsafe { core::mem::transmute::<Coherent<'_, [u8]>, Coherent<'static, [u8]>>(alloc) };
    Some(Chunk {
        mem: alloc,
        iova_page: iova_page_start,
        num_pages,
        owner: CHUNK_FREE,
    })
}

/// The registry's chunk count and how many of them render jobs own, for the
/// timeout lines and the `submit_cl[#N]` diag (`OOM_POOL`, `OOM_OWNED`). The
/// two are equal outside the OOM work; both return to 0 once every render
/// that consumed a chunk is freed. `(0, 0)` with no bind.
pub(crate) fn pool_snapshot() -> (usize, usize) {
    let raw = crate::driver::V3D_OVERFLOW_WORK.load(Ordering::Acquire);
    if raw.is_null() {
        return (0, 0);
    }
    // SAFETY: published by probe, swapped out and dropped by the teardown
    // only after `pigra_v3d_sched_unbind`, whose `drm_sched_fini` waits for the
    // timeout handler calling this, and after the `counters` debugfs file is
    // removed, which waits for the read calling it (`write_cl_counters`; the
    // unbind drops `PigraV3dBind::counters_debugfs` before `teardown_device`,
    // a failed probe drops its local before `ProbeUnwind`'s teardown).
    let work: &Arc<OverflowWork> = unsafe { &*raw };
    let st = work.pool.state.lock();
    let owned = st.chunks.iter().filter(|c| c.owner != CHUNK_FREE).count();
    (st.chunks.len(), owned)
}

/// The registry to hand a new render job: the bind's, or `None` with no
/// overflow work (probe never published one). Called from SUBMIT_CL inside
/// the live gate, so the teardown has not swapped the work out.
pub(crate) fn pool_of_bind() -> Option<Arc<OverflowPool>> {
    let raw = crate::driver::V3D_OVERFLOW_WORK.load(Ordering::Acquire);
    if raw.is_null() {
        return None;
    }
    // SAFETY: see above; an ioctl inside the live gate runs before
    // `live_kill`, which comes before the teardown swaps the pointer.
    let work: &Arc<OverflowWork> = unsafe { &*raw };
    Some(work.pool.clone())
}

/// Drain pending work synchronously. Must be called from the teardown
/// (`teardown_device`, run by `PigraV3dBind`'s `PinnedDrop`) before the Arc
/// drops, so no work runs after the bind's banks and module statics are gone.
/// 7.4's `rust/kernel/workqueue.rs` has no `cancel_work_sync` wrapper.
pub(crate) fn cancel_sync(work: &Arc<OverflowWork>) {
    // SAFETY: `self.work` is the `#[pin]` Work field declared via
    // `impl_has_work!`. The raw `work_struct` pointer is valid for as long
    // as the Arc lives; `cancel_work_sync` is sound on any valid
    // `work_struct` (including a never-queued one).
    let raw = unsafe { Work::raw_get(&work.work as *const _) };
    // SAFETY: as above.
    if unsafe { bindings::cancel_work_sync(raw) } {
        // The work was pending: its enqueue leaked one reference
        // (`Arc::into_raw`, rust/kernel/workqueue.rs `__enqueue`) that only
        // its run takes back, and a cancelled work never runs.
        // SAFETY: that reference points at this same allocation
        // (`Arc::as_ptr`), and no run will reclaim it.
        drop(unsafe { Arc::from_raw(Arc::as_ptr(work)) });
    }
}

/// `cancel_work_sync(&v3d->overflow_mem_work)` of `v3d_irq_disable` (7.4
/// v3d_irq.c:344) for the bound device's work, from `runtime_ops::irq_disable`
/// (a runtime suspend, the teardown's clock gate) and from a reset. A no-op
/// with no work published.
pub(crate) fn cancel_bind_work() {
    let raw = crate::driver::V3D_OVERFLOW_WORK.load(Ordering::Acquire);
    if raw.is_null() {
        return;
    }
    // SAFETY: the teardown swaps the pointer out only after (a)
    // `pigra_v3d_sched_unbind`, past which no reset runs (a timeout's or the
    // unbind's own reset item), (b) its final runtime suspend, past which no
    // suspend callback runs, and (c) `gate_clock_left_enabled`, its own
    // caller.
    let work: &Arc<OverflowWork> = unsafe { &*raw };
    cancel_sync(work);
}

/// Free every chunk still in the registry, as `free_chunk` frees it: those of
/// render jobs not freed by the unbind (a render left in an open fd's entity,
/// freed by its kill after the unbind, never runs again; one whose payload
/// `cancel_job` leaked). The registry is dead from here on (a render job freed
/// later frees nothing), and its counts are printed.
/// Must be called after `cancel_sync` (no OOM work left) and after
/// `pigra_v3d_sched_unbind` (no job on the hardware: its drain and reset,
/// deviation DEV-66), from the teardown before `V3D_PT_CPU_PTR` is cleared.
///
/// `left_active`: the final runtime suspend left V3D active although the drain
/// ended every run, because of `power/control` = `on`, a `runtime_error` or a
/// failed callback (deviation DEV-115). Then every chunk is leaked instead
/// (`core::mem::forget`: the memory and its IOVA range stay allocated, nothing
/// touches them again), as upstream leaks a pending render with the overflow
/// BOs on its `unref_list`, and no TLB flush is issued to the gated V3D.
/// Counted in `leaked_at_unbind`.
///
/// Errors are reported and passed over: this runs during teardown, where
/// panic would crash the whole kernel and a single failed range leaves at
/// worst a stale TLB entry on an MMU that is about to be powered off. With no
/// fd open the device has normally autosuspended, so `GRAFX_V3D` may be gated
/// here, and `flush_tlb_best_effort` skips the flush.
pub(crate) fn free_all_chunks(work: &Arc<OverflowWork>, left_active: bool) {
    let pt_cpu = crate::driver::V3D_PT_CPU_PTR.load(Ordering::Acquire);
    let mut st = work.pool.state.lock();
    // The DMA memory goes now, while the device is bound, not with the last
    // render job that keeps the registry alive; with V3D left active it is
    // never freed (above).
    while let Some(chunk) = st.chunks.pop() {
        if left_active {
            core::mem::forget(chunk);
            st.leaked_at_unbind = st.leaked_at_unbind.saturating_add(1);
        } else {
            free_chunk(pt_cpu, chunk);
            st.freed_at_unbind = st.freed_at_unbind.saturating_add(1);
        }
    }
    st.dead = true;
    pr_verbose!(
        "pigra-v3d: overflow chunks of the bind: allocated={} freed_with_render={} freed_no_bin={} freed_at_unbind={} leaked_at_unbind={}\n",
        st.allocated,
        st.freed_with_render,
        st.freed_no_bin,
        st.freed_at_unbind,
        st.leaked_at_unbind,
    );
}
