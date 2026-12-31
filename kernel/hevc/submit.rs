// SPDX-License-Identifier: GPL-2.0
//
//! A frame from `pigra_hevc_device_run` to the hardware, and a stream from
//! STREAMON to STREAMOFF.
//!
//! The C shim passes the raw control payloads and the frame's DMA addresses.
//! `prepare_job` builds a job: the mirror's `decode_slice` writes the Phase 1
//! program of every slice into a command buffer, and the Phase 2 registers are
//! assembled in memory. `arm_async_inner` queues the job and starts Phase 1
//! when the Argon is free. The IRQ thread (`irq.rs`) checks Phase 1, starts
//! Phase 2 and completes the job.
//!
//! Phase 1 registers go through `CmdBufBank`, a DMA-coherent list the Argon
//! replays once `RPI_CFNUM` and `RPI_CFBASE` are written. Phase 2 registers are
//! written directly (upstream's `phase2_claimed` uses `apb_write` /
//! `apb_write_vc_addr`).
//!
//! Every gate that abandons a frame goes through `reject_warn!` and names
//! itself in dmesg.
//!
//! HEVC_DEVRES, INTC_DEVRES, IN_FLIGHT_QUEUE and HEVC_CLK are module statics
//! because the m2m worker runs without a `Device<Bound>` and cannot reach the
//! driver's private data. `fops.owner` keeps the module loaded while an fd is
//! open, but not the device bound: a sysfs unbind does not wait for open fds.
//! [`HEVC_DEVRES`] says what keeps the statics valid.

use core::cell::Cell;
use core::sync::atomic::{AtomicI32, AtomicPtr, AtomicU32, AtomicU64, AtomicUsize, Ordering};

use kernel::alloc::KVec;
// `Io` has read32/write32; `relaxed()` lives on `Mmio` only
// (rust/kernel/io.rs:1425), which a `&IoMem` reaches through `IoBase::as_view`.
use kernel::io::{Io, IoBase};
use kernel::prelude::*;
use kernel::sync::{Arc, Mutex};

use crate::bank::HevcDevres;
use crate::mmio_adapter::KernelBank;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::phase1::{
    NUM_SCALING_FACTORS, RPI_CFBASE, RPI_CFNUM, RPI_CFSTATUS, RPI_COEFFWBASE, RPI_COEFFWSTRIDE,
    RPI_PUWBASE, RPI_PUWSTRIDE, RPI_STATUS,
};
use crate::pigra_regs::argon::{vc_addr, vc_len};

// uAPI types from the mirror crate.
use crate::mirror::pre_slice::SliceMsgs;
use crate::mirror::v4l2_hevc::{DecodeParams, Pps, ScalingMatrix, SliceParams, Sps};





/// `RPI_CFBASE` holds a VideoCore address, in units of 64 bytes:
/// `apb_write_vc_addr_final` (hevc_d_hw.h:129-134).
const VC_ADDR_SHIFT: u32 = 6;

/// The `minus3` bias of `sps.log2_min_luma_coding_block_size_minus3`
/// (H.265 7.4.3.2.1), added back to recover log2 of the minimum luma CB
/// size, as upstream's `s->sps.log2_min_luma_coding_block_size_minus3
/// + 3` (hevc_d_h265.c:1362).
const LOG2_MIN_CB_SIZE_BIAS: u8 = 3;

/// Shift widths are undefined at or above the operand width; `ctb_size_px`
/// is `1u32 << log2_ctb_size`, so reject any SPS claiming a log2 CTB size
/// that a `u32` cannot represent. Upstream does not check: it relies on the
/// userspace parser to pass conforming values.
const LOG2_CTB_SIZE_LIMIT: u8 = u32::BITS as u8;

/// Budget of the decode watchdog, ms, for Phase 1 and Phase 2 of one frame,
/// which take 1-2 ms. The value is that of the cedrus stateless decoder
/// (cedrus_dec.c:110-111, `msecs_to_jiffies(2000)`); upstream's hevc_dec has
/// no timeout (deviation DEV-71). The C shim gets it as its `delay_ms`
/// argument.
pub(crate) const HEVC_WATCHDOG_TIMEOUT_MS: i64 = 2000;

/// Expiries that found a job past its budget and completed the queue with
/// ERROR. Zero over any clean decode; printed as `watchdog_timeout=` on the
/// `stopped:` line.
pub(crate) static HEVC_WATCHDOG_FIRED: AtomicU32 = AtomicU32::new(0);
/// Expiries that found the in-flight queue held by another executor and
/// waited for its mutex. Printed as `watchdog_waited=`.
pub(crate) static HEVC_WATCHDOG_WAITED: AtomicU32 = AtomicU32::new(0);
/// `ktime_get_ns` of the latest Phase-1 or Phase-2 trigger on the
/// Argon (`arm_p1_job`, `arm_p2_head`; both run under the in-flight queue
/// mutex, and so does the expiry that reads this). The expiry resets the
/// Argon only once this too is a full `HEVC_WATCHDOG_TIMEOUT_MS` old.
/// cedrus arms its watchdog right before each trigger (cedrus_dec.c:109-113),
/// so it never resets an engine started less than 2 s earlier either. A
/// job's `armed_at` is not that clock: it is stamped when the job is built
/// and keeps growing through queue residency and through any sleep of the
/// IRQ thread under the mutex (irq.rs `ReallocRerunP1`), after which the
/// same event may start a Phase 1 that a reset would cut mid-DMA.
pub(crate) static HEVC_LAST_ARM_NS: AtomicU64 = AtomicU64::new(0);
/// Expiries that found the head past its budget while the Argon had been
/// triggered within it (`HEVC_LAST_ARM_NS`), and re-armed the watchdog instead
/// of resetting a running engine. Zero over a clean decode; printed as
/// `watchdog_deferred=`.
pub(crate) static HEVC_WATCHDOG_DEFERRED: AtomicU32 = AtomicU32::new(0);

/// Per-call-site budget for decode-gate rejection warnings.
///
/// Upstream emits an unratelimited `v4l2_warn` at every `goto fail` that
/// abandons a frame (hevc_d_h265.c:1802, :1809, :1816, :1974), one line per
/// rejected frame, which floods the kernel log at any frame rate.
/// `rust/kernel/print.rs` has `pr_warn_once!` but no ratelimited variant, and
/// one line per module load does not tell whether a gate fires on the first
/// frame only or on every frame. Eight lines per site do.
const HEVC_REJECT_LOG_BUDGET: u32 = 8;

/// `debug` module parameter level at which upstream prints that a buffer has
/// grown: `hevc_d_dbg(1, ...)`, hevc_d_h265.c:286, :2140, :2152.
const HEVC_DBG_LEVEL_REALLOC: core::ffi::c_int = 1;
/// The level of the result of a Phase 1 with a full buffer, "Post wait":
/// `hevc_d_dbg(2, ...)`, hevc_d_h265.c:2177.
const HEVC_DBG_LEVEL_EXHAUSTED: core::ffi::c_int = 2;
/// The level of "Missing unused DPB ent": `hevc_d_dbg(2, ...)`,
/// hevc_d_h265.c:1904-1906.
const HEVC_DBG_LEVEL_UNUSED_DPB: core::ffi::c_int = 2;

/// A line of upstream's `hevc_d_dbg(level, ...)` prints now: at that `debug`
/// level, and under `verbose` like every other trace line of this module.
fn dbg_enabled(level: core::ffi::c_int) -> bool {
    // SAFETY: argument-less C reader of a module parameter (`READ_ONCE`), any
    // context.
    crate::verbose::enabled() || unsafe { crate::v4l2::pigra_hevc_c_debug_level() } >= level
}

/// The slot number of a job that holds no command buffer and no PU/Coeff slot
/// (`pigra_hevc_rs_queue_refused`): past every real one.
pub(crate) const HEVC_NO_SLOT: u8 = u8::MAX;
const _: () = assert!(
    HEVC_DEC_ENV_COUNT <= HEVC_NO_SLOT as usize && HEVC_P2BUF_COUNT <= HEVC_NO_SLOT as usize
);

/// Upstream's `v4l2_warn` before `goto fail`: report a decode gate that
/// abandons the frame without arming the hardware, then let the caller return
/// its `Err`. Every `return Err` on the submit path that drops a frame goes
/// through this macro, because userspace cannot tell a silent reject from a
/// hardware hang.
///
/// Each expansion has its own counter, so a chatty gate cannot mask a quiet
/// one. `Relaxed` is sufficient: the counter only bounds log volume.
macro_rules! reject_warn {
    ($($arg:tt)*) => {{
        static REJECT_LOG_N: AtomicU32 = AtomicU32::new(0);
        if REJECT_LOG_N.fetch_add(1, Ordering::Relaxed) < HEVC_REJECT_LOG_BUDGET {
            ::kernel::pr_warn!($($arg)*);
        }
    }};
}

/// Cap per frame on growing an exhausted pool and re-running Phase 1.
///
/// Upstream has none (`phase1_thread` re-enters `phase1_claimed`,
/// hevc_d_h265.c:2124-2167) and relies on `dma_alloc_attrs` failing in the
/// end. A retry grows the pool by 4/3 and 3/2 alternately (`pools::next_size`
/// over the `round_up_size` buckets, hevc_d_video.c:38-44), so it doubles every
/// two retries. On an 8 GiB Pi 5 an unbounded loop would walk an 8 MiB pool
/// into the GiB range before it failed. 8 retries give 16 times the size
/// derived from the stream, enough for the legitimate cause: a CTB-row count
/// far from what the `wxh` heuristic assumes, such as a WPP stream one CTB
/// wide. A stream that needs more is malformed, and its frame is completed
/// with ERROR (deviation DEV-150).
pub(crate) const HEVC_P1_REALLOC_MAX_RETRIES: u32 = 8;

/// Module-static `Arc<HevcDevres>` for the HEVC MMIO bank.
///
/// Published near the end of `PigraHevcDriver::probe` for the m2m worker, which
/// calls `device_run` without a `Device<Bound>`.
///
/// # Lifetime of the four probe statics
///
/// `HEVC_DEVRES`, [`IN_FLIGHT_QUEUE`], [`INTC_DEVRES`] and [`HEVC_CLK`] are
/// published by `probe` (`driver.rs` `stash`) before `/dev/video<N>` exists
/// and freed by `release_statics` (the `_statics` field drop) after
/// `driver::unbind_teardown` and after `free_irq` (the `_hevc_irq` field
/// drop). An open fd does not prolong this: its module reference only stops
/// rmmod, and a sysfs unbind goes on under it. Every reader is one of:
///
/// - a gated call: `device_run`'s [`pigra_hevc_rs_arm_async`] (and through it
///   `prepare_job` and the push-path [`arm_p1_job`]),
///   [`pigra_hevc_rs_h265_start`], [`pigra_hevc_rs_h265_stop`]. The C shim
///   makes them only inside `pigra_hevc_live_enter(hd)` for the live bind
///   (the liveness gate in v4l2_shim.c). Teardown's first step,
///   `pigra_hevc_live_kill` in `v4l2_unpublish`, waits every such section out
///   and refuses all later ones, and an fd of an earlier bind compares unequal
///   after a rebind;
/// - the IRQ thread, `handle_threaded` and what its dispatch calls: it
///   runs only while the IRQ is registered, and `free_irq` waits for it
///   (`ThreadedRegistration`'s drop, rust/kernel/irq/request.rs:446-458)
///   before `release_statics`;
/// - the watchdog expiry, disarmed by `pigra_hevc_dev_unbind`
///   (`cancel_delayed_work_sync`, teardown's last step) before
///   `release_statics`;
/// - teardown itself (`driver::unbind_teardown`, the unique reclaimer).
///
/// A probe that fails after publishing withdraws them the same way: its
/// `statics_guard` frees the IRQ, then the statics, and once the node may
/// have existed its `teardown_guard` runs `driver::unbind_teardown` first
/// (`driver.rs`). The next probe re-publishes only after this remove
/// returned (the driver core serialises one device's remove and probe).
pub(crate) static HEVC_DEVRES: AtomicPtr<Arc<HevcDevres>> =
    AtomicPtr::new(core::ptr::null_mut());

/// The in-flight job queue, up to `MAX_DEPTH + 1` jobs (see `prepare_job`). The
/// m2m worker pushes (`pigra_hevc_rs_arm_async`), the threaded IRQ handler in
/// `irq.rs` consumes. The lock is heap-pinned by probe and freed by
/// `release_statics` after the queue is drained and the IRQ is freed.
///
/// The lock is a sleeping `Mutex`, and one executor holds it for a whole
/// operation. None of its takers is atomic: the threaded IRQ handler (irq
/// kthread), `device_run` (ioctl process context via `v4l2_m2m_try_schedule`,
/// or `system_wq` `job_work`, v4l2-mem2mem.c:386-405), the watchdog
/// (`system_wq` delayed work), `pigra_hevc_rs_h265_stop` (STREAMOFF/close) and
/// `driver::unbind_teardown` (remove). The hard-IRQ `HevcIrqHandler::handle`
/// only bumps the `AtomicU64` SEQ counters and never touches the queue.
///
/// Ownership: a queued job is reachable only as a borrow of the locked
/// `KVec` (no raw pointer to one exists), and it leaves the queue only by
/// `KVec::remove` under the lock, which moves its `KBox` to exactly one
/// context. That context completes and drops it (IRQ `PopComplete*`, the
/// watchdog, `driver::unbind_teardown`), or drops it uncompleted
/// (`unwind_unarmed_push`, whose C caller completes the buffers). Executors
/// hold the lock across their sleeping steps (`dma_alloc_attrs` of a pool
/// realloc, the completion helpers), so no other context can pop and free the
/// job one of them is working on. Upstream has the same single-executor
/// property from its claim queue: a callback runs with `ictl->no_sched` raised
/// and the next one is scheduled only after it returns (hevc_d_hw.c:86-106,
/// :136-170).
///
/// Lock order: the ioctl and driver-core locks, then this mutex, then the
/// ctrl-handler, clk, vb2 and m2m locks the completions take inside it. It is
/// never taken under a `Devres::try_access` guard: that guard is an RCU
/// read-side section, and nothing in it may sleep.
///
/// Validity of the pointer: the lifetime rules on [`HEVC_DEVRES`].
pub(crate) static IN_FLIGHT_QUEUE: AtomicPtr<InFlightQueue> =
    AtomicPtr::new(core::ptr::null_mut());

/// The jobs [`IN_FLIGHT_QUEUE`] holds, head first.
pub(crate) type InFlightJobs = KVec<KBox<crate::job::PigraHevcJob>>;
/// The lock around [`InFlightJobs`], see [`IN_FLIGHT_QUEUE`].
pub(crate) type InFlightQueue = Mutex<InFlightJobs>;

/// Module-static `Arc<IntcDevres>` for the Argon INTC MMIO bank.
pub(crate) static INTC_DEVRES: AtomicPtr<Arc<crate::bank::IntcDevres>> =
    AtomicPtr::new(core::ptr::null_mut());

/// Number of PU/Coeff slots of a stream, `HEVC_D_P2BUF_COUNT` (hevc_d.h:47);
/// upstream's per-ctx `pu_bufs[3]` / `coeff_bufs[3]` (hevc_d.h:133-135).
/// Upstream bumps `p2idx` in phase1_done (hevc_d_h265.c:2114-2115);
/// `prepare_job` takes the first slot no queued job of the stream holds (see
/// there for why a free one always exists). Must equal
/// `PIGRA_HEVC_P2BUF_COUNT` in v4l2_shim.h.
pub(crate) const HEVC_P2BUF_COUNT: usize = 3;

/// In-flight pipeline depth offered to the m2m core. `arm_async_inner` calls
/// `job_finish` early whenever the queue is shorter than this after the push
/// (hevc_d_h265.c:2392-2396), which lets the m2m core call `device_run(N+1)`
/// while N is still on the Argon.
///
/// Invariant: `HEVC_PIPELINE_DEPTH <= HEVC_P2BUF_COUNT`, because each job in
/// flight claims one PU/Coeff slot.
pub(crate) const HEVC_PIPELINE_DEPTH: usize = 3;

/// In-flight queue length observed at push time, bucketed. `_0` counts jobs
/// that arrived at an empty queue: the hardware was idle. `_2P` counts those
/// that found two or more jobs in flight.
pub(crate) static HEVC_DEPTH_AT_PUSH_0: AtomicU32 = AtomicU32::new(0);
pub(crate) static HEVC_DEPTH_AT_PUSH_1: AtomicU32 = AtomicU32::new(0);
pub(crate) static HEVC_DEPTH_AT_PUSH_2P: AtomicU32 = AtomicU32::new(0);
pub(crate) static HEVC_DEPTH_PUSH_TOTAL: AtomicU32 = AtomicU32::new(0);
/// Phase 1 completions that were neither complete nor out of space: upstream's
/// `check_status` `return -1` (hevc_d_h265.c:2023), and the guard ahead of it
/// against an all-zero readback (`cfnum == 0`: the read did not reach a powered
/// register). Zero over a clean decode. It is printed with each occurrence, so
/// a run that exhausted the log budget still reports the true total.
pub(crate) static HEVC_P1_SHORT_COMPLETE: AtomicU32 = AtomicU32::new(0);

/// Software time spent building the job before it is armed.
pub(crate) static HEVC_PREP_US_SUM: AtomicU64 = AtomicU64::new(0);
pub(crate) static HEVC_PREP_N: AtomicU64 = AtomicU64::new(0);
/// Per-frame command-list length handed to Phase 1.
pub(crate) static HEVC_CMDLEN_SUM: AtomicU64 = AtomicU64::new(0);
pub(crate) static HEVC_CMDLEN_N: AtomicU64 = AtomicU64::new(0);
pub(crate) static HEVC_CMDLEN_MAX: AtomicU64 = AtomicU64::new(0);
static HEVC_CMD_DUMPED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// Under `verbose`, one report per this many pushes. A line per frame costs 5-8 % of the decode
/// throughput.
const HEVC_DEPTH_DIAG_PERIOD: u32 = 300;
const _: () = {
    assert!(
        HEVC_PIPELINE_DEPTH <= HEVC_P2BUF_COUNT,
        "HEVC_PIPELINE_DEPTH must not exceed HEVC_P2BUF_COUNT"
    );
    assert!(
        HEVC_PIPELINE_DEPTH <= crate::mirror::pipeline::MAX_DEPTH,
        "HEVC_PIPELINE_DEPTH must not exceed pipeline::MAX_DEPTH"
    );
};

/// Upstream `HEVC_D_P1BUF_COUNT` (hevc_d.h:42, `#define HEVC_D_P1BUF_COUNT 3`):
/// the Phase 1 half of the per-ctx `dec_env` pool size.
const HEVC_P1BUF_COUNT: usize = 3;

/// Number of Phase 1 command buffers of one stream, upstream's
/// `HEVC_D_DEC_ENV_COUNT = HEVC_D_P1BUF_COUNT + HEVC_D_P2BUF_COUNT`
/// (hevc_d.h:53), the size of the per-ctx `dec_pool` whose every `dec_env`
/// owns one `cmd` buffer (hevc_d_h265.c:163, allocated in `dec_env_init`,
/// :1473-1503). `prepare_job` takes the first one no queued job of the
/// stream holds (upstream's `dec_env_new` free list, :1422-1438). At most
/// `MAX_DEPTH` jobs are queued at that point, so 6 always leaves a free one.
/// Must equal `PIGRA_HEVC_DEC_ENV_COUNT` in v4l2_shim.h.
pub(crate) const HEVC_DEC_ENV_COUNT: usize = 6;
const _: () = assert!(HEVC_DEC_ENV_COUNT == HEVC_P1BUF_COUNT + HEVC_P2BUF_COUNT);
const _: () = assert!(HEVC_PIPELINE_DEPTH < HEVC_DEC_ENV_COUNT);

/// Pushes taken back by [`unwind_unarmed_push`] because `arm_p1_job` failed
/// after the job was queued. Zero on a healthy device.
pub(crate) static HEVC_ARM_P1_UNWOUND: AtomicU32 = AtomicU32::new(0);

/// Number of colmv slots of one stream, one per possible CAPTURE buffer:
/// `VB2_MAX_FRAME` = 32 (include/media/videobuf2-core.h:23), upstream's
/// `HEVC_D_AUX_ENT_COUNT` (hevc_d.h:97), the length of its per-ctx
/// `aux_ents[]`. Slots are bound and their buffers allocated on first use
/// (`StreamPools::aux_q_new`), so an unused one costs no DMA memory.
pub(crate) const HEVC_COLMV_POOL_SIZE: usize = 32;

/// `ColmvSlot::bound_to_index` of a slot that was never bound to a CAPTURE
/// buffer. No `vb2_buf.index` is negative.
pub(crate) const HEVC_COLMV_SLOT_FREE: i32 = -1;

/// "No colmv slot" in a reference holder: upstream's NULL
/// `struct hevc_d_q_aux *` in `s->ref_aux[]`, `s->frame_aux`,
/// `de->frame_aux`, `de->col_aux` (hevc_d_h265.c:195-196, :234-235).
pub(crate) const HEVC_COLMV_NO_REF: i32 = -1;

/// One slot in a stream's colmv pool, upstream's `struct hevc_d_q_aux`
/// (hevc_d_h265.c:136-141): its collocated-MV buffer (0 = not allocated yet),
/// the CAPTURE `vb2_buf.index` it is bound to, and its reference count.
///
/// Upstream moves a slot whose count drops to 0 onto `ctx->aux_free` and
/// clears `aux_ents[q_index]` under `aux_lock` (`aux_q_release`, :427-446).
/// Here "on the free list" is `refcount == 0`: only the m2m worker
/// (`prepare_job` / `arm_async_inner`, one `device_run` at a time
/// device-wide) takes references and (re)binds slots; the IRQ thread and
/// the watchdog only drop references (`Drop for PigraHevcJob`). A count the
/// worker reads as 0 therefore stays 0 until the worker itself raises it,
/// which is what lets plain atomics stand in for the spinlock.
pub(crate) struct ColmvSlot {
    /// DMA address of the slot's C-owned buffer (`pigra_hevc_c_colmv_alloc`),
    /// 0 until the first `mk_aux` frame lands on the slot. Kept while the
    /// slot is free, like upstream's `aux_free` entries (freed only at
    /// STREAMOFF, `aux_q_uninit` :441-450).
    pub(crate) dma: AtomicU64,
    /// CAPTURE `vb2_buf.index` this slot was last bound to, or
    /// `HEVC_COLMV_SLOT_FREE`. Meaningful only while `refcount > 0`.
    pub(crate) bound_to_index: AtomicI32,
    /// Upstream `aq->refcount` (hevc_d_h265.c:138).
    pub(crate) refcount: AtomicU32,
}

/// One Phase 1 command buffer of a stream, upstream's
/// `de->cmd` and `de->cmd_max` of one `dec_env` (hevc_d_h265.c:163-165),
/// allocated at STREAMON (`dec_env_init`, :1487-1496) and grown in place by
/// `prepare_job` (`cmds_check_space`, :266-291). Only the m2m worker writes
/// these fields, and only for a buffer no queued job holds.
pub(crate) struct CmdSlot {
    /// Kernel virtual address of the C-owned buffer (`attrs` 0 = mapped).
    cpu: AtomicPtr<u8>,
    /// Its DMA address (`RPI_CFBASE` source).
    dma: AtomicU64,
    /// `de->cmd_max`: capacity in `u64` entries.
    max: AtomicUsize,
}

/// The decode pools of one OUTPUT stream, the per-ctx fields of upstream's
/// `struct hevc_d_ctx` (hevc_d.h:99-148): `fatal_err` (:111), `pu_bufs[]` /
/// `coeff_bufs[]` (:134-135), `aux_ents[]` (:144) and `colmv_picsize` (:147).
/// Created by `pigra_hevc_rs_h265_start` (upstream `hevc_d_h265_start`,
/// hevc_d_h265.c:2339-2389), handed to C as an opaque handle kept in the ctx,
/// passed back on every `device_run`, freed by `pigra_hevc_rs_h265_stop` once
/// this ctx's jobs are gone (leaked with the C buffers otherwise). Every job
/// points at it (`PigraHevcJob::stream`) for the pool realloc and for dropping
/// its colmv references.
///
/// Shared between the m2m worker (`prepare_job`, one `device_run` at a time
/// device-wide), the threaded IRQ (`pool_realloc_exhausted`, only for a
/// slot no other job holds; job drops) and the watchdog (job drops), hence
/// the atomics.
pub(crate) struct StreamPools {
    /// C `struct pigra_hevc_stream_bufs *` owning the DMA memory.
    bufs: *mut core::ffi::c_void,
    /// Negotiated stream dimensions (`ctx->dst_fmt` at STREAMON).
    width: u32,
    height: u32,
    /// Upstream `ctx->fatal_err` (hevc_d.h:111, set in `phase1_thread`
    /// at hevc_d_h265.c:2148, checked in `phase1_claimed` at :2190): a
    /// realloc that freed a pool and could then allocate neither the new nor
    /// the old size leaves that slot with no memory at all. `prepare_job`
    /// rejects every later frame of this stream until STREAMOFF/STREAMON.
    fatal: core::sync::atomic::AtomicBool,
    /// DMA address of each PU / Coeff slot.
    pu_dma: [AtomicU64; HEVC_P2BUF_COUNT],
    coeff_dma: [AtomicU64; HEVC_P2BUF_COUNT],
    /// Current allocation size in bytes of each PU / Coeff slot. Seeded at
    /// STREAMON from the validated `StreamDesc` and grown when Phase 1 runs
    /// out of space, per slot, because only the slot of that job is
    /// reallocated (upstream's per-`p2idx` `ctx->pu_bufs[]` /
    /// `ctx->coeff_bufs[]`, hevc_d_h265.c:2129-2130).
    ///
    /// `prepare_job` derives the PU/Coeff strides from these (upstream's
    /// `phase1_claimed`, hevc_d_h265.c:2208-2214, divides the allocation size
    /// by the CTB-row count), so a slot that grew keeps its larger stride for
    /// every later frame that lands on it.
    pu_size: [AtomicU64; HEVC_P2BUF_COUNT],
    coeff_size: [AtomicU64; HEVC_P2BUF_COUNT],
    /// Upstream `ctx->pu_size_max` / `ctx->coeff_size_max` (hevc_d.h:137-138):
    /// the largest size any slot's exhausted-pool realloc reached in this
    /// stream, the floor of every later realloc (`pools::realloc_size`,
    /// hevc_d_h265.c:2133-2151). Zeroed with the pools in `h265_ctx_uninit`
    /// (:2320-2321) = a fresh `StreamPools` per STREAMON here.
    pu_size_max: AtomicU64,
    coeff_size_max: AtomicU64,
    /// Upstream `ctx->colmv_stride` (hevc_d.h:146): 0 until the stream's
    /// first colmv buffer is allocated, then `ALIGN(dst_fmt.width, 64)`
    /// (`aux_q_alloc`, hevc_d_h265.c:345); zeroed at STREAMOFF
    /// (`aux_q_uninit`, :459) = a fresh `StreamPools` per STREAMON here.
    colmv_stride: AtomicU32,
    /// Upstream `ctx->aux_ents[]` (hevc_d.h:144), `HEVC_COLMV_POOL_SIZE` long.
    colmv: KVec<ColmvSlot>,
    /// Upstream `s->ref_aux[]` (hevc_d_h265.c:234): the colmv slot each DPB
    /// entry of the last set-up frame holds a reference on. m2m worker only.
    ref_aux: [AtomicI32; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX],
    /// Upstream `s->frame_aux` (hevc_d_h265.c:235): the last set-up frame's
    /// own colmv slot. m2m worker only.
    frame_aux: AtomicI32,
    /// The per-`dec_env` command buffers (upstream `ctx->dec_pool[i].cmd`,
    /// allocated in `dec_env_init`, hevc_d_h265.c:1473-1503).
    cmd: [CmdSlot; HEVC_DEC_ENV_COUNT],
    /// Live `PigraHevcJob`s pointing at this stream: raised before a
    /// job is built (`prepare_job`), lowered as the last access of its
    /// `Drop`. `pigra_hevc_rs_h265_stop` frees the stream only at 0: a job
    /// already popped from the in-flight queue but not yet dropped still
    /// releases colmv references here.
    jobs: AtomicU32,
}

impl StreamPools {
    /// DMA address of colmv slot `slot`, 0 for `HEVC_COLMV_NO_REF`.
    fn colmv_dma(&self, slot: i32) -> u64 {
        usize::try_from(slot)
            .ok()
            .and_then(|i| self.colmv.get(i))
            .map_or(0, |s| s.dma.load(Ordering::Acquire))
    }

    /// Mirror of `aux_q_ref_idx` (hevc_d_h265.c:399-412): take a reference
    /// on the colmv slot bound to CAPTURE buffer `vb_index`, or return
    /// `HEVC_COLMV_NO_REF` when none is (a slot at refcount 0 is on the
    /// free list, unbound upstream). Never binds, never allocates: a DPB
    /// entry whose frame wrote no MVs has none, and the frame fails if that
    /// entry is the collocated one ("Missing DPB ent for col", :1970-1979;
    /// here in `arm_async_inner`). m2m worker only.
    fn aux_q_ref_idx(&self, vb_index: u32) -> i32 {
        let Ok(target) = i32::try_from(vb_index) else {
            return HEVC_COLMV_NO_REF;
        };
        match self.colmv.iter().position(|slot| {
            slot.refcount.load(Ordering::Acquire) != 0
                && slot.bound_to_index.load(Ordering::Acquire) == target
        }) {
            Some(i) => self.aux_q_ref(i as i32),
            None => HEVC_COLMV_NO_REF,
        }
    }

    /// Mirror of `aux_q_ref` (hevc_d_h265.c:414-425): one more reference on
    /// `slot` (no-op for `HEVC_COLMV_NO_REF`); returns `slot`.
    fn aux_q_ref(&self, slot: i32) -> i32 {
        if let Some(s) = usize::try_from(slot).ok().and_then(|i| self.colmv.get(i)) {
            s.refcount.fetch_add(1, Ordering::AcqRel);
        }
        slot
    }

    /// Mirror of `aux_q_release` (hevc_d_h265.c:427-446): drop one
    /// reference on `slot` (no-op for `HEVC_COLMV_NO_REF`). At 0 the slot
    /// is free (see `ColmvSlot`). Callable from any context.
    fn aux_q_release(&self, slot: i32) {
        let Some(s) = usize::try_from(slot).ok().and_then(|i| self.colmv.get(i)) else {
            return;
        };
        if s
            .refcount
            .try_update(Ordering::AcqRel, Ordering::Acquire, |r| r.checked_sub(1))
            .is_err()
        {
            // Unreachable while every release pairs with a ref; say so
            // instead of wrapping the count.
            pr_err!("pigra_hevc: colmv slot {} released at refcount 0\n", slot);
        }
    }

    /// Mirror of `aux_q_new` (hevc_d_h265.c:367-397) with its lazy
    /// `aux_q_alloc` (:331-365): a reference on the colmv slot for the frame
    /// being decoded into CAPTURE buffer `vb_index`: the slot already bound
    /// to that index (:378-380), else a free slot that still holds a buffer
    /// (`aux_free`, :382-389), else a never-used slot whose buffer is
    /// allocated now (`aux_q_alloc`, :393-394). Called only for `mk_aux`
    /// frames (upstream :1945-1946), so a stream without
    /// `sps_temporal_mvp_enabled_flag` never allocates one.
    ///
    /// Sleeps (`dma_alloc_attrs`): m2m worker context only.
    fn aux_q_new(&self, vb_index: u32) -> Result<i32> {
        let target = match i32::try_from(vb_index) {
            Ok(t) if (vb_index as usize) < HEVC_COLMV_POOL_SIZE => t,
            _ => {
                reject_warn!(
                    "pigra_hevc: Failed to obtain aux storage for frame (CAPTURE index {} >= {})\n",
                    vb_index,
                    HEVC_COLMV_POOL_SIZE,
                );
                return Err(EINVAL);
            }
        };
        let live = self.aux_q_ref_idx(vb_index);
        if live != HEVC_COLMV_NO_REF {
            return Ok(live);
        }
        let free = |allocated: bool| {
            self.colmv.iter().position(|slot| {
                slot.refcount.load(Ordering::Acquire) == 0
                    && (slot.dma.load(Ordering::Acquire) != 0) == allocated
            })
        };
        let Some(i) = free(true).or_else(|| free(false)) else {
            reject_warn!(
                "pigra_hevc: Failed to obtain aux storage for frame (all {} colmv slots referenced)\n",
                HEVC_COLMV_POOL_SIZE,
            );
            return Err(ENOMEM);
        };
        let slot = &self.colmv[i];
        if slot.dma.load(Ordering::Acquire) == 0 {
            // `aux_q_alloc` (hevc_d_h265.c:345-347): colmv stride from
            // the CAPTURE width, set before the buffer is allocated. The
            // picsize half lives in the C pool (`colmv_size`, from the same
            // dst_fmt at STREAMON).
            self.colmv_stride.store(
                crate::mirror::pools::colmv_stride(self.width),
                Ordering::Release,
            );
            let mut new_dma: u64 = 0;
            // SAFETY: `bufs` is the live C pool set of this stream (owned
            // until `pigra_hevc_rs_h265_stop` frees or leaks it, after this
            // ctx's last job); `i < HEVC_COLMV_POOL_SIZE ==
            // PIGRA_HEVC_COLMV_POOL_SLOTS`; `new_dma` is a live stack slot.
            // Sleeps: no lock is held here (m2m worker, before the in-flight
            // queue is touched).
            let rc = unsafe {
                crate::v4l2::pigra_hevc_c_colmv_alloc(
                    self.bufs,
                    i as core::ffi::c_uint,
                    &mut new_dma,
                )
            };
            if rc != 0 || new_dma == 0 {
                // Upstream text, hevc_d_h265.c:1948-1949.
                reject_warn!(
                    "pigra_hevc: Failed to obtain aux storage for frame (slot {} rc {})\n",
                    i,
                    rc,
                );
                return Err(ENOMEM);
            }
            slot.dma.store(new_dma, Ordering::Release);
        }
        // Bind before publishing the reference (:372-375 / :344-346).
        slot.bound_to_index.store(target, Ordering::Release);
        slot.refcount.store(1, Ordering::Release);
        Ok(i as i32)
    }

    /// Number of colmv slots that hold a buffer, reported at STREAMOFF.
    fn colmv_allocated(&self) -> usize {
        self.colmv
            .iter()
            .filter(|slot| slot.dma.load(Ordering::Acquire) != 0)
            .count()
    }

    /// Colmv slots holding at least one reference, printed next to
    /// `colmv_allocated` at STREAMOFF. The stream state still holds its own
    /// references then.
    fn colmv_referenced(&self) -> usize {
        self.colmv
            .iter()
            .filter(|slot| slot.refcount.load(Ordering::Acquire) != 0)
            .count()
    }
}

/// `dec_env_delete`'s `aux_q_release(ctx, &de->frame_aux)` /
/// `aux_q_release(ctx, &de->col_aux)` (hevc_d_h265.c:1441-1456). A job is
/// upstream's `dec_env`, and it gives its colmv references back however it
/// ends: completed, errored, taken by the watchdog, unwound, or dropped by
/// `arm_async_inner` before it was ever queued. The body never sleeps.
impl Drop for crate::job::PigraHevcJob {
    fn drop(&mut self) {
        // SAFETY: `stream` was set by `prepare_job` from a live
        // `StreamPools` whose `jobs` count this job raised; the stream is
        // freed only once that count is back to 0 (`pigra_hevc_rs_h265_stop`)
        // and the decrement below is this job's last access to it.
        let Some(pools) = (unsafe { self.stream.as_ref() }) else {
            return;
        };
        pools.aux_q_release(self.frame_aux);
        pools.aux_q_release(self.col_aux);
        pools.jobs.fetch_sub(1, Ordering::Release);
    }
}

/// The bind's clock, for `power.rs`: probe powers on with it, then publishes
/// it here for the runtime PM callbacks and the unbind. One handle for all of
/// them, because a minimum rate belongs to the handle that set it. The clock is
/// `<&firmware_clocks 11>` (bcm2712-ds.dtsi:373), registered
/// `CLK_IS_CRITICAL` (clk-raspberrypi.c:146-150), so the clock core enabled it
/// at registration and never lets a consumer take it to 0 (clk.c:1051-1053,
/// :1191-1193): powering off lowers its rate, it never gates it.
///
/// `release_statics` clears it after [`crate::power::stop`], from which on no
/// callback runs.
pub(crate) static HEVC_CLK: AtomicPtr<HevcClk> = AtomicPtr::new(core::ptr::null_mut());

/// What [`HEVC_CLK`] holds: upstream's `dev->clock` and
/// `dev->max_clock_rate` (hevc_d.h:185), both per bind. The rate is looked up
/// once, by probe (`get_max_clock_rate`, hevc_d_hw.c:377-396), and applied at
/// every power-on (`hevc_d_hw_power_on`, hevc_d_hw.c:330).
pub(crate) struct HevcClk {
    pub(crate) clk: kernel::clk::Clk,
    /// `rpi_firmware_clk_get_max_rate(…, RPI_FIRMWARE_HEVC_CLK_ID)` in Hz.
    pub(crate) max_clock_rate: core::ffi::c_ulong,
}

/// One slice's `DecState`: the mirror's `phase1::build_dec_state` (the
/// derivations of upstream's slice loop, hevc_d_h265.c:1785-1869), with each
/// refusal logged in upstream's shape. Every refusal abandons the frame
/// (`EINVAL`), as upstream's `goto fail`.
fn try_build_dec_state<'a>(
    frame: &crate::mirror::phase1::SliceFrame<'a>,
    sh: &'a SliceParams,
    slice_idx: u32,
    // Frame-scoped `hevc_d_dec_env::reg_slicestart` (hevc_d_h265.c:170): 0 for the
    // first slice, else what the previous slice's `new_slice_segment` left.
    prev_reg_slicestart: u32,
) -> Result<crate::mirror::phase1::DecState<'a>> {
    use crate::mirror::phase1::{DecStateError, SliceAddrError, SliceDataError};
    crate::mirror::phase1::build_dec_state(frame, sh, slice_idx, prev_reg_slicestart).map_err(
        |e| {
            match e {
                DecStateError::Log2CtbOverflow {
                    log2_min_cb_minus3,
                    log2_diff_max_min,
                } => reject_warn!(
                    "pigra_hevc: log2 min cb {} + {} + diff {} overflows u8\n",
                    log2_min_cb_minus3,
                    LOG2_MIN_CB_SIZE_BIAS,
                    log2_diff_max_min,
                ),
                // Upstream's `write_prob` would index `prob_init[init_type]`
                // out of bounds (hevc_d_h265.c:529-536); refused before any
                // command-list entry.
                DecStateError::SliceTypeOutOfRange { slice_type } => reject_warn!(
                    "pigra_hevc: slice {} slice_type={} > {} (B/P/I only)\n",
                    slice_idx,
                    slice_type,
                    crate::mirror::v4l2_hevc::HEVC_SLICE_TYPE_I,
                ),
                DecStateError::MergeCandUnderflow {
                    five_minus_max_num_merge_cand,
                } => reject_warn!(
                    "pigra_hevc: five_minus_max_num_merge_cand {} > {}\n",
                    five_minus_max_num_merge_cand,
                    crate::mirror::phase1::MAX_NUM_MERGE_CAND_BASE,
                ),
                // Upstream's texts (hevc_d_h265.c:1801-1806; the slice-0 test
                // is try_ctrl's, :2542-2546).
                DecStateError::SliceAddr(SliceAddrError::NewFrameMidPicture {
                    slice_segment_addr,
                }) => reject_warn!(
                    "pigra_hevc: New frame but segment_addr={}\n",
                    slice_segment_addr
                ),
                DecStateError::SliceAddr(SliceAddrError::PastPicture {
                    slice_segment_addr,
                    ctb_count,
                }) => reject_warn!(
                    "pigra_hevc: Slice {}: segment addr {} >= pic size in CTBs {}\n",
                    slice_idx,
                    slice_segment_addr,
                    ctb_count,
                ),
                // Upstream's text (hevc_d_h265.c:1808-1813), the single-plane
                // `old_bits` refusal.
                DecStateError::SliceData(SliceDataError::BitSizeNotPastOffset {
                    data_byte_offset,
                    bit_size,
                }) => reject_warn!(
                    "pigra_hevc: data_byte_offset {} * 8 >= bits {}\n",
                    data_byte_offset,
                    bit_size,
                ),
                // Upstream's text (hevc_d_h265.c:1815-1821), with the slice
                // number; `bytesused` is `run->src->planes[0].bytesused`,
                // `bit_size` upstream's local (rebased under old_bits,
                // :1790-1791).
                DecStateError::SliceData(SliceDataError::SliceOverrunsBuffer {
                    data_byte_offset,
                    bit_size,
                    byte_size,
                    bytesused,
                }) => reject_warn!(
                    "pigra_hevc: slice {} data_byte_offset {} + bits {} (= {} bytes) > bytesused {}\n",
                    slice_idx,
                    data_byte_offset,
                    bit_size,
                    byte_size,
                    bytesused,
                ),
            }
            EINVAL
        },
    )
}

/// Assemble a `PigraHevcJob` from the raw control payloads and the frame's DMA
/// addresses: argument checks, CTB geometry, the whole Phase 1 command list
/// (`decode_slice`) and the Phase 2 register frame. Touches no hardware.
///
/// `pools` is the calling ctx's stream; `dst` the live `ctx->dst_fmt` and this
/// frame's CAPTURE buffer, for the pixelformat, capture-size and plane-length
/// gates and for the strides.
///
/// # Safety
///
/// All `*const` payloads must point at live `#[repr(C)]` mirror-uAPI structs
/// for the duration of the call (`device_run` holds the request-setup bracket
/// open).
unsafe fn prepare_job(
    pools: &StreamPools,
    sps_ptr: *const Sps,
    pps_ptr: *const Pps,
    dec_ptr: *const DecodeParams,
    scaling_ptr: *const ScalingMatrix,
    slices_ptr: *const SliceParams,
    slice_elems: u32,
    src_dma: u64,
    dst_dma_y: u64,
    dst_dma_uv: u64,
    src_size: u32,
    dst: &DstDesc,
    devres: &Arc<HevcDevres>,
) -> Result<KBox<crate::job::PigraHevcJob>> {
    // ── argument validation ─────────────────────────────────────────────
    // Upstream's equivalents: "SPS never set" (hevc_d_h265.c:1618-1621),
    // "Failed to map src buffer" (:1778-1782, below).
    if sps_ptr.is_null() || pps_ptr.is_null() || slices_ptr.is_null() || dec_ptr.is_null() {
        reject_warn!(
            "pigra_hevc: missing control payload (sps={} pps={} dec={} slices={})\n",
            !sps_ptr.is_null() as u32,
            !pps_ptr.is_null() as u32,
            !dec_ptr.is_null() as u32,
            !slices_ptr.is_null() as u32,
        );
        return Err(EINVAL);
    }
    if slice_elems == 0 {
        reject_warn!("pigra_hevc: missing slice params (slice_elems=0)\n");
        return Err(EINVAL);
    }
    if src_size == 0 {
        reject_warn!("pigra_hevc: OUTPUT buffer bytesused=0\n");
        return Err(EINVAL);
    }
    // An OUTPUT buffer without a DMA address (hevc_d_h265.c:1778-1782):
    // BFBASE must not point at 0.
    if src_dma == 0 {
        reject_warn!("pigra_hevc: Failed to map src buffer\n");
        return Err(EINVAL);
    }
    // A single-plane CAPTURE frame has no plane 1: device_run passes 0 and
    // its chroma is luma + height * 128 (hevc_d_h265.c:1669-1670); every
    // other format needs plane 1 (:1660-1661). `cap_fmt` is the one derivation of the CAPTURE format
    // for this frame (the depth gate below takes it too).
    let cap_fmt = crate::mirror::capture::capture_format(dst.pixelformat);
    let one_plane = matches!(
        cap_fmt,
        Some(crate::mirror::capture::CaptureFormat {
            family: crate::mirror::capture::CaptureFamily::OnePlane,
            ..
        })
    );
    if dst_dma_y == 0 || (dst_dma_uv == 0 && !one_plane) {
        reject_warn!(
            "pigra_hevc: failed to map dst buffer (y={:#x} uv={:#x})\n",
            dst_dma_y,
            dst_dma_uv,
        );
        return Err(EINVAL);
    }

    // SAFETY (cast soundness): the C shim resolves these pointers from
    // V4L2 control payloads whose buffers are exactly the matching uAPI
    // structs. The mirror's types are `#[repr(C)]` copies of them, with
    // size assertions in v4l2_hevc.rs. `slices_ptr` is a contiguous
    // dynamic array of `slice_elems` SliceParams entries (V4L2
    // dynamic-array control semantics, hevc_d_h265.c:1788 `sh0 + i`).
    let sps: &Sps = unsafe { &*sps_ptr };
    let pps: &Pps = unsafe { &*pps_ptr };
    let sh_0: &SliceParams = unsafe { &*slices_ptr };

    let dec: &DecodeParams = unsafe { &*dec_ptr };

    // Scaling lists. Upstream expands the
    // V4L2_CID_STATELESS_HEVC_SCALING_MATRIX payload into a flat
    // NUM_SCALING_FACTORS-byte buffer whenever the SPS carries
    // SCALING_LIST_ENABLED (`populate_scaling_factors`,
    // hevc_d_h265.c:1859-1860) and `new_slice_segment` uploads it on the
    // first slice of the frame (:685-687).
    //
    // Heap, not stack: 4064 bytes are a quarter of the 16 KiB arm64 kernel
    // stack, and upstream keeps it in the heap-allocated `hevc_d_dec_env`
    // (hevc_d_h265.c:205). `KVec::from_elem` fills in place. GFP_KERNEL:
    // device_run may sleep.
    use crate::mirror::v4l2_hevc::sps_flags;
    let scaling_buf: Option<KVec<u8>> =
        if sps.flags & sps_flags::FLAG_SCALING_LIST_ENABLED != 0 {
            if scaling_ptr.is_null() {
                reject_warn!(
                    "pigra_hevc: SPS scaling_list_enabled but SCALING_MATRIX control is unset\n"
                );
                return Err(EINVAL);
            }
            // SAFETY: same caller contract as the other control payloads
            // above: `device_run` holds the request-setup bracket open for
            // the duration of this call.
            let sl: &ScalingMatrix = unsafe { &*scaling_ptr };
            let mut buf = KVec::from_elem(0u8, NUM_SCALING_FACTORS, GFP_KERNEL)?;
            crate::mirror::phase1_writers::populate_scaling_factors(sl, &mut buf).map_err(
                |e| {
                    reject_warn!("pigra_hevc: populate_scaling_factors failed: {:?}\n", e);
                    EINVAL
                },
            )?;
            Some(buf)
        } else {
            None
        };
    // Borrowed once; every `decode_slice` / `wpp_decode_slice` call below
    // takes the same `Option<&[u8]>` (upstream's `de->scaling_factors` is
    // frame-scoped in exactly the same way).
    let scaling_factors: Option<&[u8]> = scaling_buf.as_deref();

    // ── recover PU / Coeff buffer pointers ──────────────────────────────
    // The pools and the command buffers are this stream's (`pools`), built
    // whole by `pigra_hevc_rs_h265_start` before C sees the handle and freed
    // only after this ctx's jobs are gone.

    // `phase1_claimed`'s `if (ctx->fatal_err) goto fail`
    // (hevc_d_h265.c:2205-2206). Set only when a pool realloc freed a slot's
    // buffer and could not get any memory back; arming Phase 1 would then
    // write into freed pages.
    if pools.fatal.load(Ordering::Acquire) {
        reject_warn!("pigra_hevc: decode pools in fatal state - STREAMOFF/STREAMON required\n");
        return Err(EIO);
    }
    // This frame's command buffer and its PU/Coeff slot, both chosen as "not
    // held by a queued job of this stream", in one scan under the queue lock.
    // The m2m core serialises `prepare_job` device-wide, so nothing can claim
    // either between this scan and the push. A job holds both until it leaves
    // the queue (Phase 2 done, error, watchdog), the only span in which the
    // Argon uses them; leaving the queue is the release.
    //
    // Command buffer: upstream's `dec_env_new` pops the ctx's free list
    // (hevc_d_h265.c:1422-1438) and fails the frame with "Failed to find
    // free decode env" when it is empty (:1604-1608); a `dec_env` is busy
    // until `dec_env_delete` (:1441-1456, job end).
    //
    // PU/Coeff: upstream reads `ctx->p2idx` only when Phase 1 is armed
    // (`phase1_claimed`, :2201-2203) and advances it only in `phase1_done`
    // (:2114-2115); the `ic_active1` claim count (`HEVC_D_P2BUF_COUNT`,
    // hevc_d_hw.c:416, returned in `phase2_done`) keeps at most that many slot
    // holders alive. A frame rejected during setup consumes no slot, here
    // neither: a cursor advanced before the rejects could put the next frame
    // on the slot of a job still in Phase 2.
    //
    // The queue may already hold `MAX_DEPTH` jobs. A deferred finish is also
    // issued when the tail completes Phase 1 (`pipeline::on_p1_ok`,
    // `IssueDeferredFinish`), while the head may still be in Phase 2, so this
    // job can be pushed as the 4th entry. The pipeline state machine does not
    // see it yet: every snapshot takes only the first `MAX_DEPTH` entries
    // (irq.rs `snapshot_phases`, `arm_async_inner`). It cannot arm Phase 1,
    // the first use of its PU/Coeff slot, before enough jobs ahead of it have
    // left to bring it to index `MAX_DEPTH - 1`. The first
    // `len - (MAX_DEPTH - 1)` queued jobs are gone by then and their slots are
    // free for this one. Upstream's 4th setup waits in the same way for the
    // `ic_active1` claim of the oldest job. The head cannot still be in Phase 1
    // here (only the tail's Phase-1 completion or a pop issues the finish that
    // led to this `device_run`), so no pool realloc can move that slot after
    // this job has read its address. At most `MAX_DEPTH - 1` = 2 other queued
    // jobs hold a slot, so one of the 3 is always free.
    let queue_raw = IN_FLIGHT_QUEUE.load(Ordering::Acquire);
    if queue_raw.is_null() {
        reject_warn!("pigra_hevc: in-flight queue gone, cannot dispatch\n");
        return Err(ENODEV);
    }
    let (cmd_free, k_free) = {
        // SAFETY: the lifetime rules on `HEVC_DEVRES`: reached from
        // `device_run` inside the live gate, which teardown kills before it
        // withdraws the statics.
        let queue: &InFlightQueue = unsafe { &*queue_raw };
        let guard = queue.lock();
        // Bound to locals so the iterators borrowing `guard` end before
        // `guard` does (tail-expression temporaries outlive block locals).
        let cmd_free = (0..HEVC_DEC_ENV_COUNT).find(|&i| {
            !guard
                .iter()
                .any(|j| core::ptr::eq(j.stream, pools) && j.cmd_idx as usize == i)
        });
        let gone_before_arm = guard
            .len()
            .saturating_sub(crate::mirror::pipeline::MAX_DEPTH - 1);
        let k_free = (0..HEVC_P2BUF_COUNT).find(|&i| {
            !guard
                .iter()
                .skip(gone_before_arm)
                .any(|j| core::ptr::eq(j.stream, pools) && j.p2buf_idx as usize == i)
        });
        (cmd_free, k_free)
    };
    let cmd_i = cmd_free.ok_or_else(|| {
        reject_warn!("pigra_hevc: Failed to find free decode env\n");
        ENOMEM
    })?;
    let k = k_free.ok_or_else(|| {
        reject_warn!("pigra_hevc: no free PU/Coeff slot ({} held)\n", HEVC_P2BUF_COUNT);
        EBUSY
    })?;
    let pu_dma = pools.pu_dma[k].load(Ordering::Acquire);
    let coeff_dma = pools.coeff_dma[k].load(Ordering::Acquire);
    if pu_dma == 0 || coeff_dma == 0 {
        reject_warn!(
            "pigra_hevc: slot {} pools unpublished (pu={:#x} coeff={:#x})\n",
            k,
            pu_dma,
            coeff_dma,
        );
        return Err(ENODEV);
    }
    let cmd_slot = &pools.cmd[cmd_i];

    // ── derive frame CTB dimensions ─────────────────────────────────────
    let log2_ctb_size_pre = sps
        .log2_min_luma_coding_block_size_minus3
        .checked_add(LOG2_MIN_CB_SIZE_BIAS)
        .and_then(|v| v.checked_add(sps.log2_diff_max_min_luma_coding_block_size))
        .filter(|&v| v < LOG2_CTB_SIZE_LIMIT)
        .ok_or_else(|| {
            reject_warn!(
                "pigra_hevc: bad CTB size: log2_min_cb_minus3={} log2_diff_max_min={}\n",
                sps.log2_min_luma_coding_block_size_minus3,
                sps.log2_diff_max_min_luma_coding_block_size,
            );
            EINVAL
        })?;
    let ctb_size_px = 1u32 << (log2_ctb_size_pre as u32);
    let pic_w = sps.pic_width_in_luma_samples as u32;
    let pic_h = sps.pic_height_in_luma_samples as u32;
    if pic_w == 0 || pic_h == 0 {
        // Upstream's "Bad sps width (%u) x height (%u)"
        // (hevc_d_h265.c:2451-2454, try_ctrl_sps).
        reject_warn!("pigra_hevc: bad sps width ({}) x height ({})\n", pic_w, pic_h);
        return Err(EINVAL);
    }

    // ── SPS bit depth against the negotiated CAPTURE format ─────────────
    // hevc_d_h265.c:1677-1693, with upstream's texts: 8 bits need
    // NV12MT_COL128 or NV12_COL128, any other depth NV12MT_10_COL128 or
    // NV12_10_COL128. A pixelformat outside the four (`capture_format` None)
    // fails too. Without this gate a 10-bit stream decoded into 8-bit-sized
    // planes would overflow the CAPTURE buffer by a third: the Argon writes
    // ceil(w/96) columns of 128 bytes whatever the buffer's geometry.
    // try_ctrl_sps has already restricted the depth to 8 or 10 with luma ==
    // chroma (hevc_d_h265.c:2438-2452).
    //
    // The depth changes nothing else in this function: the strides depend on
    // the format family only (:1653-1673), FRAMESIZE stays in luma samples and
    // the Argon derives the column count from it and the bit depths in CONFIG2,
    // and the PU, Coeff and colmv sizes have no depth term.
    let sps_is_10bit = sps.bit_depth_luma_minus8 != 0;
    let Some(fmt) = cap_fmt.filter(|f| f.ten_bit == sps_is_10bit) else {
        if sps_is_10bit {
            dev_err!(
                devres.device(),
                "pigra_hevc: Pixel format {:#x} != NV12MT_10_COL128 for 10-bit output\n",
                dst.pixelformat,
            );
        } else {
            dev_err!(
                devres.device(),
                "pigra_hevc: Pixel format {:#x} != NV12MT_COL128 for 8-bit output\n",
                dst.pixelformat,
            );
        }
        return Err(EINVAL);
    };
    // The frame's output layout (hevc_d_h265.c:1653-1673): strides, chroma
    // address, plane count and old_bits, from the family, `dst_fmt.height`
    // and the plane-0 bytesperline. Upstream computes it before the depth
    // gate; nothing reads it in between. `Err` is unreachable from a format
    // prepare_dst_format built (`capture::CaptureError`), refused all the same.
    let layout = crate::mirror::capture::out_layout(fmt.family, dst.height, dst.bytesperline0)
        .map_err(|_| {
            reject_warn!(
                "pigra_hevc: CAPTURE stride overflows u32 (height {} bytesperline {})\n",
                dst.height,
                dst.bytesperline0,
            );
            EINVAL
        })?;

    // Upstream's two CAPTURE-size gates, in its order and with its text,
    // against the live `ctx->dst_fmt` and this frame's buffer (`dst`), not the
    // STREAMON snapshot below. A client may S_FMT(CAPTURE) smaller after
    // STREAMON(OUTPUT) (legal until CAPTURE buffers exist,
    // hevc_d_video.c:408-410), and get_dst_fmt re-derives an unset format
    // whenever the bound SPS changes (hevc_d_video.c:335-348), so buffers allocated
    // earlier can be smaller than the frame. Both refuse before anything is
    // armed (upstream's `goto fail`, hevc_d_h265.c:1987-1990: src and dst
    // complete with ERROR and Phase 1 never starts).
    //
    // hevc_d_h265.c:1695-1704: SPS dimensions vs the capture format.
    if pic_w > dst.width || pic_h > dst.height {
        reject_warn!(
            "pigra_hevc: SPS size ({}x{}) > capture size ({},{})\n",
            pic_w,
            pic_h,
            dst.width,
            dst.height,
        );
        return Err(EINVAL);
    }
    // hevc_d_h265.c:1706-1738: the buffer's planes vs the format's plane
    // sizes, which is what Phase 2 writes through the strides of `layout`. NV12MT_{,10_}COL128 need 2 planes, each >= its sizeimage
    // (:1707-1724); NV12_{,10_}COL128 need 1, plane 0 >= sizeimage (:1725-1738).
    if dst.num_planes != layout.planes {
        reject_warn!(
            "pigra_hevc: Capture planes ({}) != {}\n",
            dst.num_planes,
            layout.planes,
        );
        return Err(EINVAL);
    }
    match fmt.family {
        crate::mirror::capture::CaptureFamily::TwoPlane => {
            if dst.length[0] < dst.sizeimage[0] || dst.length[1] < dst.sizeimage[1] {
                reject_warn!(
                    "pigra_hevc: Capture planes length ({}/{}) < sizeimage ({}/{})\n",
                    dst.length[0],
                    dst.length[1],
                    dst.sizeimage[0],
                    dst.sizeimage[1],
                );
                return Err(EINVAL);
            }
        }
        crate::mirror::capture::CaptureFamily::OnePlane => {
            if dst.length[0] < dst.sizeimage[0] {
                reject_warn!(
                    "pigra_hevc: Capture planes length ({}) < sizeimage ({})\n",
                    dst.length[0],
                    dst.sizeimage[0],
                );
                return Err(EINVAL);
            }
        }
    }

    // Upstream has no such gate: the colmv slots and the PU/Coeff pools were
    // sized at STREAMON for (stream_w, stream_h)
    // (`pigra_hevc_stream_bufs_alloc`), and the colmv size is not recomputed
    // later, where upstream re-derives `colmv_picsize` from the live `dst_fmt`
    // at each `aux_q_alloc` (hevc_d_h265.c:345-347). Behind the two gates
    // above it fires only when the CAPTURE format grew after
    // STREAMON(OUTPUT). A PU/Coeff pool that turns out too small for a frame
    // is another condition: it shows up as STATUS_{PU,COEFF}_EXHAUSTED, and
    // `pool_realloc_exhausted` handles it. Deviation DEV-149.
    let stream_w = pools.width;
    let stream_h = pools.height;
    if pic_w > stream_w || pic_h > stream_h {
        reject_warn!(
            "pigra_hevc: SPS {}x{} exceeds negotiated stream {}x{} (pools undersized)\n",
            pic_w,
            pic_h,
            stream_w,
            stream_h,
        );
        return Err(EINVAL);
    }
    let ctb_width = pic_w.div_ceil(ctb_size_px);
    let ctb_height = pic_h.div_ceil(ctb_size_px);

    // `updated_ps` (hevc_d_h265.c:1358-1359): refused at frame start, before
    // anything is emitted (upstream's `goto fail_inval` is silent).
    if log2_ctb_size_pre < pps.diff_cu_qp_delta_depth {
        reject_warn!(
            "pigra_hevc: log2_ctb_size {} < diff_cu_qp_delta_depth {}\n",
            log2_ctb_size_pre,
            pps.diff_cu_qp_delta_depth,
        );
        return Err(EINVAL);
    }

    // Tile boundaries from the PPS: `updated_ps` (hevc_d_h265.c:1380-1414).
    // The arrays are sized by the uAPI maxima (column_width_minus1[20] /
    // row_height_minus1[22], v4l2-controls.h:2315-2316), 176 bytes of stack.
    // A malformed grid (count past the uAPI bound or boundaries past the
    // frame edge) is EINVAL here; the shim's try_ctrl_pps has checked the
    // counts before.
    let mut col_bd_arr = [0u32; crate::mirror::decode_slice::COL_BD_LEN];
    let mut row_bd_arr = [0u32; crate::mirror::decode_slice::ROW_BD_LEN];
    let (tile_width, tile_height) = crate::mirror::decode_slice::tile_bounds(
        pps,
        ctb_width,
        ctb_height,
        &mut col_bd_arr,
        &mut row_bd_arr,
    )
    .map_err(|e| {
        reject_warn!(
            "pigra_hevc: tile grid {}x{} invalid for {}x{} ctbs: {:?}\n",
            pps.num_tile_columns_minus1 as u32 + 1,
            pps.num_tile_rows_minus1 as u32 + 1,
            ctb_width,
            ctb_height,
            e,
        );
        EINVAL
    })?;
    // Expose only the live prefix (`bd` has num+1 meaningful entries,
    // hevc_d_h265.c:305) so `ctb_to_tile_inner`'s saturation invariant holds.
    let col_bd: &[u32] = &col_bd_arr[..=tile_width as usize];
    let row_bd: &[u32] = &row_bd_arr[..=tile_height as usize];

    // WPP and tiles/plain streams have different entry points
    // (hevc_d_h265.c:1871-1874), and the wrong one builds a malformed Phase 1
    // program: Phase 2 then aborts on the AXI bus.
    let use_wpp = pps.flags & crate::mirror::v4l2_hevc::pps_flags::FLAG_ENTROPY_CODING_SYNC_ENABLED != 0;

    // ── the command buffer grows per emission group ─────────────────────
    // Upstream checks space before every emission group and, when short,
    // reallocates to `roundup_pow_of_two(cmd_len + n)` with a copy
    // (`cmds_check_space`, hevc_d_h265.c:266-291; call sites :975, :1009,
    // :1044, :1073, :1105, :1158). The mirror makes the same calls through
    // `CmdFifo::check_space`, and this bank runs the realloc below at those
    // points: same growth rule, same `CMD_BUFFER_SIZE_MAX` refusal, and the
    // buffer never shrinks.
    let cmd_cpu = cmd_slot.cpu.load(Ordering::Acquire);
    let cmd_entries = cmd_slot.max.load(Ordering::Acquire);
    if cmd_cpu.is_null() || cmd_slot.dma.load(Ordering::Acquire) == 0 {
        reject_warn!("pigra_hevc: cmd buffer {} unallocated\n", cmd_i);
        return Err(ENODEV);
    }
    // Upstream `hwbuf_realloc_copy` (:105-120) for this `dec_env`: new
    // buffer, copy, free the old one. Runs in the m2m worker with no lock and
    // no devres guard (an RCU read-side section) held: `dma_alloc_attrs`
    // sleeps.
    let grow: &crate::mirror::cmd_buf::CmdGrow<'_> = &|new_max: u32| {
        let old_max = cmd_slot.max.load(Ordering::Acquire);
        let mut new_cpu: *mut core::ffi::c_void = core::ptr::null_mut();
        let mut new_dma: u64 = 0;
        // SAFETY: `bufs` is this stream's live C pool set; `cmd_i <
        // HEVC_DEC_ENV_COUNT == PIGRA_HEVC_DEC_ENV_COUNT`;
        // no queued job holds buffer `cmd_i` (claimed above), so freeing
        // its old allocation cannot pull memory from under the Argon. Out
        // pointers are live stack slots. C signature: v4l2_shim.h
        // `int pigra_hevc_c_cmd_realloc(void *, unsigned int, u64, void **,
        // u64 *)`.
        let rc = unsafe {
            crate::v4l2::pigra_hevc_c_cmd_realloc(
                pools.bufs,
                cmd_i as core::ffi::c_uint,
                (new_max as usize * core::mem::size_of::<u64>()) as u64,
                &mut new_cpu,
                &mut new_dma,
            )
        };
        if rc != 0 || new_cpu.is_null() || new_dma == 0 {
            // Upstream text, hevc_d_h265.c:281-283; the old buffer is kept.
            reject_warn!(
                "pigra_hevc: Failed cmd buffer realloc from {} to {}\n",
                old_max,
                new_max,
            );
            return Err(crate::mirror::cmd_buf::CmdBufError::NoMemory);
        }
        cmd_slot.cpu.store(new_cpu.cast::<u8>(), Ordering::Release);
        cmd_slot.dma.store(new_dma, Ordering::Release);
        cmd_slot.max.store(new_max as usize, Ordering::Release);
        // Upstream's hevc_d_dbg(1, "cmd buffer realloc from %u to %u")
        // (:286-287): a handful per stream (power-of-two steps x
        // HEVC_DEC_ENV_COUNT buffers).
        if dbg_enabled(HEVC_DBG_LEVEL_REALLOC) {
            pr_info!(
                "pigra-hevc: cmd buffer {} realloc from {} to {}\n",
                cmd_i,
                old_max,
                new_max,
            );
        }
        // SAFETY: `new_cpu` is the kernel-mapped (attrs 0), page-aligned (so
        // u64-aligned) buffer of `new_max` u64 entries the C side just
        // allocated and filled with the old list; this `dec_env` is ours
        // alone (see above) until the job's RPI_CFBASE write.
        Ok(unsafe { core::slice::from_raw_parts(new_cpu.cast::<Cell<u64>>(), new_max as usize) })
    };
    // SAFETY: cmd_cpu points to a kernel-mapped (attrs 0), page-aligned (so
    // u64-aligned) `dma_alloc_attrs` buffer of `cmd_entries` u64 entries
    // (`pigra_hevc_c_cmd_realloc` keeps size and `max` in step). Exclusive
    // write access for this call: `prepare_job` is m2m-serialised and no
    // queued job holds this `dec_env` (see `cmd_i`); HW reads it only after
    // the job's RPI_CFBASE write. Not named: a grow frees it, so the list is
    // read back only through `cmd_bank.entries()`.
    let cmd_bank = crate::mirror::cmd_buf::CmdBufBank::with_grow(
        unsafe { core::slice::from_raw_parts(cmd_cpu.cast::<Cell<u64>>(), cmd_entries) },
        grow,
    );
    cmd_bank.reset();

    // `slice_temporal_mvp` is a frame property: upstream reads it from slice
    // 0 only (hevc_d_h265.c:1613-1614) and keeps it for every slice ("This
    // must be the same for all pic slices (7.4.7.1)", :1751-1755).
    use crate::mirror::v4l2_hevc::slice_flags::FLAG_SLICE_TEMPORAL_MVP_ENABLED;
    let slice_temporal_mvp = (sh_0.flags & FLAG_SLICE_TEMPORAL_MVP_ENABLED) != 0;

    // ── Phase 1 commands of every slice ─────────────────────────────────
    // One CmdBufBank, one msgs scratchpad and one DecEnv for all slices, as
    // upstream's loop (hevc_d_h265.c:1787-1879) changes the same `s` / `de`
    // from slice to slice. Slice 0's DecState also gives the slice-invariant
    // values of Phase 2 (CONFIG2, mk_aux), which runs once per frame.
    let mut msgs = SliceMsgs::new();
    let mut env = crate::mirror::decode_slice::DecEnv {
        pic_height_in_ctbs_y: ctb_height,
        ..Default::default()
    };

    // Slice 0 comes first and its state is kept for Phase 2. It has no
    // previous slice, so its `prev_reg_slicestart` is 0.
    let frame = crate::mirror::phase1::SliceFrame {
        sps,
        pps,
        col_bd,
        row_bd,
        tile_width,
        tile_height,
        ctb_width,
        ctb_height,
        src_addr: src_dma,
        src_size,
        slice_temporal_mvp,
        // hevc_d_h265.c:1602, :1671.
        old_bits: layout.old_bits,
    };
    let state_0 = try_build_dec_state(&frame, sh_0, 0, env.reg_slicestart)?;
    let last_0 = slice_elems == 1;
    if use_wpp {
        crate::mirror::decode_slice::wpp_decode_slice(
            &cmd_bank,
            &mut env,
            &state_0,
            dec,
            &mut msgs,
            scaling_factors,
            last_0,
        )
        .map_err(|e| {
            reject_warn!("pigra_hevc: wpp_decode_slice(slice 0) failed: {:?}\n", e);
            EIO
        })?;
    } else {
        crate::mirror::decode_slice::decode_slice(
            &cmd_bank,
            &mut env,
            &state_0,
            dec,
            &mut msgs,
            scaling_factors,
            last_0,
        )
        .map_err(|e| {
            reject_warn!("pigra_hevc: decode_slice(slice 0) failed: {:?}\n", e);
            EIO
        })?;
    }

    for i in 1..slice_elems {
        // SAFETY: V4L2 dynamic-array control validates `elems` against the
        // buffer length on S_EXT_CTRLS (kvzalloc(2 * elems * elem_size) per
        // v4l2-ctrls-core.c:2142); the C shim passes the same count through
        // to us as `slice_elems`. `slices_ptr` points at `p_cur.p` which is
        // a contiguous block of `elems` `#[repr(C)]` mirror-uAPI SliceParams
        // structs (280 B each, byte-exact-verified at compile time).
        let sh_i: &SliceParams = unsafe { &*slices_ptr.add(i as usize) };
        // `env.reg_slicestart` was set by the previous slice: a dependent
        // slice segment reuses the last independent slice's value
        // (hevc_d_h265.c:689), an independent one recomputes it.
        let state_i = try_build_dec_state(&frame, sh_i, i, env.reg_slicestart)?;
        let last = i + 1 == slice_elems;
        if use_wpp {
            crate::mirror::decode_slice::wpp_decode_slice(
                &cmd_bank, &mut env, &state_i, dec, &mut msgs, scaling_factors, last,
            )
            .map_err(|e| {
                reject_warn!("pigra_hevc: wpp_decode_slice(slice {}) failed: {:?}\n", i, e);
                EIO
            })?;
        } else {
            crate::mirror::decode_slice::decode_slice(
                &cmd_bank, &mut env, &state_i, dec, &mut msgs, scaling_factors, last,
            )
            .map_err(|e| {
                reject_warn!("pigra_hevc: decode_slice(slice {}) failed: {:?}\n", i, e);
                EIO
            })?;
        }
    }

    // `state` (slice 0) is the slice-invariant reference for Phase 2.
    let state = state_0;

    match cmd_bank.check() {
        Ok(()) => {}
        Err(crate::mirror::cmd_buf::CmdBufError::Overflow) => {
            // Every emission group reserved its room first (`CmdFifo::
            // check_space`, upstream's `cmds_check_space` points), so reaching
            // this means a reservation constant in cmd_buf.rs is short of what
            // its group emits. Upstream would write past `cmd_max` there.
            reject_warn!(
                "pigra_hevc: Phase 1 cmd list overflowed {} entries ({} slices, {}x{} ctbs, wpp={})\n",
                cmd_bank.capacity(),
                slice_elems,
                ctb_width,
                ctb_height,
                use_wpp as u32,
            );
            return Err(ENOMEM);
        }
        Err(e) => {
            // `ReadBack`: a mirror encoder read the list back and decided from
            // the 0 `CmdBufBank::read32` answers. That is a defect of the
            // mirror (`p1_apb_write`, hevc_d_h265.c:293-297, only appends).
            // The frame is refused, never armed.
            reject_warn!(
                "pigra_hevc: Phase 1 cmd list refused: {:?} after {} entries ({} slices, {}x{} ctbs, wpp={})\n",
                e,
                cmd_bank.len(),
                slice_elems,
                ctb_width,
                ctb_height,
                use_wpp as u32,
            );
            return Err(EIO);
        }
    }
    let cmd_len = cmd_bank.len();
    // The list's final home: a grow during emission moved it.
    let cmd_dma = cmd_slot.dma.load(Ordering::Acquire);
    HEVC_CMDLEN_SUM.fetch_add(cmd_len as u64, Ordering::Relaxed);
    HEVC_CMDLEN_N.fetch_add(1, Ordering::Relaxed);
    HEVC_CMDLEN_MAX.fetch_max(cmd_len as u64, Ordering::Relaxed);
    // Once per module load, under `verbose`: a histogram of the Phase 1 command
    // list by register address, to compare with upstream's CMDS_* budgets.
    if crate::verbose::enabled() && !HEVC_CMD_DUMPED.swap(true, Ordering::AcqRel) {
        let cmd_list = cmd_bank.entries();
        let mut hist: [(u16, u16); 48] = [(0u16, 0u16); 48];
        let mut distinct = 0usize;
        for i in 0..cmd_len {
            // Collapse the two bulk-upload windows so the per-row WPP loop
            // registers are visible: 0x1000+ is write_prob, 0x2000+ is
            // write_scaling_factors (hevc_d_h265.c:555, :576).
            let raw = (cmd_list[i].get() & 0xffff) as u16;
            let addr = match raw & 0xf000 {
                0x1000 => 0x1000,
                0x2000 => 0x2000,
                _ => raw,
            };
            let mut seen = false;
            for h in hist.iter_mut().take(distinct) {
                if h.0 == addr {
                    h.1 = h.1.saturating_add(1);
                    seen = true;
                    break;
                }
            }
            if !seen && distinct < hist.len() {
                hist[distinct] = (addr, 1);
                distinct += 1;
            }
        }
        pr_info!("pigra-hevc: cmd histogram, {} entries:\n", cmd_len);
        for h in hist.iter().take(distinct) {
            pr_info!("pigra-hevc:   addr=0x{:04x} count={}\n", h.0, h.1);
        }
    }
    if cmd_len == 0 {
        reject_warn!("pigra_hevc: Phase 1 produced an empty cmd list\n");
        return Err(EIO);
    }
    if cmd_len > u32::MAX as usize {
        reject_warn!("pigra_hevc: cmd_len {} exceeds RPI_CFNUM width\n", cmd_len);
        return Err(EOVERFLOW);
    }

    // ── PU/Coeff strides from this slot's allocation ────────────────────
    // Upstream `phase1_claimed` (hevc_d_h265.c:2208-2214):
    //   de->pu_stride    = ALIGN_DOWN(pu_hwbuf->size    / ctb_rows, 64);
    //   de->coeff_stride = ALIGN_DOWN(coeff_hwbuf->size / ctb_rows, 64);
    // The dividend is the current allocation of the slot, not a size computed
    // from the frame. A slot grown by `pool_realloc_exhausted` has to give its
    // larger stride to every later frame that lands on it, or that frame runs
    // out of space again and the pool keeps growing. The pools are sized per
    // stream: a pool far too large for the picture gives a stride beyond the
    // Argon's addressing range, and Phase 2 then loses the residual data.
    let pu_alloc = pools.pu_size[k].load(Ordering::Acquire) as usize;
    let coeff_alloc = pools.coeff_size[k].load(Ordering::Acquire) as usize;
    let pu_stride = crate::mirror::pools::pu_coeff_stride(pu_alloc, ctb_height);
    let coeff_stride = crate::mirror::pools::pu_coeff_stride(coeff_alloc, ctb_height);
    if pu_stride == 0 || coeff_stride == 0 {
        reject_warn!(
            "pigra_hevc: zero PU/Coeff stride (slot={} pu_alloc={} coeff_alloc={} ctb_height={})\n",
            k,
            pu_alloc,
            coeff_alloc,
            ctb_height,
        );
        return Err(EINVAL);
    }

    // Upstream `ctx->colmv_stride`, the byte stride of RPI_MVSTRIDE and
    // RPI_COLSTRIDE (hevc_d_h265.c:2081-2084; the Phase2Frame writers apply
    // `vc_len`): 0 until this stream's first colmv buffer, then
    // `ALIGN(dst_fmt.width, 64)` (:345). `aux_q_new` for this frame runs later,
    // in `arm_async_inner`, which refreshes the value for an mk_aux frame.
    let colmv_stride = pools.colmv_stride.load(Ordering::Acquire);

    // The colmv buffer this frame writes its MVs to is taken in
    // `arm_async_inner`, after the DPB references, in upstream's order
    // (hevc_d_h265.c:1899-1955).

    // ── Phase 2 register frame ──────────────────────────────────────────
    // Phase 2 reads the PU/Coeff buffers Phase 1 fills and writes the
    // reconstructed frame. The strides and the chroma address are
    // `capture::out_layout`'s (hevc_d_h265.c:1653-1673): NV12MT_* luma =
    // dst.height * 128 (:1656), chroma = luma / 2 (:1659) in plane 1
    // (:1660-1661); NV12_* luma = bytesperline * 128 (:1665), chroma stride =
    // luma stride (:1668), chroma address = luma + dst.height * 128
    // (:1669-1670; `+` on dma_addr_t, so `wrapping_add`).
    //
    // They follow the CAPTURE buffer, not the coded picture: `dst.height` is
    // the live `ctx->dst_fmt.height` that device_run read for this frame, not
    // the STREAMON(OUTPUT) snapshot, which goes stale when a client sets
    // S_FMT(CAPTURE) later. A stride larger than the buffer's makes the Argon
    // read past the mapping and abort on the AXI bus. The plane-length gate
    // above has checked that the buffer is as large as that format says.
    let luma_stride_u32 = layout.luma_stride;
    let chroma_stride_u32 = layout.chroma_stride;
    let frame_chroma_addr = match layout.chroma_off {
        Some(off) => dst_dma_y.wrapping_add(u64::from(off)),
        None => dst_dma_uv,
    };

    // Phase 2 reads PU/Coeff with the byte strides Phase 1 wrote them with.
    // `program_phase2_frame` applies `vc_len`.
    let phase2_frame = crate::mirror::phase2_frame::Phase2Frame {
        pu_base: pu_dma,
        pu_stride,
        coeff_base: coeff_dma,
        coeff_stride,
        frame_luma_addr: dst_dma_y,
        frame_chroma_addr,
        luma_stride: luma_stride_u32,
        chroma_stride: chroma_stride_u32,
        // All 16 DPB slots start with the current frame's own addresses, the
        // single-plane chroma offset included (hevc_d_h265.c:1742-1749). The
        // Argon prefetches from every slot, on I-frames too: a slot left at
        // DMA address 0 aborts on the AXI bus and ACTIVE2 never comes.
        ref_addrs: [crate::mirror::phase2_frame::RefAddrs {
            luma: dst_dma_y,
            chroma: frame_chroma_addr,
        }; crate::pigra_regs::argon::refregs::RPI_REFREGS_COUNT],
        config2: crate::mirror::phase2::mk_config2(&state),
        // hevc_d_h265.c:1769-1770, in luma samples (not CTBs).
        framesize: (pic_h << 16) | pic_w,
        currpoc: sh_0.slice_pic_order_cnt as u32,
        // Unconditional, as upstream (hevc_d_h265.c:2081-2084): COLSTRIDE is
        // the read stride of the collocated picture's MVs, needed also by a
        // frame that writes none of its own (mk_aux false: a non-reference B
        // frame). With a stride of 0 every CTB row would read row 0, and the
        // temporal merge candidates would be wrong.
        //
        // The two addresses stay None (RPI_MVBASE / RPI_COLBASE 0, upstream's
        // NULL `frame_aux` / `col_aux`) until `arm_async_inner` has the colmv
        // buffers: `frame_aux_col_addr` for the MVs this frame writes (mk_aux),
        // `col_aux_addr` for those of the collocated picture.
        colmv_stride,
        frame_aux_col_addr: None,
        col_aux_addr: None,
    };

    // Count the job against its stream before it exists: its `Drop`, which
    // also runs if `KBox::new` fails and drops the value, lowers the count.
    pools.jobs.fetch_add(1, Ordering::AcqRel);
    Ok(KBox::new(
        crate::job::PigraHevcJob {
            ctx_ptr: core::ptr::null_mut(),
            src_vb_ptr: core::ptr::null_mut(),
            dst_vb_ptr: core::ptr::null_mut(),
            src_req: core::ptr::null_mut(),
            cmd_dma,
            cmd_len: cmd_len as u32,
            pu_dma,
            pu_stride,
            coeff_dma,
            coeff_stride,
            p2buf_idx: k as u8,
            phase2_frame,
            ctb_height,
            // The DPB and colmv addresses are filled in by `arm_async_inner`.
            dpb_y_dma: [0u64; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX],
            dpb_uv_dma: [0u64; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX],
            chroma_off: layout.chroma_off,
            dpb_colmv_dma: [0u64; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX],
            frame_colmv_dma: 0,
            mk_aux: state.mk_aux,
            frame_aux: HEVC_COLMV_NO_REF,
            col_aux: HEVC_COLMV_NO_REF,
            cmd_idx: cmd_i as u8,
            stream: pools as *const StreamPools,
            // `de->dpbno_col` after the slice loop (hevc_d_h265.c:801-808,
            // reset :1651): the collocated index of the last P/B slice with
            // temporal MVP, not of slice 0, which may be an I slice.
            dpbno_col: env.dpbno_col,
            armed_at: kernel::time::Instant::<kernel::time::Monotonic>::now(),
            // PREPARED until `arm_async_inner` promotes the job to AWAITING_P1
            // under the queue lock (`pipeline::promote`, `ArmP1`).
            state: core::sync::atomic::AtomicU32::new(crate::job::JOB_STATE_PREPARED),
            // Both start clear; `arm_async_inner` decides when it pushes the
            // job which path issues the finish (`try_issue_finish`).
            finish_deferred: core::sync::atomic::AtomicBool::new(false),
            finish_issued: core::sync::atomic::AtomicBool::new(false),
            p1_us: core::sync::atomic::AtomicU32::new(0),
            p1_status: core::sync::atomic::AtomicU32::new(0),
            p1_realloc_count: core::sync::atomic::AtomicU32::new(0),
            hw_armed_ns: core::sync::atomic::AtomicU64::new(0),
        },
        GFP_KERNEL,
    )?)
}

fn arm_phase1<const SIZE: usize>(
    job: &crate::job::PigraHevcJob,
    access: &kernel::io::mem::IoMem<'_, SIZE>,
    direct_bank: &impl MmioBank,
) {
    // ── where Phase 1 writes its PU and coefficient output ──────────────
    // phase1_claimed (hevc_d_h265.c:2220-2223) writes these directly, not
    // through the command list, before it arms CFNUM/CFBASE.
    direct_bank.write32(RPI_PUWBASE, vc_addr(job.pu_dma));
    direct_bank.write32(RPI_PUWSTRIDE, vc_len(job.pu_stride));
    direct_bank.write32(RPI_COEFFWBASE, vc_addr(job.coeff_dma));
    direct_bank.write32(RPI_COEFFWSTRIDE, vc_len(job.coeff_stride));

    // ── arm Phase 1 ─────────────────────────────────────────────────────
    // RPI_CFNUM relaxed, RPI_CFBASE with the barrier: upstream's
    // `apb_write(RPI_CFNUM)` and `apb_write_vc_addr_final(RPI_CFBASE)`
    // (:2226, :2232).
    access.as_view().relaxed().write32(job.cmd_len, RPI_CFNUM);
    direct_bank.write32(RPI_CFBASE, (job.cmd_dma >> VC_ADDR_SHIFT) as u32);

    // Debug aid, off: one long printk per frame, to see whether a timing
    // problem reacts to the delay.
    const PIGRA_TRIAGE_RESTORE_PRINT: bool = false;
    if PIGRA_TRIAGE_RESTORE_PRINT {
        kernel::pr_info!(
            "pigra_hevc triage print-load: cmd_len={} cmd_dma={:#x} pu_dma={:#x} coeff_dma={:#x} pu_stride={} coeff_stride={} pad=xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\n",
            job.cmd_len,
            job.cmd_dma,
            job.pu_dma,
            job.coeff_dma,
            job.pu_stride,
            job.coeff_stride,
        );
    }
}

fn arm_phase2(
    job: &crate::job::PigraHevcJob,
    direct_bank: &impl MmioBank,
) {
    crate::mirror::phase2_frame::program_phase2_frame(direct_bank, &job.phase2_frame);

    // Writing RPI_NUMROWS = pic_height_in_ctbs_y starts Phase 2.
    crate::mirror::phase2_frame::trigger_phase2(direct_bank, job.ctb_height);
}

/// `pigra_hevc_device_run`'s entry: build a `PigraHevcJob`, push it onto
/// `IN_FLIGHT_QUEUE`, arm its Phase 1 if the Argon is free, and return. The
/// threaded IRQ handler takes the job from there.
///
/// Returns 0 when the job is queued, or a negative errno; the caller must
/// then offer the frame to [`pigra_hevc_rs_queue_refused`], and complete it
/// with ERROR itself when that does not take it.
///
/// Call only from `pigra_hevc_device_run`, in the m2m worker's process
/// context, with the OUTPUT and CAPTURE buffers already pulled off their m2m
/// queues. It sleeps (`GFP_KERNEL` allocations), so never from IRQ or atomic
/// context.
///
/// `sps`, `pps` and `dec` must be non-null and point at fully initialised
/// `v4l2_ctrl_hevc_{sps,pps,decode_params}` payloads. `slices` may be null
/// (the frame is then rejected), and so may `scaling` when the SPS enables no
/// scaling lists; when non-null `slices` must address at least `slice_elems`
/// consecutive `v4l2_ctrl_hevc_slice_params`. All five are read during this
/// call only (`prepare_job` copies what it keeps) but must stay valid for all
/// of it: no second `device_run` may start on this ctx before `job_finish`.
///
/// # Safety
///
/// `ctx_ptr`, `src_vb_ptr`, `dst_vb_ptr` and `src_req` outlive the call:
/// they are stored in the queued `PigraHevcJob` and later handed to
/// `vb2_buffer_done` / `v4l2_m2m_job_finish` /
/// `media_request_manual_complete` from the threaded IRQ or the watchdog,
/// so the caller must not free, re-queue or complete any of them until that
/// completion has run. `src_req` may be null (request-less run) and
/// `cap_vq` may be null (every DPB lookup then misses); neither is
/// retained past the call in that case. On a non-zero return nothing is
/// queued and no handle is retained: the caller owns the error-path
/// completion. The three DMA addresses must stay mapped for the device until
/// the job's completion: the Argon reads and writes them after this function
/// has returned. `dst` points at a `struct pigra_hevc_dst_desc` that is read
/// during this call only.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_arm_async(
    ctx_ptr: *mut core::ffi::c_void,
    stream: *mut core::ffi::c_void,
    src_vb_ptr: *mut core::ffi::c_void,
    dst_vb_ptr: *mut core::ffi::c_void,
    src_req: *mut core::ffi::c_void,
    cap_vq: *mut core::ffi::c_void,
    sps: *const core::ffi::c_void,
    pps: *const core::ffi::c_void,
    dec: *const core::ffi::c_void,
    scaling: *const core::ffi::c_void,
    slices: *const core::ffi::c_void,
    slice_elems: u32,
    src_dma_addr: u64,
    dst_dma_y_addr: u64,
    dst_dma_uv_addr: u64,
    src_size: u32,
    dst: *const DstDesc,
) -> core::ffi::c_int {
    // SAFETY: `dst` is null or device_run's live stack `dst_desc`, read only
    // during this call (`# Safety` above).
    let Some(dst) = (unsafe { dst.as_ref() }) else {
        reject_warn!("pigra_hevc: device_run passed no CAPTURE descriptor\n");
        return EINVAL.to_errno();
    };
    // SAFETY: the payload pointers come from V4L2 control buffers that the C
    // device_run keeps valid for this call; the rest is the caller contract
    // above.
    let r = unsafe {
        arm_async_inner(
            ctx_ptr,
            stream.cast::<StreamPools>(),
            src_vb_ptr,
            dst_vb_ptr,
            src_req,
            cap_vq,
            sps.cast::<Sps>(),
            pps.cast::<Pps>(),
            dec.cast::<DecodeParams>(),
            scaling.cast::<ScalingMatrix>(),
            slices.cast::<SliceParams>(),
            slice_elems,
            src_dma_addr,
            dst_dma_y_addr,
            dst_dma_uv_addr,
            src_size,
            dst,
        )
    };
    match r {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

/// `s->idx_inuse` (hevc_d_h265.c:1786, :1851-1857): bit `i` set when any
/// slice's active L0/L1 list names DPB entry `i` after `sanitize_ref_idx`;
/// decides whether a DPB timestamp miss is a warning (:1903-1910).
///
/// # Safety
///
/// `slices_ptr` addresses `slice_elems` consecutive `SliceParams` (the same
/// V4L2 dynamic-array bracket as `prepare_job`'s per-slice loop).
unsafe fn dpb_idx_inuse(slices_ptr: *const SliceParams, slice_elems: u32) -> u32 {
    // SAFETY: caller contract above.
    let slices = unsafe { core::slice::from_raw_parts(slices_ptr, slice_elems as usize) };
    crate::mirror::pre_slice::slice_idx_inuse(slices)
}

#[allow(clippy::too_many_arguments)]
unsafe fn arm_async_inner(
    ctx_ptr: *mut core::ffi::c_void,
    stream: *const StreamPools,
    src_vb_ptr: *mut core::ffi::c_void,
    dst_vb_ptr: *mut core::ffi::c_void,
    src_req: *mut core::ffi::c_void,
    cap_vq: *mut core::ffi::c_void,
    sps_ptr: *const Sps,
    pps_ptr: *const Pps,
    dec_ptr: *const DecodeParams,
    scaling_ptr: *const ScalingMatrix,
    slices_ptr: *const SliceParams,
    slice_elems: u32,
    src_dma: u64,
    dst_dma_y: u64,
    dst_dma_uv: u64,
    src_size: u32,
    dst: &DstDesc,
) -> Result<()> {
    let dev_raw = HEVC_DEVRES.load(Ordering::Acquire);
    if dev_raw.is_null() {
        reject_warn!("pigra_hevc: device_run with no probed device\n");
        return Err(ENODEV);
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — `device_run` calls this
    // only inside the live gate, which teardown kills before it withdraws the
    // statics.
    let devres: &Arc<HevcDevres> = unsafe { &*dev_raw };
    // A liveness check only: the guard is dropped at the end of this
    // statement. It holds `rcu::read_lock()` for its whole life
    // (rust/kernel/devres.rs:487, :349, rust/kernel/revocable.rs:108-109),
    // and everything below may sleep: the GFP_KERNEL allocations and
    // `pigra_hevc_c_cmd_realloc` of `prepare_job`, and the colmv allocation
    // of `aux_q_new`. The latter is DMA_ATTR_FORCE_CONTIGUOUS: CMA calls
    // `lru_cache_disable`, whose `synchronize_rcu_expedited` would wait for
    // the grace period this task blocks. Upstream allocates colmv in
    // `hevc_d_h265_setup` with no lock held (`aux_q_alloc`,
    // hevc_d_h265.c:331-365, "Spinlock not required"). The MMIO is in
    // `arm_p1_job`, under its own short guard.
    if devres.try_access().is_none() {
        reject_warn!("pigra_hevc: MMIO bank revoked (device unbinding)\n");
        return Err(ENODEV);
    }

    if stream.is_null() {
        reject_warn!("pigra_hevc: device_run without stream pools (OUTPUT STREAMON not held)\n");
        return Err(ENODEV);
    }
    // SAFETY: `stream` is this ctx's `ctx->rs_stream`, produced by
    // `pigra_hevc_rs_h265_start` (KBox::into_raw) and released only by
    // `pigra_hevc_rs_h265_stop`, which runs after vb2 streamoff has
    // cancelled this ctx's m2m job — so no `device_run` of this ctx can be
    // executing then (v4l2_m2m_streamoff calls v4l2_m2m_cancel_job).
    let pools: &StreamPools = unsafe { &*stream };
    // CAPTURE `vb2_buf.index` keys this frame's colmv slot (upstream
    // `aux_q_new(ctx, run->dst->vb2_buf.index)`, hevc_d_h265.c:1946). `~0`
    // on a null dst (then `aux_q_new` rejects an mk_aux frame).
    // SAFETY: C accessor is NULL-safe; `dst_vb_ptr` is live for the call.
    let dst_vb_index = unsafe { pigra_hevc_c_vb_index(dst_vb_ptr) };

    let mut job = unsafe {
        prepare_job(
            pools,
            sps_ptr,
            pps_ptr,
            dec_ptr,
            scaling_ptr,
            slices_ptr,
            slice_elems,
            src_dma,
            dst_dma_y,
            dst_dma_uv,
            src_size,
            dst,
            devres,
        )?
    };

    // Wire the C-owned handles so the threaded IRQ can call the completion
    // helpers without re-resolving anything.
    job.ctx_ptr = ctx_ptr;
    job.src_vb_ptr = src_vb_ptr;
    job.dst_vb_ptr = dst_vb_ptr;
    job.src_req = src_req;
    // The job stays in JOB_STATE_PREPARED here. The PREPARED to AWAITING_P1
    // transition is the right to arm it, and is made only under the queue
    // lock by whoever wins promote(): this m2m worker below, or the ACTIVE1
    // handler of the job ahead.

    // Both are defined in `v4l2_shim.c` and declared in `v4l2_shim.h`.
    unsafe extern "C" {
        fn pigra_hevc_c_resolve_dpb(
            cap_vq: *mut core::ffi::c_void,
            dpb_timestamps: *const u64,
            num_active: u8,
            out_luma_dma: *mut u64,
            out_chroma_dma: *mut u64,
            out_indices: *mut u32,
        ) -> core::ffi::c_int;
        fn pigra_hevc_c_vb_index(vb: *mut core::ffi::c_void) -> u32;
    }

    // Resolve the DPB timestamps to CAPTURE buffers: their DMA addresses and
    // vb2 indices (hevc_d_h265.c:1899-1934). An entry that is not found keeps
    // the address `prepare_job` prefilled in `Phase2Frame.ref_addrs[]`. On a
    // null `cap_vq` the C resolver returns -EINVAL and every lookup counts as
    // missed.
    //
    // `dpb_q_aux[i]` is upstream's temporary of the same name
    // (hevc_d_h265.c:1591, zeroed at :1882-1883): one colmv reference per
    // resolved DPB entry, moved into the stream state below.
    let mut dpb_q_aux = [HEVC_COLMV_NO_REF; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX];
    {
        // SAFETY: `prepare_job` validated `dec_ptr` non-null; the C caller
        // keeps the control payload valid for this whole call.
        let dec_for_resolve: &DecodeParams = unsafe { &*dec_ptr };
        let num_active = dec_for_resolve.num_active_dpb_entries;
        if num_active > 0 {
            // The C resolver takes a flat u64 array; the timestamps in
            // `DpbEntry` are not contiguous.
            let mut ts_buf: [u64; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX] =
                [0u64; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX];
            let n = (num_active as usize).min(crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX);
            for i in 0..n {
                ts_buf[i] = dec_for_resolve.dpb[i].timestamp;
            }
            // The vb2_buf.index of each entry, `~0U` when it is not found.
            let mut dpb_indices: [u32; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX] =
                [!0u32; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX];

            // SAFETY: C shim signature matches v4l2_shim.h; cap_vq is
            // either a live `vb2_queue *` (resolver derefs) or null
            // (resolver returns -EINVAL without touching out arrays).
            // `ts_buf`, `dpb_y_dma`, `dpb_uv_dma`, `dpb_indices` are
            // stack/job storage of 16 entries, and the resolver writes no
            // more than that.
            let rc = unsafe {
                pigra_hevc_c_resolve_dpb(
                    cap_vq,
                    ts_buf.as_ptr(),
                    num_active,
                    job.dpb_y_dma.as_mut_ptr(),
                    job.dpb_uv_dma.as_mut_ptr(),
                    dpb_indices.as_mut_ptr(),
                )
            };

            // For each resolved entry take a reference on the colmv slot bound
            // to its buffer index, `dpb_q_aux[i] = aux_q_ref_idx(ctx,
            // buffer_index)` (hevc_d_h265.c:1914-1923), and copy the slot's
            // address into `job.dpb_colmv_dma[i]`. A DPB frame that wrote no
            // MVs has no slot, stays 0, and is refused below if it is the
            // collocated one. `if (s->use_aux)` (:1914): references only for
            // a stream whose SPS enables temporal MVP.
            // SAFETY: `prepare_job` validated `sps_ptr` non-null; valid as
            // long as `dec_for_resolve`.
            let use_aux = unsafe { &*sps_ptr }.flags
                & crate::mirror::v4l2_hevc::sps_flags::FLAG_SPS_TEMPORAL_MVP_ENABLED
                != 0;
            if rc == 0 {
                // SAFETY: `prepare_job` validated `slices_ptr` non-null and
                // `slice_elems >= 1`; valid as long as `dec_for_resolve`.
                let inuse = unsafe { dpb_idx_inuse(slices_ptr, slice_elems) };
                let dev = devres.device();
                for i in 0..n {
                    let idx = dpb_indices[i];
                    if idx == !0u32 {
                        // hevc_d_h265.c:1902-1912: a miss on an entry some
                        // slice references is a warning and the frame goes on
                        // (`continue`); an unreferenced one is only
                        // `hevc_d_dbg(2)`, printed at `debug` >= 2
                        // (hevc_d.c:29-31).
                        if inuse & (1u32 << i) != 0 {
                            dev_warn!(
                                dev,
                                "pigra_hevc: Missing inuse DPB ent {}, timestamp={}\n",
                                i,
                                ts_buf[i] as i64,
                            );
                        } else {
                            // SAFETY: argument-less C reader of a module
                            // parameter (`READ_ONCE`), any context.
                            let debug = unsafe { crate::v4l2::pigra_hevc_c_debug_level() };
                            if debug >= HEVC_DBG_LEVEL_UNUSED_DPB {
                                dev_info!(
                                    dev,
                                    "pigra_hevc: Missing unused DPB ent {}, timestamp={}\n",
                                    i,
                                    ts_buf[i] as i64,
                                );
                            }
                        }
                        continue;
                    }
                    // hevc_d_h265.c:1927-1933: a single-plane reference's
                    // chroma is its luma + dst.height * 128; the resolver left
                    // it 0 (no plane 1).
                    if let Some(off) = job.chroma_off {
                        job.dpb_uv_dma[i] = job.dpb_y_dma[i].wrapping_add(u64::from(off));
                    }
                    if !use_aux {
                        continue;
                    }
                    dpb_q_aux[i] = pools.aux_q_ref_idx(idx);
                    // hevc_d_h265.c:1918-1922: warning only, the frame goes on.
                    if dpb_q_aux[i] == HEVC_COLMV_NO_REF {
                        dev_warn!(
                            dev,
                            "pigra_hevc: Missing DPB AUX ent {}, timestamp={}, index={}\n",
                            i,
                            ts_buf[i] as i64,
                            idx,
                        );
                    }
                    job.dpb_colmv_dma[i] = pools.colmv_dma(dpb_q_aux[i]);
                }
            }
        }

        // "Move DPB from temp" (hevc_d_h265.c:1936-1940): the stream state
        // trades last frame's DPB references for this frame's; then "Unref
        // the old frame aux too - it is either in the DPB or not now"
        // (:1942-1943). Both run for every frame, even one with no active DPB
        // entries. This returns a slot to the free list once its picture has
        // left the DPB and no queued job uses it.
        for (held, new) in pools.ref_aux.iter().zip(dpb_q_aux) {
            pools.aux_q_release(held.swap(new, Ordering::AcqRel));
        }
        pools.aux_q_release(pools.frame_aux.swap(HEVC_COLMV_NO_REF, Ordering::AcqRel));

        // The colmv buffer this frame writes its MVs to
        // (hevc_d_h265.c:1945-1955): `s->frame_aux = aux_q_new(ctx,
        // run->dst->vb2_buf.index)`, the only place a colmv buffer is
        // allocated, and `de->frame_aux = aux_q_ref(ctx, s->frame_aux)`.
        // Frames with mk_aux = 0 keep RPI_MVBASE = 0 (`de->frame_aux` NULL,
        // :2085-2086). Failure is upstream's "Failed to obtain aux storage for
        // frame" `goto fail` (:1948-1952); the stream state already holds this
        // frame's DPB references, as upstream's does.
        if job.mk_aux {
            let slot = pools.aux_q_new(dst_vb_index)?;
            // `aux_q_new` may have set `ctx->colmv_stride` just now
            // (`aux_q_alloc`, hevc_d_h265.c:345); upstream reads it at
            // Phase 2 (:2081-2084), after this setup.
            job.phase2_frame.colmv_stride = pools.colmv_stride.load(Ordering::Acquire);
            pools.frame_aux.store(slot, Ordering::Release);
            job.frame_aux = pools.aux_q_ref(slot);
            job.frame_colmv_dma = pools.colmv_dma(slot);
            job.phase2_frame.frame_aux_col_addr = Some(job.frame_colmv_dma);
        }

        // An out-of-range collocated index is only logged, as upstream does,
        // and the frame goes on with `de->col_aux` NULL, i.e. RPI_COLBASE = 0
        // (hevc_d_h265.c:1957-1962, :2087-2088).
        //
        // CONFIG2 bit 19 (`slice_temporal_mvp`, mk_config2 :1533-1534) still
        // tells Phase 2 to read collocated MVs, from address 0. That is no
        // IOMMU fault: iommu2, the codec's, has `aperture-base` = 40 GiB
        // (bcm2712-ds.dtsi:27-35) and passes every address below it straight
        // through to SDRAM (MMMU_BYPASS_END, bcm2712-iommu.c:272-277). The
        // Argon reads physical 0 and writes nothing there: MV writes go to
        // this frame's own colmv buffer or are off (CONFIG2 bit 15,
        // hevc_d_h265.c:1530-1531). The picture is corrupt until the next IRAP.
        let col_idx = match job.dpbno_col {
            Some(idx) if (idx as u32) >= num_active as u32 => {
                let dev = devres.device();
                dev_err!(dev, "pigra_hevc: Col ref index {} >= {}\n", idx, num_active);
                None
            }
            other => other,
        };

        if num_active > 0 {
            // The resolved addresses replace the prefill; an unresolved slot
            // keeps it.
            for i in 0..(num_active as usize).min(crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX) {
                if job.dpb_y_dma[i] != 0 && job.dpb_uv_dma[i] != 0 {
                    job.phase2_frame.ref_addrs[i] = crate::mirror::phase2_frame::RefAddrs {
                        luma: job.dpb_y_dma[i],
                        chroma: job.dpb_uv_dma[i],
                    };
                }
            }

            // The collocated picture was not found (dpb_y_dma 0) or has no
            // colmv slot (dpb_colmv_dma 0). Upstream fails that frame too:
            // "Missing DPB ent for col", "P2 may explode on bad data", `goto
            // fail` (hevc_d_h265.c:1973-1979), and the trigger completes both
            // buffers with ERROR (:1987-1990, :2239-2242). Here the errno
            // leads there (`pigra_hevc_rs_queue_refused`).
            if let Some(idx) = col_idx {
                let i = idx as usize;
                if i < crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX
                    && (job.dpb_y_dma[i] == 0 || job.dpb_colmv_dma[i] == 0)
                {
                    let dev = devres.device();
                    dev_warn!(
                        dev,
                        "pigra_hevc: Missing DPB ent for col: dpbno_col={} dpb_y_dma=0x{:x} dpb_colmv_dma=0x{:x} -> EIO\n",
                        idx,
                        job.dpb_y_dma[i],
                        job.dpb_colmv_dma[i],
                    );
                    return Err(EIO);
                }
            }

            // RPI_COLBASE is the collocated entry's colmv buffer, 0 without
            // one (hevc_d_h265.c:2087-2088). The job keeps its own reference
            // on it, `de->col_aux = aux_q_ref(ctx, dpb_q_aux[de->dpbno_col])`
            // (:1970-1971), dropped with the job.
            if let Some(idx) = col_idx {
                let i = idx as usize;
                if i < crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX && job.dpb_colmv_dma[i] != 0 {
                    job.phase2_frame.col_aux_addr = Some(job.dpb_colmv_dma[i]);
                    job.col_aux = pools.aux_q_ref(dpb_q_aux[i]);
                }
            }
        }
    }

    // The job goes into `IN_FLIGHT_QUEUE` before any MMIO. Under the queue
    // lock `pipeline::promote` decides from the phases of all queued jobs; if
    // it returns `ArmP1(our_idx)`, the job moves to `AWAITING_P1` in the same
    // critical section. Only whoever made that transition arms Phase 1: this
    // function, or the ACTIVE1 handler of the job ahead.
    let queue_raw = IN_FLIGHT_QUEUE.load(Ordering::Acquire);
    if queue_raw.is_null() {
        reject_warn!("pigra_hevc: in-flight queue gone, cannot dispatch\n");
        return Err(ENODEV);
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — inside the live gate
    // (see the `devres` deref above).
    let queue: &InFlightQueue = unsafe { &*queue_raw };

    // The guard taken for the push leaves this block and is held through the
    // Phase 1 arm, the unwind and the early finish below, so the job is a
    // borrow of the locked queue at `our_idx` for all three: neither the IRQ
    // thread nor the watchdog can pop and free it before this function
    // returns.
    let (should_arm_p1, should_early_finish, our_idx, mut guard) = {
        let mut guard = queue.lock();
        // Depth before the push, the size the GFP_ATOMIC grow was asked for.
        let depth = guard.len();
        if let Err(e) = guard.push(job, GFP_ATOMIC) {
            // No watchdog was scheduled for this job (that happens below,
            // after the push), so there is none to take back: cancelling
            // here would strip the one the queued jobs ahead rely on.
            reject_warn!(
                "pigra_hevc: in-flight queue push failed at depth {}\n",
                depth,
            );
            return Err(e.into());
        }
        let our_idx = guard.len() - 1;

        // The watchdog is scheduled at the push, not at the arm: its 2 s cover
        // a job on the hardware as well as one waiting in the queue. It comes
        // before the trigger (`arm_p1_job`, later under this guard), as in
        // cedrus_dec.c:109-114. Under the lock, because an expiry between an
        // unlocked schedule and the push would find the queue without this
        // job and leave it with no pending watchdog. A stale expiry is
        // harmless: it judges a job by `job.armed_at`.
        // SAFETY: C helper is ready-gated + sleep-free (see v4l2.rs decl).
        unsafe {
            crate::v4l2::pigra_hevc_c_watchdog_schedule(
                HEVC_WATCHDOG_TIMEOUT_MS as core::ffi::c_uint,
            )
        };

        // The phases of the queued jobs, the state machine's input.
        let (buf, n) = crate::irq::snapshot_phases(&guard);
        let out = crate::mirror::pipeline::promote(&buf[..n]);
        // Only an ArmP1 for the job just pushed is ours. An older prepared job
        // is armed by the ACTIVE1 handler of the job ahead of it.
        let arm = out
            .as_slice()
            .iter()
            .any(|a| matches!(a, crate::mirror::pipeline::Action::ArmP1(i) if *i as usize == our_idx));
        if arm {
            guard[our_idx]
                .state
                .store(crate::job::JOB_STATE_AWAITING_P1, Ordering::Release);
        }

        // "Enable the next setup if our Q isn't too big"
        // (hevc_d_h265.c:2404-2406): with fewer than HEVC_PIPELINE_DEPTH jobs
        // queued the m2m core may run the next device_run now; otherwise the
        // finish waits until a job leaves the pipeline.
        let early = guard.len() < HEVC_PIPELINE_DEPTH;
        // How deep the pipeline runs: mostly depth 1 means the client starves
        // the hardware.
        let d0 = match guard.len() {
            0 => HEVC_DEPTH_AT_PUSH_0.fetch_add(1, Ordering::Relaxed) + 1,
            1 => {
                HEVC_DEPTH_AT_PUSH_1.fetch_add(1, Ordering::Relaxed);
                HEVC_DEPTH_AT_PUSH_0.load(Ordering::Relaxed)
            }
            _ => {
                HEVC_DEPTH_AT_PUSH_2P.fetch_add(1, Ordering::Relaxed);
                HEVC_DEPTH_AT_PUSH_0.load(Ordering::Relaxed)
            }
        };
        HEVC_PREP_US_SUM.fetch_add(
            guard[our_idx]
                .armed_at
                .elapsed()
                .as_micros_ceil()
                .clamp(0, i64::MAX) as u64,
            Ordering::Relaxed,
        );
        HEVC_PREP_N.fetch_add(1, Ordering::Relaxed);
        let n_pushes = HEVC_DEPTH_PUSH_TOTAL.fetch_add(1, Ordering::Relaxed) + 1;
        if n_pushes % HEVC_DEPTH_DIAG_PERIOD == 0 && crate::verbose::enabled() {
            pr_info!(
                "pigra-hevc: pipeline depth-at-push over {} jobs: empty={} one={} two_plus={} unwound={}\n",
                n_pushes,
                d0,
                HEVC_DEPTH_AT_PUSH_1.load(Ordering::Relaxed),
                HEVC_DEPTH_AT_PUSH_2P.load(Ordering::Relaxed),
                HEVC_ARM_P1_UNWOUND.load(Ordering::Relaxed),
            );
            let nh = crate::irq::JOB_HW_N.load(Ordering::Relaxed).max(1);
            pr_info!(
                "pigra-hevc: job hw time: n={} sum_us={} avg_us={}\n",
                nh,
                crate::irq::JOB_HW_US_SUM.load(Ordering::Relaxed),
                crate::irq::JOB_HW_US_SUM.load(Ordering::Relaxed) / nh,
            );
            // SAFETY: no arguments.
            let ktime_now = unsafe { crate::v4l2::pigra_hevc_ktime_ns() };
            pr_info!(
                "pigra-hevc: probe raw: a1_hard_ns={} ktime_now={}\n",
                crate::irq::A1_HARD_NS.load(Ordering::Relaxed),
                ktime_now,
            );
            pr_info!(
                "pigra-hevc: cmd_len avg={} max={} (n={})\n",
                HEVC_CMDLEN_SUM.load(Ordering::Relaxed)
                    / HEVC_CMDLEN_N.load(Ordering::Relaxed).max(1),
                HEVC_CMDLEN_MAX.load(Ordering::Relaxed),
                HEVC_CMDLEN_N.load(Ordering::Relaxed),
            );
            let nhw = crate::irq::P1_HW_N.load(Ordering::Relaxed).max(1);
            pr_info!(
                "pigra-hevc: TRUE p1 hw us={} (n={})\n",
                crate::irq::P1_HW_US_SUM.load(Ordering::Relaxed) / nhw,
                nhw,
            );
            // `p1_idle` counts ACTIVE1 dispatches that left Phase 1 with
            // nothing armed; each costs the Argon the time of a whole
            // `prepare_job`, so it should be near 0 against `a1` (= decoded
            // frames). `refills` counts the deferred finishes issued when a
            // job is popped (pipeline::append_refill).
            pr_info!(
                "pigra-hevc: refill credit: a1={} p1_idle={} refills={}\n",
                crate::irq::A1_DISPATCHES.load(Ordering::Relaxed),
                crate::irq::P1_IDLE_AFTER_A1.load(Ordering::Relaxed),
                crate::irq::REFILL_ISSUED.load(Ordering::Relaxed),
            );
            let p1 = crate::irq::JOB_P1_US_SUM.load(Ordering::Relaxed) / nh;
            let tot = crate::irq::JOB_HW_US_SUM.load(Ordering::Relaxed) / nh;
            pr_info!(
                "pigra-hevc: phase split avg us: p1={} p2={} prep={}\n",
                p1,
                tot.saturating_sub(p1),
                HEVC_PREP_US_SUM.load(Ordering::Relaxed)
                    / HEVC_PREP_N.load(Ordering::Relaxed).max(1),
            );
        }
        if !early {
            guard[our_idx]
                .finish_deferred
                .store(true, Ordering::Release);
        }
        (arm, early, our_idx, guard)
    };

    if should_arm_p1 {
        if let Err(e) = arm_p1_job(&guard[our_idx]) {
            // On `Err` the C caller sees to the completion of the frame; a job
            // left in the queue would be completed twice. See
            // `unwind_unarmed_push`.
            unwind_unarmed_push(&mut guard, our_idx);
            return Err(e);
        }
    }

    if should_early_finish {
        // `try_issue_finish` is idempotent; the atomic swap on
        // `finish_issued` guarantees at most one C-side job_finish per job
        // whichever producer reaches it first.
        try_issue_finish(&guard[our_idx]);
    }

    Ok(())
}

/// Take back the job `arm_async_inner` has just pushed when Phase 1 could not
/// be armed (`arm_p1_job` returns ENODEV: `HEVC_DEVRES` null or `try_access`
/// refused). Not expected to run: the push path is inside the shim's liveness
/// gate, which the unbind kills before the bank is revoked or the static
/// withdrawn. It handles the `Err` the type allows.
///
/// # Invariant restored
/// A job in `IN_FLIGHT_QUEUE` is completed exactly once, by the IRQ thread
/// (`PopCompleteDone`/`PopCompleteError`) or by the watchdog, each of which
/// does `buf_done`, `media_request_manual_complete` and `job_finish` for the
/// job it pops. On an `Err` the C caller of `pigra_hevc_rs_arm_async` queues
/// the frame again as a refused one or does the same itself
/// (`pigra_hevc_device_run`, the `if (ret)` legs). A job left queued after an
/// `Err` would be completed twice: vb2 `WARN_ON(vb->state != ACTIVE)`, mc-request.c:516 (`WARN_ON_ONCE(!req->manual_completion)`)
/// and a second `media_request_put`.
///
/// # Why by index
/// The caller has held the queue lock without a break since the push, so
/// nobody can have popped an older head or taken this job meanwhile: it is
/// still at `our_idx`, the tail.
///
/// As in the pop paths of `irq.rs`, the watchdog is cancelled only when the
/// queue is now empty: otherwise the pending expiry belongs to the jobs
/// ahead. Asynchronous (`cancel_delayed_work`): the caller holds the lock an
/// expiry takes, see `pigra_hevc_c_watchdog_cancel`.
fn unwind_unarmed_push(queue: &mut InFlightJobs, our_idx: usize) {
    let removed = queue.remove(our_idx).is_ok();
    HEVC_ARM_P1_UNWOUND.fetch_add(1, Ordering::Relaxed);
    if !removed {
        reject_warn!("pigra_hevc: unarmed job vanished from the in-flight queue before unwind\n");
    }
    if queue.is_empty() {
        // SAFETY: C helper is ready-gated + sleep-free.
        unsafe { crate::v4l2::pigra_hevc_c_watchdog_cancel() };
    }
}

/// A frame that [`pigra_hevc_rs_arm_async`] has just refused: put it behind
/// the older frames in the queue, where `PopCompleteError` completes it with
/// ERROR when its turn comes ([`crate::mirror::pipeline::on_refused`]).
///
/// Returns 1 when the frame is queued. Its buffers, its request and its
/// `job_finish` then belong to the pipeline, and may be completed before this
/// function returns. Returns 0 when no frame is in front of it (every older
/// one has been completed, because that is done under the queue lock) or when
/// it cannot be queued: the caller completes it now.
///
/// The job has no slots and never reaches the hardware. It does not schedule
/// the watchdog: the jobs in front of it have one pending, and a refused job
/// at the head is completed in the same event. Its `job_finish` follows the
/// rule of `arm_async_inner`.
///
/// # Safety
///
/// As for [`pigra_hevc_rs_arm_async`], with the same handles and inside the
/// same liveness gate. Sleeps.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_hevc_rs_queue_refused(
    ctx_ptr: *mut core::ffi::c_void,
    stream: *mut core::ffi::c_void,
    src_vb_ptr: *mut core::ffi::c_void,
    dst_vb_ptr: *mut core::ffi::c_void,
    src_req: *mut core::ffi::c_void,
) -> core::ffi::c_int {
    use crate::mirror::pipeline::{on_refused, Refusal};
    /// The two answers, as v4l2_shim.h gives them.
    const CALLER_COMPLETES: core::ffi::c_int = 0;
    const QUEUED: core::ffi::c_int = 1;

    let queue_raw = IN_FLIGHT_QUEUE.load(Ordering::Acquire);
    if queue_raw.is_null() {
        return CALLER_COMPLETES;
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — inside the live gate.
    let queue: &InFlightQueue = unsafe { &*queue_raw };
    let stream: *const StreamPools = stream.cast();
    // SAFETY: this ctx's stream handle, live for the call as in
    // `arm_async_inner`, or null (a frame refused for the lack of it).
    if let Some(pools) = unsafe { stream.as_ref() } {
        // Lowered by the job's `Drop`, as in `prepare_job`.
        pools.jobs.fetch_add(1, Ordering::AcqRel);
    }
    let no_dma = [0u64; crate::mirror::v4l2_hevc::DPB_ENTRIES_NUM_MAX];
    let job = KBox::new(
        crate::job::PigraHevcJob {
            ctx_ptr,
            src_vb_ptr,
            dst_vb_ptr,
            src_req,
            cmd_dma: 0,
            cmd_idx: HEVC_NO_SLOT,
            cmd_len: 0,
            pu_dma: 0,
            pu_stride: 0,
            coeff_dma: 0,
            coeff_stride: 0,
            p2buf_idx: HEVC_NO_SLOT,
            stream,
            phase2_frame: Default::default(),
            ctb_height: 0,
            dpb_y_dma: no_dma,
            dpb_uv_dma: no_dma,
            chroma_off: None,
            dpb_colmv_dma: no_dma,
            frame_colmv_dma: 0,
            mk_aux: false,
            frame_aux: HEVC_COLMV_NO_REF,
            col_aux: HEVC_COLMV_NO_REF,
            dpbno_col: None,
            armed_at: kernel::time::Instant::<kernel::time::Monotonic>::now(),
            state: AtomicU32::new(crate::job::JOB_STATE_P1_ERRORED),
            finish_deferred: core::sync::atomic::AtomicBool::new(false),
            finish_issued: core::sync::atomic::AtomicBool::new(false),
            p1_us: AtomicU32::new(0),
            p1_status: AtomicU32::new(0),
            p1_realloc_count: AtomicU32::new(0),
            hw_armed_ns: AtomicU64::new(0),
        },
        GFP_KERNEL,
    );
    let Ok(job) = job else {
        reject_warn!("pigra_hevc: no memory to queue a refused frame, completing it now\n");
        return CALLER_COMPLETES;
    };

    let mut guard = queue.lock();
    if on_refused(guard.len()) == Refusal::CompleteNow {
        return CALLER_COMPLETES;
    }
    if guard.push(job, GFP_ATOMIC).is_err() {
        reject_warn!("pigra_hevc: cannot queue a refused frame, completing it now\n");
        return CALLER_COMPLETES;
    }
    // hevc_d_h265.c:2404-2406, as in `arm_async_inner`.
    let early = guard.len() < HEVC_PIPELINE_DEPTH;
    if let Some(job) = guard.last() {
        if early {
            try_issue_finish(job);
        } else {
            job.finish_deferred.store(true, Ordering::Release);
        }
    }
    QUEUED
}

/// Layout of `struct pigra_hevc_stream_desc` (v4l2_shim.h). Field order and
/// widths must match the C definition (fixed-width fields, no implicit
/// padding).
///
/// `pu_dma` / `coeff_dma` have one entry per slot; the sizes are scalar, as
/// every slot is allocated at the same size. The colmv buffers are allocated
/// on demand, so only their per-picture size is given here.
#[repr(C)]
pub struct StreamDesc {
    pub width: u32,
    pub height: u32,
    pub pu_dma: [u64; HEVC_P2BUF_COUNT],
    pub pu_size: u64,
    pub coeff_dma: [u64; HEVC_P2BUF_COUNT],
    pub coeff_size: u64,
    pub colmv_slot_size: u64,
}
// 2 x u32 + (2 x HEVC_P2BUF_COUNT + 3) x u64, the same sum as the
// `_Static_assert` next to the C definition.
const _: () = assert!(
    core::mem::size_of::<StreamDesc>()
        == 2 * core::mem::size_of::<u32>()
            + (2 * HEVC_P2BUF_COUNT + 3) * core::mem::size_of::<u64>()
);

/// Most planes a CAPTURE format has, NV12MT_{,10_}COL128's (Y + interleaved
/// CbCr): upstream's `expected_nplanes = 2` (hevc_d_video.c:490) and
/// `num_planes != 2` gate (hevc_d_h265.c:1709). The single-plane
/// NV12_{,10_}COL128 use index 0 only (`capture::OutLayout::planes`).
/// Equals `PIGRA_HEVC_DST_PLANES` (v4l2_shim.h).
pub(crate) const HEVC_DST_PLANES: usize = 2;

/// Layout of `struct pigra_hevc_dst_desc` (v4l2_shim.h): the live
/// `ctx->dst_fmt` and this frame's CAPTURE buffer as upstream's
/// `hevc_d_h265_setup` reads them (hevc_d_h265.c:1653-1740). `num_planes` and
/// `length[]` are `run->dst->vb2_buf.num_planes` and
/// `run->dst->planes[i].length`, `sizeimage[]` the format's
/// `plane_fmt[i].sizeimage`, `bytesperline0` its `plane_fmt[0].bytesperline`
/// (the single-plane column height, :1665). Field order and widths must match
/// the C definition (u32 only, no padding).
#[repr(C)]
pub(crate) struct DstDesc {
    pub(crate) pixelformat: u32,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) num_planes: u32,
    pub(crate) bytesperline0: u32,
    pub(crate) length: [u32; HEVC_DST_PLANES],
    pub(crate) sizeimage: [u32; HEVC_DST_PLANES],
}
// (5 + 2 x HEVC_DST_PLANES) x u32, the same sum as the `_Static_assert` next
// to the C definition.
const _: () = assert!(
    core::mem::size_of::<DstDesc>() == (5 + 2 * HEVC_DST_PLANES) * core::mem::size_of::<u32>()
);

/// Outcome of [`phase1_check`], upstream's `check_status` return contract
/// (hevc_d_h265.c:2004-2024): `0` = done, `>0` = out-of-space bitmask, `<0` =
/// decode error. The bitmask is a value and not an `Err`: it asks to grow the
/// pool and re-run Phase 1 of the same frame (`phase1_thread`, :2124-2156).
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum P1Outcome {
    /// Phase 1 completed: the command FIFO ran to the end.
    Ok,
    /// PU and/or Coeff pool ran out of space. Carries the masked
    /// `RPI_STATUS` bits (`STATUS_PU_EXHAUSTED | STATUS_COEFF_EXHAUSTED`).
    Exhausted(u32),
}

/// Read back how Phase 1 of `job` ended (`check_status`). Called by the
/// executor in `irq.rs` for `CheckP1(i)`; it does not arm Phase 2.
pub(crate) fn phase1_check(job: &crate::job::PigraHevcJob) -> Result<P1Outcome> {
    let dev_raw = HEVC_DEVRES.load(Ordering::Acquire);
    if dev_raw.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — called by the IRQ
    // thread only, which `free_irq` retires before `release_statics`.
    let devres: &Arc<HevcDevres> = unsafe { &*dev_raw };
    let access = devres.try_access().ok_or(ENODEV)?;

    use crate::pigra_regs::argon::phase1::{STATUS_COEFF_EXHAUSTED, STATUS_PU_EXHAUSTED};
    let io = &*access;
    let cfstatus = io.as_view().relaxed().read32(RPI_CFSTATUS);
    let cfnum_rb = io.as_view().relaxed().read32(RPI_CFNUM);
    let status_rb = io.as_view().relaxed().read32(RPI_STATUS);
    let dev = devres.device();

    // The three legs of upstream's `check_status` (hevc_d_h265.c:2004-2024) in
    // its order:
    //
    //   2016  if (cfstatus == cfnum)  return 0;              // complete
    //   2019  status &= (PU_EXHAUSTED | COEFF_EXHAUSTED);
    //   2020  if (status)             return status;         // grow + re-run
    //   2023  return -1;                                     // decode error
    //
    // Only strict equality is success (:2010-2015): a program that stopped one
    // command short has left an incomplete PU/Coeff stream.
    //
    // Before them, a leg upstream does not have. `arm_phase1` writes this
    // job's command count to `RPI_CFNUM` right before the trigger, so a live
    // job never reads back 0. An all-zero readback means the register bank has
    // no clock or power; the equality leg would report Phase 1 complete for a
    // frame the hardware never touched.
    if cfnum_rb == 0 {
        let n = HEVC_P1_SHORT_COMPLETE.fetch_add(1, Ordering::Relaxed) + 1;
        dev_err!(
            dev,
            "pigra_hevc: phase1 all-zero readback #{} (cfstatus={:#x} cfnum=0 status={:#x}) - domain gated?\n",
            n,
            cfstatus,
            status_rb,
        );
        return Err(EIO);
    }
    if cfstatus == cfnum_rb {
        job.p1_status.store(0, Ordering::Release);
        return Ok(P1Outcome::Ok);
    }
    let exhaust = status_rb & (STATUS_PU_EXHAUSTED | STATUS_COEFF_EXHAUSTED);
    if exhaust != 0 {
        // The masked bits for `pool_realloc_exhausted`, upstream's
        // `de->p1_status` (hevc_d_h265.c:2174).
        job.p1_status.store(exhaust, Ordering::Release);
        // Normal use: the pool grows and Phase 1 runs again.
        if dbg_enabled(HEVC_DBG_LEVEL_EXHAUSTED) {
            dev_info!(
                dev,
                "pigra_hevc: phase1 exhausted (async): status={:#x}\n",
                status_rb,
            );
        }
        return Ok(P1Outcome::Exhausted(exhaust));
    }
    // Upstream's `return -1` leg (hevc_d_h265.c:2023), here `EIO`. Counted,
    // so that the last line of the log gives the total.
    let n = HEVC_P1_SHORT_COMPLETE.fetch_add(1, Ordering::Relaxed) + 1;
    dev_err!(
        dev,
        "pigra_hevc: phase1 short-complete (async) #{}: cfstatus={:#x} cfnum={:#x} (status={:#x})\n",
        n,
        cfstatus,
        cfnum_rb,
        status_rb,
    );
    Err(EIO)
}

/// Arm Phase 2 of the queue head and move it to `AWAITING_P2`. Called by the
/// executor in `irq.rs` for `ArmP2Head`.
pub(crate) fn arm_p2_head(job: &crate::job::PigraHevcJob) -> Result<()> {
    let dev_raw = HEVC_DEVRES.load(Ordering::Acquire);
    if dev_raw.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — called by the IRQ
    // thread only, which `free_irq` retires before `release_statics`.
    let devres: &Arc<HevcDevres> = unsafe { &*dev_raw };
    let access = devres.try_access().ok_or(ENODEV)?;
    let direct_bank = KernelBank::new(&*access);
    // The device's latest trigger, see `HEVC_LAST_ARM_NS`.
    // SAFETY: no arguments; reads the monotonic clock.
    HEVC_LAST_ARM_NS.store(unsafe { crate::v4l2::pigra_hevc_ktime_ns() }, Ordering::Release);
    arm_phase2(job, &direct_bank);
    job.state
        .store(crate::job::JOB_STATE_AWAITING_P2, Ordering::Release);
    Ok(())
}


/// Issue `pigra_hevc_c_job_finish` for `job`, at most once.
///
/// These paths come here: the early finish in [`arm_async_inner`] and
/// [`pigra_hevc_rs_queue_refused`], `IssueDeferredFinish`, `PopCompleteDone`,
/// `PopCompleteError`, the unbind's leftovers and the watchdog expiry
/// ([`pigra_hevc_rs_watchdog_expired`]). The `swap` on `finish_issued` lets
/// only the first of them reach `v4l2_m2m_job_finish`.
///
/// # Safety
/// `job` is a live borrow: either of a job still in the locked in-flight
/// queue (early finish, `IssueDeferredFinish`: the caller holds the queue
/// lock, so nobody else can pop it meanwhile) or of a job the caller has
/// already popped and owns (`PopComplete*`, watchdog).
pub(crate) fn try_issue_finish(job: &crate::job::PigraHevcJob) {
    if !job
        .finish_issued
        .swap(true, Ordering::AcqRel)
    {
        // SAFETY: `ctx_ptr` is the ctx of a job still queued or just popped
        // by this executor (contract above). Its fd's close frees the ctx
        // only after stop_streaming(OUTPUT) returned, which waits for the
        // stream's jobs to be gone (live: the drain; after an unbind:
        // `pigra_hevc_rs_h265_stop_unbound`, `jobs == 0`, decremented as the
        // last access of the job's drop, after this call). The bind state
        // the helper reaches (`ctx->dev->m2m_dev`) lives as long as any fd of
        // its bind (v4l2_device refcount, v4l2_shim.c). An open fd's module
        // reference would not be enough: it stops rmmod, not an unbind.
        unsafe { crate::v4l2::pigra_hevc_c_job_finish(job.ctx_ptr) };
    }
}

/// Arm Phase 1 of a prepared job: for `arm_async_inner`, when `promote`
/// returned `ArmP1` for the job just pushed, and for the executor in `irq.rs`
/// (`Action::ArmP1(i)`), when an ACTIVE1 lets the next prepared job in. The
/// caller has made the PREPARED to AWAITING_P1 transition under the queue
/// lock; this function does not touch `job.state`.
pub(crate) fn arm_p1_job(job: &crate::job::PigraHevcJob) -> Result<()> {
    let dev_raw = HEVC_DEVRES.load(Ordering::Acquire);
    if dev_raw.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — callers are the push
    // path of `arm_async_inner` (inside the live gate) and the IRQ thread
    // (retired by `free_irq` before `release_statics`).
    let devres: &Arc<HevcDevres> = unsafe { &*dev_raw };
    let access = devres.try_access().ok_or(ENODEV)?;
    let direct_bank = KernelBank::new(&*access);
    // The time of the hardware trigger, taken right before the MMIO that
    // starts Phase 1: `PigraHevcJob::hw_armed_ns` and the device's latest
    // trigger, `HEVC_LAST_ARM_NS`.
    // SAFETY: no arguments; reads the monotonic clock.
    let armed_ns = unsafe { crate::v4l2::pigra_hevc_ktime_ns() };
    job.hw_armed_ns.store(armed_ns, Ordering::Release);
    HEVC_LAST_ARM_NS.store(armed_ns, Ordering::Release);
    arm_phase1(job, &*access, &direct_bank);
    Ok(())
}

/// The new base and size of each pool that [`pool_realloc_exhausted`] grew.
/// `None`: that pool was not exhausted and was left alone (upstream
/// reallocates only the flagged buffer, hevc_d_h265.c:2132-2133, :2144-2145).
#[derive(Copy, Clone, Default)]
pub(crate) struct PoolRealloc {
    /// `(dma, size)` of the grown PU pool.
    pub(crate) pu: Option<(u64, u64)>,
    /// `(dma, size)` of the grown Coeff pool.
    pub(crate) coeff: Option<(u64, u64)>,
}

/// Grow the exhausted PU and/or Coeff pool of `job`'s slot.
///
/// Mirrors the two `hwbuf_realloc_new()` calls of `phase1_thread`
/// (hevc_d_h265.c:2132-2154) and its fatal leg at :2159-2165:
/// `hwbuf_realloc_new` frees before it allocates, so a failure that cannot
/// even reclaim the old size leaves the slot with no memory. Upstream then
/// sets `ctx->fatal_err`, this driver `StreamPools::fatal` of the job's
/// stream.
///
/// Which pools to grow comes from `job.p1_status`, the bitmask
/// [`phase1_check`] recorded (upstream `de->p1_status`, :2174).
///
/// # Context
/// Runs in the threaded IRQ handler. `dma_alloc_attrs(GFP_KERNEL)` in the C
/// helper sleeps, so this must never be called from the hard-IRQ half or
/// under a `Devres::try_access` guard, which is an RCU read-side section. The
/// caller holds the in-flight queue mutex, which keeps the watchdog and the
/// teardown from popping and freeing the job while the allocation sleeps.
///
/// # Slot exclusivity
/// The slot is `job.p2buf_idx`, that of the job whose Phase 1 just stopped,
/// in the pools of the job's own stream (`job.stream`). No other job uses it:
/// jobs of other streams use other pools, and `prepare_job` takes the first
/// slot no queued job of the stream holds, so this stream's in-flight jobs
/// hold distinct slots (one queued past the `MAX_DEPTH` window may take the
/// head's, but arms Phase 1 only after the head has left). This job's own
/// Phase 2 has not been armed, as its Phase 1 never completed. A concurrent
/// `prepare_job` on the m2m worker can only pick another slot.
pub(crate) fn pool_realloc_exhausted(job: &crate::job::PigraHevcJob) -> Result<PoolRealloc> {
    use crate::pigra_regs::argon::phase1::{STATUS_COEFF_EXHAUSTED, STATUS_PU_EXHAUSTED};

    let dev_raw = HEVC_DEVRES.load(Ordering::Acquire);
    if dev_raw.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — called by the IRQ
    // thread only (`ReallocRerunP1`), retired by `free_irq` before
    // `release_statics`.
    let devres: &Arc<HevcDevres> = unsafe { &*dev_raw };
    let dev = devres.device();

    if job.stream.is_null() {
        return Err(ENODEV);
    }
    // SAFETY: `job.stream` was set by `prepare_job` from the ctx's live
    // stream handle; `pigra_hevc_rs_h265_stop` frees it only after every job
    // of that ctx has left the in-flight queue, and this job is still queued
    // (the caller borrows it from the locked queue).
    let pools: &StreamPools = unsafe { &*job.stream };
    let slot = job.p2buf_idx as usize;
    if slot >= HEVC_P2BUF_COUNT {
        return Err(EINVAL);
    }
    let status = job.p1_status.load(Ordering::Acquire);

    // One pool. Returns the achieved (dma, size); on failure publishes
    // whatever the C side still holds (the reclaimed old allocation, or
    // 0/0 when even that failed) so no later frame can arm on a pointer
    // we no longer own.
    let realloc_one = |which: core::ffi::c_uint,
                       label: &str,
                       dma_cell: &AtomicU64,
                       size_cell: &AtomicU64,
                       size_max_cell: &AtomicU64|
     -> Result<(u64, u64)> {
        let cur = size_cell.load(Ordering::Acquire) as usize;
        if cur == 0 {
            return Err(ENODEV);
        }
        // `max(next_size(size), ctx->{pu,coeff}_size_max)`
        // (hevc_d_h265.c:2133-2134, :2145-2146).
        let size_max = size_max_cell.load(Ordering::Acquire) as usize;
        let want = crate::mirror::pools::realloc_size(cur, size_max) as u64;
        let mut new_dma: u64 = 0;
        let mut new_size: u64 = 0;
        // SAFETY: `pools.bufs` is this stream's C pool set, alive at least as
        // long as `pools` (see above); `slot` is bounds-checked above; both
        // out-pointers are live stack slots. The helper may sleep: the only
        // lock held is the in-flight queue mutex, no spinlock or RCU section.
        let rc = unsafe {
            crate::v4l2::pigra_hevc_c_pool_realloc(
                pools.bufs,
                slot as core::ffi::c_uint,
                which,
                want,
                &mut new_dma,
                &mut new_size,
            )
        };
        dma_cell.store(new_dma, Ordering::Release);
        size_cell.store(new_size, Ordering::Release);
        if rc != 0 || new_dma == 0 {
            // "%s: PU realloc (%zx) failed" (hevc_d_h265.c:2135-2136).
            dev_err!(
                dev,
                "pigra_hevc: phase1_thread: {} realloc ({:x}) failed\n",
                label,
                new_size,
            );
            return Err(ENOMEM);
        }
        // `ctx->{pu,coeff}_size_max = hwbuf->size` (hevc_d_h265.c:2139, :2151).
        size_max_cell.store(new_size, Ordering::Release);
        // Upstream's hevc_d_dbg(1, "%s: PU realloc (%zx) OK")
        // (hevc_d_h265.c:2140-2141): once per exhaustion, not per frame.
        if dbg_enabled(HEVC_DBG_LEVEL_REALLOC) {
            dev_info!(
                dev,
                "pigra_hevc: phase1_thread: {} realloc ({:x}) OK\n",
                label,
                new_size,
            );
        }
        Ok((new_dma, new_size))
    };

    let mut out = PoolRealloc::default();
    let mut failed = false;
    if (status & STATUS_PU_EXHAUSTED) != 0 {
        match realloc_one(
            crate::v4l2::PIGRA_HEVC_POOL_PU,
            "PU",
            &pools.pu_dma[slot],
            &pools.pu_size[slot],
            &pools.pu_size_max,
        ) {
            Ok(v) => out.pu = Some(v),
            Err(_) => failed = true,
        }
    }
    // Coeff grows in the same pass when both bits are set
    // (hevc_d_h265.c:2144-2154).
    if !failed && (status & STATUS_COEFF_EXHAUSTED) != 0 {
        match realloc_one(
            crate::v4l2::PIGRA_HEVC_POOL_COEFF,
            "Coeff",
            &pools.coeff_dma[slot],
            &pools.coeff_size[slot],
            &pools.coeff_size_max,
        ) {
            Ok(v) => out.coeff = Some(v),
            Err(_) => failed = true,
        }
    }
    if failed {
        // Upstream's `fail:` leg (hevc_d_h265.c:2159-2165).
        if pools.pu_dma[slot].load(Ordering::Acquire) == 0
            || pools.coeff_dma[slot].load(Ordering::Acquire) == 0
        {
            dev_err!(
                dev,
                "pigra_hevc: phase1_thread: Fatal: failed to reclaim old alloc\n"
            );
            pools.fatal.store(true, Ordering::Release);
        }
        return Err(ENOMEM);
    }
    Ok(out)
}

/// Point `job` at the grown pool(s) and recompute the strides from the new
/// allocation sizes, `ALIGN_DOWN(size / ctb_rows, 64)` (`phase1_claimed`,
/// hevc_d_h265.c:2208-2214). The Phase 1 write registers (`RPI_PUWBASE`,
/// `RPI_PUWSTRIDE`, …) and the Phase 2 read registers (`RPI_PURBASE`,
/// `RPI_PURSTRIDE`, …) must get the same values, as upstream writes both from
/// one `de->pu_base_vc` / `de->pu_stride` pair (:2220-2223, :2052-2055).
///
/// The caller holds the in-flight queue lock; no MMIO, no sleep.
pub(crate) fn apply_pool_realloc(
    job: &mut crate::job::PigraHevcJob,
    r: &PoolRealloc,
) -> Result<()> {
    if let Some((dma, size)) = r.pu {
        let stride = crate::mirror::pools::pu_coeff_stride(size as usize, job.ctb_height);
        if stride == 0 {
            return Err(EINVAL);
        }
        job.pu_dma = dma;
        job.pu_stride = stride;
        job.phase2_frame.pu_base = dma;
        job.phase2_frame.pu_stride = stride;
    }
    if let Some((dma, size)) = r.coeff {
        let stride = crate::mirror::pools::pu_coeff_stride(size as usize, job.ctb_height);
        if stride == 0 {
            return Err(EINVAL);
        }
        job.coeff_dma = dma;
        job.coeff_stride = stride;
        job.phase2_frame.coeff_base = dma;
        job.phase2_frame.coeff_stride = stride;
    }
    Ok(())
}

/// The checks of `try_ctrl_sps` (hevc_d_h265.c:2411-2484) for the C shim's
/// `pigra_hevc_try_ctrl_sps`. Returns 0 when the SPS passes all of them, else
/// the failing check's `SpsInvalid` discriminant (1..=14, upstream order),
/// which the shim logs before it returns -EINVAL.
///
/// # Safety
/// `sps` is null or points at a live `struct v4l2_ctrl_hevc_sps` for the
/// call duration (the control's `p_new`); `Sps` is its `#[repr(C)]`
/// byte-exact mirror (size/offset asserts in v4l2_hevc.rs).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_validate_sps(sps: *const Sps) -> core::ffi::c_int {
    // SAFETY: caller contract above; null is refused rather than read.
    let Some(sps) = (unsafe { sps.as_ref() }) else {
        return EINVAL.to_errno();
    };
    match crate::mirror::v4l2_hevc::validate_sps(sps) {
        Ok(()) => 0,
        Err(reason) => reason as core::ffi::c_int,
    }
}

/// `try_ctrl_pps` (hevc_d_h265.c:2490-2518) for the C shim's
/// `pigra_hevc_try_ctrl_pps`. 0 = valid, else the `PpsInvalid`
/// discriminant (1..=3, upstream order); -EINVAL on a null `pps`.
///
/// # Safety
/// `pps` is null or points at a live `struct v4l2_ctrl_hevc_pps` for the
/// call duration (the control's `p_new`); `Pps` is its `#[repr(C)]`
/// byte-exact mirror (size/offset asserts in v4l2_hevc.rs).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_validate_pps(pps: *const Pps) -> core::ffi::c_int {
    // SAFETY: caller contract above; null is refused rather than read.
    let Some(pps) = (unsafe { pps.as_ref() }) else {
        return EINVAL.to_errno();
    };
    match crate::mirror::v4l2_hevc::validate_pps(pps) {
        Ok(()) => 0,
        Err(reason) => reason as core::ffi::c_int,
    }
}

/// `try_ctrl_slice_params` (hevc_d_h265.c:2524-2564) for the C shim's
/// `pigra_hevc_try_ctrl_slice_params`, over the control's `new_elems`
/// entries. 0 = valid, else the `SliceInvalid` discriminant (1..=5, upstream
/// order) with the failing slice's index written to `*bad_index`; -EINVAL
/// on a null `slices` with `elems > 0` or a null `bad_index`.
///
/// # Safety
/// `slices` points at `elems` consecutive live `struct
/// v4l2_ctrl_hevc_slice_params` (the dynamic-array control's `p_new`) for
/// the call duration; `SliceParams` is its `#[repr(C)]` byte-exact mirror
/// (size asserts in v4l2_hevc.rs), so the C stride equals the Rust one.
/// `bad_index` is null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_validate_slice_params(
    slices: *const SliceParams,
    elems: u32,
    bad_index: *mut u32,
) -> core::ffi::c_int {
    if bad_index.is_null() || (slices.is_null() && elems != 0) {
        return EINVAL.to_errno();
    }
    let slices: &[SliceParams] = if elems == 0 {
        &[]
    } else {
        // SAFETY: non-null (checked above) and `elems` live entries per the
        // caller contract.
        unsafe { core::slice::from_raw_parts(slices, elems as usize) }
    };
    match crate::mirror::v4l2_hevc::validate_slice_params(slices) {
        Ok(()) => 0,
        Err((i, reason)) => {
            // SAFETY: `bad_index` non-null (checked above) and writable per
            // the caller contract. `i < elems <= u32::MAX`, so the
            // conversion is lossless.
            unsafe { bad_index.write(i as u32) };
            reason as core::ffi::c_int
        }
    }
}

/// STREAMON(OUTPUT), `hevc_d_start_streaming` (hevc_d_video.c:579-592): take
/// a power reference, check the C-allocated stream pools against the mirror's
/// formulas, build this stream's [`StreamPools`] and hand it to C through
/// `*out_stream`. On any failure the reference is given back (upstream
/// `fail_pm_put`, :591-592) and `*out_stream` is left untouched.
///
/// # Safety
/// `desc` points at a live `struct pigra_hevc_stream_desc` for the call
/// duration (C caller owns it on its stack). `bufs` is the caller ctx's
/// `struct pigra_hevc_stream_bufs *`, alive until it passes the returned
/// handle to `pigra_hevc_rs_h265_stop` (and beyond, if that leaks it).
/// `out_stream` is a writable pointer slot.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_h265_start(
    _ctx: *mut core::ffi::c_void,
    bufs: *mut core::ffi::c_void,
    desc: *const StreamDesc,
    out_stream: *mut *mut core::ffi::c_void,
) -> core::ffi::c_int {
    if desc.is_null() || bufs.is_null() || out_stream.is_null() {
        return EINVAL.to_errno();
    }
    if let Err(e) = crate::power::stream_get() {
        return e.to_errno();
    }
    // SAFETY: caller contract above, `desc` is live for the call.
    let d: &StreamDesc = unsafe { &*desc };
    let ret = (|| -> Result<()> {
        // The C shim clamps S_FMT to PIGRA_HEVC_MAX_*; the same limits are
        // checked here again before they size anything.
        if d.width == 0
            || d.height == 0
            || d.width > crate::format::HEVC_MAX_WIDTH
            || d.height > crate::format::HEVC_MAX_HEIGHT
        {
            reject_warn!(
                "pigra_hevc: STREAMON {}x{} outside 1x1..{}x{}\n",
                d.width,
                d.height,
                crate::format::HEVC_MAX_WIDTH,
                crate::format::HEVC_MAX_HEIGHT,
            );
            return Err(EINVAL);
        }
        // The C shim has its own copy of the size formulas
        // (hevc_d_h265.c:2356-2357, :345-347). A pool smaller than the mirror's
        // formula asks for would be overrun by the hardware.
        let wxh = (d.width as usize) * (d.height as usize);
        if (d.pu_size as usize) < crate::mirror::pools::pu_size(wxh)
            || (d.coeff_size as usize) < crate::mirror::pools::coeff_size(wxh)
            || (d.colmv_slot_size as usize)
                < crate::mirror::pools::colmv_picsize(d.width, d.height)
        {
            reject_warn!(
                "pigra_hevc: STREAMON pools too small for {}x{}: pu {} < {}, coeff {} < {}, colmv {} < {}\n",
                d.width,
                d.height,
                d.pu_size,
                crate::mirror::pools::pu_size(wxh),
                d.coeff_size,
                crate::mirror::pools::coeff_size(wxh),
                d.colmv_slot_size,
                crate::mirror::pools::colmv_picsize(d.width, d.height),
            );
            return Err(EINVAL);
        }
        for i in 0..HEVC_P2BUF_COUNT {
            if d.pu_dma[i] == 0 || d.coeff_dma[i] == 0 {
                reject_warn!(
                    "pigra_hevc: STREAMON slot {} unallocated (pu={:#x} coeff={:#x})\n",
                    i,
                    d.pu_dma[i],
                    d.coeff_dma[i],
                );
                return Err(EINVAL);
            }
        }
        // Every colmv slot starts unbound and unallocated (`aux_q_init`,
        // hevc_d_h265.c:448-452, called at :2375).
        let mut colmv: KVec<ColmvSlot> =
            KVec::with_capacity(HEVC_COLMV_POOL_SIZE, GFP_KERNEL)?;
        for _ in 0..HEVC_COLMV_POOL_SIZE {
            colmv.push(
                ColmvSlot {
                    dma: AtomicU64::new(0),
                    bound_to_index: AtomicI32::new(HEVC_COLMV_SLOT_FREE),
                    refcount: AtomicU32::new(0),
                },
                GFP_KERNEL,
            )?;
        }
        // `dec_env_init` (hevc_d_h265.c:1473-1503, called at :2351-2354) gives
        // every `dec_env` a command buffer of `CMD_BUFFER_SIZE_INIT` entries;
        // `prepare_job` grows them on demand (`cmds_check_space`). The C side
        // owns the memory (freed with the stream pools, or on this function's
        // error path by the caller's `pigra_hevc_stream_bufs_free`).
        use crate::pigra_regs::argon::phase1::CMD_BUFFER_SIZE_INIT;
        let cmd: [CmdSlot; HEVC_DEC_ENV_COUNT] = core::array::from_fn(|_| CmdSlot {
            cpu: AtomicPtr::new(core::ptr::null_mut()),
            dma: AtomicU64::new(0),
            max: AtomicUsize::new(0),
        });
        for (i, slot) in cmd.iter().enumerate() {
            let mut cpu: *mut core::ffi::c_void = core::ptr::null_mut();
            let mut dma: u64 = 0;
            // SAFETY: `bufs` is the caller's live, not yet published C pool
            // set; `i < HEVC_DEC_ENV_COUNT == PIGRA_HEVC_DEC_ENV_COUNT`;
            // out pointers are live stack slots. Process context
            // (STREAMON), may sleep.
            let rc = unsafe {
                crate::v4l2::pigra_hevc_c_cmd_realloc(
                    bufs,
                    i as core::ffi::c_uint,
                    (CMD_BUFFER_SIZE_INIT * core::mem::size_of::<u64>()) as u64,
                    &mut cpu,
                    &mut dma,
                )
            };
            if rc != 0 || cpu.is_null() || dma == 0 {
                // Upstream's text, hevc_d_h265.c:2352.
                reject_warn!("pigra_hevc: Failed to allocate decode envs (cmd buffer {} rc {})\n", i, rc);
                return Err(ENOMEM);
            }
            slot.cpu.store(cpu.cast::<u8>(), Ordering::Release);
            slot.dma.store(dma, Ordering::Release);
            slot.max.store(CMD_BUFFER_SIZE_INIT, Ordering::Release);
        }
        // Every PU/Coeff slot starts at the stream-derived size the C shim
        // allocated (hevc_d_h265.c:2356-2374); `pool_realloc_exhausted` grows
        // them one by one. `fatal` starts clear (`ctx->fatal_err = 0`, :2342).
        let pools = KBox::new(
            StreamPools {
                bufs,
                width: d.width,
                height: d.height,
                fatal: core::sync::atomic::AtomicBool::new(false),
                pu_dma: core::array::from_fn(|i| AtomicU64::new(d.pu_dma[i])),
                coeff_dma: core::array::from_fn(|i| AtomicU64::new(d.coeff_dma[i])),
                pu_size: core::array::from_fn(|_| AtomicU64::new(d.pu_size)),
                coeff_size: core::array::from_fn(|_| AtomicU64::new(d.coeff_size)),
                pu_size_max: AtomicU64::new(0),
                coeff_size_max: AtomicU64::new(0),
                colmv_stride: AtomicU32::new(0),
                colmv,
                // Upstream's zeroed `ctx->state` (hevc_d_h265.c:2345): no DPB
                // or frame references yet.
                ref_aux: core::array::from_fn(|_| AtomicI32::new(HEVC_COLMV_NO_REF)),
                frame_aux: AtomicI32::new(HEVC_COLMV_NO_REF),
                cmd,
                jobs: AtomicU32::new(0),
            },
            GFP_KERNEL,
        )?;
        // SAFETY: caller contract, `out_stream` is a writable slot. The
        // handle is reclaimed by `pigra_hevc_rs_h265_stop` (KBox::from_raw).
        unsafe { *out_stream = KBox::into_raw(pools).cast::<core::ffi::c_void>() };
        Ok(())
    })();
    match ret {
        Ok(()) => {
            crate::power::stream_started();
            0
        }
        Err(e) => {
            crate::power::stream_failed();
            e.to_errno()
        }
    }
}

/// Poll period of the in-flight drains (STREAMOFF, unbound STREAMOFF, the
/// unbind's own drain), ms.
pub(crate) const DRAIN_POLL_MS: i64 = 1;

/// Bound of a drain in polls of [`DRAIN_POLL_MS`], 2.5 s. It must exceed the
/// 2 s of HEVC_WATCHDOG_TIMEOUT_MS: a wedged head is cleared by the watchdog,
/// which empties the whole queue, and a shorter drain would leak the pools
/// right before that. The unbind (`driver::unbind_teardown`) uses the same
/// bound for the same reason.
pub(crate) const STOP_DRAIN_MAX_ITERS: u32 = 2500;

/// Bound of [`pigra_hevc_rs_h265_stop_unbound`] in polls of
/// [`DRAIN_POLL_MS`], three times [`STOP_DRAIN_MAX_ITERS`]: the unbind may
/// first wait out a live STREAMOFF's drain (one), then runs its own drain
/// (one) before it completes the leftovers with ERROR; the third is margin,
/// so a close racing the unbind frees its pools instead of leaking them.
const UNBOUND_STOP_DRAIN_MAX_ITERS: u32 = 3 * STOP_DRAIN_MAX_ITERS;

/// Wait at stop_streaming until this stream has no job in flight: upstream's
/// `hevc_d_h265_sync` (hevc_d_h265.c:2292-2301, an unbounded wait) as a
/// bounded 1 ms poll ([`STOP_DRAIN_MAX_ITERS`]).
///
/// C entry point from `pigra_hevc_stop_streaming` (v4l2_shim.c). Returns 0
/// when no job of `ctx` is left (the stream handle is freed; C may dma_free
/// the pools) or -EBUSY on timeout (the handle is leaked, and C must leak the
/// pools too, as the hardware may still write to them). It waits for the jobs
/// of this ctx only. Upstream's wait is finite for the same reason: it queues
/// behind the jobs already claimed. Waiting for an empty device queue would
/// never finish while a second decoder keeps it busy.
///
/// Order: drain, then drop the handle, then the stream's power reference
/// (hevc_d_video.c:605-606). A timed-out drain keeps the reference: the
/// decoder may still be on this stream's job.
///
/// # Safety
///
/// `ctx` is compared by address only, never dereferenced. `stream` is the
/// handle `pigra_hevc_rs_h265_start` returned for this ctx (or null), not
/// used again by the caller after this call. Call only from
/// `pigra_hevc_stop_streaming` on the OUTPUT queue (v4l2_shim.c), in
/// process context with no `device_run` of this ctx able to start
/// concurrently (vb2 guarantees that: streamoff has already cancelled the
/// ctx's m2m job). The drain loop calls `fsleep`, so this must not run from
/// IRQ or atomic context.
///
/// On -EBUSY the Argon may still be writing to the stream pools by DMA, and
/// the caller must leak them: freeing them would corrupt memory silently.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_hevc_rs_h265_stop(
    ctx: *mut core::ffi::c_void,
    stream: *mut core::ffi::c_void,
) -> core::ffi::c_int {
    // A job popped from the queue but not yet dropped still gives its
    // colmv references back to the stream (`Drop for PigraHevcJob`), so
    // "drained" also waits for the stream's live-job count to reach 0.
    // SAFETY: `stream` is this ctx's live handle or null (caller contract).
    let pools_ref: Option<&StreamPools> = unsafe { stream.cast::<StreamPools>().as_ref() };
    let no_live_jobs = || pools_ref.map_or(true, |p| p.jobs.load(Ordering::Acquire) == 0);
    let mut drained = true;
    let queue_raw = IN_FLIGHT_QUEUE.load(Ordering::Acquire);
    if !queue_raw.is_null() {
        // SAFETY: the lifetime rules on `HEVC_DEVRES` — the C shim calls
        // this only inside the live gate; a bind already gone takes
        // `pigra_hevc_rs_h265_stop_unbound` instead.
        let queue = unsafe { &*queue_raw };
        drained = false;
        for _ in 0..STOP_DRAIN_MAX_ITERS {
            {
                let guard = queue.lock();
                if !guard.iter().any(|job| job.ctx_ptr == ctx) && no_live_jobs() {
                    drained = true;
                    break;
                }
            }
            kernel::time::delay::fsleep(kernel::time::Delta::from_millis(DRAIN_POLL_MS));
        }
    }

    if drained && !stream.is_null() {
        // SAFETY: produced by `KBox::into_raw` in `pigra_hevc_rs_h265_start`;
        // no job references it any more (drained: none queued, `jobs` == 0),
        // no `device_run` of this ctx can run (caller contract), and C drops
        // its copy.
        let pools = unsafe { KBox::from_raw(stream.cast::<StreamPools>()) };
        // `allocated`: colmv buffers of this stream, 0 without
        // sps_temporal_mvp_enabled_flag. `referenced`: slots still in use,
        // which are the stream state's own DPB and last-frame references
        // (upstream `dec_state_delete` drops them next, hevc_d_h265.c:
        // 2255-2257), so at most DPB_ENTRIES_NUM_MAX + 1; `allocated` stays
        // near that bound too, whatever the CAPTURE buffer count.
        // The rest is device-wide since insmod: the watchdog counters
        // (`watchdog_timeout` is 0 on a clean run), the stall knob as
        // `<every>/<stalls taken>` (`HEVC_ABLATE_IRQ_STALL_EVERY`, `0/0` when
        // off), and `spurious`: hard IRQs with no ICTRL event (upstream's
        // IRQ_NONE) plus threaded events with no job in the matching phase.
        pr_verbose!(
            "pigra-hevc: stream {}x{} stopped: colmv slots allocated={} referenced={} watchdog_timeout={} watchdog_waited={} watchdog_deferred={} stall={}/{} spurious={}\n",
            pools.width,
            pools.height,
            pools.colmv_allocated(),
            pools.colmv_referenced(),
            HEVC_WATCHDOG_FIRED.load(Ordering::Relaxed),
            HEVC_WATCHDOG_WAITED.load(Ordering::Relaxed),
            HEVC_WATCHDOG_DEFERRED.load(Ordering::Relaxed),
            crate::irq::HEVC_ABLATE_IRQ_STALL_EVERY,
            crate::irq::HEVC_ABLATE_IRQ_STALLS.load(Ordering::Relaxed),
            crate::irq::SPURIOUS_COUNT.load(Ordering::Relaxed),
        );
        drop(pools);
    }

    crate::power::stream_stopped(drained);

    if drained { 0 } else { EBUSY.to_errno() }
}

/// STREAMOFF (or the close) of a stream whose bind is gone: the C shim's
/// liveness gate refused `pigra_hevc_rs_h265_stop`. The unbind
/// (`driver::unbind_teardown`) returned the stream's power reference and
/// completes every job still queued, so this only waits for the stream's own
/// jobs to be gone (`StreamPools::jobs`, lowered as the last access of a job's
/// drop, after its completion) and frees the handle. It touches no module
/// static and no runtime PM: they are freed, or already the next bind's.
/// Returns 0 (handle freed; C may free the pools) or -EBUSY (handle leaked; C
/// must leak the pools, as for [`pigra_hevc_rs_h265_stop`]).
///
/// # Safety
///
/// `stream` is the handle `pigra_hevc_rs_h265_start` returned for the
/// caller's ctx (or null), not used again by the caller after this call.
/// Call only from `pigra_hevc_stop_streaming` on the OUTPUT queue, in
/// process context (the wait calls `fsleep`), with no `device_run` of this
/// ctx able to start concurrently (streamoff has cancelled its m2m job).
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_hevc_rs_h265_stop_unbound(
    stream: *mut core::ffi::c_void,
) -> core::ffi::c_int {
    // SAFETY: caller contract, this ctx's live handle or null.
    let Some(pools) = (unsafe { stream.cast::<StreamPools>().as_ref() }) else {
        return 0;
    };
    for _ in 0..UNBOUND_STOP_DRAIN_MAX_ITERS {
        if pools.jobs.load(Ordering::Acquire) == 0 {
            // SAFETY: produced by `KBox::into_raw` in
            // `pigra_hevc_rs_h265_start`; no job references it any more
            // (`jobs` == 0 and no `device_run` of this ctx can build one,
            // caller contract), and C drops its copy.
            drop(unsafe { KBox::from_raw(stream.cast::<StreamPools>()) });
            return 0;
        }
        kernel::time::delay::fsleep(kernel::time::Delta::from_millis(DRAIN_POLL_MS));
    }
    pr_err!(
        "pigra_hevc: STREAMOFF after unbind: {} job(s) of the stream still live after {} ms\n",
        pools.jobs.load(Ordering::Acquire),
        i64::from(UNBOUND_STOP_DRAIN_MAX_ITERS) * DRAIN_POLL_MS,
    );
    EBUSY.to_errno()
}

/// Watchdog expiry, called by the C work item `pigra_hevc_watchdog_fn`. After
/// `cedrus_watchdog` (cedrus_hw.c:170-186), adapted to the in-flight queue:
/// whoever pops a job completes it, so the race with the IRQ thread needs no
/// token from `cancel_delayed_work` (cedrus_hw.c:138-143). The loser finds an
/// empty queue or a young head and does nothing.
///
/// Deviation DEV-71: upstream has no decode timeout, and a wedged Argon leaves
/// STREAMOFF in the `wait_event` of `hevc_d_h265_sync` forever
/// (hevc_d_h265.c:2292-2301). The recovery here is the register setup alone:
/// the node has neither a reset line nor a power domain
/// (bcm2712-ds.dtsi:91-103) and its clock is critical (see [`HEVC_CLK`]).
///
/// It holds the in-flight queue mutex from the head check to its last
/// completion, and everyone else reaches jobs only through the same mutex. A
/// busy queue (`try_lock` miss) is counted in `HEVC_WATCHDOG_WAITED`, a kill
/// in `HEVC_WATCHDOG_FIRED`. It may get the mutex only after the IRQ thread
/// has slept under it and re-armed the Argon, so it judges the Argon's last
/// trigger (`HEVC_LAST_ARM_NS`) as well as the head's age; a kill deferred for
/// that is counted in `HEVC_WATCHDOG_DEFERRED`.
///
/// # Safety
///
/// No arguments and only module statics are read; the contract is context
/// and lifetime. Call only from the `pigra_hevc_watchdog_fn` work item
/// (v4l2_shim.c), process context on `system_wq`: what it calls under the
/// queue mutex sleeps (`media_request_manual_complete` on a final request
/// put). Never from IRQ context.
///
/// `IN_FLIGHT_QUEUE` must be null or name the live queue. The unbind
/// (`driver::unbind_teardown`) drains it before `dev_unbind`'s
/// `cancel_delayed_work_sync` and it is freed later (`_statics`), so a late
/// expiry sees it empty; `watchdog_ready` keeps schedule/cancel inside the
/// dev_alloc..dev_unbind bracket. Arming this work from outside it reopens a
/// use-after-free on the queue.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_hevc_rs_watchdog_expired() {
    let queue_raw = IN_FLIGHT_QUEUE.load(Ordering::Acquire);
    if queue_raw.is_null() {
        // Not expected: the queue is published before /dev/video<N> exists
        // and freed only after dev_unbind's cancel_delayed_work_sync has
        // waited out this expiry. At teardown an expiry finds the queue empty,
        // not null.
        return;
    }
    // SAFETY: the lifetime rules on `HEVC_DEVRES` — the final expiry is
    // serialised against the free by `pigra_hevc_dev_unbind`'s
    // cancel_delayed_work_sync, which precedes `release_statics`.
    let queue: &InFlightQueue = unsafe { &*queue_raw };

    // Held until this function returns: across the pop, the drain, the Argon
    // re-init, the cursor resync and every completion below.
    // (a) The IRQ thread runs each event under this same lock and reaches
    // jobs only through it, so it cannot be using a job popped here.
    // (b) `device_run` can start meanwhile (an early `job_finish` may already
    // have released the m2m core); it waits at this lock instead of arming
    // Phase 1 on an Argon that is being set up again, or losing its first
    // ACTIVE1 to the cursor resync. Everything below may sleep, which a mutex
    // allows; the `try_access` RCU sections inside it wrap MMIO only.
    let mut guard = match queue.try_lock() {
        Some(g) => g,
        None => {
            HEVC_WATCHDOG_WAITED.fetch_add(1, Ordering::Relaxed);
            queue.lock()
        }
    };

    // Pop the head only if it has exceeded the budget. A young head means
    // this expiry is stale (it raced a completion and a new arm): schedule
    // the remainder instead.
    // And only once the Argon has gone as long without a trigger
    // (`HEVC_LAST_ARM_NS`), so the setup below never lands on an engine
    // started within the budget. A wedge stops the triggers within the
    // pipeline depth, so it is still killed. A head that aged while the IRQ
    // thread slept under this mutex (a realloc) and then re-armed the Argon
    // is not: that Phase 1 would be cut in the middle of its DMA.
    let (popped, remaining_ms) = {
        if guard.is_empty() {
            (None, 0)
        } else {
            let elapsed_ms = guard[0].armed_at.elapsed().as_millis();
            // SAFETY: no arguments; reads the monotonic clock.
            let now_ns = unsafe { crate::v4l2::pigra_hevc_ktime_ns() };
            let idle_ns = now_ns.saturating_sub(HEVC_LAST_ARM_NS.load(Ordering::Acquire));
            // `ktime_get_ns` values never exceed KTIME_MAX = i64::MAX.
            let idle_ms =
                kernel::time::Delta::from_nanos(idle_ns.min(i64::MAX as u64) as i64).as_millis();
            let quiet_ms = elapsed_ms.min(idle_ms);
            if quiet_ms >= HEVC_WATCHDOG_TIMEOUT_MS {
                // The head's existence was just checked under the lock.
                (guard.remove(0).ok(), 0)
            } else {
                if elapsed_ms >= HEVC_WATCHDOG_TIMEOUT_MS {
                    HEVC_WATCHDOG_DEFERRED.fetch_add(1, Ordering::Relaxed);
                }
                // The earliest instant at which both clocks can reach the
                // budget, absent a new trigger.
                (None, HEVC_WATCHDOG_TIMEOUT_MS - quiet_ms)
            }
        }
    };

    // The setup below invalidates every in-flight job, not just the wedged
    // head. Take the rest out of the queue now; each is completed with ERROR
    // after the head, in FIFO order.
    //
    // A fixed array and not a `KVec`: a failed push would drop the job, which
    // then never reaches `v4l2_m2m_buf_done`, and userspace would block in
    // DQBUF forever. The queue holds at most HEVC_PIPELINE_DEPTH + 1 jobs (the
    // next `job_finish` is withheld above that, see `arm_async_inner`) and the
    // head is already out, so the rest fits; if it ever does not,
    // `left_queued` schedules the watchdog again for the remainder.
    let mut drained: [Option<KBox<crate::job::PigraHevcJob>>; HEVC_PIPELINE_DEPTH] =
        [const { None }; HEVC_PIPELINE_DEPTH];
    let mut left_queued = 0usize;
    if popped.is_some() {
        for slot in drained.iter_mut() {
            if guard.is_empty() {
                break;
            }
            match guard.remove(0) {
                Ok(j) => *slot = Some(j),
                // Head existence was just checked under this lock.
                Err(_) => break,
            }
        }
        left_queued = guard.len();
    }

    let Some(job) = popped else {
        if remaining_ms > 0 {
            // Stale expiry while a younger job is in flight: schedule the
            // remainder (no-op if that job's own watchdog is pending).
            // SAFETY: C helper is ready-gated + sleep-free.
            unsafe {
                crate::v4l2::pigra_hevc_c_watchdog_schedule(
                    remaining_ms as core::ffi::c_uint,
                )
            };
        }
        return;
    };
    HEVC_WATCHDOG_FIRED.fetch_add(1, Ordering::Relaxed);
    // Nothing below stops the decoder, so from here on it may outlive every
    // stream: keep it powered until a later job proves it idle.
    crate::power::job_timed_out();

    // ── register setup before completion ────────────────────────────────
    // The completions below let the m2m core arm the next frame, so the Argon
    // is set up again first: no late IRQ of the wedged job may be taken for
    // the next one's. cedrus resets the block here (cedrus_hw.c:183); the
    // BCM2712 HEVC node has neither a reset line nor a power domain
    // (bcm2712-ds.dtsi:91-103), and its clock is critical, so disabling it
    // does not gate it (see [`HEVC_CLK`]). What is left is upstream's register
    // setup (hevc_d_hw.c:399-409 RPI_VERSION check, :349-352 ACTIVE1/2 IRQ
    // enable and pending-interrupt ack). It re-arms the interrupt controller
    // and is not a reset of the decode engine; whether it recovers a real
    // wedge is unmeasured (deviation DEV-71). The IOMMU has its own driver and
    // needs nothing here.
    let hevc_raw = HEVC_DEVRES.load(Ordering::Acquire);
    if !hevc_raw.is_null() {
        // SAFETY: the watchdog's lifetime rule on `HEVC_DEVRES` (disarmed
        // before `release_statics`), as the queue deref above.
        let devres: &Arc<HevcDevres> = unsafe { &*hevc_raw };
        let dev = devres.device();
        dev_err!(
            dev,
            "pigra_hevc: watchdog — job timed out (state={}, budget {} ms); re-running hw_setup, completing ERROR\n",
            job.state.load(Ordering::Acquire),
            HEVC_WATCHDOG_TIMEOUT_MS,
        );

        let intc_raw = INTC_DEVRES.load(Ordering::Acquire);
        match (
            devres.try_access(),
            // SAFETY: published and withdrawn together with HEVC_DEVRES.
            (!intc_raw.is_null()).then(|| unsafe { &*intc_raw }),
        ) {
            (Some(hevc_acc), Some(intc)) => match intc.try_access() {
                Some(intc_acc) => {
                    let hevc_bank = KernelBank::new(&*hevc_acc);
                    let intc_bank = KernelBank::new(&*intc_acc);
                    if crate::mirror::probe::check_version(&hevc_bank).is_ok() {
                        crate::mirror::probe::enable_irqs(&intc_bank);
                    } else {
                        dev_err!(dev, "pigra_hevc: watchdog hw_setup re-init failed\n");
                    }
                }
                None => {
                    dev_err!(dev, "pigra_hevc: watchdog INTC bank inaccessible\n");
                }
            },
            _ => {
                dev_err!(dev, "pigra_hevc: watchdog MMIO banks inaccessible\n");
            }
        }
    }

    // ── resync IRQ event cursors ─────────────────────────────────────────
    // An ACTIVE1/ACTIVE2 the wedged job latched before the setup must not be
    // taken for the next job's. This runs after the pending-interrupt ack, so
    // no further stale event can latch, and under the queue lock, so no
    // `device_run` can have armed a job whose own ACTIVE1 this store would
    // swallow; the IRQ thread reads the cursors only after it.
    crate::irq::ACTIVE1_CONSUMED.store(
        crate::irq::ACTIVE1_SEQ.load(Ordering::Acquire),
        Ordering::Release,
    );
    crate::irq::ACTIVE2_CONSUMED.store(
        crate::irq::ACTIVE2_SEQ.load(Ordering::Acquire),
        Ordering::Release,
    );

    // ── complete with ERROR ──────────────────────────────────────────────
    // Without it DQBUF, and with it stop_streaming's
    // vb2_wait_for_all_buffers, the close of the fd and rmmod would wait
    // forever.
    // SAFETY: C handles stashed at submit; this expiry owns the popped job.
    // The helpers may sleep: only the queue mutex is held.
    unsafe { complete_job_error(&job) };

    // The jobs behind it, in FIFO order.
    // SAFETY: as for the head; the pointers stashed at submit are live until
    // the finish inside the helper releases the m2m job.
    for j in drained.iter().flatten() {
        unsafe { complete_job_error(j) };
    }

    // The drain array could not hold the whole queue, which must not happen.
    // Schedule the watchdog again, so that the next expiry completes the
    // remainder and userspace does not stay in DQBUF.
    if left_queued != 0 {
        let hevc_raw = HEVC_DEVRES.load(Ordering::Acquire);
        if !hevc_raw.is_null() {
            // SAFETY: as the deref at the reset above.
            let devres: &Arc<HevcDevres> = unsafe { &*hevc_raw };
            let dev = devres.device();
            dev_err!(
                dev,
                "pigra_hevc: watchdog drain overflow - {} job(s) left queued, re-arming\n",
                left_queued,
            );
        }
        // SAFETY: C helper is ready-gated + sleep-free.
        unsafe {
            crate::v4l2::pigra_hevc_c_watchdog_schedule(
                HEVC_WATCHDOG_TIMEOUT_MS as core::ffi::c_uint,
            )
        };
    }
}

/// Complete one job with ERROR, as the `fail:` leg of `hevc_d_device_run`
/// does (hevc_d_h265.c:2616-2621): `v4l2_m2m_buf_done(...,
/// VB2_BUF_STATE_ERROR)` for the buffers not returned yet,
/// `media_request_manual_complete`, then `v4l2_m2m_job_finish`. For every job
/// the watchdog takes out of `IN_FLIGHT_QUEUE`, and for those the unbind's
/// drain did not see completed (`driver::unbind_teardown`): a job dropped
/// without it hangs DQBUF forever.
///
/// A job that has not completed Phase 1 (`PREPARED`, `AWAITING_P1`,
/// `P1_ERRORED`) still owns both buffers. Once Phase 1 completed (`P1_DONE`,
/// `AWAITING_P2`) the IRQ thread has returned the src with DONE, and touching
/// `src_vb_ptr` again would be a use after free: only the dst is left. The
/// same split is `src_still_ours` in irq.rs. A src left out here would make
/// `media_request_manual_complete` WARN and leave the request uncompleted
/// (mc-request.c:528).
///
/// # Safety
/// `job`'s C handles (`src_vb_ptr`, `dst_vb_ptr`, `src_req`, `ctx_ptr`) must
/// still be live, i.e. the caller owns the job (popped from the queue and
/// not yet completed). The helpers may sleep: the watchdog and the unbind
/// call this under the queue mutex, never under a spinlock or an RCU section.
pub(crate) unsafe fn complete_job_error(job: &crate::job::PigraHevcJob) {
    let st = job.state.load(Ordering::Acquire);
    unsafe {
        if st == crate::job::JOB_STATE_PREPARED
            || st == crate::job::JOB_STATE_AWAITING_P1
            || st == crate::job::JOB_STATE_P1_ERRORED
        {
            crate::v4l2::pigra_hevc_c_buf_done(
                job.src_vb_ptr,
                crate::v4l2::VB2_BUF_STATE_ERROR,
            );
        }
        crate::v4l2::pigra_hevc_c_buf_done(job.dst_vb_ptr, crate::v4l2::VB2_BUF_STATE_ERROR);
        crate::v4l2::pigra_hevc_c_media_request_complete(job.src_req);
    }
    try_issue_finish(job);
}
