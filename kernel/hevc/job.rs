// SPDX-License-Identifier: GPL-2.0
//! State of one decode job, upstream's `struct hevc_d_dec_env`.
//!
//! `device_run` builds it and pushes the `KBox` into
//! `submit::IN_FLIGHT_QUEUE`. Every later step (the Phase 1 arm, the IRQ
//! thread's Phase 2 arm and completion, the watchdog, teardown) reaches it
//! only under that queue's mutex, until one of them removes it.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64};

use crate::mirror::phase2_frame::Phase2Frame;

pub(crate) const JOB_STATE_AWAITING_P1: u32 = 0;
pub(crate) const JOB_STATE_AWAITING_P2: u32 = 1;
// A finished job leaves the queue, so there is no state for it; 2 is unused.
/// Queued, but not yet handed to the hardware: another job is in Phase 1.
pub(crate) const JOB_STATE_PREPARED: u32 = 3;
/// Phase 1 completed, Phase 2 not armed yet (`JobPhase::P1Done` of the
/// mirror crate's `pipeline` state machine).
pub(crate) const JOB_STATE_P1_DONE: u32 = 4;
/// Phase 1 failed: `phase1_check` returned an error, the pool realloc or the
/// re-arm failed or ran out of retries
/// (`submit::HEVC_P1_REALLOC_MAX_RETRIES`), or the arm itself failed. Or the
/// frame was refused before Phase 1 and waits behind older ones
/// (`submit::pigra_hevc_rs_queue_refused`), upstream's
/// `HEVC_D_DECODE_ERROR_DONE`. An exhausted pool alone does not lead here: it is grown and Phase 1 re-run
/// (`ReallocRerunP1`). `JobPhase::P1Errored` of the state machine, whose
/// `PopCompleteError` completes the job at the head of the queue.
pub(crate) const JOB_STATE_P1_ERRORED: u32 = 5;

pub(crate) struct PigraHevcJob {
    /// `struct pigra_hevc_ctx *`, the m2m ctx that scheduled this decode.
    pub(crate) ctx_ptr: *mut c_void,
    /// `struct vb2_v4l2_buffer *`, the OUTPUT (bitstream) buffer.
    pub(crate) src_vb_ptr: *mut c_void,
    /// `struct vb2_v4l2_buffer *`, the CAPTURE (picture) buffer.
    pub(crate) dst_vb_ptr: *mut c_void,
    /// `struct media_request *`, the request with the control payload.
    pub(crate) src_req: *mut c_void,

    /// DMA address of the command buffer `cmd_idx` of the job's stream
    /// (`StreamPools::cmd`, upstream `de->cmd`, hevc_d_h265.c:163).
    pub(crate) cmd_dma: u64,
    /// Which of the stream's `HEVC_DEC_ENV_COUNT` command buffers this job
    /// holds while queued (`prepare_job` skips those held by queued jobs, as
    /// upstream's `dec_env` free list does). `submit::HEVC_NO_SLOT` in a
    /// refused job.
    pub(crate) cmd_idx: u8,
    /// Number of command list entries (`RPI_CFNUM`).
    pub(crate) cmd_len: u32,

    /// PU buffer DMA address, `StreamPools::pu_dma[p2buf_idx]`.
    pub(crate) pu_dma: u64,
    /// PU stride in bytes, `RPI_PUWSTRIDE` after `vc_len`.
    pub(crate) pu_stride: u32,
    /// Coeff buffer DMA address, `StreamPools::coeff_dma[p2buf_idx]`.
    pub(crate) coeff_dma: u64,
    /// Coeff stride in bytes, `RPI_COEFFWSTRIDE` after `vc_len`.
    pub(crate) coeff_stride: u32,

    /// PU/Coeff slot (upstream `ctx->p2idx` at arm time),
    /// `0..HEVC_P2BUF_COUNT`. `prepare_job` takes the first slot no queued job
    /// of the stream holds, and the job holds it while queued. When Phase 1
    /// runs out of space, this slot is the one that grows.
    /// `submit::HEVC_NO_SLOT` in a refused job.
    pub(crate) p2buf_idx: u8,
    /// The stream whose pools `p2buf_idx` and `cmd_idx` index. Valid for the
    /// job's whole life: the job counts itself in `StreamPools::jobs` until
    /// its `Drop`, and `pigra_hevc_rs_h265_stop` frees the stream only at 0
    /// (and leaks it otherwise). Null only in a refused job of a ctx without
    /// a stream.
    pub(crate) stream: *const crate::submit::StreamPools,

    /// Phase 2 register values for `program_phase2_frame`.
    pub(crate) phase2_frame: Phase2Frame,
    /// Frame height in CTBs, `RPI_NUMROWS`.
    pub(crate) ctb_height: u32,

    /// Luma DMA addresses of the DPB entries, filled by `arm_async_inner`
    /// through `pigra_hevc_c_resolve_dpb` (hevc_d_h265.c:1899-1934). 0 for an
    /// entry beyond `dec.num_active_dpb_entries` or not found by its
    /// timestamp; `Phase2Frame.ref_addrs[]` then keeps the current frame's own
    /// addresses for it.
    pub(crate) dpb_y_dma: [u64; 16],
    /// Chroma DMA addresses of the DPB entries, as `dpb_y_dma`.
    pub(crate) dpb_uv_dma: [u64; 16],
    /// `capture::OutLayout::chroma_off` of the frame's CAPTURE format:
    /// `Some(dst.height * 128)` for the single-plane NV12_*, whose references'
    /// chroma `arm_async_inner` derives as luma + offset
    /// (hevc_d_h265.c:1931-1933); `None` = plane 1 (:1927-1930).
    pub(crate) chroma_off: Option<u32>,

    /// DMA addresses of the DPB entries' colmv (collocated MV) buffers, same
    /// index as `dpb_y_dma`. 0 when the entry is inactive or not found, or
    /// when its CAPTURE buffer has no colmv slot. Phase 2 reads the one at
    /// `dpbno_col`.
    pub(crate) dpb_colmv_dma: [u64; 16],
    /// DMA address of this frame's own colmv buffer, the stream's slot bound
    /// to the CAPTURE buffer being decoded (`StreamPools::aux_q_new`),
    /// RPI_MVBASE. 0 exactly when the frame writes no MVs (`mk_aux` false,
    /// hevc_d_h265.c:1945).
    pub(crate) frame_colmv_dma: u64,
    /// `s->mk_aux` of the frame (hevc_d_h265.c:1763-1765): whether
    /// `arm_async_inner` takes a colmv slot for it (`aux_q_new`, :1945).
    pub(crate) mk_aux: bool,
    /// Upstream `de->frame_aux` / `de->col_aux` (hevc_d_h265.c:195-196): the
    /// colmv slots this job holds a reference on (`submit::HEVC_COLMV_NO_REF`
    /// = none), released by `Drop for PigraHevcJob` (submit.rs, upstream
    /// `dec_env_delete`).
    pub(crate) frame_aux: i32,
    pub(crate) col_aux: i32,

    /// DPB index of the collocated picture, upstream `de->dpbno_col` after the
    /// slice loop: the last P/B slice's collocated entry when the frame's
    /// `slice_temporal_mvp` is set (hevc_d_h265.c:801-808), `None` (`~0U`,
    /// :1651) when no P/B slice set it. Its `dpb_colmv_dma` is `RPI_COLBASE`
    /// (:1957-1979).
    pub(crate) dpbno_col: Option<u8>,

    /// When the job was built. The watchdog expiry kills the queue
    /// head only if this is older than `HEVC_WATCHDOG_TIMEOUT_MS`, so a stale
    /// expiry is harmless. The age also counts the time in the queue and any
    /// sleep of the IRQ thread under the queue mutex; that is why the expiry
    /// also waits for the Argon to go a full budget without a trigger
    /// (`submit::HEVC_LAST_ARM_NS`).
    pub(crate) armed_at: kernel::time::Instant<kernel::time::Monotonic>,

    /// The job's pipeline state, one of the `JOB_STATE_*` values above,
    /// stored by the push path, the arms and the IRQ thread under the queue
    /// mutex and read as a `JobPhase` through `irq::snapshot_phases`.
    pub(crate) state: AtomicU32,

    /// Set at the push when the queue has reached `HEVC_PIPELINE_DEPTH`: the
    /// job's `job_finish` then waits for an `IssueDeferredFinish` action.
    /// Otherwise `arm_async_inner` has issued it already and that action does
    /// nothing. The executor swaps this to `false`, so a job is released at
    /// most once.
    pub(crate) finish_deferred: AtomicBool,

    /// Set by the first `submit::try_issue_finish` of the job, through which
    /// every path goes: exactly one `v4l2_m2m_job_finish` per job.
    pub(crate) finish_issued: AtomicBool,

    /// Microseconds from `armed_at` to the arm of Phase 2, for the log. 0
    /// until Phase 1 completes.
    pub(crate) p1_us: AtomicU32,

    /// `de->p1_status` (hevc_d_h265.c:2174, read by `phase1_thread` at :2132
    /// and :2144): the PU/Coeff exhaustion bits `phase1_check` read at the
    /// last ACTIVE1 of this job. They tell `ReallocRerunP1` which pools of the
    /// job's slot to grow. Only the IRQ thread touches it.
    pub(crate) p1_status: AtomicU32,

    /// How many times this job's pools were grown and Phase 1 re-run, bounded
    /// by `submit::HEVC_P1_REALLOC_MAX_RETRIES`.
    pub(crate) p1_realloc_count: AtomicU32,

    /// Monotonic ns at which Phase 1 was armed on the hardware (`arm_p1_job`).
    /// `armed_at` is earlier: it includes the time in the queue.
    pub(crate) hw_armed_ns: AtomicU64,
}

// SAFETY: PigraHevcJob is POD + atomics + raw pointers. The C pointers are
// owned by the kernel (vb2/m2m/media-request hold the lifetime); we only hold
// them for the duration of a single decode. Cross-context sharing goes through
// the in-flight queue only: while queued, a job is reached solely as a borrow
// of the locked `submit::IN_FLIGHT_QUEUE` mutex, by one context at a time (IRQ
// thread, m2m worker, watchdog, teardown); `remove` under that lock moves the
// `KBox` to exactly one owner, the only context that touches the job
// afterwards. `stream` (`StreamPools`) is shared through atomics and outlives
// the job (`StreamPools::jobs`).
unsafe impl Send for PigraHevcJob {}
unsafe impl Sync for PigraHevcJob {}
