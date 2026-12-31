/* SPDX-License-Identifier: GPL-2.0 */
/*
 * V4L2 shim for pigra_hevc: the V4L2, vb2 and media-controller surface in C,
 * which the kernel's Rust bindings do not cover, and the functions the C and
 * the Rust side of the driver call in each other. Same-module linkage only,
 * nothing is exported.
 *
 * Mirrors upstream's registration sequence (hevc_d.c:212-312, 7.4.0):
 *   v4l2_device_register   (hevc_d.c:233)
 *   v4l2_m2m_init          (hevc_d.c:255)
 *   video_register_device  (hevc_d.c:273, type VFL_TYPE_VIDEO, video_nr param)
 */

#ifndef PIGRA_HEVC_V4L2_SHIM_H
#define PIGRA_HEVC_V4L2_SHIM_H

#include <linux/types.h>

struct device;

/* === API === */

/* --- Per-bind device state (struct pigra_hevc_dev) --- */

/* Allocate a bind's state with its embedded v4l2_device registered against
 * `dev` (hevc_d.c:233), arm the module watchdog plumbing and log
 * `bind#N state allocated`; writes the state into `*out_hevc_dev`. Returns 0
 * or a negative errno (nothing left allocated).
 *
 * Lifecycle: refcounted through the v4l2_device.
 * pigra_hevc_dev_unbind drops the bind's own reference at remove, the last
 * close of /dev/videoN the registration's; the last put frees it (and the
 * m2m and media devices) in the shim's v4l2_device release callback. */
int pigra_hevc_dev_alloc(struct device *dev, void **out_hevc_dev);

/* Remove's end of a bind (also every probe rollback once the state exists):
 * disarm the module watchdog, log `bind#N unbound: error_at_unbind=E
 * refused_after_unbind=R clock_holds_dropped=H` and drop the bind's
 * v4l2_device reference. `error_at_unbind` / `clock_holds` are the caller's
 * counts (in-flight jobs it completed with ERROR, streams whose power
 * reference it returned). The caller must not use the state afterwards.
 * Safe with NULL. */
void pigra_hevc_dev_unbind(void *hevc_dev, unsigned int error_at_unbind,
			   unsigned int clock_holds);

/* DMA-mask setup + v4l2_m2m_init + media_device_init. Mirrors hevc_d.c:248-271.
 * Keeps the m2m_dev in the state, initialises the embedded struct
 * media_device (model/bus_info/ops) and points v4l2_dev->mdev at it;
 * pigra_hevc_video_register_device calls media_device_register later.
 * Returns 0 on success, negative errno on failure; what was built before the
 * failure is released with the state (pigra_hevc_dev_unbind). */
int pigra_hevc_m2m_init(void *hevc_dev, struct device *dev);

/* Returns a kzalloc'd struct video_device with the shim's fops, ioctl_ops and
 * release callback set, NULL on OOM. The caller owns the pointer until it
 * passes it to pigra_hevc_video_register_device, which disposes of it on
 * failure; after success the release callback frees it once the device is
 * unregistered and closed. */
void *pigra_hevc_video_device_alloc(void);

/* video_register_device with VFL_TYPE_VIDEO at the `video_nr` module
 * parameter (default 19, hevc_d.c:33-40).
 *   vfd:      from pigra_hevc_video_device_alloc
 *   hevc_dev: from pigra_hevc_dev_alloc; the shim takes v4l2_dev, the lock
 *             (dev_mutex) and the drvdata from it.
 * Makes hevc_dev the liveness gate's live bind first; a failure kills the
 * gate again. Returns 0 on success, negative errno on failure. On failure vfd
 * has been disposed of (kfree'd, or handed to the release callback), so the
 * caller must not touch it again. */
int pigra_hevc_video_register_device(void *vfd, void *hevc_dev);

/* The `debug` module parameter (hevc_d.c:29-31), read for the Rust side. */
int pigra_hevc_c_debug_level(void);

/* Media-controller unregister + video_unregister_device, then the liveness
 * gate's kill: on return no gated call into Rust is running and every later
 * one is refused. Safe to call with NULL. The release callback frees vfd, so
 * the caller must not touch the pointer after this call. */
void pigra_hevc_video_unregister_device(void *vfd);

/* === Rust FFI symbols exported by kernel/hevc/submit.rs ===
 *
 * Called by the C shim's pigra_hevc_device_run / _start_streaming /
 * _stop_streaming hooks. Signatures are declared here so the C compiler can
 * type-check the call sites; symbols are defined Rust-side with
 * `#[no_mangle] extern "C"`.
 */

/* Number of per-CAPTURE-buffer colmv slots of one stream (upstream
 * `ctx->aux_ents[HEVC_D_AUX_ENT_COUNT]`, VB2_MAX_FRAME entries,
 * hevc_d.h:97,144). Buffers are allocated lazily (pigra_hevc_c_colmv_alloc).
 * Must equal HEVC_COLMV_POOL_SIZE in kernel/hevc/submit.rs. */
#define PIGRA_HEVC_COLMV_POOL_SLOTS 32

/* Number of PU/Coeff slots per stream: upstream's HEVC_D_P2BUF_COUNT and its
 * per-ctx `pu_bufs[]` / `coeff_bufs[]` (hevc_d.h:47,134-135). Upstream walks
 * them with p2idx, advanced in phase1_done (hevc_d_h265.c:2115); here
 * prepare_job takes the first slot no queued job holds, so a slot is not
 * reused until its job completes. Must equal HEVC_P2BUF_COUNT in
 * kernel/hevc/submit.rs. */
#define PIGRA_HEVC_P2BUF_COUNT 3

/* Phase 1 command buffers per stream: upstream's
 * `HEVC_D_DEC_ENV_COUNT = HEVC_D_P1BUF_COUNT + HEVC_D_P2BUF_COUNT`
 * (hevc_d.h:42,47,53), one `de->cmd` per `dec_env` (hevc_d_h265.c:163).
 * Must equal HEVC_DEC_ENV_COUNT in kernel/hevc/submit.rs. */
#define PIGRA_HEVC_DEC_ENV_COUNT 6

/* `which` selector of pigra_hevc_c_pool_realloc; must equal
 * PIGRA_HEVC_POOL_{PU,COEFF} in kernel/hevc/v4l2.rs. */
#define PIGRA_HEVC_POOL_PU    0
#define PIGRA_HEVC_POOL_COEFF 1

/* Phase 1 pool-exhausted realloc (mirror of hwbuf_realloc_new,
 * hevc_d_h265.c:71-102, driven from phase1_thread, :2124-2156).
 * Grows one PU/Coeff slot of the stream whose pools are `bufs` (the
 * `struct pigra_hevc_stream_bufs *` handed to pigra_hevc_rs_h265_start)
 * to `new_size`; on alloc failure re-takes the old size. *dma_out /
 * *size_out always report what the slot holds on return (0/0 = nothing
 * left = fatal for the stream). Returns 0 / -ENOMEM / -EINVAL.
 * Sleeps: threaded-IRQ or process context only. */
int pigra_hevc_c_pool_realloc(void *bufs, unsigned int slot,
			      unsigned int which, u64 new_size,
			      u64 *dma_out, u64 *size_out);

/* Allocate colmv slot `slot` of `bufs` at the stream's colmv picture size
 * on its first use (mirror of aux_q_alloc's hwbuf_alloc,
 * hevc_d_h265.c:349-351). Idempotent: an already allocated slot reports its
 * address. *dma_out = DMA address, or 0 on failure. Returns 0 / -ENOMEM /
 * -EINVAL. Sleeps: process context only (m2m device_run). */
int pigra_hevc_c_colmv_alloc(void *bufs, unsigned int slot, u64 *dma_out);

/* Mirror of hwbuf_realloc_copy (hevc_d_h265.c:105-120) on
 * command buffer `slot` of `bufs` (upstream `de->cmd`, :163; attrs 0 as in
 * dec_env_init, :1492-1495): allocate `new_size` bytes, copy the old
 * contents, free the old buffer; a no-op when it already holds `new_size`.
 * An empty slot is simply allocated (the STREAMON-time dec_env_init
 * allocation). On failure the old buffer is kept. *cpu_out / *dma_out
 * report the buffer the slot holds on return. Returns 0 / -ENOMEM /
 * -EINVAL. Sleeps: process context only (STREAMON, m2m device_run). */
int pigra_hevc_c_cmd_realloc(void *bufs, unsigned int slot, u64 new_size,
			     void **cpu_out, u64 *dma_out);

/* STREAMON-time pool descriptor passed from C to Rust. Its layout must match
 * #[repr(C)] struct StreamDesc in kernel/hevc/submit.rs (fixed-width fields
 * only). pu_size / coeff_size are the initial size of every slot, derived from
 * width x height. The colmv buffers are allocated on first use
 * (pigra_hevc_c_colmv_alloc), so only their per-picture size is here. */
struct pigra_hevc_stream_desc {
	__u32 width;
	__u32 height;
	__u64 pu_dma[PIGRA_HEVC_P2BUF_COUNT];
	__u64 pu_size;
	__u64 coeff_dma[PIGRA_HEVC_P2BUF_COUNT];
	__u64 coeff_size;
	__u64 colmv_slot_size;
};
/* Same sum as the const assert next to StreamDesc in submit.rs. */
_Static_assert(sizeof(struct pigra_hevc_stream_desc) ==
	       2 * sizeof(__u32) + (2 * PIGRA_HEVC_P2BUF_COUNT + 3) * sizeof(__u64),
	       "pigra_hevc_stream_desc layout drifted from submit.rs StreamDesc");

/* Creates the per-OUTPUT-stream Rust state. `bufs` is this ctx's
 * `struct pigra_hevc_stream_bufs *`; on success *out_stream receives the
 * opaque Rust stream handle the caller keeps in its ctx and passes to
 * pigra_hevc_rs_arm_async / pigra_hevc_rs_h265_stop. */
int pigra_hevc_rs_h265_start(void *ctx, void *bufs,
			     const struct pigra_hevc_stream_desc *desc,
			     void **out_stream);
/* Returns 0 when every in-flight HW job of `ctx` drained (the handle is
 * freed; the caller may dma_free the stream buffers) or -EBUSY on drain
 * timeout (the handle is leaked and the caller must leak the buffers too,
 * because the Argon may still DMA into them). Called inside the liveness
 * gate. */
int pigra_hevc_rs_h265_stop(void *ctx, void *stream);
/* The same for a stream whose bind is gone (the gate refused): waits for the
 * stream's own jobs to be gone (remove completes every queued one) and frees
 * the handle, touching no module static and no runtime PM (remove returned
 * the stream's reference). Same return contract. */
int pigra_hevc_rs_h265_stop_unbound(void *stream);

/* Mirrors of upstream's try_ctrl hooks (hevc_d_h265.c:2411-2564).
 * 0 = valid; > 0 = which upstream check failed, in upstream order
 * (SpsInvalid 1..=14 / PpsInvalid 1..=3 / SliceInvalid 1..=5, v4l2_hevc.rs);
 * < 0 = -EINVAL on a NULL argument. The slice variant writes the failing
 * slice's index to *bad_index. */
struct v4l2_ctrl_hevc_sps;
struct v4l2_ctrl_hevc_pps;
struct v4l2_ctrl_hevc_slice_params;
int pigra_hevc_rs_validate_sps(const struct v4l2_ctrl_hevc_sps *sps);
int pigra_hevc_rs_validate_pps(const struct v4l2_ctrl_hevc_pps *pps);
int pigra_hevc_rs_validate_slice_params(const struct v4l2_ctrl_hevc_slice_params *slices,
					u32 elems, u32 *bad_index);

/* Most planes a CAPTURE format has: NV12MT_{,10_}COL128 are two-plane (Y,
 * interleaved CbCr), upstream's `expected_nplanes = 2` (hevc_d_video.c:490)
 * and its `num_planes != 2` gate (hevc_d_h265.c:1709); the single-plane
 * NV12_{,10_}COL128 use plane 0 only (:1727). */
#define PIGRA_HEVC_DST_PLANES 2

/* What upstream's hevc_d_h265_setup reads, per frame, about the CAPTURE side
 * (hevc_d_h265.c:1653-1740): the live ctx->dst_fmt (pixelformat, width,
 * height, plane_fmt[].sizeimage and plane_fmt[0].bytesperline, which is the
 * column height of a single-plane format, :1665) and this frame's
 * destination buffer run->dst (vb2_buf.num_planes and planes[].length, the
 * vb2_v4l2_buffer copy, :1709-1737). Filled by device_run and passed to Rust
 * by pointer. Its layout must match #[repr(C)] struct DstDesc in
 * kernel/hevc/submit.rs (u32 fields only). */
struct pigra_hevc_dst_desc {
	__u32 pixelformat;
	__u32 width;
	__u32 height;
	__u32 num_planes;
	__u32 bytesperline0;
	__u32 length[PIGRA_HEVC_DST_PLANES];
	__u32 sizeimage[PIGRA_HEVC_DST_PLANES];
};
/* Same sum as the const assert next to DstDesc in submit.rs. */
_Static_assert(sizeof(struct pigra_hevc_dst_desc) ==
	       (5 + 2 * PIGRA_HEVC_DST_PLANES) * sizeof(__u32),
	       "pigra_hevc_dst_desc layout drifted from submit.rs DstDesc");

/* device_run's Rust half: checks the frame, writes its Phase 1 command list,
 * queues the job, arms the hardware when it is free, and returns. Phase 1 /
 * Phase 2 completion runs from the threaded IRQ handler.
 *
 * `cap_vq` is the m2m CAPTURE vb2_queue, handed back to
 * `pigra_hevc_c_resolve_dpb` to find the reference buffers by timestamp.
 */
/* `dst`: the live CAPTURE format and buffer above. prepare_job gates on it in
 * upstream's order: bit depth vs pixelformat (hevc_d_h265.c:1677-1693), SPS
 * size vs capture size (:1695-1704), plane count and lengths vs sizeimage
 * (:1706-1740). It takes the strides from dst->height (:1656) or, for the
 * single-plane NV12_{,10_}COL128, from dst->bytesperline0 (:1665). */
int pigra_hevc_rs_arm_async(
	void *ctx_ptr,
	void *stream,
	void *src_vb_ptr,
	void *dst_vb_ptr,
	void *src_req,
	void *cap_vq,
	const void *sps,
	const void *pps,
	const void *dec,
	const void *scaling,
	const void *slices,
	u32 slice_elems,
	u64 src_dma_addr,
	u64 dst_dma_y_addr,
	u64 dst_dma_uv_addr,
	u32 src_size,
	const struct pigra_hevc_dst_desc *dst);

/* A frame pigra_hevc_rs_arm_async has just refused. 1: older frames are still
 * in the decoder, the frame now waits behind them and the IRQ thread or the
 * watchdog completes it with ERROR, buffers, request and job_finish. 0:
 * nothing is in front of it and the caller completes it now. Same arguments
 * and liveness gate as the arm_async call. */
int pigra_hevc_rs_queue_refused(void *ctx_ptr, void *stream, void *src_vb_ptr,
				void *dst_vb_ptr, void *src_req);

/* Resolve the frame's DPB entries to CAPTURE buffers by timestamp: the
 * buffers' DMA addresses and their vb2 index, which is the colmv slot.
 * Mirrors upstream's lookup (hevc_d_h265.c:1899-1934).
 *
 *   cap_vq:         m2m CAPTURE vb2_queue.
 *   dpb_timestamps: `num_active` timestamps, `decode_params.dpb[i].timestamp`.
 *   num_active:     `decode_params.num_active_dpb_entries`, at most 16.
 *   out_luma_dma:   16 entries; plane-0 DMA address, 0 on a lookup miss.
 *   out_chroma_dma: 16 entries; plane-1 DMA address, 0 on a lookup miss or
 *                   for a buffer without a plane 1 (single-plane CAPTURE:
 *                   the caller derives that chroma, hevc_d_h265.c:1931-1933).
 *   out_indices:    16 entries; `vb2_buf.index`, ~0U on a lookup miss.
 *
 * Returns 0; -EINVAL on a null argument or num_active > 16. Slots beyond
 * `num_active` are not written: the caller zero-initialises the arrays. For a
 * miss the caller keeps the current frame's address in
 * `Phase2Frame.ref_addrs[]`, as upstream's prefill does (:1742-1749).
 */
struct vb2_queue;
int pigra_hevc_c_resolve_dpb(
	struct vb2_queue *cap_vq,
	const u64 *dpb_timestamps,
	u8 num_active,
	u64 *out_luma_dma,
	u64 *out_chroma_dma,
	u32 *out_indices);

/* The vb2 index of a vb2_v4l2_buffer, ~0U for NULL: the colmv slot of the
 * current CAPTURE buffer (prepare_job). */
u32 pigra_hevc_c_vb_index(void *vb);

/* Completion helpers called by the Rust threaded IRQ handler. */

struct vb2_v4l2_buffer;
struct media_request;

void pigra_hevc_c_buf_done(void *vb, int state);
void pigra_hevc_c_job_finish(void *pigra_ctx);
void pigra_hevc_c_media_request_complete(void *req);

/* === Decode watchdog ==================================================
 * Upstream hevc_dec has no timeout path: a job the Argon never finishes
 * blocks DQBUF and stop_streaming's vb2_wait_for_all_buffers for ever, the fd
 * never closes and the module cannot be unloaded. This is the watchdog of the
 * cedrus stateless decoder (cedrus.c:477, :554, cedrus_dec.c:109-114,
 * cedrus_hw.c:138-186; hantro_drv.c:105-166 has the same shape), deviation
 * DEV-71. C owns the delayed_work, because the kernel's Rust workqueue
 * bindings have no cancel; the timeout value, the expiry decision, the HW
 * recovery and the ERROR completion are in Rust (submit.rs). */

/* Schedule the watchdog `delay_ms` from now. No-op while it is already
 * pending (schedule_delayed_work semantics) or outside the
 * dev_alloc..dev_unbind lifetime (ready gate). */
void pigra_hevc_c_watchdog_schedule(unsigned int delay_ms);

/* Cancel a pending watchdog without waiting for a running expiry
 * (cancel_delayed_work, as cedrus_hw.c:142). cancel_delayed_work_sync is used
 * only at teardown, in pigra_hevc_dev_unbind.
 * _sync would be wrong here, because every caller holds the in-flight queue
 * mutex (irq.rs PopComplete*, submit.rs unwind_unarmed_push): (1) the expiry
 * takes that mutex first, so waiting for a running expiry under it deadlocks;
 * (2) _sync disables the work while it flushes (workqueue.c:4757-4779), so an
 * expiry's own re-arm for a younger head is dropped (:2781-2782), leaving
 * queued jobs with no watchdog. A running expiry needs no wait: it blocks on
 * the mutex until the caller is done and re-checks the head's armed_at under
 * it. */
void pigra_hevc_c_watchdog_cancel(void);

/* Rust expiry handler (kernel/hevc/submit.rs). Runs in system-wq process
 * context; may sleep. */
void pigra_hevc_rs_watchdog_expired(void);

/* Monotonic nanoseconds for the job timing stamps; callable in hard IRQ. */
u64 pigra_hevc_ktime_ns(void);

/* === The clock's rate ==================================================
 * The clock runs at its minimum rate, so a powered decoder raises that to
 * the firmware's maximum; at the default rate it decodes far slower. See
 * kernel/hevc/power.rs.
 */

struct clk;

/* The request_mem_region half of the two devm_platform_ioremap_resource_byname
 * calls of hevc_d_hw_probe (hevc_d_hw.c:419-425). Held until the driver
 * unbinds or its probe fails. 0 or a negative errno. */
int pigra_hevc_claim_regs(void *dev);

/* Mirror of get_max_clock_rate (hevc_d_hw.c:377-396), run by probe
 * (kernel/hevc/driver.rs) as upstream runs it. On 0, *rate holds the
 * firmware's maximum HEVC clock in Hz; -EINVAL without the firmware node,
 * -EPROBE_DEFER until the firmware driver is up. */
int pigra_hevc_firmware_max_clock_rate(unsigned long *rate);

/* clk_set_min_rate of the power-on and power-off (hevc_d_hw.c:330, :317). */
int pigra_hevc_clk_set_min_rate(struct clk *clk, unsigned long rate_hz);

#endif /* PIGRA_HEVC_V4L2_SHIM_H */
