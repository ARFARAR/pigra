// SPDX-License-Identifier: GPL-2.0
//
// V4L2 shim for pigra_hevc; v4l2_shim.h documents the functions the Rust side
// calls.
//
// The V4L2 surface of the decoder: the device node, formats, controls, vb2
// queues, the media device and the m2m device_run, mirrored from upstream's
// hevc_d.c, hevc_d_video.c and the control hooks of hevc_d_h265.c
// (drivers/media/platform/raspberrypi/hevc_dec/, 7.4.0). The decode itself is
// in Rust (submit.rs, irq.rs).

#include "v4l2_shim.h"

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/ioport.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/srcu.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <soc/bcm2835/raspberrypi-firmware.h>

#include <media/media-device.h>
#include <media/media-request.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include <uapi/linux/media.h>
#include <uapi/linux/v4l2-controls.h>
#include <uapi/linux/videodev2.h>

#include "../common/verbose.h"

// The module parameters of hevc_d.c:29-40, declared as upstream declares them,
// so modinfo, /sys/module/pigra_hevc/parameters/ (0644) and modprobe.d options
// read as for rpi_hevc_dec. The Rust `module!` macro cannot do that: it
// registers every parameter with perm 0 (rust/macros/module.rs:169) and no
// getter (rust/kernel/module_param.rs:187-195).
static int pigra_hevc_v4l2_debug;
module_param_named(debug, pigra_hevc_v4l2_debug, int, 0644);
MODULE_PARM_DESC(debug, "Debug level 0-2");

/*
 * Default /dev/videoN node number.
 * Deliberately avoid the very low numbers as these are often taken by webcams
 * etc, and simple apps tend to only go for /dev/video0.
 */
static int video_nr = 19;
module_param(video_nr, int, 0644);
MODULE_PARM_DESC(video_nr, "decoder video device number");

// This driver's own parameter; upstream has none.
PIGRA_DEFINE_VERBOSE_PARAM("log the steps of mode setting, job and buffer handling");

/* `debug` for the Rust side, which prints its counterparts of upstream's
 * hevc_d_dbg lines in hevc_d_h265.c at their levels: cmd/PU/Coeff realloc at 1
 * (:286, :2140, :2152), a full PU or Coeff buffer (:2177) and "Missing unused
 * DPB ent" (:1904) at 2. READ_ONCE: the 0644 sysfs file may change it at any
 * time. */
int pigra_hevc_c_debug_level(void)
{
	return READ_ONCE(pigra_hevc_v4l2_debug);
}

// === Format constants; the ones that also exist in kernel/hevc/format.rs must
// be equal there. ===

// Match HEVC_D_DEFAULT_WIDTH / _HEIGHT from hevc_d.h:28-29.
#define PIGRA_HEVC_DEFAULT_WIDTH        1920U
#define PIGRA_HEVC_DEFAULT_HEIGHT       1088U
// Min/max picture dimensions; mirror hevc_d.h:26-31. The MIN pair clamps
// the CAPTURE format (pigra_hevc_prepare_dst_format) and bounds the SPS
// (pigra_hevc_try_ctrl_sps); the OUTPUT format takes no MIN clamp, as
// hevc_d_prepare_src_format.
#define PIGRA_HEVC_MIN_WIDTH   16U
#define PIGRA_HEVC_MIN_HEIGHT  16U
// Upstream's cap, HEVC_D_MAX_WIDTH/HEIGHT (hevc_d.h:30-31). The decode pools
// are sized at start_streaming(OUTPUT) from ctx->dst_fmt, as in
// hevc_d_h265_start (hevc_d_h265.c:2332-2382), so a size that does not fit in
// memory fails STREAMON with -ENOMEM and not frame by frame. Must equal
// HEVC_MAX_{WIDTH,HEIGHT} in kernel/hevc/format.rs.
#define PIGRA_HEVC_MAX_WIDTH   4096U
#define PIGRA_HEVC_MAX_HEIGHT  4096U
// Step of the coded picture size that ENUM_FRAMESIZES reports
// (hevc_d_video.c:227, :230).
#define PIGRA_HEVC_SIZE_STEP   4U
/* uAPI hard bounds: v4l2_ctrl_hevc_pps column_width_minus1[20] /
 * row_height_minus1[22] (v4l2-controls.h:2328-2329). Must equal
 * MAX_TILE_COLUMNS / MAX_TILE_ROWS in crates/pigra-hevc/src/v4l2_hevc.rs.
 */
#define PIGRA_HEVC_MAX_TILE_COLS  20U
#define PIGRA_HEVC_MAX_TILE_ROWS  22U
// COL128 column width (bytes) and row alignment, mirroring
// hevc_d_video.c:129-130 ALIGN(width, 128) + ALIGN(height, 8). In
// kernel/hevc/format.rs: HEVC_COL128_{WIDTH,HEIGHT}_ALIGN.
#define PIGRA_HEVC_COL128_WIDTH_ALIGN   128U
#define PIGRA_HEVC_COL128_HEIGHT_ALIGN  8U
// 10-bit COL128 packing, mirroring hevc_d_video.c:137-147
//   width = ALIGN(((width + 2) / 3), 32) * 3;  bytesperline = width * 4 / 3;
// 3 pels per 32-bit word; 32 words (128 bytes) per column = 96 pels/column.
// Must equal HEVC_COL128_10BIT_* in kernel/hevc/format.rs.
#define PIGRA_HEVC_COL128_10BIT_WORD_PELS   3U
#define PIGRA_HEVC_COL128_10BIT_WORD_BYTES  4U
#define PIGRA_HEVC_COL128_10BIT_GROUP_ALIGN 32U
// Single-plane NV12_{,10_}COL128, hevc_d_video.c:149-173:
// height = ALIGN(height, 16) (:152, :166); the column height (plane-0
// bytesperline) is at least Y rows + CbCr rows = height * 3 / 2 (4:2:0,
// :157, :171); one plane (:194).
#define PIGRA_HEVC_COL128_1P_HEIGHT_ALIGN   16U
#define PIGRA_HEVC_COL128_1P_COL_ROWS_NUM   3U
#define PIGRA_HEVC_COL128_1P_COL_ROWS_DEN   2U
#define PIGRA_HEVC_COL128_1P_PLANES         1U

// Mirror of hevc_d_round_up_size (hevc_d_video.c:38-44): up to the next
// 2^k or 3 * 2^k.
static size_t pigra_hevc_round_up_size(size_t x)
{
	/* Admits no size < 256. */
	const unsigned int n = x < 256 ? 7 : ilog2(x) - 1;

	return x >= ((size_t)3 << n) ? (size_t)4 << n : ((size_t)3 << n);
}

static size_t pigra_hevc_bit_buf_size(u32 w, u32 h, u32 bits_minus8)
{
	/* Mirror of hevc_d_bit_buf_size (hevc_d_video.c:46-63): Annex A min
	 * compression 2 @ lvl 3.1 (wxh <= 983040), 4 thereafter, x3/2 for
	 * 4:2:0. */
	const size_t wxh = (size_t)w * h;
	size_t bits_alloc;

	bits_alloc = wxh < 983040 ? wxh * 3 / 4 :
		wxh < 983040 * 2 ? 983040 * 3 / 4 :
		wxh * 3 / 8;
	bits_alloc += (bits_alloc * bits_minus8) / 8;
	return pigra_hevc_round_up_size(bits_alloc);
}

// Aligns up; align must be a power of 2.
#define PIGRA_HEVC_ALIGN_UP(x, align) (((x) + ((align) - 1U)) & ~((align) - 1U))

// v4l2-common.h ships no ratelimited v4l2_printk variant, so this is the
// KERN_ERR leg of v4l2_printk (include/media/v4l2-common.h:57-61) wrapped in
// printk_ratelimited. Used only on the per-frame decode-reject path, which
// upstream logs without a limit (hevc_d_h265.c, every `goto fail`): a stream
// that fails every frame would otherwise evict the whole log.
#define pigra_hevc_err_ratelimited(v4l2_dev, fmt, arg...) \
	printk_ratelimited(KERN_ERR "%s: " fmt, (v4l2_dev)->name, ##arg)

// === Per-bind device state + per-fd context ===

/* One DMA buffer of the per-stream decode pools. Mirror of upstream
 * struct hevc_d_hwbuf (hevc_d.h). `attrs` is what the buffer was allocated
 * with and is handed back to dma_free_attrs, as upstream's hwbuf_free does
 * (hevc_d_h265.c:52-62): DMA_ATTR_NO_KERNEL_MAPPING for PU/Coeff (the CPU
 * never touches them, `cpu` is then an opaque cookie), plus
 * DMA_ATTR_FORCE_CONTIGUOUS for colmv, and 0 (kernel-mapped) for the
 * command buffers the CPU fills. dma_alloc_attrs returns zeroed memory;
 * upstream's hwbuf_alloc relies on that too (:41-50). */
struct pigra_hevc_hwbuf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	unsigned long attrs;
};

/* Per-stream pools, one set per OUTPUT stream of a ctx: mirror of upstream's
 * per-ctx `pu_bufs[]` / `coeff_bufs[]` / `aux_ents[]` (hevc_d.h:134-144).
 * kzalloc'd at OUTPUT STREAMON and freed at STREAMOFF, or leaked whole when
 * the drain times out, so a still-queued job's realloc never touches freed
 * memory. */
struct pigra_hevc_stream_bufs {
	struct device *d;	/* dma_{alloc,free}_attrs device */
	/* `pu_bufs[HEVC_D_P2BUF_COUNT]` / `coeff_bufs[HEVC_D_P2BUF_COUNT]`
	 * (hevc_d.h:134-135). */
	struct pigra_hevc_hwbuf pu[PIGRA_HEVC_P2BUF_COUNT];
	struct pigra_hevc_hwbuf coeff[PIGRA_HEVC_P2BUF_COUNT];
	/* Allocated on first use (aux_q_alloc, hevc_d_h265.c:331-365), each
	 * `colmv_size` bytes (= ctx->colmv_picsize, :346-347). */
	size_t colmv_size;
	struct pigra_hevc_hwbuf colmv[PIGRA_HEVC_COLMV_POOL_SLOTS];
	/* One Phase 1 command buffer per `dec_env` (upstream
	 * `ctx->dec_pool[i].cmd`, hevc_d_h265.c:163, :1487-1496). Allocated
	 * and grown by pigra_hevc_c_cmd_realloc. */
	struct pigra_hevc_hwbuf cmd[PIGRA_HEVC_DEC_ENV_COUNT];
};

/*
 * One bind of the decoder. Its lifetime is the v4l2_device refcount, the
 * model of a node that outlives its remove (vicodec-core.c:2099-2112
 * release, :2126 .release set right after the register, :2229 the remove's
 * put). References: v4l2_device_register's
 * (v4l2-device.c:25), put by pigra_hevc_dev_unbind at remove; and
 * video_register_device's (v4l2-dev.c:1105), put at the last close of
 * /dev/videoN, only because .release is set (v4l2-dev.c:220-229). The last
 * put runs pigra_hevc_v4l2_dev_release, which frees this struct and what it
 * owns. Everything an fd of this bind reaches at its close or in an
 * admitted ioctl (vfd->v4l2_dev, prio, mdev->req_queue_mutex,
 * v4l2-dev.c:466-469; the m2m device, v4l2-mem2mem.c:421; video_drvdata)
 * lives here, so it stays valid past the unbind. What the module statics
 * hold (kernel/hevc/submit.rs) is reached only through the liveness gate
 * below (deviation DEV-104).
 */
struct pigra_hevc_dev {
	/* Upstream's layout: embedded (hevc_d.h:171). */
	struct v4l2_device       v4l2_dev;
	/* Set when a stream's drain timed out and its pools were leaked: the
	 * Argon may still be writing to them, so every later STREAMON of this
	 * bind returns -EBUSY. The flag is per device because it describes
	 * the hardware, not a ctx. The next bind (driver unbind/bind or a
	 * module reload) starts clear; the leaked pools stay leaked.
	 * Deviation DEV-82. */
	bool pools_leaked;
	struct video_device     *vfd;          // owned post-register_device
	struct v4l2_m2m_dev     *m2m_dev;      // owned post-m2m_init
	struct mutex             dev_mutex;
	struct media_device      mdev;         // media-controller topology root
	u8                       mdev_inited;  // 1 after media_device_init (cleaned up at release)
	u8                       mdev_registered; // 1 after media_device_register, cleared after _unregister
	u8                       m2m_mc_registered; // 1 after v4l2_m2m_register_media_controller
	/* Label and counters, printed by pigra_hevc_dev_unbind and
	 * pigra_hevc_v4l2_dev_release. */
	u32                      bind_id;      // "bind#N", pigra_hevc_bind_seq
	atomic_t                 refused_after_unbind; // gate refusals of this bind
	u32                      error_at_unbind; // jobs remove completed ERROR
	/* On pigra_hevc_parked while a request fd outlives the last video fd
	 * (pigra_hevc_v4l2_dev_release). */
	struct list_head         parked;
};

/*
 * === Liveness gate ========================================================
 * The shape of drm_dev_enter/drm_dev_unplug (drm_drv.c:453-464, :505-512)
 * around the driver's own SRCU, as in kernel/v3d/live_shim.c. It covers the
 * three calls into Rust that reach the module statics a remove frees and the
 * next bind publishes again (kernel/hevc/submit.rs HEVC_DEVRES,
 * IN_FLIGHT_QUEUE, INTC_DEVRES, HEVC_CLK): pigra_hevc_rs_arm_async
 * (device_run), pigra_hevc_rs_h265_start (OUTPUT STREAMON) and
 * pigra_hevc_rs_h265_stop (OUTPUT STREAMOFF). Everything else an fd reaches
 * lives in its bind's struct pigra_hevc_dev. The gate must not be held across
 * a wait on userspace, because remove waits for it; DQBUF sleeps in vb2
 * outside it (videobuf2-core.c:2141-2151).
 *
 * device_run needs it although video_unregister_device refuses ioctls
 * (v4l2-dev.c:359-371): a request fd queues with no registration check
 * (mc-request.c:121 calls v4l2_m2m_request_queue, v4l2-mem2mem.c:1366-1367),
 * and a job_finish schedules the next device_run from job_work
 * (v4l2-mem2mem.c:462, :399-405). Start and stop need it because an ioctl
 * admitted before the unregister runs on (registration is checked once, at
 * entry, v4l2-ioctl.c:3115-3118), and every close runs stop_streaming.
 *
 * The live bind is a pointer and not a flag: after a rebind an fd of the
 * previous bind still compares unequal and is refused, instead of reaching
 * the new bind's statics with the old bind's ctx.
 */
DEFINE_STATIC_SRCU(pigra_hevc_live_srcu);

/* The bound device; NULL outside [revive, kill). Compared by the gate; its
 * bind_id is read only inside an SRCU read side (pigra_hevc_live_bind_id),
 * where pigra_hevc_live_kill has not completed, so it is not freed yet. */
static struct pigra_hevc_dev *pigra_hevc_live_dev;

/* Number of each bind ("bind#N" in the log), counted over the module's life. */
static atomic_t pigra_hevc_bind_seq = ATOMIC_INIT(0);

/* Binds whose last v4l2_device_put found a request fd still open. Its close
 * reads req->mdev and, as its last access, decrements mdev->num_requests
 * (mc-request.c:61-79: req_free, then atomic_dec); the media core has no
 * media_device refcount and no hook after that decrement. Such a state is
 * parked here with the module pinned (mdev->ops points into this module) and
 * freed by the next probe or remove that reads its num_requests at 0
 * (pigra_hevc_reap_parked). It is not freed from a work item, because the
 * last module_put must run inside a driver-core probe or remove, which an
 * rmmod waits for (driver_unregister takes device_lock), and not in module
 * text that would have to outlive its own put. */
static LIST_HEAD(pigra_hevc_parked);
static DEFINE_MUTEX(pigra_hevc_parked_lock);

/* The gate's drm_dev_enter (drm_drv.c:453-464): the SRCU index (>= 0) with
 * the read side held when @hd is the live bind, else -ENODEV with nothing
 * held. Pair every success with pigra_hevc_live_exit(). */
static int pigra_hevc_live_enter(const struct pigra_hevc_dev *hd)
{
	int idx = srcu_read_lock(&pigra_hevc_live_srcu);

	if (READ_ONCE(pigra_hevc_live_dev) != hd) {
		srcu_read_unlock(&pigra_hevc_live_srcu, idx);
		return -ENODEV;
	}
	return idx;
}

/* drm_dev_exit (drm_drv.c:473-476). */
static void pigra_hevc_live_exit(int idx)
{
	srcu_read_unlock(&pigra_hevc_live_srcu, idx);
}

/* Probe, right before /dev/videoN is registered. */
static void pigra_hevc_live_revive(struct pigra_hevc_dev *hd)
{
	WRITE_ONCE(pigra_hevc_live_dev, hd);
}

/* drm_dev_synchronize_unplug's two steps (drm_drv.c:491-492): after this no
 * gated call that began before it is still running (synchronize_srcu waits
 * for every read side that began before it) and every later one is refused.
 * Called by remove, after the node is unregistered and before the in-flight
 * drain, and by a probe that unwinds a registered node. */
static void pigra_hevc_live_kill(void)
{
	WRITE_ONCE(pigra_hevc_live_dev, NULL);
	synchronize_srcu(&pigra_hevc_live_srcu);
}

/* The live bind's number for the "(current bind#M)" of the release line,
 * 0 when none is live. */
static u32 pigra_hevc_live_bind_id(void)
{
	int idx = srcu_read_lock(&pigra_hevc_live_srcu);
	const struct pigra_hevc_dev *cur = READ_ONCE(pigra_hevc_live_dev);
	u32 id = cur ? cur->bind_id : 0;

	srcu_read_unlock(&pigra_hevc_live_srcu, idx);
	return id;
}

/* A gate refusal: counted per bind (refused_after_unbind, on the unbind and
 * release lines), the first one of the bind logged, so that a refusal per
 * frame does not flood the log. @what names the refused call: a refused
 * device_run completes its buffers with ERROR, a refused STREAMON returns
 * -ENODEV. */
static void pigra_hevc_live_refused(struct pigra_hevc_dev *hd, const char *what)
{
	if (atomic_inc_return(&hd->refused_after_unbind) == 1)
		v4l2_info(&hd->v4l2_dev,
			  "pigra-hevc: bind#%u is unbound: %s refused (refused_after_unbind counts every refusal)\n",
			  hd->bind_id, what);
}

struct pigra_hevc_ctx {
	struct v4l2_fh                   fh;
	struct pigra_hevc_dev           *dev;
	struct mutex                     ctx_mutex;
	struct v4l2_ctrl_handler         hdl;        // stateless HEVC controls
	struct v4l2_pix_format_mplane    src_fmt;
	struct v4l2_pix_format_mplane    dst_fmt;
	u8                               dst_fmt_set;
	/* This ctx's stream pools and the Rust stream handle
	 * (pigra_hevc_rs_h265_start). Both NULL outside OUTPUT STREAMON. */
	struct pigra_hevc_stream_bufs   *bufs;
	void                            *rs_stream;
};;

// Mirror of hevc_d_find_control_data (hevc_d.c:83-88), defined below with the
// control handler.
static void *pigra_hevc_find_control_data(struct pigra_hevc_ctx *ctx, u32 id);

static inline struct pigra_hevc_ctx *pigra_hevc_file2ctx(struct file *file)
{
	return container_of(file->private_data, struct pigra_hevc_ctx, fh);
}

// === Default-format helpers (hevc_d_video.c:65-202) ===

// Mirror of hevc_d_prepare_src_format (hevc_d_video.c:65-103):
//   - a 0 width or height defaults both (:73-76); the clamp is to the
//     maximum only (:77-80);
//   - the size computed for an unset or > SZ_32M sizeimage (:82-86) is
//     overwritten at :88 by max(SZ_4K, the caller's sizeimage), so 0 becomes
//     SZ_4K and anything else is kept. This is copied as it is, so that
//     G_FMT/S_FMT/TRY_FMT on OUTPUT return what rpi_hevc_dec returns.
// Called on the zeroed ctx at open (hevc_d.c:146) and from TRY_FMT/S_FMT
// OUTPUT (hevc_d_video.c:397).
static void pigra_hevc_init_src_fmt(struct v4l2_pix_format_mplane *pix_fmt)
{
	size_t size;
	u32 w;
	u32 h;

	w = pix_fmt->width;
	h = pix_fmt->height;
	if (!w || !h) {
		w = PIGRA_HEVC_DEFAULT_WIDTH;
		h = PIGRA_HEVC_DEFAULT_HEIGHT;
	}
	if (w > PIGRA_HEVC_MAX_WIDTH)
		w = PIGRA_HEVC_MAX_WIDTH;
	if (h > PIGRA_HEVC_MAX_HEIGHT)
		h = PIGRA_HEVC_MAX_HEIGHT;

	if (!pix_fmt->plane_fmt[0].sizeimage ||
	    pix_fmt->plane_fmt[0].sizeimage > SZ_32M) {
		/* Upstream's dead store (:82-86), overwritten below. */
		size = pigra_hevc_bit_buf_size(w, h, 2);
	}
	/* Set a minimum (:88). */
	size = max_t(u32, SZ_4K, pix_fmt->plane_fmt[0].sizeimage);

	pix_fmt->pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
	pix_fmt->width       = w;
	pix_fmt->height      = h;
	pix_fmt->num_planes  = 1;
	pix_fmt->field       = V4L2_FIELD_NONE;
	pix_fmt->plane_fmt[0].bytesperline = 0;
	pix_fmt->plane_fmt[0].sizeimage    = size;

	/* Zero all unused planes (hevc_d_video.c:99-102). */
	memset(pix_fmt->plane_fmt + pix_fmt->num_planes, 0,
	       (ARRAY_SIZE(pix_fmt->plane_fmt) - pix_fmt->num_planes) *
		sizeof(*pix_fmt->plane_fmt));
}

// Mirror of pixelformat_from_sps (hevc_d_video.c:250-281): the CAPTURE
// formats. Without an SPS (:261-265; is_sps_set, hevc_d_video.h:17-20) all four,
// in the order of all_formats[], so a client that asks before it sends an SPS
// sees the 10-bit and the single-plane formats too. With an SPS, index 0 is the
// 2-plane and index 1 the single-plane format of its bit depth
// (hevc_d_video.c:267-277); a depth other than 8/10 has none (try_ctrl_sps
// refuses it, hevc_d_h265.c:2431-2437). 0 past the end.
static u32 pigra_hevc_pixelformat_from_sps(const struct v4l2_ctrl_hevc_sps *sps,
					   unsigned int index)
{
	static const u32 all_formats[] = {
		V4L2_PIX_FMT_NV12MT_COL128,
		V4L2_PIX_FMT_NV12MT_10_COL128,
		V4L2_PIX_FMT_NV12_COL128,
		V4L2_PIX_FMT_NV12_10_COL128,
	};
	u32 pf = 0;

	// !is_sps_set (hevc_d_video.h:17-20): the width alone, as upstream.
	if (!(sps && sps->pic_width_in_luma_samples)) {
		if (index < ARRAY_SIZE(all_formats))
			pf = all_formats[index];
	} else if (index == 0) {
		if (sps->bit_depth_luma_minus8 == 0)
			pf = V4L2_PIX_FMT_NV12MT_COL128;
		else if (sps->bit_depth_luma_minus8 == 2)
			pf = V4L2_PIX_FMT_NV12MT_10_COL128;
	} else if (index == 1) {
		if (sps->bit_depth_luma_minus8 == 0)
			pf = V4L2_PIX_FMT_NV12_COL128;
		else if (sps->bit_depth_luma_minus8 == 2)
			pf = V4L2_PIX_FMT_NV12_10_COL128;
	}

	return pf;
}

// Mirror of copy_color (hevc_d_video.c:283-290).
static void pigra_hevc_copy_color(struct v4l2_pix_format_mplane *d,
				  const struct v4l2_pix_format_mplane *s)
{
	d->colorspace   = s->colorspace;
	d->xfer_func    = s->xfer_func;
	d->ycbcr_enc    = s->ycbcr_enc;
	d->quantization = s->quantization;
}

// Mirror of constrain2x (hevc_d_video.c:30-36): "constrain x to y,y*2",
// an x outside [y, 2y] becomes y.
static inline u32 pigra_hevc_constrain2x(u32 x, u32 y)
{
	return (x < y) ? y : (x > y * 2) ? y : x;
}

// 10-bit COL128 width in 3-pel words (mirror hevc_d_video.c:141, :165):
// ALIGN(((width + 2) / 3), 32), whole 128-byte columns of 32 words.
static inline u32 pigra_hevc_col128_10bit_words(u32 w)
{
	return PIGRA_HEVC_ALIGN_UP((w + PIGRA_HEVC_COL128_10BIT_WORD_PELS - 1U) /
				   PIGRA_HEVC_COL128_10BIT_WORD_PELS,
				   PIGRA_HEVC_COL128_10BIT_GROUP_ALIGN);
}

// Mirror of hevc_d_prepare_dst_format (hevc_d_video.c:105-202), "take any
// pix_format and make it valid": the caller's width/height are kept (clamped
// to [MIN, MAX], 0 becomes the default, :113-120) and aligned per format; an
// unknown pixelformat becomes NV12MT_COL128, as in upstream's `default:`
// (:124-126). For the single-plane NV12_{,10_}COL128 the plane-0 bytesperline
// is the column height, and the caller's is kept when it is within
// [h * 3 / 2, 2 * h * 3 / 2] (constrain2x, :149-173).
static void pigra_hevc_prepare_dst_format(struct v4l2_pix_format_mplane *pix_fmt)
{
	u32 w = pix_fmt->width;
	u32 h = pix_fmt->height;
	u32 bpl = pix_fmt->plane_fmt[0].bytesperline;
	u32 words, size;

	if (!w)
		w = PIGRA_HEVC_DEFAULT_WIDTH;
	else
		w = clamp(w, PIGRA_HEVC_MIN_WIDTH, PIGRA_HEVC_MAX_WIDTH);
	if (!h)
		h = PIGRA_HEVC_DEFAULT_HEIGHT;
	else
		h = clamp(h, PIGRA_HEVC_MIN_HEIGHT, PIGRA_HEVC_MAX_HEIGHT);

	/* The sizes per format, hevc_d_video.c:122-174. */
	switch (pix_fmt->pixelformat) {
	default:
		pix_fmt->pixelformat = V4L2_PIX_FMT_NV12MT_COL128;
		fallthrough;
	case V4L2_PIX_FMT_NV12MT_COL128:
		// :127-135: width rounds up to columns; bpl = width.
		w = PIGRA_HEVC_ALIGN_UP(w, PIGRA_HEVC_COL128_WIDTH_ALIGN);
		h = PIGRA_HEVC_ALIGN_UP(h, PIGRA_HEVC_COL128_HEIGHT_ALIGN);
		bpl = w;
		size = bpl * h;
		break;
	case V4L2_PIX_FMT_NV12MT_10_COL128:
		// :137-147: width in pels (3 pels = 4 bytes) rounded to
		// 128-byte columns; bytesperline = width * 4 / 3.
		words = pigra_hevc_col128_10bit_words(w);
		w = words * PIGRA_HEVC_COL128_10BIT_WORD_PELS;
		h = PIGRA_HEVC_ALIGN_UP(h, PIGRA_HEVC_COL128_HEIGHT_ALIGN);
		bpl = words * PIGRA_HEVC_COL128_10BIT_WORD_BYTES;
		size = bpl * h;
		break;
	case V4L2_PIX_FMT_NV12_COL128:
		// :149-159: width rounds up to columns; bytesperline =
		// column height; sizeimage = bytesperline * width.
		w = PIGRA_HEVC_ALIGN_UP(w, PIGRA_HEVC_COL128_WIDTH_ALIGN);
		h = PIGRA_HEVC_ALIGN_UP(h, PIGRA_HEVC_COL128_1P_HEIGHT_ALIGN);
		bpl = pigra_hevc_constrain2x(bpl,
					     h * PIGRA_HEVC_COL128_1P_COL_ROWS_NUM /
					     PIGRA_HEVC_COL128_1P_COL_ROWS_DEN);
		size = bpl * w;
		break;
	case V4L2_PIX_FMT_NV12_10_COL128:
		// :161-173: the 10-bit width as above, the column height
		// as NV12_COL128; sizeimage = bytesperline * width * 4 / 3.
		words = pigra_hevc_col128_10bit_words(w);
		w = words * PIGRA_HEVC_COL128_10BIT_WORD_PELS;
		h = PIGRA_HEVC_ALIGN_UP(h, PIGRA_HEVC_COL128_1P_HEIGHT_ALIGN);
		bpl = pigra_hevc_constrain2x(bpl,
					     h * PIGRA_HEVC_COL128_1P_COL_ROWS_NUM /
					     PIGRA_HEVC_COL128_1P_COL_ROWS_DEN);
		size = bpl * w * PIGRA_HEVC_COL128_10BIT_WORD_BYTES /
		       PIGRA_HEVC_COL128_10BIT_WORD_PELS;
		break;
	}

	// hevc_d_video.c:176-196.
	pix_fmt->width       = w;
	pix_fmt->height      = h;
	pix_fmt->field       = V4L2_FIELD_NONE;
	switch (pix_fmt->pixelformat) {
	case V4L2_PIX_FMT_NV12_COL128:
	case V4L2_PIX_FMT_NV12_10_COL128:
		// :190-195: one plane, Y and CbCr in each column.
		pix_fmt->plane_fmt[0].bytesperline = bpl;
		pix_fmt->plane_fmt[0].sizeimage    = size;
		pix_fmt->num_planes  = PIGRA_HEVC_COL128_1P_PLANES;
		break;
	default:
		// :180-189: plane 0 is Y, full sizeimage; plane 1 is
		// interleaved CbCr (4:2:0), sizeimage / 2.
		pix_fmt->plane_fmt[0].bytesperline = bpl;
		pix_fmt->plane_fmt[0].sizeimage    = size;
		pix_fmt->plane_fmt[1].bytesperline = bpl;
		pix_fmt->plane_fmt[1].sizeimage    = size / 2U;
		pix_fmt->num_planes  = PIGRA_HEVC_DST_PLANES;
		break;
	}

	/* Zero all unused planes (hevc_d_video.c:198-201). */
	memset(pix_fmt->plane_fmt + pix_fmt->num_planes, 0,
	       (ARRAY_SIZE(pix_fmt->plane_fmt) - pix_fmt->num_planes) *
		sizeof(*pix_fmt->plane_fmt));
}

// Mirror of hevc_d_hevc_default_dst_fmt (hevc_d_video.c:292-310): SPS
// dimensions + depth when an SPS is bound, else prepare_dst_format's
// defaults; colorimetry from the OUTPUT format (:307). Built in a
// local and returned by value, as upstream's is: it never writes the live
// ctx->dst_fmt (see pigra_hevc_get_dst_fmt).
static struct v4l2_pix_format_mplane
pigra_hevc_init_dst_fmt(struct pigra_hevc_ctx *ctx)
{
	const struct v4l2_ctrl_hevc_sps *sps =
		pigra_hevc_find_control_data(ctx, V4L2_CID_STATELESS_HEVC_SPS);
	struct v4l2_pix_format_mplane pix_fmt;

	memset(&pix_fmt, 0, sizeof(pix_fmt));
	// is_sps_set (hevc_d_video.h:17-20, hevc_d_video.c:300): the width alone.
	if (sps && sps->pic_width_in_luma_samples) {
		pix_fmt.width       = sps->pic_width_in_luma_samples;
		pix_fmt.height      = sps->pic_height_in_luma_samples;
		pix_fmt.pixelformat = pigra_hevc_pixelformat_from_sps(sps, 0);
	}
	pigra_hevc_prepare_dst_format(&pix_fmt);
	pigra_hevc_copy_color(&pix_fmt, &ctx->src_fmt);
	return pix_fmt;
}

// Mirror of get_dst_fmt (hevc_d_video.c:335-348): the CAPTURE format, derived
// again from the bound SPS for as long as userspace has not set one and no
// CAPTURE buffer exists. Buffers are sized from it (queue_setup, :489), so
// from then on it describes them: an SPS that no longer fits is refused per
// frame by device_run's size checks (hevc_d_h265.c:1695-1740), not followed.
//
// The value is built in `fmt` and stored with one struct assignment, as
// upstream's `ctx->dst_fmt = hevc_d_hevc_default_dst_fmt(ctx)`
// (hevc_d_video.c:346), and only when it differs (the struct is packed, videodev2.h:2495, so memcmp
// sees the fields only). Callers hold dev_mutex (G_FMT) or the queue lock
// (queue_setup, STREAMON); device_run holds neither and reads ctx->dst_fmt
// concurrently. No reader sees a half-built value: the only store follows
// the complete build, and with an unchanged SPS and OUTPUT colorimetry there
// is none. A value that really changes still races that read, as upstream's.
static struct v4l2_pix_format_mplane *
pigra_hevc_get_dst_fmt(struct pigra_hevc_ctx *ctx)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (!ctx->dst_fmt_set && !vb2_is_busy(vq)) {
		const struct v4l2_pix_format_mplane fmt =
			pigra_hevc_init_dst_fmt(ctx);

		if (memcmp(&ctx->dst_fmt, &fmt, sizeof(fmt)))
			ctx->dst_fmt = fmt;
	}
	return &ctx->dst_fmt;
}

// Mirror of hevc_d_hevc_get_dst_pixelformat (hevc_d_video.c:312-319): the
// index-th CAPTURE format for the bound SPS, 0 past the end.
static u32 pigra_hevc_dst_pixelformat(struct pigra_hevc_ctx *ctx,
				      unsigned int index)
{
	const struct v4l2_ctrl_hevc_sps *sps =
		pigra_hevc_find_control_data(ctx, V4L2_CID_STATELESS_HEVC_SPS);

	return pigra_hevc_pixelformat_from_sps(sps, index);
}

// TRY_FMT on OUTPUT: makes any format valid.
static void pigra_hevc_coerce_src(struct v4l2_pix_format_mplane *pix_fmt)
{
	pigra_hevc_init_src_fmt(pix_fmt);
}

// === Stateless HEVC controls (hevc_d_h265.c:2411-2568, hevc_d.c:42-118) ===

// Mirror of try_ctrl_sps (hevc_d_h265.c:2411-2484), except that an unset SPS
// is accepted (deviation DEV-63).
static int pigra_hevc_try_ctrl_sps(struct v4l2_ctrl *ctrl)
{
	const struct v4l2_ctrl_hevc_sps *const sps = ctrl->p_new.p_hevc_sps;
	struct pigra_hevc_ctx *const ctx = ctrl->priv;
	struct pigra_hevc_dev *const dev = ctx->dev;
	int reason;

	// Accept the unset SPS. The control's own default has width 0
	// (v4l2-ctrls-core.c:192-197 sets chroma_format_idc only), and
	// v4l2-compliance requires VIDIOC_TRY_EXT_CTRLS of the current value to
	// succeed; upstream refuses it by its size (hevc_d_h265.c:2447).
	// "Unset" is upstream's own predicate is_sps_set (hevc_d_video.h:17-20,
	// width == 0), and decoding with it is refused where upstream refuses
	// it (hevc_d_h265.c:1618-1621 "SPS never set"; prepare_job's
	// pic_w == 0 gate), so nothing downstream ever sees it.
	if (!sps->pic_width_in_luma_samples)
		return 0;

	if (sps->chroma_format_idc != 1) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: chroma_format (%d) unsupported\n",
			  sps->chroma_format_idc);
		return -EINVAL;
	}

	if (sps->bit_depth_luma_minus8 != 0 &&
	    sps->bit_depth_luma_minus8 != 2) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: luma depth (%d) unsupported\n",
			  sps->bit_depth_luma_minus8 + 8);
		return -EINVAL;
	}

	if (sps->bit_depth_luma_minus8 != sps->bit_depth_chroma_minus8) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: chroma depth (%d) != luma depth (%d)\n",
			  sps->bit_depth_chroma_minus8 + 8,
			  sps->bit_depth_luma_minus8 + 8);
		return -EINVAL;
	}

	if (sps->pic_width_in_luma_samples < PIGRA_HEVC_MIN_WIDTH ||
	    sps->pic_height_in_luma_samples < PIGRA_HEVC_MIN_HEIGHT ||
	    sps->pic_width_in_luma_samples > PIGRA_HEVC_MAX_WIDTH ||
	    sps->pic_height_in_luma_samples > PIGRA_HEVC_MAX_HEIGHT) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: bad sps width (%u) x height (%u)\n",
			  sps->pic_width_in_luma_samples,
			  sps->pic_height_in_luma_samples);
		return -EINVAL;
	}

	// H.265 7.4.3.2.1 limits (hevc_d_h265.c:2458-2481, silent -EINVAL
	// upstream). The Rust mirror is the whole of try_ctrl_sps
	// (v4l2_hevc.rs) and runs the four checks above again, so a non-zero
	// reason here is always 5..=14. Logged, unlike upstream, so that a
	// refused S_EXT_CTRLS has a line in the kernel log.
	reason = pigra_hevc_rs_validate_sps(sps);
	if (reason) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: sps fails try_ctrl_sps check %d\n",
			  reason);
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops pigra_hevc_sps_ctrl_ops = {
	.try_ctrl = pigra_hevc_try_ctrl_sps,
};

// Mirror of try_ctrl_pps (hevc_d_h265.c:2490-2518).
static int pigra_hevc_try_ctrl_pps(struct v4l2_ctrl *ctrl)
{
	const struct v4l2_ctrl_hevc_pps *const pps = ctrl->p_new.p_hevc_pps;
	struct pigra_hevc_ctx *const ctx = ctrl->priv;
	struct pigra_hevc_dev *const dev = ctx->dev;
	int reason;

	// hevc_d_h265.c:2496-2503: WPP together with more than one tile. The
	// Phase 1 emitter has no wavefront-within-tile path ("Only main profile
	// supported so WPP => !Tiles", :1026).
	if ((pps->flags & V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED) &&
	    (pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) &&
	    (pps->num_tile_columns_minus1 || pps->num_tile_rows_minus1)) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: WPP + tiles not supported\n");
		return -EINVAL;
	}

	// hevc_d_h265.c:2505-2512 ("Tiles cols/rows too big"). Upstream tests
	// `minus1 > ARRAY_SIZE`; this tests `minus1 + 1 > ARRAY_SIZE`, the same
	// as the V4L2 core's `>=` (v4l2-ctrls-core.c:1289-1294), which runs
	// first (validate_new, v4l2-ctrls-api.c:684). Neither can fire after
	// the core, so both drivers refuse the same set. The core also zeroes
	// the counts whenever TILES_ENABLED is unset
	// (v4l2-ctrls-core.c:1273-1279).
	if ((pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) &&
	    (pps->num_tile_columns_minus1 + 1 > PIGRA_HEVC_MAX_TILE_COLS ||
	     pps->num_tile_rows_minus1 + 1 > PIGRA_HEVC_MAX_TILE_ROWS)) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: tile grid %ux%u exceeds uAPI bounds\n",
			  pps->num_tile_columns_minus1 + 1,
			  pps->num_tile_rows_minus1 + 1);
		return -EINVAL;
	}

	// The rest of try_ctrl_pps (hevc_d_h265.c:2514-2515,
	// log2_parallel_merge_level_minus2 > 4, silent upstream) through the
	// Rust mirror of the whole hook (v4l2_hevc.rs validate_pps), which runs
	// the two checks above again.
	reason = pigra_hevc_rs_validate_pps(pps);
	if (reason) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: pps fails try_ctrl_pps check %d\n",
			  reason);
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops pigra_hevc_pps_ctrl_ops = {
	.try_ctrl = pigra_hevc_try_ctrl_pps,
};

// Mirror of try_ctrl_slice_params (hevc_d_h265.c:2524-2564): slice 0 must have
// slice_segment_addr 0; every slice has a B/P/I type, P/B
// num_ref_idx_l0_active_minus1 <= 14 and five_minus_max_num_merge_cand <= 4, B
// num_ref_idx_l1_active_minus1 <= 14. The checks are in the Rust mirror
// (v4l2_hevc.rs validate_slice_params), over the control's new_elems entries.
static int pigra_hevc_try_ctrl_slice_params(struct v4l2_ctrl *ctrl)
{
	struct pigra_hevc_ctx *const ctx = ctrl->priv;
	struct pigra_hevc_dev *const dev = ctx->dev;
	u32 bad_index = 0;
	int reason;

	reason = pigra_hevc_rs_validate_slice_params(ctrl->p_new.p_hevc_slice_params,
						     ctrl->new_elems, &bad_index);
	if (reason) {
		v4l2_warn(&dev->v4l2_dev,
			  "pigra_hevc: slice %u fails try_ctrl_slice_params check %d\n",
			  bad_index, reason);
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops pigra_hevc_slice_params_ctrl_ops = {
	.try_ctrl = pigra_hevc_try_ctrl_slice_params,
};

// The HEVC controls, entry for entry hevc_d.c:42-81. 600 is the largest number
// of slice segments per picture that H.265 allows (level 6.2). The slice array
// is V4L2_CTRL_FLAG_DYNAMIC_ARRAY, so userspace sets any length up to it.
static const struct v4l2_ctrl_config pigra_hevc_ctrls[] = {
	{
		.id  = V4L2_CID_STATELESS_HEVC_SPS,
		.ops = &pigra_hevc_sps_ctrl_ops,
	}, {
		.id  = V4L2_CID_STATELESS_HEVC_PPS,
		.ops = &pigra_hevc_pps_ctrl_ops,
	}, {
		.id  = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
	}, {
		.id  = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
	}, {
		.name  = "Slice param array",
		.id    = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
		.ops   = &pigra_hevc_slice_params_ctrl_ops, // hevc_d.c:56
		.type  = V4L2_CTRL_TYPE_HEVC_SLICE_PARAMS,
		.flags = V4L2_CTRL_FLAG_DYNAMIC_ARRAY,
		.dims  = { 600 },
	}, {
		.id  = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	}, {
		.id  = V4L2_CID_STATELESS_HEVC_START_CODE,
		.min = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_HEVC_START_CODE_NONE,
	}, {
		// What the decoder takes, for a client to query; not read by
		// the driver, as upstream (hevc_d.c:71-79).
		.id  = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	}, {
		.id  = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
		.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
		.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1,
	},
};

// Mirror of hevc_d_find_control_data (hevc_d.c:83-88): the current payload of
// a control in the per-ctx handler.
static void *pigra_hevc_find_control_data(struct pigra_hevc_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(ctx->fh.ctrl_handler, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

// Mirror of hevc_d_init_ctrls (hevc_d.c:90-118): fill the per-ctx control
// handler; on failure the handler is freed.
static int pigra_hevc_init_ctrls(struct pigra_hevc_dev *dev,
				 struct pigra_hevc_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;
	unsigned int i;

	v4l2_ctrl_handler_init(hdl, ARRAY_SIZE(pigra_hevc_ctrls));
	if (hdl->error) {
		v4l2_err(&dev->v4l2_dev,
			 "pigra_hevc: ctrl handler init failed (%d)\n",
			 hdl->error);
		return hdl->error;
	}

	for (i = 0; i < ARRAY_SIZE(pigra_hevc_ctrls); i++) {
		v4l2_ctrl_new_custom(hdl, &pigra_hevc_ctrls[i], ctx);
		if (hdl->error) {
			int err = hdl->error;

			v4l2_err(&dev->v4l2_dev,
				 "pigra_hevc: ctrl new_custom id=%#x failed (%d)\n",
				 pigra_hevc_ctrls[i].id, err);
			v4l2_ctrl_handler_free(hdl);
			return err;
		}
	}

	ctx->fh.ctrl_handler = hdl;
	v4l2_ctrl_handler_setup(hdl);
	return 0;
}

// === vb2 queue operations (hevc_d_video.c:477-677) ===
static int pigra_hevc_queue_setup(struct vb2_queue *vq, unsigned int *nbufs,
				  unsigned int *nplanes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix_fmt;
	unsigned int expected_nplanes;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		pix_fmt = &ctx->src_fmt;
		expected_nplanes = 1;
	} else {
		/* Upstream's `get_dst_fmt(ctx)` (hevc_d_video.c:489), not
		 * ctx->dst_fmt: a client that sets the SPS and never calls
		 * G_FMT/S_FMT(CAPTURE) would get buffers of the open()-time
		 * default size, while STREAMON(OUTPUT) takes the frame size
		 * from the SPS. */
		pix_fmt = pigra_hevc_get_dst_fmt(ctx);
		/* The format's plane count: 2 for NV12MT_*, 1 for NV12_*
		 * (hevc_d_video.c:188, :194); upstream's queue_setup tests the
		 * format (:494-495, :509-510). */
		expected_nplanes = pix_fmt->num_planes;
	}

	if (*nplanes) {
		// Userspace pre-specified plane count + sizes: validate. Upstream
		// checks the count only for NV12MT_* (hevc_d_video.c:494-499): a
		// single-plane CAPTURE queue takes any count whose plane 0 fits
		// (:501-502), and prepare_job refuses a frame whose buffer has
		// more than one plane ("Capture planes (%d) != 1",
		// hevc_d_h265.c:1727-1731). The OUTPUT count is checked here,
		// which upstream does not do (deviation DEV-151).
		if ((V4L2_TYPE_IS_OUTPUT(vq->type) ||
		     expected_nplanes == PIGRA_HEVC_DST_PLANES) &&
		    *nplanes != expected_nplanes)
			return -EINVAL;
		if (sizes[0] < pix_fmt->plane_fmt[0].sizeimage)
			return -EINVAL;
		if (expected_nplanes == PIGRA_HEVC_DST_PLANES &&
		    sizes[1] < pix_fmt->plane_fmt[1].sizeimage)
			return -EINVAL;
	} else {
		// Driver fills.
		*nplanes = expected_nplanes;
		sizes[0] = pix_fmt->plane_fmt[0].sizeimage;
		if (expected_nplanes == PIGRA_HEVC_DST_PLANES)
			sizes[1] = pix_fmt->plane_fmt[1].sizeimage;
	}

	return 0;
}

static int pigra_hevc_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static int pigra_hevc_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix_fmt;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pix_fmt = &ctx->src_fmt;
	else
		pix_fmt = &ctx->dst_fmt;

	/* Planes 0 and 1 on both queues, as upstream
	 * (hevc_d_video.c:561-566): past the buffer's planes vb2_plane_size is
	 * 0 and vb2_set_plane_payload a no-op (videobuf2-core.h:1227-1238,
	 * :1261-1267), and past the format's planes plane_fmt[] is zeroed
	 * (prepare_{src,dst}_format). So a single-plane format admits a 1- or
	 * 2-plane buffer and NV12MT_* a 2-plane one only. */
	for (i = 0; i < PIGRA_HEVC_DST_PLANES; i++) {
		if (vb2_plane_size(vb, i) < pix_fmt->plane_fmt[i].sizeimage)
			return -EINVAL;
		/* Upstream's payload, on both queues (hevc_d_video.c:565-566).
		 * The decoder does not read it: device_run takes the queued
		 * byte count from the vb2_v4l2_buffer copy,
		 * src->planes[0].bytesused, which this call leaves alone (vb2
		 * fills it at QBUF, videobuf2-v4l2.c:256-263, :299-306), as
		 * upstream's setup does (hevc_d_h265.c:1815, :1829).
		 * QUERYBUF/DQBUF therefore report sizeimage for OUTPUT
		 * (videobuf2-v4l2.c:510, :527 read vb->planes[]). */
		vb2_set_plane_payload(vb, i, pix_fmt->plane_fmt[i].sizeimage);
	}

	return 0;
}

static void pigra_hevc_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

// Mirror of hevc_d_queue_cleanup (hevc_d_video.c:522-540): return every buffer
// still on the queue with `state`, VB2_BUF_STATE_QUEUED after a failed start
// and VB2_BUF_STATE_ERROR at a stop.
static void pigra_hevc_queue_cleanup(struct vb2_queue *vq, enum vb2_buffer_state state)
{
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		/* Complete the request's controls before the buffer, as
		 * hevc_d_video.c:536-537 does; a NULL request is a no-op
		 * (v4l2-ctrls-request.c:331-332). Not for
		 * VB2_BUF_STATE_QUEUED (STREAMON failure): that buf_done
		 * keeps the buffer bound to its still-queued request
		 * (videobuf2-core.c:1258), and vb2's cancel later completes
		 * the controls through buf_request_complete
		 * (videobuf2-core.c:1801-1802). Completing them here too
		 * triggers the WARN at v4l2-ctrls-request.c:385, as
		 * upstream's cleanup (hevc_d_video.c:595) does.
		 * Deviation DEV-83. */
		if (state != VB2_BUF_STATE_QUEUED)
			v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
						   &ctx->hdl);
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int pigra_hevc_hwbuf_alloc(struct device *d, struct pigra_hevc_hwbuf *b,
				  size_t size, unsigned long attrs)
{
	/* Mirror hwbuf_alloc (hevc_d_h265.c:41-50). */
	b->size = size;
	b->attrs = attrs;
	b->dma = 0;
	b->cpu = dma_alloc_attrs(d, size, &b->dma, GFP_KERNEL, b->attrs);
	return b->cpu ? 0 : -ENOMEM;
}

static void pigra_hevc_hwbuf_free(struct device *d, struct pigra_hevc_hwbuf *b)
{
	/* Mirror hwbuf_free (hevc_d_h265.c:52-62). */
	if (b->cpu)
		dma_free_attrs(d, b->size, b->cpu, b->dma, b->attrs);
	memset(b, 0, sizeof(*b));
}

/* Mirror of hwbuf_realloc_new (hevc_d_h265.c:71-102), "realloc but do not
 * copy": free, then alloc at the new size; if that fails, try to re-allocate
 * the old size. PU/Coeff hold nothing the re-run needs (Phase 1 writes them
 * again from the command list), so there is no copy.
 *
 * On return b->size is what the slot holds and what dma_free_attrs must be
 * given later; 0 means nothing is allocated, which is fatal for the stream.
 */
static int pigra_hevc_hwbuf_realloc_new(struct device *d,
					struct pigra_hevc_hwbuf *b,
					size_t size)
{
	const size_t old_size = b->size;

	if (size == b->size)
		return 0;

	if (b->cpu)
		dma_free_attrs(d, b->size, b->cpu, b->dma, b->attrs);

	b->dma = 0;
	b->size = size;
	b->cpu = dma_alloc_attrs(d, b->size, &b->dma, GFP_KERNEL, b->attrs);
	if (!b->cpu) {
		b->dma = 0;
		b->size = old_size;
		b->cpu = dma_alloc_attrs(d, b->size, &b->dma, GFP_KERNEL,
					 b->attrs);
		if (!b->cpu) {
			b->size = 0;
			b->dma = 0;
			b->attrs = 0;
		}
		return -ENOMEM;
	}
	return 0;
}

/* Rust entry point for the Phase 1 pool-exhausted realloc
 * (hevc_d_h265.c:2124-2156). Called from the threaded IRQ handler, as
 * upstream's `phase1_thread`, because the GFP_KERNEL allocation may sleep. */
int pigra_hevc_c_pool_realloc(void *bufs, unsigned int slot,
			      unsigned int which, u64 new_size,
			      u64 *dma_out, u64 *size_out)
{
	struct pigra_hevc_stream_bufs *sb = bufs;
	struct pigra_hevc_hwbuf *b;
	int ret;

	if (dma_out)
		*dma_out = 0;
	if (size_out)
		*size_out = 0;
	if (!sb || !dma_out || !size_out)
		return -EINVAL;
	if (slot >= PIGRA_HEVC_P2BUF_COUNT)
		return -EINVAL;
	if (which != PIGRA_HEVC_POOL_PU && which != PIGRA_HEVC_POOL_COEFF)
		return -EINVAL;

	b = (which == PIGRA_HEVC_POOL_PU) ? &sb->pu[slot] : &sb->coeff[slot];

	ret = pigra_hevc_hwbuf_realloc_new(sb->d, b, (size_t)new_size);
	*dma_out = (u64)b->dma;
	*size_out = (u64)b->size;
	return ret;
}

/* Mirror of aux_q_alloc's hwbuf_alloc (hevc_d_h265.c:349-351): the
 * collocated-MV buffer of a CAPTURE slot is allocated the first time a frame
 * that writes MVs (s->mk_aux, :1763-1765) lands on it, not at STREAMON.
 * Upstream's attrs, DMA_ATTR_FORCE_CONTIGUOUS | DMA_ATTR_NO_KERNEL_MAPPING:
 * physically contiguous, so it comes from CMA even behind the IOMMU. */
int pigra_hevc_c_colmv_alloc(void *bufs, unsigned int slot, u64 *dma_out)
{
	struct pigra_hevc_stream_bufs *sb = bufs;
	struct pigra_hevc_hwbuf *b;
	int ret;

	if (dma_out)
		*dma_out = 0;
	if (!sb || !dma_out || slot >= PIGRA_HEVC_COLMV_POOL_SLOTS ||
	    !sb->colmv_size)
		return -EINVAL;

	b = &sb->colmv[slot];
	if (!b->cpu) {
		ret = pigra_hevc_hwbuf_alloc(sb->d, b, sb->colmv_size,
					     DMA_ATTR_FORCE_CONTIGUOUS |
					     DMA_ATTR_NO_KERNEL_MAPPING);
		if (ret) {
			/* The caller reports the frame, as upstream
			 * (hevc_d_h265.c:1945-1955); this line has the size. */
			dev_err(sb->d,
				"pigra_hevc: colmv slot %u alloc (%zu B) failed\n",
				slot, sb->colmv_size);
			memset(b, 0, sizeof(*b));
			return ret;
		}
	}
	*dma_out = (u64)b->dma;
	return 0;
}

/* Mirror of hwbuf_realloc_copy (hevc_d_h265.c:105-120) for dec_env command
 * buffer `slot`: the grow leg of cmds_check_space (:280-285) and, on an empty
 * slot, dec_env_init's hwbuf_alloc with attrs 0 (:1492-1495). The new buffer
 * first, copy, then free the old one, so a failed allocation leaves the slot
 * as it was. */
int pigra_hevc_c_cmd_realloc(void *bufs, unsigned int slot, u64 new_size,
			     void **cpu_out, u64 *dma_out)
{
	struct pigra_hevc_stream_bufs *sb = bufs;
	struct pigra_hevc_hwbuf *b;
	struct pigra_hevc_hwbuf bnew;
	int ret = 0;

	if (!sb || !cpu_out || !dma_out || slot >= PIGRA_HEVC_DEC_ENV_COUNT)
		return -EINVAL;

	b = &sb->cmd[slot];
	if (new_size > b->size) {
		if (pigra_hevc_hwbuf_alloc(sb->d, &bnew, (size_t)new_size, 0)) {
			dev_err(sb->d,
				"pigra_hevc: cmd buffer %u alloc (%llu B) failed\n",
				slot, new_size);
			ret = -ENOMEM;
		} else {
			if (b->cpu)
				memcpy(bnew.cpu, b->cpu, b->size);
			pigra_hevc_hwbuf_free(sb->d, b);
			*b = bnew;
		}
	}
	*cpu_out = b->cpu;
	*dma_out = (u64)b->dma;
	return ret;
}

static void pigra_hevc_stream_bufs_free(struct pigra_hevc_stream_bufs *sb)
{
	unsigned int i;

	if (!sb)
		return;
	/* dec_env_uninit's hwbuf_free of every de->cmd
	 * (hevc_d_h265.c:1458-1471). hwbuf_free is NULL-safe, so slots that
	 * were never allocated are fine here and below. */
	for (i = 0; i < PIGRA_HEVC_DEC_ENV_COUNT; i++)
		pigra_hevc_hwbuf_free(sb->d, &sb->cmd[i]);
	for (i = 0; i < PIGRA_HEVC_COLMV_POOL_SLOTS; i++)
		pigra_hevc_hwbuf_free(sb->d, &sb->colmv[i]);
	for (i = 0; i < PIGRA_HEVC_P2BUF_COUNT; i++) {
		pigra_hevc_hwbuf_free(sb->d, &sb->coeff[i]);
		pigra_hevc_hwbuf_free(sb->d, &sb->pu[i]);
	}
	kfree(sb);
}

/* Mirror of hevc_d_h265_start (hevc_d_h265.c:2332-2382): size the decode pools
 * from ctx->dst_fmt at OUTPUT STREAMON:
 *   wxh        = dst_fmt.width * dst_fmt.height          (:2337)
 *   coeff_size = hevc_d_round_up_size(wxh)               (:2356)
 *   pu_size    = hevc_d_round_up_size(wxh / 4)           (:2357)
 *   colmv_picsize = ALIGN(w,64) * (ALIGN(h,64) >> 4)     (:345-347)
 * PU and Coeff are allocated here, PIGRA_HEVC_P2BUF_COUNT of each; behind the
 * codec's IOMMU (bcm2712-ds.dtsi:102) they are ordinary system pages. A colmv
 * buffer is allocated when its slot is first used (aux_q_alloc, :331-365) and
 * is physically contiguous, so it comes from CMA.
 *
 * Sizes per slot:
 *                 pu        coeff     colmv
 *   1920x1088     512 KiB   2 MiB     128 KiB
 *   3840x2160     2 MiB     8 MiB     510 KiB
 *   4096x4096     6 MiB     24 MiB    1 MiB
 */
static int pigra_hevc_stream_bufs_alloc(struct pigra_hevc_ctx *ctx)
{
	struct pigra_hevc_dev *dev = ctx->dev;
	struct device *d = dev->v4l2_dev.dev;
	struct pigra_hevc_stream_desc desc = { 0 };
	struct pigra_hevc_stream_bufs *sb;
	u32 w, h;
	size_t wxh, colmv_sz, pu_slot_sz, coeff_slot_sz;
	unsigned int i;
	int idx;
	int ret;

	if (dev->pools_leaked) {
		v4l2_err(&dev->v4l2_dev,
			 "pigra_hevc: STREAMON rejected — pools leaked by an earlier wedged stream of this bind; rebind the device (driver unbind/bind or module reload) to clear\n");
		return -EBUSY;
	}
	/* vb2 never starts a started queue; a live handle here is a bug. */
	if (WARN_ON(ctx->bufs || ctx->rs_stream))
		return -EBUSY;

	/* dst_fmt still holds the open()-time default if userspace never set
	 * a CAPTURE format; derive it again from the bound SPS. (Upstream's
	 * h265_start reads ctx->dst_fmt as it stands, hevc_d_h265.c:2337, and
	 * it is zero until a get_dst_fmt.) With CAPTURE buffers already there
	 * this keeps the format they were sized from, so the pools match the
	 * buffers. */
	pigra_hevc_get_dst_fmt(ctx);
	w = ctx->dst_fmt.width;
	h = ctx->dst_fmt.height;
	if (!w || !h || w > PIGRA_HEVC_MAX_WIDTH || h > PIGRA_HEVC_MAX_HEIGHT)
		return -EINVAL;
	wxh = (size_t)w * h;
	colmv_sz = (size_t)PIGRA_HEVC_ALIGN_UP(w, 64U) *
		   (PIGRA_HEVC_ALIGN_UP(h, 64U) >> 4);
	pu_slot_sz = pigra_hevc_round_up_size(wxh / 4);
	coeff_slot_sz = pigra_hevc_round_up_size(wxh);

	sb = kzalloc(sizeof(*sb), GFP_KERNEL);
	if (!sb)
		return -ENOMEM;
	sb->d = d;
	sb->colmv_size = colmv_sz;
	for (i = 0; i < PIGRA_HEVC_P2BUF_COUNT; i++) {
		/* Upstream attrs, hevc_d_h265.c:2360-2361, :2367-2368. */
		ret = pigra_hevc_hwbuf_alloc(d, &sb->pu[i], pu_slot_sz,
					     DMA_ATTR_NO_KERNEL_MAPPING);
		if (ret) {
			/* hevc_d_h265.c:2362-2364 */
			v4l2_err(&dev->v4l2_dev,
				 "Failed to alloc %#zx PU%u buffer\n",
				 pu_slot_sz, i);
			goto fail;
		}
		ret = pigra_hevc_hwbuf_alloc(d, &sb->coeff[i], coeff_slot_sz,
					     DMA_ATTR_NO_KERNEL_MAPPING);
		if (ret) {
			/* hevc_d_h265.c:2369-2371 */
			v4l2_err(&dev->v4l2_dev,
				 "Failed to alloc %#zx Coeff%u buffer\n",
				 coeff_slot_sz, i);
			goto fail;
		}
		desc.pu_dma[i] = sb->pu[i].dma;
		desc.coeff_dma[i] = sb->coeff[i].dma;
	}

	desc.width = w;
	desc.height = h;
	desc.pu_size = pu_slot_sz;
	desc.coeff_size = coeff_slot_sz;
	desc.colmv_slot_size = colmv_sz;

	/* rs_h265_start uses this bind's clock and module statics, so it runs
	 * only while the bind is live (the liveness gate after struct
	 * pigra_hevc_dev). */
	idx = pigra_hevc_live_enter(dev);
	if (idx < 0) {
		pigra_hevc_live_refused(dev, "STREAMON");
		ret = idx;
		goto fail;
	}
	ret = pigra_hevc_rs_h265_start(ctx, sb, &desc, &ctx->rs_stream);
	pigra_hevc_live_exit(idx);
	if (ret)
		goto fail;
	ctx->bufs = sb;

	/* Once per STREAMON; no colmv slot is allocated yet. */
	v4l2_info(&dev->v4l2_dev,
		  "pigra_hevc: stream pools %ux%u pu=%u x %zuK coeff=%u x %zuK colmv=lazy x %zuK\n",
		  w, h,
		  (unsigned int)PIGRA_HEVC_P2BUF_COUNT, pu_slot_sz / 1024,
		  (unsigned int)PIGRA_HEVC_P2BUF_COUNT, coeff_slot_sz / 1024,
		  colmv_sz / 1024);
	return 0;

fail:
	ctx->rs_stream = NULL;
	pigra_hevc_stream_bufs_free(sb);
	return ret;
}

// Mirror of hevc_d_start_streaming (hevc_d_video.c:571-597).
static int pigra_hevc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vq);
	struct pigra_hevc_dev *dev = ctx->dev;
	int ret = 0;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		// Allocates the stream's pools, then pigra_hevc_rs_h265_start
		// takes the stream's runtime PM reference. Upstream takes the
		// reference first (hevc_d_video.c:580-584). STREAMOFF returns
		// it once the stream's jobs are gone (:606).
		ret = pigra_hevc_stream_bufs_alloc(ctx);
		if (ret)
			goto fail_cleanup;
	}

	return 0;

fail_cleanup:
	v4l2_err(&dev->v4l2_dev,
		 "pigra_hevc: start_streaming qtype=%d FAIL (%d)\n",
		 vq->type, ret);
	pigra_hevc_queue_cleanup(vq, VB2_BUF_STATE_QUEUED);
	return ret;
}

// Mirror of hevc_d_stop_streaming (hevc_d_video.c:599-614).
static void pigra_hevc_stop_streaming(struct vb2_queue *vq)
{
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		// Mirror of hevc_d_h265_stop (hevc_d_h265.c:2324-2330): wait
		// for the in-flight HW work, then free the stream pools. The
		// wait is bounded; on a timeout the Rust side returns -EBUSY
		// and the buffers are leaked, because the Argon may still
		// write to them. Upstream's hevc_d_h265_sync waits without a
		// bound (:2292-2301): deviation DEV-82.
		if (ctx->bufs) {
			struct pigra_hevc_dev *dev = ctx->dev;
			int idx = pigra_hevc_live_enter(dev);
			int ret;

			if (idx >= 0) {
				ret = pigra_hevc_rs_h265_stop(ctx, ctx->rs_stream);
				pigra_hevc_live_exit(idx);
			} else {
				/* The bind is gone: a close or STREAMOFF after the
				 * unbind. Its remove returned the stream's power
				 * reference and completes every queued job; wait for
				 * this stream's jobs to be gone, then free the
				 * pools. No module static is touched, because they
				 * may belong to the next bind. */
				ret = pigra_hevc_rs_h265_stop_unbound(ctx->rs_stream);
				v4l2_info(&dev->v4l2_dev,
					  "pigra-hevc: bind#%u STREAMOFF after unbind: %s\n",
					  dev->bind_id,
					  ret ? "jobs still live" : "jobs gone, stream pools freed");
			}
			if (ret == 0) {
				pigra_hevc_stream_bufs_free(ctx->bufs);
			} else {
				v4l2_err(&ctx->dev->v4l2_dev,
					 "pigra_hevc: stop drain timed out — leaking stream pools\n");
				ctx->dev->pools_leaked = true;
			}
			ctx->bufs = NULL;
			ctx->rs_stream = NULL;
		}
	}

	pigra_hevc_queue_cleanup(vq, VB2_BUF_STATE_ERROR);
	vb2_wait_for_all_buffers(vq);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);
}

// Mirror of hevc_d_buf_request_complete (hevc_d_video.c:624-629): vb2 calls it
// for a buffer it cancels while the buffer's request is still queued.
static void pigra_hevc_buf_request_complete(struct vb2_buffer *vb)
{
	struct pigra_hevc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->hdl);
}

static const struct vb2_ops pigra_hevc_qops = {
	.queue_setup            = pigra_hevc_queue_setup,
	.buf_prepare            = pigra_hevc_buf_prepare,
	.buf_queue              = pigra_hevc_buf_queue,
	.buf_out_validate       = pigra_hevc_buf_out_validate,
	.buf_request_complete   = pigra_hevc_buf_request_complete,
	.start_streaming        = pigra_hevc_start_streaming,
	.stop_streaming         = pigra_hevc_stop_streaming,
};

// Mirror of hevc_d_queue_init (hevc_d_video.c:641-677).
static int pigra_hevc_queue_init(void *priv, struct vb2_queue *src_vq,
				 struct vb2_queue *dst_vq)
{
	struct pigra_hevc_ctx *ctx = priv;
	int ret;

	src_vq->type              = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes          = VB2_MMAP | VB2_DMABUF;
	src_vq->dma_attrs         = DMA_ATTR_NO_KERNEL_MAPPING;
	src_vq->drv_priv          = ctx;
	/* The m2m core links every buffer through struct v4l2_m2m_buffer
	 * (v4l2-mem2mem.c:1292-1303, container_of on vb), so the allocation
	 * must be at least that size and not a bare vb2_v4l2_buffer. Upstream's
	 * struct hevc_d_buffer is that struct (hevc_d.h:79-81,
	 * hevc_d_video.c:651).
	 */
	src_vq->buf_struct_size   = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops               = &pigra_hevc_qops;
	src_vq->mem_ops           = &vb2_dma_contig_memops;
	src_vq->timestamp_flags   = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock              = &ctx->ctx_mutex;
	src_vq->dev               = ctx->dev->v4l2_dev.dev;
	/* The stateless API queues OUTPUT buffers through requests; without
	 * these flags vb2 refuses a QBUF with V4L2_BUF_FLAG_REQUEST_FD
	 * (hevc_d_video.c:657-658). */
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type              = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes          = VB2_MMAP | VB2_DMABUF;
	/*
	 * Upstream's attrs (hevc_d_video.c:666). Do not add
	 * DMA_ATTR_FORCE_CONTIGUOUS: without it the pages behind the codec's
	 * IOMMU are spread over the NUMA nodes, while CMA lies in node 0
	 * alone, and decoding into buffers from CMA was measured 5-18 %
	 * slower.
	 */
	dst_vq->dma_attrs         = DMA_ATTR_NO_KERNEL_MAPPING;
	dst_vq->drv_priv          = ctx;
	/* As for src_vq above (hevc_d_video.c:668). */
	dst_vq->buf_struct_size   = sizeof(struct v4l2_m2m_buffer);
	dst_vq->min_queued_buffers = 1;
	dst_vq->ops               = &pigra_hevc_qops;
	dst_vq->mem_ops           = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags   = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock              = &ctx->ctx_mutex;
	dst_vq->dev               = ctx->dev->v4l2_dev.dev;

	return vb2_queue_init(dst_vq);
}

// === M2M ops ===

// Mirror of hevc_d_device_run (hevc_d_h265.c:2570-2622): collects the controls
// and the buffers' DMA addresses, hands them to pigra_hevc_rs_arm_async, which
// queues the job and arms Phase 1, and returns. Phase 1 / Phase 2 completion
// runs from the threaded IRQ handler in irq.rs.
static void pigra_hevc_device_run(void *priv)
{
	struct pigra_hevc_ctx *ctx = priv;
	struct pigra_hevc_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src, *dst;
	struct media_request *src_req;
	const void *sps, *pps, *dec, *scaling;
	const struct v4l2_ctrl *slices_ctrl;
	const void *slices = NULL;
	u32 slice_elems = 0;
	dma_addr_t src_dma = 0;
	dma_addr_t dst_dma_y = 0;
	dma_addr_t dst_dma_uv = 0;
	u32 src_size = 0;
	struct vb2_queue *cap_vq;
	struct v4l2_pix_format_mplane dst_fmt;
	struct pigra_hevc_dst_desc dst_desc;
	int idx;
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src || !dst) {
		v4l2_err(&dev->v4l2_dev,
			 "pigra_hevc: device_run with no src/dst buf\n");
		/* Nothing removed; nothing to buf_done. Only signal the m2m
		 * core that this job attempt is over so the queue can drain. */
		v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}
	src_req = src->vb2_buf.req_obj.req;

	/* Take the buffers off the m2m queues, as hevc_d_h265_trigger does
	 * (hevc_d_h265.c:2400-2401): job_finish may run before the frame is
	 * decoded, and the next device_run must not find them there. The
	 * request-controls setup below uses only src_req and ctx->hdl, not the
	 * queues. */
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	/* Apply the request's controls (hevc_d_h265.c:2583-2584). A payload a
	 * try_ctrl hook rejects ends up here; upstream's `fail` leg prints
	 * nothing, so the cause is logged here. */
	if (src_req && v4l2_ctrl_request_setup(src_req, &ctx->hdl)) {
		pigra_hevc_err_ratelimited(&dev->v4l2_dev,
					   "pigra_hevc: v4l2_ctrl_request_setup rejected the request, dropping frame\n");
		goto fail;
	}

	sps     = pigra_hevc_find_control_data(ctx, V4L2_CID_STATELESS_HEVC_SPS);
	pps     = pigra_hevc_find_control_data(ctx, V4L2_CID_STATELESS_HEVC_PPS);
	dec     = pigra_hevc_find_control_data(ctx, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
	scaling = pigra_hevc_find_control_data(ctx, V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
	slices_ctrl = v4l2_ctrl_find(ctx->fh.ctrl_handler,
				     V4L2_CID_STATELESS_HEVC_SLICE_PARAMS);
	if (slices_ctrl && slices_ctrl->elems) {
		slices = slices_ctrl->p_cur.p;
		slice_elems = slices_ctrl->elems;
	}

	/* hevc_d_h265.c:2605. The KEYFRAME/PFRAME/BFRAME flags are not copied. */
	v4l2_m2m_buf_copy_metadata(src, dst);

	src_dma = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dst_dma_y = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	/* Plane 1 is the interleaved CbCr plane of NV12MT_{,10_}COL128
	 * (hevc_d_h265.c:1660-1661). A single-plane buffer has no plane 1, and
	 * vb2_dma_contig_plane_dma_addr would then dereference the NULL cookie
	 * vb2_plane_cookie returns (videobuf2-dma-contig.h:19-25,
	 * videobuf2-core.c:1215-1216). So plane 1 is read only when the buffer
	 * has it; else it is 0, which prepare_job refuses for a 2-plane format
	 * ("failed to map dst buffer") and ignores for a single-plane one,
	 * whose chroma is luma + height * 128 (:1669-1670). */
	if (dst->vb2_buf.num_planes >= PIGRA_HEVC_DST_PLANES)
		dst_dma_uv = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 1);
	/* The byte count userspace queued, from where upstream's setup reads
	 * it: run->src->planes[0].bytesused (hevc_d_h265.c:1815, :1829), the
	 * vb2_v4l2_buffer copy vb2 fills at QBUF (videobuf2-v4l2.c:256-263,
	 * :299-306; a 0 becomes the plane length, neither driver sets
	 * allow_zero_bytesused). It must not be the vb2_buffer payload:
	 * buf_prepare sets that one to sizeimage (hevc_d_video.c:565), and
	 * BFNUM needs the size of the slice data. */
	src_size = src->planes[0].bytesused;

	/* The CAPTURE queue, for pigra_hevc_c_resolve_dpb to find reference
	 * buffers by timestamp. */
	cap_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				 V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	/* Complete the request's controls before the hardware is armed, in
	 * upstream's order: v4l2_ctrl_request_complete (hevc_d_h265.c:2611),
	 * then hevc_d_h265_trigger (:2613). pigra_hevc_rs_arm_async is both
	 * setup and trigger: it starts Phase 1 (submit.rs arm_p1_job) and may
	 * call v4l2_m2m_job_finish early (try_issue_finish) before it returns,
	 * so anything done after it races the IRQ thread. That thread ends the
	 * job with media_request_manual_complete, which WARNs
	 * (mc-request.c:528) unless both request objects, the OUTPUT buffer's
	 * and this control handler's, are complete. Phase 1 of a small frame,
	 * and every Phase 1 error, ends microseconds after the start.
	 *
	 * The control payloads read above are the handler's current values
	 * (p_cur), which this call only copies into the request
	 * (v4l2-ctrls-request.c:360-382), so arm_async may still read them.
	 * The next device_run cannot overwrite them before the job_finish
	 * inside arm_async.
	 */
	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->hdl);

	/* The live ctx->dst_fmt and this frame's CAPTURE buffer, as
	 * hevc_d_h265_setup reads them (hevc_d_h265.c:1653-1740): prepare_job
	 * checks bit depth vs pixelformat, SPS size vs capture size and the
	 * plane count/lengths vs sizeimage before anything is armed.
	 * `dst->planes[]` is the vb2_v4l2_buffer copy upstream reads
	 * (run->dst->planes[i].length, :1714-1715, :1732). ctx->dst_fmt is read
	 * once, into `dst_fmt`: a get_dst_fmt from G_FMT or
	 * CREATE_BUFS(CAPTURE) may store another format meanwhile (device_run
	 * holds neither of their locks), so the checks, the stride and the
	 * failure line below all use this one copy. */
	dst_fmt = ctx->dst_fmt;
	dst_desc = (struct pigra_hevc_dst_desc) {
		.pixelformat = dst_fmt.pixelformat,
		.width = dst_fmt.width,
		.height = dst_fmt.height,
		.num_planes = dst->vb2_buf.num_planes,
		.bytesperline0 = dst_fmt.plane_fmt[0].bytesperline,
		.length = { dst->planes[0].length, dst->planes[1].length },
		.sizeimage = { dst_fmt.plane_fmt[0].sizeimage,
			       dst_fmt.plane_fmt[1].sizeimage },
	};
	/* arm_async reaches the module statics (queue, banks), so it runs only
	 * for the live bind. A frame the gate refuses takes the ERROR leg
	 * below: a device_run after the unbind comes from a request fd or the
	 * m2m job_work, and its buffers must still be returned. The job queue
	 * is out of reach then, so it does not wait for an older frame the
	 * unbind is still draining. */
	idx = pigra_hevc_live_enter(dev);
	if (idx < 0) {
		pigra_hevc_live_refused(dev, "device_run");
		ret = idx;
	} else {
		ret = pigra_hevc_rs_arm_async(
			(void *)ctx, ctx->rs_stream, src, dst, src_req, (void *)cap_vq,
			sps, pps, dec, scaling, slices,
			slice_elems, (u64)src_dma, (u64)dst_dma_y, (u64)dst_dma_uv,
			src_size, &dst_desc);
		if (ret) {
			/* Every path that abandons a frame logs it, as
			 * upstream does at each `goto fail`. The Rust checks
			 * print the offending values (reject_warn!); this line
			 * adds the errno and the frame. Rate-limited because
			 * it can fire per frame. A liveness-gate refusal is
			 * logged by pigra_hevc_live_refused. */
			pigra_hevc_err_ratelimited(&dev->v4l2_dev,
						   "pigra_hevc: arm_async failed (%d), dropping frame: %ux%u slices=%u bytesused=%u fmt=%#x\n",
						   ret, dst_fmt.width,
						   dst_fmt.height, slice_elems,
						   src_size, dst_fmt.pixelformat);
			/* Upstream completes it in order (hevc_d_h265.c:2392,
			 * :2239-2242). Once it is queued the IRQ thread may
			 * complete it at any time: ctx, the buffers and the
			 * request are not ours any more. */
			if (pigra_hevc_rs_queue_refused(ctx, ctx->rs_stream,
							src, dst, src_req))
				ret = 0;
		}
		pigra_hevc_live_exit(idx);
	}

	if (ret) {
		/* The buffers are off the queues, so each is completed here
		 * and job_finish is called separately. Upstream's fail leg
		 * completes the controls first (hevc_d_h265.c:2618-2620);
		 * that was done above, before the arm. */
		vb2_buffer_done(&src->vb2_buf, VB2_BUF_STATE_ERROR);
		vb2_buffer_done(&dst->vb2_buf, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
		if (src_req)
			media_request_manual_complete(src_req);
		return;
	}

	/* The IRQ thread completes the buffers and the request: src after
	 * Phase 1 (ACTIVE1), dst and the request after Phase 2 (ACTIVE2). */
	return;

fail:
	/* v4l2_ctrl_request_setup failed, with src/dst already off the queues.
	 * The order of upstream's fail leg (hevc_d_h265.c:2616-2621): the
	 * controls, the buffers and job_finish, then
	 * media_request_manual_complete, which WARNs if an object of the
	 * request is still incomplete (mc-request.c:528). */
	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->hdl);
	vb2_buffer_done(&src->vb2_buf, VB2_BUF_STATE_ERROR);
	vb2_buffer_done(&dst->vb2_buf, VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
	if (src_req)
		media_request_manual_complete(src_req);
}

/* Mirror of upstream's DPB lookup (hevc_d_h265.c:1899-1934); v4l2_shim.h has
 * the contract. A buffer without a plane 1 (single-plane NV12_{,10_}COL128)
 * gets a chroma of 0 here, because vb2_dma_contig_plane_dma_addr would
 * dereference the NULL cookie (videobuf2-core.c:1215-1216); the caller takes
 * its chroma from luma + height * 128, as upstream (:1931-1933). A miss is
 * reported by the caller (submit.rs `arm_async_inner`), which holds the slice
 * lists upstream's "Missing inuse DPB ent" test needs (`s->idx_inuse`,
 * :1902-1912).
 */
int pigra_hevc_c_resolve_dpb(
	struct vb2_queue *cap_vq,
	const u64 *dpb_timestamps,
	u8 num_active,
	u64 *out_luma_dma,
	u64 *out_chroma_dma,
	u32 *out_indices)
{
	u8 i;

	if (!cap_vq || !dpb_timestamps || !out_luma_dma || !out_chroma_dma ||
	    !out_indices)
		return -EINVAL;
	if (num_active > 16U)
		return -EINVAL;

	for (i = 0; i < num_active; i++) {
		struct vb2_buffer *vb =
			vb2_find_buffer(cap_vq, dpb_timestamps[i]);

		if (!vb) {
			out_luma_dma[i] = 0;
			out_chroma_dma[i] = 0;
			/* No buffer: past every valid index. */
			out_indices[i] = (u32)~0U;
			continue;
		}
		out_luma_dma[i] = (u64)vb2_dma_contig_plane_dma_addr(vb, 0);
		out_chroma_dma[i] = vb->num_planes >= PIGRA_HEVC_DST_PLANES ?
			(u64)vb2_dma_contig_plane_dma_addr(vb, 1) : 0;
		out_indices[i] = (u32)vb->index;
	}
	return 0;
}

/* The colmv slot of a CAPTURE buffer is its vb2 index. */
u32 pigra_hevc_c_vb_index(void *vb)
{
	if (!vb)
		return (u32)~0U;
	return (u32)((struct vb2_v4l2_buffer *)vb)->vb2_buf.index;
}

/* === Async completion helpers, called from the Rust threaded IRQ handler. */

void pigra_hevc_c_buf_done(void *vb, int state)
{
	if (!vb)
		return;
	vb2_buffer_done(&((struct vb2_v4l2_buffer *)vb)->vb2_buf,
			(enum vb2_buffer_state)state);
}

void pigra_hevc_c_job_finish(void *pigra_ctx)
{
	struct pigra_hevc_ctx *ctx = (struct pigra_hevc_ctx *)pigra_ctx;

	if (!ctx)
		return;
	v4l2_m2m_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx);
}

void pigra_hevc_c_media_request_complete(void *req)
{
	struct media_request *r = (struct media_request *)req;

	if (!r)
		return;
	/* media_request_manual_complete requires every object bound to the
	 * request to be complete (mc-request.c:523-528) and only WARNs when
	 * one is not; this line names the condition. The counter is read
	 * without req->lock because it is only a diagnostic: the one writer
	 * that can run here is an object completing in parallel, which is the
	 * defect being reported. */
	if (r->num_incomplete_objects)
		pr_err_ratelimited("pigra_hevc: manual complete with %u incomplete request object(s)\n",
				   r->num_incomplete_objects);
	media_request_manual_complete(r);
}

/* The values v4l2.rs has for these constants; with other values the IRQ
 * handler would complete buffers with the wrong state. */
_Static_assert(VB2_BUF_STATE_DONE  == 5, "VB2_BUF_STATE_DONE mirror drift");
_Static_assert(VB2_BUF_STATE_ERROR == 6, "VB2_BUF_STATE_ERROR mirror drift");

static const struct v4l2_m2m_ops pigra_hevc_m2m_ops = {
	.device_run = pigra_hevc_device_run,
};

// === fops open/release (hevc_d.c:120-176) ===

static int pigra_hevc_open(struct file *file)
{
	struct pigra_hevc_dev *dev = video_drvdata(file);
	struct pigra_hevc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mutex_init(&ctx->ctx_mutex);
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	ctx->dev = dev;

	// Default formats, so that G_FMT before any S_FMT returns valid ones;
	// pigra_hevc_get_dst_fmt derives the CAPTURE one from the SPS later.
	pigra_hevc_init_src_fmt(&ctx->src_fmt);
	ctx->dst_fmt = pigra_hevc_init_dst_fmt(ctx);
	ctx->dst_fmt_set = 0;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					    pigra_hevc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free;
	}

	// After m2m_ctx_init and before v4l2_fh_add (hevc_d.c:136-152).
	ret = pigra_hevc_init_ctrls(dev, ctx);
	if (ret)
		goto err_ctx;

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctx:
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
err_free:
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->ctx_mutex);
	kfree(ctx);
	return ret;
}

static int pigra_hevc_release(struct file *file)
{
	struct pigra_hevc_ctx *ctx = pigra_hevc_file2ctx(file);

	// The m2m ctx goes first (hevc_d.c:168-173): v4l2_m2m_ctx_release waits
	// for a running job and releases both vb2 queues, which cancels their
	// still-queued request buffers (videobuf2-core.c:2761, :1801-1802), and
	// pigra_hevc_buf_request_complete then uses ctx->hdl. The control
	// handler must be freed after that.
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->hdl);
	mutex_destroy(&ctx->ctx_mutex);
	kfree(ctx);
	return 0;
}

// === ioctl_ops ===

static int pigra_hevc_vidioc_querycap(struct file *file, void *priv,
				      struct v4l2_capability *cap)
{
	strscpy(cap->driver, "pigra_hevc", sizeof(cap->driver));	/* deviation DEV-102 */
	strscpy(cap->card, "pigra HEVC dec", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info),
		 "platform:pigra_hevc");
	return 0;
}

// Mirror hevc_d_enum_framesizes (hevc_d_video.c:215-233).
static int pigra_hevc_enum_framesizes(struct file *file, void *priv,
				      struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (fsize->pixel_format != V4L2_PIX_FMT_HEVC_SLICE)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = PIGRA_HEVC_MIN_WIDTH;
	fsize->stepwise.max_width = PIGRA_HEVC_MAX_WIDTH;
	fsize->stepwise.step_width = PIGRA_HEVC_SIZE_STEP;
	fsize->stepwise.min_height = PIGRA_HEVC_MIN_HEIGHT;
	fsize->stepwise.max_height = PIGRA_HEVC_MAX_HEIGHT;
	fsize->stepwise.step_height = PIGRA_HEVC_SIZE_STEP;

	return 0;
}

static int pigra_hevc_enum_fmt_vid_out(struct file *file, void *priv,
				       struct v4l2_fmtdesc *f)
{
	if (f->index == 0) {
		f->pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
		return 0;
	}
	return -EINVAL;
}

static int pigra_hevc_enum_fmt_vid_cap(struct file *file, void *priv,
				       struct v4l2_fmtdesc *f)
{
	struct pigra_hevc_ctx *const ctx = pigra_hevc_file2ctx(file);
	// Mirror of hevc_d_enum_fmt_vid_cap (hevc_d_video.c:321-333): only the
	// formats prepare_job accepts.
	const u32 pf = pigra_hevc_dst_pixelformat(ctx, f->index);

	if (pf == 0)
		return -EINVAL;

	f->pixelformat = pf;
	return 0;
}

static int pigra_hevc_g_fmt_vid_out(struct file *file, void *priv,
				    struct v4l2_format *f)
{
	struct pigra_hevc_ctx *ctx = pigra_hevc_file2ctx(file);

	f->fmt.pix_mp = ctx->src_fmt;
	return 0;
}

static int pigra_hevc_g_fmt_vid_cap(struct file *file, void *priv,
				    struct v4l2_format *f)
{
	struct pigra_hevc_ctx *ctx = pigra_hevc_file2ctx(file);

	// Derived from the SPS unless userspace has set a format
	// (hevc_d_video.c:355). GStreamer never sets one: it would size its
	// buffers for the 1920x1088 default. When the output geometry does not
	// match the SPS size in the framesize register, Phase 2 stops without
	// an ACTIVE2 interrupt.
	f->fmt.pix_mp = *pigra_hevc_get_dst_fmt(ctx);
	return 0;
}

static int pigra_hevc_try_fmt_vid_out(struct file *file, void *priv,
				      struct v4l2_format *f)
{
	pigra_hevc_coerce_src(&f->fmt.pix_mp);
	return 0;
}

static int pigra_hevc_try_fmt_vid_cap(struct file *file, void *priv,
				      struct v4l2_format *f)
{
	struct pigra_hevc_ctx *ctx = pigra_hevc_file2ctx(file);
	u32 pixelformat;
	unsigned int i;

	// Mirror of hevc_d_try_fmt_vid_cap (hevc_d_video.c:368-392). Keep the
	// requested pixelformat if it is one ENUM_FMT lists (else 0, which
	// prepare_dst_format turns into its default), keep the
	// requested colorimetry unless it is DEFAULT (then take OUTPUT's), and
	// keep the requested width/height (clamped + aligned).
	for (i = 0; (pixelformat = pigra_hevc_dst_pixelformat(ctx, i)) != 0; i++) {
		if (f->fmt.pix_mp.pixelformat == pixelformat)
			break;
	}

	if (f->fmt.pix_mp.colorspace == V4L2_COLORSPACE_DEFAULT)
		pigra_hevc_copy_color(&f->fmt.pix_mp, &ctx->src_fmt);

	f->fmt.pix_mp.pixelformat = pixelformat;
	pigra_hevc_prepare_dst_format(&f->fmt.pix_mp);
	return 0;
}

static int pigra_hevc_s_fmt_vid_out(struct file *file, void *priv,
				    struct v4l2_format *f)
{
	struct pigra_hevc_ctx *ctx = pigra_hevc_file2ctx(file);
	struct vb2_queue *vq;
	int ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	/* Only while streaming, and an explicit CAPTURE format stays: the coded
	 * size may change between two streams of one client
	 * (hevc_d_video.c:430-437). A new sizeimage above the existing OUTPUT
	 * buffers is caught by buf_prepare. */
	if (vb2_is_streaming(vq))
		return -EBUSY;

	ret = pigra_hevc_try_fmt_vid_out(file, priv, f);
	if (ret)
		return ret;

	ctx->src_fmt = f->fmt.pix_mp;

	/* Propagate colorspace information to capture (hevc_d_video.c:439-440). */
	pigra_hevc_copy_color(&ctx->dst_fmt, &f->fmt.pix_mp);
	return 0;
}

static int pigra_hevc_s_fmt_vid_cap(struct file *file, void *priv,
				    struct v4l2_format *f)
{
	struct pigra_hevc_ctx *ctx = pigra_hevc_file2ctx(file);
	struct vb2_queue *vq;
	int ret;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = pigra_hevc_try_fmt_vid_cap(file, priv, f);
	if (ret)
		return ret;

	ctx->dst_fmt = f->fmt.pix_mp;
	ctx->dst_fmt_set = 1;
	return 0;
}

static const struct v4l2_ioctl_ops pigra_hevc_ioctl_ops = {
	.vidioc_querycap                = pigra_hevc_vidioc_querycap,
	.vidioc_enum_framesizes         = pigra_hevc_enum_framesizes,

	.vidioc_enum_fmt_vid_cap        = pigra_hevc_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap_mplane    = pigra_hevc_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap_mplane  = pigra_hevc_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap_mplane    = pigra_hevc_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out        = pigra_hevc_enum_fmt_vid_out,
	.vidioc_g_fmt_vid_out_mplane    = pigra_hevc_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out_mplane  = pigra_hevc_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out_mplane    = pigra_hevc_s_fmt_vid_out,

	.vidioc_reqbufs                 = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf                = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf                    = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf                   = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf             = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs             = v4l2_m2m_ioctl_create_bufs,
	.vidioc_remove_bufs             = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_expbuf                  = v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon                = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff               = v4l2_m2m_ioctl_streamoff,

	// hevc_d_video.c:470-471. The helpers (v4l2-mem2mem.c:1560-1611) accept
	// only V4L2_DEC_CMD_FLUSH, with which a client releases a CAPTURE
	// buffer held by V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF.
	.vidioc_try_decoder_cmd         = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
	.vidioc_decoder_cmd             = v4l2_m2m_ioctl_stateless_decoder_cmd,

	// Control-change events (hevc_d_video.c:473-474).
	.vidioc_subscribe_event         = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event       = v4l2_event_unsubscribe,
};

// .owner pins the module while a /dev/videoN fd is open, so the release
// callbacks an fd's close runs are never in unloaded module text.
static const struct v4l2_file_operations pigra_hevc_fops = {
	.owner          = THIS_MODULE,
	.open           = pigra_hevc_open,
	.release        = pigra_hevc_release,
	.poll           = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap           = v4l2_m2m_fop_mmap,
};

// video_device.release: the v4l2-dev core calls it after
// video_unregister_device, when all open fds are closed. Frees what
// pigra_hevc_video_device_alloc allocated.
static void pigra_hevc_video_device_release_cb(struct video_device *vfd)
{
	kfree(vfd);
}

/* === Decode watchdog (v4l2_shim.h has the rationale) ===
 * One per module, because the BCM2712 has one decoder node and probe refuses a
 * second instance. `ready` limits schedule/cancel to the
 * dev_alloc..dev_unbind lifetime, so that no probe-failure path uses an
 * uninitialised delayed_work. That lifetime ends at remove
 * (pigra_hevc_dev_unbind) and not at the bind's last release: a release that
 * runs after the next probe must not disarm the next bind's watchdog. */
static struct delayed_work pigra_hevc_watchdog_work;
static bool pigra_hevc_watchdog_ready;

static void pigra_hevc_watchdog_fn(struct work_struct *work)
{
	/* The decision, the recovery and the completion are in submit.rs,
	 * which null-checks every module static it touches, so an expiry that
	 * races a teardown is safe. */
	pigra_hevc_rs_watchdog_expired();
}

void pigra_hevc_c_watchdog_schedule(unsigned int delay_ms)
{
	if (!READ_ONCE(pigra_hevc_watchdog_ready))
		return;
	schedule_delayed_work(&pigra_hevc_watchdog_work,
			      msecs_to_jiffies(delay_ms));
}

void pigra_hevc_c_watchdog_cancel(void)
{
	if (!READ_ONCE(pigra_hevc_watchdog_ready))
		return;
	/* Not _sync: every caller holds the in-flight queue mutex the expiry
	 * takes (v4l2_shim.h). */
	cancel_delayed_work(&pigra_hevc_watchdog_work);
}

/*
 * Runs from the last v4l2_device_put of a bind (v4l2-device.c:45-57):
 * remove's (pigra_hevc_dev_unbind) or the core's at the last close of
 * /dev/videoN (v4l2-dev.c:220-229), whichever comes later, so every close and
 * every admitted ioctl has finished with this memory. The release order of the
 * media test drivers (vim2m.c:1472-1480, visl-core.c:281-290,
 * vicodec-core.c:2099-2112): v4l2_device_unregister, v4l2_m2m_release,
 * media_device_cleanup, the struct. A probe that unwinds reaches it through
 * the same put, with the pieces it never built still NULL / 0.
 *
 * A request fd that outlives the last video fd still points here (a client's
 * exit closes its fds in table order, the video fd usually first): the state
 * is parked instead (pigra_hevc_parked) and freed by the next probe or remove
 * once that fd is closed.
 */
static void pigra_hevc_free(struct pigra_hevc_dev *hd)
{
	v4l2_device_unregister(&hd->v4l2_dev);
	if (hd->m2m_dev)
		v4l2_m2m_release(hd->m2m_dev);
	if (hd->mdev_inited)
		media_device_cleanup(&hd->mdev);
	mutex_destroy(&hd->dev_mutex);
	kfree(hd);
}

static void pigra_hevc_v4l2_dev_release(struct v4l2_device *v4l2_dev)
{
	struct pigra_hevc_dev *hd =
		container_of(v4l2_dev, struct pigra_hevc_dev, v4l2_dev);
	int requests = atomic_read(&hd->mdev.num_requests);

	if (requests) {
		__module_get(THIS_MODULE);
		mutex_lock(&pigra_hevc_parked_lock);
		list_add_tail(&hd->parked, &pigra_hevc_parked);
		mutex_unlock(&pigra_hevc_parked_lock);
		v4l2_warn(v4l2_dev,
			  "pigra-hevc: bind#%u released with %d live request fd(s) (current bind#%u): refused_after_unbind=%d error_at_unbind=%u, state parked until they close, module pinned\n",
			  hd->bind_id, requests, pigra_hevc_live_bind_id(),
			  atomic_read(&hd->refused_after_unbind), hd->error_at_unbind);
		return;
	}
	v4l2_info(v4l2_dev,
		  "pigra-hevc: bind#%u released (current bind#%u): refused_after_unbind=%d error_at_unbind=%u\n",
		  hd->bind_id, pigra_hevc_live_bind_id(),
		  atomic_read(&hd->refused_after_unbind), hd->error_at_unbind);
	pigra_hevc_free(hd);
}

/* Free every parked bind whose request fds are all closed (num_requests 0:
 * the close's last access is behind it), then give back their module pins.
 * Called only by probe (pigra_hevc_dev_alloc, before the new bind registers)
 * and remove (pigra_hevc_dev_unbind, before its put); pigra_hevc_parked says
 * why. @by: the calling bind, for the log line. */
static void pigra_hevc_reap_parked(u32 by)
{
	struct pigra_hevc_dev *hd, *tmp;
	unsigned int reaped = 0;

	mutex_lock(&pigra_hevc_parked_lock);
	list_for_each_entry_safe(hd, tmp, &pigra_hevc_parked, parked) {
		if (atomic_read(&hd->mdev.num_requests))
			continue;
		list_del(&hd->parked);
		v4l2_info(&hd->v4l2_dev,
			  "pigra-hevc: bind#%u reaped by bind#%u after its last request fd closed: refused_after_unbind=%d error_at_unbind=%u\n",
			  hd->bind_id, by, atomic_read(&hd->refused_after_unbind),
			  hd->error_at_unbind);
		pigra_hevc_free(hd);
		reaped++;
	}
	mutex_unlock(&pigra_hevc_parked_lock);
	while (reaped--)
		module_put(THIS_MODULE);
}

// === For the Rust side: bind state alloc / unbind ===

int pigra_hevc_dev_alloc(struct device *dev, void **out_hevc_dev)
{
	struct pigra_hevc_dev *hd;
	int ret;

	if (!dev || !out_hevc_dev)
		return -EINVAL;

	hd = kzalloc(sizeof(*hd), GFP_KERNEL);
	if (!hd)
		return -ENOMEM;
	hd->bind_id = (u32)atomic_inc_return(&pigra_hevc_bind_seq);
	pigra_hevc_reap_parked(hd->bind_id);

	ret = v4l2_device_register(dev, &hd->v4l2_dev);	/* hevc_d.c:233 */
	if (ret) {
		kfree(hd);
		return ret;
	}
	mutex_init(&hd->dev_mutex);
	/* Every exit from here on frees through the refcount (.release right
	 * after the register, vicodec-core.c:2126). */
	hd->v4l2_dev.release = pigra_hevc_v4l2_dev_release;
	/* The watchdog of this bind, as cedrus_probe (cedrus.c:477). */
	INIT_DELAYED_WORK(&pigra_hevc_watchdog_work, pigra_hevc_watchdog_fn);
	WRITE_ONCE(pigra_hevc_watchdog_ready, true);
	v4l2_info(&hd->v4l2_dev, "pigra-hevc: bind#%u state allocated\n",
		  hd->bind_id);
	*out_hevc_dev = hd;
	return 0;
}

void pigra_hevc_dev_unbind(void *hevc_dev, unsigned int error_at_unbind,
			   unsigned int clock_holds)
{
	struct pigra_hevc_dev *hd = hevc_dev;

	if (!hd)
		return;

	/* Disarm first, so that nothing schedules the work again, then wait
	 * for a running expiry, as cedrus_remove (cedrus.c:554). The caller
	 * has drained the in-flight queue. */
	WRITE_ONCE(pigra_hevc_watchdog_ready, false);
	cancel_delayed_work_sync(&pigra_hevc_watchdog_work);
	hd->error_at_unbind = error_at_unbind;
	v4l2_info(&hd->v4l2_dev,
		  "pigra-hevc: bind#%u unbound: error_at_unbind=%u refused_after_unbind=%d clock_holds_dropped=%u\n",
		  hd->bind_id, error_at_unbind,
		  atomic_read(&hd->refused_after_unbind), clock_holds);
	pigra_hevc_reap_parked(hd->bind_id);
	/* The bind's own reference (vicodec-core.c:2229). */
	v4l2_device_put(&hd->v4l2_dev);
}

// === DMA mask, m2m and media device (released by pigra_hevc_v4l2_dev_release) ===

// Mirror of hevc_d_media_req_queue (hevc_d.c:178-182).

static void pigra_hevc_media_req_queue(struct media_request *req)
{
	media_request_mark_manual_completion(req);
	v4l2_m2m_request_queue(req);
}

static const struct media_device_ops pigra_hevc_media_ops = {
	.req_validate = vb2_request_validate,
	.req_queue    = pigra_hevc_media_req_queue,
};

int pigra_hevc_m2m_init(void *hevc_dev, struct device *dev)
{
	struct pigra_hevc_dev *hd = hevc_dev;
	int ret;

	if (!hd || !dev)
		return -EINVAL;

	// hevc_d.c:248: the decoder addresses 36 bits.
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret) {
		v4l2_err(&hd->v4l2_dev,
			 "pigra_hevc: dma_set_mask_and_coherent(36) failed (%d)\n",
			 ret);
		return ret;
	}

	hd->m2m_dev = v4l2_m2m_init(&pigra_hevc_m2m_ops);
	if (IS_ERR(hd->m2m_dev)) {
		ret = PTR_ERR(hd->m2m_dev);
		hd->m2m_dev = NULL;
		v4l2_err(&hd->v4l2_dev,
			 "pigra_hevc: v4l2_m2m_init failed (%d)\n", ret);
		return ret;
	}

	// hevc_d.c:264-271. media_device_register comes later, in
	// pigra_hevc_video_register_device, after video_register_device and
	// v4l2_m2m_register_media_controller.
	hd->mdev.dev = dev;
	strscpy(hd->mdev.model, "pigra_hevc", sizeof(hd->mdev.model));
	strscpy(hd->mdev.bus_info, "platform:pigra_hevc",
		sizeof(hd->mdev.bus_info));
	media_device_init(&hd->mdev);
	hd->mdev.ops          = &pigra_hevc_media_ops;
	hd->v4l2_dev.mdev    = &hd->mdev;
	hd->mdev_inited       = 1;

	return 0;
}

// === For the Rust side: video_device alloc / register / unregister ===

void *pigra_hevc_video_device_alloc(void)
{
	struct video_device *vfd;

	vfd = kzalloc(sizeof(*vfd), GFP_KERNEL);
	if (!vfd)
		return NULL;

	vfd->fops      = &pigra_hevc_fops;
	vfd->ioctl_ops = &pigra_hevc_ioctl_ops;
	vfd->release   = pigra_hevc_video_device_release_cb;
	// hevc_d.c:200.
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	// hevc_d.c:195.
	vfd->vfl_dir   = VFL_DIR_M2M;
	strscpy(vfd->name, "pigra_hevc", sizeof(vfd->name));

	return vfd;
}

int pigra_hevc_video_register_device(void *vfd, void *hevc_dev)
{
	struct video_device *vd = vfd;
	struct pigra_hevc_dev *hd = hevc_dev;
	int ret;

	if (!vd || !hd)
		return -EINVAL;

	/* The registration takes a v4l2_device reference (v4l2-dev.c:1105)
	 * that the last close puts. */
	vd->v4l2_dev = &hd->v4l2_dev;
	// Serialises the ioctls (hevc_d.c:242).
	vd->lock     = &hd->dev_mutex;
	// For pigra_hevc_open()'s video_drvdata() (hevc_d.c:246).
	video_set_drvdata(vd, hd);

	/* The bind must be live before an fd can exist. */
	pigra_hevc_live_revive(hd);
	// The `video_nr` module parameter (hevc_d.c:38-40, :273).
	ret = video_register_device(vd, VFL_TYPE_VIDEO, video_nr);
	if (ret) {
		pigra_hevc_live_kill();
		/* On every failure this function disposes of vd. A failed
		 * __video_register_device leaves without having set
		 * dev.release (v4l2-dev.c:1098, cleanup leg :1116-1125), so no
		 * release callback will run: free it here. */
		kfree(vd);
		return ret;
	}
	hd->vfd = vd;

	/* hevc_d.c:279-280: the node actually taken. A busy video_nr moves on
	 * to the next free number, then wraps from 0 (v4l2-dev.c:1009-1011). */
	v4l2_info(&hd->v4l2_dev, "Device registered as /dev/video%d\n", vd->num);

	// The media controller, in upstream's order (hevc_d.c:282-294).
	ret = v4l2_m2m_register_media_controller(hd->m2m_dev, vd,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret) {
		v4l2_err(&hd->v4l2_dev,
			 "pigra_hevc: v4l2_m2m_register_media_controller failed (%d)\n",
			 ret);
		goto err_video;
	}
	hd->m2m_mc_registered = 1;

	ret = media_device_register(&hd->mdev);
	if (ret) {
		v4l2_err(&hd->v4l2_dev,
			 "pigra_hevc: media_device_register failed (%d)\n",
			 ret);
		goto err_m2m_mc;
	}
	hd->mdev_registered = 1;

	return 0;

err_m2m_mc:
	v4l2_m2m_unregister_media_controller(hd->m2m_dev);
	hd->m2m_mc_registered = 0;
err_video:
	/* Registered: the release callback frees vd once the last reference
	 * drops, so the caller must not free it again. An fd opened in the
	 * meantime keeps its v4l2_device reference until it closes. */
	video_unregister_device(vd);
	pigra_hevc_live_kill();
	hd->vfd = NULL;
	return ret;
}

void pigra_hevc_video_unregister_device(void *vfd)
{
	struct video_device *vd = vfd;
	struct pigra_hevc_dev *hd;

	if (!vd)
		return;

	// The media-controller objects go before the video device, as in
	// hevc_d_remove (hevc_d.c:318-323). The drvdata was set in
	// pigra_hevc_video_register_device.
	hd = video_get_drvdata(vd);
	if (hd) {
		if (hd->mdev_registered) {
			media_device_unregister(&hd->mdev);
			hd->mdev_registered = 0;
		}
		if (hd->m2m_mc_registered) {
			v4l2_m2m_unregister_media_controller(hd->m2m_dev);
			hd->m2m_mc_registered = 0;
		}
	}

	// The release callback frees vd once all open fds are closed; vd must not
	// be touched after this call.
	video_unregister_device(vd);
	/* No new open or ioctl from here (v4l2-dev.c:1136-1150). The gate then
	 * waits for the gated calls already running and refuses the rest: a
	 * request fd's device_run, the m2m job_work, and the STREAMOFF/close of
	 * every fd still open. The caller drains the in-flight queue after
	 * this. */
	pigra_hevc_live_kill();
}

/* Monotonic nanoseconds. The driver takes stamps in one context (the hard IRQ)
 * and reads them back in another (the IRQ thread), so it keeps them in atomic
 * statics; the kernel crate's `Instant` gives no absolute value for that. */
u64 pigra_hevc_ktime_ns(void)
{
	return ktime_get_ns();
}


/* The request half of devm_platform_ioremap_resource_byname
 * (__devm_ioremap_resource, lib/devres.c), for "intc" and "hevc" in the order
 * of hevc_d_hw.c:419-425; the Rust side maps them. The name is the one
 * /proc/iomem shows for the in-tree driver. */
int pigra_hevc_claim_regs(void *dev_ptr)
{
	static const char *const banks[] = { "intc", "hevc" };
	struct device *dev = dev_ptr;
	struct resource *res;
	const char *name;
	int i;

	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		res = platform_get_resource_byname(to_platform_device(dev),
						   IORESOURCE_MEM, banks[i]);
		if (!res)
			return dev_err_probe(dev, -EINVAL,
					     "pigra_hevc: no %s registers\n",
					     banks[i]);
		name = devm_kasprintf(dev, GFP_KERNEL, "%s %s", dev_name(dev),
				      res->name);
		if (!name)
			return -ENOMEM;
		if (!devm_request_mem_region(dev, res->start,
					     resource_size(res), name))
			return dev_err_probe(dev, -EBUSY,
					     "can't request region for resource %pR\n",
					     res);
	}
	return 0;
}

/* Mirror of get_max_clock_rate (hevc_d_hw.c:377-396), called where upstream
 * calls it: probe, before the power-on that needs the rate
 * (kernel/hevc/driver.rs). -EINVAL without the firmware node, -EPROBE_DEFER
 * until the firmware driver is up. */
int pigra_hevc_firmware_max_clock_rate(unsigned long *rate)
{
	struct device_node *node;
	struct rpi_firmware *firmware;

	node = rpi_firmware_find_node();
	if (!node)
		return -EINVAL;

	firmware = rpi_firmware_get(node);
	of_node_put(node);
	if (!firmware)
		return -EPROBE_DEFER;

	*rate = rpi_firmware_clk_get_max_rate(firmware, RPI_FIRMWARE_HEVC_CLK_ID);
	rpi_firmware_put(firmware);

	return 0;
}

/* clk_set_min_rate of the power-on and power-off (hevc_d_hw.c:330, :317).
 * The kernel crate's Clk has no set_min_rate binding, hence this shim. */
int pigra_hevc_clk_set_min_rate(struct clk *clk, unsigned long rate_hz)
{
	return clk_set_min_rate(clk, rate_hz);
}
