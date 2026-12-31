// SPDX-License-Identifier: GPL-2.0

/*
 * modeset_shim.c: the KMS objects and callbacks of pigra_drm.
 *
 * Two drm_simple_display_pipes (plane, CRTC and encoder each: pipe for
 * PV0/HDMI0, pipe1 for PV1/HDMI1), each with its HDMI-A connector, plus the
 * overlay and cursor planes. Modes come from the sink's EDID only; without one
 * the DRM probe helper adds its no-EDID set.
 *
 * The callbacks mirror vc4_crtc.c, vc4_hvs.c, vc4_plane.c, vc4_hdmi.c and
 * vc4_kms.c of Linux 7.4.0. The register work is in the Rust half (the externs
 * below). This is a C translation unit because the kernel's Rust bindings do
 * not cover the modeset API.
 */

#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/dma-direct.h>
#include <linux/dma-fence.h>
#include <linux/dma-resv.h>
#include <linux/swiotlb.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/i2c.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/atomic.h>
#include <linux/fs.h>
#include <linux/srcu.h>
#include <linux/delay.h>
#include <linux/module.h>	/* module_param (force_hotplug) */
#include <linux/mutex.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_print.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <linux/hdmi.h>
#include <drm/display/drm_hdmi_helper.h>
#include <drm/display/drm_hdmi_state_helper.h>
#include <drm/display/drm_scdc_helper.h>
#include <drm/drm_encoder.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_property.h>
#include <drm/drm_managed.h>
#include <drm/drm_vblank.h>
#include <drm/clients/drm_client_setup.h>

#include <linux/aperture.h>
#include <soc/bcm2835/raspberrypi-firmware.h>

#include "modeset_shim.h"
#include "hdmi_cec_shim.h"
#include "hdmi_pm_shim.h"
#include "hdmi_audio_shim.h"
#include "../common/ioctl_gate.h"
#include "../common/verbose.h"

/* ---- connector ---------------------------------------------------------- */

/*
 * Mirror of vc4_hdmi_connector_atomic_check (vc4_hdmi.c:465-514). A margin
 * change (:477-501) pulls every plane on the CRTC into the commit, so that
 * their atomic_check runs pigra_plane_margins_adj again. A colorspace change
 * (:503-511) forces a full modeset, because the CSC matrix for YCbCr output is
 * picked from conn_state->colorspace (vc5_hdmi_find_yuv_csc_coeffs,
 * :1179-1205). The helper call (:513) computes output_bpc / output_format /
 * tmds_char_rate / is_limited_range and builds the InfoFrames that
 * pigra_encoder_atomic_enable later writes.
 */
static int pigra_connector_atomic_check(struct drm_connector *conn,
					struct drm_atomic_commit *state)
{
	struct drm_connector_state *old_state =
		drm_atomic_get_old_connector_state(state, conn);
	struct drm_connector_state *new_state =
		drm_atomic_get_new_connector_state(state, conn);
	struct drm_crtc *crtc = new_state->crtc;

	if (!crtc)
		return 0;

	if (old_state->tv.margins.left != new_state->tv.margins.left ||
	    old_state->tv.margins.right != new_state->tv.margins.right ||
	    old_state->tv.margins.top != new_state->tv.margins.top ||
	    old_state->tv.margins.bottom != new_state->tv.margins.bottom) {
		struct drm_crtc_state *crtc_state;
		int ret;

		crtc_state = drm_atomic_get_crtc_state(state, crtc);
		if (IS_ERR(crtc_state))
			return PTR_ERR(crtc_state);

		/* vc4_hdmi.c:488-497: the connector atomic_check runs inside
		 * drm_atomic_helper_check_modeset, i.e. before
		 * drm_atomic_helper_check_planes, so the added planes are
		 * still checked. */
		ret = drm_atomic_add_affected_planes(state, crtc);
		if (ret)
			return ret;
	}

	if (old_state->colorspace != new_state->colorspace) {
		struct drm_crtc_state *crtc_state;

		crtc_state = drm_atomic_get_crtc_state(state, crtc);
		if (IS_ERR(crtc_state))
			return PTR_ERR(crtc_state);

		crtc_state->mode_changed = true;
	}

	return drm_atomic_helper_connector_hdmi_check(conn, state);
}

/*
 * .mode_valid is upstream's drm_hdmi_connector_mode_valid (vc4_hdmi.c:536): it
 * computes the 8 bpc TMDS rate and runs it through hdmi_clock_valid
 * (drm_hdmi_state_helper.c:554-578), i.e. the sink's EDID max_tmds_clock and
 * then pigra_hdmi_tmds_char_rate_valid below, which carries the 600 MHz limit
 * of BCM2712.
 */
/* .detect_ctx (vc4_hdmi.c:533) and .get_modes (:534) are defined next to
 * pigra_connector_instance further down. */
static int pigra_connector_detect_ctx(struct drm_connector *conn,
				      struct drm_modeset_acquire_ctx *ctx,
				      bool force);
static int pigra_connector_get_modes(struct drm_connector *conn);

static const struct drm_connector_helper_funcs pigra_connector_helper_funcs = {
	.detect_ctx   = pigra_connector_detect_ctx,
	.get_modes    = pigra_connector_get_modes,
	.atomic_check = pigra_connector_atomic_check,
	.mode_valid   = drm_hdmi_connector_mode_valid,
};

/* vc4_hdmi_connector_reset (vc4_hdmi.c:516-521). The HDMI state init
 * (drm_hdmi_state_helper.c:321-329) seeds max_bpc from connector->max_bpc,
 * max_requested_bpc = 8 and Broadcast RGB = Automatic. connector->max_bpc is
 * still 0 at the reset inside drmm_connector_hdmi_ini2
 * (drm_connector.c:828-829): it is set at :835, after
 * drm_connector_attach_max_bpc_property seeded both bpc fields to 8
 * (:3093-3094). At drm_mode_config_reset it is PIGRA_HDMI_MAX_BPC. The
 * tv-margins reset seeds the margins from the cmdline mode
 * (drm_atomic_state_helper.c:504-513). As on vc4 this runs only from those two
 * places (drm_mode_config.c:318-319), never on a hotplug, so a userspace
 * "max bpc" survives off, on and detect. */
static void pigra_connector_reset(struct drm_connector *conn)
{
	drm_atomic_helper_connector_reset(conn);
	__drm_atomic_helper_connector_hdmi_state_init(conn, conn->state);
	drm_atomic_helper_connector_tv_margins_reset(conn);
}

/*
 * No .destroy: the connector is created by drmm_connector_hdmi_ini2, whose
 * drmm_connector_init refuses a non-NULL destroy hook (drm_connector.c:584)
 * and registers the cleanup as a drmm action instead. No .detect either:
 * detection is the helper's .detect_ctx, as upstream (vc4_hdmi.c:523-537). Both
 * connectors share this table; pigra_connector_instance recovers the instance.
 */
static const struct drm_connector_funcs pigra_connector_funcs = {
	/* vc4_hdmi.c:524: infoframes/ and scdc_status in the connector's
	 * debugfs dir (drm_hdmi_state_helper.c:1127-1138). */
	.debugfs_init           = drm_hdmi_connector_debugfs_init,
	.force                  = drm_atomic_helper_connector_hdmi_force,
	.reset                  = pigra_connector_reset,
	.fill_modes             = drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state   = drm_atomic_helper_connector_destroy_state,
};

/*
 * Rust externs. Every caller below runs in process context (plane and CRTC
 * atomic_check, state duplicate and destroy, CRTC atomic_flush); none is
 * reachable from a hard-IRQ handler.
 *
 * pigra_drm_flush_planes (plane_update.rs): compose @n descs, in strictly
 * increasing normalized_zpos, into the dlist range @dlist_id that the CRTC
 * check allocated, on HVS channel @channel (0 = HDMI0, 1 = HDMI1). Allocates
 * nothing; @n <= PIGRA_MAX_PLANES_PER_CRTC. @mode_hdisplay / @mode_vdisplay /
 * @vrefresh are the new CRTC state's mode size and
 * drm_mode_vrefresh(&adjusted_mode) (deviation DEV-85). 0, -ENODEV or -EINVAL.
 */
int pigra_drm_flush_planes(const struct pigra_plane_desc *descs, u32 n,
			   u64 bg_argb64, u32 channel, u32 dlist_id,
			   u32 mode_hdisplay, u32 mode_vdisplay, u32 vrefresh);
/*
 * plane_alloc.rs: the vc4_plane_allocate_{lbm,upm} and
 * vc4_hvs_alloc_dlist_entry side of the plane and CRTC checks.
 *
 * pigra_drm_plane_alloc: dlist count of @d into *@dlist_count, then LBM, then
 * UPM per memory plane, each kept or replaced in @hw (in/out, owned
 * references; on error every handle it could not keep is 0 and its reference
 * is dropped exactly once), then the plane's words with those handles into
 * *@words (untouched on error). 0, -EINVAL or -ENOSPC. pigra_drm_hw_get /
 * pigra_drm_hw_put: +1 / -1 per non-zero handle (put zeroes @hw).
 * pigra_drm_crtc_dlist_alloc: @dwords of dlist RAM for channel @ch into *@id;
 * 0, -ENOSPC or -EINVAL. pigra_drm_dlist_retire: free @id now if !@programmed,
 * else once the channel's FRCNT has passed.
 */
int pigra_drm_plane_alloc(const struct pigra_plane_desc *d,
			  struct pigra_hw_handles *hw, u32 *dlist_count,
			  struct pigra_plane_words *words);
void pigra_drm_hw_get(const struct pigra_hw_handles *hw);
void pigra_drm_hw_put(struct pigra_hw_handles *hw);
int pigra_drm_crtc_dlist_alloc(u32 ch, u32 dwords, u32 *id);
void pigra_drm_dlist_retire(u32 id, bool programmed);
/* plane_update.rs; the live dlist record is keyed by plane_idx. */
int pigra_drm_async_check(const struct pigra_plane_desc *old_desc,
			  const struct pigra_plane_desc *new_desc);
/* Copy the async state's check-built words into plane->state's (@cur) and the
 * live list; cannot fail on a valid call. */
int pigra_drm_async_update(u32 plane_idx, u32 channel,
			   struct pigra_plane_words *cur,
			   const struct pigra_plane_words *new_words);
/*
 * plane_update.rs: the words of an async page flip.
 * pigra_drm_async_flip_prepare: from the primary's desc over its current fb
 * (@old_desc, whose ->words are the plane state's stored words) and over the
 * flip's (@new_desc), the PTR0/PTR1 pairs that turn those words into the new
 * fb's, into *@patch; 0, or -EINVAL when that is not a pure pointer rewrite
 * (pitch, modifier, size) or the plane has no words.
 * pigra_drm_async_flip_commit: write them into @words, which are the primary's
 * current state's, with the primary's lock held so the state stays current,
 * and into the live list where it holds those words. 0 (both written),
 * PIGRA_ASYNC_FLIP_STORED (the stored words only), PIGRA_ASYNC_FLIP_SUPERSEDED
 * (@words were rebuilt since prepare: they are left alone, and the live list is
 * written while it still scans the prepared build), -ENODEV or -EINVAL. The
 * commit takes the channel's flush mutex: process context only.
 */
int pigra_drm_async_flip_prepare(const struct pigra_plane_desc *old_desc,
				 const struct pigra_plane_desc *new_desc,
				 u32 channel,
				 struct pigra_async_flip_patch *patch);
int pigra_drm_async_flip_commit(const struct pigra_async_flip_patch *patch,
				struct pigra_plane_words *words);
/* `ASYNC_FLIP_SUPERSEDED` / `ASYNC_FLIP_STORED` in plane_update.rs. */
#define PIGRA_ASYNC_FLIP_SUPERSEDED 1
#define PIGRA_ASYNC_FLIP_STORED 2

/* irq_handler.rs: vblank enable and disable per PV, and the CRTC pointer its
 * interrupt handler delivers to.
 */
int  pigra_drm_pv_enable_vblank(u32 instance);
void pigra_drm_pv_disable_vblank(u32 instance);
void pigra_drm_set_crtc_ptr(struct drm_crtc *crtc, u32 instance);

/* irq_handler.rs: the knob PIGRA_DRM_ABLATE_ENABLE_EVENT_IN_FLUSH and the
 * flip-event counters FLIP_EVENT_IMMEDIATE, FLIP_EVENT_ENABLE_HELD and
 * FLIP_EVENT_DISABLE_SENT (hvs_dump CRTC_VBLANK). The counters take no lock:
 * callable from any context. */
bool pigra_drm_ablate_enable_event_in_flush(void);
void pigra_drm_count_flip_event_immediate(u32 instance);
void pigra_drm_count_flip_event_enable_held(u32 instance);
void pigra_drm_count_flip_event_disable_sent(u32 instance);
/* The async page-flip counters ASYNC_FLIPS{,_SUPERSEDED,_STORED,_FENCED,
 * _REFUSED} (irq_handler.rs, hvs_dump CRTC_VBLANK). No lock taken: callable
 * from any context. */
void pigra_drm_count_async_flip(u32 instance);
void pigra_drm_count_async_flip_superseded(u32 instance);
void pigra_drm_count_async_flip_stored(u32 instance);
void pigra_drm_count_async_flip_fenced(u32 instance);
void pigra_drm_count_async_flip_refused(u32 instance);

/* mode_configure.rs. Body of vc4_crtc_atomic_disable after
 * drm_crtc_vblank_off (vc4_crtc.c:660-662): PV VIDEN off, 20 ms, HDMI
 * post_crtc_disable, PV reset, HVS channel stop, HDMI post_crtc_powerdown, HVS
 * stop again. The event send and the closing 20 ms (:668-669) are
 * pigra_pipe_disable's. 0 or negative errno.
 */
int pigra_drm_crtc_disable(u32 instance);

/* mode_configure.rs. Returns 1 when a sink is connected, 0 when not, or a
 * negative errno (bank unmapped, instance out of range). Called from
 * pigra_connector_detect_ctx for both connectors; @force is this instance's
 * bit of the force_hotplug parameter below.
 */
int pigra_drm_hdmi_hpd(u32 instance, bool force);

/*
 * vc4_hdmi.c:120-122, declared as upstream declares it, so that modinfo,
 * /sys/module/pigra_drm/parameters/ (0644) and modprobe.d options read as for
 * vc4. Rust's module! `params` cannot do that: it registers every parameter
 * with permissions 0 and no getter. Module-wide like upstream's; read with
 * READ_ONCE, because sysfs may change it at any time.
 */
static int force_hotplug;
module_param(force_hotplug, int, 0644);
MODULE_PARM_DESC(force_hotplug, "bit field to force hotplug detection. bit0 = HDMI0");

/* No MODULE_SOFTDEP("pre: snd-soc-hdmi-codec") as in vc4_drv.c:578: kmod takes
 * one softdep entry of a module, the module's own before /etc/modprobe.d, and it
 * would hide the one of pigra.conf, which loads pigra_iommu first and names the
 * codec too. */

/* This driver's own parameter; upstream has none. */
PIGRA_DEFINE_VERBOSE_PARAM("log the steps of mode setting, job and buffer handling");

/* mode_configure.rs. Counts one EDID read done by
 * drm_atomic_helper_connector_hdmi_hotplug from pigra_connector_detect_ctx;
 * `forced` = a userspace force probe with no status change (printed as
 * EDID_READS / EDID_READS_FORCED in hdmi{0,1}_regs). */
void pigra_drm_hdmi_count_edid_read(u32 instance, bool forced);

/* mode_configure.rs. Count one HPD IRQ thread run and one SCDC link-reset
 * modeset on `instance` (HPD_IRQS / LINK_RESETS in hdmi{0,1}_regs). */
void pigra_drm_hdmi_count_hpd_irq(u32 instance);
void pigra_drm_hdmi_count_link_reset(u32 instance);

/*
 * plane_update.rs, mirror of vc6_hvs_eof_irq_handler (vc4_hvs.c:2076-2101).
 * `channel` selects the BG_FILL_WANTED cell and the CTRL1 register. Returns
 * IRQ_HANDLED (1) after the read-modify-write of CTRL1.BGENB and the start of
 * the dlist sweep if a list is stale, and IRQ_NONE (0) when the HVS bank or the
 * stepping is not published or the channel is out of range.
 */
int pigra_drm_hvs_eof_irq_ch(u32 channel);

/*
 * plane_update.rs: the flip-done gate of every vblank. Reads
 * SCALER6_DISPX_DL.LACT and compares it with the dlist head that
 * pigra_drm_flush_planes committed. Returns non-zero when the HVS has latched
 * that head (the pending flip event may be sent), 0 to defer to a later vblank
 * (vc4_crtc.c:861-868) or when no event waits (!@event_waits).
 *
 * Safe from hard-IRQ context.
 */
int pigra_drm_should_deliver_flip_done(u32 instance, bool event_waits);

/* plane_update.rs: point HVS channel 1 at HDMI1 (vc4_kms.c:391-394). Process
 * context, inside pigra_drm_hw_enter. */
void pigra_drm_hvs_mux_dsp1_hdmi1(void);

/* plane_alloc.rs: the body of vc4_hvs_dlist_free_work (vc4_hvs.c:1264-1286).
 * Process context. */
void pigra_drm_dlist_sweep(void);

/*
 * plane_update.rs: the scanout position for the vblank timestamp. Reads
 * SCALER6_DISPX_STATUS and SCALER6_DISPX_COB and translates the line the HVS
 * composes to the line the PV scans out, as vc4_crtc_get_scanout_position
 * (vc4_crtc.c:107-251).
 *
 * `instance` is the pipe and the HVS channel (0/1). `crtc_hdisplay`,
 * `vdisplay`, `vtotal`, `crtc_htotal` and `interlace`
 * (flags & DRM_MODE_FLAG_INTERLACE) are the drm_display_mode fields upstream
 * reads (vc4_crtc.c:155, :170, :175, :212). Writes the two out-pointers;
 * returns non-zero when the reading is accurate enough for the timestamps to
 * be used as they are, 0 otherwise.
 *
 * Safe from hard-IRQ context: no allocations, only MMIO reads.
 */
int pigra_drm_scanout_position(u32 instance, int in_vblank_irq,
			       u32 crtc_hdisplay, u32 vdisplay, u32 vtotal,
			       u32 crtc_htotal, int interlace,
			       int *vpos_out, int *hpos_out);

/*
 * Per-channel EOF IRQ: the line requested at bind and whether it is enabled,
 * upstream's hvs->eof_irq[] (vc4_drv.h:359-362), kept per bind in
 * struct pigra_drm_bind below. `PIGRA_NUM_HVS_CHANNELS` equals NUM_CHANNELS in
 * plane_update.rs.
 *
 * As upstream (IRQF_NO_AUTOEN, vc4_hvs.c:2819) a line stays disabled when it is
 * requested. Upstream then enables it while the channel has stale dlist entries
 * (vc4_hvs.c:1021-1085); here the first vblank enable of the pipe enables it
 * and it stays enabled for the bind (deviation DEV-16), at the cost of one
 * interrupt per frame. The stale entries are freed as upstream's, by a work the
 * interrupt queues.
 */
#define PIGRA_NUM_HVS_CHANNELS 2

struct pigra_hvs_eof_irq {
	int desc;	/* Linux IRQ; 0 = not requested (platform_get_irq_byname
			 * returns a non-zero IRQ or a negative errno) */
	bool enabled;	/* vc4_hvs.c:1026 (test), :1051 (set) */
};

/* vc4_hdmi->scrambling_work / ->scdc_enabled (vc4_hdmi.h:125, :198); used by
 * the HDMI 2.0 scrambling section below. */
struct pigra_scrambling_ctx {
	struct delayed_work work;
	struct drm_connector *conn;
	bool enabled; /* mirrors vc4_hdmi->scdc_enabled (vc4_hdmi.h) */
};

#define PIGRA_HDMI_HPD_NUM_LINES	2	/* hpd-connected, hpd-removed */

/* One HDMI instance's HPD lines (pigra_drm_hdmi_hotplug_init). */
struct pigra_hdmi_hpd {
	struct drm_connector *conn;
	u32 instance;
	int irq[PIGRA_HDMI_HPD_NUM_LINES];	/* 0 = not requested */
};

/*
 * One CRTC's async page flips (vc4_crtc.c:918-1056). A flip whose framebuffer
 * still has a producer fence is armed; its fence callback moves it to @wq, the
 * ordered workqueue upstream has per CRTC (async_flip_wq, vc4_drv.h:706), so
 * flips complete one at a time in the order their fences signal. The queue is
 * empty after the unbind (pigra_drm_async_flip_drain) and is destroyed with the
 * drm_device's other managed resources.
 */
struct pigra_async_queue {
	struct drm_crtc *crtc;
	struct workqueue_struct *wq;
	atomic_t queued;		/* flips on @wq that have not finished */
	spinlock_t lock;		/* @armed; taken under a fence lock */
	struct list_head armed;		/* flips whose fence callback is pending */
	/*
	 * The primary plane as its stored words describe it, i.e. over the
	 * framebuffer of the last completed flip; plane->state->fb already
	 * names the last requested one. Valid while the plane state's words
	 * are build @words_seq. Under the primary's modeset lock.
	 */
	struct pigra_plane_desc words_desc;
	u32 words_seq;			/* 0 = none */
};

/*
 * The per-bind state of the C shims. vc4 keeps it in structures drmm_kzalloc'd
 * at bind, struct vc4_hvs (vc4_hvs.c:2155) and struct vc4_hdmi
 * (vc4_hdmi.c:3273), so each dies with the drm_device it belongs to. It must
 * not be module statics: a drm_device outlives its unbind while an open fd
 * (drm_drv.c:248), /dev/fb0 (drm_client.c:100) or an exported dma-buf
 * (drm_prime.c:249) holds it, and its drmm actions run at the last drm_dev_put
 * (drm_drv.c:921-931, drm_managed.c:65-80), i.e. possibly after the next
 * probe. Acting on statics, they would free that bind's HPD and CEC lines,
 * remove its audio children and reset its scrambling state. So every drmm
 * action and IRQ dev_id points into the bind it belongs to, and the one static
 * path to a bind is the owner-checked singleton (pigra_drm_bind_cur). Allocated
 * first in pigra_drm_modeset_init, so drmm frees it after every action that
 * points into it.
 */
struct pigra_drm_bind {
	u32 seq;	/* "bind#N" in dmesg, pigra_drm_bind_seq */
	struct pigra_hvs_eof_irq eof_irq[PIGRA_NUM_HVS_CHANNELS];
	struct pigra_scrambling_ctx scrambling[PIGRA_NUM_HVS_CHANNELS];
	struct pigra_hdmi_hpd hpd[PIGRA_NUM_HVS_CHANNELS];
	/* hdmi_cec_shim.h, hdmi_audio_shim.h: the CEC and audio fields of
	 * each HDMI instance's vc4_hdmi. */
	struct pigra_hdmi_cec cec[PIGRA_HDMI_CEC_NUM_INSTANCES];
	struct pigra_hdmi_audio audio[PIGRA_HDMI_AUDIO_NUM_INSTANCES];
	/*
	 * vc4->hvs->vc5_hdmi_enable_hdmi_20 / _4096by2160 (vc4_drv.h:408,
	 * :414) from the firmware's core-clock ceiling (vc4_hvs.c:2739-2746),
	 * read by pigra_hdmi_tmds_char_rate_valid. False (HDMI 1.4) when the
	 * firmware query fails, as upstream's zeroed hvs.
	 */
	bool enable_hdmi_20;
	bool enable_4096by2160;
	/* Async page flips, one queue per CRTC. */
	struct pigra_async_queue async[PIGRA_NUM_HVS_CHANNELS];
};

/* Defined after struct pigra_drm_modeset (it reads the singleton's ms). */
static struct pigra_drm_bind *pigra_drm_bind_cur(void);

/*
 * Diagnostic knob, 0 in a normal build: 1 bypasses the LACT flip-done gate and
 * delivers events through drm_crtc_arm_vblank_event.
 */
#define PIGRA_ABLATE_FLIP_DONE_GATE 0

/*
 * Diagnostic knob, 0 in a normal build: 1 leaves out get_scanout_position /
 * get_vblank_timestamp, so vblank timestamps are the interrupt's arrival time.
 */
#define PIGRA_ABLATE_SCANOUT_TS 0
/* With vblank_disable_immediate and no hardware counter (max_vblank_count 0)
 * DRM recovers the vblanks of every interval with the IRQ off from the
 * timestamps (drm_vblank.c:335-348); without get_vblank_timestamp that count is
 * 0 (:355) and the vblank counter stands still across each interval. */
#if PIGRA_ABLATE_SCANOUT_TS
#error "PIGRA_ABLATE_SCANOUT_TS needs the vblank IRQ always on"
#endif

/*
 * Diagnostic knob, 0 in a normal build: 1 installs a `.prepare_fb` on every
 * plane that leaves `plane_state->fence` NULL, so that
 * drm_atomic_helper_wait_for_fences (drm_atomic_helper.c:1855-1872) waits for
 * nothing and the commit tail runs at once. It tells the time a commit spends
 * waiting for producer fences from the time it spends elsewhere. Without the
 * fence the HVS can latch a dlist that points at a buffer the GPU has not
 * finished writing, so the screen can show tearing or garbage.
 */
#define PIGRA_ABLATE_PLANE_FENCE_WAIT 0

/*
 * The clipping rules of the primary planes; must be 1.
 *
 * The primaries come from drm_simple_display_pipe_init, whose .atomic_check,
 * drm_simple_kms_plane_atomic_check (drm_simple_kms_helper.c:150-177), requires
 * an unscaled plane that covers the CRTC exactly
 * (DRM_PLANE_NO_SCALING twice, can_position and can_update_disabled false).
 * vc4 allows (1, INT_MAX, true, true) on the same plane
 * (vc4_plane.c:588-589). With the narrow check a compositor's TEST_ONLY probes
 * for direct scan-out fail, and it then renders every frame itself.
 *
 * 1 copies the simple-kms plane helper table and replaces .atomic_check with
 * pigra_primary_atomic_check: vc4's rules plus the pigra_drm_plane_alloc
 * allocation every plane type needs. 0 does not build: the simple-kms check
 * would leave the primary without LBM/UPM handles and with a dlist count of 0
 * that its flush would not match.
 */
#define PIGRA_PRIMARY_PLANE_VC4_CLIP_ENVELOPE 1
#if !PIGRA_PRIMARY_PLANE_VC4_CLIP_ENVELOPE
#error "the primary's check allocates its LBM/UPM/dlist"
#endif

/*
 * Per-CRTC pending flip event, a mirror of vc4_crtc->event (set at
 * vc4_hvs.c:1733, sent at vc4_crtc.c:869). At atomic_flush the userspace event
 * moves from crtc->state->event into this per-instance slot, not onto DRM
 * core's vblank queue (drm_crtc_arm_vblank_event); an enabling commit's event
 * moves in pigra_pipe_enable once vblank is on. The vblank interrupt then calls
 * pigra_drm_check_and_deliver_flip_done, which sends it only once the HVS has
 * latched the committed dlist head (pigra_drm_should_deliver_flip_done).
 * Otherwise it stays in the slot for the next vblank (vc4_crtc.c:867).
 * Protected by crtc->dev->event_lock on both paths, as upstream.
 */
static struct drm_pending_vblank_event *
	pigra_drm_pending_flip_event[PIGRA_NUM_HVS_CHANNELS];

/*
 * Hold @event, whose vblank reference the caller took, in @instance's slot
 * above (vc4_hvs.c:1730-1735) for pigra_drm_check_and_deliver_flip_done.
 * A slot still occupied holds an event whose vblank never showed its LACT
 * (DRM's 10 s flip_done wait already gave up on it): it is sent now with its
 * reference dropped, so no completion is lost, and counted in
 * FLIP_EVENT_IMMEDIATE. Upstream overwrites it unsent (vc4_hvs.c:1733;
 * deviation DEV-141). The caller holds event_lock (drm_crtc_send_vblank_event needs it);
 * drm_crtc_vblank_put nests vbl_lock inside it as drm_crtc_vblank_off does
 * (drm_vblank.c:1380-1382, :1413). Shared by pigra_crtc_atomic_flush and, for
 * the enabling commit, pigra_pipe_enable.
 */
static void pigra_flip_event_hold_locked(struct drm_crtc *crtc, u32 instance,
					 struct drm_pending_vblank_event *event)
{
	struct drm_pending_vblank_event *stale = pigra_drm_pending_flip_event[instance];

	pigra_drm_pending_flip_event[instance] = event;
	if (stale) {
		drm_crtc_send_vblank_event(crtc, stale);
		drm_crtc_vblank_put(crtc);
		pigra_drm_count_flip_event_immediate(instance);
	}
}

/*
 * vc4_crtc_send_vblank (vc4_crtc.c:629-641): send @crtc's pending event now;
 * returns whether there was one. pigra_pipe_disable (vc4_crtc.c:668) and the
 * torn-down-device arms of pigra_crtc_atomic_flush (vc4_hvs.c:1818-1821) and
 * of pigra_pipe_enable use it.
 */
static bool pigra_crtc_send_vblank(struct drm_crtc *crtc)
{
	unsigned long flags;

	if (!crtc->state || !crtc->state->event)
		return false;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	drm_crtc_send_vblank_event(crtc, crtc->state->event);
	crtc->state->event = NULL;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	return true;
}

/*
 * vc4 holds hvs->mm_lock over the SCALER6D_DITHERGAMMA update
 * (vc4_hvs.c:933-942) and nothing over the SCALER6_DISPX_CTRL1 ones; here one
 * lock covers both (deviation DEV-133). It guards registers, not state, so it
 * is one per module.
 */
static DEFINE_SPINLOCK(pigra_drm_hvs_rmw_lock);

unsigned long pigra_drm_hvs_rmw_lock_irqsave(void)
{
	unsigned long flags;

	spin_lock_irqsave(&pigra_drm_hvs_rmw_lock, flags);
	return flags;
}

void pigra_drm_hvs_rmw_unlock_irqrestore(unsigned long flags)
{
	spin_unlock_irqrestore(&pigra_drm_hvs_rmw_lock, flags);
}

/*
 * hvs->mm_lock (vc4_drv.h:392): the dlist, LBM and UPM pools of plane_alloc.rs.
 * The pools are module statics (deviation DEV-14), and so is their lock.
 */
static DEFINE_SPINLOCK(pigra_drm_hvs_mm_lock);

unsigned long pigra_drm_hvs_mm_lock_irqsave(void)
{
	unsigned long flags;

	spin_lock_irqsave(&pigra_drm_hvs_mm_lock, flags);
	return flags;
}

void pigra_drm_hvs_mm_unlock_irqrestore(unsigned long flags)
{
	spin_unlock_irqrestore(&pigra_drm_hvs_mm_lock, flags);
}

/*
 * hvs->free_dlist_work (vc4_drv.h:395). It reads the pools' statics and the
 * published HVS base only, never the bind it was queued in, and set_hw_live
 * (plane_alloc.rs) cancels it before that base goes. vc4 cancels its work
 * nowhere.
 */
static void pigra_drm_dlist_sweep_fn(struct work_struct *work)
{
	(void)work;
	pigra_drm_dlist_sweep();
}

static DECLARE_WORK(pigra_drm_dlist_sweep_work, pigra_drm_dlist_sweep_fn);

void pigra_drm_dlist_sweep_queue(void)
{
	queue_work(system_dfl_wq, &pigra_drm_dlist_sweep_work); /* vc4_hvs.c:1204 */
}

void pigra_drm_dlist_sweep_cancel(void)
{
	cancel_work_sync(&pigra_drm_dlist_sweep_work);
}

/* The flush mutexes of plane_update.rs, one per HVS channel. */
static struct mutex pigra_drm_flush_mutex[PIGRA_NUM_HVS_CHANNELS] = {
	__MUTEX_INITIALIZER(pigra_drm_flush_mutex[0]),
	__MUTEX_INITIALIZER(pigra_drm_flush_mutex[1]),
};

void pigra_drm_flush_lock(u32 channel)
{
	mutex_lock(&pigra_drm_flush_mutex[channel]);
}

void pigra_drm_flush_unlock(u32 channel)
{
	mutex_unlock(&pigra_drm_flush_mutex[channel]);
}

/*
 * Per-channel EOF hard-IRQ thunks: pigra_drm_hvs_eof_irq_ch does the CTRL1.BGENB
 * update and starts the dlist sweep. Two symbols, not one with the channel in
 * dev_id, because upstream's dev_id is the drm_device.
 */
static irqreturn_t pigra_drm_hvs_eof_ch0_thunk(int irq, void *dev_id)
{
	(void)irq;
	(void)dev_id;
	return (irqreturn_t)pigra_drm_hvs_eof_irq_ch(/*channel=*/0);
}

static irqreturn_t pigra_drm_hvs_eof_ch1_thunk(int irq, void *dev_id)
{
	(void)irq;
	(void)dev_id;
	return (irqreturn_t)pigra_drm_hvs_eof_irq_ch(/*channel=*/1);
}

/*
 * Request a channel's EOF IRQ from the HVS platform_device. The node
 * brcm,bcm2712-hvs has interrupt-names "ch0-eof"/"ch1-eof"/"ch2-eof"
 * (bcm2712.dtsi:775-776). devm, as vc4_hvs.c:2816-2821.
 *
 * IRQF_NO_AUTOEN (vc4_hvs.c:2819): the line stays disabled until
 * pigra_drm_hvs_eof_arm() at the pipe's first vblank enable. A missing line
 * fails the bind (vc4_hvs.c:2806-2811): without it no stale dlist is freed. So
 * does a refused request, whose result upstream ignores.
 *
 * Teardown order: devres frees these lines only after PinnedDrop has disabled
 * the HVS disp and core clocks, as upstream, where vc4_hvs_unbind disables both
 * clocks (vc4_hvs.c:2854, :2856) and component_unbind releases the bind's
 * devres group after ->unbind returns (component.c:595-600). The handler checks
 * HVS_BANK_BASE for NULL, PinnedDrop clears it before the clocks go off, and
 * the shutdown has stopped every channel.
 *
 * The line lands in this bind's @b->eof_irq[@channel], whose "enabled" starts
 * false (drmm_kzalloc) as hvs->eof_irq[i]'s does (vc4_hvs.c:2155, :2823): each
 * bind requests a new, disabled line, so its first vblank enable must arm it.
 */
static int pigra_drm_hvs_eof_request(struct drm_device *drm,
				     struct pigra_drm_bind *b,
				     u32 channel,
				     const char *irq_name,
				     const char *devname)
{
	irq_handler_t thunk;
	int irq;
	int ret;

	irq = platform_get_irq_byname(to_platform_device(drm->dev), irq_name);
	if (irq < 0) {
		dev_err(drm->dev, "Couldn't get %s interrupt: %d\n",
			irq_name, irq);
		return irq;
	}

	thunk = (channel == 1) ? pigra_drm_hvs_eof_ch1_thunk
			       : pigra_drm_hvs_eof_ch0_thunk;
	ret = devm_request_irq(drm->dev, irq, thunk, IRQF_NO_AUTOEN, devname,
			       drm);
	if (ret) {
		dev_err(drm->dev, "pigra-drm: request of %s failed: %d\n",
			irq_name, ret);
		return ret;
	}

	b->eof_irq[channel].desc = irq;				/* vc4_hvs.c:2823 */
	pigra_verbose(dev_info, drm->dev,
		      "pigra-drm: HVS %s IRQ %d requested (IRQF_NO_AUTOEN — arms on first vblank enable for channel %u)\n",
		      irq_name, irq, channel);
	return 0;
}

/* Request both channels; called from pigra_drm_modeset_init. */
static int pigra_drm_hvs_eof_request_all(struct drm_device *drm,
					 struct pigra_drm_bind *b)
{
	int ret;

	ret = pigra_drm_hvs_eof_request(drm, b, /*channel=*/0, "ch0-eof",
					"pigra_drm_hvs_ch0_eof");
	if (ret)
		return ret;
	return pigra_drm_hvs_eof_request(drm, b, /*channel=*/1, "ch1-eof",
					 "pigra_drm_hvs_ch1_eof");
}

/*
 * Enable a channel's EOF line once per bind, at its first vblank enable
 * (vc4_hvs_irq_enable_eof, vc4_hvs.c:1021-1052; deviation DEV-16).
 *
 * The "enabled" flag is the current bind's (pigra_drm_bind_cur: the caller runs
 * inside pigra_drm_hw_enter, so that is its own device's bind). A flag that
 * survived unbind and bind would keep the new line disabled.
 */
static void pigra_drm_hvs_eof_arm(u32 channel)
{
	struct pigra_drm_bind *b = pigra_drm_bind_cur();
	struct pigra_hvs_eof_irq *eof;

	if (!b || channel >= PIGRA_NUM_HVS_CHANNELS)
		return;
	eof = &b->eof_irq[channel];
	if (eof->enabled || eof->desc <= 0)		/* vc4_hvs.c:1026-1027 */
		return;
	enable_irq(eof->desc);				/* vc4_hvs.c:1044 */
	eof->enabled = true;				/* vc4_hvs.c:1051 */
	pigra_verbose(pr_info,
		      "pigra-drm: HVS ch%u-eof IRQ %d enabled (one-shot, bind#%u)\n",
		      channel, eof->desc, b->seq);
}

/* mode_configure.rs: the enable sequence of one head (HVS channel, HDMI PHY and
 * timings, PV timings, HDMI enable) from the DRM-adjusted mode. Returns 0 or a
 * negative errno.
 *
 * `instance` selects the HDMI controller and the PV (0 = HDMI0/PV0,
 * 1 = HDMI1/PV1); any other value is rejected with -EINVAL.
 *
 * The sink's `is_hdmi` (the DVI branch of post_crtc_enable,
 * vc4_hdmi.c:1678-1689) is read back with the rest of the connector snapshot
 * through `pigra_drm_hdmi_output_config`.
 *
 * The timing arguments are the adjusted mode's crtc_* fields, which
 * pigra_encoder_atomic_check has rebuilt with CRTC_STEREO_DOUBLE (doubled for
 * frame packing). The mode that covers_screen compares with, crtc->state->mode,
 * goes to the flush instead (pigra_crtc_atomic_flush).
 *
 * `hvs_hdisplay` / `hvs_vdisplay` are drm_mode_get_hv_timing of the same mode,
 * the numbers vc6_hvs_init_channel programs into FWIDTH and LINES
 * (vc4_hvs.c:1523): the full frame of an interlaced mode
 * (drm_modes.c:1320-1330), where crtc_vdisplay is the field.
 *
 * @colour is the CRTC state's: the channel init ends with programming it
 * (vc4_hvs.c:1540).
 */
int pigra_drm_configure_mode(uint32_t hdisplay, uint32_t htotal,
			     uint32_t hsync_start, uint32_t hsync_end,
			     uint32_t vdisplay, uint32_t vtotal,
			     uint32_t vsync_start, uint32_t vsync_end,
			     uint32_t hvs_hdisplay, uint32_t hvs_vdisplay,
			     uint32_t pixel_clock_khz, uint32_t flags,
			     uint32_t instance,
			     const struct pigra_crtc_colour *colour);

/*
 * mode_configure.rs: the odd-h block of vc4_hdmi_encoder_atomic_check
 * (vc4_hdmi.c:1783-1803). Fixes *hsync_start / *hsync_end of the adjusted mode
 * in place; returns 0 or -EINVAL (no log line, as upstream).
 */
int pigra_drm_hdmi_encoder_check_odd_h(u32 instance, u16 *hsync_start,
				       u16 *hsync_end, u16 hdisplay,
				       u16 htotal, u32 flags);

/* ---- simple-display-pipe callbacks -------------------------------------- */

static enum drm_mode_status
pigra_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
		      const struct drm_display_mode *mode)
{
	/* No clock test here: upstream's CRTC mode_valid has none. The limit is
	 * the connector's tmds_char_rate_valid
	 * (pigra_hdmi_tmds_char_rate_valid), which
	 * drm_hdmi_connector_mode_valid runs on every probed mode at 8 bpc
	 * (drm_hdmi_state_helper.c:979, :983) and
	 * drm_atomic_helper_connector_hdmi_check on every committed one. */
	(void)pipe;

	/* Mirror of vc4_crtc_mode_valid (vc4_crtc.c:720-731): DBLSCAN is the
	 * only flag the CRTC refuses. Interlaced modes pass. */
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		return MODE_NO_DBLESCAN;

	return MODE_OK;
}

/* Forward declarations for pigra_pipe_instance below; the definitions are near
 * the end of the file.
 */
struct pigra_drm_modeset;
static struct pigra_drm_modeset *pigra_drm_ms_singleton;
static u32 pigra_pipe_instance(struct drm_simple_display_pipe *pipe);

/* ---- HDMI 2.0 scrambling / SCDC ----------------------------------------- */
/*
 * Mirror of vc4_hdmi_enable_scrambling (vc4_hdmi.c:804-840),
 * vc4_hdmi_disable_scrambling (:842-871) and vc4_hdmi_scrambling_wq (:873-888).
 *
 * Above a 340 MHz TMDS character rate HDMI 2.0 requires scrambling and the 1/40
 * TMDS bit-clock ratio, and both have to be set in the sink over SCDC before
 * any scrambled data is sent. The source half, the read-modify-write of
 * HDMI_SCRAMBLER_CTL.ENABLE, is in pigra_hdmi::scrambler; the sink half is
 * DDC/I2C and is here.
 *
 * Order against the PHY (vc4_hdmi.c:1568-1571, :954-957): the sink is told the
 * clock ratio before the PHY drives the first clock, and is reset only after
 * the PHY is off. mode_configure.rs calls the two functions there.
 *
 * Upstream computes the rate from vc4_hdmi->saved_adjusted_mode under
 * vc4_hdmi->mutex. The simple display pipe has no encoder state of its own, so
 * here the rate comes from the connector state pigra_pipe_enable saves before
 * it programs the mode.
 *
 * The polling work below is a start-up loop, not a watchdog: like upstream's it
 * stops the first time the sink reports good status. A sink that loses its
 * SCDC state later is covered by the two mechanisms upstream has:
 *
 *   1. vc4_hdmi_reset_link (vc4_hdmi.c:282-361), called by
 *      vc4_hdmi_handle_hotplug (:363-398) on every connected detect in a
 *      -EDEADLK retry loop: pigra_hdmi_reset_link, called from
 *      pigra_connector_detect_ctx. It reads SCDC_TMDS_CONFIG back over DDC and,
 *      when the sink's SCDC_SCRAMBLING_ENABLE bit disagrees with what the
 *      active mode needs (:344), forces a full drm_atomic_helper_reset_crtc
 *      (:360): HDMI 2.0 forbids changing the sink's TMDS clock ratio while data
 *      is transmitted. With the HPD interrupt (pigra_drm_hdmi_hotplug_init) a
 *      re-plug is a connected detect, so SCDC is negotiated again after it.
 *   2. scdc_enabled set at bind (vc4_hdmi.c:3295-3302): pigra_drm_scrambling_bind
 *      sets ctx->enabled for a variant above HDMI_14_MAX_TMDS_CLK, so the first
 *      pigra_drm_disable_scrambling runs and puts source and sink into a known
 *      state.
 */
/* = pigra_regs::hdmi::core::HDMI_14_MAX_TMDS_CLK. */
#define PIGRA_HDMI_14_MAX_TMDS_CLK		(340 * 1000 * 1000) /* vc4_hdmi.c:118 */
#define PIGRA_SCRAMBLING_POLLING_DELAY_MS	1000		    /* vc4_hdmi.c:802 */

/* mode_configure.rs: the read-modify-write of HDMI_SCRAMBLER_CTL.ENABLE on
 * `instance`'s HDMI core bank. */
int pigra_drm_hdmi_set_scrambling(uint32_t instance, bool enable);

/*
 * The scrambling context of HDMI @instance of the current bind. Every caller
 * (pipe enable and disable inside pigra_drm_hw_enter, the boot-time disable in
 * probe after pigra_drm_modeset_init) acts for that bind.
 */
static struct pigra_scrambling_ctx *pigra_drm_scrambling_ctx(u32 instance)
{
	struct pigra_drm_bind *b = pigra_drm_bind_cur();

	if (!b || instance >= PIGRA_NUM_HVS_CHANNELS)
		return NULL;
	return &b->scrambling[instance];
}

/* vc4_hdmi_supports_scrambling (vc4_hdmi.c:124-138). */
static bool pigra_drm_supports_scrambling(struct drm_connector *conn)
{
	const struct drm_display_info *display;

	if (!conn)
		return false;

	display = &conn->display_info;
	if (!display->is_hdmi)
		return false;

	if (!display->hdmi.scdc.supported ||
	    !display->hdmi.scdc.scrambling.supported)
		return false;

	return true;
}

/*
 * vc4_hdmi_mode_needs_scrambling (vc4_hdmi.c:140-147). Upstream computes
 * drm_hdmi_compute_mode_clock(mode, output_bpc, output_format), which is the
 * value drm_atomic_helper_connector_hdmi_check stored in
 * conn_state->hdmi.tmds_char_rate (hdmi_compute_clock,
 * drm_hdmi_state_helper.c:580-600), so the caller passes that rate. At 10 and
 * 12 bpc it is 1.25 and 1.5 times the pixel clock.
 */
static bool pigra_drm_mode_needs_scrambling(unsigned long long tmds_char_rate)
{
	return tmds_char_rate > PIGRA_HDMI_14_MAX_TMDS_CLK;
}

/*
 * vc4_hdmi_scrambling_wq (vc4_hdmi.c:873-888): set the sink side again until
 * the sink reports that it is descrambling, then stop. On the system workqueue
 * instead of upstream's system_percpu_wq: this work only does DDC I/O and needs
 * no CPU affinity.
 */
static void pigra_drm_scrambling_wq(struct work_struct *work)
{
	struct pigra_scrambling_ctx *ctx =
		container_of(to_delayed_work(work), struct pigra_scrambling_ctx,
			     work);

	if (!ctx->conn)
		return;

	if (drm_scdc_get_scrambling_status(ctx->conn))
		return;

	drm_scdc_set_high_tmds_clock_ratio(ctx->conn, true);
	drm_scdc_set_scrambling(ctx->conn, true);

	schedule_delayed_work(&ctx->work,
			      msecs_to_jiffies(PIGRA_SCRAMBLING_POLLING_DELAY_MS));
}

/* vc4_hdmi_enable_scrambling (vc4_hdmi.c:804-840). */
static void pigra_drm_enable_scrambling(u32 instance, struct drm_connector *conn,
					unsigned long long tmds_char_rate)
{
	struct pigra_scrambling_ctx *ctx = pigra_drm_scrambling_ctx(instance);

	if (!ctx)
		return;

	if (!pigra_drm_supports_scrambling(conn))
		return;

	if (!pigra_drm_mode_needs_scrambling(tmds_char_rate))
		return;

	/* ctx->work and ctx->conn are set once at bind
	 * (pigra_drm_scrambling_bind, vc4_hdmi.c:3282); `conn` is the same
	 * connector, pipe->connector of the pipe it was bound to. */

	/* Sink first: HDMI 2.0 forbids sending scrambled data before the sink
	 * has been configured for it (vc4_hdmi.c:826-827). */
	drm_scdc_set_high_tmds_clock_ratio(conn, true);
	drm_scdc_set_scrambling(conn, true);

	pigra_drm_hdmi_set_scrambling(instance, true); /* vc4_hdmi.c:830-831 */

	ctx->enabled = true;

	schedule_delayed_work(&ctx->work,
			      msecs_to_jiffies(PIGRA_SCRAMBLING_POLLING_DELAY_MS));

	pigra_verbose(pr_info,
		      "pigra-drm: HDMI%u scrambling enabled (TMDS %llu Hz > 340 MHz)\n",
		      instance, tmds_char_rate);
}

/* vc4_hdmi_disable_scrambling (vc4_hdmi.c:842-871). */
static void pigra_drm_disable_scrambling(u32 instance, bool source_reg)
{
	struct pigra_scrambling_ctx *ctx = pigra_drm_scrambling_ctx(instance);

	if (!ctx)
		return;

	if (!ctx->enabled) /* vc4_hdmi.c:852-853 */
		return;
	ctx->enabled = false;

	cancel_delayed_work_sync(&ctx->work); /* vc4_hdmi.c:857 */

	/* Only with a runtime-PM reference held: without one the HDMI core
	 * bank has no clock. */
	if (source_reg)
		pigra_drm_hdmi_set_scrambling(instance, false); /* vc4_hdmi.c:863-864 */

	if (ctx->conn) {
		drm_scdc_set_scrambling(ctx->conn, false);	    /* :867 */
		drm_scdc_set_high_tmds_clock_ratio(ctx->conn, false); /* :868 */
	}

	/* Upstream is silent here. */
	pigra_verbose(pr_info, "pigra-drm: HDMI%u scrambling disabled\n",
		      instance);
}

/*
 * vc4_hdmi_disable_scrambling where vc4_crtc_disable reaches it, inside the
 * encoder's post_crtc_powerdown (vc4_crtc.c:560, vc4_hdmi.c:957): after the PV
 * reset, the HVS channel stop and the PHY disable. Called from
 * mode_configure.rs hdmi_post_crtc_powerdown on two paths:
 *   - the CRTC disable (pigra_pipe_disable), inside pigra_drm_hw_enter;
 *   - the boot-time vc4_crtc_disable_at_boot (vc4_crtc.c:568-627), only when the
 *     PV was found running at probe. The bind-time preset
 *     (pigra_drm_scrambling_bind) makes it run instead of returning early. The
 *     device is not registered yet, so it needs no drm_dev_enter.
 * Sleeps (cancel_delayed_work_sync, SCDC over DDC); its callers hold no lock
 * the scrambling work takes.
 */
void pigra_drm_hdmi_disable_scrambling(u32 instance, bool source_reg)
{
	pigra_drm_disable_scrambling(instance, source_reg);
}

/* Teardown: a delayed work must not outlive the connector it points at.
 * Registered only after pigra_drm_scrambling_bind has initialised both works
 * (pigra_drm_modeset_init), so every work cancelled here is initialised. @ptr is
 * this device's bind->scrambling[], so a late release of an unbound device
 * cancels its own works, never the next bind's. */
static void pigra_drm_scrambling_drmm_cb(struct drm_device *drm, void *ptr)
{
	struct pigra_scrambling_ctx *ctx = ptr;
	unsigned int i;

	(void)drm;

	for (i = 0; i < PIGRA_NUM_HVS_CHANNELS; i++) {
		cancel_delayed_work_sync(&ctx[i].work);
		ctx[i].enabled = false;
		ctx[i].conn = NULL;
	}
}

/* ---- HDMI connector state for the hardware ------------------------------ */
/*
 * The InfoFrames come from the DRM helpers, as on vc4 (vc4_hdmi.c:513, :1699):
 * drm_atomic_helper_connector_hdmi_check builds them
 * (hdmi_generate_infoframes, drm_hdmi_state_helper.c:866-898) and
 * drm_atomic_helper_connector_hdmi_update_infoframes
 * (drm_hdmi_state_helper.c:1221-1283, called from
 * pigra_encoder_atomic_enable) writes them through .write_infoframe.
 *
 * Here is the per-instance copy of the HDMI connector state that
 * `pigra_drm_configure_mode` programs from. vc4 reads that state in three
 * places on the enable path:
 *   - vc4_hdmi_encoder_atomic_mode_set (vc4_hdmi.c:1710-1722): output_bpc and
 *     output_format, for the deep-colour and GCP setup of vc4_hdmi_set_timings
 *   - vc4_hdmi_encoder_pre_crtc_configure (vc4_hdmi.c:1493): tmds_char_rate,
 *     for the HSM and BVB clock floors and the PHY PLL
 *   - vc5_hdmi_csc_setup (:1212, :1227, :1229, :1235): is_limited_range,
 *     output_format and colorspace, for the CSC matrix and the VEC interface
 * Values are copied, not the state pointer, so nothing here can outlive the
 * commit that produced it. `valid` is rewritten on every enable.
 */
#define PIGRA_HDMI_VENDOR	"Broadcom"	/* vc4_hdmi.c:554 */
#define PIGRA_HDMI_PRODUCT	"Videocore"	/* vc4_hdmi.c:554 */

struct pigra_hdmi_output_cfg {
	unsigned long long tmds_char_rate;	/* Hz */
	u32 output_bpc;				/* 8 / 10 / 12 */
	u32 output_format;			/* enum drm_output_color_format */
	u32 colorspace;				/* enum drm_colorspace */
	bool is_limited_range;
	bool is_hdmi;				/* display_info.is_hdmi */
	bool valid;
};
static struct pigra_hdmi_output_cfg pigra_drm_hdmi_output[PIGRA_NUM_HVS_CHANNELS];

/*
 * Snapshot `cs` for `instance`. `valid` stays false when the helper never
 * computed a configuration (tmds_char_rate == 0, i.e.
 * drm_atomic_helper_connector_hdmi_check returned early at
 * drm_hdmi_state_helper.c:923-924), so configure_mode reports an error instead
 * of programming a zero clock.
 */
static void pigra_drm_hdmi_output_save(u32 instance,
				       const struct drm_connector_state *cs)
{
	struct pigra_hdmi_output_cfg *cfg;

	if (instance >= PIGRA_NUM_HVS_CHANNELS)
		return;
	cfg = &pigra_drm_hdmi_output[instance];

	cfg->valid = false;
	if (!cs || !cs->hdmi.tmds_char_rate)
		return;

	cfg->tmds_char_rate = cs->hdmi.tmds_char_rate;
	cfg->output_bpc = cs->hdmi.output_bpc;
	cfg->output_format = cs->hdmi.output_format;
	cfg->colorspace = cs->colorspace;
	cfg->is_limited_range = cs->hdmi.is_limited_range;
	/* `display->is_hdmi` as vc4_hdmi.c:1639 and :1667 read it: the flag
	 * drm_edid_connector_update parsed from the EDID (hotplug in
	 * pigra_connector_detect_ctx). */
	cfg->is_hdmi = cs->connector->display_info.is_hdmi;
	cfg->valid = true;
}

/* See modeset_shim.h for the contract. */
void pigra_drm_hdmi_enable_scrambling(u32 instance)
{
	struct pigra_scrambling_ctx *ctx = pigra_drm_scrambling_ctx(instance);
	const struct pigra_hdmi_output_cfg *cfg;

	if (!ctx)
		return;
	cfg = &pigra_drm_hdmi_output[instance];
	pigra_drm_enable_scrambling(instance, ctx->conn,
				    cfg->valid ? cfg->tmds_char_rate : 0);
}

/* See modeset_shim.h for the contract. */
int pigra_drm_hdmi_output_config(u32 instance, u32 *output_bpc,
				 u32 *output_format, u32 *colorspace,
				 bool *is_limited_range, u64 *tmds_char_rate,
				 bool *is_hdmi)
{
	const struct pigra_hdmi_output_cfg *cfg;

	if (instance >= PIGRA_NUM_HVS_CHANNELS || !output_bpc ||
	    !output_format || !colorspace || !is_limited_range ||
	    !tmds_char_rate || !is_hdmi)
		return -EINVAL;

	cfg = &pigra_drm_hdmi_output[instance];
	if (!cfg->valid)
		return -ENODEV;

	*output_bpc = cfg->output_bpc;
	*output_format = cfg->output_format;
	*colorspace = cfg->colorspace;
	*is_limited_range = cfg->is_limited_range;
	*tmds_char_rate = cfg->tmds_char_rate;
	*is_hdmi = cfg->is_hdmi;
	return 0;
}

/*
 * Hardware gate for the commit-path hooks.
 *
 * vc4 brackets every commit hook that touches hardware with drm_dev_enter/exit
 * (vc4_crtc.c:686 atomic_enable, :528 vc4_crtc_disable, :821/:839 vblank,
 * vc4_hvs.c:1818 atomic_flush). drm_dev_enter does not serve here: PinnedDrop
 * calls drm_dev_unplug first (vc4_drv.c:458) and drm_atomic_helper_shutdown
 * after it, and that shutdown's pipe_disable must still stop the PV and the
 * HVS, which vc4's bracketed disable skips at unbind. So the same mechanism
 * (clear a flag, then synchronize_srcu: drm_dev_synchronize_unplug,
 * drm_drv.c:483-493) runs on an SRCU of our own, closed after the shutdown and
 * before PinnedDrop clears the statics and disables the clocks. It also covers
 * an FBIO* ioctl that passed file_fb_info (fb_chrdev.c:19-28) before the fbdev
 * unregister, which can reach drm_client_modeset_commit after the shutdown
 * released the modeset locks. The live device is a pointer that is compared and
 * never dereferenced, so a commit on a previous bind's drm_device stays refused
 * after a rebind.
 */
DEFINE_STATIC_SRCU(pigra_drm_hw_srcu);
static struct drm_device *pigra_drm_hw_dev;

/* Hooks refused because their device's hardware is torn down. */
static atomic_t pigra_drm_hook_after_teardown = ATOMIC_INIT(0);

/* drm_dev_enter (drm_drv.c:453-464) on the gate above. */
static bool pigra_drm_hw_enter(const struct drm_device *dev, int *idx)
{
	*idx = srcu_read_lock(&pigra_drm_hw_srcu);
	if (READ_ONCE(pigra_drm_hw_dev) != dev) {
		srcu_read_unlock(&pigra_drm_hw_srcu, *idx);
		atomic_inc(&pigra_drm_hook_after_teardown);
		return false;
	}
	return true;
}

/* drm_dev_exit (drm_drv.c:473-476). */
static void pigra_drm_hw_exit(int idx)
{
	srcu_read_unlock(&pigra_drm_hw_srcu, idx);
}

/* Probe, before drm_dev_register makes the device reachable. */
void pigra_drm_hw_revive(struct drm_device *dev)
{
	WRITE_ONCE(pigra_drm_hw_dev, dev);
}

/* PinnedDrop, after drm_atomic_helper_shutdown: the two steps of
 * drm_dev_synchronize_unplug (drm_drv.c:491-492, called by drm_dev_unplug
 * :507). On return no hook that entered before is running and every later one
 * bails. */
void pigra_drm_hw_kill(void)
{
	WRITE_ONCE(pigra_drm_hw_dev, NULL);
	synchronize_srcu(&pigra_drm_hw_srcu);
}

u32 pigra_drm_hook_after_teardown_count(void)
{
	return (u32)atomic_read(&pigra_drm_hook_after_teardown);
}

/* The colour part of @cstate for crtc_colour.rs. */
static struct pigra_crtc_colour
pigra_crtc_colour_of(const struct drm_crtc_state *cstate)
{
	struct pigra_crtc_colour colour = {
		.gamma_size = cstate->crtc->gamma_size,
	};

	if (cstate->gamma_lut) {
		colour.gamma_lut = cstate->gamma_lut->data;
		colour.gamma_lut_len = drm_color_lut_size(cstate->gamma_lut);
	}
	if (cstate->ctm)
		colour.ctm = cstate->ctm->data;
	return colour;
}

static void pigra_pipe_enable(struct drm_simple_display_pipe *pipe,
			      struct drm_crtc_state *cstate,
			      struct drm_plane_state *pstate)
{
	const struct drm_display_mode *mode = &cstate->adjusted_mode;
	const struct pigra_crtc_colour colour = pigra_crtc_colour_of(cstate);
	struct drm_crtc *crtc = &pipe->crtc;
	u32 instance = pigra_pipe_instance(pipe);
	int hvs_hdisplay, hvs_vdisplay;
	unsigned long flags;
	bool held;
	int rc;
	int idx;

	drm_dbg(crtc->dev, "Enabling CRTC %s (%u) connected to Encoder %s (%u)\n",
		crtc->name, crtc->base.id, pipe->encoder.name,
		pipe->encoder.base.id);				/* vc4_crtc.c:683-684 */

	/* vc4_crtc_atomic_enable returns at once on a torn-down device
	 * (vc4_crtc.c:686-687). The event pigra_crtc_atomic_flush left for this
	 * enable is sent here, because commit_hw_done WARNs on an event nobody
	 * consumed (drm_atomic_helper.c:2762-2763). */
	if (!pigra_drm_hw_enter(pipe->crtc.dev, &idx)) {
		pigra_crtc_send_vblank(crtc);
		return;
	}

	/* Copy the HDMI connector state before the hardware is programmed:
	 * `pigra_drm_configure_mode` reads it back through
	 * `pigra_drm_hdmi_output_config`. Upstream copies the same fields in
	 * vc4_hdmi_encoder_atomic_mode_set (vc4_hdmi.c:1710-1722), which runs
	 * before the CRTC enable. After drm_atomic_helper_swap_state the
	 * connector's ->state is the new state, and the next commit's swap
	 * waits for this one's hw_done, so it is stable for this call. */
	pigra_drm_hdmi_output_save(instance, pipe->connector->state);

	/* vc4_crtc.c:691-694, before vc4_hvs_atomic_enable (:696) and config_pv
	 * (:701): vblank handling is on before the CRTC starts. With the default
	 * configuration (offdelay drm_vblank_offdelay, disable_immediate = true,
	 * drm_vblank.c:1556-1564) the IRQ is on only while someone holds a vblank
	 * reference (drm_vblank.c:1538-1539) and goes off on the first vblank
	 * after the last one is dropped (drm_vblank.c:1981-1991).
	 *
	 * Two rules follow. First, every event held for a vblank holds its own
	 * reference until it is sent (vc4_hvs.c:1728, vc4_crtc.c:869-871), or DRM
	 * could switch vblank off under a waiting flip: pigra_crtc_atomic_flush
	 * and this function take it before pigra_flip_event_hold_locked, and
	 * pigra_drm_check_and_deliver_flip_done, the stale arm of
	 * pigra_flip_event_hold_locked and pigra_pipe_disable drop it after the
	 * send. Second, nothing but .enable_vblank / .disable_vblank writes
	 * PV_INTEN while DRM can have vblank on (irq_handler.rs pv_bind_clear and
	 * pv_unbind_clear run outside that window): a masked IRQ that DRM
	 * believes is on is not enabled again by a later get
	 * (drm_vblank.c:1240-1241). */
	drm_crtc_vblank_on(crtc);

	/* Program the hardware from the DRM-adjusted mode. A failure is logged
	 * but not fatal: the commit must still complete, or its waiters block.
	 * The screen may then keep the previous picture until userspace
	 * retries. */
	drm_mode_get_hv_timing(mode, &hvs_hdisplay, &hvs_vdisplay);
	rc = pigra_drm_configure_mode(mode->crtc_hdisplay, mode->crtc_htotal,
				      mode->crtc_hsync_start,
				      mode->crtc_hsync_end,
				      mode->crtc_vdisplay, mode->crtc_vtotal,
				      mode->crtc_vsync_start,
				      mode->crtc_vsync_end,
				      hvs_hdisplay, hvs_vdisplay,
				      mode->crtc_clock, mode->flags, instance,
				      &colour);
	if (rc)
		dev_err(pipe->crtc.dev->dev,
			"pigra-drm: configure_mode(inst=%u) failed: %d\n",
			instance, rc);

	/* The enabling commit's flip event, which pigra_crtc_atomic_flush left
	 * in cstate->event, is taken now that vblank is on, as upstream takes it
	 * after drm_crtc_vblank_on (vc4_crtc.c:694) in vc4_hvs_atomic_enable
	 * (:696), vc4_hvs_update_dlist (vc4_hvs.c:1725-1738): a vblank reference
	 * (vc4_hvs.c:1728) and the LACT-gated slot, sent on the first vblank that shows
	 * the committed dlist (pigra_drm_check_and_deliver_flip_done). This is
	 * an enable from off. The modeset of a lit CRTC arrives here without an
	 * event, because pigra_pipe_disable sent it (vc4_crtc.c:668).
	 *
	 * Upstream WARNs and still holds an event whose reference failed. Here
	 * such an event is sent at once and counted in FLIP_EVENT_IMMEDIATE, and
	 * so is one of a configure_mode that failed: the PV may not scan, and no
	 * vblank would release it. */
	if (cstate->event) {
		held = !rc && !drm_WARN_ON(crtc->dev, drm_crtc_vblank_get(crtc));
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		if (!held)
			drm_crtc_send_vblank_event(crtc, cstate->event);
		else if (PIGRA_ABLATE_FLIP_DONE_GATE)
			drm_crtc_arm_vblank_event(crtc, cstate->event);
		else
			pigra_flip_event_hold_locked(crtc, instance, cstate->event);
		cstate->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		if (held)
			pigra_drm_count_flip_event_enable_held(instance);
		else
			pigra_drm_count_flip_event_immediate(instance);
	}
	pigra_drm_hw_exit(idx);				/* vc4_crtc.c:717 */
}

/* The msleep(20) closing vc4_crtc_atomic_disable (vc4_crtc.c:669), after its
 * event send (:668). */
#define PIGRA_CRTC_DISABLE_TAIL_DELAY_MS 20

static void pigra_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct drm_pending_vblank_event *held;
	u32 instance = pigra_pipe_instance(pipe);
	unsigned long flags;
	bool hw;
	int idx;
	int rc;

	drm_dbg(pipe->crtc.dev,
		"Disabling CRTC %s (%u) connected to Encoder %s (%u)\n",
		pipe->crtc.name, pipe->crtc.base.id, pipe->encoder.name,
		pipe->encoder.base.id);				/* vc4_crtc.c:652-653 */

	/* vc4_crtc_atomic_disable keeps drm_crtc_vblank_off and the event send
	 * outside the bracket and gates only the hardware steps (vc4_crtc.c:658,
	 * :660, :528, :668); the same split here. */
	hw = pigra_drm_hw_enter(pipe->crtc.dev, &idx);

	/* The scrambling teardown is not here: it follows the PHY disable,
	 * inside pigra_drm_crtc_disable below (vc4_hdmi.c:954-957). */

	/* Before the output is turned off (vc4_crtc.c:658):
	 * drm_crtc_vblank_off sends the armed events, so no client waits for a
	 * vblank that will not come.
	 */
	drm_crtc_vblank_off(&pipe->crtc);

	/*
	 * drm_crtc_vblank_off sends only the events armed on DRM core's queue
	 * (drm_vblank.c:1403-1415). A flip event held in our LACT-gated slot is
	 * invisible to it, and with the PV IRQ off
	 * pigra_drm_check_and_deliver_flip_done can no longer send it: the
	 * client would wait until the next enable. So it is sent here under
	 * event_lock and its vblank reference dropped. Upstream has no such
	 * step: an event left in vc4_crtc->event survives vblank_off and is
	 * overwritten unsent at the next enable (vc4_hvs.c:1733). Both drivers
	 * reach that state only after DRM's 10 s flip_done timeout.
	 */
	spin_lock_irqsave(&pipe->crtc.dev->event_lock, flags);
	held = pigra_drm_pending_flip_event[instance];
	pigra_drm_pending_flip_event[instance] = NULL;
	if (held)
		drm_crtc_send_vblank_event(&pipe->crtc, held);
	spin_unlock_irqrestore(&pipe->crtc.dev->event_lock, flags);
	if (held) {
		drm_crtc_vblank_put(&pipe->crtc);
		pigra_verbose(pr_info,
			      "pigra-drm: pipe_disable(inst=%u) delivered held flip event\n",
			      instance);
	}

	/* Turn the output off as vc4_crtc_atomic_disable does
	 * (vc4_crtc.c:643-670). */
	if (hw) {
		rc = pigra_drm_crtc_disable(instance);
		if (rc)
			pr_warn("pigra-drm: crtc_disable(inst=%u) failed: %d\n",
				instance, rc);
		pigra_drm_hw_exit(idx);			/* vc4_crtc.c:563 */
	}

	/* vc4_crtc.c:664-669: this commit's own event (crtc->state is the new
	 * state after drm_atomic_helper_swap_state), outside the hardware
	 * bracket as upstream's, then the 20 ms. For a commit that switches the
	 * CRTC off and for the modeset of a lit CRTC: its flip_done completes
	 * here, before the new mode is programmed, and pigra_pipe_enable finds
	 * no event to hold. Counted in FLIP_EVENT_DISABLE_SENT (hvs_dump
	 * CRTC_VBLANK). */
	if (pigra_crtc_send_vblank(&pipe->crtc))
		pigra_drm_count_flip_event_disable_sent(instance);
	msleep(PIGRA_CRTC_DISABLE_TAIL_DELAY_MS);

	/* No LPTRS write here: vc4_hvs_atomic_disable (vc4_crtc.c:662,
	 * vc4_hvs.c:1777-1793) only stops the channel. The enabling commit's
	 * atomic_flush installs the new LPTRS before configure_mode starts the
	 * channel again (commit_planes precedes commit_modeset_enables in
	 * pigra_atomic_commit_tail), the order of vc4_hvs_atomic_enable
	 * (vc4_hvs.c:1768-1774: install_dlist, then init_channel).
	 */
}

/*
 * vc4_crtc_get_margins (vc4_crtc.c:733-762). Every CRTC here is a
 * simple-display-pipe CRTC driven by exactly one connector, pipe->connector, so
 * there is no search. Upstream prefers that connector's new state when it is in
 * the commit on this CRTC (:752-761) and otherwise the copy
 * vc4_crtc_atomic_check cached in vc4_crtc_state (:742-745, :798-801); the
 * simple pipe caches nothing, and connector->state is that same last-committed
 * value. From atomic_flush ps->state is NULL (drm_atomic_helper_swap_state,
 * drm_atomic_helper.c:3368) and connector->state is already the new state.
 */
static void pigra_crtc_get_margins(const struct drm_plane_state *ps,
				   struct drm_connector_tv_margins *m)
{
	struct drm_simple_display_pipe *pipe =
		container_of(ps->crtc, struct drm_simple_display_pipe, crtc);
	const struct drm_connector_state *cs = NULL;

	if (ps->state)
		cs = drm_atomic_get_new_connector_state(ps->state,
							pipe->connector);
	if (!cs || cs->crtc != ps->crtc) /* vc4_crtc.c:753-754 */
		cs = pipe->connector->state;
	*m = cs->tv.margins;
}

/*
 * vc4_plane_margins_adj (vc4_plane.c:526-570), applied to the already-clipped
 * dst rectangle where vc4_plane_setup_clipping_and_scaling calls it
 * (:603-605). Returns 0 or -EINVAL (the margins take the whole mode, or the
 * scaled plane has zero size).
 */
static int pigra_plane_margins_adj(const struct drm_plane_state *ps,
				   struct pigra_plane_desc *d)
{
	const struct drm_crtc_state *crtc_state = NULL;
	struct drm_connector_tv_margins m;
	unsigned int adjhdisplay, adjvdisplay, hdisplay, vdisplay;

	if (ps->state)
		crtc_state = drm_atomic_get_new_crtc_state(ps->state, ps->crtc);
	if (!crtc_state)
		crtc_state = ps->crtc->state;

	pigra_crtc_get_margins(ps, &m);
	if (!m.left && !m.right && !m.top && !m.bottom)
		return 0;

	hdisplay = crtc_state->mode.hdisplay;
	vdisplay = crtc_state->mode.vdisplay;
	if (m.left + m.right >= hdisplay || m.top + m.bottom >= vdisplay)
		return -EINVAL;

	adjhdisplay = hdisplay - (m.left + m.right);
	d->crtc_x = DIV_ROUND_CLOSEST(d->crtc_x * adjhdisplay, hdisplay);
	d->crtc_x += m.left;
	if (d->crtc_x > hdisplay - m.right)
		d->crtc_x = hdisplay - m.right;

	adjvdisplay = vdisplay - (m.top + m.bottom);
	d->crtc_y = DIV_ROUND_CLOSEST(d->crtc_y * adjvdisplay, vdisplay);
	d->crtc_y += m.top;
	if (d->crtc_y > vdisplay - m.bottom)
		d->crtc_y = vdisplay - m.bottom;

	d->crtc_w = DIV_ROUND_CLOSEST(d->crtc_w * adjhdisplay, hdisplay);
	d->crtc_h = DIV_ROUND_CLOSEST(d->crtc_h * adjvdisplay, vdisplay);

	if (!d->crtc_w || !d->crtc_h)
		return -EINVAL;

	return 0;
}

/*
 * State subclasses, the counterparts of struct vc4_plane_state (lbm_handle,
 * upm_handle[], vc4_drv.h:496-499; dlist_count) and struct vc4_crtc_state
 * (->mm, vc4_drv.h:729-739: the CRTC's dlist allocation and its
 * dlist_programmed flag). Every plane (primary, overlay, cursor) and both CRTCs
 * carry one; the hooks that create and free them are below
 * (pigra_plane_create_state / _duplicate_state / _destroy_state and the CRTC
 * trio). pigra_check_initial_states verifies at bind that every initial state is
 * one of these.
 *
 * Invariant: a plane state's non-zero handles are exactly the references it
 * owns, taken by pigra_drm_plane_alloc (check) or pigra_drm_hw_get (duplicate)
 * and dropped once by pigra_drm_hw_put (destroy, or the disable arm of the
 * check).
 */
struct pigra_plane_state {
	struct drm_plane_state base;
	struct pigra_hw_handles hw;	/* owned references, 0 = none */
	u32 dlist_count;		/* dwords, from the last check */
	struct pigra_plane_words words;	/* vc4_state->dlist and its offsets */
};

struct pigra_crtc_state {
	struct drm_crtc_state base;
	u32 dlist_id;			/* 0 = none */
	bool dlist_programmed;		/* vc4_hvs.c:1705 */
};

/* As vc4_drv.h:526-527 and :753-754. */
#define to_pigra_plane_state(_state) \
	container_of_const(_state, struct pigra_plane_state, base)
#define to_pigra_crtc_state(_state) \
	container_of_const(_state, struct pigra_crtc_state, base)

/*
 * Collect one plane_state into a pigra_plane_desc. Returns true if the plane is
 * visible and has an fb, i.e. contributes to the composed dlist; false if the
 * caller should skip this plane.
 *
 * paddr convention: bo->dma_addr + fb->offsets[i] only; the source-crop offset
 * is applied by the Rust mirror (vc4_plane.c:2301). Callers must not use
 * drm_fb_dma_get_gem_addr(), which adds the crop already.
 */
/*
 * The framebuffer half of pigra_fill_plane_desc: @fb's memory planes (paddr
 * convention above), modifier, fourcc and size. The async page flip calls it
 * alone to put the flip's fb into a copy of the primary's desc. False when a
 * memory plane has no GEM object.
 */
static bool pigra_desc_set_fb(struct pigra_plane_desc *d,
			      struct drm_framebuffer *fb)
{
	unsigned int i;

	memset(d->paddrs, 0, sizeof(d->paddrs));
	memset(d->pitches, 0, sizeof(d->pitches));
	for (i = 0; i < fb->format->num_planes && i < 3; i++) {
		struct drm_gem_dma_object *bo = drm_fb_dma_get_gem_obj(fb, i);

		if (!bo)
			return false;
		d->paddrs[i]  = (u64)bo->dma_addr + fb->offsets[i];
		d->pitches[i] = fb->pitches[i];
	}

	d->modifier = fb->modifier;
	d->fourcc   = fb->format->format;
	d->fb_width = fb->width;	/* 7.4.0 vc4_plane.c:960-964 */
	return true;
}

static bool pigra_fill_plane_desc(struct drm_plane_state *ps,
				  struct pigra_plane_desc *d)
{
	if (!ps || !ps->crtc || !ps->fb || !ps->visible)
		return false;

	memset(d, 0, sizeof(*d));
	if (!pigra_desc_set_fb(d, ps->fb))
		return false;

	d->src_x = ps->src.x1;
	d->src_y = ps->src.y1;
	d->src_w = drm_rect_width(&ps->src);
	d->src_h = drm_rect_height(&ps->src);

	d->crtc_x = ps->dst.x1;
	d->crtc_y = ps->dst.y1;
	d->crtc_w = drm_rect_width(&ps->dst);
	d->crtc_h = drm_rect_height(&ps->dst);
	/* The request vc4_lbm_channel_size reads (7.4.0 vc4_plane.c:903-905). */
	d->unclipped_crtc_w = ps->crtc_w;
	if (pigra_plane_margins_adj(ps, d)) {
		drm_dbg_kms(ps->plane->dev,
			    "[PLANE:%d:%s] TV margins leave no room for the plane\n",
			    ps->plane->base.id, ps->plane->name);
		return false;
	}

	d->alpha_16         = ps->alpha;
	d->pixel_blend_mode = ps->pixel_blend_mode;
	d->color_encoding   = ps->color_encoding;
	d->color_range      = ps->color_range;
	/*
	 * The plane's identity, its compose position and the handles its check
	 * allocated. No channel: the flushing CRTC supplies it.
	 */
	d->plane_idx       = drm_plane_index(ps->plane);
	d->normalized_zpos = ps->normalized_zpos;
	d->hw              = to_pigra_plane_state(ps)->hw;
	d->words           = &to_pigra_plane_state(ps)->words;
	/*
	 * Every plane type attaches these properties
	 * (pigra_plane_create_vc4_properties, as vc4_plane_init does), and a
	 * plane userspace never set carries the property defaults the core
	 * copied into its state: ROTATE_0, scaling_filter DEFAULT,
	 * chroma_siting_h 0, chroma_siting_v 0x8000 (vc4_plane.c:2910). The
	 * mirror applies the siting only on a subsampled axis, as
	 * vc4_write_scaling_parameters does (:990-992).
	 */
	d->rotation        = ps->rotation;
	d->scaling_filter  = ps->scaling_filter;
	d->chroma_siting_h = ps->chroma_siting_h;
	d->chroma_siting_v = ps->chroma_siting_v;
	return true;
}

static int pigra_pipe_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	u32 instance = pigra_pipe_instance(pipe);
	int idx;
	int ret;

	if (!pigra_drm_hw_enter(pipe->crtc.dev, &idx))	/* vc4_crtc.c:821-822 */
		return -ENODEV;

	/* Enable the channel's EOF IRQ on the first vblank enable of this pipe
	 * (once per channel and bind). Upstream enables it only while stale
	 * dlist entries wait (vc4_hvs.c:1191; deviation DEV-16). */
	pigra_drm_hvs_eof_arm(/*channel=*/instance);
	ret = pigra_drm_pv_enable_vblank(instance);
	pigra_drm_hw_exit(idx);				/* vc4_crtc.c:826 */
	return ret;
}

static void pigra_pipe_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	int idx;

	if (!pigra_drm_hw_enter(pipe->crtc.dev, &idx))	/* vc4_crtc.c:839-840 */
		return;
	pigra_drm_pv_disable_vblank(pigra_pipe_instance(pipe));
	pigra_drm_hw_exit(idx);				/* vc4_crtc.c:845 */
}

/* ---- plane formats: one set for every plane type ----------------------- */

/*
 * Invariant: every plane of every type (both primaries, the overlays, both
 * cursors) advertises the same format list, modifier list and
 * format_mod_supported truth table, and they are vc4's on BCM2712
 * (VC4_GEN_6_D). Upstream builds every plane from one table: vc4_plane_init
 * (vc4_plane.c:2842-2916) copies hvs_formats[] (:32-314) through the generation
 * filter (:2861-2869; on GEN_6_D neither hvs5_only nor hvs6_only drops a row),
 * passes one modifiers[] (:2852-2859) and installs one
 * vc4_format_mod_supported (:2755-2831) whatever the plane type.
 *
 * So all 45 hvs_formats[] rows, in that order, and vc4's five modifiers. The
 * mirror holds every row (pigra-hvs format.rs FORMAT_TABLE, found by fourcc as
 * vc4_get_hvs_format finds it, vc4_plane.c:316-326) and decodes every modifier
 * as vc6_plane_mode_set's tiling switch does (PlaneModifier::from_drm, :2112).
 * T_TILED and SAND64 stay in the list as in vc4's, but no format admits them on
 * GEN_6 (:2761-2765), so the DRM core refuses their framebuffers.
 *
 * Nothing in the resource allocation depends on the plane type: every plane
 * draws LBM, UPM and dlist space from the shared pools at check time
 * (pigra_plane_atomic_check, pigra_drm_plane_alloc).
 */
static const uint32_t pigra_plane_formats[] = {
	DRM_FORMAT_XRGB8888,		/* vc4_plane.c:41-46 */
	/* GBM clients scan out AR24 on the primary. */
	DRM_FORMAT_ARGB8888,		/* :47-52 */
	DRM_FORMAT_ABGR8888,		/* :53-58 */
	DRM_FORMAT_XBGR8888,		/* :59-64 */
	DRM_FORMAT_RGBX8888,		/* :65-70 */
	DRM_FORMAT_RGBA8888,		/* :71-76 */
	DRM_FORMAT_BGRX8888,		/* :77-82 */
	DRM_FORMAT_BGRA8888,		/* :83-88 */
	/* vc4_drv.c:445 starts fbdev in RGB565: the primaries must list it
	 * (pigra_drm_client_setup checks). */
	DRM_FORMAT_RGB565,		/* :89-94 */
	DRM_FORMAT_BGR565,		/* :95-100 */
	DRM_FORMAT_ARGB1555,		/* :101-106 */
	DRM_FORMAT_XRGB1555,		/* :107-112 */
	DRM_FORMAT_RGB888,		/* :113-118 */
	DRM_FORMAT_BGR888,		/* :119-124 */
	DRM_FORMAT_YUV422,		/* :125-130 */
	DRM_FORMAT_YVU422,		/* :131-137 */
	DRM_FORMAT_YUV444,		/* :138-143 */
	DRM_FORMAT_YVU444,		/* :144-150 */
	DRM_FORMAT_YUV420,		/* :151-156 */
	DRM_FORMAT_YVU420,		/* :157-163 */
	DRM_FORMAT_NV12,		/* :164-169 */
	DRM_FORMAT_NV21,		/* :170-175 */
	DRM_FORMAT_NV16,		/* :176-181 */
	DRM_FORMAT_NV61,		/* :182-187 */
	DRM_FORMAT_P030,		/* :188-193 */
	/* Vulkan 10-bit swapchains present AR30 LINEAR. */
	DRM_FORMAT_XRGB2101010,		/* :194-199 */
	DRM_FORMAT_ARGB2101010,		/* :200-205 */
	DRM_FORMAT_ABGR2101010,		/* :206-211 */
	DRM_FORMAT_XBGR2101010,		/* :212-217 */
	DRM_FORMAT_RGB332,		/* :218-223 */
	DRM_FORMAT_BGR233,		/* :224-229 */
	DRM_FORMAT_XRGB4444,		/* :230-235 */
	DRM_FORMAT_ARGB4444,		/* :236-241 */
	DRM_FORMAT_XBGR4444,		/* :242-247 */
	DRM_FORMAT_ABGR4444,		/* :248-253 */
	DRM_FORMAT_BGRX4444,		/* :254-259 */
	DRM_FORMAT_BGRA4444,		/* :260-265 */
	DRM_FORMAT_RGBX4444,		/* :266-271 */
	DRM_FORMAT_RGBA4444,		/* :272-277 */
	DRM_FORMAT_P010,		/* :278-283 */
	DRM_FORMAT_P012,		/* :284-289 */
	DRM_FORMAT_P016,		/* :290-295 */
	DRM_FORMAT_S010,		/* :296-301 */
	DRM_FORMAT_S012,		/* :302-307 */
	DRM_FORMAT_S016,		/* :308-313 */
};

/*
 * vc4_plane_init's modifiers[] (vc4_plane.c:2852-2859), entry for entry.
 * The SAND *_COL_HEIGHT(0) entries are the canonical ones; any col_height
 * parameter is admitted by pigra_format_mod_supported below, which the DRM core
 * consults instead of an exact list match (drm_plane.c:926-927).
 */
static const uint64_t pigra_plane_modifiers[] = {
	DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED,
	DRM_FORMAT_MOD_BROADCOM_SAND128_COL_HEIGHT(0),
	DRM_FORMAT_MOD_BROADCOM_SAND64_COL_HEIGHT(0),
	DRM_FORMAT_MOD_BROADCOM_SAND256_COL_HEIGHT(0),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

/*
 * The dlist is composed in pigra_crtc_atomic_flush; the plane's own
 * atomic_update does nothing, as vc4_plane.c:2493-2501.
 */
static void pigra_overlay_atomic_update(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	(void)plane;
	(void)state;
}

/*
 * Plane state hooks. Installed directly on the overlays and cursors
 * (pigra_plane_funcs) and, through the simple-pipe vtable
 * (drm_simple_kms_helper.c:263-296), on both primaries.
 */

/*
 * vc4_plane_create_state (vc4_plane.c:452-463), the plane's
 * .atomic_create_state (:2836). At drm_mode_config_reset the core first destroys
 * an outgoing state through .atomic_destroy_state, i.e.
 * pigra_plane_destroy_state, which puts its handles, and leaves the plane with
 * no state on an ERR_PTR (drm_mode_config.c:194-198, :203-210).
 */
static struct drm_plane_state *pigra_plane_create_state(struct drm_plane *plane)
{
	struct pigra_plane_state *s;

	s = kzalloc_obj(*s);				/* :456 */
	if (!s)
		return ERR_PTR(-ENOMEM);		/* :457-458 */

	__drm_atomic_helper_plane_state_init(&s->base, plane); /* :460 */
	return &s->base;
}

/*
 * vc4_plane_duplicate_state (vc4_plane.c:347-385): copy the whole subclass,
 * take one reference per handle the copy names, then the core duplicate.
 * The copy carries the stored words, as vc4 kmemdup()s vc4_state->dlist
 * (:373-382); they live inside the state, so that needs no allocation.
 */
static struct drm_plane_state *pigra_plane_duplicate_state(struct drm_plane *plane)
{
	struct pigra_plane_state *s;

	if (WARN_ON(!plane->state))			/* vc4_plane.c:354-355 */
		return NULL;

	s = kmemdup(to_pigra_plane_state(plane->state), sizeof(*s),
		    GFP_KERNEL);			/* :357 */
	if (!s)
		return NULL;

	pigra_drm_hw_get(&s->hw);			/* :361-366 */
	__drm_atomic_helper_plane_duplicate_state(plane, &s->base); /* :371 */
	return &s->base;
}

/* vc4_plane_destroy_state (vc4_plane.c:417-449). */
static void pigra_plane_destroy_state(struct drm_plane *plane,
				      struct drm_plane_state *state)
{
	struct pigra_plane_state *s = to_pigra_plane_state(state);

	(void)plane;
	pigra_drm_hw_put(&s->hw);			/* :425-444 */
	__drm_atomic_helper_plane_destroy_state(&s->base); /* :447 */
	kfree(s);					/* :448 */
}

/* plane_enabled (vc4_plane.c:342-345): an fb on a CRTC. */
static bool pigra_plane_enabled(const struct drm_plane_state *s)
{
	return s->fb && s->crtc;
}

/*
 * vc4_plane_atomic_check (vc4_plane.c:2446-2491) for every plane type:
 * primaries through pigra_primary_atomic_check, overlays and cursors directly.
 *
 * 1. dlist_count = 0 (:2455).
 * 2. Disabled plane: if the old state was enabled, drop the handles the new
 *    state inherited from it by duplication (:2457-2467); nothing else.
 * 3. vc4's clip and scale limits (vc4_plane_setup_clipping_and_scaling,
 *    vc4_plane.c:582-591): min_scale=1, max_scale=INT_MAX, can_position,
 *    can_update_disabled.
 * 4. An invisible plane is not composed (pigra_fill_plane_desc drops it at
 *    flush), so it gets dlist_count 0 and keeps its handles, like upstream's
 *    zero-size early return before allocating (:2476-2478).
 * 5. pigra_drm_plane_alloc: dlist count, then LBM, then UPM per memory plane,
 *    kept or replaced on the state's own handles (:2480-2488), then the state's
 *    words (vc6_plane_mode_set builds vc4_state->dlist here too, at check, and
 *    the flush copies it). Its failure fails the plane check and so the commit
 *    (drm_atomic_helper.c:1053-1059); pigra_drm_plane_alloc logs pool
 *    exhaustion itself, as upstream (vc4_plane.c:1136, :1153, :1241).
 *
 * Invariant: after a successful check, the plane contributes dlist_count dwords
 * to its CRTC's flush iff pigra_fill_plane_desc accepts the state. Both are
 * decided by the same visibility test and desc fill.
 */
static int pigra_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *ns = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *os;
	struct pigra_plane_state *pns;
	struct drm_crtc_state *cs;
	struct pigra_plane_desc d;
	int ret;

	if (!ns)
		return 0;

	pns = to_pigra_plane_state(ns);
	pns->dlist_count = 0;				/* vc4_plane.c:2455 */
	/* The duplicate's words are the old state's: none until rebuilt. */
	pns->words.seq = 0;
	pns->words.count = 0;

	if (!pigra_plane_enabled(ns)) {			/* :2457 */
		os = drm_atomic_get_old_plane_state(state, plane);
		if (os && pigra_plane_enabled(os))	/* :2461 */
			pigra_drm_hw_put(&pns->hw);	/* :2462-2464 */
		return 0;
	}

	cs = drm_atomic_get_new_crtc_state(state, ns->crtc);
	if (!cs)					/* vc4_plane.c:582-586 */
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(ns, cs, 1, INT_MAX, true, true);
	if (ret)					/* :588-591 */
		return ret;

	/*
	 * No list for an off-screen plane. vc4 refuses a multi-plane one, whose
	 * source is clipped to 0 (vc4_plane.c:626-628): deviation DEV-132.
	 */
	if (!ns->visible)
		return 0;

	if (!pigra_fill_plane_desc(ns, &d)) {
		drm_dbg_kms(plane->dev,
			    "[PLANE:%d:%s] pigra check rejected (%d): no fb/BO to describe\n",
			    plane->base.id, plane->name, -EINVAL);
		return -EINVAL;
	}

	ret = pigra_drm_plane_alloc(&d, &pns->hw, &pns->dlist_count, &pns->words);
	if (ret)
		drm_dbg_kms(plane->dev,
			    "[PLANE:%d:%s] pigra plane alloc rejected (%d)\n",
			    plane->base.id, plane->name, ret);
	return ret;
}

/*
 * vc4_format_mod_supported (vc4_plane.c:2755-2831), verbatim but for the name
 * and the generation test, which BCM2712 always passes. The DRM core consults
 * it instead of an exact modifier-list match (drm_plane.c:926-927) for every
 * plane type, primaries included (pigra_primary_funcs), and builds each plane's
 * IN_FORMATS blob from it (drm_plane.c:481-488). fourcc_mod_broadcom_mod()
 * strips the SAND col_height parameter (drm_fourcc.h:1096-1098). The rows it
 * names outside hvs_formats[] (RGBX1010102 and the like) are never asked.
 */
static bool pigra_format_mod_supported(struct drm_plane *plane,
				       uint32_t format,
				       uint64_t modifier)
{
	(void)plane;
	/*
	 * vc6_plane_mode_set() only handles linear, SAND128 and SAND256
	 * (vc4_plane.c:2761-2765; BCM2712 is always GEN_6).
	 */
	if (modifier == DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED ||
	    fourcc_mod_broadcom_mod(modifier) == DRM_FORMAT_MOD_BROADCOM_SAND64)
		return false;

	/* Support T_TILING for RGB formats only. */
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_BGR565:
	case DRM_FORMAT_ARGB1555:
	case DRM_FORMAT_XRGB1555:
		switch (fourcc_mod_broadcom_mod(modifier)) {
		case DRM_FORMAT_MOD_LINEAR:
		case DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED:
			return true;
		default:
			return false;
		}
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV21:
		switch (fourcc_mod_broadcom_mod(modifier)) {
		case DRM_FORMAT_MOD_LINEAR:
		case DRM_FORMAT_MOD_BROADCOM_SAND64:
		case DRM_FORMAT_MOD_BROADCOM_SAND128:
		case DRM_FORMAT_MOD_BROADCOM_SAND256:
			return true;
		default:
			return false;
		}
	case DRM_FORMAT_P030:
		switch (fourcc_mod_broadcom_mod(modifier)) {
		case DRM_FORMAT_MOD_BROADCOM_SAND128:
			return true;
		default:
			return false;
		}
	case DRM_FORMAT_RGBX1010102:
	case DRM_FORMAT_BGRX1010102:
	case DRM_FORMAT_RGBA1010102:
	case DRM_FORMAT_BGRA1010102:
	case DRM_FORMAT_XRGB4444:
	case DRM_FORMAT_ARGB4444:
	case DRM_FORMAT_XBGR4444:
	case DRM_FORMAT_ABGR4444:
	case DRM_FORMAT_RGBX4444:
	case DRM_FORMAT_RGBA4444:
	case DRM_FORMAT_BGRX4444:
	case DRM_FORMAT_BGRA4444:
	case DRM_FORMAT_RGB332:
	case DRM_FORMAT_BGR233:
	case DRM_FORMAT_YUV422:
	case DRM_FORMAT_YVU422:
	case DRM_FORMAT_YUV420:
	case DRM_FORMAT_YVU420:
	case DRM_FORMAT_NV16:
	case DRM_FORMAT_NV61:
	case DRM_FORMAT_P010:
	case DRM_FORMAT_P012:
	case DRM_FORMAT_P016:
	case DRM_FORMAT_S010:
	case DRM_FORMAT_S012:
	case DRM_FORMAT_S016:
	default:
		return (modifier == DRM_FORMAT_MOD_LINEAR);
	}
}

/*
 * Async (cursor and fb-flip) fast path: vc4_plane_atomic_async_check
 * (vc4_plane.c:2661-2707) and vc4_plane_atomic_async_update (:2587-2659). The
 * DRM core turns legacy cursor updates into async commits when these helpers
 * exist (drm_atomic_helper.c:1137-1138, :2216). The generic conditions (one
 * plane in the commit, has an fb, same CRTC, no CRTC state change) are checked
 * by drm_atomic_helper_async_check (drm_atomic_helper.c:2130-2179), so they are
 * not repeated here.
 *
 * Shared by every overlay and both cursors through pigra_overlay_helper_funcs.
 * The primaries, on the simple-pipe helper vtable, have no async helpers.
 */
static int pigra_plane_atomic_async_check(struct drm_plane *plane,
					  struct drm_atomic_commit *state,
					  bool flip)
{
	struct drm_plane_state *ns = drm_atomic_get_new_plane_state(state, plane);
	struct pigra_plane_desc old_d, new_d;

	/*
	 * @flip is set only when the atomic ioctl asks whether a plane takes an
	 * async page flip (drm_atomic_uapi.c:1322-1325), before the commit's own
	 * check. vc4 refuses it for every visible plane: its check builds the
	 * plane's words behind the ones the duplicated state already has
	 * (vc4_plane.c:2674), so the count never equals the old state's (:2684).
	 * An RGB plane wholly off screen has no words, and vc4 accepts it.
	 * With the plane off it reads the format of a NULL fb first (:2021;
	 * deviation DEV-139).
	 */
	if (flip)
		return -EINVAL;

	if (!plane->state || !ns)
		return -EINVAL;

	/*
	 * The async update patches only the current state's list, and the new
	 * state is destroyed afterwards (drm_atomic_helper.c:2203-2235), so it
	 * must not own a handle the current state does not. The full check that
	 * ran first (drm_atomic_helper.c:1133, :1137-1138) kept every same-size
	 * handle, so this refuses exactly a size change. Upstream lets that
	 * case through, with a freed UPM range still on the screen (deviation
	 * DEV-140).
	 */
	if (memcmp(&to_pigra_plane_state(plane->state)->hw,
		   &to_pigra_plane_state(ns)->hw,
		   sizeof(struct pigra_hw_handles)))
		return -EINVAL;

	if (!pigra_fill_plane_desc(plane->state, &old_d))
		return -EINVAL;
	if (!pigra_fill_plane_desc(ns, &new_d))
		return -EINVAL;

	return pigra_drm_async_check(&old_d, &new_d);
}

static u32 pigra_crtc_instance(struct drm_crtc *crtc);

static void pigra_plane_atomic_async_update(struct drm_plane *plane,
					    struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	int idx;
	int rc;

	if (!plane->state || !new_state)
		return;

	/*
	 * The whole body inside one drm_dev_enter section, taken before the
	 * state copies, as vc4_plane_atomic_async_update (vc4_plane.c:2595-2596,
	 * exit :2658). Today every caller is already inside pigra_drm_ioctl's
	 * section: only the legacy cursor and SETPLANE ioctls set
	 * legacy_cursor_update (drm_atomic_helper.c:3447, :3485).
	 */
	if (!drm_dev_enter(plane->dev, &idx))
		return;

	/*
	 * Copy the new plane_state fields into plane->state, the field list of
	 * vc4_plane_atomic_async_update (vc4_plane.c:2598-2616). Of the private
	 * part (struct pigra_plane_state) the handles are equal in both by the
	 * async check, so only the drm_plane_state copies apply;
	 * pigra_drm_async_update then copies the async state's words into
	 * plane->state's (:2640-2645). `swap(fb)` transfers the fb reference, so
	 * the previous fb is dropped with the outgoing state.
	 *
	 * Nothing after the swap can fail. The words were built by new_state's
	 * full check (drm_atomic_helper_check_planes runs before
	 * .atomic_async_check, drm_atomic_helper.c:1133, :1137-1138), the copy
	 * only moves them, and the arguments below are a plane index, the CRTC
	 * instance and two fields of live plane states. If the words were
	 * rebuilt here, a refusal would leave plane->state naming the new fb
	 * with the old fb's address.
	 */
	swap(plane->state->fb, new_state->fb);
	plane->state->crtc_x           = new_state->crtc_x;
	plane->state->crtc_y           = new_state->crtc_y;
	plane->state->crtc_w           = new_state->crtc_w;
	plane->state->crtc_h           = new_state->crtc_h;
	plane->state->src_x            = new_state->src_x;
	plane->state->src_y            = new_state->src_y;
	plane->state->src_w            = new_state->src_w;
	plane->state->src_h            = new_state->src_h;
	plane->state->alpha            = new_state->alpha;
	plane->state->pixel_blend_mode = new_state->pixel_blend_mode;
	plane->state->rotation         = new_state->rotation;
	plane->state->zpos             = new_state->zpos;
	plane->state->normalized_zpos  = new_state->normalized_zpos;
	plane->state->color_encoding   = new_state->color_encoding;
	plane->state->color_range      = new_state->color_range;
	plane->state->src              = new_state->src;
	plane->state->dst              = new_state->dst;
	plane->state->visible          = new_state->visible;

	rc = pigra_drm_async_update(drm_plane_index(plane),
				    pigra_crtc_instance(plane->state->crtc),
				    &to_pigra_plane_state(plane->state)->words,
				    &to_pigra_plane_state(new_state)->words);
	if (rc)
		pr_warn("pigra-drm: async_update failed: %d\n", rc);

	drm_dev_exit(idx);
}

#if PIGRA_ABLATE_PLANE_FENCE_WAIT
/*
 * See PIGRA_ABLATE_PLANE_FENCE_WAIT. Replaces the DRM core default
 * drm_gem_plane_helper_prepare_fb (drm_gem_atomic_helper.c:114-177), which runs
 * for a plane without .prepare_fb (drm_atomic_helper.c:2858) and, for the
 * simple-pipe primary, through drm_simple_kms_plane_prepare_fb
 * (drm_simple_kms_helper.c:199-205). That default publishes the FB's
 * DMA_RESV_USAGE_WRITE singleton as plane_state->fence; a NULL field makes
 * drm_atomic_helper_wait_for_fences skip the plane
 * (drm_atomic_helper.c:1855-1856).
 *
 * An IN_FENCE_FD from userspace lands in the same field
 * (drm_atomic_uapi.c:551) and is dropped here too, so that the knob removes the
 * whole wait. The put is the one drm_atomic_helper_wait_for_fences does after
 * waiting (drm_atomic_helper.c:1870-1871), so the reference count stays
 * balanced.
 */
static int pigra_plane_prepare_fb_no_fence(struct drm_plane *plane,
					   struct drm_plane_state *state)
{
	(void)plane;

	if (state->fence) {
		dma_fence_put(state->fence);
		state->fence = NULL;
	}
	return 0;
}

/* The same for the simple-pipe primaries, whose .prepare_fb is reached through
 * the pipe vtable (drm_simple_kms_helper.c:208). */
static int pigra_pipe_prepare_fb_no_fence(struct drm_simple_display_pipe *pipe,
					  struct drm_plane_state *state)
{
	return pigra_plane_prepare_fb_no_fence(&pipe->plane, state);
}
#endif /* PIGRA_ABLATE_PLANE_FENCE_WAIT */

static const struct drm_plane_helper_funcs pigra_overlay_helper_funcs = {
#if PIGRA_ABLATE_PLANE_FENCE_WAIT
	.prepare_fb          = pigra_plane_prepare_fb_no_fence,
#endif
	.atomic_check        = pigra_plane_atomic_check,
	.atomic_update       = pigra_overlay_atomic_update,
	.atomic_async_check  = pigra_plane_atomic_async_check,
	.atomic_async_update = pigra_plane_atomic_async_update,
};

/*
 * vc4_plane_funcs (vc4_plane.c:2833-2840): one vtable for the overlays and the
 * cursors, as upstream installs it for every type. The primaries keep the
 * simple-kms vtable with the same .format_mod_supported patched in
 * (pigra_primary_funcs, pigra_drm_modeset_init).
 */
static const struct drm_plane_funcs pigra_plane_funcs = {
	.update_plane           = drm_atomic_helper_update_plane,
	.disable_plane          = drm_atomic_helper_disable_plane,
	.destroy                = drm_plane_cleanup,
	.atomic_create_state    = pigra_plane_create_state,	/* vc4_plane.c:2836 */
	.atomic_duplicate_state = pigra_plane_duplicate_state,	/* :2837 */
	.atomic_destroy_state   = pigra_plane_destroy_state,	/* :2838 */
	.format_mod_supported   = pigra_format_mod_supported,	/* :2839 */
};

/*
 * Writable copy of the simple-kms plane vtable both primaries run on, with
 * .format_mod_supported = pigra_format_mod_supported. Needed because
 * drm_simple_display_pipe_init hard-codes drm_simple_kms_plane_funcs
 * (drm_simple_kms_helper.c:331-335), whose callback admits LINEAR only
 * (:247-252), so drm_atomic_plane_check would refuse a SAND128 fb on the
 * primary before our .atomic_check ran. The table is static and not exported,
 * so it is copied once and one entry is replaced; the create, duplicate and
 * destroy dispatch to pigra_pipe_*_plane_state (:302-304) stays as it is.
 */
static struct drm_plane_funcs pigra_primary_funcs;

/*
 * create_in_format_blob (drm_plane.c:197), same layout and loop, run again after
 * pigra_primary_funcs is installed. The DRM core built the primaries'
 * IN_FORMATS blob inside drm_universal_plane_init (drm_plane.c:481-488) from
 * the simple-kms LINEAR-only callback, so without this the blob would hide
 * SAND128 from userspace while atomic check admits it. IN_FORMATS is
 * DRM_MODE_PROP_IMMUTABLE, the case drm_object_property_set_value serves on an
 * atomic driver (drm_mode_object.c:290-291). The superseded blob stays on
 * property_blob_list and is put by drm_mode_config_cleanup
 * (drm_mode_config.c:767-770), like every driver-created blob; nothing else
 * references it. The bitmask is 64 bits wide per modifier
 * (uapi drm_mode.h:1399 `__u64 formats`) and pigra_plane_formats[] has 45.
 */
static int pigra_plane_rebuild_in_formats(struct drm_plane *plane)
{
	struct drm_device *dev = plane->dev;
	struct drm_property_blob *blob;
	struct drm_format_modifier_blob *blob_data;
	struct drm_format_modifier *mod;
	size_t blob_size, formats_size, modifiers_size;
	unsigned int i, j;

	formats_size = sizeof(__u32) * plane->format_count;
	modifiers_size =
		sizeof(struct drm_format_modifier) * plane->modifier_count;

	blob_size = sizeof(struct drm_format_modifier_blob);
	blob_size += ALIGN(formats_size, 8);
	blob_size += modifiers_size;

	/* kvzalloc'd (drm_property.c:564): mod->formats starts at 0. */
	blob = drm_property_create_blob(dev, blob_size, NULL);
	if (IS_ERR(blob))
		return PTR_ERR(blob);

	blob_data = blob->data;
	blob_data->version = FORMAT_BLOB_CURRENT;
	blob_data->count_formats = plane->format_count;
	blob_data->formats_offset = sizeof(struct drm_format_modifier_blob);
	blob_data->count_modifiers = plane->modifier_count;

	blob_data->modifiers_offset =
		ALIGN(blob_data->formats_offset + formats_size, 8);

	memcpy((char *)blob_data + blob_data->formats_offset,
	       plane->format_types, formats_size);

	mod = (struct drm_format_modifier *)((char *)blob_data +
					     blob_data->modifiers_offset);
	for (i = 0; i < plane->modifier_count; i++) {
		for (j = 0; j < plane->format_count; j++) {
			if (plane->funcs->format_mod_supported(plane,
							       plane->format_types[j],
							       plane->modifiers[i]))
				mod->formats |= 1ULL << j;
		}

		mod->modifier = plane->modifiers[i];
		mod->offset = 0;
		mod->pad = 0;
		mod++;
	}

	return drm_object_property_set_value(&plane->base,
					     dev->mode_config.modifiers_property,
					     blob->base.id);
}

/*
 * The property block vc4_plane_init attaches to every plane, primary, overlay
 * and cursor alike (vc4_plane.c:2885-2910), in the same order; zpos is per type
 * and stays with the caller (:2912-2913 primary, :2961-2962 overlays,
 * :2990-2993 cursor). pigra_fill_plane_desc carries every value to the dlist
 * for any plane, and pigra_drm_plane_alloc checks it in each plane's
 * .atomic_check, so a value the mirror cannot honour is refused at check time,
 * not dropped. Upstream ignores the return values; a failure here is -ENOMEM
 * from the core, propagated so that no plane registers with half its
 * properties.
 */
static int pigra_plane_create_vc4_properties(struct drm_plane *plane)
{
	int ret;

	ret = drm_plane_create_alpha_property(plane);
	if (ret)
		return ret;
	ret = drm_plane_create_blend_mode_property(plane,
						   BIT(DRM_MODE_BLEND_PIXEL_NONE) |
						   BIT(DRM_MODE_BLEND_PREMULTI) |
						   BIT(DRM_MODE_BLEND_COVERAGE));
	if (ret)
		return ret;
	ret = drm_plane_create_rotation_property(plane, DRM_MODE_ROTATE_0,
						 DRM_MODE_ROTATE_0 |
						 DRM_MODE_ROTATE_180 |
						 DRM_MODE_REFLECT_X |
						 DRM_MODE_REFLECT_Y);
	if (ret)
		return ret;
	/* BT.709 and limited range by default, as upstream. */
	ret = drm_plane_create_color_properties(plane,
						BIT(DRM_COLOR_YCBCR_BT601) |
						BIT(DRM_COLOR_YCBCR_BT709) |
						BIT(DRM_COLOR_YCBCR_BT2020),
						BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
						BIT(DRM_COLOR_YCBCR_FULL_RANGE),
						DRM_COLOR_YCBCR_BT709,
						DRM_COLOR_YCBCR_LIMITED_RANGE);
	if (ret)
		return ret;
	ret = drm_plane_create_scaling_filter_property(plane,
						       BIT(DRM_SCALING_FILTER_DEFAULT) |
						       BIT(DRM_SCALING_FILTER_NEAREST_NEIGHBOR));
	if (ret)
		return ret;
	/* vc4_plane.c:2909-2910: "MPEG-2 / H.264 / HEVC 4:2:0 siting: H
	 * cosited, V interstitial". __drm_atomic_helper_plane_state_init copies
	 * the default into every new plane state
	 * (drm_atomic_state_helper.c:264-276). */
	return drm_plane_create_chroma_siting_properties(plane, 0, 0x8000);
}

/*
 * The primaries' state hooks: the simple-kms plane funcs dispatch create,
 * duplicate and destroy to these (drm_simple_kms_helper.c:263-296), which are
 * the overlay and cursor hooks above applied to the pipe's embedded plane.
 */
static struct drm_plane_state *
pigra_pipe_create_plane_state(struct drm_simple_display_pipe *pipe)
{
	return pigra_plane_create_state(&pipe->plane);
}

static struct drm_plane_state *
pigra_pipe_duplicate_plane_state(struct drm_simple_display_pipe *pipe)
{
	return pigra_plane_duplicate_state(&pipe->plane);
}

static void pigra_pipe_destroy_plane_state(struct drm_simple_display_pipe *pipe,
					   struct drm_plane_state *state)
{
	pigra_plane_destroy_state(&pipe->plane, state);
}

/*
 * The CRTC trio: duplicate and destroy are dispatched by the simple-kms CRTC
 * funcs (drm_simple_kms_helper.c:95-115, :139-148), and so by pigra_crtc_funcs,
 * a copy of them; pigra_crtc_create_state is patched into that copy.
 *
 * vc4_crtc_destroy_state (vc4_crtc.c:1143-1153): hand the state's dlist
 * allocation to pigra_drm_dlist_retire, which frees it at once if it was never
 * programmed and otherwise once the channel's frame counter has passed
 * (vc4_hvs_mark_dlist_entry_stale, vc4_hvs.c:1156-1194).
 */
static void pigra_pipe_destroy_crtc_state(struct drm_simple_display_pipe *pipe,
					  struct drm_crtc_state *state)
{
	struct pigra_crtc_state *s = to_pigra_crtc_state(state);

	(void)pipe;
	if (s->dlist_id)				/* vc4_hvs.c:1162-1163 */
		pigra_drm_dlist_retire(s->dlist_id, s->dlist_programmed);
	s->dlist_id = 0;				/* vc4_crtc.c:1150 */
	__drm_atomic_helper_crtc_destroy_state(state);	/* :1152 */
	kfree(s);
}

/*
 * vc4_crtc_duplicate_state (vc4_crtc.c:1127-1141): a zeroed subclass, so
 * dlist_id = 0 and dlist_programmed = false, and every check allocates a fresh
 * list (vc4_hvs.c:1683). vc4 carries margins and assigned_channel across; here
 * the margins are read from the connector state (pigra_crtc_get_margins) and
 * the channel is the pipe instance.
 */
static struct drm_crtc_state *
pigra_pipe_duplicate_crtc_state(struct drm_simple_display_pipe *pipe)
{
	struct pigra_crtc_state *s;

	if (WARN_ON(!pipe->crtc.state))	/* drm_atomic_state_helper.c:156-157 */
		return NULL;

	s = kzalloc_obj(*s);		/* vc4_crtc.c:1131 */
	if (!s)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(&pipe->crtc, &s->base); /* :1139 */
	return &s->base;
}

/*
 * vc4_crtc_create_state (vc4_crtc.c:1155-1168), the CRTC's .atomic_create_state
 * (:1188). simple-kms has no hook for it: its CRTC vtable creates a bare
 * drm_crtc_state (drm_atomic_helper_crtc_create_state,
 * drm_simple_kms_helper.c:140). pigra_drm_modeset_init therefore patches this
 * into pigra_crtc_funcs before drm_mode_config_reset, which destroys any old
 * state through .atomic_destroy_state and installs this one
 * (drm_mode_config.c:213-250), and then checks it (pigra_check_initial_states):
 * a bare state would reach pigra_pipe_destroy_crtc_state, which reads dlist_id
 * past its allocation and hands it to pigra_drm_dlist_retire. The core records
 * "vblank off" right after this hook (drm_mode_config.c:224-225). vc4's
 * assigned_channel (vc4_crtc.c:1164) has no field here: the channel is the pipe
 * instance.
 */
static struct drm_crtc_state *pigra_crtc_create_state(struct drm_crtc *crtc)
{
	struct pigra_crtc_state *s;

	s = kzalloc_obj(*s);				/* :1159 */
	if (!s)
		return ERR_PTR(-ENOMEM);		/* :1160-1162 */

	__drm_atomic_helper_crtc_state_init(&s->base, crtc); /* :1165 */
	return &s->base;
}

/*
 * No .update: simple-kms treats it as optional (drm_simple_kms_helper.c:187)
 * and vc4_plane_atomic_update does nothing either (vc4_plane.c:2493-2501). The
 * dlist is composed and the vblank event taken in pigra_crtc_atomic_flush, so
 * both happen for overlay-only commits as well.
 */
static const struct drm_simple_display_pipe_funcs pigra_pipe_funcs = {
#if PIGRA_ABLATE_PLANE_FENCE_WAIT
	.prepare_fb     = pigra_pipe_prepare_fb_no_fence,
#endif
	.mode_valid     = pigra_pipe_mode_valid,
	.enable         = pigra_pipe_enable,
	.disable        = pigra_pipe_disable,
	.enable_vblank  = pigra_pipe_enable_vblank,
	.disable_vblank = pigra_pipe_disable_vblank,
	/* simple-kms has no CRTC create hook: pigra_crtc_create_state is
	 * patched into pigra_crtc_funcs (pigra_drm_modeset_init). */
	.duplicate_crtc_state  = pigra_pipe_duplicate_crtc_state,
	.destroy_crtc_state    = pigra_pipe_destroy_crtc_state,
	.create_plane_state    = pigra_pipe_create_plane_state,
	.duplicate_plane_state = pigra_pipe_duplicate_plane_state,
	.destroy_plane_state   = pigra_pipe_destroy_plane_state,
};

/*
 * Probe-time invariant over the result of drm_mode_config_reset, which builds
 * every initial CRTC and plane state with ->atomic_create_state and discards the
 * result: an ERR_PTR leaves the state NULL and nothing is logged
 * (drm_mode_config.c:194-198, :220-222, :302-310). A state the subclass hooks
 * did not make would reach pigra_pipe_destroy_crtc_state or
 * pigra_plane_destroy_state, which read the subclass fields past a bare state's
 * end and hand them to pigra_drm_dlist_retire or pigra_drm_hw_put. Before the
 * reset no CRTC or plane has a state (drm_crtc_init_with_planes and
 * drm_universal_plane_init allocate none), so a non-NULL state now is the one
 * its create hook just returned:
 *   - CRTC: crtc->funcs->atomic_create_state is pigra_crtc_create_state
 *     (patched into pigra_crtc_funcs before the reset);
 *   - overlay and cursor: plane->funcs->atomic_create_state is
 *     pigra_plane_create_state (pigra_plane_funcs);
 *   - primary: a simple-kms plane, whose create dispatches to its pipe's
 *     create_plane_state (drm_simple_kms_helper.c:264-273), i.e. the pipe's
 *     funcs are pigra_pipe_funcs.
 * Fails the bind on the first violation and prints the counts once per bind.
 * Upstream has no such check: vc4's own vtables carry the hooks
 * (vc4_crtc.c:1188, vc4_plane.c:2836), so it cannot install a bare state
 * (deviation DEV-110).
 */
static int pigra_check_initial_states(struct drm_device *drm)
{
	struct drm_crtc *crtc;
	struct drm_plane *plane;
	unsigned int ncrtc = 0, nplane = 0;

	drm_for_each_crtc(crtc, drm) {
		bool hook_ok = crtc->funcs->atomic_create_state == pigra_crtc_create_state;

		if (!hook_ok || !crtc->state) {
			drm_err(drm, "pigra-drm: CRTC %u initial state not a pigra_crtc_state (create=%ps state=%s)\n",
				drm_crtc_index(crtc),
				crtc->funcs->atomic_create_state,
				crtc->state ? "set" : "NULL");
			/*
			 * A bare state must not reach the bind unwind's
			 * drm_crtc_cleanup and pigra_pipe_destroy_crtc_state
			 * (drm_crtc.c:526-528), which reads dlist_id past it:
			 * free it with the generic helper and clear it here.
			 */
			if (!hook_ok && crtc->state) {
				drm_atomic_helper_crtc_destroy_state(crtc, crtc->state);
				crtc->state = NULL;
			}
			/* a NULL state from our own hook is its -ENOMEM */
			return hook_ok ? -ENOMEM : -EINVAL;
		}
		ncrtc++;
	}

	drm_for_each_plane(plane, drm) {
		bool ours;

		if (plane->type == DRM_PLANE_TYPE_PRIMARY)
			ours = container_of(plane, struct drm_simple_display_pipe,
					    plane)->funcs == &pigra_pipe_funcs;
		else
			ours = plane->funcs->atomic_create_state ==
			       pigra_plane_create_state;
		if (!ours || !plane->state) {
			drm_err(drm, "pigra-drm: plane %u initial state not a pigra_plane_state (create=%ps state=%s)\n",
				drm_plane_index(plane),
				plane->funcs->atomic_create_state,
				plane->state ? "set" : "NULL");
			/* as the CRTC arm (drm_plane.c:701-703) */
			if (!ours && plane->state) {
				drm_atomic_helper_plane_destroy_state(plane, plane->state);
				plane->state = NULL;
			}
			return ours ? -ENOMEM : -EINVAL;
		}
		nplane++;
	}

	pigra_verbose(drm_info, drm,
		      "pigra-drm: initial atomic state: %u CRTC + %u plane states from pigra create_state hooks\n",
		      ncrtc, nplane);
	return 0;
}

/* ---- per-device modeset state ------------------------------------------- */

struct pigra_drm_modeset {
	struct drm_simple_display_pipe pipe;
	struct drm_connector           connector;
	/*
	 * The second display: its own drm_simple_display_pipe and HDMI-A
	 * connector; `pipe1.plane` is the primary of HVS channel 1.
	 */
	struct drm_simple_display_pipe pipe1;
	struct drm_connector           connector1;
	/*
	 * vc4's overlay set: VC4_NUM_OVERLAY_PLANES planes, each with
	 * possible_crtcs = every CRTC (vc4_plane.c:2950-2963) and a mutable zpos
	 * (i + 1, 1, 17). Any overlay composes on whichever CRTC its state
	 * names; the channel is the CRTC's (pigra_crtc_atomic_flush), its
	 * LBM/UPM/dlist space comes from the shared pools at check time
	 * (pigra_plane_atomic_check).
	 */
	struct drm_plane               overlays[PIGRA_NUM_OVERLAY_PLANES];
	/*
	 * One cursor per CRTC, created after the overlays so that the plane-ID
	 * fallback puts it on top (vc4_plane.c:2980-2994); cursors[i] is pipe
	 * i's crtc->cursor. Both CRTCs need one: without a cursor on pipe1
	 * wlroots does not mark a hot-plugged second output as needing a frame.
	 */
	struct drm_plane               cursors[PIGRA_NUM_HVS_CHANNELS];
	/*
	 * The DDC i2c_adapter of the HDMI0 DT node's `ddc` phandle, NULL when
	 * the board has no such HDMI node: the connector then has no EDID and
	 * gets the probe helper's no-EDID modes. Put by pigra_drm_put_ddc, a
	 * drmm action.
	 */
	struct i2c_adapter            *ddc;
	/* The same for HDMI1 and connector1; put by pigra_drm_put_ddc1. */
	struct i2c_adapter            *ddc1;
	/* This bind's C-shim state, drmm_kzalloc'd before ms. */
	struct pigra_drm_bind         *bind;
};

/*
 * The bind the hooks, the shims' callbacks and the Rust FFI act for: the newest
 * probed device's. The singleton names that device's ms from the moment
 * pigra_drm_modeset_init allocated it (smp_store_release there; READ_ONCE here,
 * then a dependent load) until its own drm release (cmpxchg in
 * pigra_drm_ms_singleton_drmm_cb). The driver core runs probe and remove of the
 * one HVS device under its device lock, so the next probe starts only after
 * this device's PinnedDrop. Hence in the rest of pigra_drm_modeset_init (the CEC
 * .init), in a hook that passed pigra_drm_hw_enter (the gate names the same
 * device), later in probe and in PinnedDrop, this is the caller's own bind. NULL
 * before the first bind and once the newest device is released.
 */
static struct pigra_drm_bind *pigra_drm_bind_cur(void)
{
	struct pigra_drm_modeset *ms = READ_ONCE(pigra_drm_ms_singleton);

	return ms ? ms->bind : NULL;
}

/* hdmi_cec_shim.h / hdmi_audio_shim.h: @instance's CEC and audio state of
 * the current bind (see above), NULL without one. */
struct pigra_hdmi_cec *pigra_drm_bind_cec(u32 instance)
{
	struct pigra_drm_bind *b = pigra_drm_bind_cur();

	if (!b || instance >= PIGRA_HDMI_CEC_NUM_INSTANCES)
		return NULL;
	return &b->cec[instance];
}

struct pigra_hdmi_audio *pigra_drm_bind_audio(u32 instance)
{
	struct pigra_drm_bind *b = pigra_drm_bind_cur();

	if (!b || instance >= PIGRA_HDMI_AUDIO_NUM_INSTANCES)
		return NULL;
	return &b->audio[instance];
}

/* The number of each bind ("bind#N"); cumulative over the module's life. */
static atomic_t pigra_drm_bind_seq = ATOMIC_INIT(0);

/*
 * The first drmm action of a bind, so the last to run at its release (list_add
 * at drm_managed.c:123, forward walk :70): every other action of the bind is
 * done. "current bind#M" with M > N says that the release ran after the next
 * probe, because something still held the old drm_device; M = 0: no bind is
 * current.
 */
static void pigra_drm_bind_release(struct drm_device *drm, void *ptr)
{
	const struct pigra_drm_bind *b = ptr;
	const struct pigra_drm_bind *cur = pigra_drm_bind_cur();

	pigra_verbose(drm_info, drm,
		      "pigra-drm: bind#%u state released (current bind#%u)\n",
		      b->seq, cur ? cur->seq : 0);
}

/*
 * Tell pipe from pipe1 by comparing addresses with the current modeset state.
 * container_of cannot do it: the member offset differs per pipe. Falls back to
 * instance 0 when no state is published, which does not happen after
 * pigra_drm_modeset_init.
 */
static u32 pigra_pipe_instance(struct drm_simple_display_pipe *pipe)
{
	if (pigra_drm_ms_singleton && pipe == &pigra_drm_ms_singleton->pipe1)
		return 1;
	return 0;
}

/*
 * The same for pipe.crtc and pipe1.crtc, used by the shared CRTC hooks.
 */
static u32 pigra_crtc_instance(struct drm_crtc *crtc)
{
	if (pigra_drm_ms_singleton && crtc == &pigra_drm_ms_singleton->pipe1.crtc)
		return 1;
	return 0;
}

#if PIGRA_PRIMARY_PLANE_VC4_CLIP_ENVELOPE
/*
 * The primaries' .atomic_check with vc4's rules.
 *
 * Replaces drm_simple_kms_plane_atomic_check
 * (drm_simple_kms_helper.c:150-177), which demands an unscaled plane that covers
 * the CRTC exactly (DRM_PLANE_NO_SCALING twice, can_position and
 * can_update_disabled false). vc4 uses (1, INT_MAX, true, true) on every plane
 * (vc4_plane.c:588-589), and so does pigra_plane_atomic_check. A compositor
 * whose TEST_ONLY probe for direct scan-out is rejected renders every frame
 * itself, one more full-screen render job and fence per frame.
 *
 * Installed by copying the simple-kms vtable and replacing one entry
 * (pigra_drm_modeset_init), not as a new drm_plane_helper_funcs: the table and
 * its callbacks (.prepare_fb, .cleanup_fb, .begin_fb_access, .end_fb_access,
 * .atomic_update) are static in drm_simple_kms_helper.c.
 *
 * Kept from the replaced helper: the early return for an invisible plane
 * (:170-171) and the call of pipe->funcs->check (:173-176). pigra_pipe_funcs has
 * no .check today; the call stays so that one added later is not skipped.
 *
 * Everything pigra_plane_atomic_check does for the other plane types applies
 * here too: the primary's LBM, UPM and dlist count are allocated in the check,
 * from the same pools, so an admitted commit cannot fail for lack of them at
 * flush.
 */
static int pigra_primary_atomic_check(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	struct drm_plane_state *ns = drm_atomic_get_new_plane_state(state, plane);
	struct drm_simple_display_pipe *pipe;
	struct drm_crtc_state *cs;
	int ret;

	ret = pigra_plane_atomic_check(plane, state);
	if (ret)
		return ret;

	/* drm_simple_kms_helper.c:170-171: nothing more for a hidden plane. */
	if (!ns || !ns->crtc || !ns->visible)
		return 0;

	cs = drm_atomic_get_new_crtc_state(state, ns->crtc);
	if (!cs)
		return -EINVAL;

	/* drm_simple_kms_helper.c:173-176, verbatim. */
	pipe = container_of(plane, struct drm_simple_display_pipe, plane);
	if (!pipe->funcs || !pipe->funcs->check)
		return 0;

	return pipe->funcs->check(pipe, ns, cs);
}

/* Writable copy of the simple-kms plane helper vtable, patched once in
 * pigra_drm_modeset_init and shared by both primaries. */
static struct drm_plane_helper_funcs pigra_primary_helper_funcs;
#endif /* PIGRA_PRIMARY_PLANE_VC4_CLIP_ENVELOPE */

/*
 * DT compatible strings of the HDMI nodes that own the `ddc` phandle. This
 * driver binds to the HVS node, which has none, so the i2c adapters are reached
 * through the HDMI nodes (bcm2712.dtsi:460, :490).
 */
#define PIGRA_DRM_HDMI_COMPATIBLE_INST0 "brcm,bcm2712-hdmi0"
#define PIGRA_DRM_HDMI_COMPATIBLE_INST1 "brcm,bcm2712-hdmi1"

/* Name of the phandle property carrying the DDC i2c_adapter reference on the
 * HDMI nodes (vc4_hdmi.c:3308). */
#define PIGRA_DRM_DDC_PHANDLE_NAME "ddc"

/*
 * Resolve the DDC i2c_adapter for one HDMI instance, as vc4_hdmi_bind does
 * (vc4_hdmi.c:3308-3319):
 *   - no `ddc` phandle on the HDMI node: ERR_PTR(-ENODEV), drm_err
 *     (:3308-3312);
 *   - the phandle's i2c adapter not bound yet: ERR_PTR(-EPROBE_DEFER), drm_dbg
 *     (:3314-3319); the probe fails and the driver core retries it once another
 *     driver binds.
 * A missing HDMI node returns NULL, logged: the connector of that instance is
 * still created, without DDC, and reports "disconnected". Upstream has no
 * component, and so no connector, for it (deviation DEV-100). A node that DT
 * disables is the same case (deviation DEV-73): it has no platform device
 * (drivers/of/platform.c:161-163), and an overlay that disables HDMI1
 * (`nohdmi1`) disables its ddc bus too, so a deferral would never end.
 */
static struct i2c_adapter *pigra_drm_resolve_ddc(struct drm_device *drm,
						 const char *compatible)
{
	struct device_node *hdmi_np;
	struct device_node *ddc_np;
	struct i2c_adapter *ddc;

	hdmi_np = of_find_compatible_node(NULL, NULL, compatible);
	if (!hdmi_np) {
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s not found — no DDC available\n",
			      compatible);
		return NULL;
	}
	if (!of_device_is_available(hdmi_np)) {	/* of/platform.c:161 */
		of_node_put(hdmi_np);
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s disabled — no DDC available\n",
			      compatible);
		return NULL;
	}

	ddc_np = of_parse_phandle(hdmi_np, PIGRA_DRM_DDC_PHANDLE_NAME, 0);
	of_node_put(hdmi_np);
	if (!ddc_np) {						/* vc4_hdmi.c:3309 */
		drm_err(drm, "Failed to find ddc node in device tree\n"); /* :3310 */
		return ERR_PTR(-ENODEV);			/* :3311 */
	}

	/* vc4_hdmi.c:3314: the _get_ form also pins the adapter driver's module
	 * (i2c.h:1067-1068); released by i2c_put_adapter
	 * (pigra_drm_put_ddc{,1}, as vc4_hdmi_put_ddc, vc4_hdmi.c:3256-3261). */
	ddc = of_get_i2c_adapter_by_node(ddc_np);
	of_node_put(ddc_np);					/* vc4_hdmi.c:3315 */
	if (!ddc) {						/* :3316 */
		drm_dbg(drm, "Failed to get ddc i2c adapter by node\n"); /* :3317 */
		/*
		 * dev_err_probe records the reason for a deferral
		 * (drivers/base/core.c:5096-5100: then dev_dbg only), so
		 * /sys/kernel/debug/devices_deferred and the driver core's
		 * timeout line (dd.c:314) name it, and no error-level line is
		 * printed. Upstream leaves the reason unset. Probe's Rust caller
		 * prints nothing more for -EPROBE_DEFER (driver.rs).
		 */
		return ERR_PTR(dev_err_probe(drm->dev, -EPROBE_DEFER,
					     "pigra-drm: %s ddc i2c adapter not bound yet\n",
					     compatible));		/* :3318 */
	}
	return ddc;
}

/* Forward declarations for -Wmissing-prototypes. The signature is
 * drmres_release_t (include/drm/drm_managed.h:13). */
static void pigra_drm_put_ddc(struct drm_device *drm, void *arg);
static void pigra_drm_put_ddc1(struct drm_device *drm, void *arg);

static void pigra_drm_put_ddc(struct drm_device *drm, void *arg)
{
	struct pigra_drm_modeset *ms = arg;

	(void)drm;
	if (ms->ddc) {
		i2c_put_adapter(ms->ddc);	/* vc4_hdmi.c:3260 */
		ms->ddc = NULL;
	}
}

static void pigra_drm_put_ddc1(struct drm_device *drm, void *arg)
{
	struct pigra_drm_modeset *ms = arg;

	(void)drm;
	if (ms->ddc1) {
		i2c_put_adapter(ms->ddc1);	/* vc4_hdmi.c:3260 */
		ms->ddc1 = NULL;
	}
}

/* ---- HDMI connector funcs ------------------------------------------------ */
/*
 * Mirror of vc4_hdmi_hdmi_connector_funcs (vc4_hdmi.c:1747-1769). With .audio
 * (:1757-1760) the helper writes an Audio frame once ALSA's prepare has set
 * connector->hdmi.infoframes.audio
 * (drm_atomic_helper_connector_hdmi_update_audio_infoframe, and again on every
 * modeset, drm_hdmi_state_helper.c:1249-1255); without it that call returns
 * -EINVAL (drm_hdmi_state_helper.c:1311-1314). Every type goes to the
 * pigra-hdmi mirror of vc4_hdmi_{write,clear}_infoframe (the Audio frame to
 * slot 4) through the Rust FFI declared in modeset_shim.h.
 */
#define PIGRA_HDMI_MAX_BPC	12	/* vc4_hdmi.c:550-551; bcm2712 supports_hdr, :3511 */
/* = pigra_regs::hdmi::core::BCM2712_HDMI_MAX_PIXEL_CLOCK_HZ. */
#define PIGRA_HDMI_MAX_PIXEL_CLOCK	600000000ULL	/* bcm2712_hdmi{0,1}_variant, vc4_hdmi.c:3491/:3519 */
#define PIGRA_HDMI_20_MIN_CORE_RATE	550000000U	/* vc4_hvs.c:2742 */
#define PIGRA_HDMI_4096_MIN_CORE_RATE	600000000U	/* vc4_hvs.c:2745 */
#define PIGRA_HDMI_4096_MIN_HDISPLAY	3840		/* vc4_hdmi.c:1740, `hdisplay > 3840` */
#define PIGRA_HDMI_4096_MIN_VDISPLAY	2160		/* vc4_hdmi.c:1740, `vdisplay >= 2160` */
#define PIGRA_HDMI_4096_MIN_VREFRESH	50		/* vc4_hdmi.c:1741, `vrefresh >= 50` */

/* connector or connector1, by address as in pigra_pipe_instance. */
static u32 pigra_connector_instance(const struct drm_connector *conn)
{
	if (pigra_drm_ms_singleton && conn == &pigra_drm_ms_singleton->connector1)
		return 1;
	return 0;
}

/*
 * vc4_hdmi_reset_link (vc4_hdmi.c:282-361). After a connected detect, read the
 * sink's SCDC_TMDS_CONFIG back and, if its scrambling bit disagrees with what
 * the active mode needs, force a full modeset, so that pigra_pipe_disable and
 * pigra_pipe_enable run the SCDC handshake in the order HDMI 2.0 demands.
 * Upstream's vc4_hdmi->mutex (:316) guards saved_adjusted_mode, output_bpc and
 * output_format; here that is the per-instance copy pigra_drm_hdmi_output
 * (written by pigra_pipe_enable in the commit, like
 * vc4_hdmi_encoder_atomic_mode_set, :1710-1722), read with the connection and
 * CRTC locks held and the commit's hw_done checked (:331-335), as upstream.
 * Returns 0, -EDEADLK (the caller backs off) or drm_atomic_helper_reset_crtc's
 * result.
 */
static int pigra_hdmi_reset_link(struct drm_connector *conn,
				 struct drm_modeset_acquire_ctx *ctx)
{
	struct drm_device *drm = conn->dev;
	const struct pigra_hdmi_output_cfg *cfg;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	u32 instance = pigra_connector_instance(conn);
	struct drm_crtc *crtc;
	bool scrambling_needed;
	u8 config;
	int ret;

	ret = drm_modeset_lock(&drm->mode_config.connection_mutex, ctx); /* :298 */
	if (ret)
		return ret;

	conn_state = conn->state;					/* :302 */
	crtc = conn_state->crtc;
	if (!crtc)
		return 0;

	ret = drm_modeset_lock(&crtc->mutex, ctx);			/* :307 */
	if (ret)
		return ret;

	crtc_state = crtc->state;					/* :311 */
	if (!crtc_state->active)
		return 0;

	if (!pigra_drm_supports_scrambling(conn))			/* :318 */
		return 0;

	/* :323-325, vc4_hdmi_mode_needs_scrambling of the saved mode, bpc and
	 * format: the same test on the saved tmds_char_rate. */
	cfg = &pigra_drm_hdmi_output[instance];
	scrambling_needed = cfg->valid &&
			    pigra_drm_mode_needs_scrambling(cfg->tmds_char_rate);
	if (!scrambling_needed)
		return 0;

	if (conn_state->commit &&					/* :331-335 */
	    !try_wait_for_completion(&conn_state->commit->hw_done))
		return 0;

	ret = drm_scdc_readb(conn->ddc, SCDC_TMDS_CONFIG, &config);	/* :337-342 */
	if (ret < 0) {
		drm_err(drm, "Failed to read TMDS config: %d\n", ret);
		return 0;
	}

	if (!!(config & SCDC_SCRAMBLING_ENABLE) == scrambling_needed)	/* :344 */
		return 0;

	pigra_drm_hdmi_count_link_reset(instance);
	return drm_atomic_helper_reset_crtc(crtc, ctx);			/* :360 */
}

/*
 * vc4_hdmi_connector_detect_ctx (vc4_hdmi.c:400-441) with
 * vc4_hdmi_handle_hotplug (:363-398) inlined. The status comes from the HDMI
 * core HOTPLUG bit through pigra_drm_hdmi_hpd (the variant->hp_detect arm,
 * :431-435). The hotplug helper (:384) reads the EDID into display_info on every
 * detect of a connected sink and clears it on disconnect
 * (drm_hdmi_state_helper.c:1395-1411), so `is_hdmi`, the SCDC caps and
 * max_tmds_clock follow the sink across a cable swap.
 *
 * The connectors are DRM_CONNECTOR_POLL_HPD (vc4_hdmi.c:2510), so a detect
 * happens only on an hpd-connected / hpd-removed IRQ (force = false) or a client
 * probe (force = true, drm_probe_helper.c:615). After a connected status the
 * reset_link loop (vc4_hdmi.c:386-397) negotiates SCDC again.
 *
 * The force_hotplug arm (:426-427): the instance's bit goes to
 * pigra_drm_hdmi_hpd, which returns connected for it before reading the bank.
 *
 * The HOTPLUG read and the hotplug helper run with the HDMI device resumed
 * (:419-424, :438); a failed get is connector_status_unknown with upstream's
 * drm_err_once. A head without an HDMI device has no runtime PM and so no
 * clocked bank: it reports disconnected without a register read.
 *
 * Not mirrored: the hpd_gpio arm (:428-430), which the Pi 5 does not have. A
 * negative return (bank not mapped) counts as disconnected, so that a
 * compositor does not extend the desktop onto a dead output.
 */
static int pigra_connector_detect_ctx(struct drm_connector *conn,
				      struct drm_modeset_acquire_ctx *ctx,
				      bool force)
{
	enum drm_connector_status status = connector_status_disconnected;
	u32 instance = pigra_connector_instance(conn);
	int ret;

	if (!pigra_hdmi_present(instance))			/* no HDMI device */
		return connector_status_disconnected;

	ret = pigra_hdmi_pm_get(instance);			/* vc4_hdmi.c:419 */
	if (ret) {
		drm_err_once(conn->dev, "Failed to retain HDMI power domain: %d\n",
			     ret);					/* vc4_hdmi.c:420-422 */
		return connector_status_unknown;
	}

	if (pigra_drm_hdmi_hpd(instance,
			       READ_ONCE(force_hotplug) & BIT(instance)) == 1)
		status = connector_status_connected;

	/* vc4_hdmi.c:384 ignores the return value too. The only user of ctx in
	 * the helper, the SCDC resync, returns 0 here, because neither driver
	 * sets supported_hdmi_ver (drm_connector.h:2856-2860). */
	drm_atomic_helper_connector_hdmi_hotplug(conn, ctx, status);
	/* The helper reads the EDID for any status but disconnected
	 * (drm_hdmi_state_helper.c:1404-1409). */
	if (status != connector_status_disconnected)
		pigra_drm_hdmi_count_edid_read(instance, force);

	if (status == connector_status_connected) {			/* :386-387 */
		for (;;) {						/* :389-397 */
			ret = pigra_hdmi_reset_link(conn, ctx);
			if (ret == -EDEADLK) {
				drm_modeset_backoff(ctx);
				continue;
			}
			break;
		}
		/* Upstream drops this return value; it is logged here because a
		 * failed forced modeset leaves the sink with the wrong
		 * scrambling state and no other trace. */
		if (ret)
			drm_warn(conn->dev, "pigra-drm: HDMI%u SCDC link reset failed: %d\n",
				 instance, ret);
	}

	pigra_hdmi_pm_put(instance);				/* vc4_hdmi.c:438 */
	return status;
}

/* vc4_hdmi_mode_needs_scrambling(mode, 8, DRM_OUTPUT_COLOR_FORMAT_RGB444):
 * the bpc of the 4kp60 check in vc4_hdmi_connector_get_modes (vc4_hdmi.c:455). */
#define PIGRA_HDMI_4KP60_CHECK_BPC	8

/*
 * vc4_hdmi_connector_get_modes (vc4_hdmi.c:443-463). The EDID is the one the
 * HDMI helper just read (drm_hdmi_state_helper.c:1404-1407), from
 * pigra_connector_detect_ctx or, for a forced connector, from .force
 * (drm_probe_helper.c:594-613), and stored as the connector's EDID property
 * (drm_hdmi_state_helper.c:1409); drm_edid_connector_add_modes only turns that
 * property into modes (drm_edid.c:7377-7391). Without an EDID this returns 0 and the probe helper
 * adds the no-EDID modes up to 1024x768 (drm_probe_helper.c:668-670), as it does
 * on vc4. Upstream's 4kp60 hint follows (vc4_hdmi.c:450-460): `vc4->hvs` is this
 * bind's pigra_drm_bind, false without one, as in
 * pigra_hdmi_tmds_char_rate_valid.
 */
static int pigra_connector_get_modes(struct drm_connector *conn)
{
	const struct pigra_drm_bind *b = pigra_drm_bind_cur();
	const struct drm_display_mode *mode;
	int ret;

	ret = drm_edid_connector_add_modes(conn);			/* :448 */

	if (!(b && b->enable_hdmi_20)) {				/* :450 */
		list_for_each_entry(mode, &conn->probed_modes, head) {
			if (pigra_drm_mode_needs_scrambling(
				    drm_hdmi_compute_mode_clock(mode,
						PIGRA_HDMI_4KP60_CHECK_BPC,
						DRM_OUTPUT_COLOR_FORMAT_RGB444))) {
				drm_warn_once(conn->dev, "The core clock cannot reach frequencies high enough to support 4k @ 60Hz.");
				drm_warn_once(conn->dev, "Please change your config.txt file to add hdmi_enable_4kp60.");
			}
		}
	}

	return ret;
}

/*
 * The scrambling half of vc4_hdmi_bind: INIT_DELAYED_WORK (vc4_hdmi.c:3282) and
 * the scdc_enabled preset (:3295-3302). Upstream assumes that the controller may
 * already be scrambling when it takes over, so the first
 * vc4_hdmi_disable_scrambling must not return early (:852-853); both BCM2712
 * variants have max_pixel_clock 600 MHz > HDMI_14_MAX_TMDS_CLK (:3491, :3519).
 * `conn` is fixed for the context's lifetime, as upstream's
 * &vc4_hdmi->connector. The context is @b's: it lives in this bind's drmm
 * memory, like vc4_hdmi's work (:3273).
 */
static void pigra_drm_scrambling_bind(struct pigra_drm_bind *b, u32 instance,
				      struct drm_connector *conn)
{
	struct pigra_scrambling_ctx *ctx = &b->scrambling[instance];

	INIT_DELAYED_WORK(&ctx->work, pigra_drm_scrambling_wq);
	ctx->conn = conn;
	ctx->enabled = PIGRA_HDMI_MAX_PIXEL_CLOCK > PIGRA_HDMI_14_MAX_TMDS_CLK;
}

/*
 * The HPD interrupt: vc4_hdmi_hotplug_init (vc4_hdmi.c:2480-2514) and
 * vc4_hdmi_hpd_irq_thread (:2467-2478). Both BCM2712 HDMI nodes route hotplug
 * through the AON interrupt controller (bcm2712.dtsi:480-484, :510-514:
 * interrupt-parent = <&aon_intr>, interrupt-names "hpd-connected",
 * "hpd-removed"), i.e. the variant's external_irq_controller arm (:3502,
 * :3530).
 *
 * Upstream requests them with devm_request_threaded_irq on the HDMI platform
 * device (:2492-2495, :2503-2506). This driver does not own that device, so the
 * line is looked up on its DT node with of_irq_get_byname and requested with
 * request_threaded_irq, with upstream's handler, flags and NULL primary
 * handler. free_irq runs from a drmm action registered right after the
 * connector's own drmm cleanup, so it runs before it (drmm is LIFO,
 * drm_managed.c:123, :70): the thread never sees a freed connector. Between
 * drm_dev_unregister and that free the thread does nothing, because
 * dev->registered is false, as upstream (vc4_hdmi.c:2473). The IRQ dev_id and
 * the drmm release both name the bind's own hpd[instance] (struct
 * pigra_drm_bind above).
 */

/* DT interrupt-names, bcm2712.dtsi:484 / :514. */
static const char *const pigra_hdmi_hpd_irq_names[PIGRA_HDMI_HPD_NUM_LINES] = {
	"hpd-connected", "hpd-removed",
};

/* /proc/interrupts names; upstream's are "vc4 hdmi hpd connected" and
 * "vc4 hdmi hpd disconnected" (:2495, :2506) for both instances. */
static const char *const
pigra_hdmi_hpd_devnames[PIGRA_NUM_HVS_CHANNELS][PIGRA_HDMI_HPD_NUM_LINES] = {
	{ "pigra hdmi0 hpd connected", "pigra hdmi0 hpd disconnected" },
	{ "pigra hdmi1 hpd connected", "pigra hdmi1 hpd disconnected" },
};

/* vc4_hdmi_hpd_irq_thread (vc4_hdmi.c:2467-2478). */
static irqreturn_t pigra_hdmi_hpd_irq_thread(int irq, void *priv)
{
	struct pigra_hdmi_hpd *hpd = priv;
	struct drm_connector *conn = hpd->conn;
	struct drm_device *dev = conn->dev;

	(void)irq;
	pigra_drm_hdmi_count_hpd_irq(hpd->instance);

	/* vc4_hdmi.c:2473-2474: a forced connector ignores its HPD lines; the
	 * other one keeps them. */
	if (dev && dev->registered &&
	    !(READ_ONCE(force_hotplug) & BIT(hpd->instance)))
		drm_connector_helper_hpd_irq_event(conn);

	return IRQ_HANDLED;
}

static void pigra_drm_hdmi_hpd_free_irqs(struct pigra_hdmi_hpd *hpd)
{
	bool freed = false;
	unsigned int i;

	for (i = 0; i < PIGRA_HDMI_HPD_NUM_LINES; i++) {
		if (hpd->irq[i] > 0) {
			free_irq(hpd->irq[i], hpd);
			freed = true;
		}
		hpd->irq[i] = 0;
	}
	/* Printed once per instance, by whichever caller frees the lines
	 * first. */
	if (freed)
		pigra_verbose(pr_info, "pigra-drm: HDMI%u HPD IRQs freed\n",
			      hpd->instance);
}

/* Signature: drmres_release_t (include/drm/drm_managed.h:13). @arg is this
 * device's bind->hpd[i]. When the release runs late, after an unbind while
 * something held the drm_device, PinnedDrop has already freed the lines; the
 * next bind's are in that bind's own memory. */
static void pigra_drm_hdmi_hpd_release(struct drm_device *drm, void *arg)
{
	struct pigra_hdmi_hpd *hpd = arg;

	(void)drm;
	pigra_drm_hdmi_hpd_free_irqs(hpd);
	hpd->conn = NULL;
}

/*
 * The drmm release above runs at the last drm_dev_put. On teardown that is after
 * the banks are unmapped whenever an fd outlives the unbind; on a
 * drm_dev_register failure an opener of the primary minor (registered before
 * the error unwind, drm_drv.c:1100-1102, :1137-1151) defers it the same way. The
 * thread's dev->registered test (pigra_hdmi_hpd_irq_thread) closes neither
 * window: drm_dev_register leaves registered = true when
 * drm_modeset_register_all fails (drm_drv.c:1112, :1121-1125), and on teardown
 * the test races with PinnedDrop clearing HDMI_CORE_BANK_BASE. A probe that
 * fails before drm_dev_register has no window: no minor can be opened, and
 * every HDMI bank and clock is declared before drm_dev, so drm_dev's drop is the
 * last put and runs this release first.
 *
 * Upstream has no window: both lines are devm on the HDMI device, requested
 * after its banks (vc4_hdmi.c:3304 init_resources, vc4_hdmi.c:3371
 * hotplug_init), so devres frees them first. This function restores that order:
 * driver.rs calls it before any HDMI bank is cleared or unmapped, from PinnedDrop and from
 * probe's error path of drm_dev_register. Both callers run for the newest bind,
 * so the lines freed are the caller's own (pigra_drm_bind_cur).
 */
void pigra_drm_hdmi_hpd_free_all(void)
{
	struct pigra_drm_bind *b = pigra_drm_bind_cur();
	unsigned int inst;

	if (!b) {
		pr_warn("pigra-drm: HPD free requested with no bind\n");
		return;
	}
	for (inst = 0; inst < PIGRA_NUM_HVS_CHANNELS; inst++)
		pigra_drm_hdmi_hpd_free_irqs(&b->hpd[inst]);
}

/*
 * vc4_hdmi_hotplug_init (vc4_hdmi.c:2480-2514). As upstream, the bind fails when
 * either line is missing or cannot be requested (:2489-2490, :2496-2497,
 * :2500-2501, :2507-2508). Without a DT node for `compatible` upstream would
 * never bind the HDMI device; here the connector keeps the
 * POLL_CONNECT | POLL_DISCONNECT set by the caller (:593-594) and reads
 * "disconnected", because pigra_drm_hdmi_hpd has no bank (deviation DEV-100).
 */
static int pigra_drm_hdmi_hotplug_init(struct drm_device *drm,
				       struct pigra_drm_bind *b, u32 instance,
				       struct drm_connector *conn,
				       const char *compatible)
{
	struct pigra_hdmi_hpd *hpd = &b->hpd[instance];
	struct device_node *np;
	unsigned int i;
	int irq;
	int ret;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np) {
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s not found — HDMI%u HPD stays polled\n",
			      compatible, instance);
		return 0;
	}

	hpd->conn = conn;
	hpd->instance = instance;
	/* Registered before the requests so a partial failure is unwound by
	 * the same action (a zero irq[] slot is skipped). */
	ret = drmm_add_action_or_reset(drm, pigra_drm_hdmi_hpd_release, hpd);
	if (ret)
		goto out;

	for (i = 0; i < PIGRA_HDMI_HPD_NUM_LINES; i++) {
		irq = of_irq_get_byname(np, pigra_hdmi_hpd_irq_names[i]);
		if (irq <= 0) {
			/* 0 = mapping failed; platform_get_irq_byname maps it
			 * to -ENXIO the same way. */
			ret = irq ? irq : -ENXIO;
			dev_err(drm->dev,
				"pigra-drm: HDMI%u %s IRQ lookup failed: %d\n",
				instance, pigra_hdmi_hpd_irq_names[i], ret);
			goto out;
		}

		ret = request_threaded_irq(irq, NULL,
					   pigra_hdmi_hpd_irq_thread,
					   IRQF_ONESHOT,
					   pigra_hdmi_hpd_devnames[instance][i],
					   hpd);
		if (ret) {
			dev_err(drm->dev,
				"pigra-drm: HDMI%u %s IRQ %d request failed: %d\n",
				instance, pigra_hdmi_hpd_irq_names[i], irq, ret);
			goto out;
		}
		hpd->irq[i] = irq;
	}

	conn->polled = DRM_CONNECTOR_POLL_HPD;				/* :2510 */
	pigra_verbose(dev_info, drm->dev,
		      "pigra-drm: HDMI%u HPD IRQs %d/%d requested (POLL_HPD)\n",
		      instance, hpd->irq[0], hpd->irq[1]);
out:
	of_node_put(np);
	return ret;
}

/* vc4_hdmi_connector_clock_valid (vc4_hdmi.c:1724-1745). The limits are the
 * current bind's (vc4->hvs, :1735, :1739); without a bind they read as the
 * zeroed hvs, i.e. HDMI 1.4. */
static enum drm_mode_status
pigra_hdmi_tmds_char_rate_valid(const struct drm_connector *conn,
				const struct drm_display_mode *mode,
				unsigned long long clock)
{
	const struct pigra_drm_bind *b = pigra_drm_bind_cur();

	(void)conn;

	if (clock > PIGRA_HDMI_MAX_PIXEL_CLOCK)
		return MODE_CLOCK_HIGH;

	if (!(b && b->enable_hdmi_20) && clock > PIGRA_HDMI_14_MAX_TMDS_CLK)
		return MODE_CLOCK_HIGH;

	/* 4096x2160@60 is not reliable without overclocking core (:1738) */
	if (!(b && b->enable_4096by2160) &&
	    mode->hdisplay > PIGRA_HDMI_4096_MIN_HDISPLAY &&
	    mode->vdisplay >= PIGRA_HDMI_4096_MIN_VDISPLAY &&
	    drm_mode_vrefresh(mode) >= PIGRA_HDMI_4096_MIN_VREFRESH)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

/*
 * The lock that orders every RAM_PACKET_CONFIG writer of HDMI @instance;
 * contract in modeset_shim.h, reason above RamPacketLock in mode_configure.rs.
 * It is the connector's hdmi.infoframes.lock: the helper holds it around each
 * .write_infoframe and .clear_infoframe below
 * (drm_hdmi_state_helper.c:1240, :1316, :1358), pigra_hdmi_audio_shutdown around
 * the audio-slot stop, and the modeset path's absolute writes take it through
 * these two functions. The connector is the current bind's, found as in
 * pigra_connector_instance.
 */
struct mutex *pigra_drm_hdmi_packet_lock(u32 instance)
{
	struct pigra_drm_modeset *ms = READ_ONCE(pigra_drm_ms_singleton);
	struct mutex *lock;

	if (!ms || instance >= PIGRA_NUM_HVS_CHANNELS)
		return NULL;
	lock = instance ? &ms->connector1.hdmi.infoframes.lock :
			  &ms->connector.hdmi.infoframes.lock;
	mutex_lock(lock);
	return lock;
}

void pigra_drm_hdmi_packet_unlock(struct mutex *lock)
{
	mutex_unlock(lock);
}

/* vc4_hdmi_write_infoframe (vc4_hdmi.c:660-740), in the pigra-hdmi mirror.
 * Inside drm_dev_enter/exit as upstream (:680-681, :738): an unplugged device
 * returns 0 without touching the hardware. */
static int pigra_hdmi_write_infoframe(struct drm_connector *conn,
				      enum hdmi_infoframe_type type,
				      const u8 *buffer, size_t len)
{
	int ret;
	int idx;

	if (!drm_dev_enter(conn->dev, &idx))
		return 0;

	ret = pigra_drm_hdmi_write_infoframe(pigra_connector_instance(conn),
					     type, buffer, len);

	drm_dev_exit(idx);
	return ret;
}

/* vc4_hdmi_clear_infoframe (vc4_hdmi.c:636-658), in the pigra-hdmi mirror;
 * drm_dev_enter/exit as upstream (:644-645, :655). */
static int pigra_hdmi_clear_infoframe(struct drm_connector *conn,
				      enum hdmi_infoframe_type type)
{
	int ret;
	int idx;

	if (!drm_dev_enter(conn->dev, &idx))
		return 0;

	ret = pigra_drm_hdmi_clear_infoframe(pigra_connector_instance(conn),
					     type);

	drm_dev_exit(idx);
	return ret;
}

/* vc4_hdmi.c:742-800: one thin wrapper per InfoFrame type. */
static int pigra_hdmi_clear_avi_infoframe(struct drm_connector *conn)
{
	return pigra_hdmi_clear_infoframe(conn, HDMI_INFOFRAME_TYPE_AVI);
}

static int pigra_hdmi_clear_hdmi_infoframe(struct drm_connector *conn)
{
	return pigra_hdmi_clear_infoframe(conn, HDMI_INFOFRAME_TYPE_VENDOR);
}

static int pigra_hdmi_clear_audio_infoframe(struct drm_connector *conn)
{
	return pigra_hdmi_clear_infoframe(conn, HDMI_INFOFRAME_TYPE_AUDIO); /* :752-755 */
}

static int pigra_hdmi_clear_hdr_drm_infoframe(struct drm_connector *conn)
{
	return pigra_hdmi_clear_infoframe(conn, HDMI_INFOFRAME_TYPE_DRM);
}

static int pigra_hdmi_clear_spd_infoframe(struct drm_connector *conn)
{
	return pigra_hdmi_clear_infoframe(conn, HDMI_INFOFRAME_TYPE_SPD);
}

static int pigra_hdmi_write_avi_infoframe(struct drm_connector *conn,
					  const u8 *buffer, size_t len)
{
	return pigra_hdmi_write_infoframe(conn, HDMI_INFOFRAME_TYPE_AVI,
					  buffer, len);
}

static int pigra_hdmi_write_hdmi_infoframe(struct drm_connector *conn,
					   const u8 *buffer, size_t len)
{
	return pigra_hdmi_write_infoframe(conn, HDMI_INFOFRAME_TYPE_VENDOR,
					  buffer, len);
}

static int pigra_hdmi_write_audio_infoframe(struct drm_connector *conn,
					    const u8 *buffer, size_t len)
{
	return pigra_hdmi_write_infoframe(conn, HDMI_INFOFRAME_TYPE_AUDIO, /* :781-786 */
					  buffer, len);
}

static int pigra_hdmi_write_hdr_drm_infoframe(struct drm_connector *conn,
					      const u8 *buffer, size_t len)
{
	return pigra_hdmi_write_infoframe(conn, HDMI_INFOFRAME_TYPE_DRM,
					  buffer, len);
}

static int pigra_hdmi_write_spd_infoframe(struct drm_connector *conn,
					  const u8 *buffer, size_t len)
{
	return pigra_hdmi_write_infoframe(conn, HDMI_INFOFRAME_TYPE_SPD,
					  buffer, len);
}

static const struct drm_connector_hdmi_funcs pigra_hdmi_connector_funcs = {
	.tmds_char_rate_valid	= pigra_hdmi_tmds_char_rate_valid,
	.avi = {
		.clear_infoframe = pigra_hdmi_clear_avi_infoframe,
		.write_infoframe = pigra_hdmi_write_avi_infoframe,
	},
	.hdmi = {
		.clear_infoframe = pigra_hdmi_clear_hdmi_infoframe,
		.write_infoframe = pigra_hdmi_write_hdmi_infoframe,
	},
	.audio = {
		.clear_infoframe = pigra_hdmi_clear_audio_infoframe,
		.write_infoframe = pigra_hdmi_write_audio_infoframe,
	},
	.hdr_drm = {
		.clear_infoframe = pigra_hdmi_clear_hdr_drm_infoframe,
		.write_infoframe = pigra_hdmi_write_hdr_drm_infoframe,
	},
	.spd = {
		.clear_infoframe = pigra_hdmi_clear_spd_infoframe,
		.write_infoframe = pigra_hdmi_write_spd_infoframe,
	},
};

/*
 * InfoFrame write on enable. Upstream, vc4_hdmi_encoder_post_crtc_enable calls
 * drm_atomic_helper_connector_hdmi_update_infoframes on the is_hdmi path
 * (vc4_hdmi.c:1691-1700), after the HDMI_ACTIVE wait and before
 * vc4_hdmi_recenter_fifo (:1702).
 *
 * The order differs here: the helper needs the drm_atomic_commit, and the simple
 * display pipe's .enable does not receive it (drm_simple_kms_crtc_enable,
 * drm_simple_kms_helper.c:62-74, passes only the CRTC and plane states). This
 * hook, called right after the CRTC's by
 * drm_atomic_helper_commit_modeset_enables, is the first on the enable path that
 * gets the commit. So the frames are written after recenter_fifo. That step does
 * not touch RAM_PACKET_CONFIG or RAM_PACKET_START, so the sink sees the same
 * packets.
 *
 * The return value is logged, not propagated: the hook is void, and upstream
 * discards it (vc4_hdmi.c:1699). Failures of single frames are counted in
 * INFOFRAME_ERR by the Rust write and clear path.
 */
static void pigra_encoder_atomic_enable(struct drm_encoder *encoder,
					struct drm_atomic_commit *state)
{
	struct drm_simple_display_pipe *pipe =
		container_of(encoder, struct drm_simple_display_pipe, encoder);
	struct drm_connector *conn = pipe->connector;
	int ret;

	if (!conn || !conn->display_info.is_hdmi) /* vc4_hdmi.c:1691 */
		return;

	ret = drm_atomic_helper_connector_hdmi_update_infoframes(conn, state);
	if (ret)
		dev_warn(conn->dev->dev,
			 "pigra-drm: %s InfoFrame update failed: %d\n",
			 conn->name, ret);
}

/*
 * vc4_hdmi_encoder_atomic_check (vc4_hdmi.c:1774-1823) for BCM2712. First the
 * odd-h-timing block (:1783-1803), which on bcm2712 applies to interlaced modes
 * only (unsupported_odd_h_timings = false, unsupported_int_odd_h_timings = true,
 * :3500-3501, :3528-3529): the DBLCLK fixup that makes 480i and 576i even, then
 * -EINVAL for an odd value left, both in the Rust mirror
 * (pigra_drm_hdmi_encoder_check_odd_h). Then the tail (:1819-1820). The WiFi
 * clock nudge (:1811-1817) needs "wifi-2.4ghz-coexistence" (:3334), which no
 * bcm2712 device tree sets.
 *
 * mode_fixup (drm_atomic_helper.c:434) has just copied mode into adjusted_mode,
 * whose crtc_* fields drm_mode_convert_umode built with CRTC_INTERLACE_HALVE_V
 * only (drm_modes.c:2721). Rebuilding them with CRTC_STEREO_DOUBLE as well
 * changes nothing for a 2D mode (the stereo arm, drm_modes.c:1391-1403, only
 * matches DRM_MODE_FLAG_3D_FRAME_PACKING) and, for a frame-packed one, doubles
 * crtc_clock and adds crtc_vtotal to crtc_vdisplay, crtc_vsync_* and
 * crtc_vtotal. vc4 programs these values into the PV (vc4_crtc.c:383-385,
 * :470), HDMI (vc4_hdmi.c:1344-1357) and, through drm_mode_get_hv_timing, the
 * HVS channel (vc4_hvs.c:1523). The encoder atomic_check runs from mode_fixup
 * (drm_atomic_helper.c:472-474), so the crtc_* fields that pigra_pipe_enable
 * reads are the rebuilt ones.
 */
static int pigra_encoder_atomic_check(struct drm_encoder *encoder,
				      struct drm_crtc_state *crtc_state,
				      struct drm_connector_state *conn_state)
{
	struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	int ret;

	/*
	 * deviation DEV-73: vc4 has no connector for an HDMI without a device,
	 * so there a mode set on it cannot be asked for. The commit is refused
	 * even with active = false, because a later DPMS on is not checked here
	 * again. mode_fixup skips a connector without a CRTC
	 * (drm_atomic_helper.c:444-445), so switching the head off passes.
	 */
	if (!pigra_hdmi_present(pigra_crtc_instance(crtc_state->crtc))) {
		drm_dbg_atomic(encoder->dev,
			       "pigra-drm: HDMI%u has no device, mode set refused\n",
			       pigra_crtc_instance(crtc_state->crtc));
		return -ENODEV;
	}

	/* vc4_hdmi.c:1783-1803 */
	ret = pigra_drm_hdmi_encoder_check_odd_h(pigra_crtc_instance(crtc_state->crtc),
						 &mode->hsync_start,
						 &mode->hsync_end,
						 mode->hdisplay, mode->htotal,
						 mode->flags);
	if (ret)
		return ret;

	/* Rebuilds every crtc_* field, so CRTC_INTERLACE_HALVE_V is needed too */
	drm_mode_set_crtcinfo(mode, CRTC_INTERLACE_HALVE_V | CRTC_STEREO_DOUBLE);

	return 0;
}

static const struct drm_encoder_helper_funcs pigra_encoder_helper_funcs = {
	.atomic_check = pigra_encoder_atomic_check,
	.atomic_enable = pigra_encoder_atomic_enable,
};

/*
 * vc4_hdmi_connector_init (vc4_hdmi.c:542-607) for one connector, without these
 * parts:
 *   - drm_connector_hdmi_audio_init (:566-570): done once, by the audio child's
 *     probe (hdmi_audio_shim.c). Upstream registers an hdmi-codec device twice,
 *     at :566 and at :2420;
 *   - the second ->reset (:578-579): drmm_connector_hdmi_ini2 already ran it
 *     (drm_connector.c:828-829) and nothing here needs a fresher state;
 *   - polled (vc4_hdmi.c:593-594): set by the caller;
 *   - drm_connector_attach_encoder (:604): done by
 *     drm_simple_display_pipe_init.
 * drmm_connector_hdmi_ini2 gets vc4's arguments (:553-562). Output formats:
 * RGB444 | YCbCr422 | YCbCr444 as upstream (:559-561); pigra_drm_configure_mode
 * programs whichever the helper picks.
 */
static int pigra_drm_hdmi_connector_init(struct drm_device *drm,
					 struct drm_connector *conn,
					 const struct drm_connector_funcs *funcs,
					 struct i2c_adapter *ddc)
{
	int ret;

	ret = drmm_connector_hdmi_ini2(drm, conn,
				       PIGRA_HDMI_VENDOR, PIGRA_HDMI_PRODUCT,
				       funcs, &pigra_hdmi_connector_funcs,
				       DRM_MODE_CONNECTOR_HDMIA, ddc,
				       BIT(DRM_OUTPUT_COLOR_FORMAT_RGB444) |
				       BIT(DRM_OUTPUT_COLOR_FORMAT_YCBCR422) |
				       BIT(DRM_OUTPUT_COLOR_FORMAT_YCBCR444),
				       PIGRA_HDMI_MAX_BPC);
	if (ret)
		return ret;

	drm_connector_helper_add(conn, &pigra_connector_helper_funcs);

	ret = drm_mode_create_tv_margin_properties(drm);	 /* :582 */
	if (ret)
		return ret;

	ret = drm_mode_create_hdmi_colorspace_property(conn, 0); /* :586 */
	if (ret)
		return ret;
	drm_connector_attach_colorspace_property(conn);		 /* :590 */
	drm_connector_attach_tv_margin_properties(conn);	 /* :591 */

	/*
	 * :596-598. interlace_allowed lets interlaced EDID modes past
	 * drm_mode_validate_flag, and pigra_pipe_mode_valid refuses only DBLSCAN
	 * (vc4_crtc.c:720-731), so they reach userspace. stereo_allowed admits
	 * the HDMI 3D modes to clients that set DRM_CLIENT_CAP_STEREO_3D; the 3D
	 * structure travels in the vendor InfoFrame the helper builds.
	 */
	conn->interlace_allowed = 1;
	conn->doublescan_allowed = 0;
	conn->stereo_allowed = 1;

	return drm_connector_attach_broadcast_rgb_property(conn); /* :600 */
}

/* vc5_mode_funcs (vc4_kms.c:1198-1202) with the core's atomic_check. */
static const struct drm_mode_config_funcs pigra_mode_config_funcs = {
	.fb_create     = drm_gem_fb_create,
	.atomic_check  = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Selects the commit tail: 1 is vc4_atomic_commit_tail (vc4_kms.c:503-540), 0
 * leaves mode_config.helper_private NULL, so that commit_tail() runs
 * drm_atomic_helper_commit_tail (drm_atomic_helper.c:2082-2085, :1994-2011),
 * and HVS channel 1 keeps the output mux it was left with.
 *
 * The default tail ends with drm_atomic_helper_wait_for_vblanks (:1894), vc4's
 * with drm_atomic_helper_wait_for_flip_done (vc4_kms.c:538). The difference
 * matters:
 *
 * 1. wait_for_vblanks takes a vblank reference on every commit
 *    (drm_atomic_helper.c:1913), so the vblank IRQ stays on as long as a
 *    compositor commits.
 * 2. wait_for_vblanks waits for the vblank counter to move (:1918);
 *    wait_for_flip_done waits for the event this driver sends, and that is held
 *    until the HVS has latched the committed dlist
 *    (pigra_drm_check_and_deliver_flip_done). cleanup_planes must follow that
 *    moment, not a vblank before it.
 * 3. So cleanup_done completes on the latch too, and stall_checks (:2422-2426)
 *    makes the second-next commit wait for it. A legacy cursor commit is the
 *    exception: the core completes its flip_done at once (:2560-2564).
 *
 * Left out of vc4_atomic_commit_tail:
 *   - The wait for the pending commits of the HVS FIFOs (vc4_kms.c:466-483): it
 *     needs a private state object for the channel assignment. Here channels
 *     and CRTCs are 1:1 and the DRM core serialises commits per CRTC.
 *   - The core and disp clock rate requests (vc4_kms.c:485-501, :542-552): only
 *     for VC4_GEN_5.
 *   - The CTM commit (vc4_kms.c:505-506): only for VC4_GEN_4.
 *   - Everything of the transposer (writeback), which is not mirrored.
 *
 * commit_planes runs with vc4's DRM_PLANE_COMMIT_ACTIVE_ONLY (vc4_kms.c:529-530):
 * atomic_flush and the plane hooks are skipped for a CRTC whose new state is
 * inactive (drm_atomic_helper.c:3003-3004, :3021-3032, :3066-3067). Such a CRTC
 * either stays off, where DRM refuses an event (drm_atomic.c:539-545), or is
 * being switched off, where pigra_pipe_disable has already sent this commit's
 * event (vc4_crtc.c:668). The plane hooks it skips do nothing
 * (pigra_overlay_atomic_update; the simple pipe has no .update).
 */
#define PIGRA_ATOMIC_COMMIT_TAIL_VC4_FORM 1

#if PIGRA_ATOMIC_COMMIT_TAIL_VC4_FORM
/*
 * vc6_hvs_pv_muxing_commit (vc4_kms.c:350-396): the output mux of HVS channel 1,
 * written only when a commit changes that CRTC's `enable` to on: `update_muxing`
 * is set where it differs (:1042-1052), and a CRTC switched off has no channel
 * (:1055-1063, :370). The channel is the pipe instance and its encoder HDMI1
 * (:376-378).
 */
static void pigra_hvs_pv_muxing_commit(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old_state, *new_state;
	struct drm_crtc *crtc;
	int idx;
	int i;

	for_each_oldnew_crtc_in_state(state, crtc, old_state, new_state, i) {
		if (old_state->enable == new_state->enable || !new_state->enable)
			continue;
		if (pigra_crtc_instance(crtc) != 1)
			continue;
		if (!pigra_drm_hw_enter(crtc->dev, &idx))
			return;
		pigra_drm_hvs_mux_dsp1_hdmi1();
		pigra_drm_hw_exit(idx);
	}
}

static void pigra_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;

	drm_atomic_helper_commit_modeset_disables(dev, state);	/* vc4_kms.c:503 */

	pigra_hvs_pv_muxing_commit(state);			/* vc4_kms.c:520 */

	drm_atomic_helper_commit_planes(dev, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);	/* vc4_kms.c:529-530 */

	drm_atomic_helper_commit_modeset_enables(dev, state);	/* vc4_kms.c:532 */

	drm_atomic_helper_fake_vblank(state);			/* vc4_kms.c:534 */

	drm_atomic_helper_commit_hw_done(state);		/* vc4_kms.c:536 */

	drm_atomic_helper_wait_for_flip_done(dev, state);	/* vc4_kms.c:538 */

	drm_atomic_helper_cleanup_planes(dev, state);		/* vc4_kms.c:540 */
}

static const struct drm_mode_config_helper_funcs pigra_mode_config_helpers = {
	.atomic_commit_tail = pigra_atomic_commit_tail,
};
#endif /* PIGRA_ATOMIC_COMMIT_TAIL_VC4_FORM */

/*
 * CRTC .atomic_check: vc4_crtc_atomic_check's HVS half (vc4_hvs_atomic_check,
 * vc4_hvs.c:1639-1690).
 *
 * It replaces drm_simple_kms_crtc_check (drm_simple_kms_helper.c:45-60), which
 * returns -EINVAL when a commit leaves the CRTC enabled and its primary plane
 * detached. That is the state atomic_remove_fb (drm_framebuffer.c:1000) tries
 * first when a client removes a framebuffer that is still on a plane; on
 * -EINVAL it tries again with the CRTC disabled (:1096-1097), and the output
 * goes dark. GBM clients drop the previous framebuffer after every flip, so
 * they would hit this all the time. vc4 has no such check, and an enabled CRTC
 * without a primary plane is a valid state for the HVS.
 */
static int pigra_relaxed_crtc_atomic_check(struct drm_crtc *crtc,
					    struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	const struct drm_plane_state *plane_state;
	struct pigra_crtc_colour colour;
	struct pigra_crtc_state *pcs;
	struct drm_plane *plane;
	u32 dlist_count = 0;
	int ret;

	if (!crtc_state)
		return 0;

	/* vc4_hvs.c:1656-1666: for every CRTC state, a disabled CRTC's too,
	 * before anything is allocated for it. */
	colour = pigra_crtc_colour_of(crtc_state);
	ret = pigra_drm_crtc_colour_check(&colour);
	if (ret)
		return ret;

	/* As drm_simple_kms_crtc_check, but the other planes are pulled in only
	 * for a modeset (as drm_atomic_helper_check_modeset does). Adding them
	 * to every commit would put three planes into each cursor move, and
	 * drm_atomic_helper_async_check, which takes only single-plane commits
	 * (drm_atomic_helper.c:2135-2139), would turn the async cursor path
	 * into a synchronous one.
	 */
	if (drm_atomic_crtc_needs_modeset(crtc_state)) {
		ret = drm_atomic_add_affected_planes(state, crtc);
		if (ret)
			return ret;
	}

	/*
	 * vc4_hvs_atomic_check (vc4_hvs.c:1639-1690), the first step of
	 * vc4_crtc_atomic_check (vc4_crtc.c:775). It runs after every plane
	 * check (drm_atomic_helper.c:1036-1079), so each plane's dlist_count is
	 * the one its check just computed or, for a plane not in this commit,
	 * the one its current state was checked with.
	 *
	 * A list the state already has is retired first, so that a second check
	 * of the same state does not leak it.
	 */
	pcs = to_pigra_crtc_state(crtc_state);
	if (pcs->dlist_id) {
		pigra_drm_dlist_retire(pcs->dlist_id, false);
		pcs->dlist_id = 0;
	}

	/*
	 * No list for a CRTC without a channel, as for VC4_HVS_CHANNEL_DISABLED
	 * (vc4_hvs.c:1102-1103). vc4 assigns the channel by `enable`
	 * (vc4_kms.c:1054-1064), so a CRTC that is switched off by DPMS
	 * (enable = 1, active = 0) keeps a list it does not install
	 * (vc4_hvs.c:1921-1924). The same key is used here.
	 */
	if (!crtc_state->enable)
		return 0;

	/* vc4_hvs.c:1668-1679: every plane on the CRTC, then END. */
	drm_atomic_crtc_state_for_each_plane_state(plane, plane_state, crtc_state)
		dlist_count += to_pigra_plane_state(plane_state)->dlist_count;
	dlist_count++;					/* SCALER_CTL0_END */

	ret = pigra_drm_crtc_dlist_alloc(pigra_crtc_instance(crtc), dlist_count,
					 &pcs->dlist_id);	/* :1683 */
	if (ret)
		drm_dbg_kms(crtc->dev,
			    "[CRTC:%d:%s] pigra dlist alloc of %u dwords rejected (%d)\n",
			    crtc->base.id, crtc->name, dlist_count, ret);
	return ret;
}

/* Writable copy of drm_simple_kms_crtc_helper_funcs, which is static in
 * drm_simple_kms_helper.c. Taken from pipe.crtc.helper_private in
 * pigra_drm_modeset_init, patched there and installed on both CRTCs.
 */
static struct drm_crtc_helper_funcs pigra_crtc_helper_funcs;

/*
 * Writable copy of drm_simple_kms_crtc_funcs, also static in
 * drm_simple_kms_helper.c. pigra_drm_modeset_init takes it from crtc->funcs,
 * patches .atomic_create_state, .get_vblank_timestamp and .page_flip
 * (vc4_crtc.c:1184-1193) and installs it on both CRTCs. The timestamp helper
 * calls back into pigra_crtc_helper_funcs.get_scanout_position, the pair
 * upstream uses (vc4_crtc.c:1193, :1204).
 */
static struct drm_crtc_funcs pigra_crtc_funcs;

/*
 * Time of entry into the vblank IRQ, per instance: vc4_crtc->t_vblank, assigned
 * as the first statement of vc4_crtc_handle_vblank (vc4_crtc.c:889), before
 * drm_crtc_handle_vblank() and so before the DRM core takes event_lock, vbl_lock
 * and vblank_time_lock. pigra_crtc_get_scanout_position returns it instead of a
 * live ktime_get() inside the vblank IRQ, as upstream (vc4_crtc.c:226-229), so
 * that waiting for those locks does not move the timestamp.
 *
 * The timestamp also decides the vblank count: without
 * drm_crtc_funcs.get_vblank_counter (neither vc4 nor this driver has one)
 * dev->max_vblank_count is 0 and drm_update_vblank_count derives the increment
 * from the timestamps, DIV_ROUND_CLOSEST(t_vblank - vblank->time, framedur_ns),
 * and does not advance the counter when that is 0.
 *
 * Written only in hard-IRQ context, by one writer per instance; read by the
 * vblank-timestamp path. WRITE_ONCE and READ_ONCE are enough for an aligned
 * 64-bit value on arm64; a value one vblank old costs only accuracy.
 */
static ktime_t pigra_drm_t_vblank[PIGRA_NUM_HVS_CHANNELS];

void pigra_drm_record_t_vblank(u32 instance)
{
	if (instance < PIGRA_NUM_HVS_CHANNELS)
		WRITE_ONCE(pigra_drm_t_vblank[instance], ktime_get());
}

/*
 * drm_crtc_helper_funcs.get_scanout_position: read the hardware scanline between
 * two ktime_get() calls, so that the DRM core can compute the vblank timestamp
 * from vpos and the mode's pixel and line times. Without this callback the core
 * uses the arrival time of the vblank IRQ, whose jitter reaches the presentation
 * feedback of compositors.
 *
 * The MMIO reads and the arithmetic are in the Rust mirror (pigra-hvs
 * scanout.rs); this function owns the two timestamps and picks the instance.
 *
 * Mirrors vc4_crtc_get_scanout_position (vc4_crtc.c:107-251), the VC6
 * gen >= 6_C arm with its interlace arm (:155-171). The [stime, etime] window
 * spans the whole Rust call, the COB read too, where upstream's spans only the
 * DISPX_STATUS read (deviation DEV-124).
 */
static bool pigra_crtc_get_scanout_position(struct drm_crtc *crtc,
					    bool in_vblank_irq,
					    int *vpos, int *hpos,
					    ktime_t *stime, ktime_t *etime,
					    const struct drm_display_mode *mode)
{
	u32 instance = pigra_crtc_instance(crtc);
	int local_vpos = 0, local_hpos = 0;
	int accurate;

	/* preempt_disable_rt() would go here on PREEMPT_RT (upstream :125). */

	if (stime)
		*stime = ktime_get();

	accurate = pigra_drm_scanout_position(instance, in_vblank_irq ? 1 : 0,
					      mode->crtc_hdisplay,
					      mode->vdisplay,
					      mode->vtotal,
					      mode->crtc_htotal,
					      (mode->flags & DRM_MODE_FLAG_INTERLACE) ? 1 : 0,
					      &local_vpos, &local_hpos);

	if (etime)
		*etime = ktime_get();

	/* preempt_enable_rt() would go here on PREEMPT_RT (upstream :144). */

	/*
	 * vc4_crtc.c:214-229. Inside the vblank IRQ the position is always the
	 * -vblank_lines placeholder, wherever the HVS reports to be (:185), so
	 * the timestamps must come from IRQ entry. Otherwise the vblank time
	 * would include the time drm_handle_vblank waited for event_lock,
	 * vbl_lock and vblank_time_lock.
	 */
	if (in_vblank_irq) {
		ktime_t t = READ_ONCE(pigra_drm_t_vblank[instance]);

		if (t) {
			if (stime)
				*stime = t;
			if (etime)
				*etime = t;
		}
	}

	if (vpos)
		*vpos = local_vpos;
	if (hpos)
		*hpos = local_hpos;

	return accurate != 0;
}

/*
 * The desc array of one flush. PIGRA_MAX_PLANES_PER_CRTC descs of
 * PIGRA_PLANE_DESC_SIZEOF bytes exceed the 2048-byte stack frame limit
 * (FRAME_WARN), so the array is static, one per channel. Channel N's array is
 * written only by CRTC N's atomic_flush, and two commits on one CRTC never flush
 * concurrently: commit_tail first waits for the previous commit on each of its
 * CRTCs (drm_atomic_helper_wait_for_dependencies,
 * drm_atomic_helper.c:2658-2664). LAST_INSTALLED_DLIST_OFF in plane_update.rs
 * rests on the same rule. Never read after the flush returns.
 */
static struct pigra_plane_desc
	pigra_flush_descs[PIGRA_NUM_HVS_CHANNELS][PIGRA_MAX_PLANES_PER_CRTC];

/*
 * CRTC atomic_flush: collects every plane on the CRTC in normalized-zpos order,
 * hands the descs to pigra_drm_flush_planes and takes the commit's vblank event.
 * Both belong here and not in a plane hook: an overlay-only commit, the usual
 * case for video, never reaches the primary's update hook but still needs a new
 * dlist and its event.
 *
 * Both CRTCs share the helper vtable, so the instance is found here; the
 * channel is the CRTC's, never the plane's.
 *
 * Mirrors vc4_hvs_atomic_flush (vc4_hvs.c:1795-1965): planes in zpos order into
 * the CRTC state's dlist allocation, then the LPTRS write if
 * crtc->state->active.
 */
static void pigra_crtc_atomic_flush(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct pigra_drm_modeset *ms = pigra_drm_ms_singleton;
	struct drm_pending_vblank_event *event;
	struct pigra_plane_desc *descs;
	struct pigra_crtc_state *pcs;
	struct drm_plane *plane;
	unsigned long flags;
	unsigned int n = 0, seen = 0, zpos = 0;
	bool can_arm = false;
	bool enabling;
	bool found;
	u32 instance;
	int idx;
	int rc;

	(void)state;

	if (!ms)
		return;

	/* vc4_hvs_atomic_flush (vc4_hvs.c:1818-1821): on a torn-down device send
	 * the event and leave, so that commit_hw_done's
	 * WARN_ON(new_crtc_state->event) (drm_atomic_helper.c:2763) does not
	 * fire; the send is vc4_crtc_send_vblank (vc4_crtc.c:629-641). */
	if (!pigra_drm_hw_enter(crtc->dev, &idx)) {
		pigra_crtc_send_vblank(crtc);
		return;
	}

	instance = pigra_crtc_instance(crtc);
	descs = pigra_flush_descs[instance];
	pcs = to_pigra_crtc_state(crtc->state);

	/*
	 * vc4_hvs.c:1835-1862: normalized_zpos = 0, 1, 2 and so on over the
	 * planes on this CRTC until a zpos has none. normalize_zpos makes the
	 * values dense per CRTC (drm_atomic_helper.c:1127-1131,
	 * drm_blend.c:564-593), so every plane is visited exactly once. A plane
	 * pigra_fill_plane_desc refuses (invisible, no fb) is walked but not
	 * composed; its check gave it dlist_count 0, so the sum stays equal to
	 * the allocation (vc4_hvs.c:1868).
	 */
	do {
		found = false;

		drm_atomic_crtc_for_each_plane(plane, crtc) {
			if (plane->state->normalized_zpos != zpos)
				continue;
			found = true;
			/*
			 * possible_crtcs bounds the planes of one CRTC by
			 * PIGRA_MAX_PLANES_PER_CRTC (drm_atomic_plane_check
			 * refuses any other CRTC); the static slice is sized
			 * to it, so this only guards the array.
			 */
			if (seen++ == PIGRA_MAX_PLANES_PER_CRTC)
				break;
			if (pigra_fill_plane_desc(plane->state, &descs[n]))
				n++;
		}

		zpos++;
	} while (found && seen <= PIGRA_MAX_PLANES_PER_CRTC);

	/*
	 * Upload only while the CRTC stays active (vc4_hvs.c:1921-1924). With
	 * n == 0 (an active CRTC without a visible plane, which
	 * pigra_relaxed_crtc_atomic_check admits) this uploads a list with END
	 * only, as upstream composes it (vc4_hvs.c:1835-1864). Skipping it would
	 * leave the channel on its last LPTRS, a list that still points at
	 * detached buffers or, on a first enable, the firmware's list.
	 */
	if (crtc->state->active) {
		/*
		 * vc4_hvs_install_dlist marks the allocation programmed before
		 * it writes LPTRS (vc4_hvs.c:1705-1710). Marked on every
		 * attempt: a list marked programmed is freed only after the
		 * channel's frame counter has passed, while an unmarked list
		 * that did reach LPTRS would be freed under the scanout.
		 */
		pcs->dlist_programmed = true;
		if (seen > PIGRA_MAX_PLANES_PER_CRTC)
			rc = -E2BIG;
		else
			/*
			 * The mode comes from this commit's CRTC state
			 * (deviation DEV-85). vc4 reads the legacy crtc->mode
			 * for covers_screen (vc4_plane.c:2411-2413), which DRM
			 * documents as legacy-only (drm_crtc.h:1054-1055), and
			 * drm_mode_vrefresh(&adjusted_mode) of the new state
			 * for the load (vc4_plane.c:1037-1038).
			 */
			rc = pigra_drm_flush_planes(descs, n,
						    crtc->state->background_color,
						    /*channel=*/instance,
						    pcs->dlist_id,
						    crtc->state->mode.hdisplay,
						    crtc->state->mode.vdisplay,
						    drm_mode_vrefresh(&crtc->state->adjusted_mode));
		if (rc) {
			pr_warn("pigra-drm: flush_planes(ch=%u) failed: %d\n",
				instance, rc);
		} else {
			can_arm = true;
		}

		/* vc4_hvs.c:1926, :1952-1954: a modeset's colour is programmed
		 * by the channel init that follows this flush. */
		if (crtc->state->color_mgmt_changed &&
		    !drm_atomic_crtc_needs_modeset(crtc->state)) {
			const struct pigra_crtc_colour colour =
				pigra_crtc_colour_of(crtc->state);

			pigra_drm_crtc_colour_update(instance, &colour);
		}
	}

	/* The hardware and the statics are done with; the event block below
	 * touches only DRM core state and our event slot. */
	pigra_drm_hw_exit(idx);

	/*
	 * Flip events, taken for every commit, also when no plane is visible (a
	 * client that closes its device leaves such a commit): an event left in
	 * new_crtc_state->event makes drm_atomic_helper_commit_hw_done WARN.
	 *
	 * The event moves into the per-instance slot
	 * pigra_drm_pending_flip_event (vc4_crtc->event), not onto the DRM
	 * core's vblank queue. The vblank IRQ sends it from there once
	 * SCALER6_DISPX_DL.LACT shows the committed dlist head
	 * (pigra_drm_check_and_deliver_flip_done, vc4_crtc.c:848-884). When the
	 * upload was skipped or failed (!can_arm), or no vblank reference can be
	 * taken, it is sent at once, so that DRM's flip_done wait is not blocked.
	 *
	 * The event of a commit that lights this CRTC from off stays in
	 * crtc->state->event for pigra_pipe_enable, which runs after this flush
	 * (pigra_atomic_commit_tail) for exactly these CRTCs (needs_modeset and
	 * active, drm_atomic_helper.c:1682-1694) and holds it once vblank is on.
	 * Here vblank is still off (drm_crtc_vblank_reset at
	 * drm_mode_config_reset, or drm_crtc_vblank_off of the last disable), so
	 * drm_crtc_vblank_get would fail (drm_vblank.c:1243-1246) and the event
	 * would leave before its frame. Upstream does the same:
	 * vc4_hvs_atomic_flush takes an event only for `active && old->active`
	 * (vc4_hvs.c:1921-1923), and vc4_crtc_atomic_enable takes it after
	 * drm_crtc_vblank_on (vc4_crtc.c:694-696, vc4_hvs.c:1725-1738).
	 *
	 * A commit that switches this CRTC off never reaches this flush
	 * (DRM_PLANE_COMMIT_ACTIVE_ONLY). The modeset of a lit CRTC reaches it
	 * without an event: DRM disables the CRTC first
	 * (drm_atomic_helper.c:1580, :1387, :1291-1292), and pigra_pipe_disable
	 * sends crtc->state->event, which after drm_atomic_helper_swap_state
	 * (:2295) is this commit's own, as vc4_crtc_atomic_disable does
	 * (vc4_crtc.c:668).
	 */
	enabling = can_arm && crtc->state->active &&
		   drm_atomic_crtc_needs_modeset(crtc->state) &&
		   !pigra_drm_ablate_enable_event_in_flush();
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	event = enabling ? NULL : crtc->state->event;
	if (event) {
		crtc->state->event = NULL;
#if PIGRA_ABLATE_FLIP_DONE_GATE
		/*
		 * Diagnostic build: no LACT gate; the DRM core arms the event
		 * and sends it on the next vblank.
		 */
		if (can_arm && drm_crtc_vblank_get(crtc) == 0) {
			drm_crtc_arm_vblank_event(crtc, event);
		} else {
			drm_crtc_send_vblank_event(crtc, event);
		}
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	return;
#else
		if (can_arm && drm_crtc_vblank_get(crtc) == 0) {
			pigra_flip_event_hold_locked(crtc, instance, event);
		} else {
			drm_crtc_send_vblank_event(crtc, event);
			/* A lit CRTC's event left without its vblank. The event
			 * of a disabling commit is sent in pigra_pipe_disable
			 * (vc4_crtc.c:668). */
			if (crtc->state->active)
				pigra_drm_count_flip_event_immediate(instance);
		}
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
#endif /* PIGRA_ABLATE_FLIP_DONE_GATE */
}

/*
 * The vblank-IRQ side of the flip-done gate.
 *
 * Called from the PV IRQ handler (irq_handler.rs) after drm_crtc_handle_vblank
 * has advanced the DRM vblank counter. Mirrors vc4_crtc_handle_page_flip
 * (vc4_crtc.c:848-884): the held event is sent only if the Rust mirror reports
 * that SCALER6_DISPX_DL.LACT is COMMITTED_DLIST_DWORDS[instance] (upstream also
 * sends it for a CRTC that feeds the transposer; there is none here). Otherwise
 * it stays in the slot for the next vblank IRQ (:867).
 *
 * event_lock protects pigra_drm_pending_flip_event[instance] against a
 * concurrent atomic_flush that stores a new event. Lock order: event_lock is the
 * outer lock wherever a vblank reference is dropped under it. The DRM core nests
 * vbl_lock inside event_lock (drm_crtc_vblank_off, drm_vblank.c:1380-1382), vc4
 * calls drm_crtc_vblank_put under event_lock here (vc4_crtc.c:858, :871), and so
 * does pigra_flip_event_hold_locked. drm_vblank_put itself takes no DRM lock
 * unless offdelay_ms < 0 (drm_vblank.c:1281-1288: vblank_disable_fn takes
 * vbl_lock), which keeps the same order. The put below runs after the unlock
 * because nothing needs it inside.
 */
void pigra_drm_check_and_deliver_flip_done(u32 instance, struct drm_crtc *crtc)
{
	struct drm_pending_vblank_event *event = NULL;
	unsigned long flags;

	if (instance >= PIGRA_NUM_HVS_CHANNELS || !crtc)
		return;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	/* The latched list is read at every vblank, event or not
	 * (vc4_crtc.c:858-868). */
	if (pigra_drm_should_deliver_flip_done(instance,
			pigra_drm_pending_flip_event[instance] != NULL)) {
		event = pigra_drm_pending_flip_event[instance];
		pigra_drm_pending_flip_event[instance] = NULL;
		drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	/* Balances the drm_crtc_vblank_get taken by pigra_crtc_atomic_flush or,
	 * for an enabling commit, pigra_pipe_enable. */
	if (event)
		drm_crtc_vblank_put(crtc);
}

/* ---- PRIME import --------------------------------------------------------- */

/* See modeset_shim.h. vc4_prime_import_sg_table (vc4_drv.c:179-191). */
struct drm_gem_object *
pigra_prime_import_sg_table(struct drm_device *dev,
			    struct dma_buf_attachment *attach,
			    struct sg_table *sgt)
{
	struct device *dma_dev = drm_dev_dma_dev(dev);
	phys_addr_t phys = dma_to_phys(dma_dev, sg_dma_address(sgt->sgl));

	if (swiotlb_find_pool(dma_dev, phys))
		return ERR_PTR(-EINVAL);

	return drm_gem_dma_prime_import_sg_table(dev, attach, sgt);
}

/* ---- async page flip ----------------------------------------------------- */

/*
 * vc4 advertises async page flips (mode_config.async_page_flip, vc4_kms.c:1244)
 * and carries them itself: the DRM core only records crtc_state->async_flip
 * (drm_atomic_helper.c:3957). vc4_page_flip (vc4_crtc.c:1108-1125, table :1184)
 * takes DRM_MODE_PAGE_FLIP_ASYNC from the legacy page-flip ioctl (drm_plane.c:1406
 * lets it through only with the mode_config flag; CRTC and primary modeset locks
 * held, drm_plane.c:1459-1464) into vc5_async_page_flip and
 * vc4_async_page_flip_common (vc4_crtc.c:1100-1106, :1005-1056): a per-flip
 * state (:918-926) with references on the new and the old fb and a vblank
 * reference, the primary's fb pointer moved at once (:1050), and a dma_fence
 * callback on the new fb's reservation (vc4_async_set_fence_cb, :987-1003), so
 * that the plane is pointed at the buffer only once the producer is done. The
 * callback queues the completion (vc4_async_page_flip_work, :931-974) on the
 * CRTC's ordered workqueue. It rewrites the primary's PTR0/PTR1 in the live list
 * (vc4_plane_async_set_fb), sends the event with the current vblank count, not
 * at a vblank, and drops the references. A flip of an unfenced buffer completes
 * inside the ioctl, so flips are not vblank-paced. Everything else goes to
 * drm_atomic_helper_page_flip (:1123).
 *
 * This driver does the same, with these differences:
 *
 *  1. The words come from the mirror (plane_update.rs
 *     pigra_drm_async_flip_prepare): the primary's list is recomputed over the
 *     new fb, and vc4_plane_async_set_fb's rewrite must reach it word for word
 *     (pigra_hvs::page_flip_to). A buffer whose pitch, modifier or size differs
 *     is refused (-EINVAL), where vc4 would fetch it with the old layout. Every
 *     memory plane's pointer pair is rewritten (vc4: plane 0's,
 *     vc4_plane.c:2552-2565), and the address carries the source offset the full
 *     mode-set gives it.
 *  2. Refusals upstream does not make, each counted (ASYNC_FLIPS_REFUSED) and
 *     logged under drm.debug: -EBUSY while the CRTC's last commit has not
 *     completed flip_done, DRM's own rule for a nonblocking commit
 *     (stall_checks). vc4 accepts the flip and replaces plane->state->fb under
 *     that commit's flush, which reads it without a lock. A vblank reference that
 *     cannot be taken refuses the flip; vc4 WARNs, goes on (vc4_crtc.c:1044) and
 *     later puts a reference it never took. Any number of flips may wait for
 *     their fences, as on vc4.
 *  3. Deviation DEV-86. The flip rewrites the primary's stored words (struct
 *     pigra_plane_words), as vc4_plane_async_set_fb rewrites vc4_state->dlist,
 *     and the live list only where it holds those words. The completion takes the
 *     primary's plane lock for it, so plane->state cannot be swapped and freed
 *     under the write; vc4 reads plane->state without a lock. If a commit has
 *     rebuilt the words since the ioctl, it did so from plane->state->fb, which
 *     already names the flip's fb, and nothing is left to write
 *     (ASYNC_FLIPS_SUPERSEDED).
 *     The ioctl holds that lock too, so it cannot wait for earlier queued flips
 *     as vc4 does (flush_workqueue, vc4_crtc.c:1001): a flip without a pending
 *     fence completes inline when the queue is empty and otherwise goes behind
 *     the flips already queued. The order is upstream's; the event may follow
 *     the ioctl's return instead of preceding it. As on vc4, such a flip does not
 *     wait for an earlier one whose fence is still pending.
 *  4. Unbind (deviation DEV-45): pigra_drm_async_flip_drain removes the callbacks
 *     still armed, completes their flips without touching the hardware and
 *     flushes the queues, so that no callback or work of this module survives
 *     the unbind. vc4 leaves an armed callback in place. Disabling the CRTC does
 *     not drain, as on vc4: the disable can run with the primary's lock held,
 *     which the queued completions need, and a completion after it does no harm,
 *     because it writes the live list only while that list holds the plane's
 *     words.
 *
 * The event leaves with the flip's completion, as vc4's. It never goes through
 * pigra_drm_pending_flip_event and is counted in ASYNC_FLIPS or
 * ASYNC_FLIPS_SUPERSEDED, never in FLIP_EVENT_IMMEDIATE.
 *
 * The atomic ioctl's DRM_MODE_PAGE_FLIP_ASYNC (drm_atomic_uapi.c:1695-1702,
 * DRM_CAP_ATOMIC_ASYNC_PAGE_FLIP drm_ioctl.c:303-305) needs no hook: the core
 * admits only an FB_ID / IN_FENCE_FD / FB_DAMAGE_CLIPS change
 * (drm_atomic_uapi.c:1309-1334), of a primary plane only, because the
 * .atomic_async_check of the others refuses, and commits as usual. Neither vc4
 * nor this driver reads crtc_state->async_flip, so that flip is vblank-paced on
 * both.
 *
 * A synchronous commit that leaves the primary out but flushes its CRTC while a
 * fenced flip waits composes the primary's stored words, i.e. the old buffer, as
 * vc4 reuses the plane's last words, and the completion writes the flip into
 * that commit's list.
 */

/* vc4_async_flip_state (vc4_crtc.c:918-926) plus the pointer words. */
struct pigra_async_flip {
	struct pigra_async_queue *q;
	struct drm_crtc *crtc;
	struct drm_framebuffer *fb;
	struct drm_framebuffer *old_fb;
	struct drm_pending_vblank_event *event;
	struct dma_fence *fence;	/* NULL = no producer to wait for */
	struct dma_fence_cb cb;
	struct work_struct work;
	struct list_head node;		/* q->armed */
	u32 instance;
	struct pigra_async_flip_patch patch;		/* the new PTR0/PTR1 pairs */
};

/*
 * vc4_plane_async_set_fb (vc4_crtc.c:940, vc4_plane.c:2534-2585): the flip's
 * words into the live list, inside the hardware gate as upstream's
 * drm_dev_enter. The caller holds the primary's modeset lock, which keeps
 * plane->state current and orders the q->words_desc accesses.
 */
static void pigra_async_flip_show(struct pigra_async_flip *fs)
{
	struct pigra_async_queue *q = fs->q;
	int idx;
	int rc;

	if (!pigra_drm_hw_enter(fs->crtc->dev, &idx)) {
		pigra_drm_count_async_flip_superseded(fs->instance);
		return;
	}
	rc = pigra_drm_async_flip_commit(&fs->patch,
			&to_pigra_plane_state(fs->crtc->primary->state)->words);
	pigra_drm_hw_exit(idx);
	/* The stored words name fs->fb now. */
	if ((rc == 0 || rc == PIGRA_ASYNC_FLIP_STORED) &&
	    !pigra_desc_set_fb(&q->words_desc, fs->fb))
		q->words_seq = 0;
	if (rc == PIGRA_ASYNC_FLIP_SUPERSEDED) {
		pigra_drm_count_async_flip_superseded(fs->instance);
		return;
	}
	if (rc == PIGRA_ASYNC_FLIP_STORED) {
		pigra_drm_count_async_flip_stored(fs->instance);
		return;
	}
	if (rc) {
		pr_warn("pigra-drm: async flip (ch=%u) not written: %d\n",
			fs->instance, rc);
		return;
	}
	pigra_drm_count_async_flip(fs->instance);
}

/* The rest of vc4_async_page_flip_work (vc4_crtc.c:941-973). */
static void pigra_async_flip_finish(struct pigra_async_flip *fs)
{
	struct drm_crtc *crtc = fs->crtc;
	unsigned long flags;

	if (fs->event) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, fs->event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
	drm_crtc_vblank_put(crtc);
	drm_framebuffer_put(fs->fb);
	if (fs->old_fb)
		drm_framebuffer_put(fs->old_fb);
	dma_fence_put(fs->fence);
	kfree(fs);
}

/* vc4_async_page_flip_work (vc4_crtc.c:931-974). */
static void pigra_async_flip_work(struct work_struct *work)
{
	struct pigra_async_flip *fs =
		container_of(work, struct pigra_async_flip, work);
	struct pigra_async_queue *q = fs->q;
	struct drm_plane *plane = fs->crtc->primary;

	drm_modeset_lock(&plane->mutex, NULL);
	pigra_async_flip_show(fs);
	drm_modeset_unlock(&plane->mutex);
	pigra_async_flip_finish(fs);
	/* Last, so a flip that finds the count at 0 follows this one's event. */
	atomic_dec(&q->queued);
}

/* Complete @fs after the flips already on the queue, an ordered workqueue as
 * upstream's (vc4_crtc.c:1457-1460). */
static void pigra_async_flip_queue(struct pigra_async_flip *fs)
{
	atomic_inc(&fs->q->queued);
	queue_work(fs->q->wq, &fs->work);
}

/* vc4_async_page_flip_fence_cb (vc4_crtc.c:976-985). Runs under the signaller's
 * fence lock, IRQs off: it only hands the flip to the queue. */
static void pigra_async_flip_fence_cb(struct dma_fence *fence,
				      struct dma_fence_cb *cb)
{
	struct pigra_async_flip *fs =
		container_of(cb, struct pigra_async_flip, cb);
	struct pigra_async_queue *q = fs->q;
	unsigned long flags;

	(void)fence;
	/* One step for the drain: off the list means on the queue. */
	spin_lock_irqsave(&q->lock, flags);
	list_del(&fs->node);
	pigra_async_flip_queue(fs);
	spin_unlock_irqrestore(&q->lock, flags);
}

/*
 * The last commit on @crtc has not completed flip_done: the condition under
 * which DRM refuses a nonblocking commit (stall_checks,
 * drm_atomic_helper.c:2395-2408). completion_done does not consume the
 * completion (all of a commit's are complete_all'd).
 */
static bool pigra_crtc_commit_pending(struct drm_crtc *crtc)
{
	struct drm_crtc_commit *commit;
	bool busy;

	spin_lock(&crtc->commit_lock);
	commit = list_first_entry_or_null(&crtc->commit_list,
					  struct drm_crtc_commit, commit_entry);
	busy = commit && !completion_done(&commit->flip_done);
	spin_unlock(&crtc->commit_lock);
	return busy;
}

/*
 * The desc whose recomputed words are the primary's stored ones, i.e. over the
 * framebuffer the stored words name. That is plane->state's own unless a flip
 * is still outstanding, which has moved plane->state->fb but not the words.
 * The primary's modeset lock is held. False for an invisible plane.
 */
static bool pigra_async_words_desc(struct pigra_async_queue *q,
				   struct drm_plane *plane,
				   struct pigra_plane_desc *d)
{
	struct pigra_plane_words *words = &to_pigra_plane_state(plane->state)->words;

	if (!q->words_seq || q->words_seq != words->seq) {
		/* A commit built these words from plane->state->fb, and no flip
		 * has moved that pointer since: each one passes here first. */
		q->words_seq = 0;
		if (!pigra_fill_plane_desc(plane->state, &q->words_desc))
			return false;
		q->words_seq = words->seq;
	}
	*d = q->words_desc;
	d->words = words;	/* the state may be another copy of the build */
	return true;
}

/* vc5_async_page_flip and vc4_async_page_flip_common (vc4_crtc.c:1005-1056) with
 * differences 1 and 2 above. Called with @crtc's and its primary's modeset
 * locks held (drm_mode_page_flip_ioctl). */
static int pigra_async_page_flip(struct drm_crtc *crtc,
				 struct drm_framebuffer *fb,
				 struct drm_pending_vblank_event *event)
{
	struct drm_device *dev = crtc->dev;
	struct drm_plane *plane = crtc->primary;
	u32 instance = pigra_crtc_instance(crtc);
	struct pigra_plane_desc old_d, new_d;
	struct pigra_async_queue *q;
	struct pigra_async_flip *fs;
	struct pigra_drm_bind *b;
	unsigned long flags;
	int idx;
	int ret;

	if (!pigra_drm_hw_enter(dev, &idx))
		return -ENODEV;
	b = pigra_drm_bind_cur();
	if (!b) {
		ret = -ENODEV;
		goto refused;
	}
	q = &b->async[instance];

	/* Difference 2: a nonblocking commit would be refused here too. */
	if (pigra_crtc_commit_pending(crtc)) {
		drm_dbg_kms(dev, "[CRTC:%d:%s] busy with a previous commit\n",
			    crtc->base.id, crtc->name);
		ret = -EBUSY;
		goto refused;
	}

	/* Difference 1. */
	if (!pigra_async_words_desc(q, plane, &old_d)) {
		drm_dbg_kms(dev, "[PLANE:%d:%s] async flip of an invisible plane\n",
			    plane->base.id, plane->name);
		ret = -EINVAL;
		goto refused;
	}
	new_d = old_d;
	if (!pigra_desc_set_fb(&new_d, fb)) {
		ret = -EINVAL;
		goto refused;
	}
	fs = kzalloc(sizeof(*fs), GFP_KERNEL);
	if (!fs) {
		ret = -ENOMEM;
		goto refused;
	}
	ret = pigra_drm_async_flip_prepare(&old_d, &new_d, instance, &fs->patch);
	if (ret) {
		drm_dbg_kms(dev, "[FB:%d] async flip on [PLANE:%d:%s] is not a pointer flip: %d\n",
			    fb->base.id, plane->base.id, plane->name, ret);
		goto free;
	}
	/* Before anything changes, its error returned (vc4_crtc.c:1020-1025). */
	ret = dma_resv_get_singleton(drm_fb_dma_get_gem_obj(fb, 0)->base.resv,
				     DMA_RESV_USAGE_READ, &fs->fence);
	if (ret)
		goto free;
	ret = drm_crtc_vblank_get(crtc);
	if (ret) {
		dma_fence_put(fs->fence);
		goto free;
	}

	/* The flip is accepted: no failure from here (:1027-1050). */
	drm_framebuffer_get(fb);
	fs->q = q;
	INIT_WORK(&fs->work, pigra_async_flip_work);
	fs->fb = fb;
	fs->crtc = crtc;
	fs->event = event;
	fs->instance = instance;
	fs->old_fb = plane->state->fb;
	if (fs->old_fb)
		drm_framebuffer_get(fs->old_fb);
	drm_atomic_set_fb_for_plane(plane->state, fb);

	/* vc4_async_set_fence_cb (:987-1003). On the list before the callback
	 * exists, which takes the flip off it. */
	if (fs->fence) {
		spin_lock_irqsave(&q->lock, flags);
		list_add_tail(&fs->node, &q->armed);
		spin_unlock_irqrestore(&q->lock, flags);
		if (!dma_fence_add_callback(fs->fence, &fs->cb,
					    pigra_async_flip_fence_cb)) {
			pigra_drm_count_async_flip_fenced(instance);
			pigra_drm_hw_exit(idx);
			return 0;
		}
		spin_lock_irqsave(&q->lock, flags);
		list_del(&fs->node);
		spin_unlock_irqrestore(&q->lock, flags);
	}
	/* No producer fence, or it has signalled: complete now, or after the
	 * flips already queued (difference 3). */
	if (atomic_read(&q->queued)) {
		pigra_async_flip_queue(fs);
	} else {
		pigra_async_flip_show(fs);
		pigra_async_flip_finish(fs);
	}
	pigra_drm_hw_exit(idx);
	return 0;

free:
	kfree(fs);
refused:
	pigra_drm_count_async_flip_refused(instance);
	pigra_drm_hw_exit(idx);
	return ret;
}

/* vc4_page_flip (vc4_crtc.c:1108-1125): pigra_crtc_funcs.page_flip. */
static int pigra_crtc_page_flip(struct drm_crtc *crtc,
				struct drm_framebuffer *fb,
				struct drm_pending_vblank_event *event,
				uint32_t flags,
				struct drm_modeset_acquire_ctx *ctx)
{
	if (flags & DRM_MODE_PAGE_FLIP_ASYNC)
		return pigra_async_page_flip(crtc, fb, event);
	return drm_atomic_helper_page_flip(crtc, fb, event, flags, ctx);
}

/* Difference 4; see modeset_shim.h. */
void pigra_drm_async_flip_drain(void)
{
	struct pigra_drm_bind *b = pigra_drm_bind_cur();
	unsigned int c, n = 0;

	if (!b)
		return;
	for (c = 0; c < PIGRA_NUM_HVS_CHANNELS; c++) {
		struct pigra_async_queue *q = &b->async[c];
		struct pigra_async_flip *fs;
		unsigned long flags;

		/* A completion needs this lock, so no flip on the list can be
		 * freed while it is held, even if its callback runs now. */
		drm_modeset_lock(&q->crtc->primary->mutex, NULL);
		for (;;) {
			spin_lock_irqsave(&q->lock, flags);
			fs = list_first_entry_or_null(&q->armed,
						      struct pigra_async_flip,
						      node);
			spin_unlock_irqrestore(&q->lock, flags);
			if (!fs)
				break;
			/*
			 * False: the callback ran, under the fence lock the
			 * removal takes, so the flip has left the list for the
			 * queue, flushed below. True: it never will run.
			 */
			if (!dma_fence_remove_callback(fs->fence, &fs->cb))
				continue;
			spin_lock_irqsave(&q->lock, flags);
			list_del(&fs->node);
			spin_unlock_irqrestore(&q->lock, flags);
			pigra_async_flip_show(fs);	/* gate closed: no write */
			pigra_async_flip_finish(fs);
			n++;
		}
		drm_modeset_unlock(&q->crtc->primary->mutex);
		/* Without the lock: the queued completions take it. */
		flush_workqueue(q->wq);
	}
	if (n)
		pigra_verbose(pr_info,
			      "pigra-drm: unbind completed %u async flip(s) still waiting for their fence\n",
			      n);
}

/* ---- public entry point -------------------------------------------------- */

/*
 * True iff every primary plane of @drm advertises @fourcc: the condition under
 * which the fbdev helper finds a scanout surface in that format on whichever
 * CRTC it lights (it walks the primaries' format lists).
 */
static bool pigra_primaries_have_format(struct drm_device *drm, u32 fourcc)
{
	struct drm_plane *plane;
	bool any = false;

	drm_for_each_plane(plane, drm) {
		bool has = false;
		unsigned int i;

		if (plane->type != DRM_PLANE_TYPE_PRIMARY)
			continue;
		for (i = 0; i < plane->format_count && !has; i++)
			has = plane->format_types[i] == fourcc;
		if (!has)
			return false;
		any = true;
	}
	return any;
}

/*
 * vc4_drm_bind starts the default in-kernel client right after drm_dev_register
 * (vc4_drv.c:441-445). On last close drm_lastclose, drm_client_dev_restore
 * (drm_file.c:406-408), lets that client take the planes again. That evicts a
 * compositor's dma-buf framebuffers and so releases the module references they
 * hold; without it rmmod would keep failing with "in use".
 * The format is vc4's RGB565 (vc4_drv.c:445; drm_client_setup.c:72-75), which
 * pigra_plane_formats[] advertises; XRGB8888 is a logged fallback for a build
 * whose primaries lack it. With CONFIG_DRM_CLIENT_SETUP off the header supplies
 * empty inline functions (drm_client_setup.h:15-24). The clients are torn down
 * by drm_dev_unregister (drm_drv.c:1182).
 */
void pigra_drm_client_setup(struct drm_device *drm)
{
	u32 fourcc = DRM_FORMAT_RGB565;
	bool parity = pigra_primaries_have_format(drm, fourcc);

	if (!parity)
		fourcc = DRM_FORMAT_XRGB8888;
	pigra_verbose(dev_info, drm->dev,
		      "pigra-drm: fbdev client format %p4cc (%s)\n", &fourcc,
		      parity ? "vc4 parity, vc4_drv.c:445" :
		      "fallback: a primary plane lacks RGB565");
	drm_client_setup_with_fourcc(drm, fourcc);
}

/*
 * vc4_platform_drm_shutdown (vc4_drv.c:505-508), installed as
 * vc4_platform_driver.shutdown (:539): on reboot and poweroff device_shutdown
 * (drivers/base/core.c:4924-4927) calls platform_shutdown (platform.c:1528-1539),
 * which turns every CRTC off through the atomic disable path the unbind uses.
 *
 * The Rust platform driver registration fills only the name, probe, remove and
 * match tables (rust/kernel/platform.rs:76-82) and has no shutdown hook, so the
 * field is patched through dev->driver at probe.
 *
 * Lifetime of ms: platform_shutdown returns early unless dev->driver is set
 * (platform.c:1533-1534), i.e. it calls us only between a successful probe
 * (which ran pigra_drm_modeset_init, so the singleton names this device's live
 * ms) and unbind; device_shutdown holds the device lock (core.c:4913) as unbind
 * does, so the two never overlap.
 */
static void pigra_drm_platform_shutdown(struct platform_device *pdev)
{
	struct pigra_drm_modeset *ms = pigra_drm_ms_singleton;

	if (!ms)
		return;
	pigra_verbose(pr_info, "pigra-drm: platform shutdown\n");
	drm_atomic_helper_shutdown(ms->pipe.crtc.dev);	/* vc4_drv.c:507 */
}

int pigra_drm_install_shutdown(struct device *dev)
{
	if (!dev || !dev->driver)
		return -EINVAL;
	to_platform_driver(dev->driver)->shutdown = pigra_drm_platform_shutdown;
	return 0;
}

/*
 * The unbind window. Teardown (PinnedDrop in driver.rs) clears the module statics
 * every modeset hook reads and then unmaps the banks, while an fd opened before
 * the unbind stays usable: drm_ioctl refuses only an unplugged device
 * (drm_ioctl.c:850), and drm_dev_unregister never sets that flag
 * (drm_drv.c:1175-1195). vc4 closes the window by calling drm_dev_unplug first
 * (vc4_drv.c:458) and bracketing its hardware paths with drm_dev_enter/exit;
 * here the whole ioctl is bracketed instead (deviation DEV-98), one SRCU read
 * section per call (drm_drv.c:453-476), so the synchronize_srcu that
 * drm_dev_unplug runs (:507, :492) returns only after every ioctl that could
 * still hold a pointer from before the teardown has left this driver.
 * `after_unplug` counts the refusals: ioctls on an fd from before the unbind.
 *
 * The core syncobj ioctls are admitted the same way but leave the section before
 * the call (../common/ioctl_gate.h), because some of them wait on userspace. Here
 * they only return -EOPNOTSUPP (no DRIVER_SYNCOBJ, as vc5_drm_driver,
 * vc4_drv.c:245-247; drm_syncobj.c:840), but drm_unplug_srcu is one SRCU for
 * every DRM device (drm_drv.c:77), so there is no reason to hold it there.
 */
static atomic_t pigra_drm_ioctl_after_unplug = ATOMIC_INIT(0);

long pigra_drm_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct drm_file *file_priv = filp->private_data;
	struct drm_device *dev = file_priv->minor->dev;	/* drm_ioctl.c:848 */
	long ret;
	int idx;

	if (!drm_dev_enter(dev, &idx)) {
		atomic_inc(&pigra_drm_ioctl_after_unplug);
		return -ENODEV;				/* drm_ioctl.c:850-851 */
	}
	/* drm_dev_is_unplugged's enter-and-leave (drm_drv.h:502-512), then the
	 * call with nothing held.
	 */
	if (pigra_ioctl_is_core_syncobj(cmd)) {
		drm_dev_exit(idx);
		return drm_ioctl(filp, cmd, arg);
	}
	ret = drm_ioctl(filp, cmd, arg);
	drm_dev_exit(idx);
	return ret;
}

#ifdef CONFIG_COMPAT
/*
 * fops.compat_ioctl. DEFINE_DRM_GEM_FOPS (vc4_drv.c:193) fills it with
 * drm_compat_ioctl (drm_gem.h:479); left NULL, the VFS answers -ENOTTY to every
 * ioctl of a 32-bit process (fs/ioctl.c:695-698). drm_compat_ioctl reaches
 * drm_ioctl or, for the core ioctls it translates, drm_ioctl_kernel directly
 * (drm_ioc32.c:375-388), so the whole call sits inside the same section as in
 * pigra_drm_ioctl. The core syncobj ioctls leave it first, as there (no compat
 * routine translates them, ../common/ioctl_gate.h). Refusals share the counter.
 */
long pigra_drm_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	struct drm_file *file_priv = filp->private_data;
	struct drm_device *dev = file_priv->minor->dev;	/* drm_ioc32.c:367 */
	long ret;
	int idx;

	if (!drm_dev_enter(dev, &idx)) {
		atomic_inc(&pigra_drm_ioctl_after_unplug);
		return -ENODEV;				/* drm_ioctl.c:850-851 */
	}
	/* As in pigra_drm_ioctl. */
	if (pigra_ioctl_is_core_syncobj(cmd)) {
		drm_dev_exit(idx);
		return drm_compat_ioctl(filp, cmd, arg);
	}
	ret = drm_compat_ioctl(filp, cmd, arg);
	drm_dev_exit(idx);
	return ret;
}
#endif

u32 pigra_drm_ioctl_after_unplug_count(void)
{
	return (u32)atomic_read(&pigra_drm_ioctl_after_unplug);
}

/* drmres_release_t (drm_managed.h:13): the device is gone, so is ms.
 * Forget @res only if it is still the singleton. A device that something held
 * past the next bind is released while the singleton names that bind's ms;
 * clearing it unconditionally would stop every flip event of the live device
 * (pigra_crtc_atomic_flush returns on NULL) and turn its pipe1 into
 * instance 0. */
static void pigra_drm_ms_singleton_drmm_cb(struct drm_device *drm, void *res)
{
	(void)drm;
	cmpxchg(&pigra_drm_ms_singleton, res, NULL);
}

/*
 * The colour properties of __vc4_crtc_init (vc4_crtc.c:1476-1487): the matrix
 * always, the gamma table and its size with a gamma block. A failed gamma_store
 * allocation leaves crtc->gamma_size 0 and so no gamma property, as upstream,
 * which ignores the return value too.
 */
static void pigra_crtc_enable_color_mgmt(struct drm_crtc *crtc, u32 gamma_size)
{
	if (gamma_size)
		drm_mode_crtc_set_gamma_size(crtc, gamma_size);
	drm_crtc_enable_color_mgmt(crtc, 0, true, crtc->gamma_size);
}

int pigra_drm_modeset_init(struct drm_device *drm, u32 gamma_size)
{
	struct pigra_drm_modeset *ms;
	struct pigra_drm_bind *b;
	int ret;

	/*
	 * The C structs must have the size of their #[repr(C)] counterparts in
	 * Rust, which assert the same constants: PigraPlaneDesc
	 * (plane_update.rs).
	 */
	BUILD_BUG_ON(sizeof(struct pigra_plane_desc) != PIGRA_PLANE_DESC_SIZEOF);
	/* No padding in the handle set: the async check memcmp()s it. */
	BUILD_BUG_ON(sizeof(struct pigra_hw_handles) != 4 * sizeof(__u16));
	/* `PigraAsyncFlipPatch` (plane_update.rs). */
	BUILD_BUG_ON(sizeof(struct pigra_async_flip_patch) !=
		     PIGRA_ASYNC_FLIP_PATCH_SIZEOF);
	/* `PigraPlaneWords` (plane_update.rs). */
	BUILD_BUG_ON(sizeof(struct pigra_plane_words) != PIGRA_PLANE_WORDS_SIZEOF);
	/* `PigraCrtcColour` (crtc_colour.rs), and the two uAPI structs its
	 * pointers are read as. */
	BUILD_BUG_ON(sizeof(struct pigra_crtc_colour) != PIGRA_CRTC_COLOUR_SIZEOF);
	BUILD_BUG_ON(sizeof(struct drm_color_lut) != 4 * sizeof(__u16));
	BUILD_BUG_ON(sizeof(struct drm_color_ctm) != 9 * sizeof(__u64));

	/*
	 * This bind's C-shim state, the first of all the bind's drmm allocations
	 * and actions, so that drmm frees it last, after every action that
	 * points into it, and before the firmware block below, which writes its
	 * HDMI 2.0 limits as vc4_hvs_bind writes the per-bind hvs
	 * (vc4_hvs.c:2155, :2739-2746).
	 */
	b = drmm_kzalloc(drm, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->seq = (u32)atomic_inc_return(&pigra_drm_bind_seq);
	ret = drmm_add_action_or_reset(drm, pigra_drm_bind_release, b);
	if (ret)
		return ret;
	pigra_verbose(drm_info, drm, "pigra-drm: bind#%u state allocated\n",
		      b->seq);

	/*
	 * Firmware display handoff, vc4_drv.c:390-416. Until the
	 * NOTIFY_DISPLAY_DONE call the VideoCore firmware believes that it owns
	 * the display and runs its own services on the HVS, PV and HDMI this
	 * driver programs. As upstream, a failed call only warns: an old
	 * firmware without the tag must not break the bind.
	 */
	{
		struct device_node *fw_node = rpi_firmware_find_node();
		struct rpi_firmware *fw =
			fw_node ? rpi_firmware_get(fw_node) : NULL;

		of_node_put(fw_node);
		/*
		 * vc4_drv.c:390-399: a firmware node whose firmware is not
		 * bound yet defers the bind. dev_err_probe records the reason
		 * and prints nothing for a deferral; the Rust caller adds no
		 * line for -EPROBE_DEFER (driver.rs).
		 */
		if (fw_node && !fw)
			return dev_err_probe(drm->dev, -EPROBE_DEFER,
					     "pigra-drm: raspberrypi firmware not bound yet\n");
		/*
		 * A failed aperture takeover fails the bind, after the firmware
		 * reference is put, as vc4_drv.c:401-406. vc4 prints nothing
		 * here; the line is ours (deviation DEV-112). The name is the
		 * DRM driver's, as vc4's `driver->name` (:401).
		 */
		ret = aperture_remove_all_conflicting_devices(drm->driver->name);
		if (ret) {
			if (fw)
				rpi_firmware_put(fw);
			drm_err(drm, "aperture takeover failed: %d\n", ret);
			return ret;
		}
		if (fw) {
			ret = rpi_firmware_property(fw,
					RPI_FIRMWARE_NOTIFY_DISPLAY_DONE,
					NULL, 0);
			if (ret)
				drm_warn(drm,
					 "Couldn't stop firmware display driver: %d\n",
					 ret);
			else
				pigra_verbose(drm_info, drm,
					      "firmware display handoff complete (NOTIFY_DISPLAY_DONE)\n");
			/*
			 * HDMI 2.0 and 4096x2160 limits for
			 * pigra_hdmi_tmds_char_rate_valid, from the core-clock
			 * ceiling as in vc4_hvs_bind (vc4_hvs.c:2739-2746).
			 * A mailbox query that changes nothing.
			 */
			{
				unsigned int core_max =
					rpi_firmware_clk_get_max_rate(fw,
						RPI_FIRMWARE_CORE_CLK_ID);

				b->enable_hdmi_20 =
					core_max >= PIGRA_HDMI_20_MIN_CORE_RATE;
				b->enable_4096by2160 =
					core_max >= PIGRA_HDMI_4096_MIN_CORE_RATE;
				pigra_verbose(drm_info, drm,
					      "core clk max %u Hz: hdmi_20=%d 4096x2160=%d\n",
					      core_max, b->enable_hdmi_20,
					      b->enable_4096by2160);
			}
			rpi_firmware_put(fw);
		} else {
			/* vc4_drv.c:390-399 goes on without the node, but the HVS
			 * bind then fails (vc4_hvs.c:2730-2732), without a line. */
			drm_err(drm, "rpi firmware node not found\n");
			return -EINVAL;
		}
	}

	/*
	 * Lifetime of ms. Invariant: every drmm allocation that embeds a mode
	 * object is registered before drmm_mode_config_init. drmm releases
	 * newest first (list_add at the head, drm_managed.c:123, forward walk
	 * :65-81), and drm_mode_config_init_release calls
	 * drm_mode_config_cleanup (drm_mode_config.c:603-606, registered at
	 * drm_mode_config.c:694), which walks the encoders, planes and CRTCs
	 * (drm_mode_config.c:727, :760, :764). ms embeds both simple pipes, the
	 * overlay and cursor planes and both connectors, and the pipe and plane
	 * objects are not drmm-managed (drm_simple_kms_helper.c:331, :340;
	 * drm_universal_plane_init below). Allocated after the mode_config init,
	 * ms would be freed before that cleanup walks it.
	 */
	ms = drmm_kzalloc(drm, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;
	ms->bind = b;

	/*
	 * Publish this bind now, before anything below can call back into a
	 * shim: the CEC helper calls .init during registration, and it finds its
	 * state through the current bind (pigra_hdmi_cec_of). From here on
	 * nothing reads a previous device's ms that something held past its
	 * unbind. The release store orders ms->bind and b's fields before the
	 * pointer. That previous device is released concurrently with this bind
	 * or long after it, so its drmm action clears the pointer only while it
	 * still names that device's ms (pigra_drm_ms_singleton_drmm_cb).
	 * Registered right after drmm_kzalloc(ms), so drm_managed_release
	 * (reverse order, drm_managed.c:70) clears the pointer before ms is
	 * freed and after every action registered below. Every reader checks it
	 * for NULL.
	 */
	smp_store_release(&pigra_drm_ms_singleton, ms);
	ret = drmm_add_action_or_reset(drm, pigra_drm_ms_singleton_drmm_cb,
				       ms);
	if (ret)
		return ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	/* mode_config bounds, set before any object init */
	drm->mode_config.min_width  = 0;
	drm->mode_config.min_height = 0;
	/*
	 * vc4_kms.c:1230-1232: 8192 x 8192 for VC4_GEN_6_C/D (BCM2712), so one
	 * framebuffer can span both 4K outputs. A plane source beyond a dlist
	 * field (13-bit POS2 = 8192 fetched pixels, 17-bit PTR2 pitch) is
	 * refused by the mirror's set_field where upstream WARNs
	 * (VC4_SET_FIELD, vc4_regs.h:14-18).
	 */
	drm->mode_config.max_width  = 8192;
	drm->mode_config.max_height = 8192;
	drm->mode_config.funcs      = &pigra_mode_config_funcs;
	/*
	 * vc4_kms.c:1243: the depth hint for fbdev and dumb buffers,
	 * DRM_CAP_DUMB_PREFERRED_DEPTH = 24 (drm_ioctl.c:269-270).
	 */
	drm->mode_config.preferred_depth = 24;
#if PIGRA_ATOMIC_COMMIT_TAIL_VC4_FORM
	/* vc4_kms.c:1242; see PIGRA_ATOMIC_COMMIT_TAIL_VC4_FORM. */
	drm->mode_config.helper_private = &pigra_mode_config_helpers;
#endif

	/*
	 * vc4_kms.c:1244, every generation: DRM_CAP_ASYNC_PAGE_FLIP and, with
	 * DRIVER_ATOMIC, DRM_CAP_ATOMIC_ASYNC_PAGE_FLIP read 1
	 * (drm_ioctl.c:275-276, :303-305), and DRM_MODE_PAGE_FLIP_ASYNC passes
	 * the legacy and atomic ioctls (drm_plane.c:1406,
	 * drm_atomic_uapi.c:1695-1702). The legacy flip lands in
	 * pigra_crtc_page_flip (patched into pigra_crtc_funcs below); the design
	 * is described above struct pigra_async_flip.
	 */
	drm->mode_config.async_page_flip = true;

	/*
	 * Resolve the DDC i2c_adapter through the HDMI0 DT node; the HVS node
	 * this driver binds to has no `ddc` property. A missing phandle fails
	 * the probe with -ENODEV and an unbound adapter defers it with
	 * -EPROBE_DEFER, as vc4_hdmi_bind (vc4_hdmi.c:3308-3319); a missing
	 * HDMI node leaves the connector without DDC (deviation DEV-100).
	 */
	/*
	 * Each adapter's put action is added right after its lookup, and the
	 * `_or_reset` form owns the put on failure: it has then already run
	 * pigra_drm_put_ddc{,1}, which puts and clears the pointer. ddc1 is
	 * resolved only after ddc's action is registered, so no error return
	 * below leaves a reference without an owner.
	 */
	ms->ddc  = pigra_drm_resolve_ddc(drm, PIGRA_DRM_HDMI_COMPATIBLE_INST0);
	if (IS_ERR(ms->ddc)) {
		ret = PTR_ERR(ms->ddc);
		ms->ddc = NULL;
		return ret;
	}
	if (ms->ddc) {
		ret = drmm_add_action_or_reset(drm, pigra_drm_put_ddc, ms);
		if (ret)
			return ret;
	}
	/* The same for HDMI1, with the same failures (vc4 binds each HDMI the
	 * same way). */
	ms->ddc1 = pigra_drm_resolve_ddc(drm, PIGRA_DRM_HDMI_COMPATIBLE_INST1);
	if (IS_ERR(ms->ddc1)) {
		ret = PTR_ERR(ms->ddc1);
		ms->ddc1 = NULL;
		return ret;
	}
	if (ms->ddc1) {
		ret = drmm_add_action_or_reset(drm, pigra_drm_put_ddc1, ms);
		if (ret)
			return ret;
	}

	/*
	 * The connector is a DRM HDMI connector, as in vc4_hdmi_connector_init
	 * (vc4_hdmi.c:553-562). `ddc` may be NULL: drmm_connector_init accepts
	 * it and the connector then has no EDID. This attaches `max bpc` (8..12)
	 * and HDR_OUTPUT_METADATA (drm_connector.c:834-838) and installs
	 * pigra_hdmi_connector_funcs.
	 */
	ret = pigra_drm_hdmi_connector_init(drm, &ms->connector,
					    &pigra_connector_funcs, ms->ddc);
	if (ret)
		return ret;

	/*
	 * vc4_hdmi_connector_init sets these poll flags (vc4_hdmi.c:593-594);
	 * hotplug_init replaces them with POLL_HPD once the hpd-connected and
	 * hpd-removed IRQs are requested (:2510), and the 10 s output poll no
	 * longer runs for the connector.
	 */
	ms->connector.polled = DRM_CONNECTOR_POLL_CONNECT |
			       DRM_CONNECTOR_POLL_DISCONNECT;
	ret = pigra_drm_hdmi_hotplug_init(drm, b, /*instance=*/0,
					  &ms->connector,
					  PIGRA_DRM_HDMI_COMPATIBLE_INST0);
	if (ret)
		return ret;
	/* vc4_hdmi_bind :3375, right after hotplug_init (:3371). */
	ret = pigra_drm_hdmi_cec_register(drm, &b->cec[0], /*instance=*/0,
					  &ms->connector,
					  PIGRA_DRM_HDMI_COMPATIBLE_INST0);
	if (ret)
		return ret;
	/* vc4_hdmi_audio_init (vc4_hdmi.c:2325-2465), after the connector so
	 * that its drmm release runs before the connector's. */
	ret = pigra_drm_hdmi_audio_init(drm, &b->audio[0], /*instance=*/0,
					&ms->connector,
					PIGRA_DRM_HDMI_COMPATIBLE_INST0);
	if (ret)
		return ret;

	/* simple display pipe: plane + CRTC + encoder in one call */
	ret = drm_simple_display_pipe_init(drm, &ms->pipe, &pigra_pipe_funcs,
					   pigra_plane_formats,
					   ARRAY_SIZE(pigra_plane_formats),
					   pigra_plane_modifiers,
					   &ms->connector);
	if (ret)
		return ret;

	/*
	 * drm_simple_display_pipe_init registers the plane with
	 * possible_crtcs = 0 (drm_simple_kms_helper.c:331), before the CRTC and
	 * its mask exist. Userspace would then find no usable plane, so the mask
	 * is set here.
	 */
	ms->pipe.plane.possible_crtcs = drm_crtc_mask(&ms->pipe.crtc);
	/* It also registers the encoder as DRM_MODE_ENCODER_NONE
	 * (drm_simple_kms_helper.c:346-347). Nothing reads the type before
	 * drm_dev_register; vc4's is TMDS (vc4_hdmi.c:3358-3361). */
	ms->pipe.encoder.encoder_type = DRM_MODE_ENCODER_TMDS;
	/* InfoFrame write on enable (pigra_encoder_atomic_enable). */
	drm_encoder_helper_add(&ms->pipe.encoder, &pigra_encoder_helper_funcs);

	/* __vc4_crtc_init (vc4_crtc.c:1453): BACKGROUND_COLOR on every CRTC. The
	 * core creates the property (drm_mode_config.c:573-577); the state
	 * default, opaque black, is set by __drm_atomic_helper_crtc_state_init
	 * (drm_atomic_state_helper.c:78, through pigra_crtc_create_state) and is
	 * the attach default too (drm_blend.c:689-694). */
	drm_crtc_attach_background_color_property(&ms->pipe.crtc);
	pigra_crtc_enable_color_mgmt(&ms->pipe.crtc, gamma_size);

	/*
	 * vc4_plane_init's property block, on the primary as on every plane
	 * (vc4_plane.c:2885-2910), and the primary's immutable zpos 0
	 * (:2912-2913).
	 */
	ret = pigra_plane_create_vc4_properties(&ms->pipe.plane);
	if (ret)
		return ret;
	drm_plane_create_zpos_immutable_property(&ms->pipe.plane, 0);

	/*
	 * The second display: connector1 and pipe1 with the same funcs and
	 * helper vtables as the first. The hooks find their instance with
	 * pigra_connector_instance and pigra_pipe_instance.
	 */
	ret = pigra_drm_hdmi_connector_init(drm, &ms->connector1,
					    &pigra_connector_funcs, ms->ddc1);
	if (ret)
		return ret;

	/*
	 * deviation DEV-73: `video=HDMI-A-<n>:…e` forces a connector on without
	 * a detect. On a head without an HDMI device the console would then put
	 * both heads into one commit, which pigra_encoder_atomic_check refuses,
	 * and the live head would stay dark. vc4 has no such connector and
	 * ignores the option.
	 */
	if (!pigra_hdmi_present(0))
		ms->connector.force = DRM_FORCE_OFF;
	if (!pigra_hdmi_present(1))
		ms->connector1.force = DRM_FORCE_OFF;

	/*
	 * SCDC scrambling: the retry work uses ctx->conn (inside `ms`) and its
	 * conn->ddc adapter. drmm actions run in reverse order of registration
	 * (list_add at drm_managed.c:123, forward walk in drm_managed_release
	 * :70), so the cancel has to be registered after everything it depends
	 * on (the `ms` allocation, both DDC puts and both
	 * drmm_connector_hdmi_ini2 cleanups) to run before any of them. Upstream
	 * has no drmm cancel: scrambling_work lives inside the drmm_kzalloc'd
	 * vc4_hdmi (vc4_hdmi.c:3273, :3282) and is stopped by
	 * vc4_hdmi_disable_scrambling (:857) when unbind's
	 * drm_atomic_helper_shutdown disables the encoder. The cancel here is
	 * the backstop. The works live in this bind's b->scrambling, so it
	 * touches no other bind's works; they are initialised first
	 * (vc4_hdmi.c:3282), as the cancel assumes.
	 */
	pigra_drm_scrambling_bind(b, /*instance=*/0, &ms->connector);
	pigra_drm_scrambling_bind(b, /*instance=*/1, &ms->connector1);
	ret = drmm_add_action_or_reset(drm, pigra_drm_scrambling_drmm_cb,
				       b->scrambling);
	if (ret)
		return ret;

	/* connector1: the same poll-then-HPD sequence as connector
	 * (vc4_hdmi.c:593-594, :2510). */
	ms->connector1.polled = DRM_CONNECTOR_POLL_CONNECT |
				DRM_CONNECTOR_POLL_DISCONNECT;
	ret = pigra_drm_hdmi_hotplug_init(drm, b, /*instance=*/1,
					  &ms->connector1,
					  PIGRA_DRM_HDMI_COMPATIBLE_INST1);
	if (ret)
		return ret;
	/* CEC, then audio, as for instance 0 (vc4_hdmi.c:3375, :3379). */
	ret = pigra_drm_hdmi_cec_register(drm, &b->cec[1], /*instance=*/1,
					  &ms->connector1,
					  PIGRA_DRM_HDMI_COMPATIBLE_INST1);
	if (ret)
		return ret;
	ret = pigra_drm_hdmi_audio_init(drm, &b->audio[1], /*instance=*/1,
					&ms->connector1,
					PIGRA_DRM_HDMI_COMPATIBLE_INST1);
	if (ret)
		return ret;

	ret = drm_simple_display_pipe_init(drm, &ms->pipe1, &pigra_pipe_funcs,
					   pigra_plane_formats,
					   ARRAY_SIZE(pigra_plane_formats),
					   pigra_plane_modifiers,
					   &ms->connector1);
	if (ret)
		return ret;
	ms->pipe1.plane.possible_crtcs = drm_crtc_mask(&ms->pipe1.crtc);
	ms->pipe1.encoder.encoder_type = DRM_MODE_ENCODER_TMDS;
	drm_encoder_helper_add(&ms->pipe1.encoder, &pigra_encoder_helper_funcs);
	/* vc4_crtc.c:1453, as for the first CRTC. */
	drm_crtc_attach_background_color_property(&ms->pipe1.crtc);
	pigra_crtc_enable_color_mgmt(&ms->pipe1.crtc, gamma_size);
	/* pipe's property set and immutable zpos 0 (vc4_plane.c:2885-2913, for
	 * every primary). */
	ret = pigra_plane_create_vc4_properties(&ms->pipe1.plane);
	if (ret)
		return ret;
	drm_plane_create_zpos_immutable_property(&ms->pipe1.plane, 0);

	/*
	 * vc4_plane_create_additional_planes (vc4_plane.c:2921-2998), after every
	 * CRTC exists with its primary (vc4_crtc.c:1507): first
	 * PIGRA_NUM_OVERLAY_PLANES overlays whose possible_crtcs is every CRTC
	 * (the non-TXP mask, vc4_plane.c:2938-2939; there is no transposer here
	 * and so no TXP-only overlays, :2965-2978) and whose zpos is mutable
	 * (i + 1, 1, VC4_NUM_OVERLAY_PLANES + 1) (:2961-2962); then one cursor
	 * per CRTC, zpos (17, 1, 17), last, so that the plane-ID fallback puts it
	 * on top (:2980-2995). The plane indices are: primaries 0-1, overlays
	 * 2-17, cursors 18-19 (PIGRA_NUM_PLANE_OBJS). A plane whose init fails is
	 * skipped (:2955-2956, :2987) and the later ones move down by one index;
	 * the line is ours.
	 */
	{
		const u32 all_crtcs = drm_crtc_mask(&ms->pipe.crtc) |
				      drm_crtc_mask(&ms->pipe1.crtc);
		struct drm_crtc *crtcs[PIGRA_NUM_HVS_CHANNELS] = {
			&ms->pipe.crtc, &ms->pipe1.crtc,
		};
		unsigned int i;

		/* vc4_crtc.c:1457-1460. */
		for (i = 0; i < PIGRA_NUM_HVS_CHANNELS; i++) {
			struct pigra_async_queue *q = &b->async[i];

			q->crtc = crtcs[i];
			spin_lock_init(&q->lock);
			INIT_LIST_HEAD(&q->armed);
			q->wq = drmm_alloc_ordered_workqueue(drm, "%s-async-flip",
							     0, crtcs[i]->name);
			if (IS_ERR(q->wq))
				return PTR_ERR(q->wq);
		}

		for (i = 0; i < PIGRA_NUM_OVERLAY_PLANES; i++) {
			struct drm_plane *p = &ms->overlays[i];

			ret = drm_universal_plane_init(drm, p, all_crtcs,
						       &pigra_plane_funcs,
						       pigra_plane_formats,
						       ARRAY_SIZE(pigra_plane_formats),
						       pigra_plane_modifiers,
						       DRM_PLANE_TYPE_OVERLAY, NULL);
			if (ret) {
				drm_err(drm, "overlay plane %u skipped: %d\n",
					i, ret);
				continue;
			}
			drm_plane_helper_add(p, &pigra_overlay_helper_funcs);
			ret = pigra_plane_create_vc4_properties(p);
			if (ret)
				return ret;
			ret = drm_plane_create_zpos_property(p, i + 1, 1,
							     PIGRA_NUM_OVERLAY_PLANES + 1);
			if (ret)
				return ret;
		}

		for (i = 0; i < PIGRA_NUM_HVS_CHANNELS; i++) {
			struct drm_plane *p = &ms->cursors[i];

			ret = drm_universal_plane_init(drm, p,
						       drm_crtc_mask(crtcs[i]),
						       &pigra_plane_funcs,
						       pigra_plane_formats,
						       ARRAY_SIZE(pigra_plane_formats),
						       pigra_plane_modifiers,
						       DRM_PLANE_TYPE_CURSOR, NULL);
			if (ret) {
				drm_err(drm, "cursor plane of %s skipped: %d\n",
					crtcs[i]->name, ret);
				continue;
			}
			drm_plane_helper_add(p, &pigra_overlay_helper_funcs);
			ret = pigra_plane_create_vc4_properties(p);
			if (ret)
				return ret;
			ret = drm_plane_create_zpos_property(p,
							     PIGRA_NUM_OVERLAY_PLANES + 1,
							     1,
							     PIGRA_NUM_OVERLAY_PLANES + 1);
			if (ret)
				return ret;
			/*
			 * Route the legacy DRM_IOCTL_MODE_CURSOR{,2} ioctls to
			 * this plane (drm_mode_cursor_universal,
			 * drm_plane.c:1185-1191, uses crtc->cursor), as
			 * vc4_plane.c:2988.
			 */
			crtcs[i]->cursor = p;
		}
	}

	/*
	 * The desc's plane_idx indexes the Rust side's per-plane records, which
	 * are sized PIGRA_NUM_PLANE_OBJS.
	 */
	if (drm->mode_config.num_total_plane > PIGRA_NUM_PLANE_OBJS) {
		drm_err(drm, "pigra-drm: %d planes registered, PIGRA_NUM_PLANE_OBJS is %d\n",
			drm->mode_config.num_total_plane, PIGRA_NUM_PLANE_OBJS);
		return -EINVAL;
	}

	/*
	 * vc4_kms.c:1245: sort each CRTC's planes by (zpos, plane id) into a
	 * dense normalized_zpos before the plane checks
	 * (drm_atomic_helper.c:1127-1131); pigra_crtc_atomic_flush composes in
	 * that order.
	 */
	drm->mode_config.normalize_zpos = true;

	/* Vblank tracking for the two CRTCs, before drm_dev_register, as
	 * vc4_kms_load (vc4_kms.c:1221-1228): vblank_disable_immediate is set
	 * before drm_vblank_init, and a failure fails the bind. Without vblank
	 * drm_mode_config_reset could not record "vblank off", every
	 * drm_crtc_vblank_get would fail and every flip event would be sent at
	 * once.
	 */
	drm->vblank_disable_immediate = true;
	ret = drm_vblank_init(drm, 2);
	if (ret < 0) {
		dev_err(drm->dev, "failed to initialize vblank\n");
		return ret;
	}

	/*
	 * Copy and patch drm_crtc_funcs for both CRTCs.
	 * drm_simple_display_pipe_init points crtc->funcs at
	 * drm_simple_kms_crtc_funcs, which is static and not exported
	 * (drm_simple_kms_helper.c:139-148, :341), so it is copied once into
	 * pigra_crtc_funcs, .atomic_create_state, .get_vblank_timestamp and
	 * .page_flip are replaced (vc4_crtc.c:1188, :1193, :1184), and both
	 * CRTCs are pointed at the copy.
	 *
	 * This must come before drm_mode_config_reset below, which builds each
	 * CRTC's initial state with crtc->funcs->atomic_create_state
	 * (drm_mode_config.c:307-310, :220). Unpatched, that is simple-kms's bare
	 * drm_crtc_state, which pigra_pipe_destroy_crtc_state would read past
	 * its end (pigra_crtc_create_state). It also comes before
	 * drm_dev_register, so no userspace can call into the CRTC yet.
	 */
	if (ms->pipe.crtc.funcs) {
		pigra_crtc_funcs = *ms->pipe.crtc.funcs;
		pigra_crtc_funcs.atomic_create_state = pigra_crtc_create_state;
#if !PIGRA_ABLATE_SCANOUT_TS
		pigra_crtc_funcs.get_vblank_timestamp =
			drm_crtc_vblank_helper_get_vblank_timestamp;
		pigra_verbose(pr_info,
			      "pigra-drm: get_vblank_timestamp installed on both pipes\n");
#endif
		/* vc4_crtc.c:1184. */
		pigra_crtc_funcs.page_flip = pigra_crtc_page_flip;
		ms->pipe.crtc.funcs = &pigra_crtc_funcs;
		ms->pipe1.crtc.funcs = &pigra_crtc_funcs;
	} else {
		pr_err("pigra-drm: crtc.funcs missing — get_vblank_timestamp cannot be installed\n");
		return -ENODEV;
	}

	/*
	 * Reset after drm_vblank_init, the order of vc4_kms_load
	 * (vc4_kms.c:1224, :1259). The core records "vblank off" with
	 * drm_crtc_vblank_reset right after a CRTC's atomic_create_state, and
	 * only when drm_dev_has_vblank() (drm_mode_config.c:224-225). In the
	 * other order a CRTC that is not lit at bind would keep inmodeset = 0,
	 * so a client's CRTC_GET_SEQUENCE could enable its vblank IRQ and read
	 * an all-zero mode: a WARN at drm_vblank.c:762. With inmodeset = 1,
	 * drm_vblank_get returns -EINVAL (drm_vblank.c:1243-1246) until
	 * pigra_pipe_enable's drm_crtc_vblank_on.
	 */
	drm_mode_config_reset(drm);
	ret = pigra_check_initial_states(drm);
	if (ret)
		return ret;

#if PIGRA_PRIMARY_PLANE_VC4_CLIP_ENVELOPE
	/*
	 * Give both primaries vc4's clipping rules.
	 * drm_simple_display_pipe_init points plane->helper_private at
	 * drm_simple_kms_plane_helper_funcs (drm_simple_kms_helper.c:254-261),
	 * whose callbacks are static in that file. So the table is copied once
	 * into writable static storage, .atomic_check is replaced, and both
	 * planes are pointed at the copy; every other callback stays the same.
	 * One copy serves both pipes: the source table is the same, and
	 * pigra_primary_atomic_check needs no pipe identity.
	 *
	 * This must run after both drm_simple_display_pipe_init calls and before
	 * drm_dev_register, so that no atomic check of userspace sees the
	 * unpatched table.
	 */
	if (ms->pipe.plane.helper_private) {
		pigra_primary_helper_funcs = *ms->pipe.plane.helper_private;
		pigra_primary_helper_funcs.atomic_check = pigra_primary_atomic_check;
		drm_plane_helper_add(&ms->pipe.plane, &pigra_primary_helper_funcs);
		drm_plane_helper_add(&ms->pipe1.plane, &pigra_primary_helper_funcs);
		pigra_verbose(pr_info,
			      "pigra-drm: primary atomic_check = vc4 envelope (1, INT_MAX, can_position, can_update_disabled) on both pipes\n");
	} else {
		/*
		 * Without the copy the primaries would keep the simple-kms
		 * check, which allocates no LBM, UPM or dlist space for them:
		 * fail the bind.
		 */
		pr_err("pigra-drm: primary plane.helper_private missing — vc4 clip envelope cannot be installed\n");
		return -ENODEV;
	}
#endif /* PIGRA_PRIMARY_PLANE_VC4_CLIP_ENVELOPE */

	/*
	 * The primaries' format_mod_supported becomes every other plane's
	 * (pigra_primary_funcs), then their IN_FORMATS blob is rebuilt from it.
	 * Placed like the helper copy above: after both
	 * drm_simple_display_pipe_init calls, before drm_dev_register.
	 */
	pigra_primary_funcs = *ms->pipe.plane.funcs;
	pigra_primary_funcs.format_mod_supported = pigra_format_mod_supported;
	ms->pipe.plane.funcs = &pigra_primary_funcs;
	ms->pipe1.plane.funcs = &pigra_primary_funcs;
	ret = pigra_plane_rebuild_in_formats(&ms->pipe.plane);
	if (ret)
		return ret;
	ret = pigra_plane_rebuild_in_formats(&ms->pipe1.plane);
	if (ret)
		return ret;

	/* Copy the CRTC helper vtable drm_simple_display_pipe_init installed and
	 * replace .atomic_check, .atomic_flush and .get_scanout_position. The
	 * copy is static, so helper_private stays valid for the module's
	 * lifetime.
	 *
	 * drm_simple_display_pipe_init installs the same table on both CRTCs, so
	 * one patched copy is enough; pigra_crtc_atomic_flush finds the CRTC with
	 * pigra_crtc_instance.
	 */
	if (ms->pipe.crtc.helper_private) {
		pigra_crtc_helper_funcs = *ms->pipe.crtc.helper_private;
		pigra_crtc_helper_funcs.atomic_check = pigra_relaxed_crtc_atomic_check;
		/*
		 * .atomic_flush composes all planes of the CRTC in z-order and
		 * takes the vblank event. It has to be the CRTC's hook: a
		 * commit that changes only an overlay never calls the primary's
		 * update hook but still needs a new dlist and its event.
		 */
		pigra_crtc_helper_funcs.atomic_flush = pigra_crtc_atomic_flush;
		/*
		 * The DRM core calls get_scanout_position from
		 * drm_crtc_vblank_helper_get_vblank_timestamp (installed in
		 * pigra_crtc_funcs above) to timestamp the vblank from the scan
		 * position instead of the IRQ's arrival time (vc4_crtc.c:1204).
		 */
#if !PIGRA_ABLATE_SCANOUT_TS
		pigra_crtc_helper_funcs.get_scanout_position =
			pigra_crtc_get_scanout_position;
#endif
		drm_crtc_helper_add(&ms->pipe.crtc, &pigra_crtc_helper_funcs);
		drm_crtc_helper_add(&ms->pipe1.crtc, &pigra_crtc_helper_funcs);
		pigra_verbose(pr_info,
			      "pigra-drm: crtc.atomic_check relaxed (GBM/RmFB-safe) + crtc.atomic_flush + get_scanout_position installed on both pipes\n");
	} else {
		/*
		 * .atomic_flush is the only path that uploads a dlist, so
		 * without the copy nothing would ever be composed: fatal.
		 */
		pr_err("pigra-drm: crtc.helper_private missing — atomic_flush cannot be installed\n");
		return -ENODEV;
	}



	/* Publish each pipe's drm_crtc per instance, so that the PV IRQ handlers
	 * can call drm_crtc_handle_vblank without going through devres.
	 */
	pigra_drm_set_crtc_ptr(&ms->pipe.crtc,  /*instance=*/0);
	pigra_drm_set_crtc_ptr(&ms->pipe1.crtc, /*instance=*/1);

	/*
	 * The output poll worker, which calls the detect hook of connectors that
	 * have .polled bits other than POLL_HPD. The drmm_ form
	 * (drm_probe_helper.c:992-1001), as vc4_kms.c:1261, registers
	 * drm_kms_helper_poll_fini (:966-974) as a drmm action, so
	 * output_poll_work is cancelled at drm release, after drm_dev_unregister
	 * and before any connector or ms is freed.
	 */
	drmm_kms_helper_poll_init(drm);

	/*
	 * Request the EOF IRQ lines of both HVS channels, for the CTRL1.BGENB
	 * update at the end of each frame and the sweep of the stale dlists
	 * (pigra_drm_hvs_eof_irq_ch).
	 */
	return pigra_drm_hvs_eof_request_all(drm, b);
}
