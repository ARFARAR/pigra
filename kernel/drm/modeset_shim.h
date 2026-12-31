/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_DRM_MODESET_SHIM_H
#define PIGRA_DRM_MODESET_SHIM_H

#include <linux/types.h>

struct drm_device;

/*
 * pigra_drm_modeset_init - Create the KMS objects on @drm: two display pipes
 * (drm_simple_display_pipe_init), the overlay and cursor planes, and an HDMI-A
 * connector per pipe (modes from the sink's EDID over DDC, the probe helper's
 * no-EDID set without one).
 *
 * @gamma_size is the gamma table length of every CRTC, 0 for an HVS without a
 * display gamma block (pigra_hvs::colour::gamma_size).
 *
 * Returns 0 on success, negative errno on failure.
 */
int pigra_drm_modeset_init(struct drm_device *drm, u32 gamma_size);

/*
 * Start the in-kernel DRM clients (fbdev/fbcon) on @drm. Call once, right after
 * drm_dev_register(), as vc4_drm_bind does (vc4_drv.c:441-445). Void, like
 * drm_client_setup itself.
 */
void pigra_drm_client_setup(struct drm_device *drm);

struct dma_buf_attachment;
struct drm_gem_object;
struct sg_table;

/*
 * drm_driver.gem_prime_import_sg_table: drm_gem_dma_prime_import_sg_table,
 * except that a buffer the DMA layer bounced through swiotlb is refused with
 * -EINVAL: the display would scan out the bounce copy, which later writes to
 * the buffer do not reach.
 */
struct drm_gem_object *
pigra_prime_import_sg_table(struct drm_device *dev,
			    struct dma_buf_attachment *attach,
			    struct sg_table *sgt);

struct device;

/*
 * Install the counterpart of vc4's platform .shutdown (vc4_drv.c:505-508, :539)
 * on @dev's bound platform_driver. Call from probe after
 * pigra_drm_modeset_init. Returns 0, or -EINVAL if @dev has no driver.
 */
int pigra_drm_install_shutdown(struct device *dev);

struct file;

/*
 * fops.unlocked_ioctl of the pigra_drm card: drm_ioctl inside a
 * drm_dev_enter/drm_dev_exit section, -ENODEV once the device is unplugged
 * (teardown's first step, PigraDrmDev::unplug). The count of such refusals
 * since module load is pigra_drm_ioctl_after_unplug_count(). The core syncobj
 * ioctls leave the section before the call, since they may wait on userspace
 * (../common/ioctl_gate.h).
 */
long pigra_drm_ioctl(struct file *filp, unsigned int cmd, unsigned long arg);
#ifdef CONFIG_COMPAT
/* fops.compat_ioctl: drm_compat_ioctl, same section and count. */
long pigra_drm_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg);
#endif
u32 pigra_drm_ioctl_after_unplug_count(void);

/*
 * Hardware gate of the commit-path hooks (pipe enable/disable, vblank
 * enable/disable, CRTC atomic_flush). Revive with the probe's drm_device before
 * drm_dev_register; kill after drm_atomic_helper_shutdown and before any static
 * is nulled (it waits for hooks inside). Refusals since module load:
 * pigra_drm_hook_after_teardown_count().
 */
void pigra_drm_hw_revive(struct drm_device *dev);
void pigra_drm_hw_kill(void);
u32 pigra_drm_hook_after_teardown_count(void);

/*
 * Free both HDMI instances' HPD IRQs now (free_irq waits for a running thread).
 * Idempotent: a freed line reads 0 and the drmm release
 * pigra_drm_hdmi_hpd_release then skips it. Call before any HDMI bank the
 * thread's .detect_ctx can read is unmapped.
 */
void pigra_drm_hdmi_hpd_free_all(void);

/*
 * vc4_hdmi_enable_scrambling (called at vc4_hdmi.c:1568) for HDMI `instance`
 * of the current bind; called from mode_configure.rs just before the PHY init,
 * with a runtime-PM reference held. Reads the TMDS rate pigra_pipe_enable
 * saved for the mode being programmed; a no-op when the mode or the sink needs
 * no scrambling, `instance` is out of range or there is no bind. May sleep.
 */
void pigra_drm_hdmi_enable_scrambling(u32 instance);

/*
 * vc4_hdmi_disable_scrambling (called at vc4_hdmi.c:957) for HDMI `instance` of
 * the current bind; called from mode_configure.rs hdmi_post_crtc_powerdown,
 * after the PHY disable (the CRTC disable, and the boot-time disable when the PV
 * was live at probe), both with a runtime-PM reference held and @source_reg
 * true; and from crtc_disable_bailout with none held. There @source_reg is false
 * and only the sink half (SCDC over DDC) runs, not the SCRAMBLER_CTL write. May
 * sleep. Out-of-range `instance` or no bind is a no-op.
 */
void pigra_drm_hdmi_disable_scrambling(u32 instance, bool source_reg);

/*
 * pigra_drm_hdmi_output_config - copy out the HDMI connector state that
 * `pigra_pipe_enable` snapshotted for @instance just before it called
 * `pigra_drm_configure_mode` (mode_configure.rs). Implemented in modeset_shim.c,
 * called from Rust. Values are raw DRM ones: @output_bpc 8/10/12,
 * @output_format `enum drm_output_color_format`
 * (include/drm/drm_connector.h:625), @colorspace `enum drm_colorspace` (:579),
 * @tmds_char_rate in Hz. Mirrors the conn_state reads of
 * vc4_hdmi_encoder_atomic_mode_set (vc4_hdmi.c:1719-1720), pre_crtc_configure
 * (vc4_hdmi.c:1493) and vc5_hdmi_csc_setup (vc4_hdmi.c:1212, :1227-1235).
 * @is_hdmi is the sink's EDID-parsed `connector->display_info.is_hdmi` at the
 * same snapshot, read upstream as `display->is_hdmi` (vc4_hdmi.c:1639, :1667,
 * :1691). Returns 0, -EINVAL (@instance out of range or a NULL out-pointer) or
 * -ENODEV (no configuration computed for @instance).
 */
int pigra_drm_hdmi_output_config(u32 instance, u32 *output_bpc,
				 u32 *output_format, u32 *colorspace,
				 bool *is_limited_range, u64 *tmds_char_rate,
				 bool *is_hdmi);

/*
 * InfoFrame packet-RAM backends (Rust, mode_configure.rs), called from the
 * drm_connector_hdmi_funcs thunks in modeset_shim.c, i.e. from
 * drm_atomic_helper_connector_hdmi_update_infoframes.
 *
 * pigra_drm_hdmi_write_infoframe - mirror of vc4_hdmi_write_infoframe
 * (vc4_hdmi.c:660-740): stop the slot, copy @len bytes of the packed frame
 * @buf into packet RAM, re-enable the slot. @type is the HDMI InfoFrame type
 * byte (`enum hdmi_infoframe_type`, include/linux/hdmi.h:57-63).
 *
 * pigra_drm_hdmi_clear_infoframe - mirror of vc4_hdmi_clear_infoframe
 * (vc4_hdmi.c:636-658): stop the slot and wait for it to go idle.
 *
 * Both return 0 or a negative errno: -EINVAL (@instance/@type out of range,
 * NULL @buf), -ENODEV (HDMI core or packet-RAM bank not mapped), -ENOMEM (@len >
 * VC4_HDMI_PACKET_SIZE = 31, the addressable bytes of a packet slot, as
 * vc4_hdmi.c:683-685), -ETIMEDOUT (RAM_PACKET_STATUS wait, as wait_for() at
 * :628-629 and :732-733), -EIO (packet RAM disabled; upstream only WARN_ONCEs
 * there, :690-692).
 */
int pigra_drm_hdmi_write_infoframe(u32 instance, u8 type, const u8 *buf,
				   size_t len);
int pigra_drm_hdmi_clear_infoframe(u32 instance, u8 type);

struct mutex;

/*
 * The RAM_PACKET_CONFIG lock of HDMI @instance, for the modeset path's absolute
 * writes of that register (mode_configure.rs RamPacketLock; vc4 holds hw_lock
 * there, vc4_hdmi.c:904-914, :3183-3185, :3245-3247). It is the current bind's
 * connector->hdmi.infoframes.lock, which every read-modify-write of a slot bit
 * already runs under (deviation DEV-29).
 *
 * pigra_drm_hdmi_packet_lock - mutex_lock() that lock and return it; NULL, with
 * nothing locked, when @instance is out of range or no bind is current. May
 * sleep: process context only.
 * pigra_drm_hdmi_packet_unlock - unlock what pigra_drm_hdmi_packet_lock
 * returned, on the same task.
 */
struct mutex *pigra_drm_hdmi_packet_lock(u32 instance);
void pigra_drm_hdmi_packet_unlock(struct mutex *lock);

/*
 * Overlay planes of this device: vc4's VC4_NUM_OVERLAY_PLANES
 * (vc4_plane.c:2918), each with possible_crtcs = every CRTC
 * (vc4_plane.c:2950-2963). There is no TXP CRTC here, so the 32 TXP-only
 * overlays of :2965-2978 do not exist.
 */
#define PIGRA_NUM_OVERLAY_PLANES 16

/*
 * Upper bound of the desc array of one CRTC flush: the planes one CRTC can carry,
 * its primary, every overlay and its cursor (vc4_plane.c:2918-2995). Must equal
 * `PIGRA_MAX_PLANES_PER_CRTC` in plane_update.rs.
 */
#define PIGRA_MAX_PLANES_PER_CRTC 18

/*
 * Every drm_plane this driver registers: 2 primaries, 16 overlays, 2 cursors, in
 * vc4's creation order (primaries with their CRTCs, then the overlays, then one
 * cursor per CRTC: vc4_plane.c:2918-2995). The desc's `plane_idx`
 * (drm_plane_index) is below this. Must equal `PIGRA_NUM_PLANE_OBJS` in
 * plane_update.rs, whose LIVE_* arrays are indexed by plane_idx; checked at run
 * time in pigra_drm_modeset_init.
 */
#define PIGRA_NUM_PLANE_OBJS 20

/*
 * Hardware handles one plane state owns: the LBM handle and one UPM handle per
 * memory plane, 0 = none; the lbm_handle / upm_handle[] fields of struct
 * vc4_plane_state (vc4_drv.h:496-499), minus the 4th memory plane no format here
 * has. Each non-zero handle is one reference, taken by pigra_drm_plane_alloc /
 * pigra_drm_hw_get and dropped by pigra_drm_hw_put. 8 bytes, no padding
 * (compared with memcmp).
 */
struct pigra_hw_handles {
	__u16 lbm;
	__u16 upm[3];
};

/*
 * Byte size of `struct pigra_plane_desc`, mirrored by `#[repr(C)]
 * PigraPlaneDesc` in plane_update.rs. Checked by BUILD_BUG_ON in
 * pigra_drm_modeset_init and by a const assert on the Rust side: a layout change
 * must touch both files.
 */
#define PIGRA_PLANE_DESC_SIZEOF 144

/*
 * Dwords one plane's dlist can take, the buffer `compute_plane_dlist` writes
 * into. Must equal `DLIST_BUF_WORDS` in plane_update.rs.
 */
#define PIGRA_PLANE_DLIST_WORDS 64

/*
 * Byte size of `struct pigra_plane_words`, mirrored by `#[repr(C)]
 * PigraPlaneWords` in plane_update.rs: two u64, ten u32 and the dlist, no
 * padding. Checked as PIGRA_PLANE_DESC_SIZEOF.
 */
#define PIGRA_PLANE_WORDS_SIZEOF 312

/*
 * One plane state's dlist words and what the flush needs besides them: the
 * vc4_plane_state fields vc6_plane_mode_set fills at atomic_check
 * (vc4_drv.h:455-521: dlist[], dlist_count, pos0_offset, pos2_offset,
 * ptr0_offset[], needs_bg_fill, the load). Built by pigra_drm_plane_alloc at
 * check, copied by the flush (vc4_plane_write_dlist, vc4_plane.c:2503-2522),
 * rewritten in place only by the async paths, as vc4_plane_atomic_async_update
 * (:2587-2659) and vc4_plane_async_set_fb (:2534-2585) rewrite
 * vc4_state->dlist. Lives in struct pigra_plane_state.
 */
struct pigra_plane_words {
	__u64 hvs_px;		/* load: sum of crtc_h * crtc_w, vc4_plane.c:1075 */
	__u64 membus_bytes;	/* load: sum of src_w * src_h * vscale * cpp, :1072-1074 */
	__u32 seq;		/* number of the build that wrote them; 0 = none */
	__u32 count;		/* dwords in dlist[], with its END word */
	__u32 pos0;		/* pos0_offset */
	__u32 pos2;		/* pos2_offset */
	__u32 ptr0[3];		/* ptr0_offset[] per memory plane */
	__u32 hvs_load_shift;	/* vc4_plane.c:1047-1053 */
	__u32 needs_bg_fill;	/* the plane's half of needs_bg_fill */
	__u32 reserved;		/* 0; keeps dlist[] unpadded */
	__u32 dlist[PIGRA_PLANE_DLIST_WORDS];
};

/*
 * Per-plane descriptor collected at plane atomic_check and CRTC atomic_flush
 * time and passed to Rust (pigra_drm_plane_alloc / pigra_drm_flush_planes /
 * pigra_drm_async_{check,update}).
 *
 * paddrs[i] is `bo->dma_addr + fb->offsets[i]` only: the Rust mirror adds the
 * source-rect crop (`linear_plane_offset` / `sand_plane_offset`; upstream's
 * offsets[] in vc4_plane.c:2301). Callers must not use
 * drm_fb_dma_get_gem_addr(), which adds the crop already.
 *
 * src_{x,y,w,h} are 16.16 fixed point (drm_plane_state->src after
 * drm_atomic_helper_check_plane_state, vc4_plane.c:593-596). crtc_{x,y,w,h} are
 * integer pixels (dst rect). alpha_16 is the raw DRM plane alpha property
 * (0..DRM_BLEND_ALPHA_OPAQUE); the Rust side derives the 12-bit
 * SCALER5_CTL2_ALPHA field from it (`alpha >> 4`, vc4_plane.c:2273).
 * pixel_blend_mode, color_encoding and color_range carry the raw DRM enum values
 * (DRM_MODE_BLEND_*, DRM_COLOR_YCBCR_*).
 */
struct pigra_plane_desc {
	__u64 paddrs[3];     /* bo->dma_addr + fb->offsets[i] */
	__u64 modifier;      /* fb->modifier, raw            */
	__u32 pitches[3];    /* fb->pitches[i]               */
	__u32 fourcc;        /* fb->format->format           */
	__u32 src_x;
	__u32 src_y;
	__u32 src_w;
	__u32 src_h;
	__s32 crtc_x;
	__s32 crtc_y;
	__u32 crtc_w;
	__u32 crtc_h;
	__u32 alpha_16;
	__u32 pixel_blend_mode;
	__u32 color_encoding;
	__u32 color_range;
	/*
	 * drm_plane_index() of the plane this desc describes (<
	 * PIGRA_NUM_PLANE_OBJS). A plane has no channel of its own: the
	 * channel is the flushing CRTC's.
	 */
	__u32 plane_idx;
	/*
	 * drm_plane_state.normalized_zpos (order: drm_blend.c:485-494); the
	 * flush slice is in strictly increasing order of it (vc4_hvs.c:1835-1862).
	 */
	__u32 normalized_zpos;
	/*
	 * Raw plane properties, fields of struct drm_plane_state
	 * (include/drm/drm_plane.h):
	 *   rotation        - :148, bitmask DRM_MODE_ROTATE_0/180 and
	 *                     DRM_MODE_REFLECT_X/Y.
	 *   scaling_filter  - :264, enum drm_scaling_filter; 0 = DEFAULT,
	 *                     1 = NEAREST_NEIGHBOR.
	 *   chroma_siting_h - :195, 16.16 fixed point.
	 *   chroma_siting_v - :204, 16.16 fixed point.
	 */
	__u32 rotation;
	__u32 scaling_filter;
	__s32 chroma_siting_h;
	__s32 chroma_siting_v;
	/* fb->width: sizes a SAND source's UPM (vc4_plane.c:960-964). */
	__u32 fb_width;
	/*
	 * The unclipped request state->crtc_w (drm_plane.h:107), which
	 * vc4_lbm_channel_size sizes the LBM from (vc4_plane.c:903, :905), not
	 * from the clipped dst rect above.
	 */
	__u32 unclipped_crtc_w;
	/*
	 * The plane state's handles (struct pigra_plane_state.hw), read by the
	 * flush, which never allocates.
	 */
	struct pigra_hw_handles hw;
	/*
	 * The plane state's words (struct pigra_plane_state.words).
	 * pigra_drm_plane_alloc builds them at check; the flush copies them; the
	 * async paths rewrite them. Never NULL from pigra_fill_plane_desc.
	 */
	struct pigra_plane_words *words;
};

/*
 * Memory planes one async page flip repoints: the length of a plane dlist's
 * ptr0_offset[] (vc4_drv.h:464, minus the 4th memory plane no format here has).
 * Must equal `ASYNC_FLIP_PTR_PLANES` in plane_update.rs.
 */
#define PIGRA_ASYNC_FLIP_PTR_PLANES 3

/*
 * Byte size of `struct pigra_async_flip_patch`, mirrored by `#[repr(C)]
 * PigraAsyncFlipPatch` in plane_update.rs. Checked as PIGRA_PLANE_DESC_SIZEOF.
 */
#define PIGRA_ASYNC_FLIP_PATCH_SIZEOF 52

/*
 * The words one async page flip writes: the PTR0/PTR1 pairs
 * vc4_plane_async_set_fb rewrites (vc4_plane.c:2552-2565), here one per memory
 * plane. Filled at the ioctl by pigra_drm_async_flip_prepare, written by
 * pigra_drm_async_flip_commit (both plane_update.rs) into the primary's stored
 * words, and into the live list where that list holds them, as long as the words
 * are still the build it was computed against.
 */
struct pigra_async_flip_patch {
	__u32 plane_idx;	/* drm_plane_index() of the primary */
	__u32 channel;		/* HVS channel = CRTC instance */
	__u32 seq;		/* the primary's words build (pigra_plane_words.seq) */
	__u32 n;		/* pointer pairs below, 1..PIGRA_ASYNC_FLIP_PTR_PLANES */
	__u32 offset[PIGRA_ASYNC_FLIP_PTR_PLANES];	/* PTR0's word in the plane's list */
	__u32 ptr0[PIGRA_ASYNC_FLIP_PTR_PLANES];	/* PTR0: VFLIP | UPM | UPPER_ADDR */
	__u32 ptr1[PIGRA_ASYNC_FLIP_PTR_PLANES];	/* PTR1: address bits 31:0 */
};

struct drm_color_lut;
struct drm_color_ctm;

/*
 * Byte size of `struct pigra_crtc_colour`, mirrored by `#[repr(C)]
 * PigraCrtcColour` in crtc_colour.rs. Checked as PIGRA_PLANE_DESC_SIZEOF.
 */
#define PIGRA_CRTC_COLOUR_SIZEOF 24

/*
 * The colour part of a CRTC state: the data of its gamma_lut and ctm blobs,
 * NULL without one. Borrowed: valid while the state is.
 */
struct pigra_crtc_colour {
	const struct drm_color_lut *gamma_lut;
	const struct drm_color_ctm *ctm;
	__u32 gamma_lut_len;	/* entries of gamma_lut */
	__u32 gamma_size;	/* crtc->gamma_size */
};

/*
 * crtc_colour.rs. _check: the colour tests of vc4_hvs_atomic_check
 * (vc4_hvs.c:1656-1666), 0 or -EINVAL. _update: program HVS channel @channel
 * (vc4_hvs_update_colour, vc4_hvs.c:952-1019); process context, inside
 * pigra_drm_hw_enter.
 */
int pigra_drm_crtc_colour_check(const struct pigra_crtc_colour *colour);
void pigra_drm_crtc_colour_update(u32 channel,
				  const struct pigra_crtc_colour *colour);

/*
 * The lock over every read-modify-write of HVS registers that more than one
 * context rewrites: SCALER6D_DITHERGAMMA (all channels) and
 * SCALER6_DISPX_CTRL1 (channel init, colour update, end-of-frame IRQ). Hard-IRQ
 * safe; nests inside no other lock of this driver and takes none.
 */
unsigned long pigra_drm_hvs_rmw_lock_irqsave(void);
void pigra_drm_hvs_rmw_unlock_irqrestore(unsigned long flags);

/*
 * The lock of the dlist, LBM and UPM pools (plane_alloc.rs), taken by the
 * end-of-frame IRQ too. Hard-IRQ safe; takes no other lock of this driver.
 */
unsigned long pigra_drm_hvs_mm_lock_irqsave(void);
void pigra_drm_hvs_mm_unlock_irqrestore(unsigned long flags);

/*
 * The work that frees stale dlists. _queue: any context, the pool lock held;
 * once the caller has stopped queueing, _cancel (may sleep, no lock held) ends it.
 */
void pigra_drm_dlist_sweep_queue(void);
void pigra_drm_dlist_sweep_cancel(void);

/*
 * The mutex of HVS channel @channel (< PIGRA_NUM_HVS_CHANNELS) over its flush
 * and the async writers of its planes' words (plane_update.rs). May sleep; the
 * pool lock nests inside it.
 */
void pigra_drm_flush_lock(u32 channel);
void pigra_drm_flush_unlock(u32 channel);

/*
 * Unbind (PinnedDrop, driver.rs), after pigra_drm_hw_kill: complete every async
 * page flip of the current bind that still waits for its producer fence, then
 * flush the CRTCs' async-flip queues. The fence callbacks are removed, so none
 * can run once the module is gone; each flip sends its event and drops its
 * references without touching the hardware. Process context, no modeset lock
 * held.
 */
void pigra_drm_async_flip_drain(void);

#endif /* PIGRA_DRM_MODESET_SHIM_H */
