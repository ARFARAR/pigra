/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_DRM_HDMI_AUDIO_SHIM_H
#define PIGRA_DRM_HDMI_AUDIO_SHIM_H

#include <linux/mutex_types.h>
#include <linux/types.h>

struct device;
struct drm_connector;
struct drm_device;
struct platform_device;

#define PIGRA_HDMI_AUDIO_NUM_INSTANCES	2	/* HDMI0, HDMI1 (bcm2712.dtsi:459/:489) */

/*
 * One HDMI instance's audio state, the vc4_hdmi fields the audio path uses
 * (struct vc4_hdmi, vc4_hdmi.c:3273). Per bind: it is embedded in struct
 * pigra_drm_bind (modeset_shim.c), and the child device carries a pointer to
 * it as platform data. `conn` is non-NULL iff this bind set audio up for the
 * instance, and `lock` is initialised from then on.
 */
struct pigra_hdmi_audio {
	struct drm_connector *conn;
	struct device *hdmi_dev;	/* DT HDMI node's device: dmas + "hd" */
	struct platform_device *pdev;	/* child carrying the ASoC objects */
	struct mutex lock;		/* vc4_hdmi->mutex, audio subset */
	u32 instance;
};

/*
 * HDMI audio (MAI) for one connector, mirror of vc4_hdmi_audio_init
 * (vc4_hdmi.c:2325-2464). Call once per connector from the bind path, after
 * drmm_connector_hdmi_ini2.
 *
 * Returns 0 when audio is set up, and also when the board has no route for
 * it: no DT node for @compatible, or no `dmas` on it (upstream warns and
 * returns 0, vc4_hdmi.c:2356-2360). A negative errno on a resource failure
 * fails the bind, as upstream. @audio is this bind's state for @instance; its
 * child platform device ("pigra-hdmi-audio.N.auto") is removed at unbind by
 * pigra_drm_hdmi_audio_unbind, and one drmm action registered here releases
 * the rest (and the child too when the probe fails).
 */
int pigra_drm_hdmi_audio_init(struct drm_device *drm,
			      struct pigra_hdmi_audio *audio, u32 instance,
			      struct drm_connector *conn,
			      const char *compatible);

/*
 * Remove the current bind's audio children (card, codec, PCM) now. Called from
 * PinnedDrop after drm_dev_unplug and drm_atomic_helper_shutdown, the point at
 * which vc4's card is released with the HDMI component's devres
 * (vc4_drv.c:458-459, component.c:600), and from probe's error path when
 * drm_dev_register fails. Idempotent.
 */
void pigra_drm_hdmi_audio_unbind(void);

/*
 * The "pigra-hdmi-audio" platform driver, registered once per module: register
 * at module init before the pigra_drm driver (its probe registers the
 * children), unregister at module exit after it (every unbind has removed its
 * children by then). 0 or a negative errno.
 */
int pigra_drm_hdmi_audio_driver_register(void);
void pigra_drm_hdmi_audio_driver_unregister(void);

/*
 * modeset_shim.c: @instance's audio state of the current bind (the one the
 * modeset singleton names), or NULL when no bind is current.
 */
struct pigra_hdmi_audio *pigra_drm_bind_audio(u32 instance);

#endif /* PIGRA_DRM_HDMI_AUDIO_SHIM_H */
