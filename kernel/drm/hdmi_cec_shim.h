/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_DRM_HDMI_CEC_SHIM_H
#define PIGRA_DRM_HDMI_CEC_SHIM_H

#include <linux/cec.h>			/* struct cec_msg */
#include <linux/spinlock_types.h>
#include <linux/types.h>

struct device;
struct device_node;
struct drm_device;
struct drm_connector;

#define PIGRA_HDMI_CEC_NUM_INSTANCES	2	/* HDMI0, HDMI1 */
#define PIGRA_HDMI_CEC_NUM_IRQS		2	/* "cec-rx", "cec-tx" */

/*
 * One HDMI instance's CEC state, the CEC fields of upstream's struct vc4_hdmi
 * (vc4_hdmi.c:3273, hw_lock :3281). Per bind: it is embedded in struct
 * pigra_drm_bind (modeset_shim.c), which is allocated first at bind and freed
 * after every drmm action of that bind; the IRQ dev_id and the drmm release
 * point at it. `conn` is non-NULL iff this bind registered an adapter for the
 * instance, and hw_lock points at the device's lock from then on.
 */
struct pigra_hdmi_cec {
	/* Serialises every CEC register sequence and the fields below: upstream
	 * vc4_hdmi->hw_lock (spin_lock_irqsave in process context, spin_lock in
	 * the bare handlers, vc4_hdmi.c:2617, :2658). It is the HDMI device's
	 * lock (hdmi_pm_shim.c), shared with the runtime callbacks and the
	 * RAM_PACKET_CONFIG sections, set at register. */
	spinlock_t *hw_lock;
	struct drm_connector *conn;
	struct device *dev;		/* HDMI platform device (pigra-hdmi's) */
	struct device_node *np;		/* valid only during register */
	u32 instance;
	bool live;			/* callbacks may touch the bank */
	bool enabled;			/* enable's pm_runtime ref held */
	bool tx_ok;			/* vc4_hdmi->cec_tx_ok */
	struct cec_msg rx_msg;		/* vc4_hdmi->cec_rx_msg */
	int irq[PIGRA_HDMI_CEC_NUM_IRQS];	/* 0 = not requested */
};

/*
 * vc4_hdmi_cec_register (vc4_hdmi.c:2925-2959) for one connector:
 * drmm_connector_hdmi_cec_register(conn, funcs, "vc4-hdmi-N", 1, <HDMI
 * platform device>), whose .init requests "cec-rx"/"cec-tx" on the
 * `compatible` DT node (vc4_hdmi.c:2885-2916). Call after the connector's HPD
 * init (vc4_hdmi_bind order, vc4_hdmi.c:3371, :3375) and after driver.rs mapped
 * the CEC bank. @cec is this bind's state for @instance. Returns 0 (also when
 * the DT node or its "interrupts" is absent, as upstream, vc4_hdmi.c:2930-2933)
 * or a negative errno.
 */
int pigra_drm_hdmi_cec_register(struct drm_device *drm,
				struct pigra_hdmi_cec *cec, u32 instance,
				struct drm_connector *conn,
				const char *compatible);

/*
 * Teardown gate, idempotent: frees both CEC IRQ lines (synchronising with any
 * running handler), marks the instance dead so that no later callback touches
 * the bank, leaves an enabled block in reset (vc4_hdmi.c:2789-2790) and drops
 * the enable's pm_runtime ref. Acts on the current bind's state for @instance;
 * a no-op for an instance without an adapter. Called from PinnedDrop before
 * the CEC bank statics are cleared, and from probe's error path when
 * drm_dev_register fails; the drmm release of each bind's adapter runs the same
 * gate on that bind's own state.
 */
void pigra_drm_hdmi_cec_shutdown(u32 instance);

/*
 * vc4_hdmi_cec_update_clk_div after the HSM rate change of
 * pre_crtc_configure (vc4_hdmi.c:1547), under the instance's hw_lock. No-op
 * for an instance whose adapter is not live.
 */
void pigra_drm_hdmi_cec_clk_changed(u32 instance);

/*
 * modeset_shim.c: @instance's CEC state of the current bind (the one the
 * modeset singleton names), or NULL when no bind is current.
 */
struct pigra_hdmi_cec *pigra_drm_bind_cec(u32 instance);

/* For the HDMI_PM line of hvs_dump: the current bind's adapter of @instance
 * holds its enable's runtime-PM reference. */
bool pigra_drm_hdmi_cec_enabled(u32 instance);

/* Rust side (hdmi_cec.rs), all called with hw_lock held except
 * pigra_drm_hdmi_cec_clk_rate (may sleep). 0 / negative errno. */
unsigned long pigra_drm_hdmi_cec_clk_rate(u32 instance);
int pigra_drm_hdmi_cec_update_clk_div(u32 instance, unsigned long cec_rate_hz);
int pigra_drm_hdmi_cec_enable(u32 instance);
int pigra_drm_hdmi_cec_disable(u32 instance);
int pigra_drm_hdmi_cec_log_addr(u32 instance, u8 log_addr);
int pigra_drm_hdmi_cec_transmit(u32 instance, const u8 *buf, size_t buf_len,
				u32 len);
int pigra_drm_hdmi_cec_irq_rx(u32 instance, u8 *buf, size_t buf_len,
			      u32 *len_out);
/* 1 = CEC_TX_STATUS_OK, 0 = NACK, negative = errno. */
int pigra_drm_hdmi_cec_irq_tx(u32 instance);

#endif
