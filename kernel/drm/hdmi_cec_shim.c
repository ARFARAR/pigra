// SPDX-License-Identifier: GPL-2.0

/*
 * The HDMI CEC adapter, mirror of the external-IRQ (BCM2712) arm of the CEC
 * code of vc4_hdmi.c. A bare line number is one of vc4_hdmi.c, Linux 7.4.0.
 *   - vc4_cec_irq_handler_{rx,tx}_thread   :2517-2546
 *   - vc4_cec_irq_handler_{rx,tx}_bare     :2653-2663, :2612-2622
 *   - vc4_hdmi_cec_enable / _disable       :2700-2801
 *   - vc4_hdmi_cec_adap_log_addr/transmit  :2811-2883
 *   - vc4_hdmi_cec_init (external IRQs)    :2885-2906
 *   - vc4_hdmi_cec_funcs / _register       :2918-2959
 * In C because the kernel has no Rust bindings for CEC. Every register access
 * goes through the functions of hdmi_cec.rs; this file writes no register.
 *
 * Differences from upstream:
 *   - deviation DEV-33: request_threaded_irq on the HDMI DT node's lines, freed
 *     by pigra_drm_hdmi_cec_shutdown instead of devm, since the IRQs live with
 *     pigra_drm's bind and not with the HDMI device's driver.
 *   - deviation DEV-34: no vc4_hdmi->mutex. It serialises the CEC paths against
 *     the encoder's state (:2725, :2782), which these paths never read. The
 *     register sequences are serialised as upstream, by the HDMI device's
 *     hw_lock (hdmi_pm_shim.c), which the runtime callbacks take too.
 *
 * The enable's pm_runtime_resume_and_get (:2719) resumes the HDMI device, whose
 * resume callback (hdmi_pm.rs) runs the CEC block (:3228-3236).
 */

#include <linux/interrupt.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/spinlock.h>
#include <media/cec.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/display/drm_hdmi_cec_helper.h>

#include "../common/verbose.h"
#include "of_node_shim.h"
#include "hdmi_cec_shim.h"
#include "hdmi_pm_shim.h"

#define PIGRA_HDMI_CEC_IRQ_RX		0
#define PIGRA_HDMI_CEC_IRQ_TX		1

/* vc4_hdmi_cec_register passes available_las = 1 (:2957): the block has one
 * CEC_CNTRL_1 ADDR field. */
#define PIGRA_HDMI_CEC_AVAILABLE_LAS	1

/* "This CEC implementation makes 1 retry, so if we get a NACK, then that
 * means it made 2 attempts." (:2537-2543). */
#define PIGRA_HDMI_CEC_NACK_CNT		2

/* bcm2712_hdmi{0,1}_variant.card_name (:3490, :3518), the adapter name upstream
 * registers (:2956). */
static const char *const pigra_hdmi_cec_names[PIGRA_HDMI_CEC_NUM_INSTANCES] = {
	"vc4-hdmi-0", "vc4-hdmi-1",
};

/* DT interrupt-names, bcm2712.dtsi:483/:513. */
static const char *const pigra_hdmi_cec_irq_names[PIGRA_HDMI_CEC_NUM_IRQS] = {
	[PIGRA_HDMI_CEC_IRQ_RX] = "cec-rx",
	[PIGRA_HDMI_CEC_IRQ_TX] = "cec-tx",
};

/* /proc/interrupts names; upstream's are "vc4 hdmi cec rx" / "vc4 hdmi cec
 * tx" (:2896, :2903) for both instances. */
static const char *const
pigra_hdmi_cec_devnames[PIGRA_HDMI_CEC_NUM_INSTANCES][PIGRA_HDMI_CEC_NUM_IRQS] = {
	{ "pigra hdmi0 cec rx", "pigra hdmi0 cec tx" },
	{ "pigra hdmi1 cec rx", "pigra hdmi1 cec tx" },
};

/* The current bind's state for @conn. NULL for a connector of a released or
 * superseded bind (deviation DEV-37): its adapter is the only caller left, and
 * that bind's PinnedDrop already stopped its block
 * (pigra_drm_hdmi_cec_shutdown). */
static struct pigra_hdmi_cec *pigra_hdmi_cec_of(struct drm_connector *conn)
{
	struct pigra_hdmi_cec *cec;
	unsigned int i;

	for (i = 0; i < PIGRA_HDMI_CEC_NUM_INSTANCES; i++) {
		cec = pigra_drm_bind_cec(i);
		if (cec && cec->conn == conn)
			return cec;
	}
	return NULL;
}

/* vc4_cec_irq_handler_rx_bare (:2653-2663) + _locked (:2624-2651). */
static irqreturn_t pigra_hdmi_cec_irq_rx_bare(int irq, void *priv)
{
	struct pigra_hdmi_cec *cec = priv;
	irqreturn_t ret = IRQ_NONE;
	u32 len;

	(void)irq;
	spin_lock(cec->hw_lock);
	cec->rx_msg.len = 0;					/* :2641 */
	if (cec->live &&
	    !pigra_drm_hdmi_cec_irq_rx(cec->instance, cec->rx_msg.msg,
				       sizeof(cec->rx_msg.msg), &len)) {
		cec->rx_msg.len = len;
		ret = IRQ_WAKE_THREAD;				/* :2650 */
	}
	spin_unlock(cec->hw_lock);
	return ret;
}

/* vc4_cec_irq_handler_tx_bare (:2612-2622) + _locked (:2587-2610). */
static irqreturn_t pigra_hdmi_cec_irq_tx_bare(int irq, void *priv)
{
	struct pigra_hdmi_cec *cec = priv;
	irqreturn_t ret = IRQ_NONE;
	int status;

	(void)irq;
	spin_lock(cec->hw_lock);
	if (cec->live) {
		status = pigra_drm_hdmi_cec_irq_tx(cec->instance);
		if (status >= 0) {
			cec->tx_ok = status;			/* :2605 */
			ret = IRQ_WAKE_THREAD;			/* :2609 */
		}
	}
	spin_unlock(cec->hw_lock);
	return ret;
}

/* vc4_cec_irq_handler_rx_thread (:2517-2526). */
static irqreturn_t pigra_hdmi_cec_irq_rx_thread(int irq, void *priv)
{
	struct pigra_hdmi_cec *cec = priv;

	(void)irq;
	if (cec->rx_msg.len)
		drm_connector_hdmi_cec_received_msg(cec->conn, &cec->rx_msg);

	return IRQ_HANDLED;
}

/* vc4_cec_irq_handler_tx_thread (:2528-2546). */
static irqreturn_t pigra_hdmi_cec_irq_tx_thread(int irq, void *priv)
{
	struct pigra_hdmi_cec *cec = priv;

	(void)irq;
	if (cec->tx_ok)
		drm_connector_hdmi_cec_transmit_done(cec->conn,
						     CEC_TX_STATUS_OK,
						     0, 0, 0, 0);
	else
		drm_connector_hdmi_cec_transmit_done(cec->conn,
						     CEC_TX_STATUS_NACK,
						     0, PIGRA_HDMI_CEC_NACK_CNT,
						     0, 0);
	return IRQ_HANDLED;
}

static void pigra_hdmi_cec_free_irqs(struct pigra_hdmi_cec *cec)
{
	unsigned int i;

	for (i = 0; i < PIGRA_HDMI_CEC_NUM_IRQS; i++) {
		if (cec->irq[i] > 0)
			free_irq(cec->irq[i], cec);
		cec->irq[i] = 0;
	}
}

/*
 * vc4_hdmi_cec_init, external_irq_controller arm (:2892-2905): "cec-rx" then
 * "cec-tx", non-NULL hard handler and thread, flags 0. The lookup is on the DT
 * node, as in pigra_drm_hdmi_hotplug_init (of_irq_get_byname is the node-level
 * twin of platform_get_irq_byname; 0 means a failed mapping, -ENXIO). The
 * caller undoes a partial success (pigra_hdmi_cec_free_irqs).
 */
static int pigra_hdmi_cec_init(struct drm_connector *conn)
{
	struct pigra_hdmi_cec *cec = pigra_hdmi_cec_of(conn);
	unsigned int i;
	int irq;
	int ret;

	if (!cec || !cec->np)
		return -ENODEV;

	for (i = 0; i < PIGRA_HDMI_CEC_NUM_IRQS; i++) {
		irq = of_irq_get_byname(cec->np, pigra_hdmi_cec_irq_names[i]);
		if (irq <= 0) {
			ret = irq ? irq : -ENXIO;
			drm_err(conn->dev, "pigra-drm: HDMI%u %s IRQ lookup failed: %d\n",
				cec->instance, pigra_hdmi_cec_irq_names[i], ret);
			return ret;
		}
		ret = request_threaded_irq(irq,
			i == PIGRA_HDMI_CEC_IRQ_RX ? pigra_hdmi_cec_irq_rx_bare
						   : pigra_hdmi_cec_irq_tx_bare,
			i == PIGRA_HDMI_CEC_IRQ_RX ? pigra_hdmi_cec_irq_rx_thread
						   : pigra_hdmi_cec_irq_tx_thread,
			0, pigra_hdmi_cec_devnames[cec->instance][i], cec);
		if (ret) {
			drm_err(conn->dev, "pigra-drm: HDMI%u %s IRQ %d request failed: %d\n",
				cec->instance, pigra_hdmi_cec_irq_names[i], irq, ret);
			return ret;
		}
		cec->irq[i] = irq;
	}
	return 0;
}

/* vc4_hdmi_cec_enable (:2700-2765). */
static int pigra_hdmi_cec_enable(struct pigra_hdmi_cec *cec)
{
	struct drm_device *drm = cec->conn->dev;
	unsigned long flags;
	int ret;
	int idx;

	if (!drm_dev_enter(drm, &idx))				/* :2711-2717 */
		return 0;

	/* vc4_hdmi.c:2719: resumes the device when no reference is held, and its
	 * resume runs the CEC block (:3228-3236, hdmi_pm.rs). */
	ret = pigra_hdmi_pm_get(cec->instance);
	if (ret) {
		drm_dev_exit(idx);
		return ret;
	}

	spin_lock_irqsave(cec->hw_lock, flags);
	if (!cec->live) {
		ret = -ENODEV;
	} else {
		ret = pigra_drm_hdmi_cec_enable(cec->instance);	/* :2729-2754 */
		if (!ret)
			cec->enabled = true;
	}
	spin_unlock_irqrestore(cec->hw_lock, flags);

	if (ret) {
		/* The Rust side logged a mirror refusal; this names the call. */
		drm_err(drm, "pigra-drm: HDMI%u CEC enable failed: %d\n",
			cec->instance, ret);
		pigra_hdmi_pm_put(cec->instance);		/* vc4_hdmi.c:2796 */
	}
	drm_dev_exit(idx);
	return ret;
}

/* vc4_hdmi_cec_disable (:2767-2801). Returns 0 on every path, as upstream:
 * the CEC core WARNs on a failed disable (cec-adap.c:1712). */
static int pigra_hdmi_cec_disable(struct pigra_hdmi_cec *cec)
{
	struct drm_device *drm = cec->conn->dev;
	unsigned long flags;
	bool was_enabled;
	int idx;

	if (!drm_dev_enter(drm, &idx))				/* :2774-2780 */
		return 0;

	spin_lock_irqsave(cec->hw_lock, flags);
	was_enabled = cec->enabled;
	if (cec->live && pigra_drm_hdmi_cec_disable(cec->instance))	/* :2789-2790 */
		drm_err(drm, "pigra-drm: HDMI%u CEC disable: bank unavailable\n",
			cec->instance);
	cec->enabled = false;
	spin_unlock_irqrestore(cec->hw_lock, flags);

	/* vc4_hdmi.c:2796, only for a reference our enable took (shutdown may
	 * have dropped it already). */
	if (was_enabled)
		pigra_hdmi_pm_put(cec->instance);

	drm_dev_exit(idx);
	return 0;
}

/* vc4_hdmi_cec_adap_enable (:2803-2809). A disable for a connector whose state
 * is no longer current is the unregister of a released or superseded bind's
 * adapter (cec_unregister_adapter, cec_devnode_unregister, cec_adap_enable,
 * cec-core.c:184); that bind's shutdown already left the block in reset, so it
 * succeeds (the CEC core WARNs on a failed disable, cec-adap.c:1712). Deviation
 * DEV-37. */
static int pigra_hdmi_cec_adap_enable(struct drm_connector *conn, bool enable)
{
	struct pigra_hdmi_cec *cec = pigra_hdmi_cec_of(conn);

	if (!cec)
		return enable ? -ENODEV : 0;
	return enable ? pigra_hdmi_cec_enable(cec) : pigra_hdmi_cec_disable(cec);
}

/* vc4_hdmi_cec_adap_log_addr (:2811-2837). */
static int pigra_hdmi_cec_adap_log_addr(struct drm_connector *conn, u8 log_addr)
{
	struct pigra_hdmi_cec *cec = pigra_hdmi_cec_of(conn);
	unsigned long flags;
	int ret = 0;
	int idx;

	/* No error for a released or superseded bind's adapter either: the CEC
	 * core WARNs on one at unbind (:2820-2823). */
	if (!cec)
		return 0;
	if (!drm_dev_enter(conn->dev, &idx))			/* :2818-2824 */
		return 0;

	spin_lock_irqsave(cec->hw_lock, flags);
	if (cec->live)
		ret = pigra_drm_hdmi_cec_log_addr(cec->instance, log_addr);
	spin_unlock_irqrestore(cec->hw_lock, flags);

	drm_dev_exit(idx);
	return ret;
}

/* vc4_hdmi_cec_adap_transmit (:2839-2883). */
static int pigra_hdmi_cec_adap_transmit(struct drm_connector *conn, u8 attempts,
					u32 signal_free_time, struct cec_msg *msg)
{
	struct pigra_hdmi_cec *cec = pigra_hdmi_cec_of(conn);
	unsigned long flags;
	int ret;
	int idx;

	(void)attempts;
	(void)signal_free_time;
	if (!cec)
		return -ENODEV;
	if (!drm_dev_enter(conn->dev, &idx))			/* :2849-2850 */
		return -ENODEV;

	spin_lock_irqsave(cec->hw_lock, flags);
	ret = cec->live ?
		pigra_drm_hdmi_cec_transmit(cec->instance, msg->msg,
					    sizeof(msg->msg), msg->len) :
		-ENODEV;
	spin_unlock_irqrestore(cec->hw_lock, flags);
	if (ret)
		drm_err(conn->dev, "pigra-drm: HDMI%u CEC transmit failed: %d\n",
			cec->instance, ret);

	drm_dev_exit(idx);
	return ret;
}

/* vc4_hdmi_cec_funcs (:2918-2923). */
static const struct drm_connector_hdmi_cec_funcs pigra_hdmi_cec_funcs = {
	.init = pigra_hdmi_cec_init,
	.enable = pigra_hdmi_cec_adap_enable,
	.log_addr = pigra_hdmi_cec_adap_log_addr,
	.transmit = pigra_hdmi_cec_adap_transmit,
};

/* The teardown gate of one bind's adapter (see pigra_drm_hdmi_cec_shutdown
 * in hdmi_cec_shim.h). Idempotent. */
static void pigra_hdmi_cec_stop(struct pigra_hdmi_cec *cec)
{
	unsigned long flags;
	bool was_enabled;

	/* free_irq waits for running hard handlers and threads (synchronize_irq
	 * in __free_irq, kernel/irq/manage.c). */
	pigra_hdmi_cec_free_irqs(cec);

	spin_lock_irqsave(cec->hw_lock, flags);
	was_enabled = cec->enabled;
	/* The adapter's own disable (cec_unregister_adapter, cec-core.c:184)
	 * runs later from drmm, after the bank is gone: put an enabled block in
	 * reset now, with upstream's write. */
	if (cec->live && was_enabled &&
	    pigra_drm_hdmi_cec_disable(cec->instance))		/* :2789-2790 */
		pr_err("pigra-drm: HDMI%u CEC shutdown: bank unavailable\n",
		       cec->instance);
	cec->live = false;
	cec->enabled = false;
	spin_unlock_irqrestore(cec->hw_lock, flags);

	if (was_enabled)
		pigra_hdmi_pm_put(cec->instance);		/* vc4_hdmi.c:2796 */
}

/* For the HDMI_PM line of hvs_dump (hdmi_pm.rs): whether the current bind's
 * adapter of @instance holds its enable's reference. A diagnostic read without
 * hw_lock. */
bool pigra_drm_hdmi_cec_enabled(u32 instance)
{
	struct pigra_hdmi_cec *cec = pigra_drm_bind_cec(instance);

	return cec && cec->conn && READ_ONCE(cec->enabled);
}

/* PinnedDrop tears down the current bind (the driver core finishes this unbind
 * before the next probe), so the current state is its own; an instance without
 * an adapter (no DT node) has conn == NULL and is a no-op. */
void pigra_drm_hdmi_cec_shutdown(u32 instance)
{
	struct pigra_hdmi_cec *cec = pigra_drm_bind_cec(instance);

	if (cec && cec->conn)
		pigra_hdmi_cec_stop(cec);
}

/* drmres_release_t (include/drm/drm_managed.h:13). @arg is this bind's own
 * state, whichever bind is current by the time a holder lets the drm_device
 * go. */
static void pigra_hdmi_cec_release(struct drm_device *drm, void *arg)
{
	(void)drm;
	pigra_hdmi_cec_stop(arg);
}

/* drmres_release_t. Drops the device reference pigra_foreign_node_get_device
 * took for cec->dev. Added before the adapter is registered, so drmm LIFO
 * (drm_managed.c) runs it after the helper's adapter unregister and after
 * pigra_hdmi_cec_release, i.e. after the last callback that can reach cec->dev.
 * vc4 holds its DDC device the same way, for the bind and put by a devm action
 * added right after the lookup (:3316-3323, put :3256-3261). On every failure
 * exit of pigra_drm_hdmi_cec_register after the lookup it runs from the drmm
 * release of the failed bind (or at once, if adding it fails). */
static void pigra_hdmi_cec_put_dev(struct drm_device *drm, void *arg)
{
	struct pigra_hdmi_cec *cec = arg;

	(void)drm;
	pigra_foreign_node_put_device(cec->dev);
	cec->dev = NULL;
}

void pigra_drm_hdmi_cec_clk_changed(u32 instance)
{
	struct pigra_hdmi_cec *cec;
	unsigned long flags;
	unsigned long rate;

	/* configure_mode runs inside the hardware gate, i.e. for the current
	 * bind. */
	cec = pigra_drm_bind_cec(instance);
	if (!cec || !cec->conn)
		return;

	rate = pigra_drm_hdmi_cec_clk_rate(instance);		/* :258 */
	spin_lock_irqsave(cec->hw_lock, flags);			/* :260 */
	/* Errors are logged by the Rust side; upstream's function is void. */
	if (cec->live)
		pigra_drm_hdmi_cec_update_clk_div(instance, rate);
	spin_unlock_irqrestore(cec->hw_lock, flags);
}

/*
 * vc4_hdmi_cec_register (:2925-2959). The order keeps an IRQ from ever running
 * against an unmapped bank:
 *   - driver.rs maps and publishes the CEC bank before pigra_drm_modeset_init
 *     calls this, as vc4_hdmi_bind maps its registers before cec_register
 *     (:3375);
 *   - pigra_hdmi_cec_release is added after drmm_connector_hdmi_cec_register
 *     returned, so in drmm LIFO (drm_managed.c) it runs before the helper's
 *     adapter unregister and frees the IRQs while the adapter, the connector's
 *     cec.data and the bank are all still alive;
 *   - on the normal teardown PinnedDrop calls pigra_drm_hdmi_cec_shutdown
 *     before it clears the bank statics and before the bank fields drop;
 *   - @cec lives in this bind's struct pigra_drm_bind, which drmm frees after
 *     the helper's adapter unregister, the last caller that can reach it
 *     through the connector;
 *   - the HDMI device reference behind cec->dev is put by
 *     pigra_hdmi_cec_put_dev, added before the adapter registers, so it is
 *     dropped after that unregister.
 */
int pigra_drm_hdmi_cec_register(struct drm_device *drm,
				struct pigra_hdmi_cec *cec, u32 instance,
				struct drm_connector *conn,
				const char *compatible)
{
	struct device *dev = NULL;
	struct device_node *np;
	int ret;

	if (instance >= PIGRA_HDMI_CEC_NUM_INSTANCES || !cec)
		return -EINVAL;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np) {
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s not found — no HDMI%u CEC\n",
			      compatible, instance);
		return 0;
	}
	/*
	 * Deviation DEV-73: a node disabled in DT (vc4-kms-v3d-pi5 `nohdmiN`)
	 * has no platform device (drivers/of/platform.c:161-163). vc4 then
	 * binds no HDMIn at all (vc4_drv.c:265-282); this driver keeps the head
	 * and goes without its CEC, as for a missing node above, instead of
	 * failing the bind.
	 */
	if (!of_device_is_available(np)) {
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s disabled — no HDMI%u CEC\n",
			      compatible, instance);
		ret = 0;
		goto out;
	}
	if (!of_property_present(np, "interrupts")) {		/* :2930-2933 */
		dev_warn(drm->dev, "'interrupts' DT property is missing, no CEC\n");
		ret = 0;
		goto out;
	}
	if (pigra_foreign_node_get_device(compatible, &dev)) {
		/* deviation DEV-73, as the disabled node above */
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: HDMI%u has no platform device — no HDMI%u CEC\n",
			      instance, instance);
		ret = 0;
		goto out;
	}
	cec->dev = dev;
	ret = drmm_add_action_or_reset(drm, pigra_hdmi_cec_put_dev, cec);
	if (ret)
		goto out;

	/* vc4_hdmi.c:3281: the HDMI device's hw_lock. pigra_drm's probe checked
	 * that the device is bound to pigra-hdmi. */
	cec->hw_lock = pigra_hdmi_hw_lock_ptr(instance);
	if (!cec->hw_lock) {
		drm_err(drm, "pigra-drm: HDMI%u CEC: device not bound to pigra-hdmi\n",
			instance);
		ret = -ENODEV;
		goto out;
	}
	cec->instance = instance;
	cec->conn = conn;
	cec->np = np;
	cec->live = true;
	/* .init finds @cec through the current bind (pigra_hdmi_cec_of):
	 * pigra_drm_modeset_init published this bind before it registers any
	 * adapter. */

	/* :2954-2958, the HDMI platform device as the parent, as upstream. It
	 * must be bound to a driver: cec_register_adapter dereferences
	 * parent->driver->owner (cec-core.c:358). It is bound to pigra-hdmi, a
	 * driver of this module. */
	ret = drmm_connector_hdmi_cec_register(conn, &pigra_hdmi_cec_funcs,
					       pigra_hdmi_cec_names[instance],
					       PIGRA_HDMI_CEC_AVAILABLE_LAS,
					       cec->dev);
	cec->np = NULL;
	if (ret) {
		/* The helper deleted the adapter (drm_hdmi_cec_helper.c:152);
		 * .init may have requested one or both lines. */
		pigra_hdmi_cec_stop(cec);
		drm_err(drm, "pigra-drm: HDMI%u CEC register failed: %d\n",
			instance, ret);
		goto out;
	}

	ret = drmm_add_action_or_reset(drm, pigra_hdmi_cec_release, cec);
	if (!ret)
		pigra_verbose(drm_info, drm,
			      "pigra-drm: HDMI%u CEC adapter %s, IRQs %d/%d\n",
			      instance, pigra_hdmi_cec_names[instance],
			      cec->irq[PIGRA_HDMI_CEC_IRQ_RX],
			      cec->irq[PIGRA_HDMI_CEC_IRQ_TX]);
out:
	of_node_put(np);
	return ret;
}
