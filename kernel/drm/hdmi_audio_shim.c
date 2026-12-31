// SPDX-License-Identifier: GPL-2.0
/*
 * HDMI audio (MAI) ASoC glue, mirror of the audio half of vc4_hdmi.c:
 * vc4_hdmi_audio_{startup,prepare,shutdown} (:1991-2254) and the CPU DAI,
 * dmaengine PCM and card of vc4_hdmi_audio_init (:2256-2465). A bare line
 * number is one of vc4_hdmi.c, Linux 7.4.0.
 *
 * No register access here: every MAI, CRP, CTS and RAM_PACKET write is made by
 * the pigra-hdmi mirror through the functions of hdmi_audio.rs.
 *
 * The one structural difference (deviation DEV-39): a child device. Upstream
 * registers the PCM, the CPU DAI and the card on the HDMI platform device, and
 * snd_soc_register_card() then does dev_set_drvdata(card->dev, card)
 * (sound/soc/soc-core.c:2108; upstream's warning at :2451-2457). Here the
 * drvdata of the HVS device belongs to the Rust driver and that of the HDMI
 * device to pigra-hdmi (hdmi_pm_shim.c), and the card's would overwrite either;
 * upstream shares one struct at offset 0 (:2336-2354). ASoC also dereferences
 * dev->driver of every component and card device (soc-core.c:2166
 * fmt_single_name, soc-component.c:254 module_get, soc-core.c:1533). So each
 * HDMI instance gets a child platform device ("pigra-hdmi-audio.N.auto",
 * parent = the HVS device) bound to the small platform driver below, and the
 * ASoC objects live on it with devm lifetime. The DMA channel is still the
 * HDMI node's own ("audio-rx" in its `dmas`, bcm2712-rpi.dtsi:273-281),
 * requested through snd_dmaengine_pcm_config.dma_dev
 * (include/sound/dmaengine_pcm.h:129-130,
 * sound/soc/soc-generic-dmaengine-pcm.c:369-385).
 *
 * Teardown: the children are removed at unbind. PinnedDrop calls
 * pigra_drm_hdmi_audio_unbind after drm_dev_unplug and
 * drm_atomic_helper_shutdown, the point where vc4's card goes with the HDMI
 * component's devres group (vc4_drv.c:458-459, component.c:600; card devm at
 * vc4_hdmi.c:2459). It must not wait for the drm release, which a holder of the
 * drm_device (fd, /dev/fb0, dma-buf) defers past the next bind. A failed probe
 * does the same from its guard (driver.rs). The child unbind releases, in devm
 * LIFO order, the card, the hdmi-codec device, the CPU DAI component and the
 * PCM. A drmm action per instance covers the probe exits before that guard and
 * releases the HDMI device reference; it is registered after the cleanup of
 * drmm_connector_hdmi_ini2, so it runs before it (drm_managed.c:123 list_add,
 * drm_managed.c:70 forward walk). The state is per bind (struct
 * pigra_drm_bind, modeset_shim.c); the platform driver is registered once per module
 * (mod_main.rs).
 */

#include <linux/device.h>
#include <linux/dmaengine.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_managed.h>
#include <drm/display/drm_hdmi_audio_helper.h>
#include <drm/display/drm_hdmi_state_helper.h>
#include <sound/dmaengine_pcm.h>
#include <sound/hdmi-codec.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../common/verbose.h"
#include "hdmi_audio_shim.h"

#define PIGRA_HDMI_AUDIO_DRV_NAME	"pigra-hdmi-audio"
#define PIGRA_HDMI_AUDIO_MAX_I2S_CH	8	/* :2421 */
#define PIGRA_HDMI_AUDIO_I2S_FORMATS	0	/* :2421, bus-specific default set */
#define PIGRA_HDMI_AUDIO_DAI_PORT	(-1)	/* :2422, no sound-dai port */
#define PIGRA_HDMI_AUDIO_DMA_MAXBURST	2	/* :2381 */

/* Rust side, hdmi_audio.rs. Each returns 0 or a negative errno and has already
 * logged the failure. */
int pigra_drm_hdmi_audio_startup(u32 instance);
int pigra_drm_hdmi_audio_prepare(u32 instance, u32 sample_rate, u32 channels,
				 u8 iec_status0);
int pigra_drm_hdmi_audio_shutdown(u32 instance);
int pigra_drm_hdmi_audio_mai_data_offset(u32 instance);

/* bcm2712_hdmi{0,1}_variant.card_name (:3490, :3518): kept so that the ALSA
 * card id ("vc4hdmi0") and a distribution's vc4-hdmi.conf keep matching. */
static const char *const pigra_hdmi_audio_card_names[PIGRA_HDMI_AUDIO_NUM_INSTANCES] = {
	"vc4-hdmi-0", "vc4-hdmi-1",
};

/* Per bound child (devm): vc4_hdmi->audio (vc4_hdmi.h). `card` first so a
 * card pointer and this struct share an address, as upstream (:2353-2354). */
struct pigra_hdmi_audio_card {
	struct snd_soc_card card;
	struct snd_soc_dai_link link;
	struct snd_soc_dai_link_component cpu;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component platform;
	struct snd_dmaengine_dai_dma_data dma_data;
	struct snd_dmaengine_pcm_config pcm_conf;
	struct snd_soc_jack jack;
};

/* Only the current bind has audio children (a bind's go at its unbind,
 * pigra_drm_hdmi_audio_unbind), so every hdmi-codec callback is for one of its
 * connectors. */
static struct pigra_hdmi_audio *pigra_hdmi_audio_of(struct drm_connector *conn)
{
	struct pigra_hdmi_audio *audio;
	unsigned int i;

	for (i = 0; i < PIGRA_HDMI_AUDIO_NUM_INSTANCES; i++) {
		audio = pigra_drm_bind_audio(i);
		if (audio && audio->conn == conn)
			return audio;
	}
	return NULL;
}

/* ---- drm_connector_hdmi_audio_funcs (:2303-2307) ------------------------ */
/*
 * Locks of startup and prepare (Linux 7.4 vc4_hdmi.c:1999-2000, :2149-2150):
 * mode_config.mutex, then audio->lock, then connector->hdmi.infoframes.lock,
 * then the HDMI device's hw_lock. mode_config.mutex is held by the connector
 * probe, which rewrites display_info (is_hdmi among it) from the EDID, so the
 * sink cannot change between the check and the register writes.
 *
 * The probe reaches the other side of this file with mode_config.mutex held
 * (drm_atomic_helper_connector_hdmi_hotplug, plugged_cb, snd_soc_jack), but it
 * takes no PCM lock there, and nothing takes mode_config.mutex with audio->lock
 * or a lock below it held. Shutdown does not take it, as upstream.
 */

/* vc4_hdmi_audio_startup (:1991-2033); phy_rng_enable is NULL on BCM2712, so its
 * arm (:2023-2024) is omitted. */
static int pigra_hdmi_audio_startup(struct drm_connector *conn)
{
	struct pigra_hdmi_audio *audio = pigra_hdmi_audio_of(conn);
	int ret = 0;
	int idx;

	if (!audio)
		return -ENODEV;

	mutex_lock(&conn->dev->mode_config.mutex);
	mutex_lock(&audio->lock);

	if (!drm_dev_enter(conn->dev, &idx)) {			/* :2002-2005 */
		ret = -ENODEV;
		goto out;
	}

	if (!conn->display_info.is_hdmi) {			/* :2007-2010 */
		ret = -ENOTSUPP;
		goto out_dev_exit;
	}

	ret = pigra_drm_hdmi_audio_startup(audio->instance);	/* :2014-2021 */

out_dev_exit:
	drm_dev_exit(idx);
out:
	mutex_unlock(&audio->lock);
	mutex_unlock(&conn->dev->mode_config.mutex);
	return ret;
}

/* vc4_hdmi_audio_prepare (:2129-2254). */
static int pigra_hdmi_audio_prepare(struct drm_connector *conn,
				    struct hdmi_codec_daifmt *daifmt,
				    struct hdmi_codec_params *params)
{
	struct pigra_hdmi_audio *audio = pigra_hdmi_audio_of(conn);
	int ret = 0;
	int idx;

	(void)daifmt;	/* unused upstream too */
	if (!audio)
		return -ENODEV;

	dev_dbg(conn->dev->dev, "%s: %d Hz, %d bit, %d channels\n", __func__,
		params->sample_rate, params->sample_width, params->channels);

	mutex_lock(&conn->dev->mode_config.mutex);
	mutex_lock(&audio->lock);

	if (!drm_dev_enter(conn->dev, &idx)) {			/* :2152-2155 */
		ret = -ENODEV;
		goto out;
	}

	if (!conn->display_info.is_hdmi) {			/* :2157-2160 */
		ret = -EINVAL;
		goto out_dev_exit;
	}

	/* :2162-2240, register writes in the Rust mirror. The int to u32 casts
	 * are checked there: 0 or a wrapped negative value is refused before
	 * any write (AudioSampleRateInvalid / AudioChannelsInvalid). */
	ret = pigra_drm_hdmi_audio_prepare(audio->instance,
					   (u32)params->sample_rate,
					   (u32)params->channels,
					   params->iec.status[0]);
	if (ret)
		goto out_dev_exit;

	/* :2242-2243. Takes connector->hdmi.infoframes.lock itself
	 * (drm_hdmi_state_helper.c:1303) and ends in
	 * pigra_hdmi_write_audio_infoframe (modeset_shim.c). */
	ret = drm_atomic_helper_connector_hdmi_update_audio_infoframe(conn,
								      &params->cea);

out_dev_exit:
	drm_dev_exit(idx);
out:
	mutex_unlock(&audio->lock);
	mutex_unlock(&conn->dev->mode_config.mutex);
	return ret;
}

/* vc4_hdmi_audio_shutdown (:2057-2088) and vc4_hdmi_audio_reset (:2035-2055);
 * phy_rng_disable is NULL on BCM2712 (:2078-2079 omitted). */
static void pigra_hdmi_audio_shutdown(struct drm_connector *conn)
{
	struct pigra_hdmi_audio *audio = pigra_hdmi_audio_of(conn);
	int idx;

	if (!audio)
		return;

	mutex_lock(&audio->lock);				/* :2064 */

	if (!drm_dev_enter(conn->dev, &idx))			/* :2066-2067 */
		goto out;

	/*
	 * :2069-2076, then the reset, :2043-2054. The reset's audio slot stop is
	 * a RAM_PACKET_CONFIG read-modify-write; upstream serialises it against
	 * the InfoFrame writes with hw_lock (:621-623). Here the DRM HDMI state
	 * helper changes RAM_PACKET_CONFIG under connector->hdmi.infoframes.lock
	 * (drm_hdmi_state_helper.c:1240, :1316, :1358; the field's own doc:
	 * "concurrent access ... between KMS and ALSA",
	 * include/drm/drm_connector.h:2257-2260), so this stop takes the same
	 * lock, as do the modeset path's writes of the register
	 * (mode_configure.rs RamPacketLock). Lock order: audio->lock, then
	 * infoframes.lock, as in prepare. The Rust side logs a failure (upstream
	 * dev_err, vc4_hdmi.c:2045-2046).
	 */
	mutex_lock(&conn->hdmi.infoframes.lock);
	pigra_drm_hdmi_audio_shutdown(audio->instance);
	mutex_unlock(&conn->hdmi.infoframes.lock);

	drm_dev_exit(idx);
out:
	mutex_unlock(&audio->lock);
}

static const struct drm_connector_hdmi_audio_funcs pigra_hdmi_audio_funcs = {
	.startup = pigra_hdmi_audio_startup,
	.prepare = pigra_hdmi_audio_prepare,
	.shutdown = pigra_hdmi_audio_shutdown,
};

/* ---- CPU DAI and card (:2256-2323) ------------------------------------- */

static const struct snd_soc_component_driver pigra_hdmi_audio_cpu_dai_comp = {
	.name = "vc4-hdmi-cpu-dai-component",			/* :2257 */
	.legacy_dai_naming = 1,					/* :2258 */
};

/* vc4_hdmi_audio_cpu_dai_probe (:2261-2268). drvdata of the DAI's device
 * is the card (soc-core.c:2108), the card's drvdata our struct. */
static int pigra_hdmi_audio_cpu_dai_probe(struct snd_soc_dai *dai)
{
	struct snd_soc_card *card = snd_soc_dai_get_drvdata(dai);
	struct pigra_hdmi_audio_card *priv = snd_soc_card_get_drvdata(card);

	snd_soc_dai_init_dma_data(dai, &priv->dma_data, NULL);
	return 0;
}

/*
 * vc4_hdmi_audio_cpu_dai_startup (:2270-2276), verbatim. The CPU DAI never
 * offers an odd channel count, so hw_params with 3, 5 or 7 channels is refused
 * (-EINVAL) before hdmi-codec looks up a channel allocation it does not have
 * (hdmi_codec_get_ch_alloc_table_idx). snd_pcm_hw_constraint_step:
 * include/sound/pcm.h:1111, pcm_lib.c:1489-1498.
 */
static int pigra_hdmi_audio_cpu_dai_startup(struct snd_pcm_substream *substream,
					    struct snd_soc_dai *dai)
{
	/* hdmi-codec has no channel allocation for odd channel counts */
	return snd_pcm_hw_constraint_step(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_CHANNELS, 2);
}

/* vc4_snd_dai_ops (:2278-2281). */
static const struct snd_soc_dai_ops pigra_hdmi_audio_dai_ops = {
	.probe = pigra_hdmi_audio_cpu_dai_probe,
	.startup = pigra_hdmi_audio_cpu_dai_startup,
};

/* vc4_hdmi_audio_cpu_dai_drv (:2283-2296). */
static struct snd_soc_dai_driver pigra_hdmi_audio_cpu_dai_drv = {
	.name = "vc4-hdmi-cpu-dai",
	.ops = &pigra_hdmi_audio_dai_ops,
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = PIGRA_HDMI_AUDIO_MAX_I2S_CH,
		.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
			 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 |
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 |
			 SNDRV_PCM_RATE_192000,
		.formats = SNDRV_PCM_FMTBIT_IEC958_SUBFRAME_LE,
	},
};

/* vc4_hdmi_codec_init (:2309-2323). */
static int pigra_hdmi_audio_codec_init(struct snd_soc_pcm_runtime *rtd)
{
	struct pigra_hdmi_audio_card *priv = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_component *component = snd_soc_rtd_to_codec(rtd, 0)->component;
	int ret;

	ret = snd_soc_card_jack_new(rtd->card, "HDMI Jack", SND_JACK_LINEOUT,
				    &priv->jack);
	if (ret) {
		dev_err(rtd->dev, "HDMI Jack creation failed: %d\n", ret);
		return ret;
	}

	return snd_soc_component_set_jack(component, &priv->jack, NULL);
}

/*
 * devm action: drm_connector_hdmi_audio_init has no release of its own. The
 * codec device is unregistered by drm_connector_cleanup (drm_connector.c:987),
 * long after this child is gone. Unregister it here (the card was already
 * released: it is registered later, and devm is LIFO) and clear the pointer, so
 * that the call in drm_connector_cleanup is a no-op (platform_device_del / _put
 * skip NULL, drivers/base/platform.c:868, :592).
 */
static void pigra_hdmi_audio_codec_release(void *data)
{
	struct pigra_hdmi_audio *audio = data;

	platform_device_unregister(audio->conn->hdmi_audio.codec_pdev);
	audio->conn->hdmi_audio.codec_pdev = NULL;
}

/* devm action of pigra_hdmi_audio_link_hdmi_pm: the PM link goes with the
 * child, before pigra_hdmi_audio_release drops the HDMI device reference. */
static void pigra_hdmi_audio_link_del(void *link)
{
	device_link_del(link);
}

/*
 * vc4 registers the PCM and the CPU DAI on the HDMI device itself
 * (vc4_hdmi.c:2407, :2413), so ASoC's snd_soc_pcm_component_pm_runtime_get
 * (soc-component.c:1248-1265) resumes the HDMI block at every PCM open and
 * put_autosuspend (soc-component.c:1277) lets it go at close. Here the
 * components live on the child (deviation DEV-39); runtime PM on it and a
 * PM-only link to the HDMI device (consumer = child, supplier = HDMI;
 * rpm_get_suppliers, runtime.c:297-305) make the same get reach the HDMI
 * runtime callbacks (hdmi_pm_shim.c). The link is stateless: a managed one would
 * add probe ordering and an unbind cascade, which vc4's single device does not
 * have.
 */
static int pigra_hdmi_audio_link_hdmi_pm(struct device *dev,
					 struct pigra_hdmi_audio *audio)
{
	struct device_link *link;
	int ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret) {
		dev_err(dev, "HDMI%u audio runtime PM enable failed: %d\n",
			audio->instance, ret);
		return ret;
	}
	link = device_link_add(dev, audio->hdmi_dev,
			       DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
	if (!link) {
		dev_err(dev, "HDMI%u audio: PM link to %s failed\n",
			audio->instance, dev_name(audio->hdmi_dev));
		return -EINVAL;
	}
	return devm_add_action_or_reset(dev, pigra_hdmi_audio_link_del, link);
}

/* The body of vc4_hdmi_audio_init (:2325-2465) from the "hd" resource on, on
 * the child device. Every registration is devm (upstream's at :2407, :2413 and
 * :2459 are too). */
static int pigra_hdmi_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pigra_hdmi_audio *const *pdata = dev_get_platdata(dev);
	struct pigra_hdmi_audio *audio;
	struct pigra_hdmi_audio_card *priv;
	struct snd_soc_dai_link *dai_link;
	struct snd_soc_card *card;
	struct resource *iomem;
	int offset;
	int index;
	int ret;

	/* The bind's state comes with the child (platform data set by
	 * pigra_drm_hdmi_audio_init); the id is PLATFORM_DEVID_AUTO's. */
	if (!pdata || !*pdata)
		return -EINVAL;
	audio = *pdata;
	if (!audio->conn || !audio->hdmi_dev)
		return -ENODEV;
	if (audio->conn->hdmi_audio.codec_pdev) {
		/* Exactly one codec per connector (upstream registers two, one
		 * in its connector init and one at :2420). */
		dev_err(dev, "HDMI%u codec device already registered\n",
			audio->instance);
		return -EBUSY;
	}

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	ret = pigra_hdmi_audio_link_hdmi_pm(dev, audio);
	if (ret)
		return ret;

	/* :2367-2377. BCM2712 names its ranges, so the pre-BCM2711
	 * `index = 1` fallback (:2371-2373) is an error here. */
	index = of_property_match_string(audio->hdmi_dev->of_node,
					 "reg-names", "hd");
	if (index < 0) {
		dev_err(dev, "HDMI%u has no \"hd\" register range: %d\n",
			audio->instance, index);
		return index;
	}
	iomem = platform_get_resource(to_platform_device(audio->hdmi_dev),
				      IORESOURCE_MEM, index);
	if (!iomem)
		return -EINVAL;

	offset = pigra_drm_hdmi_audio_mai_data_offset(audio->instance);
	if (offset < 0)
		return offset;

	priv->dma_data.addr = iomem->start + offset;			/* :2379 */
	priv->dma_data.addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;	/* :2380 */
	priv->dma_data.maxburst = PIGRA_HDMI_AUDIO_DMA_MAXBURST;	/* :2381 */

	/* pcm_conf (:2298-2301) plus dma_dev: the channel is the HDMI node's
	 * "audio-rx", not the child's (which has no of_node). */
	priv->pcm_conf.chan_names[SNDRV_PCM_STREAM_PLAYBACK] = "audio-rx";
	priv->pcm_conf.prepare_slave_config = snd_dmaengine_pcm_prepare_slave_config;
	priv->pcm_conf.dma_dev = audio->hdmi_dev;

	ret = devm_snd_dmaengine_pcm_register(dev, &priv->pcm_conf, 0); /* :2407 */
	if (ret) {
		dev_err(dev, "Could not register PCM component: %d\n", ret);
		return ret;
	}

	ret = devm_snd_soc_register_component(dev,			/* :2413 */
					      &pigra_hdmi_audio_cpu_dai_comp,
					      &pigra_hdmi_audio_cpu_dai_drv, 1);
	if (ret) {
		dev_err(dev, "Could not register CPU DAI: %d\n", ret);
		return ret;
	}

	ret = drm_connector_hdmi_audio_init(audio->conn, dev,		/* :2420 */
					    &pigra_hdmi_audio_funcs,
					    PIGRA_HDMI_AUDIO_MAX_I2S_CH,
					    PIGRA_HDMI_AUDIO_I2S_FORMATS,
					    false, PIGRA_HDMI_AUDIO_DAI_PORT);
	if (ret) {
		dev_err(dev, "HDMI%u codec init failed: %d\n",
			audio->instance, ret);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, pigra_hdmi_audio_codec_release,
				       audio);
	if (ret)
		return ret;

	dai_link = &priv->link;
	card = &priv->card;

	dai_link->cpus		= &priv->cpu;				/* :2426 */
	dai_link->codecs	= &priv->codec;
	dai_link->platforms	= &priv->platform;

	dai_link->num_cpus	= 1;
	dai_link->num_codecs	= 1;
	dai_link->num_platforms	= 1;

	dai_link->name = "MAI";						/* :2434 */
	dai_link->stream_name = "MAI PCM";
	dai_link->codecs->dai_name = "i2s-hifi";
	dai_link->cpus->dai_name = dev_name(dev);
	dai_link->codecs->name =
		dev_name(&audio->conn->hdmi_audio.codec_pdev->dev);
	dai_link->platforms->name = dev_name(dev);
	dai_link->init = pigra_hdmi_audio_codec_init;			/* :2440 */

	card->dai_link = dai_link;					/* :2444 */
	card->num_links = 1;
	card->name = pigra_hdmi_audio_card_names[audio->instance];
	card->driver_name = "vc4-hdmi";
	card->dev = dev;
	card->owner = THIS_MODULE;

	/* :2458-2459. dev_set_drvdata(dev, card) (soc-core.c:2108) lands on this
	 * child, never on the HVS device. A missing codec component parks the
	 * card on ASoC's unbind list and returns 0 (soc-core.c:1901-1904); it
	 * binds when hdmi-codec probes. */
	snd_soc_card_set_drvdata(card, priv);
	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "Could not register sound card\n");

	pigra_verbose(dev_info, dev,
		      "pigra-drm: HDMI%u audio card %s registered, MAI DMA %pad\n",
		      audio->instance, card->name, &priv->dma_data.addr);
	return 0;
}

static struct platform_driver pigra_hdmi_audio_driver = {
	.probe = pigra_hdmi_audio_probe,
	.driver = {
		.name = PIGRA_HDMI_AUDIO_DRV_NAME,
	},
};

/* Registered once per module, from module init/exit (mod_main.rs), like any
 * platform driver: a per-bind registration could outlive the module after a
 * failed rebind. */
int pigra_drm_hdmi_audio_driver_register(void)
{
	return platform_driver_register(&pigra_hdmi_audio_driver);
}

void pigra_drm_hdmi_audio_driver_unregister(void)
{
	platform_driver_unregister(&pigra_hdmi_audio_driver);
}

/* Unregister @audio's child if it still has one. Its unbind releases, in devm
 * LIFO order, the card, the hdmi-codec device, the CPU DAI and the PCM;
 * snd_card_free waits for open PCM files. */
static void pigra_hdmi_audio_remove(struct pigra_hdmi_audio *audio)
{
	if (!audio->pdev)
		return;
	pigra_verbose(pr_info, "pigra-drm: HDMI%u audio child %s removed\n",
		      audio->instance, dev_name(&audio->pdev->dev));
	platform_device_unregister(audio->pdev);
	audio->pdev = NULL;
}

/* See hdmi_audio_shim.h. Both callers act for the current bind: PinnedDrop
 * tears it down, and probe's error path for a failed drm_dev_register runs
 * after its modeset_init. Its children are the only ones left; an instance
 * without audio has no pdev. */
void pigra_drm_hdmi_audio_unbind(void)
{
	struct pigra_hdmi_audio *audio;
	unsigned int i;

	for (i = 0; i < PIGRA_HDMI_AUDIO_NUM_INSTANCES; i++) {
		audio = pigra_drm_bind_audio(i);
		if (audio)
			pigra_hdmi_audio_remove(audio);
	}
}

/* drmres_release_t (include/drm/drm_managed.h:45). @arg is this bind's own
 * state. Its child is normally gone already (unbind, or a drm_dev_register
 * failure); the removal here is for a probe that fails before
 * drm_dev_register, where the drop of drm_dev is the last put and runs this
 * before any HDMI bank or clock drops. */
static void pigra_hdmi_audio_release(struct drm_device *drm, void *arg)
{
	struct pigra_hdmi_audio *audio = arg;

	(void)drm;
	pigra_hdmi_audio_remove(audio);
	if (audio->hdmi_dev) {
		put_device(audio->hdmi_dev);	/* of_find_device_by_node ref */
		audio->hdmi_dev = NULL;
	}
	audio->conn = NULL;
	mutex_destroy(&audio->lock);
}

/* See hdmi_audio_shim.h. The head of vc4_hdmi_audio_init (:2325-2360). */
int pigra_drm_hdmi_audio_init(struct drm_device *drm,
			      struct pigra_hdmi_audio *audio, u32 instance,
			      struct drm_connector *conn,
			      const char *compatible)
{
	struct platform_device *hdmi_pdev;
	struct platform_device *pdev;
	struct device_node *np;
	int len;
	int ret;

	if (instance >= PIGRA_HDMI_AUDIO_NUM_INSTANCES || !audio || !conn)
		return -EINVAL;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np) {
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s not found — no HDMI%u audio\n",
			      compatible, instance);
		return 0;
	}
	/*
	 * Deviation DEV-73: a node disabled in DT (vc4-kms-v3d-pi5 `nohdmiN`)
	 * has no platform device (drivers/of/platform.c:161-163). vc4 then
	 * binds no HDMIn at all (vc4_drv.c:265-282); this driver keeps the head
	 * and goes without its audio, as for a missing node above, instead of
	 * failing the bind.
	 */
	if (!of_device_is_available(np)) {
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: DT node %s disabled — no HDMI%u audio\n",
			      compatible, instance);
		of_node_put(np);
		return 0;
	}
	if (!of_find_property(np, "dmas", &len) || !len) {	/* :2356-2360 */
		dev_warn(drm->dev,
			 "'dmas' DT property is missing or empty, no HDMI audio\n");
		of_node_put(np);
		return 0;
	}
	hdmi_pdev = of_find_device_by_node(np);	/* takes a device ref */
	of_node_put(np);
	if (!hdmi_pdev) {
		/* deviation DEV-73, as the disabled node above */
		pigra_verbose(dev_info, drm->dev,
			      "pigra-drm: HDMI%u has no platform device — no HDMI%u audio\n",
			      instance, instance);
		return 0;
	}

	/* @audio is this bind's (struct pigra_drm_bind), freed by drmm after
	 * every action of the bind, the release below included. */
	mutex_init(&audio->lock);
	audio->conn = conn;
	audio->hdmi_dev = &hdmi_pdev->dev;
	audio->instance = instance;
	/* Registered before anything it undoes, so a partial failure below
	 * is unwound by the same action (drmm_add_action_or_reset runs it at
	 * once if the registration itself fails). */
	ret = drmm_add_action_or_reset(drm, pigra_hdmi_audio_release, audio);
	if (ret)
		return ret;

	/* Probes synchronously against the driver registered at module init. A
	 * deferred probe (the dma40 channel not ready, for example) retries on
	 * its own; it does not fail the bind. PLATFORM_DEVID_AUTO as the
	 * hdmi-codec child of drm_connector_hdmi_audio_init
	 * (drm_hdmi_audio_helper.c:184-186): the name can never collide with a
	 * child of another bind. The state travels as platform data (the pointer
	 * value is copied, platform.c:956, :693 kmemdup). */
	pdev = platform_device_register_data(drm->dev, PIGRA_HDMI_AUDIO_DRV_NAME,
					     PLATFORM_DEVID_AUTO, &audio,
					     sizeof(audio));
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		dev_err(drm->dev,
			"pigra-drm: HDMI%u audio device registration failed: %d\n",
			instance, ret);
		return ret;
	}
	audio->pdev = pdev;
	return 0;
}
