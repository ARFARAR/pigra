# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_DRM_PIGRA_DRM) += pigra_drm.o
ifneq ($(KBUILD_EXTMOD),)
obj-m += pigra_drm.o
endif

# The Rust entry point plus C shims: drm_simple_display_pipe_init and the
# other modeset helpers have no Rust bindings, so the KMS objects are created
# in C.
pigra_drm-y := mod_main.o modeset_shim.o of_node_shim.o
# HDMI CEC: drm_connector_hdmi_cec_funcs and the cec-rx/tx interrupts.
pigra_drm-y += hdmi_cec_shim.o
# HDMI audio: ASoC card on a child device, dmaengine PCM, hdmi-codec.
pigra_drm-y += hdmi_audio_shim.o
# The pigra-hdmi platform driver, owner of the HDMI devices' runtime PM.
pigra_drm-y += hdmi_pm_shim.o

# Scanout address trace (trace_shim.c and its caller in plane_update.rs), only
# in a build made with `make ... PIGRA_TRACE=1`. A module that merely contains
# a trace_printk() format (section __trace_printk_fmt) makes every insmod run
# trace_printk_init_buffers() (module notifier
# kernel/trace/trace_printk.c:88-100, :52-60, :542-579): the "DEBUG kernel"
# banner, the ring buffer grown to its default size and sched_switch cmdline
# recording, whether or not the call ever executes. The default module
# therefore links no trace code. The one switch also passes
# --cfg=pigra_trace, which compiles the caller in, so the shim and its caller
# are always built together.
ifeq ($(PIGRA_TRACE),1)
pigra_drm-y += trace_shim.o
rustflags-y += --cfg=pigra_trace
endif
