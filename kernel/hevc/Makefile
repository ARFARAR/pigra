# SPDX-License-Identifier: GPL-2.0

# In-tree gated by `config MEDIA_PIGRA_HEVC` in Kconfig; out-of-tree builds
# (`make M=$PWD modules`) fall back to obj-m unconditionally.
obj-$(CONFIG_MEDIA_PIGRA_HEVC) += pigra_hevc.o
ifneq ($(KBUILD_EXTMOD),)
obj-m += pigra_hevc.o
endif

# Composite: the Rust crate root (mod_main.rs, because an object must not have
# the module's own name), the C V4L2 shim (rust/kernel has no V4L2 bindings) and
# the runtime PM shim.
pigra_hevc-y := mod_main.o v4l2_shim.o pm_shim.o
