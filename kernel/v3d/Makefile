# SPDX-License-Identifier: GPL-2.0

# In-tree gated by `config DRM_PIGRA_V3D` in Kconfig; out-of-tree builds
# (`make M=$PWD modules`) fall back to obj-m unconditionally.
obj-$(CONFIG_DRM_PIGRA_V3D) += pigra_v3d.o
ifneq ($(KBUILD_EXTMOD),)
obj-m += pigra_v3d.o
endif

# Composite: Rust entry (mod_main.rs: a part cannot carry the module's own
# name) + C shims for the kernel APIs that have no Rust bindings, such as
# <linux/reset.h> (reset_shim.c) and runtime PM (pm_runtime_shim.c).
pigra_v3d-y := mod_main.o reset_shim.o pm_runtime_shim.o pm_ops_shim.o prime_shim.o shmem_shim.o syncobj_shim.o resv_wait_shim.o fence_shim.o wq_shim.o stats_shim.o live_shim.o
# drm_sched bridge (needs gpu-sched.ko and drm_exec.ko).
pigra_v3d-y += sched_shim.o
# drm_dbg for Rust callers (it has no Rust binding).
pigra_v3d-y += drm_dbg_shim.o
