# SPDX-License-Identifier: GPL-2.0

# In-tree gated by `config IOMMU_PIGRA_BCM2712` in Kconfig; out-of-tree builds
# (`make M=$PWD modules`) fall back to obj-m unconditionally.
obj-$(CONFIG_IOMMU_PIGRA_BCM2712) += pigra_iommu.o
ifneq ($(KBUILD_EXTMOD),)
obj-m += pigra_iommu.o
endif

# Composite: Rust entry + register thunks (mod_main.rs, ffi.rs) + C glue
# (iommu_shim.c: platform drivers, iommu_ops, the generic_pt calls, locks).
# Linux 7.4 has no Rust bindings for iommu_ops or generic_pt; rust/kernel/iommu/
# binds io-pgtable only.
pigra_iommu-y := mod_main.o iommu_shim.o

# iommu-pages.h (iommu_alloc_pages_sz / iommu_free_pages /
# iommu_put_pages_list) and dma-iommu.h (iommu_dma_get_resv_regions), both
# included by bcm2712-iommu.c:37-38, are private to drivers/iommu/.
ccflags-y += -I$(srctree)/drivers/iommu
