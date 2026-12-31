/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * pigra_iommu — shared declarations between iommu_shim.c and the Rust
 * thunks in ffi.rs. The pigra_iommu_rs_* structs below are `#[repr(C)]`
 * mirrors of ffi.rs `PigraIommuRs{Cfg,Dt,Info}`; keep the field order
 * identical on both sides.
 *
 * Driver structs follow 7.4 drivers/iommu/bcm2712-iommu.c (:108-137) and
 * bcm2712-iommu-cache.c (:24-28).
 */

#ifndef _PIGRA_IOMMU_SHIM_H
#define _PIGRA_IOMMU_SHIM_H

#include <linux/atomic.h>
#include <linux/generic_pt/iommu.h>
#include <linux/iommu.h>
#include <linux/spinlock.h>
#include <linux/types.h>

/* ffi.rs PigraIommuRsCfg: the aperture fields of struct bcm2712_iommu
 * (bcm2712-iommu.c:118-125) + bcm2712_iommu_va_base() (:232-236). */
struct pigra_iommu_rs_cfg {
	u64 aperture_base;	/* translated window starts here; 0 = no pass-through */
	u64 aperture_size;
	u64 dma_iova_offset;	/* DMA addresses are this far above the window */
	u64 va_base;		/* aperture_base + dma_iova_offset: page-table VA 0 */
};

/* ffi.rs PigraIommuRsDt: of_property_read_u64 results (:636-643). */
struct pigra_iommu_rs_dt {
	bool has_aperture_base;
	bool has_aperture_size;
	bool has_dma_iova_offset;
	u64 aperture_base;
	u64 aperture_size;
	u64 dma_iova_offset;
};

/* ffi.rs PigraIommuRsInfo: decoded MMMU_DEBUG_INFO (:160-178). */
struct pigra_iommu_rs_info {
	u32 debug_info;
	u32 pa_width;		/* bits: the DMA mask (:168) */
	u8 bigpage_lg2;		/* ilog2(bigpage_size), 0 = none (:172-174, :481-482) */
	u8 superpage_lg2;	/* ilog2(superpage_size), 0 = none (:176-178, :483-484) */
	bool bypass_4m;		/* :170 */
};

/* Event counters, debugfs pigra_iommu/<dev>/stats
 * (deviation DEV-105). */
struct pigra_iommu_stats {
	atomic64_t maps;		/* map_range calls that succeeded */
	atomic64_t map_err;		/* map_range calls that returned an errno */
	atomic64_t unmaps;		/* unmap_range calls */
	atomic64_t sync_bulk;		/* full TLB clears made by sync_range */
	atomic64_t sync_lines;		/* shoot-downs made by sync_range */
	atomic64_t sync_err;		/* sync_range polls that timed out */
	atomic64_t cache_flushes;	/* shared MMUC flushes made for this IOMMU */
	atomic64_t cache_flush_err;	/* of those, FLUSHING did not clear */
};

/* bcm2712-iommu-cache.c:24-28 + the resource size the Rust bank bounds-checks. */
struct pigra_iommu_cache {
	struct device *dev;
	spinlock_t hw_lock;
	void __iomem *reg_base;
	resource_size_t reg_size;
};

/* bcm2712-iommu.c:109-127. The aperture fields live in .cfg and the
 * DEBUG_INFO-derived ones in .info (shared with Rust); reg_size, stats,
 * debugfs are pigra-only. */
struct pigra_iommu {
	struct device *dev;
	struct iommu_device iommu;
	struct pigra_iommu_domain *domain;	/* the live paging domain, or NULL */
	struct pigra_iommu_cache *cache;
	void __iomem *reg_base;
	resource_size_t reg_size;
	spinlock_t hw_lock;
	struct pigra_iommu_rs_info info;
	struct pigra_iommu_rs_cfg cfg;
	struct pigra_iommu_stats stats;
	struct dentry *debugfs;
};

/* bcm2712-iommu.c:129-138 */
struct pigra_iommu_domain {
	union {
		struct iommu_domain base;
		struct pt_iommu_bcm2712 pt;
	};
	struct pigra_iommu *mmu;
	void *default_page;
	const struct pt_iommu_ops *pt_ops;
	struct pt_iommu_ops offset_pt_ops;
};
/* The alias generic_pt requires of the union (include/linux/generic_pt/iommu.h:278-292). */
PT_IOMMU_CHECK_DOMAIN(struct pigra_iommu_domain, pt.iommu, base);

/* Module entry points, called from mod_main.rs. */
int pigra_iommu_shim_register(void);
void pigra_iommu_shim_unregister(void);

/* Rust thunks (ffi.rs). */
void pigra_iommu_rs_config_from_dt(const struct pigra_iommu_rs_dt *dt,
				   struct pigra_iommu_rs_cfg *out);
int pigra_iommu_rs_read_info(void __iomem *reg, size_t reg_size,
			     struct pigra_iommu_rs_info *out);
int pigra_iommu_rs_probe_init(void __iomem *reg, size_t reg_size);
int pigra_iommu_rs_attach_program(void __iomem *reg, size_t reg_size,
				  const struct pigra_iommu_rs_cfg *cfg,
				  bool bypass_4m, u64 pt_base, u64 default_page_pa);
int pigra_iommu_rs_tlb_clear(void __iomem *reg, size_t reg_size);
int pigra_iommu_rs_sync_tlb(void __iomem *reg, size_t reg_size,
			    const struct pigra_iommu_rs_cfg *cfg, u64 iova,
			    u64 size);
int pigra_iommu_rs_disable(void __iomem *reg, size_t reg_size);
int pigra_iommu_rs_cache_flush(void __iomem *reg, size_t reg_size);

/* pigra_iommu_rs_sync_tlb success codes (ffi.rs SYNC_*); < 0 is an errno. */
#define PIGRA_IOMMU_SYNC_BULK  1
#define PIGRA_IOMMU_SYNC_LINES 2

#endif
