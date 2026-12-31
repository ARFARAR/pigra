// SPDX-License-Identifier: GPL-2.0-only
/*
 * pigra_iommu C glue: function-by-function port of
 *   drivers/iommu/bcm2712-iommu.c        (666 lines)
 *   drivers/iommu/bcm2712-iommu-cache.c  (84 lines)
 * of rpi-7.4.y 29a1ac82. Every retained statement carries its upstream line
 * in that commit as `:NNN` (iommu) or `cache.c:NNN`. The line numbers in this
 * header are those of rpi-7.4.y d9a4bcd7.
 *
 * Split:
 *  - The page table is upstream's own: the built-in generic_pt `bcm2712`
 *    format (drivers/iommu/generic_pt/fmt/iommu_bcm2712.c, selected by
 *    BCM2712_IOMMU=y, drivers/iommu/Kconfig:390-396), called through its GPL
 *    exports pt_iommu_bcm2712_{init,hw_info,iova_to_phys}
 *    (generic_pt/iommu_pt.h:235, iommu_pt.h:1332, iommu_pt.h:1346) exactly
 *    as bcm2712-iommu.c calls them. The IOMMU core drives map/unmap through
 *    the domain's pt_iommu_ops (iommu.c:2692-2694, iommu.c:2793-2794), here
 *    the va_base-rebasing wrappers of bcm2712-iommu.c:404-436.
 *  - Rust (ffi.rs -> crates/pigra-iommu): every register access — the probe
 *    writes (bcm2712-iommu.c:180-189), the attach programming
 *    (bcm2712-iommu.c:250-292),
 *    the TLB clear (:224-228), the shoot-down and the 1 MiB sync policy
 *    (:324-347, :363-369), the disable (:205, :296, :458), the DEBUG_INFO
 *    decode (:175-193), the DT aperture arithmetic (:625-643) — and the
 *    cache flush (cache.c:40-45).
 *  - C (here): the two platform drivers, iommu_ops / iommu_domain_ops, the
 *    generic_pt calls, the locks, iommu registration, debugfs.
 *
 * Deviations from upstream (each also named at its site):
 *  DEV-49  .owner = THIS_MODULE in iommu_ops: iommu_device_register() refuses
 *          module-resident ops without an owner (iommu.c:294-296).
 *  DEV-50  remove() unregisters what probe registered; upstream is built in
 *          and has no remove.
 *  DEV-51  every log line carries the "pigra_iommu: " prefix.
 *  DEV-69  a DEBUG_INFO that fails upstream's WARN_ON, and a failed
 *          dma_set_mask_and_coherent, refuse probe.
 *  DEV-105 the module's own names: compatibles brcm,pigra-iommu{,c}, drivers
 *          pigra-iommu{,-cache}, debugfs pigra_iommu/<dev>/stats.
 */

#include "iommu_shim.h"
#include "dma-iommu.h"
#include "iommu-pages.h"

#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "../common/verbose.h"

/* The generic_pt entry points are exported into this namespace
 * (generic_pt/iommu_pt.h:235, :1332, :1346). */
MODULE_IMPORT_NS("GENERIC_PT_IOMMU");

PIGRA_DEFINE_VERBOSE_PARAM("log the hardware description read at probe");

/* BCM2712 IOMMU is organized around 4Kbyte pages (:40-46) */
#define IOMMU_PAGE_SHIFT       12
/* A PTE is 4 bytes */
#define PTE_SIZE_SHIFT         2
/* L1/L2 table sizing (IOMMU hardware pages): 1024 entries per page */
#define PTES_PER_IOPG_SHIFT    (IOMMU_PAGE_SHIFT - PTE_SIZE_SHIFT)
/* PTEs encode a 25-bit output address PFN (:490) */
#define PTE_PFN_BITS           25

static struct dentry *pigra_iommu_debugfs_root;

/* ---------------------------------------------------------------- cache.c */

/* cache.c:34-50. Also counts, into the calling IOMMU's stats, every flush and
 * every one whose poll ran out (debugfs, DEV-105). */
static void pigra_iommu_cache_flush(struct pigra_iommu_cache *cache,
				    struct pigra_iommu_stats *stats)
{
	int ret;

	scoped_guard(spinlock_irqsave, &cache->hw_lock)		/* cache.c:39 */
		/* cache.c:40-45: ENABLE|FLUSH, poll FLUSHING (Rust) */
		ret = pigra_iommu_rs_cache_flush(cache->reg_base, cache->reg_size);

	atomic64_inc(&stats->cache_flushes);
	if (ret) {							/* cache.c:48 */
		atomic64_inc(&stats->cache_flush_err);
		dev_err_ratelimited(cache->dev, "pigra_iommu: cache flush timed out\n"); /* cache.c:49 */
	}
}

/* cache.c:52-69 */
static int pigra_iommu_cache_probe(struct platform_device *pdev)
{
	struct pigra_iommu_cache *cache;
	struct resource *res;

	cache = devm_kzalloc(&pdev->dev, sizeof(*cache), GFP_KERNEL);	/* cache.c:56 */
	if (!cache)
		return -ENOMEM;

	cache->dev = &pdev->dev;					/* cache.c:60 */
	spin_lock_init(&cache->hw_lock);				/* cache.c:61 */

	/* cache.c:63-65. devm_platform_ioremap_resource is this call with a
	 * NULL res (drivers/base/platform.c:122-126); res gives the size the
	 * Rust bank bounds-checks. */
	cache->reg_base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(cache->reg_base))
		return PTR_ERR(cache->reg_base);
	cache->reg_size = resource_size(res);

	platform_set_drvdata(pdev, cache);				/* cache.c:67 */
	return 0;
}

/* ---------------------------------------------------------------- iommu.c */

/* :151-155 */
static struct pigra_iommu_domain *to_pigra_domain(struct iommu_domain *domain)
{
	return container_of(domain, struct pigra_iommu_domain, base);
}

/* :192-203 */
static int pigra_iommu_identity_attach(struct iommu_domain *identity_domain,
				       struct device *dev,
				       struct iommu_domain *old)
{
	struct pigra_iommu *mmu = dev_iommu_priv_get(dev);

	guard(spinlock_irqsave)(&mmu->hw_lock);			/* :198 */
	/* :199 (Rust); an errno is a refused MMIO window, logged by the thunk */
	pigra_iommu_rs_disable(mmu->reg_base, mmu->reg_size);
	mmu->domain = NULL;					/* :200 */

	return 0;
}

/* :205-210 */
static struct iommu_domain pigra_iommu_identity_domain = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &(const struct iommu_domain_ops) {
		.attach_dev = pigra_iommu_identity_attach,
	},
};

/* :212-223 */
static int pigra_iommu_clear_and_enable(struct pigra_iommu *mmu)
	__must_hold(&mmu->hw_lock)
{
	pigra_iommu_cache_flush(mmu->cache, &mmu->stats);		/* :217 */
	/* :218-222: OPERATING_FLAGS | TLB_CLEAR, poll TLB_CLEARING (Rust) */
	return pigra_iommu_rs_tlb_clear(mmu->reg_base, mmu->reg_size);
}

/* :226-230 bcm2712_iommu_va_base() is mmu->cfg.va_base, computed with the
 * aperture at probe (Rust). */

/* :232-309 */
static int pigra_iommu_attach_dev(struct iommu_domain *domain,
				  struct device *dev,
				  struct iommu_domain *old)
{
	struct pigra_iommu *mmu = dev_iommu_priv_get(dev);
	struct pigra_iommu_domain *mydomain = to_pigra_domain(domain);
	struct pt_iommu_bcm2712_hw_info info;
	int ret = 0;

	/* all attached devices must belong to the same IOMMU instance */
	if (mydomain->mmu != mmu)					/* :243-244 */
		return -EINVAL;

	scoped_guard(spinlock_irqsave, &mmu->hw_lock) {			/* :246 */
		if (mmu->domain == mydomain)				/* :247-248 */
			break;

		/* :266. Upstream calls it between the ADDR_CAP and PT_PA_BASE
		 * writes; it reads the domain's top table and touches no
		 * register, so taking it first changes no write. */
		pt_iommu_bcm2712_hw_info(&mydomain->pt, &info);
		/* :250-292 ADDR_CAP, PT_PA_BASE, BYPASS_START/END, ILLEGAL_ADR
		 * (Rust); the default page as :288-289 */
		ret = pigra_iommu_rs_attach_program(mmu->reg_base, mmu->reg_size,
						    &mmu->cfg, mmu->info.bypass_4m,
						    info.pt_base,
						    virt_to_phys(mydomain->default_page));
		if (!ret)
			ret = pigra_iommu_clear_and_enable(mmu);	/* :294 */
		if (ret) {						/* :295 */
			pigra_iommu_rs_disable(mmu->reg_base, mmu->reg_size); /* :296 */
			mmu->domain = NULL;				/* :297 */
			break;
		}

		mmu->domain = mydomain;					/* :301 */
	}

	if (ret)							/* :304-306 */
		dev_err_ratelimited(mmu->dev,
				    "pigra_iommu: TLB clear timed out during attach\n");

	return ret;
}

/* :336-364. iova is a page-table VA. */
static int pigra_iommu_sync_range(struct iommu_domain *domain,
				  unsigned long iova, size_t size)
{
	struct pigra_iommu_domain *mydomain = to_pigra_domain(domain);
	struct pigra_iommu *mmu = mydomain->mmu;
	int ret = 0;

	if (!size)							/* :343-344 */
		return 0;

	scoped_guard(spinlock_irqsave, &mmu->hw_lock) {			/* :346 */
		if (mmu->domain != mydomain)				/* :347-348 */
			return 0;

		/* :350-356. Both arms flush the shared cache first (:217 inside
		 * clear_and_enable, :354), then a full TLB clear from 1 MiB or a
		 * shoot-down of the range (Rust). */
		pigra_iommu_cache_flush(mmu->cache, &mmu->stats);
		ret = pigra_iommu_rs_sync_tlb(mmu->reg_base, mmu->reg_size,
					      &mmu->cfg, iova, size);
	}

	switch (ret) {
	case PIGRA_IOMMU_SYNC_BULK:
		atomic64_inc(&mmu->stats.sync_bulk);
		return 0;
	case PIGRA_IOMMU_SYNC_LINES:
		atomic64_inc(&mmu->stats.sync_lines);
		return 0;
	default:							/* :359-361 */
		atomic64_inc(&mmu->stats.sync_err);
		dev_err_ratelimited(mmu->dev,
				    "pigra_iommu: TLB sync timed out (size=%#zx)\n", size);
		return ret;						/* :363 */
	}
}

/* :366-372 */
static void pigra_iommu_sync(struct iommu_domain *domain,
			     struct iommu_iotlb_gather *gather)
{
	pigra_iommu_sync_range(domain, gather->start,
			       gather->end - gather->start + 1);
	iommu_put_pages_list(&gather->freelist);	/* tables generic_pt freed */
}

/* :374-381 */
static int pigra_iommu_sync_map(struct iommu_domain *domain,
				unsigned long iova, size_t size)
{
	struct pigra_iommu *mmu = to_pigra_domain(domain)->mmu;

	return pigra_iommu_sync_range(domain, iova - mmu->cfg.va_base, size);
}

/* :383-389 */
static void pigra_iommu_sync_all(struct iommu_domain *domain)
{
	size_t aperture_size = domain->geometry.aperture_end -
			       domain->geometry.aperture_start + 1;

	pigra_iommu_sync_range(domain, 0, aperture_size);
}

/*
 * :391-400. The page table covers VAs from 0, but the domain aperture starts
 * at va_base, so rebase IOVAs on the way in. The IOTLB gather is therefore
 * filled with page table VAs.
 */
static struct pigra_iommu_domain *to_pigra_domain_pt(struct pt_iommu *iommu_table)
{
	return container_of(iommu_table, struct pigra_iommu_domain, pt.iommu);
}

/* :402-412 + the maps / map_err counters (debugfs, DEV-105) */
static int pigra_iommu_map_range(struct pt_iommu *iommu_table,
				 dma_addr_t iova, phys_addr_t paddr,
				 dma_addr_t len, unsigned int prot,
				 gfp_t gfp, size_t *mapped)
{
	struct pigra_iommu_domain *mydomain = to_pigra_domain_pt(iommu_table);
	int ret;

	ret = mydomain->pt_ops->map_range(iommu_table,
					  iova - mydomain->mmu->cfg.va_base,
					  paddr, len, prot, gfp, mapped);
	atomic64_inc(ret ? &mydomain->mmu->stats.map_err : &mydomain->mmu->stats.maps);
	return ret;
}

/* :414-423 + the unmaps counter (debugfs, DEV-105) */
static size_t pigra_iommu_unmap_range(struct pt_iommu *iommu_table,
				      dma_addr_t iova, dma_addr_t len,
				      struct iommu_iotlb_gather *iotlb_gather)
{
	struct pigra_iommu_domain *mydomain = to_pigra_domain_pt(iommu_table);

	atomic64_inc(&mydomain->mmu->stats.unmaps);
	return mydomain->pt_ops->unmap_range(iommu_table,
					     iova - mydomain->mmu->cfg.va_base,
					     len, iotlb_gather);
}

/* :425-436 */
static phys_addr_t pigra_iommu_iova_to_phys(struct iommu_domain *domain,
					    dma_addr_t iova)
{
	struct pigra_iommu *mmu = to_pigra_domain(domain)->mmu;

	if (iova < domain->geometry.aperture_start ||
	    iova > domain->geometry.aperture_end)
		return 0;

	return pt_iommu_bcm2712_iova_to_phys(domain, iova - mmu->cfg.va_base);
}

/* :438-454 */
static void pigra_iommu_domain_free(struct iommu_domain *domain)
{
	struct pigra_iommu_domain *mydomain = to_pigra_domain(domain);
	struct pigra_iommu *mmu = mydomain->mmu;

	scoped_guard(spinlock_irqsave, &mmu->hw_lock) {
		if (mmu->domain == mydomain) {
			/* :445 (Rust); an errno is logged by the thunk */
			pigra_iommu_rs_disable(mmu->reg_base, mmu->reg_size);
			mmu->domain = NULL;
		}
	}

	pt_iommu_deinit(&mydomain->pt.iommu);
	if (mydomain->default_page)
		iommu_free_pages(mydomain->default_page);
	kfree(mydomain);
}

/* :456-463 */
static const struct iommu_domain_ops pigra_iommu_paging_domain_ops = {
	.iova_to_phys	 = pigra_iommu_iova_to_phys,
	.attach_dev	 = pigra_iommu_attach_dev,
	.iotlb_sync      = pigra_iommu_sync,
	.iotlb_sync_map  = pigra_iommu_sync_map,
	.flush_iotlb_all = pigra_iommu_sync_all,
	.free		 = pigra_iommu_domain_free,
};

/* :465-518 */
static struct iommu_domain *pigra_iommu_domain_alloc(struct device *dev)
{
	struct pigra_iommu *mmu = dev_iommu_priv_get(dev);
	struct pigra_iommu_domain *domain;
	struct pt_iommu_bcm2712_cfg cfg = {};
	int ret;

	domain = kzalloc_obj(*domain);					/* :472 */
	if (!domain)
		return NULL;

	domain->mmu = mmu;						/* :476 */
	domain->pt.iommu.iommu_device = mmu->dev;			/* :477 */
	cfg.common.features = BIT(PT_FEAT_DMA_INCOHERENT);		/* :478 */

	/* Bigpage and superpage sizes are typically 64K and 1M, but may vary:
	 * :480-484, ilog2 of the sizes :172-178 derives (Rust decode) */
	cfg.bigpage_lg2 = mmu->info.bigpage_lg2;
	cfg.superpage_lg2 = mmu->info.superpage_lg2;

	/* 2-level format: 10-bit L1 + 10-bit L2 + 12-bit page offset */
	cfg.common.hw_max_vasz_lg2 =
		(2 * PTES_PER_IOPG_SHIFT) + IOMMU_PAGE_SHIFT;		/* :487-488 */

	/* PTEs encode a 25-bit output address PFN */
	cfg.common.hw_max_oasz_lg2 = PTE_PFN_BITS + IOMMU_PAGE_SHIFT;	/* :491 */

	ret = pt_iommu_bcm2712_init(&domain->pt, &cfg, GFP_KERNEL);	/* :493 */
	if (ret)
		goto err;

	domain->base.geometry.aperture_start = mmu->cfg.va_base;	/* :497 */
	domain->base.geometry.aperture_end = mmu->cfg.va_base +
					     mmu->cfg.aperture_size - 1; /* :498-499 */

	domain->pt_ops = domain->pt.iommu.ops;				/* :501 */
	domain->offset_pt_ops = *domain->pt_ops;			/* :502 */
	domain->offset_pt_ops.map_range = pigra_iommu_map_range;	/* :503 */
	domain->offset_pt_ops.unmap_range = pigra_iommu_unmap_range;	/* :504 */
	domain->pt.iommu.ops = &domain->offset_pt_ops;			/* :505 */

	/* Set up a default (error) page used to catch illegal reads/writes */
	domain->default_page = iommu_alloc_pages_sz(GFP_KERNEL, PAGE_SIZE); /* :508 */
	if (!domain->default_page)
		goto err;

	domain->base.ops = &pigra_iommu_paging_domain_ops;		/* :512 */
	return &domain->base;

err:
	pigra_iommu_domain_free(&domain->base);				/* :516 */
	return NULL;
}

/* :520-527 */
static struct pigra_iommu *pigra_iommu_get_by_fwnode(struct fwnode_handle *fwnode)
{
	struct device *dev __free(put_device) =
		bus_find_device_by_fwnode(&platform_bus_type, fwnode);

	return dev ? dev_get_drvdata(dev) : NULL;
}

/* :529-544 */
static struct iommu_device *pigra_iommu_probe_device(struct device *dev)
{
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct pigra_iommu *mmu;

	if (!fwspec || !fwspec->iommu_fwnode)
		return ERR_PTR(-ENODEV);

	mmu = pigra_iommu_get_by_fwnode(fwspec->iommu_fwnode);
	if (!mmu)
		return ERR_PTR(-ENODEV);

	dev_iommu_priv_set(dev, mmu);

	return &mmu->iommu;
}

/* :546-550 */
static int pigra_iommu_of_xlate(struct device *dev,
				const struct of_phandle_args *args)
{
	return iommu_fwspec_add_ids(dev, args->args, 0);
}

/* :552-559 + DEV-49 */
static const struct iommu_ops pigra_iommu_ops = {
	.identity_domain     = &pigra_iommu_identity_domain,
	.domain_alloc_paging = pigra_iommu_domain_alloc,
	.probe_device        = pigra_iommu_probe_device,
	.device_group        = generic_single_device_group,
	.get_resv_regions    = iommu_dma_get_resv_regions,
	.of_xlate            = pigra_iommu_of_xlate,
	.owner               = THIS_MODULE,	/* DEV-49: iommu.c:294-296 */
};

/* debugfs pigra_iommu/<dev>/stats — DEV-105 */
static int pigra_iommu_stats_show(struct seq_file *m, void *unused)
{
	struct pigra_iommu *mmu = m->private;

	seq_printf(m, "maps %lld\n", atomic64_read(&mmu->stats.maps));
	seq_printf(m, "map_err %lld\n", atomic64_read(&mmu->stats.map_err));
	seq_printf(m, "unmaps %lld\n", atomic64_read(&mmu->stats.unmaps));
	seq_printf(m, "sync_bulk %lld\n", atomic64_read(&mmu->stats.sync_bulk));
	seq_printf(m, "sync_lines %lld\n", atomic64_read(&mmu->stats.sync_lines));
	seq_printf(m, "sync_err %lld\n", atomic64_read(&mmu->stats.sync_err));
	seq_printf(m, "cache_flushes %lld\n", atomic64_read(&mmu->stats.cache_flushes));
	seq_printf(m, "cache_flush_err %lld\n", atomic64_read(&mmu->stats.cache_flush_err));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pigra_iommu_stats);

/* DEV-105: only the compatible the overlay puts on the nodes; upstream's
 * brcm,bcm2712-iommu (:561-564) belongs to the built-in driver, whose
 * generic_pt format this module needs (Kconfig: depends on IOMMU_PT_BCM2712). */
static const struct of_device_id pigra_iommu_of_match[] = {
	{ .compatible = "brcm,pigra-iommu" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pigra_iommu_of_match);

/* :566-589 */
static int pigra_iommu_init_cache(struct pigra_iommu *mmu,
				  struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	struct device_node *cache_np __free(device_node) =
		of_parse_phandle(dev->of_node, "brcm,iommu-cache", 0);
	if (!cache_np)
		return dev_err_probe(dev, -ENOENT,
				     "pigra_iommu: missing brcm,iommu-cache property\n");

	struct platform_device *cache_pdev __free(platform_device_put) =
		of_find_device_by_node(cache_np);
	if (!cache_pdev)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "pigra_iommu: waiting for cache device\n");

	mmu->cache = platform_get_drvdata(cache_pdev);
	if (!mmu->cache)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "pigra_iommu: waiting for cache driver probe\n");

	return 0;
}

/* :157-190 */
static int pigra_iommu_init(struct pigra_iommu *mmu)
{
	int ret;

	/* :160-178: the DEBUG_INFO read and decode (Rust) */
	ret = pigra_iommu_rs_read_info(mmu->reg_base, mmu->reg_size, &mmu->info);
	/* :163, upstream's dev_dbg */
	pigra_verbose(dev_info, mmu->dev, "pigra_iommu: DEBUG_INFO = 0x%08x\n",
		      mmu->info.debug_info);
	/* :164-166. Upstream WARN_ONs and carries on; refused here (DEV-69) */
	if (ret)
		return ret;

	/* :168. Upstream ignores the result; we refuse on it (DEV-69,
	 * unreachable: a 37-bit mask on dma-direct). */
	ret = dma_set_mask_and_coherent(mmu->dev, DMA_BIT_MASK(mmu->info.pa_width));
	if (ret) {
		dev_err(mmu->dev, "pigra_iommu: dma_set_mask(%u bits) failed: %d\n",
			mmu->info.pa_width, ret);
		return ret;
	}

	/* :170-178 are mmu->info.{bypass_4m,bigpage_lg2,superpage_lg2}.
	 * :180-189 Disable MMU and clear sticky flags; 2-level mode (Rust). */
	return pigra_iommu_rs_probe_init(mmu->reg_base, mmu->reg_size);
}

/* :591-652 */
static int pigra_iommu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pigra_iommu_rs_dt dt = {};
	struct pigra_iommu *mmu;
	struct resource *res;
	int ret;

	mmu = devm_kzalloc(dev, sizeof(*mmu), GFP_KERNEL);		/* :597 */
	if (!mmu)
		return -ENOMEM;

	mmu->dev = dev;							/* :601 */
	spin_lock_init(&mmu->hw_lock);					/* :602 */

	/* :604-606; the _get_and_ form as in the cache probe */
	mmu->reg_base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mmu->reg_base))
		return PTR_ERR(mmu->reg_base);
	mmu->reg_size = resource_size(res);

	ret = pigra_iommu_init_cache(mmu, pdev);			/* :608-610 */
	if (ret)
		return ret;

	/*
	 * :612-630. The aperture base may be any multiple of 4GB; when it is
	 * zero, pass-through is disabled. Its size may be any multiple of 256MB
	 * up to 4GB. "dma-iova-offset" is added to all DMA addresses. The DT is
	 * read here, the arithmetic is Rust.
	 */
	dt.has_aperture_base = !of_property_read_u64(dev->of_node, "aperture-base",
						     &dt.aperture_base);
	dt.has_aperture_size = !of_property_read_u64(dev->of_node, "aperture-size",
						     &dt.aperture_size);
	dt.has_dma_iova_offset = !of_property_read_u64(dev->of_node, "dma-iova-offset",
						       &dt.dma_iova_offset);
	pigra_iommu_rs_config_from_dt(&dt, &mmu->cfg);
	if (mmu->cfg.aperture_base || mmu->cfg.dma_iova_offset)	/* :631-635 */
		dev_info(dev, "pigra_iommu: IOVA aperture %#llx..%#llx including DMA offset %#llx\n",
			 mmu->cfg.va_base,
			 mmu->cfg.va_base + mmu->cfg.aperture_size - 1,
			 mmu->cfg.dma_iova_offset);

	platform_set_drvdata(pdev, mmu);				/* :637 */
	ret = pigra_iommu_init(mmu);					/* :638; DEV-69 */
	if (ret)
		return ret;

	ret = iommu_device_sysfs_add(&mmu->iommu, dev, NULL, "%s",
				     dev_name(dev));			/* :640-643 */
	if (ret)
		return ret;

	ret = iommu_device_register(&mmu->iommu, &pigra_iommu_ops, dev); /* :645-649 */
	if (ret) {
		iommu_device_sysfs_remove(&mmu->iommu);
		return ret;
	}

	/* DEV-105 */
	mmu->debugfs = debugfs_create_dir(dev_name(dev), pigra_iommu_debugfs_root);
	debugfs_create_file("stats", 0444, mmu->debugfs, mmu, &pigra_iommu_stats_fops);
	return 0;							/* :651 */
}

/*
 * DEV-50: upstream is built in and has no remove (:654-661). Undo probe's
 * registrations in reverse order. No register write: rmmod gets here only with
 * no client probed, since each probed client holds a module reference
 * (iommu.c:506) that it drops only after the core freed its group's domains
 * (iommu.c:595-612), and domain_free disables a live domain itself (:443-448).
 * iommu_device_unregister also puts the singleton group (iommu.c:326).
 */
static void pigra_iommu_remove(struct platform_device *pdev)
{
	struct pigra_iommu *mmu = platform_get_drvdata(pdev);

	debugfs_remove_recursive(mmu->debugfs);
	iommu_device_unregister(&mmu->iommu);
	iommu_device_sysfs_remove(&mmu->iommu);
}

/* DEV-105: cache.c:71-74 lists brcm,bcm2712-iommuc, the built-in driver's. */
static const struct of_device_id pigra_iommu_cache_of_match[] = {
	{ .compatible = "brcm,pigra-iommuc" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, pigra_iommu_cache_of_match);

/* cache.c:76-83 */
static struct platform_driver pigra_iommu_cache_driver = {
	.probe = pigra_iommu_cache_probe,
	.driver = {
		.name = "pigra-iommu-cache",
		.of_match_table = pigra_iommu_cache_of_match,
		.suppress_bind_attrs = true,
	},
};

/* :654-661 + remove (DEV-50) */
static struct platform_driver pigra_iommu_driver = {
	.driver	= {
		.name		     = "pigra-iommu",
		.of_match_table	     = pigra_iommu_of_match,
		.suppress_bind_attrs = true,
	},
	.probe	= pigra_iommu_probe,
	.remove	= pigra_iommu_remove,
};

/* Cache first: an IOMMU whose brcm,iommu-cache has no drvdata defers (:584-586). */
static struct platform_driver * const pigra_iommu_drivers[] = {
	&pigra_iommu_cache_driver,
	&pigra_iommu_driver,
};

/* Replaces the two builtin_platform_driver() lines (:662, cache.c:84). */
int pigra_iommu_shim_register(void)
{
	int ret;

	pigra_iommu_debugfs_root = debugfs_create_dir("pigra_iommu", NULL);
	ret = platform_register_drivers(pigra_iommu_drivers,
					ARRAY_SIZE(pigra_iommu_drivers));
	if (ret)
		debugfs_remove_recursive(pigra_iommu_debugfs_root);
	return ret;
}

void pigra_iommu_shim_unregister(void)
{
	platform_unregister_drivers(pigra_iommu_drivers,
				    ARRAY_SIZE(pigra_iommu_drivers));
	debugfs_remove_recursive(pigra_iommu_debugfs_root);
}
