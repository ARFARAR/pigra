/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the page-table arithmetic of pigra-iommu, from Linux 7.2
 * drivers/iommu/bcm2712-iommu.c. (Linux 7.4 builds the tables with generic_pt
 * and has no such code.) All line numbers below are of the 7.2 file.
 *
 * Each function is a stretch of an upstream function with the boundary of the
 * Rust function it is compared with. Locking and DMA synchronisation are left
 * out. Where the code differs from upstream, the comment of the function says
 * so.
 */

#include <stdint.h>
#include <stddef.h>

/* bcm2712-iommu.c:83, :85, :105-111 */
#define MMMU_PTE_PAGESIZE_MASK	((uint32_t)0xC0000000u)
#define MMMU_PTE_PFN_MASK       ((uint32_t)0x0FFFFFFFu)  /* a literal in bcm2712-iommu.c:489 */
#define MMMU_PTE_VALID          ((uint32_t)(1u << 28))   /* bcm2712-iommu.c:85 */
#define IOMMU_PAGE_SHIFT	12
#define IOMMU_PAGEWORDS_SHIFT	(IOMMU_PAGE_SHIFT - 2)
#define IOMMU_PAGE_SIZE         (1u << IOMMU_PAGE_SHIFT)
#define IOMMU_HUGEPAGE_SHIFT	(IOMMU_PAGE_SHIFT + IOMMU_PAGEWORDS_SHIFT)
/*
 * bcm2712-iommu.c:108 defines LX_PAGEWORDS_SHIFT as PAGE_SHIFT - 2, a
 * compile-time value. Here it is the argument `lx_pagewords_shift`, so that the
 * tests cover 10 (4 KiB kernel pages) and 12 (16 KiB, the Pi 5 kernel).
 * PAGE_SHIFT for the top-table loop (:302-303) is `lx_pagewords_shift + 2`.
 */
#define LX_PAGEWORDS_SHIFT      (lx_pagewords_shift)
#define LX_PAGEWORDS_MASK       ((1u << LX_PAGEWORDS_SHIFT) - 1u)
#define PAGE_SHIFT              (lx_pagewords_shift + 2u)

/*
 * The Linux values, named here because <errno.h> of the host may have others.
 *   CREF_ENOENT  no mapping (iova_to_phys)
 *   CREF_EINVAL  bad argument (PFN overflow, outside the aperture)
 *   CREF_ENOMEM  an index past the L2 tables or the top table
 */
#define CREF_ENOENT (-2)
#define CREF_EINVAL (-22)
#define CREF_ENOMEM (-12)

/*
 * FIELD_PREP(mask, value) for the one mask used here, MMMU_PTE_PAGESIZE_MASK,
 * whose lowest bit is 30.
 */
#define CREF_FIELD_PREP(mask, value) \
	(((uint32_t)(value) << 30) & (mask))

/*
 * The page-size bits of bcm2712_iommu_map, bcm2712-iommu.c:318-323. Upstream
 * ORs them into `entry`; this function returns them, 0 for a 4 KiB page, as
 * `pigra_iommu::pt::page_size_bits` does.
 */
uint32_t pigra_cref_iommu_page_size_bits(uint32_t align,
					 uint32_t bigpage_mask,
					 uint32_t superpage_mask)
{
	uint32_t entry = 0;

	if (!(align & ((1u << IOMMU_HUGEPAGE_SHIFT) - 1u)))
		entry |= CREF_FIELD_PREP(MMMU_PTE_PAGESIZE_MASK, 3);
	else if (!(align & superpage_mask) && superpage_mask)
		entry |= CREF_FIELD_PREP(MMMU_PTE_PAGESIZE_MASK, 2);
	else if (!(align & bigpage_mask) && bigpage_mask)
		entry |= CREF_FIELD_PREP(MMMU_PTE_PAGESIZE_MASK, 1);

	return entry;
}

/*
 * bcm2712_iommu_unmap (bcm2712-iommu.c:351-396), compared with
 * `pigra_iommu::pt::unmap`. Writes zero to the PTEs of [iova, iova + bytes).
 *
 * Differences from upstream, the same as in the Rust function:
 *   1. A range outside the aperture returns CREF_EINVAL. Upstream returns 0,
 *      which does not differ from an unmap of 0 bytes.
 *   2. A missing L2 table is skipped. The upstream loop (:377-392) does not
 *      advance `p` when `tbl` is NULL and never ends.
 *
 * Returns 0, CREF_EINVAL (nothing is written), or CREF_ENOMEM for an index past
 * the array of L2 tables. *out_nmapped_delta is minus the number of PTEs that
 * changed from non-zero to zero, 0 on an error.
 */
int pigra_cref_iommu_pt_unmap(
    uint32_t **l2_tables,
    uint32_t   num_l2_tables,
    uint32_t   l2_table_len,
    uint64_t   aperture_base,
    uint64_t   aperture_end,
    uint32_t   lx_pagewords_shift,
    uint64_t   iova,
    uint64_t   bytes,
    int32_t   *out_nmapped_delta
)
{
    uint32_t p, p_last, lxp;
    int32_t delta = 0;

    /* Unused, kept so that map and unmap take the same arguments:
     * LX_PAGEWORDS_MASK keeps every access inside one Linux page. */
    (void)l2_table_len;

    /* bcm2712-iommu.c:361-362, difference 1 */
    if (iova < aperture_base || iova + bytes > aperture_end) {
        *out_nmapped_delta = 0;
        return CREF_EINVAL;
    }

    /* bcm2712-iommu.c:369-371: DMA addresses to page numbers */
    iova -= aperture_base;
    p      = (uint32_t)(iova >> IOMMU_PAGE_SHIFT);
    p_last = (uint32_t)((iova + bytes - 1u) >> IOMMU_PAGE_SHIFT);

    /* bcm2712-iommu.c:377-392: the PTE loop */
    while (p <= p_last) {
        uint32_t *tbl;
        uint32_t  next_l2_start;

        lxp = p >> LX_PAGEWORDS_SHIFT;
        if (lxp >= num_l2_tables) {
            *out_nmapped_delta = 0;
            return CREF_ENOMEM;
        }
        tbl = l2_tables[lxp];
        if (tbl == NULL) {
            /* Difference 2: go to the next L2 table. */
            next_l2_start = (lxp + 1u) << LX_PAGEWORDS_SHIFT;
            p = (next_l2_start < p_last + 1u) ? next_l2_start : p_last + 1u;
            continue;
        }
        while (p <= p_last) {
            uint32_t idx = p & LX_PAGEWORDS_MASK;
            if (tbl[idx] != 0)
                delta--;
            tbl[idx] = 0;
            p++;
            /* End of the L2 page: upstream IS_ALIGNED(++p, ...) */
            if ((p & LX_PAGEWORDS_MASK) == 0u)
                break;
        }
    }

    *out_nmapped_delta = delta;
    return 0;
}

/*
 * bcm2712_iommu_iova_to_phys (bcm2712-iommu.c:475-497), compared with
 * `pigra_iommu::pt::iova_to_phys`.
 *
 * Returns 0 with the physical address in *out_paddr, or CREF_ENOENT with
 * *out_paddr = 0 when iova is outside the aperture, the L2 table is missing or
 * the PTE is zero. Upstream returns 0 in the first two cases and does not test
 * for a zero PTE: it returns the offset inside the page then.
 */
int pigra_cref_iommu_iova_to_phys(
    uint32_t * const *l2_tables,
    uint32_t          num_l2_tables,
    uint64_t          aperture_base,
    uint64_t          aperture_end,
    uint32_t          lx_pagewords_shift,
    uint64_t          iova,
    uint64_t         *out_paddr
)
{
    uint32_t p, lxp;
    uint32_t raw;
    uint64_t pfn;

    /* bcm2712-iommu.c:480: the end of the aperture is exclusive */
    if (iova < aperture_base || iova >= aperture_end) {
        *out_paddr = 0;
        return CREF_ENOENT;
    }

    /* bcm2712-iommu.c:486-487 */
    p   = (uint32_t)((iova - aperture_base) >> IOMMU_PAGE_SHIFT);
    lxp = p >> LX_PAGEWORDS_SHIFT;

    if (lxp >= num_l2_tables || l2_tables[lxp] == NULL) {
        *out_paddr = 0;
        return CREF_ENOENT;
    }

    /* bcm2712-iommu.c:489; the test for zero is ours */
    raw = l2_tables[lxp][p & LX_PAGEWORDS_MASK];
    if (raw == 0) {
        *out_paddr = 0;
        return CREF_ENOENT;
    }

    /* bcm2712-iommu.c:489-491 */
    pfn = (uint64_t)(raw & MMMU_PTE_PFN_MASK);
    *out_paddr = (pfn << IOMMU_PAGE_SHIFT) | (iova & (uint64_t)(IOMMU_PAGE_SIZE - 1u));
    return 0;
}

/*
 * The link of an L2 table into the top table, bcm2712-iommu.c:296, :302-305,
 * compared with `pigra_iommu::pt::link_l2_in_top`:
 *
 *     u |= MMMU_PTE_VALID;
 *     for (i = lxp << (PAGE_SHIFT - IOMMU_PAGE_SHIFT);
 *          i < (lxp + 1) << (PAGE_SHIFT - IOMMU_PAGE_SHIFT); i++)
 *             mmu->top_table[i] = u++;
 *
 * One entry per IOMMU page of the L2 Linux page: 1 with 4 KiB kernel pages, 4
 * with the 16 KiB pages of the Pi 5 kernel.
 *
 * Returns 0; CREF_ENOMEM if the entries would run past top_table_len;
 * CREF_EINVAL if the first or the last PFN has bits outside the 28-bit field
 * MMMU_PTE_PFN_MASK. Upstream has neither check. Nothing is written on an
 * error.
 */
int pigra_cref_iommu_pt_link_l2_in_top(
    uint32_t *top_table,
    uint32_t  top_table_len,
    uint32_t  lx_pagewords_shift,
    uint32_t  lxp,
    uint32_t  l2_pfn
)
{
    uint32_t i, u;
    uint64_t end = (uint64_t)(lxp + 1u) << (PAGE_SHIFT - IOMMU_PAGE_SHIFT);
    uint32_t n = 1u << (PAGE_SHIFT - IOMMU_PAGE_SHIFT);

    /* All entries must fit into the top table. */
    if (end > top_table_len)
        return CREF_ENOMEM;

    /* The first and the last PFN must fit into the field. */
    if ((l2_pfn & ~MMMU_PTE_PFN_MASK) != 0 ||
        (((uint64_t)l2_pfn + n - 1u) & ~(uint64_t)MMMU_PTE_PFN_MASK) != 0)
        return CREF_EINVAL;

    /* bcm2712-iommu.c:296 */
    u = l2_pfn | MMMU_PTE_VALID;
    /* bcm2712-iommu.c:302-305 */
    for (i = lxp << (PAGE_SHIFT - IOMMU_PAGE_SHIFT);
         i < (lxp + 1) << (PAGE_SHIFT - IOMMU_PAGE_SHIFT); i++) {
        top_table[i] = u++;
    }
    return 0;
}
