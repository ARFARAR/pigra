/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for `pigra_iommu::pt::map`: the page-table part of
 * `bcm2712_iommu_map`, Linux 7.2 drivers/iommu/bcm2712-iommu.c:258-349. (Linux
 * 7.4 builds the tables with generic_pt and has no such function.) All line
 * numbers below are of the 7.2 file.
 *
 * Left out:
 *   - spin_lock_irqsave / spin_unlock_irqrestore (each test has its own tables);
 *   - dma_sync_single_for_cpu / _for_device (no DMA on the host);
 *   - the allocation of L2 tables (:287-315): the caller allocates them, and the
 *     PTE loop returns -ENOMEM where l2_tables[lxp] is NULL, as upstream does
 *     when bcm2712_iommu_get_page fails;
 *   - domain_to_mmu: the caller passes the configuration and the tables.
 *
 * Kept:
 *   :263-264  the entry word (VALID | PFN) and the align word
 *   :270-279  the aperture check, iova to page indices
 *   :317-325  the page-size bits and the writeable flag
 *   :331-344  the PTE write loop
 */

#include <stdint.h>
#include <stddef.h>

/* bcm2712-iommu.c:83-85, :105-111 */
#define MMMU_PTE_PAGESIZE_MASK  ((uint32_t)0xC0000000u)
#define MMMU_PTE_WRITEABLE      ((uint32_t)(1u << 29))
#define MMMU_PTE_VALID          ((uint32_t)(1u << 28))
#define IOMMU_PAGE_SHIFT        12
#define IOMMU_PAGEWORDS_SHIFT   (IOMMU_PAGE_SHIFT - 2)
#define IOMMU_HUGEPAGE_SHIFT    (IOMMU_PAGE_SHIFT + IOMMU_PAGEWORDS_SHIFT)
/*
 * bcm2712-iommu.c:108 defines LX_PAGEWORDS_SHIFT as PAGE_SHIFT - 2, a
 * compile-time value. Here it is the argument `lx_pagewords_shift`, so that the
 * tests cover 10 (4 KiB kernel pages) and 12 (16 KiB, the Pi 5 kernel).
 */
#define LX_PAGEWORDS_SHIFT      (lx_pagewords_shift)
#define LX_PAGEWORDS_MASK       ((1u << LX_PAGEWORDS_SHIFT) - 1u)

/*
 * FIELD_PREP(MMMU_PTE_PAGESIZE_MASK, value): the lowest bit of the mask is 30.
 */
#define CREF_FIELD_PREP_PAGESIZE(value) \
    (((uint32_t)(value) << 30u) & MMMU_PTE_PAGESIZE_MASK)

/*
 * The Linux values of -EINVAL and -ENOMEM. Named here because <errno.h> of the
 * host may have other values. The Rust callers compare with -22 and -12.
 */
#define CREF_EINVAL (-22)
#define CREF_ENOMEM (-12)

/*
 * The callback of pigra_cref_iommu_pt_map_with.
 *   lxp, slot   place in the array of L2 tables
 *   val         entry word to write
 *   ctx         the caller's context
 *   was_zero    out: 1 if the slot held 0 before the write, else 0
 * Returns 0, or an error code that pigra_cref_iommu_pt_map_with returns.
 */
typedef int (*pigra_cref_iommu_write_pte_cb)(
    uint32_t lxp,
    uint32_t slot,
    uint32_t val,
    void    *ctx,
    int     *was_zero
);

/*
 * The loop of bcm2712_iommu_map with the PTE write done by a callback. The
 * callback stores the value and reports whether the slot was zero, which gives
 * the change of nmapped_pages.
 *
 * Returns 0, CREF_EINVAL for a range outside the aperture (the callback is not
 * called), or the error of the callback. On an error *out_nmapped_delta is 0.
 */
int pigra_cref_iommu_pt_map_with(
    uint64_t aperture_base,
    uint64_t aperture_end,
    uint32_t bigpage_mask,
    uint32_t superpage_mask,
    uint32_t lx_pagewords_shift,
    uint64_t iova,
    uint64_t pa,
    uint64_t bytes,
    uint64_t count,
    int      writeable,
    pigra_cref_iommu_write_pte_cb write_pte_cb,
    void    *ctx,
    int32_t *out_nmapped_delta
)
{
    /* bcm2712-iommu.c:263-264. `align` takes the `bytes` of one chunk, before
     * it is multiplied by `count`. */
    uint32_t entry = MMMU_PTE_VALID | (uint32_t)(pa >> IOMMU_PAGE_SHIFT);
    uint32_t align = (uint32_t)(iova | pa | bytes);

    unsigned int p, p_last, lxp;
    int32_t delta = 0;

    /* bcm2712-iommu.c:270 */
    bytes *= count;

    /* bcm2712-iommu.c:271-274: aperture check */
    if (iova < aperture_base || iova + bytes > aperture_end) {
        *out_nmapped_delta = 0;
        return CREF_EINVAL;
    }

    /* bcm2712-iommu.c:277-279: DMA addresses to page numbers */
    iova -= aperture_base;
    p       = (unsigned int)(iova >> IOMMU_PAGE_SHIFT);
    p_last  = (unsigned int)((iova + bytes - 1u) >> IOMMU_PAGE_SHIFT);

    /* bcm2712-iommu.c:317-325: large page and writeable flags */
    if (!(align & ((1u << IOMMU_HUGEPAGE_SHIFT) - 1u)))
        entry |= CREF_FIELD_PREP_PAGESIZE(3);
    else if (!(align & superpage_mask) && superpage_mask)
        entry |= CREF_FIELD_PREP_PAGESIZE(2);
    else if (!(align & bigpage_mask) && bigpage_mask)
        entry |= CREF_FIELD_PREP_PAGESIZE(1);

    if (writeable)
        entry |= MMMU_PTE_WRITEABLE;

    /* bcm2712-iommu.c:331-344: the PTE write loop */
    while (p <= p_last) {
        lxp = p >> LX_PAGEWORDS_SHIFT;
        while (p <= p_last) {
            uint32_t slot = p & LX_PAGEWORDS_MASK;
            int was_zero = 0;
            int cb_ret = write_pte_cb(lxp, slot, entry, ctx, &was_zero);
            if (cb_ret != 0) {
                *out_nmapped_delta = 0;
                return cb_ret;
            }
            delta += was_zero ? 1 : 0;
            entry++;
            p++;
            /* End of the L2 page: upstream IS_ALIGNED(++p, ...) */
            if ((p & LX_PAGEWORDS_MASK) == 0u)
                break;
        }
    }

    *out_nmapped_delta = delta;
    return 0;
}

/* The context and the callback of pigra_cref_iommu_pt_map. */
typedef struct {
    uint32_t **l2_tables;
    uint32_t   num_l2_tables;
    uint32_t   l2_table_len;
} map_ctx_t;

static int map_ctx_write_pte(
    uint32_t lxp,
    uint32_t slot,
    uint32_t val,
    void    *ctx,
    int     *was_zero
)
{
    map_ctx_t *mc = (map_ctx_t *)ctx;
    uint32_t *tbl;

    if (lxp >= mc->num_l2_tables || mc->l2_tables[lxp] == NULL)
        return CREF_ENOMEM;
    tbl = mc->l2_tables[lxp];
    if (slot >= mc->l2_table_len)
        return CREF_ENOMEM; /* the table is shorter than one Linux page */
    *was_zero = (tbl[slot] == 0u) ? 1 : 0;
    tbl[slot] = val;
    return 0;
}

/*
 * The loop of bcm2712_iommu_map over an array of L2 tables. Returns 0, -EINVAL
 * for a range outside the aperture, or -ENOMEM if a required l2_tables[lxp] is
 * NULL. *out_nmapped_delta is the number of PTEs that changed from zero to
 * non-zero.
 */
int pigra_cref_iommu_pt_map(
    uint32_t       **l2_tables,
    uint32_t         num_l2_tables,
    uint32_t         l2_table_len,
    uint64_t         aperture_base,
    uint64_t         aperture_end,
    uint32_t         bigpage_mask,
    uint32_t         superpage_mask,
    uint32_t         lx_pagewords_shift,
    uint64_t         iova,
    uint64_t         pa,
    uint64_t         bytes,
    uint64_t         count,
    int              writeable,
    int32_t         *out_nmapped_delta
)
{
    map_ctx_t ctx;
    ctx.l2_tables     = l2_tables;
    ctx.num_l2_tables = num_l2_tables;
    ctx.l2_table_len  = l2_table_len;

    return pigra_cref_iommu_pt_map_with(
        aperture_base,
        aperture_end,
        bigpage_mask,
        superpage_mask,
        lx_pagewords_shift,
        iova,
        pa,
        bytes,
        count,
        writeable,
        map_ctx_write_pte,
        &ctx,
        out_nmapped_delta
    );
}
