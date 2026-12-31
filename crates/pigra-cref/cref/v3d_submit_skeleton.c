/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the MMIO writes of the V3D CL jobs: `v3d_bin_job_run` and
 * `v3d_render_job_run` from Linux 7.4 drivers/gpu/drm/v3d/v3d_sched.c:176-237
 * and :239-286, and the cache helpers they call, v3d_gem.c:190-273.
 *
 * One entry point per job type, so that the tests can compare the functions
 * the driver runs (`pigra_drm::submit::submit_cl_arm_bin` and
 * `submit_cl_arm_render`) and report each difference.
 *
 * Every V3D_CORE_WRITE is kept, in upstream order. The rest of the two
 * functions makes no write of its own to the CLE, PTB or cache registers and
 * is left out:
 *   - the `s_fence->finished.error` early exit, the `active_job` bookkeeping
 *     and the `queue_lock` spinlock;
 *   - fence creation, irq_fence references, trace points and statistics;
 *   - `v3d_perfmon_start` (the driver's wrapper does the perfmon writes, not
 *     the functions under test);
 *   - the `cache_clean_lock` mutex inside `v3d_flush_l2t`.
 * `v3d_flush_l3` (V3D < 4.1) and `v3d_invalidate_l2c` (V3D < 3.3) do nothing
 * on V3D 7.1 and are left out too.
 */

#include <stdint.h>

/* v3d_regs.h:11-16, without the statement expression and its WARN_ON (every
 * value below is in range for its field). */
#define V3D_SET_FIELD(value, field) \
	(((uint32_t)(value) << field##_SHIFT) & field##_MASK)

/* v3d_regs.h:251-259 */
#define V3D_CTL_SLCACTL                0x00024u
#define V3D_SLCACTL_TVCCS_MASK         0x0f000000u /* V3D_MASK(27, 24) */
#define V3D_SLCACTL_TVCCS_SHIFT        24
#define V3D_SLCACTL_TDCCS_MASK         0x000f0000u /* V3D_MASK(19, 16) */
#define V3D_SLCACTL_TDCCS_SHIFT        16
#define V3D_SLCACTL_UCC_MASK           0x00000f00u /* V3D_MASK(11, 8) */
#define V3D_SLCACTL_UCC_SHIFT          8
#define V3D_SLCACTL_ICC_MASK           0x0000000fu /* V3D_MASK(3, 0) */
#define V3D_SLCACTL_ICC_SHIFT          0

/* v3d_regs.h:261-271 */
#define V3D_CTL_L2TCACTL               0x00030u
#define V3D_L2TCACTL_FLM_FLUSH         0
#define V3D_L2TCACTL_FLM_MASK          0x00000006u /* V3D_MASK(2, 1) */
#define V3D_L2TCACTL_FLM_SHIFT         1
#define V3D_L2TCACTL_L2TFLS            (1u << 0)

/* v3d_regs.h:319-328, :342 */
#define V3D_CLE_CT0QTS                 0x0015cu
#define V3D_CLE_CT0QTS_ENABLE          (1u << 1)
#define V3D_CLE_CT0QBA                 0x00160u
#define V3D_CLE_CT1QBA                 0x00164u
#define V3D_CLE_CT0QEA                 0x00168u
#define V3D_CLE_CT1QEA                 0x0016cu
#define V3D_CLE_CT0QMA                 0x00170u
#define V3D_CLE_CT0QMS                 0x00174u
#define V3D_PTB_BPOS                   0x0030cu

/* One MMIO write. */
struct cref_mmio_write {
	uint32_t offset;
	uint32_t value;
};

/* The recorder that stands in for the MMIO bank. */
struct cref_trace {
	struct cref_mmio_write *out;
	uint32_t cap;
	uint32_t n;
	int overflow;
};

static void cref_record(struct cref_trace *tr, uint32_t offset, uint32_t value)
{
	if (tr->n >= tr->cap) {
		tr->overflow = 1;
		return;
	}
	tr->out[tr->n].offset = offset;
	tr->out[tr->n].value = value;
	tr->n++;
}

/* Upstream's macro takes (core, reg, val); core is always 0 on the Pi 5. */
#define V3D_CORE_WRITE(core, offset, val) cref_record(tr, (offset), (val))

/* v3d_gem.c:190-204, without the cache_clean_lock */
static void v3d_flush_l2t(struct cref_trace *tr, int core)
{
	(void)core;
	V3D_CORE_WRITE(core, V3D_CTL_L2TCACTL,
		       V3D_L2TCACTL_L2TFLS |
		       V3D_SET_FIELD(V3D_L2TCACTL_FLM_FLUSH, V3D_L2TCACTL_FLM));
}

/* v3d_gem.c:251-259 */
static void v3d_invalidate_slices(struct cref_trace *tr, int core)
{
	(void)core;
	V3D_CORE_WRITE(core, V3D_CTL_SLCACTL,
		       V3D_SET_FIELD(0xf, V3D_SLCACTL_TVCCS) |
		       V3D_SET_FIELD(0xf, V3D_SLCACTL_TDCCS) |
		       V3D_SET_FIELD(0xf, V3D_SLCACTL_UCC) |
		       V3D_SET_FIELD(0xf, V3D_SLCACTL_ICC));
}

/* v3d_gem.c:261-273, without v3d_flush_l3 and v3d_invalidate_l2c */
static void v3d_invalidate_caches(struct cref_trace *tr)
{
	v3d_flush_l2t(tr, 0);
	v3d_invalidate_slices(tr, 0);
}

static uint32_t cref_finish(const struct cref_trace *tr)
{
	return tr->overflow ? 0 : tr->n;
}

/*
 * The writes of `v3d_bin_job_run` (v3d_sched.c:176-237). Returns the number of
 * writes recorded in `out` (5 to 8, by `qma` and `qts`), or 0 if `cap` was too
 * small.
 */
uint32_t pigra_cref_v3d_bin_job_run_writes(
	struct cref_mmio_write *out,
	uint32_t cap,
	uint32_t start,
	uint32_t end,
	uint32_t qma,
	uint32_t qms,
	uint32_t qts)
{
	struct cref_trace t = { out, cap, 0, 0 };
	struct cref_trace *tr = &t;

	/* :191-197, under queue_lock with `active_job = job` */
	V3D_CORE_WRITE(0, V3D_PTB_BPOS, 0);

	/* :199 */
	v3d_invalidate_caches(tr);

	/* :218-228 */
	if (qma) {
		V3D_CORE_WRITE(0, V3D_CLE_CT0QMA, qma);
		V3D_CORE_WRITE(0, V3D_CLE_CT0QMS, qms);
	}
	if (qts) {
		V3D_CORE_WRITE(0, V3D_CLE_CT0QTS,
			       V3D_CLE_CT0QTS_ENABLE |
			       qts);
	}
	V3D_CORE_WRITE(0, V3D_CLE_CT0QBA, start);
	V3D_CORE_WRITE(0, V3D_CLE_CT0QEA, end);

	return cref_finish(tr);
}

/*
 * The writes of `v3d_render_job_run` (v3d_sched.c:239-286). Returns the number
 * of writes recorded in `out` (4), or 0 if `cap` was too small.
 */
uint32_t pigra_cref_v3d_render_job_run_writes(
	struct cref_mmio_write *out,
	uint32_t cap,
	uint32_t start,
	uint32_t end)
{
	struct cref_trace t = { out, cap, 0, 0 };
	struct cref_trace *tr = &t;

	/* :257 */
	v3d_invalidate_caches(tr);

	/* :278-279 */
	V3D_CORE_WRITE(0, V3D_CLE_CT1QBA, start);
	V3D_CORE_WRITE(0, V3D_CLE_CT1QEA, end);

	return cref_finish(tr);
}
