/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the V3D cache clean and the CSD timeout, copied from Linux
 * 7.4 drivers/gpu/drm/v3d/:
 *   - `v3d_clean_caches` (v3d_gem.c:214-248), whole body;
 *   - the progress snapshot of a CSD job: the assignment in `v3d_csd_job_run`
 *     (v3d_sched.c:371) and `v3d_csd_job_timedout` (v3d_sched.c:777-794), both
 *     with mainline commit d0734ce1015e applied (deviation DEV-135).
 *
 * Changes to the upstream text:
 *   - MMIO goes to a recording bank with one register, L2TCACTL. A busy bit
 *     written to it reads back set for `busy_reads[k]` reads after the k-th
 *     write, then clear;
 *   - `wait_for(COND, MS)` is bounded by a number of evaluations of COND, not
 *     by a time;
 *   - `drm_err` records which line was printed;
 *   - the `cache_clean_lock` guard and the two trace points are dropped;
 *   - the two CSD register reads are the caller's values, the `v3d->ver` test
 *     is dropped (7.1 only), and `v3d_gpu_reset_for_timeout` is the return code.
 */

#include <stdint.h>

/* v3d_regs.h:11-16, without the statement expression and its WARN_ON (every
 * value below is in range for its field). */
#define V3D_SET_FIELD(value, field) \
	(((uint32_t)(value) << field##_SHIFT) & field##_MASK)

/* v3d_regs.h:261-271 */
#define V3D_CTL_L2TCACTL               0x00030u
#define V3D_L2TCACTL_TMUWCF            (1u << 8)
#define V3D_L2TCACTL_FLM_CLEAN         2
#define V3D_L2TCACTL_FLM_MASK          0x00000006u /* V3D_MASK(2, 1) */
#define V3D_L2TCACTL_FLM_SHIFT         1
#define V3D_L2TCACTL_L2TFLS            (1u << 0)

#define V3D_GEN_71 71

/* The writes `v3d_clean_caches` can make. */
#define CREF_CLEAN_WRITES 2

/* Lines `v3d_clean_caches` printed. */
#define CREF_ERR_TMU (1u << 0)
#define CREF_ERR_L2T (1u << 1)

struct cref_clean {
	/* in: busy reads after each write */
	uint32_t busy_reads[CREF_CLEAN_WRITES];
	/* out */
	uint32_t values[CREF_CLEAN_WRITES];
	uint32_t writes;
	uint32_t reads;
	uint32_t errors;
};

_Static_assert(sizeof(struct cref_clean) == 28, "struct cref_clean layout");

static void cref_l2tcactl_write(struct cref_clean *c, uint32_t val)
{
	if (c->writes < CREF_CLEAN_WRITES)
		c->values[c->writes] = val;
	c->writes++;
	c->reads = 0;
}

static uint32_t cref_l2tcactl_read(struct cref_clean *c)
{
	uint32_t val = c->values[c->writes - 1];

	if (c->reads++ < c->busy_reads[c->writes - 1])
		return val;
	return val & ~(V3D_L2TCACTL_TMUWCF | V3D_L2TCACTL_L2TFLS);
}

#define V3D_CORE_WRITE(core, offset, val) cref_l2tcactl_write(c, (val))
#define V3D_CORE_READ(core, offset) cref_l2tcactl_read(c)

/* v3d_drv.h `wait_for`: 0 once COND holds, non-zero when the budget ran out. */
#define wait_for(COND, MS) ({                           \
	int ret__ = 1;                                  \
	for (uint32_t i__ = 0; i__ < max_iters; i__++) { \
		if (COND) {                             \
			ret__ = 0;                      \
			break;                          \
		}                                       \
	}                                               \
	ret__;                                          \
})

void pigra_cref_v3d_clean_caches(struct cref_clean *c, uint32_t max_iters)
{
	/* v3d_gem.c:225-230 (GFXH-1897) is V3D < 7.1 only. */

	V3D_CORE_WRITE(core, V3D_CTL_L2TCACTL, V3D_L2TCACTL_TMUWCF);
	if (wait_for(!(V3D_CORE_READ(core, V3D_CTL_L2TCACTL) &
		       V3D_L2TCACTL_TMUWCF), 100)) {
		/* "Timeout waiting for TMU write combiner flush\n" */
		c->errors |= CREF_ERR_TMU;
	}

	V3D_CORE_WRITE(core, V3D_CTL_L2TCACTL,
		       V3D_L2TCACTL_L2TFLS |
		       V3D_SET_FIELD(V3D_L2TCACTL_FLM_CLEAN, V3D_L2TCACTL_FLM));

	if (wait_for(!(V3D_CORE_READ(core, V3D_CTL_L2TCACTL) &
		       V3D_L2TCACTL_L2TFLS), 100)) {
		/* "Timeout waiting for L2T clean\n" */
		c->errors |= CREF_ERR_L2T;
	}
}

#define V3D_GET_FIELD(word, field) (((word) & field##_MASK) >> field##_SHIFT)

/* v3d_regs.h of d0734ce1015e */
#define V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_MASK  0x000003f8u /* V3D_MASK(9, 3) */
#define V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS_SHIFT 3

/* The fields of `struct v3d_csd_job` the timeout path uses (v3d_drv.h);
 * zero-allocated, as the job. */
struct cref_csd_job {
	uint32_t cfg4;		/* args.cfg[4] */
	uint32_t timedout_batches, timedout_sg_ids;
};

_Static_assert(sizeof(struct cref_csd_job) == 12, "struct cref_csd_job layout");

/* v3d_csd_job_run, v3d_sched.c:371, and the line d0734ce1015e adds */
void pigra_cref_v3d_csd_job_run(struct cref_csd_job *job)
{
	job->timedout_batches = job->cfg4;
	job->timedout_sg_ids = 0;
}

/* v3d_csd_job_timedout, v3d_sched.c:777-794 with d0734ce1015e. `batches` is the
 * value of V3D_CSD_CURRENT_CFG4, `ext_status` of V3D_V7_CSD_EXT_STATUS. Returns
 * 1 for the GPU reset, 0 for NO_HANG. */
uint32_t pigra_cref_v3d_csd_job_timedout(struct cref_csd_job *job, uint32_t batches,
					 uint32_t ext_status)
{
	/* Once the last batch has started, CFG4 no longer changes until the
	 * dispatch completes. On V3D 7.x, supergroups that complete in that
	 * window release their ID, so count that as progress too.
	 */
	uint32_t sg_ids = V3D_GET_FIELD(ext_status,
					V3D_V7_CSD_EXT_STATUS_NUM_ALLOCED_SG_IDS);

	/* If we've made progress, skip reset, add the job to the pending
	 * list, and let the timer get rearmed.
	 */
	if (job->timedout_batches != batches || job->timedout_sg_ids != sg_ids) {
		job->timedout_batches = batches;
		job->timedout_sg_ids = sg_ids;

		return 0;
	}

	return 1;
}
