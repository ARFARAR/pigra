/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_SCHED_SHIM_H
#define PIGRA_V3D_SCHED_SHIM_H

#include <linux/types.h>

/* The per-bind drm_sched state of upstream v3d: six schedulers and the reset
 * queue of `v3d_sched_init` (7.2 v3d_sched.c:831-891), and one entity per (fd,
 * queue), as `v3d_open` / `v3d_postclose` (v3d_drv.c:138-196). Every queue's
 * jobs run on its scheduler.
 *
 * sched_init: probe, before the device is registered (upstream: v3d_gem_init,
 * v3d_drv.c:384, before drm_dev_register :442). Allocates the bind's state
 * with drmm on `drm`, the six schedulers in it, freed with the device as
 * upstream's queue[] (7.4 v3d_drv.h:173), and publishes the state as the bound
 * one, holding a reference on `drm` until the unbind's last step (sched_shim.c
 * header). 0 or a negative errno; on failure nothing stays initialised or
 * published.
 *
 * sched_unbind_begin: teardown, before `pigra_v3d_live_kill`: marks the bind
 * dying, so a postclose's entity flush, which runs inside the live gate, stops
 * waiting for the fd's queued jobs (sched_shim.c pigra_v3d_entity_flush). A
 * no-op with no bind published.
 *
 * sched_unbind: teardown (unbind, and a probe that fails after sched_init),
 * after `pigra_v3d_live_kill` and before the final runtime suspend (deviation
 * DEV-111). In order:
 *  - refuses every later open of the device;
 *  - finishes the entities of every open fd (drm_sched_entity_fini: their
 *    queued jobs are killed, -ESRCH once their dependencies signal) and waits
 *    for the postcloses already destroying theirs;
 *  - drains the hardware slots on the powered GPU;
 *  - runs its reset judgement as an item on the bind's ordered reset_wq: the
 *    bind is marked not resettable (deviation DEV-114), then the GPU is reset
 *    if a run outlived the drain (deviation DEV-66);
 *  - drm_sched_fini × 6, whose cancel_job cancels and frees every job still
 *    pending, so the jobs' runtime-PM, device and module references drop, and
 *    the reset queue;
 *  - upstream's WARN_ON(active_job) on the slots (v3d_gem.c:380; a held slot
 *    is ended), the perfmon serialization's fences (v3d_gem.c:382, :385), the
 *    unbind lines, and last the bind's reference on its device.
 * Entities go before drm_sched_fini because it frees the run queues
 * (sched_main.c:1242-1245) that drm_sched_entity_kill still unlinks from
 * (sched_entity.c:312): a postclose after it would write freed memory.
 * Upstream's own order (`v3d_sched_fini` with fds still open) has that hole. A
 * no-op when no bind is published.
 *
 * file_sched_open: open (drm_driver.open). The fd's six entities on the
 * bound device `drm` (DRM_SCHED_PRIORITY_NORMAL, one scheduler each, no
 * guilty flag: v3d_drv.c:159-162). 0 and *out set, -ENOMEM, -ENODEV when
 * `drm` is not the bound device (none is, once the unbind has begun).
 *
 * file_sched_close: postclose. drm_sched_entity_destroy × 6 (v3d_drv.c:189-190)
 * unless the unbind already finished them; frees the set. Tolerates NULL.
 */

struct dma_fence;
struct drm_device;
struct drm_file;
struct drm_gem_object;
struct pigra_v3d_file_sched;
struct pigra_v3d_file_stats;
struct pigra_v3d_job;

int pigra_v3d_sched_init(struct drm_device *drm);
void pigra_v3d_sched_unbind_begin(void);
void pigra_v3d_sched_unbind(void);
int pigra_v3d_file_sched_open(struct drm_device *drm, struct pigra_v3d_file_sched **out);
void pigra_v3d_file_sched_close(struct pigra_v3d_file_sched *f);

/* The jobs of every queue, upstream's submit sequence
 * (7.4 v3d_submit.c: v3d_submit_add_job :259-307, v3d_job_add_syncobjs
 * :206-244, v3d_attach_perfmon_to_jobs :323-349, v3d_submit_lock_reservations
 * :25-66, v3d_submit_jobs :473-532), called from the ioctl:
 *
 * job_init: a job on the fd's entity of `queue` (drm_sched_job_init with one
 * credit), holding its own references on `fs` (the fd's stats), the bind's
 * drm_device and this module, all put by the job's free. The job's Rust
 * payload lives in the same allocation, as upstream's one kzalloc of the
 * queue's job type (7.4 v3d_submit.c:244-255, :268): a zeroed area of
 * `payload_size` bytes after the job, aligned to PIGRA_V3D_PAYLOAD_ALIGN, at
 * *payload. The caller writes its payload there; the memory is freed only with
 * the job (its release, one kfree), so a written payload is dropped in place
 * exactly once: by the job's free after the push (pigra_v3d_rs_free), or by
 * the caller before job_abort for a job never pushed. 0 and *out, *payload
 * set, -EINVAL (no such queue), -ENODEV (the unbind finished the fd's
 * entities), -ENOMEM.
 *
 * job_add_syncobj: the fence of syncobj `handle` (point 0) becomes a
 * dependency; handle 0 is ignored (7.4 v3d_submit.c:213-217, :231-237); any
 * other failure is returned: -ENOENT (no such handle), -EINVAL (an empty
 * syncobj), as drm_sched_job_add_syncobj_dependency. 1 if the added fence was
 * still pending, 0 if not or nothing was added, or a negative errno.
 *
 * job_attach_perfmon: the job carries the submit's perfmon
 * (v3d_attach_perfmon_to_jobs, 7.4 v3d_submit.c:340-344, `jobs[i]->perfmon`,
 * one reference per job): `perfmon` is one reference on the Rust perfmon
 * object (kernel/v3d/perfmon.rs, `Arc::into_raw`), the job's from here on and
 * put by its release (pigra_v3d_rs_perfmon_put, v3d_job_free :145-146). The
 * job's run starts it (v3d_perfmon_start, 7.4 v3d_sched.c:213, :271, :376),
 * its IRQ stops it with a capture (v3d_irq.c:96, pigra_v3d_sched_irq_done),
 * submit serializes it against every queue (v3d_serialize_for_perfmon).
 * Called for every job of a submit with a perfmon, before submit; 0, or
 * -EINVAL (a NULL argument, or a job that already has one: nothing taken).
 *
 * job_perfmon: the job's perfmon reference, borrowed (NULL without one):
 * valid while the job is (its run, its timeout handler).
 *
 * file_sched_perfmon_get / _put: a perfmon object of the fd's bind was
 * created / had its final put: upstream's `atomic_inc` / `atomic_dec` of
 * `perfmon_state.nperfmons` (7.4 v3d_perfmon.c:443, :221), the count
 * serialization tests for zero (7.4 v3d_submit.c:373-374). get returns the
 * bind as the object's opaque `perfmon->v3d`, the handle put takes; the bind
 * is drmm memory of a device every holder of a perfmon holds (an fd, a job,
 * the bind's perfmon state). Any context (one atomic op).
 *
 * submit: a chain of `n` jobs, at most PIGRA_V3D_SCHED_CHAIN_MAX (TFU: one;
 * CL: optional bin, render, optional clean; CSD: csd, clean; CPU: cpu, or for
 * INDIRECT_CSD cpu, csd, clean) and `nsets` BO sets, at most
 * PIGRA_V3D_SCHED_BO_SETS_MAX (one, two for INDIRECT_CSD: the CPU job's and
 * the CSD job's). Locks every set's BOs with one drm_exec, one fence slot per
 * BO (7.4 v3d_submit.c:36-37), adds every fence on a set's BOs as a
 * dependency of jobs[set->dep_job] (set->implicit = how many were pending),
 * then under the bind's submit lock arms every job, adds each job's
 * dependency on the finished fence of the one before it (keeping it as its
 * `prev`), serializes each for perfmon, and pushes them all (7.4
 * v3d_submit.c:478-506). A set's `bos` array is read only before the push
 * (lock, implicit dependencies), so it may be a payload's, freed with it
 * after the push. 0: every BO of every set gets the last job's finished
 * fence, WRITE (v3d_submit.c:421-438), the BOs are unlocked, *pushed = n and
 * *done holds one reference on that fence for the out-syncobjs (the caller
 * puts it). A negative errno before the arm: nothing was pushed (*pushed = 0)
 * and the caller still owns the jobs (abort them) and their payloads. A
 * negative errno after the arm: every job's
 * finished fence carries it, all n are pushed and none runs, the BOs are
 * unlocked without a fence (v3d_submit.c:516-529), *pushed = n. rs[i] (the
 * Rust payload, written in jobs[i]'s own area from job_init) belongs to
 * jobs[i] from its push on: its run, timeout and free reach it, each while
 * the job is alive. Never touch a pushed job again.
 *
 * job_abort: releases a job that was never pushed, its payload area with it
 * (a payload written there is the caller's to drop first). Tolerates NULL.
 *
 * job_done_fence: the job's finished fence (upstream `job->base.done_fence`),
 * borrowed: no reference is taken, and it is valid while the job is, i.e.
 * inside its own run (TIMESTAMP_QUERY puts it into its query syncobjs,
 * v3d_sched.c:459-460).
 */
#define PIGRA_V3D_SCHED_CHAIN_MAX	3	/* bin, render, clean; or cpu, csd, clean */
#define PIGRA_V3D_SCHED_BO_SETS_MAX	2	/* INDIRECT_CSD: the CPU job's, the CSD job's */
/* The payload area's alignment: every Rust payload's (u64 and pointer fields;
 * drm.rs `PAYLOAD_ALIGN` refuses a type that needs more at compile time),
 * which kmalloc guarantees (ARCH_KMALLOC_MINALIGN, 8 on arm64: 7.4
 * arch/arm64/include/asm/cache.h:36; job_init's BUILD_BUG_ON).
 */
#define PIGRA_V3D_PAYLOAD_ALIGN		8

struct pigra_v3d_bo_set {
	struct drm_gem_object **bos;
	unsigned int nbos;
	unsigned int dep_job;		/* the job whose implicit dependencies these BOs give */
	unsigned int implicit;		/* out: implicit dependencies added */
};

int pigra_v3d_job_init(struct pigra_v3d_file_sched *f, struct drm_file *file,
		       unsigned int queue, size_t payload_size, struct pigra_v3d_file_stats *fs,
		       struct pigra_v3d_job **out, void **payload);
int pigra_v3d_job_add_syncobj(struct pigra_v3d_job *job, struct drm_file *file, u32 handle);
int pigra_v3d_job_attach_perfmon(struct pigra_v3d_job *job, void *perfmon);
void *pigra_v3d_job_perfmon(struct pigra_v3d_job *job);
void *pigra_v3d_file_sched_perfmon_get(struct pigra_v3d_file_sched *f);
void pigra_v3d_file_sched_perfmon_put(void *bind);
int pigra_v3d_submit(struct pigra_v3d_job **jobs, void **rs, unsigned int n,
		     struct pigra_v3d_bo_set *sets, unsigned int nsets,
		     unsigned int *pushed, struct dma_fence **done);
void pigra_v3d_job_abort(struct pigra_v3d_job *job);
struct dma_fence *pigra_v3d_job_done_fence(struct pigra_v3d_job *job);
/* v3d_job_start_stats of a hardware job, called by its own pigra_v3d_rs_run
 * where upstream's run_job calls it: after the cache invalidate, right before
 * the perfmon start and the register writes.
 */
void pigra_v3d_job_start_run_stats(struct pigra_v3d_job *job);

/* The hardware completion of `queue` (one of PIGRA_V3D_QUEUE_*, fence_shim.h),
 * called from its hard IRQ: upstream's v3d_irq_signal_fence (7.4
 * v3d_irq.c:88-102). The job's perfmon is stopped with a capture (:96, through
 * pigra_v3d_rs_perfmon_irq_stop), then its stats are updated, then its
 * hardware fence is signalled. `pctr` is the IRQ handler's CORE bank adapter for the
 * PCTR registers (NULL from the hub IRQ: a TFU job carries no perfmon). A
 * late IRQ (the slot already emptied by a reset or a cancel) does nothing.
 */
void pigra_v3d_sched_irq_done(unsigned int queue, void *pctr);

/* The binner's out-of-memory work, under the BIN slot's lock: with a bin
 * job on the hardware, pigra_v3d_rs_bin_overflow(ctx, its payload) runs there
 * (records the chunk's owner, flushes the MMU, writes BPOA/BPOS; must not
 * sleep) and 1 is returned; else 0 (the chunk stays the caller's).
 */
int pigra_v3d_sched_bin_overflow(void *ctx);

/* The reset bracket of a timeout, opened by the timed-out job `bad`'s handler
 * on the shared ordered timeout queue: v3d_gpu_reset_for_timeout (7.4
 * v3d_sched.c:696-725). No lock: every reset of the bind runs on its ordered
 * reset_wq, one at a time, a timeout's in its handler and the unbind's as an
 * item queued there (pigra_v3d_sched_unbind, deviation DEV-66); 7.4 removed
 * reset_lock as redundant with that queue. begin stops all six schedulers of
 * bad's bind (drm_sched_stop, `bad` re-queued at the head of its own,
 * :703-704) and raises its karma (:706-707); the caller then stops bad's
 * perfmon without a capture (:709) and resets the GPU (:712-715). end(bad)
 * gives every hardware
 * fence still in a slot an error (the reset ended that run; its callback is
 * already off), resubmits every scheduler's jobs (the guilty one gets
 * -ECANCELED, the innocent ones run again, :717-718) and restarts them
 * (:721-722). begin returns false when the bind takes no reset any more (the
 * unbind's reset item has run, deviation DEV-114; the handler returns
 * NO_HANG).
 * Both only from a timeout handler, i.e. on reset_wq. begin(NULL) is a bug:
 * it WARNs once and returns false.
 *
 * Lock order: a reset_wq item takes V3D_CACHE_LOCK and the perfmon state
 * spinlock: end's drm_sched_resubmit_jobs runs a resubmitted bin, render or
 * CSD, which takes both, in the handler's own task (sched_main.c:549); the
 * reset's perfmon stop and resume take the spinlock. Nothing under either
 * waits on reset_wq. The perfmon spinlock nests inside the slot spinlock (the
 * IRQ's stop) and inside submit_lock (the global read of serialization), never
 * the other way. V3D_CACHE_LOCK is never held into the bracket: begin waits
 * for a run (drm_sched_stop calls drm_sched_wqueue_stop, sched_main.c:398,
 * :1318-1319, which cancels the run work synchronously), and that run may wait
 * for a runtime suspend, which takes V3D_CACHE_LOCK.
 */
bool pigra_v3d_sched_reset_begin(struct pigra_v3d_job *bad);
void pigra_v3d_sched_reset_end(struct pigra_v3d_job *bad);

/* Event counters per queue, cumulative over the module's life. `which` is one
 * of: */
#define PIGRA_V3D_SCHED_CTR_PUSHED	0	/* jobs pushed */
#define PIGRA_V3D_SCHED_CTR_RUN		1	/* first runs (armed the hardware, or ran a synchronous or empty job) */
#define PIGRA_V3D_SCHED_CTR_RESUBMIT	2	/* runs by a reset's resubmit */
#define PIGRA_V3D_SCHED_CTR_DONE	3	/* hardware fences signalled by the IRQ; CPU, cache-clean
					 * and zero-workgroup CSD runs done without one */
#define PIGRA_V3D_SCHED_CTR_RESET	4	/* reset brackets that stopped the schedulers */
#define PIGRA_V3D_SCHED_CTR_CANCEL	5	/* cancel_job calls (drm_sched_fini) */
#define PIGRA_V3D_SCHED_CTR_ESRCH	6	/* jobs freed after an entity kill */
#define PIGRA_V3D_SCHED_CTR_FREED	7	/* jobs freed */
#define PIGRA_V3D_SCHED_CTR_BIN_IN_RND	8	/* bin runs armed while a render was on (BIN) */
/* Perfmon serialization (v3d_serialize_for_perfmon, 7.4 v3d_submit.c:365-419),
 * counted on the job's queue: */
#define PIGRA_V3D_SCHED_CTR_PM_SERIAL	9	/* jobs with a perfmon, made to wait every queue's pending work */
#define PIGRA_V3D_SCHED_CTR_PM_BEHIND	10	/* jobs without one, made to wait the last perfmon job */
#define PIGRA_V3D_SCHED_CTR_PM_MERGED	11	/* jobs merged into their queue's last fence (tracked) */
#define PIGRA_V3D_SCHED_CTR_PM_ENOMEM	12	/* merges that failed: the submit failed -ENOMEM */
#define PIGRA_V3D_SCHED_CTR_COUNT	13
u32 pigra_v3d_sched_counter(unsigned int queue, unsigned int which);

/* Rust (kernel/v3d/drm.rs): the unbind's GPU reset when a run outlives its
 * drain (pigra_v3d_sched_unbind, deviation DEV-66). Called by the unbind's
 * reset item on the bind's ordered reset_wq, process context.
 */
void pigra_v3d_rs_unbind_reset(void);

/* Rust (kernel/v3d/perfmon.rs): whether a global perfmon is set,
 * upstream's `v3d->global_perfmon` test under `perfmon_state.lock` in
 * v3d_serialize_for_perfmon (7.4 v3d_submit.c:376-379). Called by submit
 * under the bind's submit lock: takes the perfmon state spinlock (irqs off),
 * no user memory, no sleep.
 */
bool pigra_v3d_rs_global_perfmon(void);

/* Rust (kernel/v3d/perfmon.rs), on a job's perfmon reference:
 *   irq_stop: v3d_perfmon_stop(v3d, job->perfmon, true) of the job's IRQ
 *        (7.4 v3d_irq.c:96) through the IRQ handler's PCTR bank `pctr`;
 *        hard-IRQ context, under the slot spinlock;
 *   put: v3d_perfmon_put (7.4 v3d_perfmon.c:218-224), the job's release;
 *        the final put frees the object and calls file_sched_perfmon_put.
 *        Any context.
 */
void pigra_v3d_rs_perfmon_irq_stop(void *pctr, void *perfmon);
void pigra_v3d_rs_perfmon_put(void *perfmon);

/* Rust (kernel/v3d/drm.rs): V3D_ABLATE_UNBIND_DRAIN_MS, a test constant, 0 by
 * default; nonzero replaces the unbind's drain bound, in ms. Any context.
 */
u32 pigra_v3d_rs_ablate_unbind_drain_ms(void);

/* Rust (kernel/v3d/drm.rs): the hardware half of a job of queue `queue`,
 * given its `rs` payload:
 *   run: the cache invalidate, the stats and perfmon start and the register
 *        writes of upstream's run_job (bin, render, TFU, CSD),
 *        or the whole job (cache clean, CPU); `job` is the C job (the CPU
 *        job's TIMESTAMP_QUERY reads its finished fence, job_done_fence);
 *        0 or a negative errno, process context;
 *   csd_dispatches: false when a CSD job has no workgroups in some dimension
 *        (v3d_csd_job_run, v3d_sched.c:349-357): its run touches nothing and
 *        completes at once; process context;
 *   timedout: the job's timeout (v3d_*_job_timedout, v3d_sched.c:727-794);
 *        true when its reset bracket ran (the job is cancelled:
 *        DRM_GPU_SCHED_STAT_RESET), false for DRM_GPU_SCHED_STAT_NO_HANG — the
 *        job is back on the pending list: it progressed (bin/render/CSD), it
 *        runs synchronously (cache clean, CPU: upstream has no timedout_job
 *        for them, v3d_sched.c:820-828), or there is no bind to reset (the
 *        unbind's reset item ran, DEV-114; drm_sched_fini cancels it);
 *   free: drops the payload; `error` is the job's finished-fence error;
 *   bin_overflow: see pigra_v3d_sched_bin_overflow (hard-IRQ-off context).
 */
int pigra_v3d_rs_run(unsigned int queue, void *rs, struct pigra_v3d_job *job);
bool pigra_v3d_rs_csd_dispatches(void *rs);
bool pigra_v3d_rs_timedout(unsigned int queue, void *rs, struct pigra_v3d_job *job);
void pigra_v3d_rs_free(unsigned int queue, void *rs, int error);
void pigra_v3d_rs_bin_overflow(void *ctx, void *bin_rs);

#endif /* PIGRA_V3D_SCHED_SHIM_H */
