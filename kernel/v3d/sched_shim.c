// SPDX-License-Identifier: GPL-2.0
/*
 * v3d on drm_sched: the per-bind scheduler state, the per-fd entities and the
 * jobs of every queue. Contract in sched_shim.h.
 *
 * One mutex, pigra_v3d_sched_lock, guards the published bind
 * (pigra_v3d_sched_cur) and, of every bind, the list of fds whose entities
 * are live, the count of postcloses destroying theirs and the counters. A
 * bind's state is drmm memory of its drm_device, and the published bind holds
 * a reference on that device until the last step of its unbind: a probe that
 * fails after sched_init drops its own reference before ProbeUnwind runs the
 * teardown (driver.rs declares the unwind guard before the device), so without
 * it the unbind would run on freed memory. An fd holds its device as well, so a
 * postclose may lock and read its bind's state after the unbind.
 *
 * The lock is not held across a wait on queued jobs: a postclose takes its fd
 * off the list, destroys the entities unlocked (drm_sched_entity_flush waits
 * for the entity's queued jobs), then reports back, and the unbind waits for
 * those reports before drm_sched_fini. It is held across
 * drm_sched_entity_fini (the unbind) and _destroy (open's error path), which
 * wait for the scheduler's in-flight use of the entity (entity_idle,
 * sched_entity.c:316, completed after ops->run_job returns,
 * sched_main.c:1062-1063): no backend op takes it (lockdep does not see
 * completions).
 *
 * A job (struct pigra_v3d_job) lives from the ioctl's job_init to its
 * free_job and holds a reference on its drm_device and on this module for
 * that whole time: a job killed by an entity kill (the unbind's
 * drm_sched_entity_fini, a SIGKILLed postclose) is freed from system_wq once
 * its dependencies signal (sched_entity.c:244-281), which can be after the
 * unbind and after the fd closed. Its free_job is this module's text and
 * reads its bind's state (job->s), drmm memory. The module reference makes
 * rmmod fail EBUSY while such a job waits; module_put is free_job's last
 * statement, so only free_job's own epilogue runs after it, the same window as
 * every module_put at the end of a callback.
 *
 * The schedulers have a cancel_job, which upstream v3d's do not (7.4
 * v3d_sched.c:796-828): drm_sched_fini cancels and frees every job still on a
 * pending list (sched_main.c:1191-1201, :1235-1236), so each job's two
 * references drop at the unbind and rmmod works after it. Without one, a job
 * pending at drm_sched_fini is never freed (:1211-1215) and holds the device,
 * this module and its runtime-PM reference for good: the final suspend then
 * fails, and the next bind reads a dead hub. Before drm_sched_fini the unbind
 * drains the hardware slots on a powered GPU and resets a run that outlives
 * the drain (deviation DEV-66), so cancel_job meets no run still on the
 * engine.
 *
 * The runtime-PM reference of a job is taken by its first run, not by the
 * ioctl as upstream does (v3d_submit.c:283-288), and put by its free; a CPU
 * job takes none, as upstream's (v3d_submit.c:283-284: no hardware resources).
 * Deviation DEV-7: a job the unbind kills before it ran holds no
 * reference, so the unbind's final runtime suspend is not refused by it, and
 * its late free puts nothing into the next bind's usage count. A job that ran
 * is freed by the scheduler or cancelled and freed by drm_sched_fini, both
 * before the unbind's final runtime suspend, which therefore finds no job's
 * reference held. A failed resume fails the job (its fence carries the error)
 * where upstream's ioctl would return it.
 *
 * The hardware fence of a running job sits in its queue's slot
 * (pigra_v3d_sched_slot, upstream's queue->active_job, 7.4 v3d_irq.c:88-102).
 * Whoever takes it out of the slot under pigra_v3d_sched_slot_lock signals it,
 * exactly once: the IRQ (done), the end of a reset, a timeout's bracket or the
 * unbind's (the reset ended the run), or cancel_job (drm_sched_fini).
 * credit_limit 1 means one per queue. After drm_sched_fini the unbind checks
 * every slot empty, upstream's WARN_ON(active_job) (7.4 v3d_gem.c:380), so
 * the module statics start the next bind empty.
 *
 * Every GPU reset runs on the bind's ordered reset_wq, one at a time, as
 * upstream's (7.4 v3d_drv.h:213-217, v3d_sched.c:838): a timeout's in its
 * handler (every scheduler's timeout_wq), the unbind's as a work item queued
 * there and flushed (deviation DEV-66 is that the unbind resets at all). The
 * item first marks the bind no longer resettable, so no timeout resets while
 * drm_sched_fini tears the schedulers down (deviation DEV-114). Lock order in
 * sched_shim.h.
 */
#include <linux/align.h>
#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/compiler.h>
#include <linux/dma-fence.h>
#include <linux/dma-fence-unwrap.h>
#include <linux/dma-resv.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_exec.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>
#include <drm/gpu_scheduler.h>
#include "../common/verbose.h"
#include "fence_shim.h"
#include "sched_shim.h"
#include "stats_shim.h"

#define PIGRA_V3D_SCHED_QUEUES (PIGRA_V3D_QUEUE_CPU + 1)	/* V3D_MAX_QUEUES, v3d_drv.h:27 */
#define PIGRA_V3D_SCHED_CREDIT_LIMIT 1				/* v3d_sched.c:836 */
#define PIGRA_V3D_SCHED_TIMEOUT_MS 500				/* v3d_sched.c:837 */
#define PIGRA_V3D_JOB_CREDITS 1					/* v3d_submit.c:278-279 */
/* The unbind's wait for the hardware: a timeout, the wait of its handler on
 * the ordered reset_wq behind another queue's reset, its reset, and slack.
 */
#define PIGRA_V3D_SCHED_UNBIND_DRAIN_MS (4 * PIGRA_V3D_SCHED_TIMEOUT_MS)

/* The schedulers' names, module literals as upstream's (7.4 v3d_sched.c:843,
 * `args.name = name`). Their fences name their timeline by
 * fence->sched->name (sched_fence.c:92-96) only while unsignalled: 7.4
 * dma_fence_timeline_name / _driver_name test the signalled bit first and
 * give a signalled fence "signaled-timeline" / "detached-driver" without
 * calling the op (dma-fence.c:1225, :1187). Every fence of a job is signalled
 * before the job's free puts this module, so no unsignalled fence outlives
 * the text these point into. The six schedulers are drmm memory of the bind
 * (struct pigra_v3d_sched), as upstream's queue[] in struct v3d_dev (7.4
 * v3d_drv.h:173), freed with the device. As upstream v3d, nothing waits the
 * RCU grace period drm_sched_fini's kernel-doc asks for between the last
 * hardware-fence signal and the free (sched_main.c:1217-1220): a reader that
 * saw a fence unsignalled inside its RCU section just before the device's
 * last put may still read the name.
 */
static const char *const pigra_v3d_sched_names[PIGRA_V3D_SCHED_QUEUES] = {
	[PIGRA_V3D_QUEUE_BIN] = "pigra-v3d-bin",
	[PIGRA_V3D_QUEUE_RENDER] = "pigra-v3d-render",
	[PIGRA_V3D_QUEUE_TFU] = "pigra-v3d-tfu",
	[PIGRA_V3D_QUEUE_CSD] = "pigra-v3d-csd",
	[PIGRA_V3D_QUEUE_CACHE_CLEAN] = "pigra-v3d-cache-clean",
	[PIGRA_V3D_QUEUE_CPU] = "pigra-v3d-cpu",
};

struct pigra_v3d_sched {
	struct drm_device *drm;
	/* v3d->queue[q].sched (7.4 v3d_drv.h:65, :173): drmm memory, freed with
	 * the device.
	 */
	struct drm_gpu_scheduler sched[PIGRA_V3D_SCHED_QUEUES];
	/* v3d->reset_wq: every scheduler's timeout_wq (7.4 v3d_sched.c:838,
	 * :853), and the queue of the unbind's reset (unbind_reset below).
	 */
	struct workqueue_struct *reset_wq;
	/* Read and written only by reset_wq items (the timeout handlers and
	 * unbind_reset), which the ordered queue runs one at a time, so each sees
	 * the last one's write; set before the bind is published. False once the
	 * unbind's reset item ran: a later timeout resets nothing (NO_HANG,
	 * deviation DEV-114).
	 */
	bool resettable;
	/* The unbind's reset (deviation DEV-66), a work item on reset_wq; its
	 * inputs, written by the unbind before queue_work.
	 */
	struct work_struct unbind_reset;
	bool unbind_drained;		/* the drain saw every slot empty in time */
	u32 unbind_drain_ms;		/* its bound */
	/* Hardware fences: one context per queue, run order (v3d_gem.c:316,
	 * v3d_fence.c:17-19).
	 */
	u64 fence_context;
	atomic64_t emit_seqno[PIGRA_V3D_SCHED_QUEUES];
	/* v3d->sched_lock: the arms, chain dependencies, perfmon serialization
	 * and pushes of a submit (7.4 v3d_submit.c:478-506).
	 */
	struct mutex submit_lock;
	/* v3d->perfmon_state (7.4 v3d_drv.h:182-208), its serialization half
	 * (the lock, `active` and the global are Rust's, kernel/v3d/perfmon.rs).
	 * nperfmons: the perfmon objects alive on this bind, +1 at a create, -1
	 * at its final put (pigra_v3d_file_sched_perfmon_get / _put, 7.4
	 * v3d_perfmon.c:443, :221), so a perfmon a queued job still holds counts.
	 * Under submit_lock: perfmon_fence, the finished
	 * fence of the last job pushed with a perfmon, and last_hw_fence[q], the
	 * merge of every tracked job's finished fence on queue q (:407-418); put
	 * by the unbind after drm_sched_fini, as v3d_gem_destroy (7.4
	 * v3d_gem.c:382, :385).
	 */
	atomic_t nperfmons;
	struct dma_fence *perfmon_fence;
	struct dma_fence *last_hw_fence[PIGRA_V3D_SCHED_QUEUES];
	/* Under pigra_v3d_sched_lock: */
	struct list_head files;		/* fds whose entities are live */
	unsigned int closing;		/* postcloses destroying their entities */
	/* Counters printed by the unbind: entity sets opened, destroyed by
	 * their postclose, finished by the unbind.
	 */
	unsigned int opened, closed, finished;
	wait_queue_head_t closed_wq;	/* `closing` reached 0 */
	/* Set by pigra_v3d_sched_unbind_begin, before live_kill: a postclose's
	 * entity flush ends instead of waiting for its queued jobs.
	 */
	bool dying;
};

struct pigra_v3d_file_sched {
	struct pigra_v3d_sched *s;
	struct drm_sched_entity entity[PIGRA_V3D_SCHED_QUEUES];
	struct list_head node;		/* on s->files while live */
	bool finished;			/* the unbind finished the entities */
};

/* struct v3d_job (v3d_drv.h) reduced to what the scheduler side needs; the
 * hardware arguments, the BO references and the fd's reset accounting are in
 * the Rust payload `rs`, which lives in this job's allocation, after the
 * struct (pigra_v3d_job_init), as upstream's job types embed struct v3d_job
 * (7.4 v3d_submit.c:244-255).
 */
struct pigra_v3d_job {
	struct drm_sched_job base;
	struct pigra_v3d_sched *s;
	unsigned int queue;
	struct pigra_v3d_file_stats *fs;	/* own reference: per-fd stats */
	void *rs;				/* the payload area, from the push on */
	struct dma_fence *irq_fence;		/* the hardware fence of the last run */
	struct dma_fence *prev;			/* the finished fence of the job before it in its chain */
	bool ran;				/* a run reached it (RUN vs RESUBMIT) */
	bool pm_ref;				/* its first run took a runtime-PM reference (not CPU) */
	/* cancelled while on the hardware (cancel_job): the payload is never
	 * dropped, so its BO references stay held; its memory goes with the job
	 * (the hardware reads the BOs, never the payload)
	 */
	bool leak_payload;
	/* job->perfmon (7.4 v3d_drv.h): one reference on the submit's perfmon
	 * object (Rust `Arc`, kernel/v3d/perfmon.rs), put by the job's release
	 * (v3d_job_free, 7.4 v3d_submit.c:145-146); NULL without one.
	 */
	void *perfmon;
};

static DEFINE_MUTEX(pigra_v3d_sched_lock);
static struct pigra_v3d_sched *pigra_v3d_sched_cur;

struct pigra_v3d_sched_slot {
	struct dma_fence *fence;		/* own reference */
	struct pigra_v3d_file_stats *fs;	/* the running job's: alive while its fence is here */
	struct pigra_v3d_job *job;		/* the running job: alive while its fence is here */
};

static DEFINE_SPINLOCK(pigra_v3d_sched_slot_lock);
static struct pigra_v3d_sched_slot pigra_v3d_sched_slot[PIGRA_V3D_SCHED_QUEUES];

/* Rust (kernel/v3d/overflow.rs): the bin publish's `V3D_PTB_BPOS = 0`
 * (v3d_sched.c:196), called only by pigra_v3d_slot_publish under
 * pigra_v3d_sched_slot_lock: hard-IRQ-off context, one MMIO write, nothing
 * that sleeps. Declared here, beside its one caller and its lock.
 */
void pigra_v3d_rs_bin_clear_overflow(void);

/* Woken when a slot empties; the unbind waits on it (pigra_v3d_sched_unbind). */
static DECLARE_WAIT_QUEUE_HEAD(pigra_v3d_sched_slot_wq);

static atomic_t pigra_v3d_sched_ctr[PIGRA_V3D_SCHED_QUEUES][PIGRA_V3D_SCHED_CTR_COUNT];

static void pigra_v3d_sched_count(unsigned int queue, unsigned int which)
{
	atomic_inc(&pigra_v3d_sched_ctr[queue][which]);
}

u32 pigra_v3d_sched_counter(unsigned int queue, unsigned int which)
{
	if (queue >= PIGRA_V3D_SCHED_QUEUES || which >= PIGRA_V3D_SCHED_CTR_COUNT)
		return 0;
	return atomic_read(&pigra_v3d_sched_ctr[queue][which]);
}

/* One counter summed over the six queues (the unbind's perfmon line). */
static u32 pigra_v3d_sched_counter_sum(unsigned int which)
{
	unsigned int q;
	u32 sum = 0;

	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
		sum += pigra_v3d_sched_counter(q, which);
	return sum;
}

static struct pigra_v3d_job *to_pigra_v3d_job(struct drm_sched_job *sched_job)
{
	return container_of(sched_job, struct pigra_v3d_job, base);
}

static void pigra_v3d_slot_publish(unsigned int q, struct dma_fence *fence,
				   struct pigra_v3d_job *job)
{
	struct dma_fence *old;
	unsigned long flags;

	spin_lock_irqsave(&pigra_v3d_sched_slot_lock, flags);
	old = pigra_v3d_sched_slot[q].fence;
	pigra_v3d_sched_slot[q].fence = dma_fence_get(fence);
	pigra_v3d_sched_slot[q].fs = job->fs;
	pigra_v3d_sched_slot[q].job = job;
	if (q == PIGRA_V3D_QUEUE_BIN) {
		/* v3d_bin_job_run (v3d_sched.c:191-197): `active_job = job` and
		 * `V3D_PTB_BPOS = 0` in one queue_lock section, the lock the OOM
		 * work reads the active bin under (pigra_v3d_sched_bin_overflow).
		 * A chunk the OOM work hands out therefore goes either to the
		 * previous bin, before this BPOS = 0 drops it from the binner, or
		 * to this bin, after it.
		 */
		pigra_v3d_rs_bin_clear_overflow();
		/* counts a bin armed while a render runs: the overlap of bin(N+1)
		 * with render(N) that upstream's two queues give
		 */
		if (pigra_v3d_sched_slot[PIGRA_V3D_QUEUE_RENDER].fence)
			pigra_v3d_sched_count(q, PIGRA_V3D_SCHED_CTR_BIN_IN_RND);
	}
	spin_unlock_irqrestore(&pigra_v3d_sched_slot_lock, flags);
	/* credit_limit 1, and every end of a run empties the slot first */
	if (WARN_ONCE(old, "pigra-v3d: %s hardware slot still held at run\n",
		      pigra_v3d_sched_names[q])) {
		pigra_v3d_fence_signal_error(old, -ECANCELED);
		dma_fence_put(old);
	}
}

/* Hard-IRQ safe; a load and a barrier when nobody waits, the common case. */
static void pigra_v3d_slot_emptied(void)
{
	if (wq_has_sleeper(&pigra_v3d_sched_slot_wq))
		wake_up_all(&pigra_v3d_sched_slot_wq);
}

static bool pigra_v3d_slots_empty(void)
{
	unsigned long flags;
	unsigned int q;
	bool empty = true;

	spin_lock_irqsave(&pigra_v3d_sched_slot_lock, flags);
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
		empty &= !pigra_v3d_sched_slot[q].fence;
	spin_unlock_irqrestore(&pigra_v3d_sched_slot_lock, flags);
	return empty;
}

/* Takes the slot's fence if it is `only` (any, for NULL); the caller signals
 * it and puts the reference. NULL when someone else took it first.
 */
static struct dma_fence *pigra_v3d_slot_take(unsigned int q, struct dma_fence *only)
{
	struct dma_fence *fence;
	unsigned long flags;

	spin_lock_irqsave(&pigra_v3d_sched_slot_lock, flags);
	fence = pigra_v3d_sched_slot[q].fence;
	if (fence && (!only || fence == only)) {
		pigra_v3d_sched_slot[q].fence = NULL;
		pigra_v3d_sched_slot[q].fs = NULL;
		pigra_v3d_sched_slot[q].job = NULL;
	} else {
		fence = NULL;
	}
	spin_unlock_irqrestore(&pigra_v3d_sched_slot_lock, flags);
	if (fence)
		pigra_v3d_slot_emptied();
	return fence;
}

/* Every slot's fence gets `err`: the reset ended those runs (a timeout
 * bracket's end, or the unbind's reset item, deviation DEV-66).
 */
static unsigned int pigra_v3d_slots_end(int err)
{
	unsigned int q, n = 0;

	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
		struct dma_fence *fence = pigra_v3d_slot_take(q, NULL);

		if (fence) {
			pigra_v3d_fence_signal_error(fence, err);
			dma_fence_put(fence);
			n++;
		}
	}
	return n;
}

void pigra_v3d_sched_irq_done(unsigned int queue, void *pctr)
{
	struct pigra_v3d_file_stats *fs;
	struct pigra_v3d_job *job;
	struct dma_fence *fence;
	unsigned long flags;

	if (queue >= PIGRA_V3D_SCHED_QUEUES)
		return;
	spin_lock_irqsave(&pigra_v3d_sched_slot_lock, flags);
	fence = pigra_v3d_sched_slot[queue].fence;
	fs = pigra_v3d_sched_slot[queue].fs;
	job = pigra_v3d_sched_slot[queue].job;
	pigra_v3d_sched_slot[queue].fence = NULL;
	pigra_v3d_sched_slot[queue].fs = NULL;
	pigra_v3d_sched_slot[queue].job = NULL;
	/* v3d_irq_signal_fence (7.4 v3d_irq.c:88-102): the job's perfmon stopped
	 * with a capture (:96), its stats (:98), then the fence. The first two
	 * under the slot lock: `job` and `fs` are alive while the fence is in the
	 * slot, and the job's release passes this lock before it puts `fs` and
	 * its perfmon (pigra_v3d_job_release). The perfmon state lock (Rust)
	 * nests inside the slot lock (sched_shim.h).
	 */
	if (fence && job && job->perfmon)
		pigra_v3d_rs_perfmon_irq_stop(pctr, job->perfmon);
	if (fence)
		pigra_v3d_job_update_stats(fs, queue);
	spin_unlock_irqrestore(&pigra_v3d_sched_slot_lock, flags);
	/* A late IRQ: a reset or cancel_job ended this run first (upstream would
	 * dereference a NULL active_job here).
	 */
	if (!fence)
		return;
	pigra_v3d_sched_count(queue, PIGRA_V3D_SCHED_CTR_DONE);
	dma_fence_signal(fence);
	dma_fence_put(fence);
	pigra_v3d_slot_emptied();
}

/* After drm_sched_job_cleanup (or for a never-pushed job). Reads what it needs
 * of the bind before the device reference goes: `s` is drmm memory.
 */
static void pigra_v3d_job_release(struct pigra_v3d_job *job, int error)
{
	struct drm_device *drm = job->s->drm;
	unsigned long flags;

	if (job->leak_payload)
		drm_warn(drm, "pigra-v3d: %s job cancelled while still on the hardware: its BOs are leaked, not freed under a running engine\n",
			 pigra_v3d_sched_names[job->queue]);
	else if (job->rs)
		pigra_v3d_rs_free(job->queue, job->rs, error);
	dma_fence_put(job->irq_fence);
	dma_fence_put(job->prev);
	if (job->pm_ref) {
		/* v3d_pm_runtime_put (v3d_drv.h:666-669), from v3d_job_free */
		pm_runtime_mark_last_busy(drm->dev);
		pm_runtime_put_autosuspend(drm->dev);
	}
	/* An IRQ that took this job's fence from its slot uses `fs` and the
	 * perfmon under the slot lock (pigra_v3d_sched_irq_done): pass it before
	 * the puts.
	 */
	spin_lock_irqsave(&pigra_v3d_sched_slot_lock, flags);
	spin_unlock_irqrestore(&pigra_v3d_sched_slot_lock, flags);
	/* v3d_job_free's v3d_perfmon_put (7.4 v3d_submit.c:145-146); the final
	 * put of the object drops nperfmons (pigra_v3d_file_sched_perfmon_put).
	 */
	if (job->perfmon)
		pigra_v3d_rs_perfmon_put(job->perfmon);
	pigra_v3d_file_stats_put(job->fs);
	/* the payload area with it: dropped above, by Rust before an abort, or
	 * left undropped (leak_payload; never written)
	 */
	kfree(job);
	drm_dev_put(drm);
	module_put(THIS_MODULE);	/* last: see the header comment */
}

/* A queue whose run returns a hardware fence that its IRQ signals; the other
 * two, CACHE_CLEAN and CPU, run synchronously and return NULL
 * (v3d_cache_clean_job_run, v3d_cpu_job_run: v3d_sched.c:698-712, :675-696).
 */
static bool pigra_v3d_sched_hw_queue(unsigned int q)
{
	return q == PIGRA_V3D_QUEUE_BIN || q == PIGRA_V3D_QUEUE_RENDER || q == PIGRA_V3D_QUEUE_TFU ||
	       q == PIGRA_V3D_QUEUE_CSD;
}

/* v3d_bin_job_run, v3d_render_job_run, v3d_tfu_job_run, v3d_csd_job_run,
 * v3d_cpu_job_run, v3d_cache_clean_job_run (v3d_sched.c:195-254, :256-304,
 * :288-336, :347-406, :675-696, :698-712): the scheduler side; the register
 * writes and the CPU functions are Rust's (pigra_v3d_rs_run).
 */
static struct dma_fence *pigra_v3d_run_job(struct drm_sched_job *sched_job)
{
	struct pigra_v3d_job *job = to_pigra_v3d_job(sched_job);
	struct pigra_v3d_sched *s = job->s;
	const unsigned int q = job->queue;
	struct dma_fence *fence, *taken;
	bool first = !job->ran;
	int ret;

	/* Every run_job of 7.4 (v3d_sched.c:185-186, :246-247, :296-297,
	 * :346-347, :656-657, :682-683). Cancelled: the guilty job of a reset
	 * (resubmit sets -ECANCELED), or every job of a submit that failed after
	 * its arm (pigra_v3d_submit, 7.4 v3d_submit.c:517-522).
	 */
	if (unlikely(sched_job->s_fence->finished.error))
		return NULL;
	/* Deviation DEV-8: a render whose bin failed would read tile lists the
	 * bin never finished; a CSD whose INDIRECT_CSD CPU job failed (a vmap or
	 * the workgroup arithmetic, deviation DEV-1: pigra's CPU functions can
	 * fail where upstream's are `void`, 7.4 v3d_sched.c:400-444; the offsets
	 * are bound-checked at submit) would dispatch words that job never
	 * rewrote. Upstream checks only its own fence; here the error of the
	 * previous job's finished fence fails this one without touching the
	 * hardware. Not the cache clean: it runs whatever its render or CSD did,
	 * as upstream's v3d_cache_clean_job_run (v3d_sched.c:698-712).
	 */
	if ((q == PIGRA_V3D_QUEUE_RENDER || q == PIGRA_V3D_QUEUE_CSD) && job->prev &&
	    job->prev->error) {
		/* user-triggerable (an INDIRECT_CSD's workgroup counts): debug
		 * level, as upstream refuses user arguments (v3d_submit.c:1100)
		 */
		drm_dbg(s->drm, "pigra-v3d: %s job not run: the previous job of its chain failed: %d\n",
			pigra_v3d_sched_names[q], job->prev->error);
		return ERR_PTR(job->prev->error);
	}

	if (first) {
		/* v3d_submit.c:283-289: CPU jobs don't require hardware resources */
		if (q != PIGRA_V3D_QUEUE_CPU) {
			ret = pm_runtime_resume_and_get(s->drm->dev);
			if (ret < 0) {
				drm_err(s->drm, "pigra-v3d: %s job: runtime resume failed: %d\n",
					pigra_v3d_sched_names[q], ret);
				return ERR_PTR(ret);
			}
			job->pm_ref = true;
		}
		job->ran = true;
	}

	if (!pigra_v3d_sched_hw_queue(q)) {
		pigra_v3d_job_start_stats(job->fs, q);
		ret = pigra_v3d_rs_run(q, job->rs, job);
		pigra_v3d_job_update_stats(job->fs, q);
		pigra_v3d_sched_count(q, first ? PIGRA_V3D_SCHED_CTR_RUN : PIGRA_V3D_SCHED_CTR_RESUBMIT);
		if (ret)
			return ERR_PTR(ret);
		pigra_v3d_sched_count(q, PIGRA_V3D_SCHED_CTR_DONE);
		return NULL;
	}

	/* v3d_csd_job_run :359-367: no workgroups in some dimension, nothing to
	 * dispatch. Decided before the hardware fence and the slot (its
	 * `active_job`, :369). NULL completes the job at once
	 * (sched_main.c:1075-1077); its cache clean still runs.
	 */
	if (q == PIGRA_V3D_QUEUE_CSD && !pigra_v3d_rs_csd_dispatches(job->rs)) {
		pigra_v3d_sched_count(q, first ? PIGRA_V3D_SCHED_CTR_RUN : PIGRA_V3D_SCHED_CTR_RESUBMIT);
		pigra_v3d_sched_count(q, PIGRA_V3D_SCHED_CTR_DONE);
		return NULL;
	}

	fence = pigra_v3d_fence_create(q, s->fence_context + q, &s->emit_seqno[q]);
	if (!fence)
		return ERR_PTR(-ENOMEM);
	dma_fence_put(job->irq_fence);
	job->irq_fence = dma_fence_get(fence);

	/* published before the kick: the IRQ can fire right after it */
	pigra_v3d_slot_publish(q, fence, job);
	/* starts the job's stats (pigra_v3d_job_start_run_stats) before its
	 * register writes
	 */
	ret = pigra_v3d_rs_run(q, job->rs, job);
	if (ret) {
		taken = pigra_v3d_slot_take(q, fence);
		/* closes the interval the run may have opened, without counting the
		 * run: it never reached the hardware, and upstream counts only jobs
		 * that completed (v3d_drv.c:230-231)
		 */
		if (taken)
			pigra_v3d_job_abort_stats(job->fs, q);
		dma_fence_put(taken);
		pigra_v3d_fence_signal_error(fence, ret);
		dma_fence_put(fence);
		return ERR_PTR(ret);
	}
	pigra_v3d_sched_count(q, first ? PIGRA_V3D_SCHED_CTR_RUN : PIGRA_V3D_SCHED_CTR_RESUBMIT);
	return fence;	/* the creator reference is the scheduler's (gpu_scheduler.h run_job) */
}

/* v3d_bin_job_timedout, v3d_render_job_timedout, v3d_csd_job_timedout
 * (progress: NO_HANG, v3d_sched.c:727-765, :777-794), v3d_tfu_job_timedout
 * (always a reset, :769-775) — decided by Rust (pigra_v3d_rs_timedout). CPU
 * and CACHE_CLEAN have none upstream (:820-828), yet drm_sched arms their
 * timer too (sched_main.c:295-303): NO_HANG.
 */
static enum drm_gpu_sched_stat pigra_v3d_timedout_job(struct drm_sched_job *sched_job)
{
	struct pigra_v3d_job *job = to_pigra_v3d_job(sched_job);

	if (pigra_v3d_rs_timedout(job->queue, job->rs, job))
		return DRM_GPU_SCHED_STAT_RESET;
	/* Progressed (bin/render/CSD), a synchronous queue (CPU, cache clean),
	 * or no bind to reset (the unbind's reset item ran: drm_sched_fini is
	 * next, deviation DEV-114). NO_HANG puts the job back on the pending list
	 * (sched_main.c:317-329, :365-366), where the timer re-arms, the free
	 * work frees a finished job and fini's cancel_job and free_job reach the
	 * other; RESET or ENODEV would leave it off every list, never freed.
	 */
	return DRM_GPU_SCHED_STAT_NO_HANG;
}

/* v3d_sched_job_free (v3d_sched.c:90-96), v3d_job_cleanup, v3d_job_free */
static void pigra_v3d_job_free(struct drm_sched_job *sched_job)
{
	struct pigra_v3d_job *job = to_pigra_v3d_job(sched_job);
	int error = sched_job->s_fence->finished.error;

	if (error == -ESRCH)
		pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_ESRCH);
	pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_FREED);
	drm_sched_job_cleanup(sched_job);
	pigra_v3d_job_release(job, error);
}

/* Called by drm_sched_fini's drm_sched_cancel_remaining_jobs
 * (sched_main.c:1191-1201): signal the job's hardware fence with an error; the
 * scheduler frees the job itself right after (gpu_scheduler.h cancel_job).
 * Upstream v3d has none: its pending jobs leak at unbind with their device,
 * module and runtime-PM references.
 */
static void pigra_v3d_job_cancel(struct drm_sched_job *sched_job)
{
	struct pigra_v3d_job *job = to_pigra_v3d_job(sched_job);
	struct dma_fence *fence;

	pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_CANCEL);
	if (!job->irq_fence)	/* it never got that far: nothing on the hardware */
		return;
	/* Only a fence taken from the slot is ours to signal; one already taken
	 * was signalled by its taker (the IRQ, a reset bracket). A run still in
	 * the slot here outlived the unbind's drain and its reset
	 * (pigra_v3d_sched_unbind): the engine may still write its BOs, so they
	 * are leaked rather than freed under it (upstream, which has no
	 * cancel_job, leaks every such job).
	 */
	fence = pigra_v3d_slot_take(job->queue, job->irq_fence);
	if (!fence)
		return;
	job->leak_payload = true;
	pigra_v3d_fence_signal_error(fence, -ECANCELED);
	dma_fence_put(fence);
}

/* One table for all six queues (upstream has one per queue,
 * v3d_sched.c:796-828): every op, and every Rust callback behind it, branches
 * on the job's queue. Upstream's ops plus two. timedout_job for CPU and
 * CACHE_CLEAN: upstream has none, yet drm_sched arms their timer too
 * (sched_main.c:295-303) and its handler calls the op unchecked
 * (sched_main.c:354), so a CPU or cache-clean job that outlives its timeout
 * would call NULL there; ours returns NO_HANG (deviation DEV-116). cancel_job
 * for all (deviation DEV-66): drm_sched_fini frees every pending job
 * (sched_main.c:1235-1236), so its module and device references drop and rmmod
 * works after an unbind under load; upstream's pending jobs leak
 * (sched_main.c:1211-1215).
 */
static const struct drm_sched_backend_ops pigra_v3d_sched_migrated_ops = {
	.run_job = pigra_v3d_run_job,
	.timedout_job = pigra_v3d_timedout_job,
	.free_job = pigra_v3d_job_free,
	.cancel_job = pigra_v3d_job_cancel,
};

/* v3d_sched_fini (7.4 v3d_sched.c:893-904): the ready schedulers, then the queue. */
static void pigra_v3d_sched_fini_all(struct pigra_v3d_sched *s)
{
	unsigned int q;

	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
		if (s->sched[q].ready)
			drm_sched_fini(&s->sched[q]);
	}
	destroy_workqueue(s->reset_wq);
}

/* Reports that the bind's state goes, and its schedulers with it. A drmm
 * action of a successful sched_init, added after `s`: the release walk runs
 * the newest first (drm_managed.c:123, :70), so this runs right before `s` is
 * freed and before drm_dev_init_release puts drm->dev (drm_drv.c:704-713), an
 * action drm_dev_init adds before any of ours (drm_drv.c:765); drm_info may
 * therefore use the device. This is module text, like the drm_driver's release
 * that runs with it (drm_drv.c:928-931): every holder of the device pins this
 * module too (an fd or a dma-buf through fops.owner; a job, see the header).
 */
static void pigra_v3d_sched_released(struct drm_device *drm, void *res)
{
	pigra_verbose(drm_info, drm, "pigra-v3d: drm_sched bind state released (schedulers freed with it: drmm memory, as upstream v3d; %zu bytes)\n",
		 sizeof(struct pigra_v3d_sched));
}

static void pigra_v3d_sched_unbind_reset_work(struct work_struct *work);

int pigra_v3d_sched_init(struct drm_device *drm)
{
	struct pigra_v3d_sched *s;
	unsigned int q;
	u32 ablate_ms;
	int ret;

	s = drmm_kzalloc(drm, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->drm = drm;
	INIT_LIST_HEAD(&s->files);
	init_waitqueue_head(&s->closed_wq);
	INIT_WORK(&s->unbind_reset, pigra_v3d_sched_unbind_reset_work);
	ret = drmm_mutex_init(drm, &s->submit_lock);
	if (ret)
		return ret;
	s->fence_context = dma_fence_context_alloc(PIGRA_V3D_SCHED_QUEUES);

	s->reset_wq = alloc_ordered_workqueue("pigra_v3d_reset", 0);
	if (!s->reset_wq)
		return -ENOMEM;

	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
		/* v3d_queue_sched_init (7.4 v3d_sched.c:831-846) */
		struct drm_sched_init_args args = {
			.ops = &pigra_v3d_sched_migrated_ops,
			.num_rqs = DRM_SCHED_PRIORITY_COUNT,
			.credit_limit = PIGRA_V3D_SCHED_CREDIT_LIMIT,
			.timeout = msecs_to_jiffies(PIGRA_V3D_SCHED_TIMEOUT_MS),
			.timeout_wq = s->reset_wq,
			.name = pigra_v3d_sched_names[q],
			.dev = drm->dev,
		};

		ret = drm_sched_init(&s->sched[q], &args);
		if (ret) {
			drm_err(drm, "pigra-v3d: drm_sched_init(%s) failed: %d\n", pigra_v3d_sched_names[q], ret);
			goto err_fini;
		}
	}

	/* The plain form: drmm_add_action_or_reset would run the action on its
	 * own failure (drm_managed.c:172-174) and print a release that never was.
	 */
	ret = drmm_add_action(drm, pigra_v3d_sched_released, NULL);
	if (ret)
		goto err_fini;
	/* Before the bind is published: no timeout can fire on it yet, and the
	 * first reset_wq item finds it set (the queue's own ordering after that).
	 */
	WRITE_ONCE(s->resettable, true);

	/* Upstream creates the CSD and CACHE_CLEAN schedulers only with a CSD
	 * (v3d_sched.c:870-880, v3d_has_csd); V3D 7.1 has one, so all six.
	 */
	mutex_lock(&pigra_v3d_sched_lock);
	/* teardown_device unpublishes every bind before the next probe can run */
	WARN_ON(pigra_v3d_sched_cur);
	WRITE_ONCE(pigra_v3d_sched_cur, s);
	drm_dev_get(drm);	/* put by the unbind's last step */
	mutex_unlock(&pigra_v3d_sched_lock);
	ablate_ms = pigra_v3d_rs_ablate_unbind_drain_ms();
	if (ablate_ms)
		drm_warn(drm, "pigra-v3d: ABLATION: unbind drain bound %u ms (V3D_ABLATE_UNBIND_DRAIN_MS)\n",
			 ablate_ms);
	/* `reset: one bracket`: a timeout resets in the bracket of sched_shim.h.
	 * `schedulers: drmm`: they are the bind's drmm memory, as upstream's.
	 * `unbind reset: reset_wq`: the unbind's reset is a work item on the
	 * ordered reset queue. Test scripts match this line.
	 */
	pigra_verbose(drm_info, drm, "pigra-v3d: drm_sched up: %u schedulers (credit_limit %u, timeout %u ms, timeout_wq pigra_v3d_reset), jobs on: bin render tfu csd cpu cache-clean, reset: one bracket, schedulers: drmm, unbind reset: reset_wq\n",
		 PIGRA_V3D_SCHED_QUEUES, PIGRA_V3D_SCHED_CREDIT_LIMIT, PIGRA_V3D_SCHED_TIMEOUT_MS);
	return 0;

err_fini:
	/* Nothing was published (pigra_v3d_sched_cur), so no fd has an entity on
	 * these schedulers and no job was armed; the ready ones are finalised
	 * (v3d_sched_init's `fail:` calls v3d_sched_fini, 7.4
	 * v3d_sched.c:888-890, :893-904) and `s`, with them, is freed with the
	 * device.
	 */
	pigra_v3d_sched_fini_all(s);
	return ret;
}

static bool pigra_v3d_sched_none_closing(struct pigra_v3d_sched *s)
{
	return READ_ONCE(s->closing) == 0;
}

/* The unbind's reset (deviation DEV-66), on the bind's ordered reset_wq: the
 * queue runs it after any timeout handler already running or queued and
 * before any queued later (alloc_ordered_workqueue: one item at a time, in
 * queueing order), so it never interleaves with a timeout's bracket: the
 * exclusion upstream's reset_lock gave and 7.4 dropped as redundant with the
 * same queue (7.4 v3d_sched.c:696-725). It first marks the bind no longer
 * resettable (deviation DEV-114): every later timeout handler finds no bind
 * to reset (NO_HANG; drm_sched_fini cancels its job), so no bracket's
 * drm_sched_start queues work on the destroyed submit_wq of a scheduler
 * drm_sched_fini already finalised (7.4 sched_main.c:508, :1335-1336, after
 * :1239). A timer of a scheduler not yet finalised still fires after the
 * drain: it takes the first pending job whatever its fence's state
 * (sched_main.c:340-354), and only the free work (:926) or that scheduler's
 * own fini (:1232) cancels it; upstream v3d's v3d_sched_fini loop (7.4
 * v3d_sched.c:898-901) leaves that window open. No bracket can open between
 * this reset and its slots_end (no other item runs in between). The slots are
 * judged again here because a drain can succeed inside a bracket, between its
 * end's slots_end, which empties every slot and wakes the drain, and its
 * resubmit, which puts the innocent runs back on the hardware; this item runs
 * after that bracket's end. The reset waits for the IRQ handlers
 * (synchronize_irq) and the binner's OOM work (cancel_work_sync), neither of
 * which waits on reset_wq.
 */
static void pigra_v3d_sched_unbind_reset_work(struct work_struct *work)
{
	struct pigra_v3d_sched *s = container_of(work, struct pigra_v3d_sched, unbind_reset);

	WRITE_ONCE(s->resettable, false);
	if (s->unbind_drained && pigra_v3d_slots_empty())
		return;
	if (!s->unbind_drained)
		drm_warn(s->drm, "pigra-v3d: drm_sched unbind: a job still on the hardware after %u ms; resetting the GPU to end it\n",
			 s->unbind_drain_ms);
	else
		drm_warn(s->drm, "pigra-v3d: drm_sched unbind: a job still on the hardware after a reset's resubmit; resetting the GPU to end it\n");
	pigra_v3d_rs_unbind_reset();
	pigra_v3d_slots_end(-ECANCELED);
}

/* The unbind's scheduler teardown (sched_shim.h), before the final runtime
 * suspend: the GPU is still powered for the drain and the reset, and the
 * jobs' frees (cancel_job) put their runtime-PM references, so the suspend
 * then succeeds (deviation DEV-111: upstream finalises its schedulers after
 * the suspend, 7.4 v3d_drv.c:476-482).
 */
void pigra_v3d_sched_unbind(void)
{
	struct pigra_v3d_file_sched *f, *tmp;
	struct pigra_v3d_sched *s;
	unsigned int q, left;

	mutex_lock(&pigra_v3d_sched_lock);
	s = pigra_v3d_sched_cur;
	if (!s) {
		mutex_unlock(&pigra_v3d_sched_lock);
		return;
	}
	WRITE_ONCE(pigra_v3d_sched_cur, NULL);	/* every later open: ENODEV */
	list_for_each_entry_safe(f, tmp, &s->files, node) {
		/* drm_sched_entity_fini, not _destroy: it waits for no queued
		 * job, it kills them (sched_entity.c:401-420), only for the
		 * scheduler's in-flight use of the entity; the fd stays open.
		 * A killed job is freed once its dependencies signal
		 * (sched_entity.c:244-281) and keeps this module and the
		 * device until then (header).
		 */
		for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
			drm_sched_entity_fini(&f->entity[q]);
		WRITE_ONCE(f->finished, true);
		list_del_init(&f->node);
		s->finished++;
	}
	mutex_unlock(&pigra_v3d_sched_lock);

	wait_event(s->closed_wq, pigra_v3d_sched_none_closing(s));

	/* No entity has a queued job left, so the schedulers start nothing new:
	 * wait for the runs on the hardware to end, by the IRQ or a timeout's
	 * reset (still possible here), before drm_sched_fini cancels and frees
	 * their jobs, whose free puts the BOs the hardware may still be writing.
	 * Bounded by a timeout plus its reset; past that the unbind resets the
	 * GPU itself and ends the runs' hardware fences: a cancelled bin's render
	 * would otherwise be freed, BOs and overflow chunks with it, under the
	 * running binner. Deviation DEV-66: upstream's remove finalises its
	 * schedulers with such a run still on the engine and only WARNs (7.4
	 * v3d_gem.c:374-381); that unbind under GL load hung a Pi 5. A nonzero
	 * V3D_ABLATE_UNBIND_DRAIN_MS (drm.rs) replaces the bound, so that a test
	 * reaches the reset.
	 */
	s->unbind_drain_ms = pigra_v3d_rs_ablate_unbind_drain_ms() ?: PIGRA_V3D_SCHED_UNBIND_DRAIN_MS;
	s->unbind_drained = wait_event_timeout(pigra_v3d_sched_slot_wq, pigra_v3d_slots_empty(),
					       msecs_to_jiffies(s->unbind_drain_ms)) != 0;

	/* The unbind's reset judgement and reset as one item on the bind's
	 * ordered reset_wq, like every timeout's reset
	 * (pigra_v3d_sched_unbind_reset_work), flushed here. The unbind holds no
	 * lock across the flush; drm_sched_fini below waits for a
	 * timeout handler that started after it (cancel_delayed_work_sync,
	 * 7.4 sched_main.c:1232).
	 */
	WARN_ON(!queue_work(s->reset_wq, &s->unbind_reset));
	flush_work(&s->unbind_reset);

	/* v3d_sched_fini (drm_sched_fini × 6, the reset queue), whose
	 * cancel_job frees every job still pending (sched_main.c:1235-1236).
	 */
	pigra_v3d_sched_fini_all(s);
	/* Upstream's WARN_ON(v3d->queue[q].active_job) (7.4 v3d_gem.c:380): after
	 * the drain, the reset item and cancel_job no slot can still hold a run;
	 * one that does is a pigra defect, ended here so the module statics
	 * start the next bind empty.
	 */
	left = pigra_v3d_slots_end(-ECANCELED);
	WARN_ONCE(left, "pigra-v3d: drm_sched unbind: %u hardware slot(s) still held after drm_sched_fini\n",
		  left);
	/* v3d_gem_destroy (7.4 v3d_gem.c:382, :385): the perfmon serialization's
	 * fences, after v3d_sched_fini. No submit can reach `s` any more: the
	 * live gate is closed and every entity is finished.
	 */
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
		dma_fence_put(s->last_hw_fence[q]);
		s->last_hw_fence[q] = NULL;
	}
	dma_fence_put(s->perfmon_fence);
	s->perfmon_fence = NULL;

	mutex_lock(&pigra_v3d_sched_lock);
	pigra_verbose(drm_info, s->drm, "pigra-v3d: drm_sched unbind: fd entity sets opened=%u closed=%u finished-at-unbind=%u; %u schedulers finalised; tfu jobs pushed=%u run=%u resubmit=%u done=%u reset=%u cancel=%u esrch=%u freed=%u (module totals)\n",
		 s->opened, s->closed, s->finished, PIGRA_V3D_SCHED_QUEUES,
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_PUSHED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_RUN),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_RESUBMIT),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_DONE),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_RESET),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_CANCEL),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_ESRCH),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_TFU, PIGRA_V3D_SCHED_CTR_FREED));
	pigra_verbose(drm_info, s->drm, "pigra-v3d: drm_sched unbind: cl jobs bin pushed=%u run=%u resubmit=%u done=%u reset=%u cancel=%u esrch=%u freed=%u bin-in-rnd=%u; render pushed=%u run=%u resubmit=%u done=%u reset=%u cancel=%u esrch=%u freed=%u; clean pushed=%u run=%u done=%u freed=%u (module totals)\n",
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_PUSHED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_RUN),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_RESUBMIT),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_DONE),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_RESET),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_CANCEL),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_ESRCH),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_FREED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_BIN, PIGRA_V3D_SCHED_CTR_BIN_IN_RND),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_PUSHED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_RUN),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_RESUBMIT),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_DONE),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_RESET),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_CANCEL),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_ESRCH),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_RENDER, PIGRA_V3D_SCHED_CTR_FREED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CACHE_CLEAN, PIGRA_V3D_SCHED_CTR_PUSHED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CACHE_CLEAN, PIGRA_V3D_SCHED_CTR_RUN),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CACHE_CLEAN, PIGRA_V3D_SCHED_CTR_DONE),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CACHE_CLEAN, PIGRA_V3D_SCHED_CTR_FREED));
	/* Its own line: the `cl jobs` one is parsed by position. Clean counts are
	 * on the line above, CL's and CSD's together.
	 */
	pigra_verbose(drm_info, s->drm, "pigra-v3d: drm_sched unbind: csd jobs pushed=%u run=%u resubmit=%u done=%u reset=%u cancel=%u esrch=%u freed=%u; cpu jobs pushed=%u run=%u done=%u esrch=%u freed=%u (module totals)\n",
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_PUSHED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_RUN),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_RESUBMIT),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_DONE),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_RESET),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_CANCEL),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_ESRCH),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CSD, PIGRA_V3D_SCHED_CTR_FREED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CPU, PIGRA_V3D_SCHED_CTR_PUSHED),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CPU, PIGRA_V3D_SCHED_CTR_RUN),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CPU, PIGRA_V3D_SCHED_CTR_DONE),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CPU, PIGRA_V3D_SCHED_CTR_ESRCH),
		 pigra_v3d_sched_counter(PIGRA_V3D_QUEUE_CPU, PIGRA_V3D_SCHED_CTR_FREED));
	/* Perfmon serialization, summed over the six queues. */
	pigra_verbose(drm_info, s->drm, "pigra-v3d: drm_sched unbind: perfmon serialization pm_serial=%u pm_behind=%u pm_merged=%u pm_enomem=%u (module totals)\n",
		 pigra_v3d_sched_counter_sum(PIGRA_V3D_SCHED_CTR_PM_SERIAL),
		 pigra_v3d_sched_counter_sum(PIGRA_V3D_SCHED_CTR_PM_BEHIND),
		 pigra_v3d_sched_counter_sum(PIGRA_V3D_SCHED_CTR_PM_MERGED),
		 pigra_v3d_sched_counter_sum(PIGRA_V3D_SCHED_CTR_PM_ENOMEM));
	mutex_unlock(&pigra_v3d_sched_lock);
	drm_dev_put(s->drm);	/* last: may release the device and `s` with it */
}

int pigra_v3d_file_sched_open(struct drm_device *drm, struct pigra_v3d_file_sched **out)
{
	struct drm_gpu_scheduler *sched;
	struct pigra_v3d_file_sched *f;
	struct pigra_v3d_sched *s;
	int q, ret;

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	INIT_LIST_HEAD(&f->node);

	mutex_lock(&pigra_v3d_sched_lock);
	s = pigra_v3d_sched_cur;
	if (!s || s->drm != drm) {
		ret = -ENODEV;
		goto err_unlock;
	}
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
		sched = &s->sched[q];
		ret = drm_sched_entity_init(&f->entity[q], DRM_SCHED_PRIORITY_NORMAL, &sched, 1, NULL);
		if (ret)
			goto err_entities;
	}
	f->s = s;
	list_add_tail(&f->node, &s->files);
	s->opened++;
	mutex_unlock(&pigra_v3d_sched_lock);
	*out = f;
	return 0;

err_entities:
	/* v3d_open's err path (v3d_drv.c:175-178): the entities made so far */
	while (--q >= 0)
		drm_sched_entity_destroy(&f->entity[q]);
err_unlock:
	mutex_unlock(&pigra_v3d_sched_lock);
	kfree(f);
	return ret;
}

/* drm_sched_entity_is_idle (7.4 sched_entity.c:204-218, static there): the
 * three tests under entity->lock, which guards `stopped`
 * (7.4 gpu_scheduler.h:100-106), or the bind is dying, outside the lock. The
 * lock is safe in the wait_event condition (upstream's own flush does the
 * same, :368-376), and entity->lock is never taken in hard IRQ.
 */
static bool pigra_v3d_entity_idle(struct pigra_v3d_sched *s, struct drm_sched_entity *e)
{
	bool idle = false;

	spin_lock(&e->lock);
	if (list_empty(&e->list) || spsc_queue_count(&e->job_queue) == 0 || e->stopped)
		idle = true;
	spin_unlock(&e->lock);
	return idle || READ_ONCE(s->dying);
}

/* drm_sched_entity_flush (7.4 sched_entity.c:354-384) minus its last-user kill on
 * SIGKILL (drm_sched_entity_fini kills what is left right after), plus an end
 * at the unbind: upstream's killable wait for the fd's queued jobs has no
 * bound, and a postclose runs inside the live gate, so a job whose dependency
 * never signals would hold live_kill, and the unbind with it, forever. Once
 * pigra_v3d_sched_unbind_begin marks the bind dying the wait ends and
 * drm_sched_entity_fini kills the queued jobs (-ESRCH once their dependencies
 * signal).
 */
static void pigra_v3d_entity_flush(struct pigra_v3d_sched *s, struct drm_sched_entity *e)
{
	/* No `rq` test, as 7.4 (:363): every entity of ours was initialised on
	 * the published bind's schedulers (pigra_v3d_file_sched_open), whose
	 * drm_sched_fini runs only after the unbind finished every fd's entities.
	 */
	struct drm_gpu_scheduler *sched = e->rq->sched;

	if (current->flags & PF_EXITING)
		wait_event_timeout(sched->job_scheduled, pigra_v3d_entity_idle(s, e),
				   MAX_WAIT_SCHED_ENTITY_Q_EMPTY);
	else
		wait_event_killable(sched->job_scheduled, pigra_v3d_entity_idle(s, e));
}

void pigra_v3d_sched_unbind_begin(void)
{
	struct pigra_v3d_sched *s;
	unsigned int q;

	mutex_lock(&pigra_v3d_sched_lock);
	s = pigra_v3d_sched_cur;
	if (s) {
		WRITE_ONCE(s->dying, true);
		/* the flushes wait on their scheduler's job_scheduled */
		for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
			wake_up_all(&s->sched[q].job_scheduled);
	}
	mutex_unlock(&pigra_v3d_sched_lock);
}

void pigra_v3d_file_sched_close(struct pigra_v3d_file_sched *f)
{
	struct pigra_v3d_sched *s;
	unsigned int q;

	if (!f)
		return;
	s = f->s;

	mutex_lock(&pigra_v3d_sched_lock);
	if (f->finished) {
		mutex_unlock(&pigra_v3d_sched_lock);
		kfree(f);
		return;
	}
	list_del_init(&f->node);
	WRITE_ONCE(s->closing, s->closing + 1);
	mutex_unlock(&pigra_v3d_sched_lock);

	/* drm_sched_entity_destroy (sched_entity.c:424-428) with our flush */
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
		pigra_v3d_entity_flush(s, &f->entity[q]);
		drm_sched_entity_fini(&f->entity[q]);
	}

	mutex_lock(&pigra_v3d_sched_lock);
	WRITE_ONCE(s->closing, s->closing - 1);
	s->closed++;
	mutex_unlock(&pigra_v3d_sched_lock);
	wake_up_all(&s->closed_wq);
	kfree(f);
}

/* v3d_submit_add_job (v3d_submit.c:257-305), minus the runtime-PM reference
 * (header) and the global stats (stats_shim.c keeps them per queue). One
 * kzalloc for the job and its payload area, as upstream's of the queue's job
 * type (:268, sizes :244-255); the area starts at the first
 * PIGRA_V3D_PAYLOAD_ALIGN boundary after the struct, inside an allocation
 * kmalloc aligns at least that much.
 */
int pigra_v3d_job_init(struct pigra_v3d_file_sched *f, struct drm_file *file,
		       unsigned int queue, size_t payload_size, struct pigra_v3d_file_stats *fs,
		       struct pigra_v3d_job **out, void **payload)
{
	const size_t payload_offset = ALIGN(sizeof(struct pigra_v3d_job), PIGRA_V3D_PAYLOAD_ALIGN);
	struct pigra_v3d_job *job;
	int ret;

	BUILD_BUG_ON(PIGRA_V3D_PAYLOAD_ALIGN > ARCH_KMALLOC_MINALIGN);
	if (!f || queue >= PIGRA_V3D_SCHED_QUEUES)
		return -EINVAL;
	/* The unbind finishes the entities only after live_kill, which admits
	 * no ioctl any more (teardown_device): a check that fails loud, not a
	 * race to close.
	 */
	if (READ_ONCE(f->finished))
		return -ENODEV;

	job = kzalloc(size_add(payload_offset, payload_size), GFP_KERNEL);
	if (!job)
		return -ENOMEM;
	ret = drm_sched_job_init(&job->base, &f->entity[queue], PIGRA_V3D_JOB_CREDITS, f,
				 file->client_id);
	if (ret) {
		kfree(job);
		return ret;
	}
	job->s = f->s;
	job->queue = queue;
	job->fs = pigra_v3d_file_stats_get(fs);
	drm_dev_get(job->s->drm);
	__module_get(THIS_MODULE);	/* inside an ioctl of this module: it is live */
	*out = job;
	*payload = (char *)job + payload_offset;
	return 0;
}

/* v3d_job_add_syncobjs' drm_sched_job_add_syncobj_dependency (7.4
 * v3d_submit.c:213-217, :231-237; sched_main.c:718-731): handle 0 is ignored,
 * every other failure returned, -ENOENT for a handle that does not resolve
 * included (7.2 tolerated it, 7.2 v3d_submit.c:209-214, :229-233). The fence's
 * state is read for the returned count before the scheduler takes it.
 */
int pigra_v3d_job_add_syncobj(struct pigra_v3d_job *job, struct drm_file *file, u32 handle)
{
	struct dma_fence *fence;
	bool pending;
	int ret;

	if (!handle)
		return 0;
	ret = drm_syncobj_find_fence(file, handle, 0, 0, &fence);
	if (ret)
		return ret;
	pending = !dma_fence_is_signaled(fence);
	ret = drm_sched_job_add_dependency(&job->base, fence);	/* consumes the reference */
	if (ret)
		return ret;
	return pending ? 1 : 0;
}

/* v3d_attach_perfmon_to_jobs' `jobs[i]->perfmon = perfmon` with one
 * reference per job (7.4 v3d_submit.c:340-344): `perfmon` is that reference,
 * now the job's, put by its release (pigra_v3d_job_release, v3d_job_free
 * :145-146). The object keeps nperfmons up while any job holds it.
 */
int pigra_v3d_job_attach_perfmon(struct pigra_v3d_job *job, void *perfmon)
{
	if (WARN_ON_ONCE(!job || !perfmon || job->perfmon))
		return -EINVAL;
	job->perfmon = perfmon;
	return 0;
}

void *pigra_v3d_job_perfmon(struct pigra_v3d_job *job)
{
	return job ? job->perfmon : NULL;
}

/* `atomic_inc(&v3d->perfmon_state.nperfmons)` of a create (7.4
 * v3d_perfmon.c:443) on the fd's bind; the bind is the perfmon's
 * `perfmon->v3d`, which its final put decrements (:221).
 */
void *pigra_v3d_file_sched_perfmon_get(struct pigra_v3d_file_sched *f)
{
	if (WARN_ON_ONCE(!f))
		return NULL;
	atomic_inc(&f->s->nperfmons);
	return f->s;
}

void pigra_v3d_file_sched_perfmon_put(void *bind)
{
	struct pigra_v3d_sched *s = bind;

	if (s)
		atomic_dec(&s->nperfmons);
}

/* v3d_serialize_for_perfmon (7.4 v3d_submit.c:364-419), for one armed job
 * whose finished fence is `done`. Nothing while no perfmon is alive
 * (:373-374), nor for a job without one while a global perfmon is set
 * (:376-379). A job with a perfmon waits every queue's unsignalled tracked
 * work (:383-391); one without waits the last perfmon job (:392-397). Then
 * the job's fence is merged into its queue's (:405-411) and, for a perfmon
 * job, becomes the perfmon fence (:413-416). -ENOMEM when the merge cannot
 * be allocated; a dependency's xa_alloc error otherwise.
 */
static int pigra_v3d_serialize_for_perfmon(struct pigra_v3d_sched *s, struct pigra_v3d_job *job,
					   struct dma_fence *done)
{
	struct dma_fence *merged;
	unsigned int q;
	int ret;

	lockdep_assert_held(&s->submit_lock);

	if (!atomic_read(&s->nperfmons))
		return 0;
	/* the global under the perfmon state lock (:378-381): Rust's, nested in
	 * submit_lock (sched_shim.h lock order)
	 */
	if (!job->perfmon && pigra_v3d_rs_global_perfmon())
		return 0;

	if (job->perfmon) {
		for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++) {
			struct dma_fence *f = s->last_hw_fence[q];

			if (!f || dma_fence_is_signaled(f))
				continue;
			ret = drm_sched_job_add_dependency(&job->base, dma_fence_get(f));
			if (ret)
				return ret;
		}
		pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_PM_SERIAL);
	} else if (s->perfmon_fence && !dma_fence_is_signaled(s->perfmon_fence)) {
		ret = drm_sched_job_add_dependency(&job->base, dma_fence_get(s->perfmon_fence));
		if (ret)
			return ret;
		pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_PM_BEHIND);
	}

	/* A queue is fed by every fd's entity, so its jobs can complete out of
	 * order: the merge keeps every one still pending (:402-406).
	 */
	merged = dma_fence_unwrap_merge(s->last_hw_fence[job->queue], done);
	if (!merged) {
		pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_PM_ENOMEM);
		return -ENOMEM;
	}
	dma_fence_put(s->last_hw_fence[job->queue]);
	s->last_hw_fence[job->queue] = merged;
	pigra_v3d_sched_count(job->queue, PIGRA_V3D_SCHED_CTR_PM_MERGED);

	if (job->perfmon) {
		dma_fence_put(s->perfmon_fence);
		s->perfmon_fence = dma_fence_get(done);
	}
	return 0;
}

int pigra_v3d_submit(struct pigra_v3d_job **jobs, void **rs, unsigned int n,
		     struct pigra_v3d_bo_set *sets, unsigned int nsets,
		     unsigned int *pushed, struct dma_fence **done)
{
	struct dma_fence *last_finished;
	struct pigra_v3d_sched *s;
	struct drm_gem_object *obj;
	struct drm_exec exec;
	unsigned int i, k, last;
	int ret = 0;

	*pushed = 0;
	if (!n || n > PIGRA_V3D_SCHED_CHAIN_MAX || nsets > PIGRA_V3D_SCHED_BO_SETS_MAX)
		return -EINVAL;
	for (k = 0; k < nsets; k++) {
		if (sets[k].dep_job >= n)
			return -EINVAL;
		sets[k].implicit = 0;
	}
	s = jobs[0]->s;
	last = n - 1;

	/* v3d_submit_lock_reservations (7.4 v3d_submit.c:25-66): one drm_exec
	 * over every job's BOs, one fence slot each (:36-37). A BO in two sets
	 * is locked once (DRM_EXEC_IGNORE_DUPLICATES) and gets the one last fence
	 * once. INDIRECT_CSD's CPU and CSD sets are one submit since 7.4 (:1585).
	 * The sets' arrays are read here and in the implicit dependencies below,
	 * before the push, never after it.
	 */
	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT | DRM_EXEC_IGNORE_DUPLICATES, 0);
	drm_exec_until_all_locked(&exec) {
		for (k = 0; k < nsets; k++) {
			ret = drm_exec_prepare_array(&exec, sets[k].bos, sets[k].nbos, 1);
			if (ret)
				break;
		}
		drm_exec_retry_on_contention(&exec);
		if (ret)
			goto fail;
	}
	/* has_implicit_dep (:46-59, table :246-257), each set's dep_job only:
	 * the render, TFU, CSD or CPU job, never a bin or clean. Every fence on
	 * the BOs, write = true, whatever driver made it, as
	 * drm_sched_job_add_implicit_dependencies does through
	 * drm_sched_job_add_resv_dependencies (sched_main.c:785-790, :746-767).
	 * Open-coded only to count the pending ones.
	 */
	for (k = 0; k < nsets; k++) {
		struct pigra_v3d_job *dep = jobs[sets[k].dep_job];

		for (i = 0; i < sets[k].nbos; i++) {
			struct dma_resv_iter cursor;
			struct dma_fence *fence;

			dma_resv_for_each_fence(&cursor, sets[k].bos[i]->resv, dma_resv_usage_rw(true),
						fence) {
				bool pending = !dma_fence_is_signaled(fence);

				ret = drm_sched_job_add_dependency(&dep->base, dma_fence_get(fence));
				if (ret)
					goto fail;
				if (pending)
					sets[k].implicit++;
			}
		}
	}

	/* v3d_submit_jobs (7.4 v3d_submit.c:471-530), atomic: under the submit
	 * lock every job is armed (:480-488), each depends on the finished fence
	 * of the one before it (:490-495), each is serialized for perfmon
	 * (:497-501), and only then are they all pushed (:503-504). A failure
	 * after the arm puts its error on every finished fence and still pushes
	 * every job, which then runs nothing (pigra_v3d_run_job), and no BO gets a
	 * fence (:516-529): drm_sched forbids aborting an armed job
	 * (sched_main.c:826-829).
	 */
	mutex_lock(&s->submit_lock);
	for (i = 0; i < n; i++) {
		jobs[i]->rs = rs[i];
		drm_sched_job_arm(&jobs[i]->base);
	}
	/* Until its push a job is this caller's, so its finished fence is read
	 * without a reference of its own; prev and the dependency take theirs.
	 */
	for (i = 1; i < n; i++) {
		struct dma_fence *prev = &jobs[i - 1]->base.s_fence->finished;

		jobs[i]->prev = dma_fence_get(prev);
		ret = drm_sched_job_add_dependency(&jobs[i]->base, dma_fence_get(prev));
		if (ret)
			goto err;
	}
	for (i = 0; i < n; i++) {
		ret = pigra_v3d_serialize_for_perfmon(s, jobs[i], &jobs[i]->base.s_fence->finished);
		if (ret)
			goto err;
	}
	/* The one fence read after the push, the BOs' and *done's below, gets
	 * the one reference, taken while every job is still unpushed and only
	 * once nothing can fail, so the error path holds none: a pushed job may
	 * be freed by the scheduler, this fence not. Upstream
	 * holds its job references across the same reads until
	 * v3d_submit_put_jobs (7.4 v3d_submit.c:512).
	 */
	last_finished = dma_fence_get(&jobs[last]->base.s_fence->finished);
	for (i = 0; i < n; i++) {
		pigra_v3d_sched_count(jobs[i]->queue, PIGRA_V3D_SCHED_CTR_PUSHED);
		drm_sched_entity_push_job(&jobs[i]->base);
	}
	mutex_unlock(&s->submit_lock);
	*pushed = n;
	/* v3d_submit_attach_object_fences (7.4 v3d_submit.c:421-438): the last
	 * job's finished fence on every BO of every job, WRITE, INDIRECT_CSD's
	 * CPU BOs included. Through
	 * drm_exec's list of the locked BOs, which is every set's BOs, each once,
	 * with drm_exec's own reference (drm_exec.c:169): the sets' arrays are
	 * the payloads', which are the scheduler's from the push on, so they are
	 * not read past it (upstream's job->bo lives on in the ioctl's own job
	 * reference, put at v3d_submit.c:512 after the attach; the scheduler's
	 * is v3d_submit.c:487).
	 * Each BO once instead of once per set: the second add of the same fence
	 * only replaced the first.
	 */
	drm_exec_for_each_locked_object(&exec, obj)
		dma_resv_add_fence(obj->resv, last_finished, DMA_RESV_USAGE_WRITE);
	drm_exec_fini(&exec);
	*done = last_finished;	/* the reference above, handed over */
	return 0;

err:
	for (i = 0; i < n; i++)
		dma_fence_set_error(&jobs[i]->base.s_fence->finished, ret);
	for (i = 0; i < n; i++) {
		pigra_v3d_sched_count(jobs[i]->queue, PIGRA_V3D_SCHED_CTR_PUSHED);
		drm_sched_entity_push_job(&jobs[i]->base);
	}
	mutex_unlock(&s->submit_lock);
	*pushed = n;
	drm_exec_fini(&exec);
	return ret;

fail:
	drm_exec_fini(&exec);
	return ret;
}

struct dma_fence *pigra_v3d_job_done_fence(struct pigra_v3d_job *job)
{
	/* upstream's job->base.done_fence (v3d_submit.c:393) */
	return &job->base.s_fence->finished;
}

void pigra_v3d_job_start_run_stats(struct pigra_v3d_job *job)
{
	pigra_v3d_job_start_stats(job->fs, job->queue);
}

int pigra_v3d_sched_bin_overflow(void *ctx)
{
	struct pigra_v3d_job *job;
	unsigned long flags;
	int attached = 0;

	/* v3d_overflow_mem_work (v3d_irq.c:62-82): the active bin job, read under
	 * the queue lock, gets the chunk. Here the MMU flush (:79) and BPOA/BPOS
	 * run under the same lock (Rust, pigra_v3d_rs_bin_overflow), and a bin's
	 * publish writes BPOS = 0 under it too (pigra_v3d_slot_publish,
	 * v3d_sched.c:191-197), so a chunk never goes to a bin other than the one
	 * whose render it is recorded for: a late work item of an earlier bin that
	 * finds the next bin running gives it the chunk, as upstream's comment
	 * allows (v3d_irq.c:63-70), owned by the next bin's render. Upstream runs
	 * the flush and BPOA/BPOS after its unlock (:77-82), deviation DEV-79.
	 * The caller (overflow.rs) frees the chunk itself when 0 is returned, as
	 * upstream's `goto out` (:71-72, :85).
	 */
	spin_lock_irqsave(&pigra_v3d_sched_slot_lock, flags);
	job = pigra_v3d_sched_slot[PIGRA_V3D_QUEUE_BIN].job;
	if (job && pigra_v3d_sched_slot[PIGRA_V3D_QUEUE_BIN].fence) {
		pigra_v3d_rs_bin_overflow(ctx, job->rs);
		attached = 1;
	}
	spin_unlock_irqrestore(&pigra_v3d_sched_slot_lock, flags);
	return attached;
}

/* The ioctl's error path before the push: upstream's v3d_submit_cleanup_jobs
 * (v3d_submit.c:314-319) for a job that was never pushed.
 */
void pigra_v3d_job_abort(struct pigra_v3d_job *job)
{
	if (!job)
		return;
	WARN_ON(job->rs);	/* set only by a push */
	drm_sched_job_cleanup(&job->base);
	pigra_v3d_job_release(job, 0);
}

bool pigra_v3d_sched_reset_begin(struct pigra_v3d_job *bad)
{
	struct pigra_v3d_sched *s;
	unsigned int q;

	/* Only a timeout handler opens it (sched_shim.h). */
	if (WARN_ON_ONCE(!bad))
		return false;
	s = bad->s;
	/* Written only by reset_wq items, this handler's queue (struct
	 * pigra_v3d_sched): false once the unbind's mark ran (DEV-114).
	 */
	if (!READ_ONCE(s->resettable))
		return false;
	/* The timed-out job's own handler, on the shared ordered timeout queue
	 * as upstream's: v3d_gpu_reset_for_timeout (7.4 v3d_sched.c:696-707), no
	 * lock (7.4 removed reset_lock: the ordered queue already serialises
	 * every reset).
	 */
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
		drm_sched_stop(&s->sched[q], &bad->base);
	drm_sched_increase_karma(&bad->base);
	pigra_v3d_sched_count(bad->queue, PIGRA_V3D_SCHED_CTR_RESET);
	return true;
}

void pigra_v3d_sched_reset_end(struct pigra_v3d_job *bad)
{
	struct pigra_v3d_sched *s = bad->s;
	unsigned int q;

	pigra_v3d_slots_end(-ECANCELED);
	/* 7.4 v3d_sched.c:717-722. drm_sched_resubmit_jobs is deprecated
	 * (sched_main.c:513-530), kept as upstream v3d 7.4 has it.
	 */
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
		drm_sched_resubmit_jobs(&s->sched[q]);
	for (q = 0; q < PIGRA_V3D_SCHED_QUEUES; q++)
		drm_sched_start(&s->sched[q], 0);
}
