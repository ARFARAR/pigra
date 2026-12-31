// SPDX-License-Identifier: GPL-2.0
/*
 * Per-queue GPU usage accounting for fdinfo and sysfs `gpu_stats`: the
 * mirror of upstream v3d's `struct v3d_stats` machinery. See stats_shim.h for
 * the contract; every function below cites the upstream body it mirrors.
 */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/dma-fence.h>
#include <linux/kref.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/seqlock.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_print.h>
#include <drm/gpu_scheduler.h>
#include "fence_shim.h"
#include "resv_wait_shim.h"
#include "stats_shim.h"

#define PIGRA_V3D_STATS_QUEUES (PIGRA_V3D_QUEUE_CPU + 1)

/* v3d_drv.h:42-62 minus `refcount` (held once per fd below, not per queue)
 * and `reset_counter` (one per fd below, not per queue: upstream only ever
 * reads the per-queue counters as their sum, v3d_drv.c:128-131).
 */
struct pigra_v3d_stats {
	u64 start_ns;
	u64 enabled_ns;
	u64 jobs_completed;
	/* Raw seqcount helpers only, for upstream's reason (v3d_drv.h:50-58):
	 * lockdep cannot see that readers never run in IRQ context.
	 */
	seqcount_t lock;
};

struct pigra_v3d_file_stats {
	struct kref refcount;
	struct pigra_v3d_stats q[PIGRA_V3D_STATS_QUEUES];
	/* Upstream `v3d_stats.reset_counter` (v3d_drv.h:61) summed over the
	 * fd's queues. Zero from kzalloc, as upstream's.
	 */
	atomic_t reset_counter;
};

/* Upstream `v3d->queue[q].stats` (v3d_gem.c:310). */
static struct pigra_v3d_stats pigra_v3d_global_stats[PIGRA_V3D_STATS_QUEUES];

/* Serialises every seqcount writer below. drm_sched (credit_limit=1) already
 * gives one writer per queue, as upstream; two racing
 * raw_write_seqcount_begin() would leave the sequence odd and hang every
 * fdinfo / gpu_stats reader, and the uncontended lock rules that out. It also
 * disables preemption, which is what upstream's preempt_disable() around the
 * same writes is for.
 */
static DEFINE_SPINLOCK(pigra_v3d_stats_write_lock);	/* irqsave: updated from the IRQ */

/* Zeroed at every probe, as upstream's per-bind kzalloc (`v3d_stats_alloc`,
 * v3d_gem.c:310, v3d_sched.c:80), so a rebind's `gpu_stats` starts at 0 and no
 * `start_ns` left by a reset or cancel carries over. Safe: probe runs
 * this before the sysfs group exists and before the schedulers; the previous
 * bind removed its group and finalised its schedulers (`drm_sched_fini`), and
 * a late job free touches only per-fd stats. `pigra_v3d_bo_stats` is not
 * zeroed: a BO of the old bind freed late subtracts from it.
 */
void pigra_v3d_stats_init(void)
{
	unsigned int q;

	memset(pigra_v3d_global_stats, 0, sizeof(pigra_v3d_global_stats));
	for (q = 0; q < PIGRA_V3D_STATS_QUEUES; q++)
		seqcount_init(&pigra_v3d_global_stats[q].lock);
}
EXPORT_SYMBOL_GPL(pigra_v3d_stats_init);

/* v3d_stats_alloc (v3d_sched.c:76-88), once per queue of one fd. */
struct pigra_v3d_file_stats *pigra_v3d_file_stats_alloc(void)
{
	struct pigra_v3d_file_stats *fs;
	unsigned int q;

	fs = kzalloc(sizeof(*fs), GFP_KERNEL);
	if (!fs)
		return NULL;

	kref_init(&fs->refcount);
	for (q = 0; q < PIGRA_V3D_STATS_QUEUES; q++)
		seqcount_init(&fs->q[q].lock);

	return fs;
}
EXPORT_SYMBOL_GPL(pigra_v3d_file_stats_alloc);

struct pigra_v3d_file_stats *pigra_v3d_file_stats_get(struct pigra_v3d_file_stats *fs)
{
	if (fs)
		kref_get(&fs->refcount);
	return fs;
}
EXPORT_SYMBOL_GPL(pigra_v3d_file_stats_get);

/* v3d_stats_release (v3d_sched.c:69-74). */
static void pigra_v3d_file_stats_release(struct kref *refcount)
{
	struct pigra_v3d_file_stats *fs =
		container_of(refcount, struct pigra_v3d_file_stats, refcount);

	kfree(fs);
}

void pigra_v3d_file_stats_put(struct pigra_v3d_file_stats *fs)
{
	if (fs)
		kref_put(&fs->refcount, pigra_v3d_file_stats_release);
}
EXPORT_SYMBOL_GPL(pigra_v3d_file_stats_put);

/* v3d_stats_start (v3d_sched.c:154-160), verbatim. */
static void pigra_v3d_stats_start(struct pigra_v3d_stats *stats, u64 now)
{
	raw_write_seqcount_begin(&stats->lock);
	stats->start_ns = now;
	raw_write_seqcount_end(&stats->lock);
}

/* v3d_stats_update (v3d_sched.c:155-163), verbatim. */
static void pigra_v3d_stats_update(struct pigra_v3d_stats *stats, u64 now)
{
	raw_write_seqcount_begin(&stats->lock);
	stats->enabled_ns += now - stats->start_ns;
	stats->jobs_completed++;
	stats->start_ns = 0;
	raw_write_seqcount_end(&stats->lock);
}

/* v3d_job_start_stats (v3d_sched.c:144-153). */
void pigra_v3d_job_start_stats(struct pigra_v3d_file_stats *fs, unsigned int queue)
{
	u64 now = local_clock();
	unsigned long flags;

	if (queue >= PIGRA_V3D_STATS_QUEUES)
		return;

	spin_lock_irqsave(&pigra_v3d_stats_write_lock, flags);
	if (fs)
		pigra_v3d_stats_start(&fs->q[queue], now);
	pigra_v3d_stats_start(&pigra_v3d_global_stats[queue], now);
	spin_unlock_irqrestore(&pigra_v3d_stats_write_lock, flags);
}
EXPORT_SYMBOL_GPL(pigra_v3d_job_start_stats);

/* v3d_job_update_stats (v3d_sched.c:165-174). */
void pigra_v3d_job_update_stats(struct pigra_v3d_file_stats *fs, unsigned int queue)
{
	u64 now = local_clock();
	unsigned long flags;

	if (queue >= PIGRA_V3D_STATS_QUEUES)
		return;

	spin_lock_irqsave(&pigra_v3d_stats_write_lock, flags);
	if (fs)
		pigra_v3d_stats_update(&fs->q[queue], now);
	pigra_v3d_stats_update(&pigra_v3d_global_stats[queue], now);
	spin_unlock_irqrestore(&pigra_v3d_stats_write_lock, flags);
}
EXPORT_SYMBOL_GPL(pigra_v3d_job_update_stats);

/* Close, without counting it, the interval `pigra_v3d_job_start_stats` opened
 * for a run that never reached the hardware (its arm failed). Upstream starts
 * the stats only after the fence exists, right before register writes that
 * cannot fail (v3d_sched.c:212, :270, :311, :375), and counts "only jobs that
 * completed" (v3d_drv.c:230-231): such a run is not a job of either counter.
 */
static void pigra_v3d_stats_abort(struct pigra_v3d_stats *stats)
{
	raw_write_seqcount_begin(&stats->lock);
	stats->start_ns = 0;
	raw_write_seqcount_end(&stats->lock);
}

void pigra_v3d_job_abort_stats(struct pigra_v3d_file_stats *fs, unsigned int queue)
{
	unsigned long flags;

	if (queue >= PIGRA_V3D_STATS_QUEUES)
		return;

	spin_lock_irqsave(&pigra_v3d_stats_write_lock, flags);
	if (fs)
		pigra_v3d_stats_abort(&fs->q[queue]);
	pigra_v3d_stats_abort(&pigra_v3d_global_stats[queue]);
	spin_unlock_irqrestore(&pigra_v3d_stats_write_lock, flags);
}
EXPORT_SYMBOL_GPL(pigra_v3d_job_abort_stats);

/* v3d_gpu_reset_for_timeout (v3d_sched.c:715): charge the reset to the fd of
 * the job whose timeout triggered it — and only to that fd.
 */
void pigra_v3d_file_stats_reset_inc(struct pigra_v3d_file_stats *fs)
{
	if (fs)
		atomic_inc(&fs->reset_counter);
}
EXPORT_SYMBOL_GPL(pigra_v3d_file_stats_reset_inc);

/* DRM_V3D_PARAM_CONTEXT_RESET_COUNTER (v3d_drv.c:128-131). */
u32 pigra_v3d_file_stats_reset_count(struct pigra_v3d_file_stats *fs)
{
	return fs ? atomic_read(&fs->reset_counter) : 0;
}
EXPORT_SYMBOL_GPL(pigra_v3d_file_stats_reset_count);

/* v3d_get_stats (v3d_drv.c:198-210), verbatim. */
static void pigra_v3d_get_stats(const struct pigra_v3d_stats *stats, u64 timestamp,
				u64 *active_runtime, u64 *jobs_completed)
{
	unsigned int seq;

	do {
		seq = raw_read_seqcount_begin(&stats->lock);
		*active_runtime = stats->enabled_ns;
		if (stats->start_ns)
			*active_runtime += timestamp - stats->start_ns;
		*jobs_completed = stats->jobs_completed;
	} while (read_seqcount_retry(&stats->lock, seq));
}

/* v3d_queue_to_string (v3d_drv.h:29-40), verbatim names. */
static const char *pigra_v3d_queue_to_string(unsigned int queue)
{
	switch (queue) {
	case PIGRA_V3D_QUEUE_BIN: return "bin";
	case PIGRA_V3D_QUEUE_RENDER: return "render";
	case PIGRA_V3D_QUEUE_TFU: return "tfu";
	case PIGRA_V3D_QUEUE_CSD: return "csd";
	case PIGRA_V3D_QUEUE_CACHE_CLEAN: return "cache_clean";
	case PIGRA_V3D_QUEUE_CPU: return "cpu";
	}
	return "UNKNOWN";
}

/* v3d_show_fdinfo (v3d_drv.c:212-238). */
void pigra_v3d_stats_show_fdinfo(struct drm_printer *p, struct drm_file *file,
				 struct pigra_v3d_file_stats *fs)
{
	u64 timestamp = local_clock();
	unsigned int queue;

	if (!fs)
		return;

	for (queue = 0; queue < PIGRA_V3D_STATS_QUEUES; queue++) {
		u64 active_runtime, jobs_completed;

		pigra_v3d_get_stats(&fs->q[queue], timestamp, &active_runtime,
				    &jobs_completed);

		/* Note that, in case of a GPU reset, the time spent during an
		 * attempt of executing the job is not computed in the runtime.
		 */
		drm_printf(p, "drm-engine-%s: \t%llu ns\n",
			   pigra_v3d_queue_to_string(queue), active_runtime);

		/* Note that we only count jobs that completed. Therefore, jobs
		 * that were resubmitted due to a GPU reset are not computed.
		 */
		drm_printf(p, "v3d-jobs-%s: \t%llu jobs\n",
			   pigra_v3d_queue_to_string(queue), jobs_completed);
	}

	drm_show_memory_stats(p, file);
}
EXPORT_SYMBOL_GPL(pigra_v3d_stats_show_fdinfo);

/* gpu_stats_show (v3d_sysfs.c:11-44), reading the device-global counters. */
static ssize_t
gpu_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	unsigned int queue;
	u64 timestamp = local_clock();
	ssize_t len = 0;

	len += sysfs_emit(buf, "queue\ttimestamp\tjobs\truntime\n");

	for (queue = 0; queue < PIGRA_V3D_STATS_QUEUES; queue++) {
		u64 active_runtime, jobs_completed;

		pigra_v3d_get_stats(&pigra_v3d_global_stats[queue], timestamp,
				    &active_runtime, &jobs_completed);

		len += sysfs_emit_at(buf, len, "%s\t%llu\t%llu\t%llu\n",
				     pigra_v3d_queue_to_string(queue),
				     timestamp, jobs_completed, active_runtime);
	}

	return len;
}
static DEVICE_ATTR_RO(gpu_stats);

static struct attribute *pigra_v3d_sysfs_entries[] = {
	&dev_attr_gpu_stats.attr,
	NULL,
};

static struct attribute_group pigra_v3d_sysfs_attr_group = {
	.attrs = pigra_v3d_sysfs_entries,
};

/* v3d_sysfs_init (v3d_sysfs.c:56-60). */
int pigra_v3d_sysfs_init(struct device *dev)
{
	return sysfs_create_group(&dev->kobj, &pigra_v3d_sysfs_attr_group);
}
EXPORT_SYMBOL_GPL(pigra_v3d_sysfs_init);

/* v3d_sysfs_destroy (v3d_sysfs.c:62-66). */
void pigra_v3d_sysfs_destroy(struct device *dev)
{
	sysfs_remove_group(&dev->kobj, &pigra_v3d_sysfs_attr_group);
}
EXPORT_SYMBOL_GPL(pigra_v3d_sysfs_destroy);

/* ---- bo_stats debugfs ------------------------------------------------- */

/* V3D_MMU_PAGE_SHIFT (v3d_drv.h:24): bo_stats counts 4 KiB V3D MMU pages. */
#define PIGRA_V3D_MMU_PAGE_SHIFT 12

/* Upstream `v3d->bo_lock` + `v3d->bo_stats` (v3d_drv.h:177-206). Module-static
 * for the same single-instance reason as the global queue stats above.
 */
static DEFINE_MUTEX(pigra_v3d_bo_lock);
static struct {
	u32 num_allocated;
	u32 pages_allocated;
} pigra_v3d_bo_stats;

/* v3d_bo_create_finish (v3d_bo.c:139-143). */
void pigra_v3d_bo_stats_add(u32 pages)
{
	mutex_lock(&pigra_v3d_bo_lock);
	pigra_v3d_bo_stats.num_allocated++;
	pigra_v3d_bo_stats.pages_allocated += pages;
	mutex_unlock(&pigra_v3d_bo_lock);
}
EXPORT_SYMBOL_GPL(pigra_v3d_bo_stats_add);

/* v3d_free_object (v3d_bo.c:51-54). */
void pigra_v3d_bo_stats_sub(u32 pages)
{
	mutex_lock(&pigra_v3d_bo_lock);
	pigra_v3d_bo_stats.num_allocated--;
	pigra_v3d_bo_stats.pages_allocated -= pages;
	mutex_unlock(&pigra_v3d_bo_lock);
}
EXPORT_SYMBOL_GPL(pigra_v3d_bo_stats_sub);

/* v3d_debugfs_bo_stats (v3d_debugfs.c:225-239), verbatim output. */
static int pigra_v3d_debugfs_bo_stats(struct seq_file *m, void *unused)
{
	mutex_lock(&pigra_v3d_bo_lock);
	seq_printf(m, "allocated bos:          %d\n",
		   pigra_v3d_bo_stats.num_allocated);
	seq_printf(m, "allocated bo size (kb): %ld\n",
		   (long)pigra_v3d_bo_stats.pages_allocated <<
		   (PIGRA_V3D_MMU_PAGE_SHIFT - 10));
	mutex_unlock(&pigra_v3d_bo_lock);

	return 0;
}

/* The `bo_stats` row of v3d_debugfs_list (v3d_debugfs.c:297-303); the other
 * rows (v3d_ident, v3d_regs, measure_clock, v3d_mm) are not mirrored.
 */
static const struct drm_debugfs_info pigra_v3d_debugfs_list[] = {
	{"bo_stats", pigra_v3d_debugfs_bo_stats, 0},
};

/* v3d_debugfs_init (v3d_debugfs.c:305-309). */
void pigra_v3d_debugfs_init(struct drm_minor *minor)
{
	drm_debugfs_add_files(minor->dev, pigra_v3d_debugfs_list,
			      ARRAY_SIZE(pigra_v3d_debugfs_list));
}
EXPORT_SYMBOL_GPL(pigra_v3d_debugfs_init);
