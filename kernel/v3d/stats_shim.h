/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_STATS_SHIM_H
#define PIGRA_V3D_STATS_SHIM_H

#include <linux/types.h>

/* Per-queue GPU usage accounting — the mirror of upstream's `struct v3d_stats`
 * (7.2 drivers/gpu/drm/v3d/v3d_drv.h:42-62), its writers
 * `v3d_job_start_stats` / `v3d_job_update_stats` (v3d_sched.c:154-192), its
 * reader `v3d_get_stats` (v3d_drv.c:198-210), the per-fd `.show_fdinfo`
 * (v3d_drv.c:212-238) and the device-wide sysfs `gpu_stats` file
 * (v3d_sysfs.c). A C shim because it is built on `seqcount_t`,
 * `local_clock()`, `drm_printf()` (variadic) and `DEVICE_ATTR_RO`.
 *
 * Two sets of counters, as upstream:
 *   - device-global, one per queue, static in stats_shim.c
 *     (upstream `v3d->queue[q].stats`, allocated in v3d_gem.c:310);
 *   - per-fd, one `struct pigra_v3d_file_stats` per open file holding all six
 *     queues (upstream `v3d_priv->stats[q]`, allocated in v3d_drv.c:153).
 *     Refcounted because a queued job outlives the fd that submitted it, as
 *     upstream's `v3d_stats_get` / `v3d_stats_put` (v3d_submit.c:281-282).
 *
 * Writers: serialised by one irqsave spinlock in stats_shim.c. Every writer is
 * a job's run or its IRQ (upstream's v3d_irq_signal_fence), one per queue at a
 * time (credit_limit 1).
 *
 * `queue` is one of PIGRA_V3D_QUEUE_* (fence_shim.h). Out-of-range queues and
 * NULL per-fd pointers are tolerated (global counters only / no-op).
 */

struct device;
struct drm_file;
struct drm_minor;
struct drm_printer;
struct pigra_v3d_file_stats;

/* Zero the device-global counters and initialise their seqcounts. Called from
 * every probe, i.e. once per bind: a bind starts at 0, as upstream allocates
 * them zeroed per bind (v3d_gem.c:310).
 */
void pigra_v3d_stats_init(void);

/* Per-fd counters: alloc returns one reference (NULL on ENOMEM); get takes an
 * additional one and returns it; put drops one and frees on the last.
 * get/put tolerate NULL.
 */
struct pigra_v3d_file_stats *pigra_v3d_file_stats_alloc(void);
struct pigra_v3d_file_stats *pigra_v3d_file_stats_get(struct pigra_v3d_file_stats *fs);
void pigra_v3d_file_stats_put(struct pigra_v3d_file_stats *fs);

/* v3d_job_start_stats / v3d_job_update_stats (v3d_sched.c:145-174): stamp the
 * per-fd and the device-global counters of `queue` with one local_clock().
 */
void pigra_v3d_job_start_stats(struct pigra_v3d_file_stats *fs, unsigned int queue);
void pigra_v3d_job_update_stats(struct pigra_v3d_file_stats *fs, unsigned int queue);
/* Close the interval a start opened for a run whose arm failed, without
 * counting it (no job, no runtime): upstream counts only jobs that completed
 * (v3d_drv.c:230-231). Same arguments as the pair above.
 */
void pigra_v3d_job_abort_stats(struct pigra_v3d_file_stats *fs, unsigned int queue);

/* Per-fd reset counter: inc on the guilty job's fd at every
 * timeout recovery (v3d_sched.c:715); count is what CONTEXT_RESET_COUNTER
 * returns (v3d_drv.c:128-131). Both tolerate NULL.
 */
void pigra_v3d_file_stats_reset_inc(struct pigra_v3d_file_stats *fs);
u32 pigra_v3d_file_stats_reset_count(struct pigra_v3d_file_stats *fs);

/* Body of upstream `v3d_show_fdinfo` (v3d_drv.c:212-238): per queue
 * `drm-engine-<q>` + `v3d-jobs-<q>`, then drm_show_memory_stats(). Called by
 * the Rust `drm_driver.show_fdinfo` thunk, which owns the file -> per-fd
 * stats lookup.
 */
void pigra_v3d_stats_show_fdinfo(struct drm_printer *p, struct drm_file *file,
				 struct pigra_v3d_file_stats *fs);

/* v3d_sysfs_init / v3d_sysfs_destroy (v3d_sysfs.c): the `gpu_stats` attribute
 * group on the platform device. init returns sysfs_create_group's errno.
 */
int pigra_v3d_sysfs_init(struct device *dev);
void pigra_v3d_sysfs_destroy(struct device *dev);

/* bo_stats debugfs: the counters upstream keeps under
 * `v3d->bo_lock` (v3d_bo.c:139-143 add, :51-54 sub), in V3D MMU pages, and
 * `.debugfs_init` registering the `bo_stats` file (v3d_debugfs.c:225-309).
 */
void pigra_v3d_bo_stats_add(u32 pages);
void pigra_v3d_bo_stats_sub(u32 pages);
void pigra_v3d_debugfs_init(struct drm_minor *minor);

#endif
