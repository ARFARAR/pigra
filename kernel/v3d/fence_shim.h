/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_FENCE_SHIM_H
#define PIGRA_V3D_FENCE_SHIM_H

#include <linux/types.h>

/* The schedulers' hardware fences (sched_shim.c run_job; upstream's
 * v3d_fence_create, v3d_fence.c:6-22). They are made in C because the kernel
 * has no Rust bindings for drm_sched, whose callbacks return them; every
 * job's user-visible fence is its scheduler's finished fence.
 *
 * Queue numbering mirrors upstream's `enum v3d_queue`
 * (7.2 include/uapi/drm/v3d_drm.h:104-111): BIN=0, RENDER=1, TFU=2,
 * CSD=3, CACHE_CLEAN=4, CPU=5.
 */

#define PIGRA_V3D_QUEUE_BIN         0
#define PIGRA_V3D_QUEUE_RENDER      1
#define PIGRA_V3D_QUEUE_TFU         2
#define PIGRA_V3D_QUEUE_CSD         3
#define PIGRA_V3D_QUEUE_CACHE_CLEAN 4
#define PIGRA_V3D_QUEUE_CPU         5

/* Allocates and initialises a new dma_fence for `queue` (one of the
 * PIGRA_V3D_QUEUE_* values above) on `context`, with the next value of
 * `*seqno`, returning it with one reference held by the caller (the "creator
 * ref"). Returns NULL on allocation failure (or a NULL `seqno`); callers
 * must treat that as ENOMEM, never silently proceed without a fence. Opaque
 * `void *` so Rust callers don't need `struct dma_fence`.
 *
 * The one caller, the scheduler shim, passes the bind's per-queue context
 * and run-order seqno (v3d_gem.c:316, v3d_fence.c:17-19). A context is a
 * number stored in the fence, so a fence outliving its bind references none
 * of it.
 */
void *pigra_v3d_fence_create(unsigned int queue, u64 context, atomic64_t *seqno);

/* Sets `f`'s error to `err` (a negative errno, e.g. -ETIMEDOUT) and then
 * signals it — the standard dma_fence "completed with an error" sequence
 * (dma_fence_set_error() must run before dma_fence_signal(), per
 * linux/dma-fence.h). Tolerates NULL. Idempotent: a no-op if `f` is
 * already signalled, so every holder of a reference may call it on its own
 * without tracking whether another one resolved the fence first.
 */
void pigra_v3d_fence_signal_error(void *f, int err);

/* Drops one reference on `f` (dma_fence_put). Tolerates NULL. */
void pigra_v3d_fence_put(void *f);

#endif
