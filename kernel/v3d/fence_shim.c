// SPDX-License-Identifier: GPL-2.0
/*
 * The schedulers' hardware fences (sched_shim.c run_job), in the shape of
 * upstream v3d_fence.c: a struct whose first member is `struct dma_fence
 * base`, so leaving `dma_fence_ops.release` NULL is correct: the default
 * `dma_fence_free()` path frees the whole struct via a `container_of`-style
 * cast that requires `base` at offset 0.
 */
#include <linux/atomic.h>
#include <linux/dma-fence.h>
#include <linux/slab.h>
#include "fence_shim.h"

struct pigra_v3d_fence {
	struct dma_fence base;
	unsigned int queue;
	u64 seqno;
};

#define PIGRA_V3D_QUEUE_COUNT (PIGRA_V3D_QUEUE_CPU + 1)

static const char *pigra_v3d_fence_get_driver_name(struct dma_fence *fence)
{
	return "pigra_v3d";
}

static const char *pigra_v3d_fence_get_timeline_name(struct dma_fence *fence)
{
	struct pigra_v3d_fence *f = container_of(fence, struct pigra_v3d_fence, base);

	switch (f->queue) {
	case PIGRA_V3D_QUEUE_BIN:
		return "pigra-v3d-bin";
	case PIGRA_V3D_QUEUE_RENDER:
		return "pigra-v3d-render";
	case PIGRA_V3D_QUEUE_TFU:
		return "pigra-v3d-tfu";
	case PIGRA_V3D_QUEUE_CSD:
		return "pigra-v3d-csd";
	case PIGRA_V3D_QUEUE_CACHE_CLEAN:
		return "pigra-v3d-cache-clean";
	case PIGRA_V3D_QUEUE_CPU:
		return "pigra-v3d-cpu";
	default:
		return NULL;
	}
}

/*
 * No `.set_deadline`, as upstream's v3d_fence_ops (v3d_fence.c:47-50).
 *
 * The deadline is a hint (dma-fence.c:1011-1014), and a NULL op makes
 * dma_fence_set_deadline() a no-op (dma-fence.c:1029-1038). The fence userspace
 * sees is the drm_sched finished fence; its op (sched_fence.c:152-181) stores
 * the deadline and forwards it to its parent, the hardware fence made here, as
 * it does to upstream's (v3d_sched.c:201, :269, :311, :373). The hint is
 * dropped there: drm_sched does not order its run queue by deadline, and v3d
 * has no devfreq/OPP hook on it.
 */
static const struct dma_fence_ops pigra_v3d_fence_ops = {
	.get_driver_name = pigra_v3d_fence_get_driver_name,
	.get_timeline_name = pigra_v3d_fence_get_timeline_name,
	/* .release left NULL: the default dma_fence_free() applies, which is
	 * why `base` must stay the first member of struct pigra_v3d_fence
	 * (see the file-header comment).
	 */
};

void *pigra_v3d_fence_create(unsigned int queue, u64 context, atomic64_t *seqno)
{
	struct pigra_v3d_fence *fence;

	if (queue >= PIGRA_V3D_QUEUE_COUNT || !seqno)
		return NULL;

	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return NULL;

	fence->queue = queue;
	/* The next seqno of the caller's timeline, as drm_sched_fence_init takes
	 * the entity's (sched_fence.c:230); after the allocation, so a failed
	 * one leaves no gap.
	 */
	fence->seqno = atomic64_inc_return(seqno);
	/* lock = NULL selects the fence's inline lock (dma-fence.c:1088-1092);
	 * deviation DEV-6: upstream passes &queue->queue_lock (v3d_fence.c:18).
	 * What userspace and other drivers hold is the drm_sched finished
	 * fence, whose lock sits in the fence's own allocation
	 * (sched_fence.c:219, :231-234); this fence is its parent, referenced
	 * by it until it is released (sched_fence.c:59, :134), which may be
	 * after rmmod (a sync_file holds it). Every such fence would then point
	 * at a lock in freed module memory, the use the API deprecates
	 * (dma-fence.h:37, dma-fence.c:1114-1116). With the lock inline and
	 * `ops` dropped at signal (no .release/.wait, dma-fence.c:374-375), a
	 * signalled fence references no module memory at all.
	 */
	dma_fence_init(&fence->base, &pigra_v3d_fence_ops, NULL, context, fence->seqno);

	return &fence->base;
}
EXPORT_SYMBOL_GPL(pigra_v3d_fence_create);

void pigra_v3d_fence_signal_error(void *f, int err)
{
	struct dma_fence *fence = f;

	if (!fence)
		return;

	/* dma_fence_set_error() WARN_ONs if the fence is already signalled
	 * (linux/dma-fence.h). dma_fence_signal() alone is idempotent, but
	 * set_error is not: guard the whole pair, so a caller need not track
	 * whether the holder of another reference already resolved the fence.
	 */
	if (dma_fence_is_signaled(fence))
		return;

	/* dma_fence_set_error dereferences fence->flags unconditionally (no
	 * internal NULL check) and must run before dma_fence_signal
	 * (linux/dma-fence.h).
	 */
	dma_fence_set_error(fence, err);
	dma_fence_signal(fence);
}
EXPORT_SYMBOL_GPL(pigra_v3d_fence_signal_error);

void pigra_v3d_fence_put(void *f)
{
	dma_fence_put(f);
}
EXPORT_SYMBOL_GPL(pigra_v3d_fence_put);

