// SPDX-License-Identifier: GPL-2.0
#include <linux/dma-fence.h>
#include <linux/types.h>
#include <drm/drm_file.h>
#include <drm/drm_syncobj.h>
#include "syncobj_shim.h"

/* Mirrors the upstream resolve-then-install pattern used by
 * v3d_get_multisync_post_deps (drivers/gpu/drm/v3d/v3d_submit.c:608-613)
 * and v3d_attach_fences_and_unlock_reservation (:366-385), exposed via C
 * shim because the kernel has no Rust bindings for drm_syncobj.
 */

void *pigra_v3d_syncobj_get(struct drm_file *file, unsigned int handle)
{
	/* drm_syncobj_find bumps the syncobj refcount on success; returns NULL
	 * for an unknown handle. Cast to opaque void * for the Rust caller.
	 */
	return drm_syncobj_find(file, handle);
}
EXPORT_SYMBOL_GPL(pigra_v3d_syncobj_get);

void pigra_v3d_syncobj_put_only(void *sobj)
{
	struct drm_syncobj *s = sobj;

	if (!s)
		return;

	drm_syncobj_put(s);
}

void pigra_v3d_syncobj_attach_fence_and_put(void *sobj, void *fence)
{
	struct drm_syncobj *s = sobj;

	if (!s)
		return;

	/* drm_syncobj_replace_fence takes its own reference on `fence`; we
	 * take no ownership of it here (caller keeps/drops its own ref
	 * separately). Consumes the syncobj reference.
	 */
	drm_syncobj_replace_fence(s, fence);
	drm_syncobj_put(s);
}
EXPORT_SYMBOL_GPL(pigra_v3d_syncobj_attach_fence_and_put);
EXPORT_SYMBOL_GPL(pigra_v3d_syncobj_put_only);

/* Return 1 iff `sobj`'s current fence exists AND is signalled, else 0.
 *
 * Mirrors the availability-poll pattern used in v3d_sched.c:525-526 and
 * :622-623 (fence = drm_syncobj_fence_get(sobj); available = fence ?
 * dma_fence_is_signaled(fence) : false; dma_fence_put(fence)).
 *
 * Does not consume `sobj`'s reference.
 */
int pigra_v3d_syncobj_is_signaled(void *sobj)
{
	struct drm_syncobj *s = sobj;
	struct dma_fence *fence;
	int available;

	if (!s)
		return 0;

	fence = drm_syncobj_fence_get(s);
	available = fence ? dma_fence_is_signaled(fence) : 0;
	dma_fence_put(fence);
	return available;
}
EXPORT_SYMBOL_GPL(pigra_v3d_syncobj_is_signaled);

/* Replace `sobj`'s fence with NULL (clearing any prior signal) and drop the
 * reference obtained via pigra_v3d_syncobj_get. Mirrors the reset paths at
 * v3d_sched.c:480 (reset timestamp queries) and :570 (reset performance
 * queries) — both call drm_syncobj_replace_fence(s, NULL) followed by the
 * unwind that eventually drops the resolve-time ref.
 */
void pigra_v3d_syncobj_reset_and_put(void *sobj)
{
	struct drm_syncobj *s = sobj;

	if (!s)
		return;

	drm_syncobj_replace_fence(s, NULL);
	drm_syncobj_put(s);
}
EXPORT_SYMBOL_GPL(pigra_v3d_syncobj_reset_and_put);
