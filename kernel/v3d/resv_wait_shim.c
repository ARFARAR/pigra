// SPDX-License-Identifier: GPL-2.0
/*
 * WAIT_BO's dma_resv wait. Upstream's WAIT_BO is drm_gem_dma_resv_wait
 * (drm_gem.c); the kernel has no Rust abstraction of dma_resv, hence the C
 * shim.
 */
#include <linux/dma-resv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_timeout.h>
#include "resv_wait_shim.h"

long pigra_v3d_gem_resv_wait(struct drm_file *file, u32 handle, u64 timeout_ns)
{
	/* 7.4 v3d_wait_bo_ioctl (v3d_bo.c:284-285): drm_timeout_rel_to_jiffies
	 * (drm_timeout.c:74-94) maps 0 to 0, a poll, and adds one jiffy to any
	 * other timeout, guarding the u64 overflow.
	 */
	unsigned long timeout_jiffies = drm_timeout_rel_to_jiffies(timeout_ns);

	/* drm_gem_dma_resv_wait already applies the wait_all=true /
	 * dma_resv_usage_rw semantics WAIT_BO needs and normalises
	 * dma_resv_wait_timeout's return convention (>0 remaining jiffies
	 * becomes 0, 0 on a timeout becomes -ETIME), so the lookup and the
	 * errnos are upstream's.
	 */
	return drm_gem_dma_resv_wait(file, handle, true, timeout_jiffies);
}
EXPORT_SYMBOL_GPL(pigra_v3d_gem_resv_wait);

int pigra_v3d_gem_resv_test_signaled(struct drm_file *filep, u32 handle)
{
	struct drm_gem_object *obj;
	bool signaled;

	obj = drm_gem_object_lookup(filep, handle);
	if (!obj)
		return -EINVAL;

	/* Mirrors the wait_all semantics `pigra_v3d_gem_resv_wait` uses
	 * (dma_resv_usage_rw(true)) so a non-blocking poll and a blocking
	 * wait agree on which fences count — only the wait strategy differs.
	 */
	signaled = dma_resv_test_signaled(obj->resv, dma_resv_usage_rw(true));
	drm_gem_object_put(obj);

	return signaled ? 0 : -ETIME;
}
EXPORT_SYMBOL_GPL(pigra_v3d_gem_resv_test_signaled);
