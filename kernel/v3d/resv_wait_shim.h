/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_RESV_WAIT_SHIM_H
#define PIGRA_V3D_RESV_WAIT_SHIM_H

#include <linux/types.h>

/* The kernel has no Rust abstraction of dma_resv, so pigra_v3d reaches
 * drm_gem_dma_resv_wait and dma_resv_test_signaled through this C shim:
 * WAIT_BO waits on a BO's fences. Every submit attaches its job's finished
 * fence to its BOs through the scheduler shim (sched_shim.c pigra_v3d_submit,
 * one drm_exec as upstream's v3d_submit_lock_reservations).
 */

struct drm_file;

/* Wait for all fences on the BO named by `handle` in `file`'s handle table.
 * Thin wrapper over drm_gem_dma_resv_wait(file, handle, true, jiffies):
 * 0 on success, -ETIME on timeout, -EINVAL for a bad handle,
 * -ERESTARTSYS if interrupted (see drivers/gpu/drm/drm_gem.c:895-930 for the
 * exact contract).
 */
long pigra_v3d_gem_resv_wait(struct drm_file *file, u32 handle, u64 timeout_ns);

/* A non-blocking test of the same fences. Returns 0 if every fence on
 * `handle`'s BO is signalled (or none exist), -ETIME if not, -EINVAL for a
 * bad handle. It has no caller: `pigra_v3d_gem_resv_wait` itself polls on a
 * zero timeout.
 */
int pigra_v3d_gem_resv_test_signaled(struct drm_file *file, u32 handle);

#endif
