/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_SYNCOBJ_SHIM_H
#define PIGRA_V3D_SYNCOBJ_SHIM_H

/* The kernel has no Rust bindings for drm_syncobj; these forward the subset
 * pigra_v3d needs for the out-syncs of every submit (the
 * DRM_V3D_EXT_ID_MULTI_SYNC ones and the legacy `out_sync`) and for the
 * CPU jobs' per-query syncobjs: resolve, install a fence (a job's finished
 * fence, or NULL for a reset query), probe, put. In-syncs are the scheduler
 * jobs' dependencies (sched_shim.h pigra_v3d_job_add_syncobj).
 * TIMESTAMP_QUERY's query syncobjs get the job's finished fence
 * (v3d_sched.c:459-460).
 */

struct drm_file;

/* Resolve a userspace syncobj handle to a kernel drm_syncobj pointer (with
 * refcount bumped). Returns NULL if the handle is invalid, mirroring
 * drm_syncobj_find's contract. The returned pointer is opaque (void *) so
 * Rust callers don't need to see drm_syncobj's definition.
 */
void *pigra_v3d_syncobj_get(struct drm_file *file, unsigned int handle);

/* Drop the reference taken by pigra_v3d_syncobj_get without signalling.
 * Error paths after resolve.
 */
void pigra_v3d_syncobj_put_only(void *sobj);

/* Install `fence` (a `struct dma_fence *`, opaque here — see
 * fence_shim.h) on `sobj` via drm_syncobj_replace_fence, then drop the
 * reference taken by pigra_v3d_syncobj_get. Takes no ownership of `fence`:
 * drm_syncobj_replace_fence acquires its own reference, so the caller's
 * own reference on `fence` is unaffected and must still be dropped by the
 * caller. Every submit's out-syncs (CL, TFU, CSD, CPU) and TIMESTAMP_QUERY's
 * query syncobjs take the job's finished fence this way.
 */
void pigra_v3d_syncobj_attach_fence_and_put(void *sobj, void *fence);

/* Probe availability of `sobj`'s current fence without consuming the syncobj
 * reference. Returns 1 iff a fence is attached and dma_fence_is_signaled()
 * is true, else 0. Mirrors v3d_sched.c:525-526 / :622-623.
 */
int pigra_v3d_syncobj_is_signaled(void *sobj);

/* Reset (`drm_syncobj_replace_fence(sobj, NULL)`) and put the reference
 * obtained via pigra_v3d_syncobj_get. Success path for
 * RESET_TIMESTAMP_QUERY and RESET_PERFORMANCE_QUERY (v3d_sched.c:480, :570).
 */
void pigra_v3d_syncobj_reset_and_put(void *sobj);

#endif
