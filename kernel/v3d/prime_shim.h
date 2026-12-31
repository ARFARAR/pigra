/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_PRIME_SHIM_H
#define PIGRA_V3D_PRIME_SHIM_H

#include <drm/drm_gem.h>

/* Forward drm_gem_object_put (static inline in drm_gem.h) so Rust can call it. */
struct drm_gem_object;
void pigra_v3d_drm_gem_object_put(struct drm_gem_object *obj);
/* drm_gem_object_get, likewise: a CACHE_CLEAN job's own references on its
 * render's BOs (v3d_job_reference_bos, v3d_submit.c:115-128).
 */
void pigra_v3d_drm_gem_object_get(struct drm_gem_object *obj);

/* Set shmem->pages_mark_dirty_on_put (bitfield) — mirrors v3d_bo.c:60-61. */
void pigra_v3d_shmem_set_pages_mark_dirty_on_put(struct drm_gem_object *obj);

/* `.status` hook: v3d_gem_status (v3d_bo.c:26-35) — RESIDENT iff shmem pages held. */
enum drm_gem_object_status pigra_v3d_gem_status(struct drm_gem_object *obj);

#endif
