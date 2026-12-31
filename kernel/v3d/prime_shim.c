// SPDX-License-Identifier: GPL-2.0
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include "prime_shim.h"

void pigra_v3d_drm_gem_object_put(struct drm_gem_object *obj)
{
	drm_gem_object_put(obj);
}
EXPORT_SYMBOL_GPL(pigra_v3d_drm_gem_object_put);

void pigra_v3d_drm_gem_object_get(struct drm_gem_object *obj)
{
	drm_gem_object_get(obj);
}
EXPORT_SYMBOL_GPL(pigra_v3d_drm_gem_object_get);

/* Set map_wc=true on a shmem-backed BO right after creation, so subsequent
 * drm_gem_shmem_get_pages_sgt / drm_gem_shmem_object_mmap use write-combining
 * mappings. Mirrors v3d_bo.c:96 `bo->base.map_wc = true`: without it, Mesa's
 * CPU writes to the BO stay in the CPU cache and V3D reads stale data from the
 * underlying pages.
 *
 * `obj` MUST be the &base of a drm_gem_shmem_object (i.e., returned by
 * drm_gem_shmem_create); container_of recovers the shmem wrapper.
 */
void pigra_v3d_shmem_set_map_wc(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem =
		container_of(obj, struct drm_gem_shmem_object, base);
	shmem->map_wc = true;
}
EXPORT_SYMBOL_GPL(pigra_v3d_shmem_set_map_wc);

/* Mirrors 7.2 v3d_bo.c:60-61 in v3d_free_object:
 *
 *     // GPU execution may have dirtied any pages in the BO.
 *     bo->base.pages_mark_dirty_on_put = true;
 *
 * set immediately before drm_gem_shmem_free, so the final
 * drm_gem_shmem_put_pages_locked (drm_gem_shmem_helper.c:284-286) hands
 * dirty=true to drm_gem_put_pages and GPU-written pages are not dropped
 * under swap pressure. A bitfield, hence the C accessor. Harmless on a
 * PRIME import (pages == NULL, the flag is never consulted) — upstream
 * sets it on every BO too.
 *
 * `obj` MUST be the &base of a drm_gem_shmem_object (same contract as
 * pigra_v3d_shmem_set_map_wc above).
 */
void pigra_v3d_shmem_set_pages_mark_dirty_on_put(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem =
		container_of(obj, struct drm_gem_shmem_object, base);
	shmem->pages_mark_dirty_on_put = true;
}
EXPORT_SYMBOL_GPL(pigra_v3d_shmem_set_pages_mark_dirty_on_put);

/* v3d_gem_status (7.2 v3d_bo.c:26-35), verbatim: a BO whose
 * shmem pages are held is RESIDENT, which is what makes drm_show_memory_stats
 * print `drm-resident-memory` (drm_file.c:897-899). Own BOs pin their pages for
 * life at CREATE_BO (drm_gem_shmem_get_pages_sgt); PRIME imports have
 * `pages == NULL` and report 0, as upstream's do. Installed as `.status` in
 * the shared own/import funcs cell (kernel/v3d/drm.rs
 * `ensure_import_funcs_patched`), the counterpart of `.status = v3d_gem_status`
 * in upstream's v3d_gem_funcs (v3d_bo.c:75). Called under the file's
 * table_lock spinlock (drm_file.c:922-929): reads one pointer, never sleeps.
 *
 * `obj` MUST be the &base of a drm_gem_shmem_object (same contract as
 * pigra_v3d_shmem_set_map_wc above).
 */
enum drm_gem_object_status pigra_v3d_gem_status(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem =
		container_of(obj, struct drm_gem_shmem_object, base);
	enum drm_gem_object_status res = 0;

	if (shmem->pages)
		res |= DRM_GEM_OBJECT_RESIDENT;

	return res;
}
EXPORT_SYMBOL_GPL(pigra_v3d_gem_status);
