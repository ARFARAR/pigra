// SPDX-License-Identifier: GPL-2.0
/*
 * pigra_v3d shmem shim: the CPU-side vmap of a shmem BO for the SUBMIT_CPU
 * path, out of line so the Rust side can `extern "C"` it. The vmap of the
 * kernel's Rust shmem object (`rust/kernel/drm/gem/shmem.rs`) works only on an
 * object of that type; these BOs are plain `drm_gem_shmem_create` objects.
 */

#include <linux/vmalloc.h>
#include <asm/pgtable.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include "shmem_shim.h"

/* ---- CPU-side vmap of a shmem BO (SUBMIT_CPU path) ------------------- */

/*
 * Mirrors upstream v3d_get_bo_vaddr (drivers/gpu/drm/v3d/v3d_bo.c:195-207):
 *
 *     bo->vaddr = vmap(shmem->pages, obj->size >> PAGE_SHIFT, VM_MAP,
 *                      pgprot_writecombine(PAGE_KERNEL));
 *
 * Used by the CPU-job ioctl to CPU-touch a shmem BO (write timestamps,
 * copy query results, read workgroup counts).
 *
 * `obj` must be an own-shmem BO (created via drm_gem_shmem_create). Imported
 * PRIME BOs have `shmem->pages == NULL`: NULL is returned for them, which the
 * Rust caller maps to EINVAL.
 */
void *pigra_shmem_vmap_pages(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);

	if (!shmem->pages)
		return NULL;

	return vmap(shmem->pages, obj->size >> PAGE_SHIFT, VM_MAP,
		    pgprot_writecombine(PAGE_KERNEL));
}
EXPORT_SYMBOL_GPL(pigra_shmem_vmap_pages);

/* Companion vunmap for pigra_shmem_vmap_pages. Mirrors upstream
 * v3d_put_bo_vaddr (v3d_bo.c:203-207). Tolerates NULL for the failure path.
 */
void pigra_shmem_vunmap_pages(void *vaddr)
{
	if (!vaddr)
		return;
	vunmap(vaddr);
}
EXPORT_SYMBOL_GPL(pigra_shmem_vunmap_pages);
