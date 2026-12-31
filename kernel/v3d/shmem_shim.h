/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_SHMEM_SHIM_H
#define PIGRA_V3D_SHMEM_SHIM_H

/*
 * CPU mapping of a shmem BO for the Rust v3d wrapper (shmem_shim.c).
 */

struct drm_gem_object;

/*
 * CPU-side vmap of a shmem BO (SUBMIT_CPU path). Mirrors
 * upstream `v3d_get_bo_vaddr` / `v3d_put_bo_vaddr` (v3d_bo.c:195-207):
 * write-combining kernel mapping of the BO's shmem pages so the CPU-job
 * ioctl can write timestamp query values, copy query results, or read
 * workgroup counts from indirect-CSD BOs. Not a `drm_gem_object_funcs.vmap`
 * op: the CPU-job path does not need iosys_map wrapping.
 *
 * Fails (returns NULL) on imported PRIME BOs (`shmem->pages == NULL`):
 * SUBMIT_CPU targets must be own-shmem BOs; the Rust caller maps NULL to
 * EINVAL. `pigra_shmem_vunmap_pages` tolerates NULL.
 */
void *pigra_shmem_vmap_pages(struct drm_gem_object *obj);
void  pigra_shmem_vunmap_pages(void *vaddr);

#endif /* PIGRA_V3D_SHMEM_SHIM_H */
