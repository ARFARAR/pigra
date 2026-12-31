// SPDX-License-Identifier: GPL-2.0

//! Raw `bindings::drm_driver` table and `PigraDrmDev`, the owner of the
//! `drm_device`.
//!
//! The kernel's `drm::Device<T>` is not used: its `VTABLE` const fixes
//! `driver_features` at `FEAT_GEM` with no public setter, and this driver needs
//! `DRIVER_MODESET | DRIVER_ATOMIC`.
//!
//! `create_fops` in `rust/kernel/drm/gem/mod.rs` is `pub(super)`, so the fops
//! table is built like the C macro it mirrors, `DRM_GEM_FOPS`, by
//! `kernel/common/fops_cell.rs`.

use kernel::bindings;
use kernel::error::{from_err_ptr, to_result, Result};

// ---------------------------------------------------------------------------
// C helpers used in the drm_driver table.
// drm_gem_dma_dumb_create_internal: drivers/gpu/drm/drm_gem_dma_helper.c:270,
// signature include/drm/drm_gem_dma_helper.h:141.
// ---------------------------------------------------------------------------
unsafe extern "C" {
    // `vc5_dumb_create` (vc4_drv.c:80-91) raises the pitch to
    // DIV_ROUND_UP(width * bpp, 8) and the size to pitch * height, then calls
    // this, which does the same two steps itself: so it is the callback here.
    // `drm_gem_dma_dumb_create` rounds the pitch to whole bytes per pixel and
    // the size to pages.
    fn drm_gem_dma_dumb_create_internal(
        file_priv: *mut bindings::drm_file,
        drm: *mut bindings::drm_device,
        args: *mut bindings::drm_mode_create_dumb,
    ) -> core::ffi::c_int;

    // modeset_shim.c: `drm_gem_dma_prime_import_sg_table` behind vc4's check
    // for a buffer bounced through swiotlb (Linux 7.4 vc4_drv.c:179-191). The
    // DRM core's fallback for a NULL `gem_prime_import` (drm_prime.c:312-315,
    // drm_gem_prime_import_dev) comes here, and `dma_map_sgtable` for the HVS
    // device inside `drm_gem_map_dma_buf` (drm_prime.c:682-683) maps the buffer
    // through the display's IOMMU.
    fn pigra_prime_import_sg_table(
        dev: *mut bindings::drm_device,
        attach: *mut bindings::dma_buf_attachment,
        sgt: *mut bindings::sg_table,
    ) -> *mut bindings::drm_gem_object;

    // `drm_ioctl` inside a `drm_dev_enter`/`drm_dev_exit` section
    // (modeset_shim.c). Same signature as `drm_ioctl` (include/drm/drm_ioctl.h),
    // spelled in the `kernel::ffi` types bindgen uses for the fops slot
    // (`c_long = isize`, rust/ffi.rs:40-41, not `core::ffi::c_long`).
    fn pigra_drm_ioctl(
        filp: *mut bindings::file,
        cmd: kernel::ffi::c_uint,
        arg: kernel::ffi::c_ulong,
    ) -> kernel::ffi::c_long;
}

// ---------------------------------------------------------------------------
// fbdev emulation for the in-kernel DRM client started by
// `pigra_drm_client_setup` (modeset_shim.c). Upstream fills the field with
// `DRM_FBDEV_DMA_DRIVER_OPS` (vc4_drv.c:253), which
// `include/drm/drm_fbdev_dma.h:9-18` expands to
// `drm_fbdev_dma_driver_fbdev_probe` (drivers/gpu/drm/drm_fbdev_dma.c:323) with
// CONFIG_DRM_FBDEV_EMULATION and to NULL otherwise: the two cfg arms below.
// ---------------------------------------------------------------------------
#[cfg(CONFIG_DRM_FBDEV_EMULATION)]
unsafe extern "C" {
    fn drm_fbdev_dma_driver_fbdev_probe(
        fb_helper: *mut bindings::drm_fb_helper,
        sizes: *mut bindings::drm_fb_helper_surface_size,
    ) -> core::ffi::c_int;
}

type FbdevProbeFn = unsafe extern "C" fn(
    *mut bindings::drm_fb_helper,
    *mut bindings::drm_fb_helper_surface_size,
) -> core::ffi::c_int;

#[cfg(CONFIG_DRM_FBDEV_EMULATION)]
const PIGRA_FBDEV_PROBE: Option<FbdevProbeFn> = Some(drm_fbdev_dma_driver_fbdev_probe);
#[cfg(not(CONFIG_DRM_FBDEV_EMULATION))]
const PIGRA_FBDEV_PROBE: Option<FbdevProbeFn> = None;

// ---------------------------------------------------------------------------
// Driver features (include/drm/drm_drv.h), as vc5_drm_driver
// (vc4_drv.c:245-247):
// DRIVER_GEM     = BIT(0) = 1
// DRIVER_MODESET = BIT(1) = 2
// DRIVER_ATOMIC  = BIT(4) = 16
//
// No DRIVER_RENDER (BIT(3)): this driver has no render engine, and with a
// render node here GBM clients pick it instead of the one of pigra_v3d and fail
// to allocate their buffers.
// ---------------------------------------------------------------------------
const DRIVER_FEATURES: u32 = 1 | 2 | 16;

// ---------------------------------------------------------------------------
// File operations: `DRM_GEM_FOPS` (include/drm/drm_gem.h:475-485) from the
// builder shared with pigra_v3d (`kernel/common/fops_cell.rs`), as vc4 has it
// through `DEFINE_DRM_GEM_FOPS(vc4_drm_fops)` (vc4_drv.c:193).
// `pigra_drm_fops_init_owner` (called from `probe`) sets `fops.owner` to
// THIS_MODULE before the first `drm_dev_alloc`: with a NULL owner an open fd or
// an exported dma-buf does not pin the module, and rmmod frees code and state
// that they still use.
// ---------------------------------------------------------------------------

use crate::fops_cell::{drm_gem_fops, FopsCell, FopsGate};

// `drm_compat_ioctl` inside the same `drm_dev_enter` section as
// `pigra_drm_ioctl` (modeset_shim.c). The allow is for a false positive on a
// pointer-only signature: the lint looks through `*mut file` into
// `lockdep_map`, empty without CONFIG_LOCKDEP.
#[cfg(CONFIG_COMPAT)]
#[allow(improper_ctypes)]
unsafe extern "C" {
    fn pigra_drm_compat_ioctl(
        filp: *mut bindings::file,
        cmd: kernel::ffi::c_uint,
        arg: kernel::ffi::c_ulong,
    ) -> kernel::ffi::c_long;
}

static PIGRA_DRM_FOPS_CELL: FopsCell = FopsCell::new(drm_gem_fops(FopsGate {
    // As vc4: the core `drm_release`; this driver keeps no per-fd state.
    release: bindings::drm_release,
    // `drm_ioctl` inside `drm_dev_enter`/`drm_dev_exit` (deviation DEV-98), so
    // `PigraDrmDev::unplug`, the first step of teardown, waits for every ioctl
    // in flight before a module static is cleared or a bank unmapped. The core
    // syncobj ioctls (`kernel/common/ioctl_gate.h`) are the exception: they run
    // no code of this driver.
    unlocked_ioctl: pigra_drm_ioctl,
    // 32-bit processes: without it the VFS answers -ENOTTY to every ioctl
    // (fs/ioctl.c:694-697).
    #[cfg(CONFIG_COMPAT)]
    compat_ioctl: pigra_drm_compat_ioctl,
}));

/// Pointer the const `drm_driver` table uses for its `fops` field. Valid for the
/// module's lifetime: it points to a `'static` cell.
pub(crate) const PIGRA_DRM_FOPS_PTR: *const bindings::file_operations =
    PIGRA_DRM_FOPS_CELL.as_ptr();

/// Set `PIGRA_DRM_FOPS_CELL.owner = THIS_MODULE`. Must be called from `probe` or
/// earlier, before the first `drm_dev_alloc`, so that `try_module_get` on every
/// fd open and on `dma_buf_export` finds the owner. Later calls do nothing.
pub(crate) fn pigra_drm_fops_init_owner(module: &'static kernel::ThisModule) {
    PIGRA_DRM_FOPS_CELL.init_owner(module);
}

// ---------------------------------------------------------------------------
// Const drm_driver table (fields: include/drm/drm_drv.h:176-429). Every callback
// but the GEM DMA helpers and fbdev_probe is None; every scalar but
// driver_features, name, desc and fops is zero.
//
// `name` and `desc` point to `'static` C strings in read-only data. The DRM core
// stores the pointers and never writes or frees them.
//
// The two variants follow the kernel's `drm_legacy_fields!` macro
// (rust/kernel/drm/device.rs): under CONFIG_DRM_LEGACY `struct drm_driver` has
// more fields.
// ---------------------------------------------------------------------------
#[cfg(CONFIG_DRM_LEGACY)]
pub(crate) const PIGRA_DRM_DRIVER: bindings::drm_driver = bindings::drm_driver {
    load:    None,
    open:    None,
    postclose: None,
    unload:  None,
    release: None,
    master_set:  None,
    master_drop: None,
    debugfs_init: None,
    gem_create_object: None,
    prime_handle_to_fd: None,
    prime_fd_to_handle: None,
    gem_prime_import: None,
    gem_prime_import_sg_table: Some(pigra_prime_import_sg_table),
    dumb_create:    Some(drm_gem_dma_dumb_create_internal),
    dumb_map_offset: None,
    fbdev_probe:  PIGRA_FBDEV_PROBE,
    show_fdinfo:  None,
    major:      0, // vc4_drv.c:50-52
    minor:      0,
    patchlevel: 0,
    // "vc4", so that Mesa's display drivers and other userspace recognise the
    // device. The in-tree vc4 must not be loaded at the same time.
    name: b"vc4\0".as_ptr() as *mut _,
    desc: b"Broadcom VC4 graphics (pigra-rust)\0".as_ptr() as *mut _, // vc4_drv.c:49 + the stack marker (deviation DEV-109)
    driver_features: DRIVER_FEATURES,
    ioctls:     core::ptr::null(),
    num_ioctls: 0,
    fops: PIGRA_DRM_FOPS_PTR,
    // Fields of CONFIG_DRM_LEGACY.
    firstopen:        None,
    preclose:         None,
    dma_ioctl:        None,
    dma_quiescent:    None,
    context_dtor:     None,
    irq_handler:      None,
    irq_preinstall:   None,
    irq_postinstall:  None,
    irq_uninstall:    None,
    get_vblank_counter: None,
    enable_vblank:    None,
    disable_vblank:   None,
    dev_priv_size:    0,
};

#[cfg(not(CONFIG_DRM_LEGACY))]
pub(crate) const PIGRA_DRM_DRIVER: bindings::drm_driver = bindings::drm_driver {
    load:    None,
    open:    None,
    postclose: None,
    unload:  None,
    release: None,
    master_set:  None,
    master_drop: None,
    debugfs_init: None,
    gem_create_object: None,
    prime_handle_to_fd: None,
    prime_fd_to_handle: None,
    gem_prime_import: None,
    gem_prime_import_sg_table: Some(pigra_prime_import_sg_table),
    dumb_create:    Some(drm_gem_dma_dumb_create_internal),
    dumb_map_offset: None,
    fbdev_probe:  PIGRA_FBDEV_PROBE,
    show_fdinfo:  None,
    major:      0, // vc4_drv.c:50-52
    minor:      0,
    patchlevel: 0,
    // `as *mut _` takes u8 (aarch64) or i8 (x86_64) from the field type. The
    // kernel only reads name and desc, so the cast to a mutable pointer is sound.
    // "vc4", so that Mesa's display drivers and other userspace recognise the
    // device. The in-tree vc4 must not be loaded at the same time.
    name: b"vc4\0".as_ptr() as *mut _,
    desc: b"Broadcom VC4 graphics (pigra-rust)\0".as_ptr() as *mut _, // vc4_drv.c:49 + the stack marker (deviation DEV-109)
    driver_features: DRIVER_FEATURES,
    ioctls:     core::ptr::null(),
    num_ioctls: 0,
    fops: PIGRA_DRM_FOPS_PTR,
};

// ---------------------------------------------------------------------------
// PigraDrmDev: owner of the `drm_device` that `drm_dev_alloc` returned. Its
// `Drop` runs `drm_dev_unregister` (only after `register()` succeeded and
// `unplug()` did not run) and `drm_dev_put` on every exit path from `probe`.
// ---------------------------------------------------------------------------

pub(crate) struct PigraDrmDev {
    ptr: *mut bindings::drm_device,
    // Atomic so `unplug(&self)` can run from `PinnedDrop` (which only has
    // `&PigraDrmDriver`) and hand the unregister over from `Drop` exactly once.
    registered: core::sync::atomic::AtomicBool,
}

// SAFETY: the raw pointer is valid until Drop puts this owner's reference. The
// `drm_device` functions called on it may run on any CPU; `registered` is atomic,
// and `Drop` has exclusive access. There is one brcm,bcm2712-hvs node, so one
// device.
unsafe impl Send for PigraDrmDev {}
unsafe impl Sync for PigraDrmDev {}

impl PigraDrmDev {
    /// Allocate a new DRM device from the static driver table.
    ///
    /// # Safety
    ///
    /// `parent` must be a valid non-null pointer to a live `struct device` that
    /// outlives the returned `PigraDrmDev`.
    pub(crate) unsafe fn alloc(parent: *mut bindings::device) -> Result<Self> {
        // SAFETY: PIGRA_DRM_DRIVER is a valid 'static drm_driver; parent is a
        // valid device pointer per the caller's contract. drm_dev_alloc returns
        // ERR_PTR(-errno) on failure, never NULL.
        let ptr = from_err_ptr(unsafe {
            bindings::drm_dev_alloc(
                &PIGRA_DRM_DRIVER as *const bindings::drm_driver,
                parent,
            )
        })?;
        Ok(Self { ptr, registered: core::sync::atomic::AtomicBool::new(false) })
    }

    /// Register the device with the DRM subsystem (exposes /dev/dri/card*).
    pub(crate) fn register(&mut self) -> Result {
        // SAFETY: ptr was successfully allocated; not yet registered.
        to_result(unsafe { bindings::drm_dev_register(self.ptr, 0) })?;
        self.registered.store(true, core::sync::atomic::Ordering::Release);
        Ok(())
    }

    /// The first step of teardown, as `vc4_drm_unbind` (vc4_drv.c:458).
    /// `drm_dev_unplug` (drm_drv.c:505-512) sets `unplugged`, waits for every
    /// `drm_dev_enter` section to end, i.e. for every `pigra_drm_ioctl` in flight
    /// but the core syncobj ones (`kernel/common/ioctl_gate.h`), which run no
    /// code of this driver, then runs `drm_dev_unregister` (minors, fbdev client,
    /// sysrq). From then on every ioctl on an fd opened before the unbind returns
    /// `-ENODEV` without entering the DRM core. `Drop` then only puts: a second
    /// `drm_dev_unregister` would `list_del` the sysrq entry twice
    /// (drm_client_sysrq.c:58-59). A no-op when not registered.
    pub(crate) fn unplug(&self) {
        if self.registered.swap(false, core::sync::atomic::Ordering::AcqRel) {
            // SAFETY: registration succeeded and has not been undone.
            unsafe { bindings::drm_dev_unplug(self.ptr) };
        }
    }

    /// Raw pointer accessor for the C shim call.
    pub(crate) fn as_raw(&self) -> *mut bindings::drm_device {
        self.ptr
    }
}

impl Drop for PigraDrmDev {
    fn drop(&mut self) {
        if *self.registered.get_mut() {
            // SAFETY: registration succeeded; pointer is valid.
            unsafe { bindings::drm_dev_unregister(self.ptr) };
        }
        // SAFETY: ptr was successfully allocated; drop is called at most once.
        unsafe { bindings::drm_dev_put(self.ptr) };
    }
}
