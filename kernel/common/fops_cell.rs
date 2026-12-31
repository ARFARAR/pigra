// SPDX-License-Identifier: GPL-2.0

//! `file_operations` of a GEM-based DRM driver, shared by `pigra_drm`
//! (`kernel/drm/drm.rs`) and `pigra_v3d` (`kernel/v3d/drm.rs`); each module
//! `#[path]`-mounts this file at its crate root (`mod_main.rs`).
//!
//! [`drm_gem_fops`] is the C macro `DRM_GEM_FOPS`
//! (`include/drm/drm_gem.h:475-485`), slot by slot. The Rust template
//! (`create_fops`, `rust/kernel/drm/gem/mod.rs:390-408`) lags it: it has no
//! `get_unmapped_area`. `compat_ioctl` must be set, else the VFS answers
//! every ioctl of a 32-bit process with `-ENOTTY` (`fs/ioctl.c:694-697`).
//!
//! The slots that can reach a module's statics (`release`, `unlocked_ioctl`,
//! `compat_ioctl`) come in through [`FopsGate`], whose fields are not
//! `Option`: a module cannot leave one out and silently inherit the ungated
//! core function past its liveness gate (`kernel/v3d/live_shim.c`,
//! `kernel/drm/modeset_shim.c` `pigra_drm_ioctl`).

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};
use kernel::bindings;

/// `fops.unlocked_ioctl` / `fops.compat_ioctl` (`include/linux/fs.h`).
pub(crate) type IoctlFn = unsafe extern "C" fn(
    *mut bindings::file,
    kernel::ffi::c_uint,
    kernel::ffi::c_ulong,
) -> kernel::ffi::c_long;

/// `fops.release` (`include/linux/fs.h`).
pub(crate) type ReleaseFn =
    unsafe extern "C" fn(*mut bindings::inode, *mut bindings::file) -> kernel::ffi::c_int;

/// The `DRM_GEM_FOPS` slots a module routes through its own liveness gate.
/// `pigra_drm` passes the core `drm_release` (as vc4 does: no per-fd pigra
/// state); `pigra_v3d` gates all three.
pub(crate) struct FopsGate {
    /// `.release = drm_release` (`include/drm/drm_gem.h:477`).
    pub(crate) release: ReleaseFn,
    /// `.unlocked_ioctl = drm_ioctl` (`include/drm/drm_gem.h:478`).
    pub(crate) unlocked_ioctl: IoctlFn,
    /// `.compat_ioctl = drm_compat_ioctl` (`include/drm/drm_gem.h:479`),
    /// which exists only under `CONFIG_COMPAT` (`include/drm/drm_ioctl.h:161-166`).
    #[cfg(CONFIG_COMPAT)]
    pub(crate) compat_ioctl: IoctlFn,
}

/// `DRM_GEM_FOPS` (`include/drm/drm_gem.h:475-485`) with `gate`'s three
/// slots; `owner` stays NULL until [`FopsCell::init_owner`]. Every slot the
/// macro does not name stays `None`, as in a C designated initializer.
pub(crate) const fn drm_gem_fops(gate: FopsGate) -> bindings::file_operations {
    // As the kernel crate does (`rust/kernel/drm/gem/mod.rs:391`):
    // `file_operations` is `Zeroable`, so this is the all-NULL table without an `unsafe` block.
    let mut fops: bindings::file_operations = pin_init::zeroed();
    fops.open = Some(bindings::drm_open);
    fops.release = Some(gate.release);
    fops.unlocked_ioctl = Some(gate.unlocked_ioctl);
    #[cfg(CONFIG_COMPAT)]
    {
        fops.compat_ioctl = Some(gate.compat_ioctl);
    }
    fops.poll = Some(bindings::drm_poll);
    fops.read = Some(bindings::drm_read);
    fops.llseek = Some(bindings::noop_llseek);
    // NULL without CONFIG_MMU (`include/drm/drm_gem.h:549-555`).
    #[cfg(CONFIG_MMU)]
    {
        fops.get_unmapped_area = Some(bindings::drm_gem_get_unmapped_area);
    }
    fops.mmap = Some(bindings::drm_gem_mmap);
    fops.fop_flags = bindings::FOP_UNSIGNED_OFFSET;
    fops
}

/// A module's `file_operations`, writable exactly once: `owner` is patched
/// to `THIS_MODULE` at the first probe, before the first `drm_dev_alloc`
/// publishes the table (C writes `.owner = THIS_MODULE` statically,
/// `include/drm/drm_gem.h:502`). With a NULL owner an open fd would not hold
/// the module.
pub(crate) struct FopsCell {
    fops: UnsafeCell<bindings::file_operations>,
    owner_set: AtomicBool,
}

// SAFETY: the only write to `fops` is `init_owner`'s, made once (the CAS on
// `owner_set`) before any `drm_device` that points at the table exists, so
// before any fd and any kernel reader; every later access is a read.
unsafe impl Sync for FopsCell {}

impl FopsCell {
    /// Wraps `fops`; `owner` is expected NULL until [`Self::init_owner`].
    pub(crate) const fn new(fops: bindings::file_operations) -> Self {
        Self {
            fops: UnsafeCell::new(fops),
            owner_set: AtomicBool::new(false),
        }
    }

    /// The table for `drm_driver.fops`, valid for the module's lifetime.
    pub(crate) const fn as_ptr(&'static self) -> *const bindings::file_operations {
        self.fops.get().cast_const()
    }

    /// `owner = module`, once; later calls (a rebind) are no-ops. Call from
    /// probe before the first `drm_dev_alloc`, so the kernel's
    /// `try_module_get` on every open and on `dma_buf_export` sees it.
    pub(crate) fn init_owner(&'static self, module: &'static kernel::ThisModule) {
        if self
            .owner_set
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            // SAFETY: the CAS above makes this the only write ever made to
            // the cell, and no `drm_device` points at the table yet (the
            // caller's contract), so nothing reads it concurrently.
            unsafe { (*self.fops.get()).owner = module.as_ptr() };
        }
    }
}
