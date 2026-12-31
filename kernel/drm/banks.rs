// SPDX-License-Identifier: GPL-2.0

//! MMIO banks and clocks of DT nodes other than the driver's own, acquired
//! through the C shims of `of_node_shim.c`: [`ForeignBank`] and [`ForeignClk`].
//!
//! The PV and HDMI nodes are siblings of the HVS node that pigra_drm binds to,
//! and Rust has no bindings for `of_find_compatible_node`,
//! `of_address_to_resource` or `of_clk_get`. The HVS bank is no
//! [`ForeignBank`]: it is the driver's own resource, mapped by
//! `io_request_by_index` and `iomap_sized`.

// `as_char_ptr` is a method of the `CStrExt` trait.
use kernel::str::CStrExt;

/// HVS MMIO region size (bytes), from `bcm2712.dtsi`:
///   `hvs@107c580000 { reg = <0x10 0x7c580000 0x0 0x1a000>; }`.
/// `IoMem<HVS_IOMEM_SIZE>` must equal the DT `reg` size, or `IoRaw::new`'s
/// `maxsize < SIZE` check fails the mapping.
pub(crate) const HVS_IOMEM_SIZE: usize = 0x1a000;

/// `struct pigra_foreign_node` of `of_node_shim.h`, same field order. Rust
/// reads only `vaddr` and `size`; `np`, `start` and `name` are the C shim's.
/// There is no clock field, since a bank enables no clock: the HDMI clocks
/// belong to the runtime PM callbacks (`hdmi_pm.rs`).
#[repr(C)]
pub(crate) struct PigraForeignNode {
    pub vaddr: *mut u8,
    pub size:  usize,
    pub np:    *mut core::ffi::c_void,
    /// `resource_size_t`.
    pub start: kernel::bindings::resource_size_t,
    pub name:  *mut core::ffi::c_char,
}

unsafe extern "C" {
    /// See `of_node_shim.h` for the contract.
    fn pigra_foreign_node_acquire(
        compatible: *const core::ffi::c_char,
        reg_index:  core::ffi::c_int,
        out:        *mut PigraForeignNode,
    ) -> core::ffi::c_int;

    fn pigra_foreign_node_release(node: *mut PigraForeignNode);
}

/// MMIO bank of a sibling DT node: `acquire` calls `pigra_foreign_node_acquire`,
/// `Drop` calls `pigra_foreign_node_release`. The node is in an `UnsafeCell`
/// because `MmioBank::{read32,write32}` do volatile I/O through `&self`.
pub(crate) struct ForeignBank {
    inner:  core::cell::UnsafeCell<PigraForeignNode>,
    /// Kept for diagnostics; not read.
    _compat: &'static kernel::str::CStr,
}

// SAFETY: the bank owns its mapping (`vaddr`) until it drops, and its fields do
// not change in between. A register access is a single 32-bit volatile access
// to device memory, valid from any CPU; a sequence that must not interleave is
// serialised by the lock its caller holds.
unsafe impl Send for ForeignBank {}
unsafe impl Sync for ForeignBank {}

impl ForeignBank {
    /// Acquire MMIO for the sibling DT node with the given compatible string,
    /// claiming and mapping its `reg_index`-th resource. No clock is touched.
    pub(crate) fn acquire(
        compat:    &'static kernel::str::CStr,
        reg_index: i32,
    ) -> kernel::error::Result<Self> {
        // SAFETY: zeroed PigraForeignNode is valid as the out-param starting
        // state; the C shim fills it on success or leaves it zeroed on failure.
        let mut node = core::mem::MaybeUninit::<PigraForeignNode>::zeroed();
        let rc = unsafe {
            pigra_foreign_node_acquire(
                compat.as_char_ptr(),
                reg_index,
                node.as_mut_ptr(),
            )
        };
        if rc != 0 {
            return Err(kernel::error::Error::from_errno(rc));
        }
        Ok(Self {
            inner:   core::cell::UnsafeCell::new(unsafe { node.assume_init() }),
            _compat: compat,
        })
    }

    #[inline]
    fn vaddr(&self) -> *mut u8 {
        // SAFETY: the node was filled by `acquire` and does not change until
        // Drop.
        unsafe { (*self.inner.get()).vaddr }
    }

    #[inline]
    fn size(&self) -> usize {
        unsafe { (*self.inner.get()).size }
    }

    /// The MMIO base as a raw `*mut u8`, for the module statics that IRQ handlers
    /// and FFI callbacks read. Valid until this bank drops: the caller clears
    /// every copy before that.
    #[inline]
    pub(crate) fn vaddr_for_irq(&self) -> *mut u8 {
        unsafe { (*self.inner.get()).vaddr }
    }

    /// Mapped byte length of this bank's DT `reg` window, the companion of
    /// [`Self::vaddr_for_irq`]. It is stored next to the base pointer in the
    /// module statics, so that `RawPtrBank` can bounds-check an access made from
    /// an FFI callback or an IRQ handler, which cannot reach the `ForeignBank`.
    #[inline]
    pub(crate) fn size_for_irq(&self) -> usize {
        self.size()
    }

    /// The `struct device_node *`, for the C functions of `of_node_shim.c`.
    #[inline]
    pub(crate) fn np_for_irq(&self) -> *mut core::ffi::c_void {
        unsafe { (*self.inner.get()).np }
    }
}

impl Drop for ForeignBank {
    fn drop(&mut self) {
        // SAFETY: `inner` is initialised, `acquire` having succeeded, and
        // outlives this call; the shim takes a NULL vaddr as a no-op.
        unsafe { pigra_foreign_node_release(self.inner.get()) };
    }
}

impl crate::pigra_asm::MmioBank for ForeignBank {
    /// Read a 32-bit register at `offset` bytes from the bank base.
    ///
    /// Bounds-checked in every build: `RawPtrBank` applies its
    /// `offset_in_bank32` predicate and the `MMIO_OOB` counters. An
    /// out-of-window read returns 0 and is counted, never dereferenced.
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        // Fully qualified: `RawPtrBank` also gets `MmioBankRead::read32` from
        // the blanket impl, and neither trait is imported in this module.
        <crate::mmio_adapter::RawPtrBank as crate::pigra_asm::MmioBank>::read32(
            &crate::mmio_adapter::RawPtrBank::new(self.vaddr(), self.size()),
            offset,
        )
    }

    /// Write a 32-bit value to `offset` bytes from the bank base. An
    /// out-of-window write is skipped and counted (see [`Self::read32`]).
    #[inline]
    fn write32(&self, offset: usize, val: u32) {
        <crate::mmio_adapter::RawPtrBank as crate::pigra_asm::MmioBank>::write32(
            &crate::mmio_adapter::RawPtrBank::new(self.vaddr(), self.size()),
            offset,
            val,
        )
    }
}

// ---------------------------------------------------------------------------
// ForeignClk: a named clock of an HDMI device ("hdmi", "bvb", "audio", "cec"),
// from `clk_get(hdmi_dev, name)`, the consumer upstream's `devm_clk_get` names
// (vc4_hdmi.c:3113-3135), so `clk_summary` shows the HDMI device. Acquired only:
// the enables belong to the runtime callbacks (`hdmi_pm.rs`), the BVB pair to
// the modeset.
// ---------------------------------------------------------------------------
unsafe extern "C" {
    fn pigra_foreign_clk_get_dev(
        dev: *mut core::ffi::c_void,
        clk_name: *const core::ffi::c_char,
        out: *mut *mut core::ffi::c_void,
    ) -> core::ffi::c_int;
    fn pigra_foreign_clk_release(clk: *mut core::ffi::c_void);
    fn pigra_foreign_clk_get_rate(clk: *mut core::ffi::c_void) -> core::ffi::c_ulong;
}

/// Owner of a `struct clk *` got from a foreign device by name; `clk_put` on
/// drop. Never calls `clk_prepare_enable`.
pub(crate) struct ForeignClk {
    raw: *mut core::ffi::c_void,
    name: &'static kernel::str::CStr,
}

// SAFETY: clk handles are reference-counted and may be used from any thread.
// `acquire` runs in probe and the drop in PinnedDrop, after
// `drm_atomic_helper_shutdown` has ended concurrent use.
unsafe impl Send for ForeignClk {}
unsafe impl Sync for ForeignClk {}

impl ForeignClk {
    /// `clk_get(dev, clk_name)` on the `struct device *` `dev` (a looked-up
    /// HDMI device, held by the caller for the call).
    pub(crate) fn acquire(
        dev: *mut core::ffi::c_void,
        clk_name: &'static kernel::str::CStr,
    ) -> kernel::error::Result<Self> {
        let mut raw: *mut core::ffi::c_void = core::ptr::null_mut();
        // SAFETY: shim writes `out` only on success; `dev` is a live device
        // the caller holds a reference on (or NULL: -ENODEV); the name is a
        // static CStr.
        let rc = unsafe { pigra_foreign_clk_get_dev(dev, clk_name.as_char_ptr(), &mut raw) };
        if rc < 0 {
            return Err(kernel::error::Error::from_errno(rc));
        }
        if raw.is_null() {
            return Err(kernel::error::code::ENODEV);
        }
        Ok(Self { raw, name: clk_name })
    }

    pub(crate) fn rate_hz(&self) -> u64 {
        // SAFETY: raw is non-null (enforced by `acquire`).
        unsafe { pigra_foreign_clk_get_rate(self.raw) as u64 }
    }

    #[allow(dead_code)] // for diagnostics
    pub(crate) fn name(&self) -> &kernel::str::CStr {
        self.name
    }

    /// Raw `struct clk *`, for the module statics that FFI callbacks read. Valid
    /// as long as this `ForeignClk` lives: the caller clears its copy first.
    pub(crate) fn raw_ptr(&self) -> *mut core::ffi::c_void {
        self.raw
    }
}

impl Drop for ForeignClk {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            // SAFETY: raw was acquired via `pigra_foreign_clk_get_dev`;
            // release is the symmetric `clk_put`.
            unsafe { pigra_foreign_clk_release(self.raw) };
            self.raw = core::ptr::null_mut();
        }
    }
}
