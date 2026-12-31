// SPDX-License-Identifier: GPL-2.0

//! CRTC colour management (GAMMA_LUT, CTM): the shell over
//! `pigra_hvs::colour`. The state lives in the DRM CRTC state only; nothing is
//! cached here, so the two places that program a channel
//! (`vc4_hvs_update_colour`, Linux 7.4 vc4_hvs.c:952-1019) always write what
//! the committed state holds:
//!
//! - the end of the channel init, on every enable (vc4_hvs.c:1540):
//!   `mode_configure.rs`, the one caller of `init_channel`;
//! - a flush whose colour changed without a modeset (vc4_hvs.c:1926,
//!   :1952-1954): [`pigra_drm_crtc_colour_update`].

use core::ffi::{c_int, c_ulong};
use core::sync::atomic::Ordering;

use kernel::error::code::{EINVAL, ENODEV};
use kernel::prelude::*;

use crate::mirror::pigra_hvs::colour::{ColorLut, Colour, Ctm, check, enable_colour, load_colour};
use crate::mirror::pigra_hvs::{ChannelError, Stepping};
use crate::mmio_adapter::RawPtrBank;
use crate::plane_update::load_stepping;

/// Byte size of [`PigraCrtcColour`]; `PIGRA_CRTC_COLOUR_SIZEOF` in
/// modeset_shim.h.
const PIGRA_CRTC_COLOUR_SIZEOF: usize = 24;

/// `struct pigra_crtc_colour` (modeset_shim.h): the colour part of a CRTC
/// state, borrowed from its property blobs.
#[repr(C)]
pub(crate) struct PigraCrtcColour {
    gamma_lut: *const ColorLut,
    ctm: *const Ctm,
    gamma_lut_len: u32,
    gamma_size: u32,
}
const _: () = assert!(core::mem::size_of::<PigraCrtcColour>() == PIGRA_CRTC_COLOUR_SIZEOF);

/// The state's colour for the channel writes. `EINVAL` for a table of another
/// length than the hardware's, which [`pigra_drm_crtc_colour_check`] refused.
///
/// # Safety
///
/// `colour` is null or valid for `'a`, as are the tables it points to.
pub(crate) unsafe fn borrow<'a>(colour: *const PigraCrtcColour) -> Result<Colour<'a>> {
    // SAFETY: per the contract.
    let colour = unsafe { colour.as_ref() }.ok_or(EINVAL)?;
    let gamma_lut = if colour.gamma_lut.is_null() {
        None
    } else {
        // SAFETY: the blob holds `gamma_lut_len` entries.
        let lut = unsafe {
            core::slice::from_raw_parts(colour.gamma_lut, colour.gamma_lut_len as usize)
        };
        Some(lut.try_into().map_err(|_| EINVAL)?)
    };
    Ok(Colour {
        gamma_lut,
        // SAFETY: null, or at least one whole `struct drm_color_ctm`: the core
        // refuses a blob of any other size (Linux 7.4 drm_atomic_uapi.c:441-445).
        ctm: unsafe { colour.ctm.as_ref() },
    })
}

/// `vc4_hvs_update_colour` for one channel: its own registers, then the shared
/// enables under the register lock (deviation DEV-133).
pub(crate) fn update(
    bank: &RawPtrBank,
    stepping: Stepping,
    channel: usize,
    colour: &Colour<'_>,
) -> Result<(), ChannelError> {
    load_colour(bank, stepping, channel, colour)?;
    hvs_rmw_locked(|| enable_colour(bank, stepping, channel, colour))
}

unsafe extern "C" {
    /// modeset_shim.h: the lock over the read-modify-writes of
    /// `SCALER6D_DITHERGAMMA` and `SCALER6_DISPX_CTRL1`, interrupts off.
    fn pigra_drm_hvs_rmw_lock_irqsave() -> c_ulong;
    fn pigra_drm_hvs_rmw_unlock_irqrestore(flags: c_ulong);
}

/// Run `f` under the HVS register lock. `f` must not sleep; any context,
/// the end-of-frame hard IRQ included.
pub(crate) fn hvs_rmw_locked<R>(f: impl FnOnce() -> R) -> R {
    // SAFETY: a static spinlock, released below on this CPU with these flags.
    let flags = unsafe { pigra_drm_hvs_rmw_lock_irqsave() };
    let r = f();
    // SAFETY: pairs the lock above.
    unsafe { pigra_drm_hvs_rmw_unlock_irqrestore(flags) };
    r
}

/// The colour tests of `vc4_hvs_atomic_check` (Linux 7.4 vc4_hvs.c:1656-1668)
/// for one CRTC state: 0, or `-EINVAL` without a log line, as upstream.
///
/// # Safety
///
/// `colour` is valid for the call, as is the matrix it points to.
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_drm_crtc_colour_check(colour: *const PigraCrtcColour) -> c_int {
    // SAFETY: per the contract.
    let Some(colour) = (unsafe { colour.as_ref() }) else {
        return EINVAL.to_errno();
    };
    // Unset only outside a bind's life, when no commit can reach this.
    let Ok(stepping) = load_stepping() else {
        return ENODEV.to_errno();
    };
    let lut_len = (!colour.gamma_lut.is_null()).then_some(colour.gamma_lut_len as usize);
    // SAFETY: per the contract.
    let ctm = unsafe { colour.ctm.as_ref() };
    match check(stepping, lut_len, colour.gamma_size as usize, ctm) {
        Ok(()) => 0,
        Err(_) => EINVAL.to_errno(),
    }
}

/// Program `channel` with a committed state's colour while it scans out.
///
/// # Safety
///
/// `colour` and its tables are valid for the call. Process context, inside
/// `pigra_drm_hw_enter`: `HVS_BANK_BASE` then names a clocked mapping (its
/// clocks go off after the unbind closed that gate).
#[unsafe(no_mangle)]
pub(crate) unsafe extern "C" fn pigra_drm_crtc_colour_update(
    channel: u32,
    colour: *const PigraCrtcColour,
) {
    let base = crate::driver::HVS_BANK_BASE.load(Ordering::Acquire);
    let (Ok(stepping), false) = (load_stepping(), base.is_null()) else {
        pr_err!("pigra-drm: ch{} colour update without an HVS\n", channel);
        return;
    };
    let bank = RawPtrBank::new(base, crate::banks::HVS_IOMEM_SIZE);
    // SAFETY: per the contract.
    let done = unsafe { borrow(colour) }.and_then(|colour| {
        update(&bank, stepping, channel as usize, &colour).map_err(|_| EINVAL)
    });
    if let Err(e) = done {
        pr_err!("pigra-drm: ch{} colour update failed: {:?}\n", channel, e);
    }
}
