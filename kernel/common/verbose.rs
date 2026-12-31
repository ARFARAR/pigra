// SPDX-License-Identifier: GPL-2.0

//! The Rust side of a module's `verbose` parameter (`verbose.h`): the lines
//! that trace the driver's normal work print only while it is set.
//!
//! A module `#[path]`-mounts this file at its crate root with `#[macro_use]`,
//! before the modules that use the macros, and declares there the variable its
//! C side defines: `static VERBOSE: AtomicBool`, linked as `<module>_verbose`.

use core::sync::atomic::Ordering;

/// The parameter now. Gates a block that only computes what it prints; a
/// single line uses [`pr_verbose!`] or [`dev_verbose!`].
#[inline(always)]
pub(crate) fn enabled() -> bool {
    // SAFETY: the C `bool` of `PIGRA_DEFINE_VERBOSE_PARAM`, alive as long as
    // the module. It is written with 0 or 1 only (`param_set_bool`), by single
    // byte stores, so a relaxed atomic load is sound.
    unsafe { crate::VERBOSE.load(Ordering::Relaxed) }
}

/// `pr_info!` while `verbose` is set; otherwise no argument is evaluated.
macro_rules! pr_verbose {
    ($($arg:tt)*) => {
        if $crate::verbose::enabled() {
            ::kernel::pr_info!($($arg)*);
        }
    };
}

/// `dev_info!` while `verbose` is set; otherwise no argument is evaluated.
macro_rules! dev_verbose {
    ($($arg:tt)*) => {
        if $crate::verbose::enabled() {
            ::kernel::dev_info!($($arg)*);
        }
    };
}
