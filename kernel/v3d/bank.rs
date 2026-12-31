// SPDX-License-Identifier: GPL-2.0

//! IO helpers for `pigra_v3d`: thin wrappers that obtain an MMIO access, wrap
//! it in `KernelBank`, and delegate to the path-included `crate::mirror`
//! (pigra-drm) for all register-level logic.

use kernel::bindings;
use kernel::device::Bound;
use kernel::device::Device;
use kernel::io::mem::DevresIoMem;
use kernel::prelude::*;
use kernel::sizes::SZ_16K;

/// V3D SMS bank size: the DT `reg-names = "sms"` length (1792 bytes) on Pi 5
/// (`bcm2712.dtsi:717`). No `kernel::sizes::SZ_*` fits: `IoMem<SZ_1K>`
/// (0x400) cannot reach `V3D_SMS_TEE_CS = 0x400`, and `IoMem<SZ_2K>` (0x800)
/// fails the runtime `size >= SIZE` check against the DT's 0x700 region, so
/// probe would return -EINVAL (7.4 `MmioRaw::new_region`,
/// `Region::ptr_try_from_raw_parts_mut`, `io.rs:223-227`, which also wants a
/// 4-aligned base and size: 0x700 is).
pub(crate) const SMS_REG_SIZE: usize = 0x700;

use crate::pigra_regs::V3D_GEN_71;
use crate::mirror::irq::{CoreIrqEvents, HubIrqEvents, MmuViolation, MmuViolationKind};
use crate::mmio_adapter::KernelBank;

// drm.rs names it as `crate::bank::V3dInfo`.
pub(crate) use crate::mirror::V3dInfo;

// 7.4: `IoMem::into_devres` returns a `DevresIoMem<SIZE>` =
// `DevresLt<IoMem<'static, SIZE>>` (`io/mem.rs:263`, `io/mem.rs:305`), whose `access`
// gives back `&'a IoMem<'a, SIZE>` (`devres.rs:481`) and whose `try_access`
// guard derefs to `IoMem<'_, SIZE>` (`devres.rs:487`, `devres.rs:396-407`) and
// holds an RCU read lock (`revocable.rs:108-109`), so nothing may sleep under
// it. `ioremap` refuses a region
// smaller than `SIZE` or not 4-aligned in base and size
// (`Region::ptr_try_from_raw_parts_mut`, `io.rs:145-151`).

/// V3D HUB bank — DT `reg-names = "hub"`, DT size 0x4000 (`bcm2712.dtsi:715`).
/// The map requires SIZE ≤ DT size; SZ_16K is 0x4000.
pub(crate) type HubDevres = DevresIoMem<SZ_16K>;
/// V3D core 0 bank — DT `reg-names = "core0"`, DT size 0x6000.
/// Highest register offset: V3D_CTL_INT_MSK_CLR = 0x64 + 4 = 0x68.
/// SZ_16K (0x4000) ≤ 0x6000.
pub(crate) type CoreDevres = DevresIoMem<SZ_16K>;
/// V3D SMS bank — DT `reg-names = "sms"`, runtime size 0x700 (1792 bytes).
/// Highest register accessed: `V3D_SMS_TEE_CS = 0x400` (+ 4-byte payload = 0x404).
/// SIZE = SMS_REG_SIZE = 0x700 covers the access and equals the DT size, so
/// the map's `size >= SIZE` check (`io.rs:146`) passes. A smaller SIZE fails
/// the `build_assert!(offset_valid)` of the TEE_CS access (7.4
/// `io_view_assert`, `io.rs:269`) at link time.
pub(crate) type SmsDevres = DevresIoMem<SMS_REG_SIZE>;

/// `ktime_get_raw()`, the clock of upstream's `wait_for`, in ns.
fn ktime_raw_ns() -> u64 {
    // SAFETY: `ktime_get_raw` has no preconditions.
    (unsafe { bindings::ktime_get_raw() }) as u64
}

/// Upstream's `wait_for(COND, 100)` (7.4 `v3d_drv.h:562-589`): `true` once
/// `cond` holds, `false` after 100 ms of `ktime_get_raw`, sleeping between two
/// looks as upstream does (`usleep_range(w, 2 * w)`, `:581`). Upstream sleeps in
/// every wait it has, so this is the wait of every caller that may sleep. Never
/// under a spinlock or `Devres::try_access` (an RCU read section).
pub(crate) fn wait_for_100ms(cond: &mut dyn FnMut() -> bool) -> bool {
    kernel::task::might_sleep();
    crate::mirror::wait::wait_for(cond, ktime_raw_ns, |us| {
        let us = us as kernel::ffi::c_ulong;
        // SAFETY: may sleep (above). `usleep_range` is this call in this state
        // (7.4 `include/linux/delay.h:77-80`); the kernel's Rust `fsleep`
        // busy-waits for the first, 10 us one.
        unsafe {
            bindings::usleep_range_state(
                us,
                2 * us,
                kernel::task::TASK_UNINTERRUPTIBLE as kernel::ffi::c_uint,
            )
        };
    })
}

/// [`wait_for_100ms`] for a caller that must not sleep: the same 100 ms, spinning.
/// Its one user is the binner OOM attach, under the BIN slot's spinlock
/// (`crate::overflow::OomAttach::attach`, deviation DEV-79).
pub(crate) fn wait_for_100ms_atomic(cond: &mut dyn FnMut() -> bool) -> bool {
    crate::mirror::wait::wait_for(cond, ktime_raw_ns, |_| kernel::processor::cpu_relax())
}

/// Thin wrapper around `crate::mirror::probe::probe`. Delegates all register
/// read and decode logic to the path-included pigra-drm mirror.
pub(crate) fn probe_v3d_info(dev: &Device<Bound>, hub: &HubDevres) -> Result<V3dInfo> {
    let access = (*hub).access(dev)?;
    let bank = KernelBank::new(access);
    crate::mirror::probe::probe(&bank, V3D_GEN_71).map_err(|e| {
        dev_err!(dev, "pigra-v3d: probe::probe failed: {:?}\n", e);
        EINVAL
    })
}

/// Thin wrapper around `crate::mirror::irq::handle_core`. Delegates IRQ
/// ack and decode logic to the path-included pigra-drm mirror.
pub(crate) fn handle_core_irq(dev: &Device<Bound>, core: &CoreDevres) -> Result<CoreIrqEvents> {
    let access = (*core).access(dev)?;
    let bank = KernelBank::new(access);
    Ok(crate::mirror::irq::handle_core(&bank, V3D_GEN_71))
}

/// Thin wrapper around `crate::mirror::irq::handle_hub`. Delegates IRQ ack and
/// decode to the path-included pigra-drm mirror.
pub(crate) fn handle_hub_irq(dev: &Device<Bound>, hub: &HubDevres) -> Result<HubIrqEvents> {
    let access = (*hub).access(dev)?;
    let bank = KernelBank::new(access);
    Ok(crate::mirror::irq::handle_hub(&bank, V3D_GEN_71))
}

/// Thin wrapper around `crate::mirror::irq::read_mmu_violation`, for a hub IRQ
/// whose `mmu` has a bit set. `va_width` comes from `V3dInfo::va_width`
/// obtained at probe.
pub(crate) fn read_hub_mmu_violation(
    dev: &Device<Bound>,
    hub: &HubDevres,
    va_width: u32,
    kind: MmuViolationKind,
) -> Result<MmuViolation> {
    let access = (*hub).access(dev)?;
    let bank = KernelBank::new(access);
    Ok(crate::mirror::irq::read_mmu_violation(&bank, V3D_GEN_71, va_width, kind))
}
