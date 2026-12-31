// SPDX-License-Identifier: GPL-2.0

//! HDMI CEC register functions and counters.
//!
//! Lock-free C entry points over the mirror `pigra_hdmi::cec`. The C adapter in
//! `hdmi_cec_shim.c` calls every function here with the HDMI device's `hw_lock`
//! spinlock held (`hdmi_pm_shim.c`; the runtime callbacks take it too), as
//! upstream wraps each register sequence in
//! `spin_lock_irqsave(&vc4_hdmi->hw_lock)` (vc4_hdmi.c:260/:2727/:2784/
//! :2827/:2860) and the bare IRQ handlers in `spin_lock` (:2617/:2658). The
//! only exception is [`pigra_drm_hdmi_cec_clk_rate`], which may sleep
//! (`clk_get_rate` takes the clock framework's prepare lock) and is called
//! before the lock, as upstream reads `clk_get_rate(cec_clock)` before `hw_lock`
//! (:258-260).
//!
//! Every register write goes through the mirror, neither this file nor the shim
//! has one of its own.
//!
//! Bank: `HDMI_CEC_BANK_BASE[inst]` / `_SIZE[inst]`, DT `reg-names = "cec"`
//! (index 7, bcm2712.dtsi:468/:498: `0x7d510800 0x100` / `0x7d511000 0x100`),
//! set by the probe in `driver.rs` and cleared in `PinnedDrop` only after
//! `pigra_drm_hdmi_cec_shutdown` freed both IRQ lines. A null base returns
//! `-ENODEV` with a log line.

use core::ffi::{c_int, c_ulong};
use core::sync::atomic::{AtomicU32, Ordering};

use kernel::error::code::{EINVAL, ENODEV, ENOMEM};
use kernel::prelude::*;

use crate::mirror::pigra_hdmi::{self, cec, cec::CecTxStatus};
use crate::mmio_adapter::RawPtrBank;
use crate::pigra_regs::hdmi::cec::MAX_MSG_SIZE;

/// `CEC_TX_STATUS_OK` reported by the TX hard handler
/// (`VC4_HDMI_CEC_TX_STATUS_GOOD` set, vc4_hdmi.c:2605), per instance: +1 for
/// each directed message that its addressee acknowledges, for example
/// `cec-ctl -d /dev/cecN --to 0 --standby` with a CEC-capable TV. Printed in
/// `hdmi{0,1}_regs`.
pub(crate) static HDMI_CEC_TX_OK: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// `CEC_TX_STATUS_NACK` reported by the TX hard handler (status bit clear,
/// :2605, reported as NACK with nack count 2 by the thread, :2537-2543). Moves
/// on every directed transmit nobody acknowledges, the polls of the logical
/// address claim included (a poll to a free address is NACKed and taken as
/// "free", cec-adap.c:1376-1379), so it moves even with no CEC sink.
pub(crate) static HDMI_CEC_TX_NACK: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Messages copied out by the RX hard handler (`vc4_cec_read_msg`,
/// vc4_hdmi.c:2561-2585): every bus message addressed to our logical address or
/// broadcast.
pub(crate) static HDMI_CEC_RX: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

unsafe extern "C" {
    /// `clk_get_rate` wrapper (of_node_shim.c). 0 for a NULL clk.
    fn pigra_foreign_clk_get_rate(clk: *mut core::ffi::c_void) -> c_ulong;
}

/// The instance's CEC bank from the module statics, or an errno: `-EINVAL` for a
/// bad instance, `-ENODEV` when it was never mapped or is already torn down.
fn cec_bank(instance: u32, what: &str) -> Result<RawPtrBank, c_int> {
    use crate::driver::{HDMI_CEC_BANK_BASE, HDMI_CEC_BANK_SIZE};

    let inst = instance as usize;
    let base = match HDMI_CEC_BANK_BASE.get(inst) {
        Some(b) => b.load(Ordering::Acquire),
        None => {
            pr_err!("pigra-drm: CEC {} on bad instance={}\n", what, instance);
            return Err(EINVAL.to_errno());
        }
    };
    if base.is_null() {
        pr_err!("pigra-drm: CEC {} on hdmi{}: cec bank not mapped\n", what, instance);
        return Err(ENODEV.to_errno());
    }
    Ok(RawPtrBank::new(base, HDMI_CEC_BANK_SIZE[inst].load(Ordering::Acquire)))
}

/// Errno for a mirror error, as upstream returns it for the same input: a
/// message longer than 16 bytes is `-ENOMEM` (vc4_hdmi.c:2852-2856). The clock
/// divider has no upstream error path (an out-of-range count is shifted in
/// unmasked, :270), so a refused divider is `-EINVAL` (deviation DEV-47).
fn cec_errno(e: pigra_hdmi::HdmiError) -> c_int {
    match e {
        pigra_hdmi::HdmiError::CecMessageLengthInvalid { .. } => ENOMEM.to_errno(),
        _ => EINVAL.to_errno(),
    }
}

/// Log a mirror refusal in upstream's shape (`drm_err`, vc4_hdmi.c:2853)
/// and map it to its errno.
fn cec_fail(instance: u32, what: &str, e: pigra_hdmi::HdmiError) -> c_int {
    pr_err!("pigra-drm: CEC {} on hdmi{} refused: {:?}\n", what, instance, e);
    cec_errno(e)
}

/// `clk_get_rate(vc4_hdmi->cec_clock)` (vc4_hdmi.c:258) for `instance`: the DT
/// `cec` clock (`clk_27MHz` on the Pi 5, bcm2712-rpi-5-b-base.dtsi:255/:261), which
/// probe acquires and, like upstream, never enables. 0 when the clock is absent;
/// the mirror then refuses the divider (`CecClockOutOfRange`). May sleep: call
/// before taking `hw_lock`.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; touches nothing but the published clk.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_cec_clk_rate(instance: u32) -> c_ulong {
    let clk = match crate::driver::HDMI_CEC_CLK.get(instance as usize) {
        Some(c) => c.load(Ordering::Acquire),
        None => return 0,
    };
    if clk.is_null() {
        return 0;
    }
    // SAFETY: a non-null pointer here is a live `struct clk *` owned by a
    // ForeignClk: the driver's field, or probe's local before the driver exists.
    // Every caller (the CEC callbacks and configure_mode's commit path) is
    // stopped before that owner drops:
    // - on unbind PinnedDrop runs `pigra_drm_hdmi_cec_shutdown` and clears the
    //   static before the fields drop;
    // - on a probe exit before `drm_dev_register`, `drm_dev` drops first: it is
    //   declared after every HDMI clock and not yet openable, so its drop is the
    //   last put, and its drmm release stops and unregisters the adapters while
    //   the clocks are still held;
    // - on a register failure, where an opener can defer that release, the
    //   error path runs `pigra_drm_hdmi_cec_shutdown` first, and the core's
    //   unplug refuses every later callback (drm_drv.c:1146).
    unsafe { pigra_foreign_clk_get_rate(clk) }
}

/// The CEC block of `vc4_hdmi_runtime_resume` (7.4 vc4_hdmi.c:3228-3236) via
/// `cec::resume_init`: logical address Unregistered, then the 40 kHz divider.
/// Its one caller is the runtime resume callback (`hdmi_pm.rs`), with the HDMI
/// device's `hw_lock` held. A bad `instance` or a null base is a logged errno; a
/// refused divider is a logged errno too (deviation DEV-47).
pub(crate) fn resume_init(instance: u32, cec_rate_hz: c_ulong) -> c_int {
    match cec_bank(instance, "resume_init") {
        Err(errno) => errno,
        Ok(bank) => match cec::resume_init(&bank, u64::from(cec_rate_hz)) {
            Ok(()) => 0,
            Err(e) => cec_fail(instance, "resume_init", e),
        },
    }
}

/// `vc4_hdmi_cec_update_clk_div` (vc4_hdmi.c:240-277) via
/// `cec::update_clk_div`. Call with `hw_lock` held.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; the bank comes from the module statics, and
/// a bad `instance` or a null base is an errno, never an access.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_cec_update_clk_div(instance: u32, cec_rate_hz: c_ulong) -> c_int {
    match cec_bank(instance, "update_clk_div") {
        Err(errno) => errno,
        Ok(bank) => match cec::update_clk_div(&bank, u64::from(cec_rate_hz)) {
            Ok(()) => 0,
            Err(e) => cec_fail(instance, "update_clk_div", e),
        },
    }
}

/// `vc4_hdmi_cec_enable` register sequence (vc4_hdmi.c:2729-2754) via
/// `cec::enable`. Call with `hw_lock` held.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; the bank comes from the module statics, and
/// a bad `instance` or a null base is an errno, never an access.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_cec_enable(instance: u32) -> c_int {
    match cec_bank(instance, "enable") {
        Err(errno) => errno,
        Ok(bank) => {
            cec::enable(&bank);
            0
        }
    }
}

/// `vc4_hdmi_cec_disable` register write (vc4_hdmi.c:2789-2790) via
/// `cec::disable`: TX and RX held in software reset. Call with `hw_lock`
/// held.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; the bank comes from the module statics, and
/// a bad `instance` or a null base is an errno, never an access.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_cec_disable(instance: u32) -> c_int {
    match cec_bank(instance, "disable") {
        Err(errno) => errno,
        Ok(bank) => {
            cec::disable(&bank);
            0
        }
    }
}

/// `vc4_hdmi_cec_adap_log_addr` register RMW (vc4_hdmi.c:2828-2830) via
/// `cec::set_log_addr`. Call with `hw_lock` held.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; the bank comes from the module statics, and
/// a bad `instance` or a null base is an errno, never an access.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_cec_log_addr(instance: u32, log_addr: u8) -> c_int {
    match cec_bank(instance, "log_addr") {
        Err(errno) => errno,
        Ok(bank) => {
            cec::set_log_addr(&bank, log_addr);
            0
        }
    }
}

/// Check a C `struct cec_msg.msg` buffer (`__u8 msg[CEC_MAX_MSG_SIZE]`,
/// include/uapi/linux/cec.h:14/:64) before it is used as the mirror's
/// `[u8; MAX_MSG_SIZE]`. `buf_len` is the C side's `sizeof(msg->msg)`: a mismatch
/// with `MAX_MSG_SIZE` (the same UAPI constant in pigra-regs) is refused.
fn msg_buf_len_ok(instance: u32, buf: *const u8, buf_len: usize) -> Result<(), c_int> {
    if buf.is_null() || buf_len != MAX_MSG_SIZE {
        pr_err!(
            "pigra-drm: CEC msg buffer on hdmi{} rejected (null={} len={} want {})\n",
            instance,
            buf.is_null(),
            buf_len,
            MAX_MSG_SIZE,
        );
        return Err(EINVAL.to_errno());
    }
    Ok(())
}

/// `vc4_hdmi_cec_adap_transmit` register sequence (vc4_hdmi.c:2852-2876)
/// via `cec::transmit`. `len > 16` is `-ENOMEM`, logged (:2852-2856). Call
/// with `hw_lock` held.
///
/// # Safety
///
/// `buf` must point to `buf_len` readable bytes for the duration of the
/// call (the caller passes `msg->msg` of the `struct cec_msg` the CEC core
/// handed to `.transmit`, drm_hdmi_cec_helper.c:41-47).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hdmi_cec_transmit(
    instance: u32,
    buf: *const u8,
    buf_len: usize,
    len: u32,
) -> c_int {
    if let Err(errno) = msg_buf_len_ok(instance, buf, buf_len) {
        return errno;
    }
    // SAFETY: non-null and exactly `MAX_MSG_SIZE` readable bytes (checked
    // above; caller contract); u8 has alignment 1; not retained.
    let msg: &[u8; MAX_MSG_SIZE] = unsafe { &*buf.cast::<[u8; MAX_MSG_SIZE]>() };
    match cec_bank(instance, "transmit") {
        Err(errno) => errno,
        Ok(bank) => match cec::transmit(&bank, msg, len as usize) {
            Ok(()) => 0,
            Err(e) => cec_fail(instance, "transmit", e),
        },
    }
}

/// `vc4_cec_irq_handler_rx_bare_locked` + `vc4_cec_read_msg`
/// (vc4_hdmi.c:2561-2585, :2624-2651) via `cec::irq_rx`: copies the message
/// into `buf`, stores its length (1..=16) in `*len_out`, pulses
/// `CLEAR_RECEIVE_OFF`, counts [`HDMI_CEC_RX`]. Returns 0 or a negative
/// errno (nothing read, `*len_out` untouched). Call with `hw_lock` held;
/// hard-IRQ safe (no sleep, no allocation).
///
/// # Safety
///
/// `buf` must point to `buf_len` writable bytes and `len_out` to a writable
/// `u32`, both valid for the call (the shim's per-instance `struct cec_msg`).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pigra_drm_hdmi_cec_irq_rx(
    instance: u32,
    buf: *mut u8,
    buf_len: usize,
    len_out: *mut u32,
) -> c_int {
    if let Err(errno) = msg_buf_len_ok(instance, buf, buf_len) {
        return errno;
    }
    if len_out.is_null() {
        pr_err!("pigra-drm: CEC irq_rx on hdmi{}: null len_out\n", instance);
        return EINVAL.to_errno();
    }
    let bank = match cec_bank(instance, "irq_rx") {
        Ok(b) => b,
        Err(errno) => return errno,
    };
    let rx = cec::irq_rx(&bank);
    // SAFETY: `buf` holds `MAX_MSG_SIZE` writable bytes and `len_out` is a
    // writable u32 (checked non-null above; caller contract); `rx.len` is
    // 1..=16 (a 4-bit count + 1, cec.rs `irq_rx`), so the cast is lossless.
    unsafe {
        core::ptr::copy_nonoverlapping(rx.msg.as_ptr(), buf, MAX_MSG_SIZE);
        *len_out = rx.len as u32;
    }
    if let Some(c) = HDMI_CEC_RX.get(instance as usize) {
        c.fetch_add(1, Ordering::Relaxed);
    }
    0
}

/// `vc4_cec_irq_handler_tx_bare_locked` (vc4_hdmi.c:2587-2610) via
/// `cec::irq_tx`: 1 = `CEC_TX_STATUS_OK`, 0 = NACK, negative = errno
/// (nothing read). Counts [`HDMI_CEC_TX_OK`] / [`HDMI_CEC_TX_NACK`]. Call
/// with `hw_lock` held; hard-IRQ safe.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; the bank comes from the module statics, and
/// a bad `instance` or a null base is an errno, never an access.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_cec_irq_tx(instance: u32) -> c_int {
    let bank = match cec_bank(instance, "irq_tx") {
        Ok(b) => b,
        Err(errno) => return errno,
    };
    let (counters, rc) = match cec::irq_tx(&bank) {
        CecTxStatus::Ok => (&HDMI_CEC_TX_OK, 1),
        CecTxStatus::Nack => (&HDMI_CEC_TX_NACK, 0),
    };
    if let Some(c) = counters.get(instance as usize) {
        c.fetch_add(1, Ordering::Relaxed);
    }
    rc
}
