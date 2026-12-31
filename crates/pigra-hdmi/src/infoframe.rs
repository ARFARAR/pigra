// SPDX-License-Identifier: GPL-2.0-only
//! Infoframe stop, write and clear.
//!
//! Mirrors:
//!   - `vc4_hdmi_stop_packet`      (vc4_hdmi.c:609–634)
//!   - `vc4_hdmi_clear_infoframe`  (vc4_hdmi.c:636–658)
//!   - `vc4_hdmi_write_infoframe`  (vc4_hdmi.c:660–740)
//!
//! Upstream holds `vc4_hdmi->hw_lock` over each `RAM_PACKET_CONFIG` read-modify-write and the slot
//! write (vc4_hdmi.c:622-625, :700-730), never over a `RAM_PACKET_STATUS` poll (:627-629,
//! :732-733). The same sections run here inside the caller's [`HwLock`], which is the HDMI
//! device's.
//!
//! The caller does `drm_dev_enter/exit`, the `drm_err` logs and the `WARN_ONCE` of
//! `write_infoframe` (vc4_hdmi.c:690-692): its condition is tested here at upstream's place and
//! calls the `on_ram_packets_disabled` hook, then the write goes on, as upstream's does.
//!
//! Banks (vc4_hdmi_regs.h):
//!   - `RAM_PACKET_CONFIG`, `RAM_PACKET_STATUS`: `VC4_HDMI_REG`, bank `hdmi_core`
//!   - `RAM_PACKET_START`: `VC5_RAM_REG`, bank `ram`

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::{
    core::{RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE, RAM_PACKET_SLOTS, RAM_PACKET_STATUS},
    ram::{INFOFRAME_TYPE_BASE, PACKET_SIZE, PACKET_STRIDE, RAM_PACKET_START},
};

use super::HdmiError;

/// A section upstream runs under `spin_lock_irqsave(&vc4_hdmi->hw_lock)`
/// (vc4_hdmi.c:622, :700): `locked` runs `f` with the lock held. `f` makes
/// MMIO accesses only, no poll, nothing that sleeps.
pub trait HwLock {
    fn locked<R>(&self, f: impl FnOnce() -> R) -> R;
}

/// No lock: host tests, and a caller that has nothing to serialise against.
pub struct Unlocked;

impl HwLock for Unlocked {
    fn locked<R>(&self, f: impl FnOnce() -> R) -> R {
        f()
    }
}

// The zero-padded staging buffer is one slot wide (vc4_hdmi.c:674), so every
// accepted payload fits it: `copy_from_slice` below cannot fail.
const _: () = assert!(PACKET_SIZE <= PACKET_STRIDE);

/// Validate `type_byte` and return its packet slot index `(type_byte - 0x80)`.
///
/// Per-packet bits in `RAM_PACKET_CONFIG` occupy bits 0–15; the master enable
/// is BIT(16) (vc4_regs.h:879). So `packet_id` must be in `[0, RAM_PACKET_SLOTS)`.
fn packet_id(type_byte: u8) -> Result<u32, HdmiError> {
    if type_byte < INFOFRAME_TYPE_BASE {
        return Err(HdmiError::InvalidInfoframeType { type_byte });
    }
    let id = (type_byte - INFOFRAME_TYPE_BASE) as u32;
    if id >= RAM_PACKET_SLOTS {
        return Err(HdmiError::InvalidInfoframeType { type_byte });
    }
    Ok(id)
}

/// Clear one packet-enable bit in `RAM_PACKET_CONFIG`, then optionally poll
/// `RAM_PACKET_STATUS` until the corresponding bit goes low.
///
/// Mirrors `vc4_hdmi_stop_packet` (vc4_hdmi.c:609–634).
///
/// # Arguments
/// - `hdmi_core` — HDMI core region bank (`VC4_HDMI_REG`).
/// - `lock` — `vc4_hdmi->hw_lock`, held over the RMW only (vc4_hdmi.c:622-625).
/// - `type_byte` — HDMI infoframe type byte (must be in `[0x80, 0x8f]`).
/// - `poll` — when `true`, poll `RAM_PACKET_STATUS` until the bit is clear.
/// - `wait` — upstream's `wait_for(cond, 100)` (vc4_hdmi.c:628), the caller's because this crate
///   has no clock: it calls the condition until that is true or the time is up and returns whether
///   it was true. Not called if `poll = false`.
pub fn stop_packet<C: MmioBank, L: HwLock>(
    hdmi_core: &C,
    lock: &L,
    type_byte: u8,
    poll: bool,
    wait: impl FnOnce(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), HdmiError> {
    let id = packet_id(type_byte)?;
    let bit = 1u32 << id;

    // RMW: clear the per-packet bit (vc4_hdmi.c:623–624), under hw_lock (:622, :625)
    lock.locked(|| {
        let cfg = hdmi_core.read32(RAM_PACKET_CONFIG);
        hdmi_core.write32(RAM_PACKET_CONFIG, cfg & !bit);
    });

    // wait_for(!(STATUS & BIT(packet_id)), 100) — vc4_hdmi.c:628–629
    if poll && !wait(&mut || hdmi_core.read32(RAM_PACKET_STATUS) & bit == 0) {
        return Err(HdmiError::TimeoutWaitingForPacketStop);
    }

    Ok(())
}

/// Write an infoframe payload into the packet RAM slot and enable it.
///
/// Mirrors `vc4_hdmi_write_infoframe` (vc4_hdmi.c:660–740).
///
/// A payload longer than `PACKET_SIZE` is refused before any register access (vc4_hdmi.c:683), and
/// every RAM write lands in `[slot_base, slot_base + PACKET_STRIDE)`: with `len <= 31` the chunk
/// index `i = 7k` has `k <= 4`, so iteration `k` writes words `2k` and `2k + 1` of the 9-word slot.
/// The only one that could reach word 9 is `2·4 + 1`, which the `packet_reg >= packet_reg_end`
/// break skips (:709-710). The zero-fill covers the untouched words below 9, so each of the 9 words
/// of the slot is written once, in order (test `every_len_writes_each_slot_word_once`).
///
/// # Arguments
/// - `hdmi_core` — HDMI core region bank (`VC4_HDMI_REG`).
/// - `ram` — RAM region bank (`VC5_RAM_REG`).
/// - `lock` — `vc4_hdmi->hw_lock`: held over the stop's RMW and over the slot
///   write + per-packet enable (vc4_hdmi.c:700-730), not over the polls.
/// - `type_byte` — HDMI infoframe type byte (must be in `[0x80, 0x8f]`).
/// - `payload` — infoframe bytes; must be `<= PACKET_SIZE` (31) bytes.
/// - `wait` — upstream's `wait_for(cond, 100)`, as in [`stop_packet`]; called for the packet stop
///   and for the packet start (vc4_hdmi.c:628, :732).
/// - `on_ram_packets_disabled` — upstream's `WARN_ONCE` (vc4_hdmi.c:690-692):
///   called once, before the stop, iff `RAM_PACKET_CONFIG` lacks
///   `VC4_HDMI_RAM_PACKET_ENABLE`. The caller owns the once-per-boot policy.
///
/// The register sequence does not depend on the master enable: with it clear, the same stop, slot
/// write, per-packet enable and start poll run as with it set, and the result is what the two
/// `RAM_PACKET_STATUS` polls report (upstream only warns, :690-692; test
/// `ram_off_warns_once_and_writes_the_same_sequence`).
pub fn write_infoframe<C: MmioBank, R: MmioBank, L: HwLock>(
    hdmi_core: &C,
    ram: &R,
    lock: &L,
    type_byte: u8,
    payload: &[u8],
    wait: impl Fn(&mut dyn FnMut() -> bool) -> bool,
    on_ram_packets_disabled: impl FnOnce(),
) -> Result<(), HdmiError> {
    let id = packet_id(type_byte)?;
    let bit = 1u32 << id;

    // Validate payload length (vc4_hdmi.c:683–686)
    if payload.len() > PACKET_SIZE {
        return Err(HdmiError::InfoframeTooLong {
            len: payload.len(),
            max: PACKET_SIZE,
        });
    }

    // WARN_ONCE predicate, then carry on (vc4_hdmi.c:690-692).
    if hdmi_core.read32(RAM_PACKET_CONFIG) & RAM_PACKET_CONFIG_ENABLE == 0 {
        on_ram_packets_disabled();
    }

    // Stop the packet first (vc4_hdmi.c:694)
    stop_packet(hdmi_core, lock, type_byte, true, &wait)?;

    // Copy payload into a zero-initialised one-slot buffer (vc4_hdmi.c:674,
    // :688). The highest byte read is buffer[30] (w0 of i = 28; w1 of i = 28
    // is skipped by the break), so PACKET_STRIDE = 36 bytes cover every read.
    let mut buffer = [0u8; PACKET_STRIDE];
    buffer[..payload.len()].copy_from_slice(payload);

    // Compute the starting RAM offset for this packet slot (vc4_hdmi.c:669–671).
    let packet_reg_start = RAM_PACKET_START + PACKET_STRIDE * id as usize;
    let packet_reg_end = RAM_PACKET_START + PACKET_STRIDE * (id as usize + 1);
    let mut packet_reg = packet_reg_start;

    // The slot write and the per-packet enable under hw_lock
    // (vc4_hdmi.c:700, :730).
    lock.locked(|| {
        // Write 7-bytes-per-chunk using the two-write layout (vc4_hdmi.c:702–718):
        //   write0: b[i+0] | b[i+1]<<8  | b[i+2]<<16
        //   write1: b[i+3] | b[i+4]<<8  | b[i+5]<<16 | b[i+6]<<24
        // Loop bound mirrors C: `for(i=0; i<len; i+=7)` (vc4_hdmi.c:702).
        // For len ∈ [29, 31] the i = 28 chunk's write0 fills the slot's last word
        // and the break (vc4_hdmi.c:709-710) drops its write1.
        let mut i = 0usize;
        while i < payload.len() {
            let w0 =
                (buffer[i] as u32) | ((buffer[i + 1] as u32) << 8) | ((buffer[i + 2] as u32) << 16);
            ram.write32(packet_reg, w0);
            packet_reg += 4;

            if packet_reg >= packet_reg_end {
                break;
            }

            let w1 = (buffer[i + 3] as u32)
                | ((buffer[i + 4] as u32) << 8)
                | ((buffer[i + 5] as u32) << 16)
                | ((buffer[i + 6] as u32) << 24);
            ram.write32(packet_reg, w1);
            packet_reg += 4;

            i += 7;
        }

        // Zero-fill the rest of the slot (vc4_hdmi.c:724–725). PACKET_STRIDE is not a multiple of
        // 7, so the 7-byte loop can end before packet_reg_end.
        while packet_reg < packet_reg_end {
            ram.write32(packet_reg, 0);
            packet_reg += 4;
        }

        // Re-enable the per-packet bit in CONFIG (vc4_hdmi.c:727–728)
        let cfg = hdmi_core.read32(RAM_PACKET_CONFIG);
        hdmi_core.write32(RAM_PACKET_CONFIG, cfg | bit);
    });

    // Wait until the STATUS bit is set (vc4_hdmi.c:732–733)
    if wait(&mut || hdmi_core.read32(RAM_PACKET_STATUS) & bit != 0) {
        Ok(())
    } else {
        Err(HdmiError::TimeoutWaitingForPacketStart)
    }
}

/// Disable one infoframe packet slot.
///
/// Mirrors `vc4_hdmi_clear_infoframe` (vc4_hdmi.c:636–658): `stop_packet` with `poll = true`.
/// Upstream's `WARN_ONCE` for a disabled packet RAM (:647–649) is not here.
///
/// # Arguments
/// - `hdmi_core` — HDMI core region bank (`VC4_HDMI_REG`).
/// - `lock` — `vc4_hdmi->hw_lock`, for the stop's RMW.
/// - `type_byte` — HDMI infoframe type byte (must be in `[0x80, 0x8f]`).
/// - `wait` — as in [`stop_packet`].
pub fn clear_infoframe<C: MmioBank, L: HwLock>(
    hdmi_core: &C,
    lock: &L,
    type_byte: u8,
    wait: impl FnOnce(&mut dyn FnMut() -> bool) -> bool,
) -> Result<(), HdmiError> {
    stop_packet(hdmi_core, lock, type_byte, true, wait)
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use crate::{
        HdmiError,
        infoframe::{Unlocked, clear_infoframe, stop_packet, write_infoframe},
    };
    use pigra_regs::hdmi::{
        core::{RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE, RAM_PACKET_STATUS},
        ram::{PACKET_SIZE, PACKET_STRIDE, RAM_PACKET_START},
    };
    extern crate std;
    use pigra_test_bank::{RecordingBank, StatefulBank};
    use std::collections::HashMap;

    /// A `wait` that tests the condition at most `n` times.
    fn reads(n: u32) -> impl Fn(&mut dyn FnMut() -> bool) -> bool {
        move |cond| (0..n).any(|_| cond())
    }

    // ── type_byte validation ──────────────────────────────────────────────────

    #[test]
    fn type_byte_below_0x80_is_invalid() {
        let core = RecordingBank::new();
        let result = stop_packet(&core, &Unlocked, 0x7f, false, reads(1));
        assert_eq!(
            result,
            Err(HdmiError::InvalidInfoframeType { type_byte: 0x7f })
        );
    }

    #[test]
    fn type_byte_0x80_is_valid_id0() {
        // id = 0, bit = 1; the CONFIG read returns 0, so the write is 0 & !1 = 0.
        let core = RecordingBank::new();
        let result = stop_packet(&core, &Unlocked, 0x80, false, reads(1));
        assert!(result.is_ok());
        let writes = core.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].0, RAM_PACKET_CONFIG);
        assert_eq!(writes[0].1, 0); // 0 & !BIT(0)
    }

    #[test]
    fn type_byte_0x8f_is_valid_id15() {
        let core = RecordingBank::new();
        let result = stop_packet(&core, &Unlocked, 0x8f, false, reads(1));
        assert!(result.is_ok());
    }

    #[test]
    fn type_byte_0x90_is_invalid_id16() {
        let core = RecordingBank::new();
        let result = stop_packet(&core, &Unlocked, 0x90, false, reads(1));
        assert_eq!(
            result,
            Err(HdmiError::InvalidInfoframeType { type_byte: 0x90 })
        );
    }

    #[test]
    fn type_byte_0xff_is_invalid() {
        let core = RecordingBank::new();
        let result = stop_packet(&core, &Unlocked, 0xff, false, reads(1));
        assert_eq!(
            result,
            Err(HdmiError::InvalidInfoframeType { type_byte: 0xff })
        );
    }

    // ── stop_packet without poll ──────────────────────────────────────────────

    #[test]
    fn stop_packet_no_poll_writes_config_only() {
        // CONFIG read = 0, poll=false: exactly one write, no STATUS reads
        let core = RecordingBank::new();
        stop_packet(&core, &Unlocked, 0x82, false, reads(100)).unwrap();
        let writes = core.writes.borrow();
        assert_eq!(writes.len(), 1, "exactly one write to CONFIG");
        assert_eq!(writes[0].0, RAM_PACKET_CONFIG);
        // bit for id=2 is BIT(2)=4; 0 & !4 = 0
        assert_eq!(writes[0].1, 0);
    }

    #[test]
    fn stop_packet_no_poll_clears_correct_bit() {
        // Start with all bits set
        let mut init = HashMap::new();
        init.insert(RAM_PACKET_CONFIG, 0xffff_ffff);
        let core = StatefulBank::new(init, |_, _, cur, _| cur);
        stop_packet(&core, &Unlocked, 0x82, false, reads(1)).unwrap();
        // id=2, bit=4; 0xffff_ffff & !4 = 0xffff_fffb
        let writes = core.writes.borrow();
        assert_eq!(writes[0].1, 0xffff_fffb);
    }

    // ── stop_packet with poll ─────────────────────────────────────────────────

    #[test]
    fn stop_packet_with_poll_status_clear_immediately() {
        // STATUS reads as 0 immediately: success after 1 read
        let core = RecordingBank::new(); // reads always 0
        stop_packet(&core, &Unlocked, 0x82, true, reads(10)).unwrap();
        // One write to CONFIG; STATUS is 0 on first read
        let writes = core.writes.borrow();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].0, RAM_PACKET_CONFIG);
    }

    #[test]
    fn stop_packet_with_poll_status_clears_after_n_reads() {
        // STATUS returns BIT(2) for first 3 reads, then 0
        let bit: u32 = 1 << 2; // id=2 for type_byte=0x82
        let core = StatefulBank::new(HashMap::new(), move |_, offset, _cur, idx| {
            if offset == RAM_PACKET_STATUS && idx < 3 {
                bit
            } else {
                0
            }
        });
        stop_packet(&core, &Unlocked, 0x82, true, reads(10)).unwrap();
        // Should succeed after 4th read (idx=3 returns 0 for STATUS)
    }

    #[test]
    fn stop_packet_with_poll_timeout() {
        // STATUS always has BIT(2) set: timeout
        let bit: u32 = 1 << 2;
        let core = StatefulBank::new(HashMap::new(), move |_, _, _cur, _| bit);
        let result = stop_packet(&core, &Unlocked, 0x82, true, reads(5));
        assert_eq!(result, Err(HdmiError::TimeoutWaitingForPacketStop));
    }

    // ── payload-too-long ──────────────────────────────────────────────────────

    #[test]
    fn write_infoframe_payload_too_long() {
        let core = RecordingBank::new();
        let ram = RecordingBank::new();
        let payload = [0u8; PACKET_SIZE + 1];
        let result = write_infoframe(&core, &ram, &Unlocked, 0x82, &payload, reads(10), || {});
        assert_eq!(
            result,
            Err(HdmiError::InfoframeTooLong {
                len: PACKET_SIZE + 1,
                max: PACKET_SIZE,
            })
        );
    }

    // ── packet RAM off: WARN_ONCE predicate, then the same writes ────────────

    /// `echo_core` with the master enable CLEAR: `RAM_PACKET_CONFIG` starts
    /// at 0 (after `vc4_hdmi_runtime_suspend`, vc4_hdmi.c:3184) and
    /// `RAM_PACKET_STATUS` follows the per-packet bit of `RAM_PACKET_CONFIG`.
    fn echo_core_ram_off(bit: u32) -> StatefulBank {
        StatefulBank::new(HashMap::new(), move |state, offset, cur, _| {
            if offset == RAM_PACKET_STATUS {
                *state.get(&RAM_PACKET_CONFIG).unwrap_or(&0) & bit
            } else {
                cur
            }
        })
    }

    /// Upstream only `WARN_ONCE`s when the master enable is clear (vc4_hdmi.c:690-692) and then
    /// runs :694-733 unchanged. With the engine off, the hook fires exactly once, the RAM slot
    /// receives the same 9 words as with the engine on, `RAM_PACKET_CONFIG` receives the same stop
    /// (`& ~BIT(id)`) and enable (`| BIT(id)`) writes, computed from the value read, and the result
    /// is what `RAM_PACKET_STATUS` reports.
    #[test]
    fn ram_off_warns_once_and_writes_the_same_sequence() {
        let id = 4u32; // 0x84 = AUDIO
        let bit = 1u32 << id;
        let payload: [u8; 13] = core::array::from_fn(|k| k as u8 + 1);

        let warned = std::cell::Cell::new(0u32);
        let core_off = echo_core_ram_off(bit);
        let ram_off = RecordingBank::new();
        let r_off = write_infoframe(
            &core_off,
            &ram_off,
            &Unlocked,
            0x84,
            &payload,
            reads(10),
            || warned.set(warned.get() + 1),
        );
        assert_eq!(r_off, Ok(()));
        assert_eq!(warned.get(), 1);
        // stop: 0 & !bit = 0 (vc4_hdmi.c:623-624); enable: 0 | bit (:727-728).
        assert_eq!(
            *core_off.writes.borrow(),
            std::vec![(RAM_PACKET_CONFIG, 0), (RAM_PACKET_CONFIG, bit)]
        );

        let on_warned = std::cell::Cell::new(0u32);
        let core_on = echo_core(bit);
        let ram_on = RecordingBank::new();
        let r_on = write_infoframe(
            &core_on,
            &ram_on,
            &Unlocked,
            0x84,
            &payload,
            reads(10),
            || on_warned.set(on_warned.get() + 1),
        );
        assert_eq!(r_on, Ok(()));
        assert_eq!(on_warned.get(), 0);
        assert_eq!(*ram_off.writes.borrow(), *ram_on.writes.borrow());
        assert_eq!(ram_off.writes.borrow().len(), PACKET_STRIDE / 4);
    }

    /// Engine off and `RAM_PACKET_STATUS` never rises: the write still runs
    /// to the start wait and fails there with upstream's error (-ETIMEDOUT,
    /// vc4_hdmi.c:732-735), not with a RAM-off refusal before any write.
    #[test]
    fn ram_off_with_dead_status_times_out_on_start_after_writing() {
        let warned = std::cell::Cell::new(false);
        let core = StatefulBank::new(HashMap::new(), |_, _, cur, _| cur);
        let ram = RecordingBank::new();
        let result = write_infoframe(&core, &ram, &Unlocked, 0x84, &[0u8; 4], reads(3), || {
            warned.set(true)
        });
        assert_eq!(result, Err(HdmiError::TimeoutWaitingForPacketStart));
        assert!(warned.get());
        assert_eq!(ram.writes.borrow().len(), PACKET_STRIDE / 4);
    }

    /// `len > VC4_HDMI_PACKET_SIZE` returns before the WARN_ONCE read
    /// (vc4_hdmi.c:683-685 precede :690): the hook never fires.
    #[test]
    fn too_long_payload_never_reaches_the_ram_off_hook() {
        let core = RecordingBank::new(); // RAM_PACKET_CONFIG reads 0
        let ram = RecordingBank::new();
        let payload = [0u8; PACKET_SIZE + 1];
        let result = write_infoframe(&core, &ram, &Unlocked, 0x84, &payload, reads(10), || {
            panic!("hook must not run")
        });
        assert!(matches!(result, Err(HdmiError::InfoframeTooLong { .. })));
    }

    #[test]
    fn write_infoframe_ram_packets_enabled_proceeds() {
        // RAM_PACKET_CONFIG has ENABLE set, and RAM_PACKET_STATUS follows its per-packet bit: 0
        // after the stop, set after the enable.
        let id = 2u32; // type_byte = 0x82
        let bit = 1u32 << id;
        let re_enabled = std::sync::atomic::AtomicBool::new(false);
        // RAM_PACKET_STATUS reads the packet's bit of RAM_PACKET_CONFIG.
        let mut init = HashMap::new();
        init.insert(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE | bit);
        let _ = re_enabled;
        let core = StatefulBank::new(init.clone(), move |state, offset, cur, _idx| {
            if offset == RAM_PACKET_STATUS {
                // As the packet engine does.
                *state.get(&RAM_PACKET_CONFIG).unwrap_or(&0) & bit
            } else {
                cur
            }
        });
        let ram = RecordingBank::new();
        let result = write_infoframe(
            &core,
            &ram,
            &Unlocked,
            0x82,
            &[1u8, 2, 3, 4, 5, 6, 7],
            reads(10),
            || {},
        );
        assert!(result.is_ok(), "expected ok, got {:?}", result);
    }

    // ── golden write trace for AVI infoframe ────────────────────────────────

    #[test]
    // reason: golden table keeps the zero byte lane (`0x00 << 24`) and the
    // `slot_base + 0` row so every word/offset reads like vc4_hdmi.c:702-725.
    #[allow(clippy::identity_op)]
    fn write_infoframe_golden_trace_13_bytes() {
        // AVI infoframe type = 0x82, id=2, PACKET_STRIDE=0x24=36 bytes.
        // Payload: 13 bytes: 2 full 7-byte chunks (i=0 and i=7), then 5
        // zero-fill writes covering offsets +16..+32. vc4_hdmi.c:702–725.
        let id = 2usize;
        let bit = 1u32 << id;
        let mut init = HashMap::new();
        init.insert(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE | bit);

        let core = StatefulBank::new(init, move |state, offset, cur, _| {
            if offset == RAM_PACKET_STATUS {
                *state.get(&RAM_PACKET_CONFIG).unwrap_or(&0) & bit
            } else {
                cur
            }
        });

        let ram_bank = RecordingBank::new();

        let payload: [u8; 13] = [
            0x82, 0x02, 0x0d, 0xaa, 0xbb, 0xcc, 0xdd, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
        ];
        write_infoframe(
            &core,
            &ram_bank,
            &Unlocked,
            0x82,
            &payload,
            reads(10),
            || {},
        )
        .unwrap();

        // Verify RAM writes: slot starts at RAM_PACKET_START + PACKET_STRIDE * 2
        let slot_base = RAM_PACKET_START + PACKET_STRIDE * id;
        let writes = ram_bank.writes.borrow();

        // Iter i=0, vc4_hdmi.c:703-716
        let w0_iter0 = 0x82u32 | (0x02u32 << 8) | (0x0du32 << 16); // 0x000d_0282
        let w1_iter0 = 0xaau32 | (0xbbu32 << 8) | (0xccu32 << 16) | (0xddu32 << 24);
        // Iter i=7, vc4_hdmi.c:703-716
        let w0_iter7 = 0x11u32 | (0x22u32 << 8) | (0x33u32 << 16); // 0x0033_2211
        let w1_iter7 = 0x44u32 | (0x55u32 << 8) | (0x66u32 << 16) | (0x00u32 << 24); // buf[13]=0

        let expected: std::vec::Vec<(usize, u32)> = std::vec![
            (slot_base + 0, w0_iter0),  // vc4_hdmi.c:706
            (slot_base + 4, w1_iter0),  // vc4_hdmi.c:716
            (slot_base + 8, w0_iter7),  // vc4_hdmi.c:706
            (slot_base + 12, w1_iter7), // vc4_hdmi.c:716
            (slot_base + 16, 0),        // trailing zero-fill, vc4_hdmi.c:724-725
            (slot_base + 20, 0),        // trailing zero-fill, vc4_hdmi.c:724-725
            (slot_base + 24, 0),        // trailing zero-fill, vc4_hdmi.c:724-725
            (slot_base + 28, 0),        // trailing zero-fill, vc4_hdmi.c:724-725
            (slot_base + 32, 0),        // trailing zero-fill, vc4_hdmi.c:724-725
        ];
        // 9 RAM writes: packet_reg ends at slot_base+36 = packet_reg_end.
        assert_eq!(*writes, expected);
    }

    #[test]
    fn write_infoframe_len_7_exactly_one_chunk() {
        // Single full 7-byte chunk (len=7): loop fires once at i=0, then
        // 7 trailing zero-fill writes cover offsets +8..+32.
        // Total: 9 RAM writes. vc4_hdmi.c:702–725.
        let id = 1usize; // type_byte = 0x81
        let bit = 1u32 << id;
        let mut init = HashMap::new();
        init.insert(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE | bit);

        let core = StatefulBank::new(init, move |state, offset, cur, _| {
            if offset == RAM_PACKET_STATUS {
                *state.get(&RAM_PACKET_CONFIG).unwrap_or(&0) & bit
            } else {
                cur
            }
        });
        let ram_bank = RecordingBank::new();
        let payload = [0x11u8, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
        write_infoframe(
            &core,
            &ram_bank,
            &Unlocked,
            0x81,
            &payload,
            reads(10),
            || {},
        )
        .unwrap();

        let writes = ram_bank.writes.borrow();
        // 2 data writes (i=0) + 7 zero-fill writes at +8..+32 = 9 total.
        assert_eq!(writes.len(), 9, "2 data + 7 zero-fill = 9 RAM writes");

        let slot_base = RAM_PACKET_START + PACKET_STRIDE * id;
        // Iter i=0, vc4_hdmi.c:706, :716
        let w0 = 0x11u32 | (0x22u32 << 8) | (0x33u32 << 16);
        let w1 = 0x44u32 | (0x55u32 << 8) | (0x66u32 << 16) | (0x77u32 << 24);
        assert_eq!(writes[0], (slot_base, w0)); // vc4_hdmi.c:706
        assert_eq!(writes[1], (slot_base + 4, w1)); // vc4_hdmi.c:716
        // Trailing zero-fill: 7 writes at +8..+32 (vc4_hdmi.c:724-725).
        for k in 0..7usize {
            assert_eq!(
                writes[2 + k],
                (slot_base + 8 + k * 4, 0),
                "zero-fill write {}",
                k
            );
        }
    }

    /// StatefulBank whose `RAM_PACKET_STATUS` follows `RAM_PACKET_CONFIG`, so
    /// both the stop and the start wait of `write_infoframe` succeed.
    fn echo_core(bit: u32) -> StatefulBank {
        let mut init = HashMap::new();
        init.insert(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE | bit);
        StatefulBank::new(init, move |state, offset, cur, _| {
            if offset == RAM_PACKET_STATUS {
                *state.get(&RAM_PACKET_CONFIG).unwrap_or(&0) & bit
            } else {
                cur
            }
        })
    }

    /// len = 31 is the largest accepted payload (vc4_hdmi.c:683). The i = 28 chunk writes only its
    /// first word (bytes 28..30) into the slot's ninth word, the break (:709-710) drops its second
    /// word, and the zero-fill loop has nothing left. Exactly 9 writes, none past `slot_base + 32`.
    #[test]
    fn len_31_fills_slot_exactly_without_overflow() {
        let id = 0usize;
        let core = echo_core(1 << id);
        let ram_bank = RecordingBank::new();
        let payload: [u8; 31] = core::array::from_fn(|k| k as u8 + 1);
        write_infoframe(
            &core,
            &ram_bank,
            &Unlocked,
            0x80,
            &payload,
            reads(10),
            || {},
        )
        .unwrap();

        let b = |k: usize| u32::from(payload[k]);
        let slot_base = RAM_PACKET_START + PACKET_STRIDE * id;
        let mut expected = std::vec::Vec::new();
        for k in 0..4usize {
            let i = 7 * k;
            // vc4_hdmi.c:703-706
            expected.push((slot_base + 8 * k, b(i) | b(i + 1) << 8 | b(i + 2) << 16));
            // vc4_hdmi.c:712-716
            expected.push((
                slot_base + 8 * k + 4,
                b(i + 3) | b(i + 4) << 8 | b(i + 5) << 16 | b(i + 6) << 24,
            ));
        }
        // i = 28: write0 only (vc4_hdmi.c:703-706), then break (:709-710).
        expected.push((slot_base + 32, b(28) | b(29) << 8 | b(30) << 16));
        assert_eq!(*ram_bank.writes.borrow(), expected);
    }

    /// A full 36-byte slot is refused (`len > VC4_HDMI_PACKET_SIZE`, vc4_hdmi.c:683-685) before any
    /// register access: its sixth chunk would write into the next slot.
    #[test]
    fn len_36_is_refused_before_any_access() {
        let core = RecordingBank::new();
        let ram_bank = RecordingBank::new();
        let payload = [0xabu8; PACKET_STRIDE];
        let result = write_infoframe(
            &core,
            &ram_bank,
            &Unlocked,
            0x80,
            &payload,
            reads(10),
            || {},
        );
        assert_eq!(
            result,
            Err(HdmiError::InfoframeTooLong {
                len: PACKET_STRIDE,
                max: PACKET_SIZE,
            })
        );
        assert!(core.writes.borrow().is_empty());
        assert!(ram_bank.writes.borrow().is_empty());
    }

    /// Slot-bound invariant over every length 0..=42 and every slot 0..=15:
    /// accepted lengths (≤ 31) write the 9 words of their own slot exactly
    /// once, in address order; longer ones write no RAM at all.
    #[test]
    fn every_len_writes_each_slot_word_once() {
        for id in 0..16usize {
            let slot_base = RAM_PACKET_START + PACKET_STRIDE * id;
            let slot_words: std::vec::Vec<usize> =
                (slot_base..slot_base + PACKET_STRIDE).step_by(4).collect();
            for len in 0..=PACKET_SIZE + 11 {
                let core = echo_core(1 << id);
                let ram_bank = RecordingBank::new();
                let payload = std::vec![0x5au8; len];
                let result = write_infoframe(
                    &core,
                    &ram_bank,
                    &Unlocked,
                    0x80 + id as u8,
                    &payload,
                    reads(10),
                    || {},
                );
                let addrs: std::vec::Vec<usize> =
                    ram_bank.writes.borrow().iter().map(|w| w.0).collect();
                if len <= PACKET_SIZE {
                    assert!(result.is_ok(), "id {id} len {len}: {result:?}");
                    assert_eq!(addrs, slot_words, "id {id} len {len}");
                } else {
                    assert!(
                        matches!(result, Err(HdmiError::InfoframeTooLong { .. })),
                        "id {id} len {len}"
                    );
                    assert!(addrs.is_empty(), "id {id} len {len}");
                }
            }
        }
    }

    // ── timeout waiting for packet start ─────────────────────────────────────

    #[test]
    fn write_infoframe_timeout_waiting_for_packet_start() {
        // ENABLE is set, stop succeeds (STATUS=0), but start poll never sees bit
        let mut init = HashMap::new();
        init.insert(RAM_PACKET_CONFIG, RAM_PACKET_CONFIG_ENABLE);

        // STATUS always 0: the start poll times out
        let core = StatefulBank::new(init, move |_, _, cur, _| cur);
        let ram_bank = RecordingBank::new();
        let result = write_infoframe(
            &core,
            &ram_bank,
            &Unlocked,
            0x80,
            &[1, 2, 3],
            reads(3),
            || {},
        );
        assert_eq!(result, Err(HdmiError::TimeoutWaitingForPacketStart));
    }

    // ── clear_infoframe identical trace to stop_packet(poll=true) ────────────

    #[test]
    fn clear_infoframe_matches_stop_packet_with_poll() {
        // clear_infoframe(type=0x82) gives the same write
        // trace as stop_packet(type=0x82, poll=true).
        let core_a = RecordingBank::new();
        let core_b = RecordingBank::new();

        let _ = clear_infoframe(&core_a, &Unlocked, 0x82, reads(10));
        let _ = stop_packet(&core_b, &Unlocked, 0x82, true, reads(10));

        assert_eq!(*core_a.writes.borrow(), *core_b.writes.borrow());
    }

    #[test]
    fn clear_infoframe_invalid_type_returns_err() {
        let core = RecordingBank::new();
        let result = clear_infoframe(&core, &Unlocked, 0x7f, reads(10));
        assert_eq!(
            result,
            Err(HdmiError::InvalidInfoframeType { type_byte: 0x7f })
        );
    }

    // ── hw_lock sections ─────────────────────────────

    /// Every `RAM_PACKET_CONFIG` access and every slot write runs inside the caller's lock, every
    /// `RAM_PACKET_STATUS` poll outside it, as upstream's sections do (vc4_hdmi.c:622-625 and
    /// :700-730 locked, :627-629 and :732-733 not): two sections per write (the stop's RMW, then
    /// the slot and the enable), one per stop.
    #[test]
    fn hw_lock_holds_the_rmw_and_the_slot_never_a_poll() {
        use crate::pigra_asm::MmioBank;
        use std::cell::{Cell, RefCell};

        struct FlagLock<'a>(&'a Cell<bool>, &'a Cell<u32>);
        impl super::super::HwLock for FlagLock<'_> {
            fn locked<R>(&self, f: impl FnOnce() -> R) -> R {
                assert!(!self.0.get(), "nested section");
                self.0.set(true);
                self.1.set(self.1.get() + 1);
                let r = f();
                self.0.set(false);
                r
            }
        }
        // STATUS follows CONFIG's per-packet bits, as the packet engine does;
        // every access is recorded with whether the lock was held.
        struct LogBank<'a> {
            inside: &'a Cell<bool>,
            cfg: Cell<u32>,
            log: RefCell<std::vec::Vec<(usize, bool)>>,
        }
        impl MmioBank for LogBank<'_> {
            fn read32(&self, offset: usize) -> u32 {
                self.log.borrow_mut().push((offset, self.inside.get()));
                if offset == RAM_PACKET_STATUS {
                    self.cfg.get() & !RAM_PACKET_CONFIG_ENABLE
                } else {
                    self.cfg.get()
                }
            }
            fn write32(&self, offset: usize, val: u32) {
                self.log.borrow_mut().push((offset, self.inside.get()));
                if offset == RAM_PACKET_CONFIG {
                    self.cfg.set(val);
                }
            }
        }
        let bank = |inside| LogBank {
            inside,
            cfg: Cell::new(RAM_PACKET_CONFIG_ENABLE | (1 << 2)),
            log: RefCell::new(std::vec::Vec::new()),
        };

        let inside = Cell::new(false);
        let sections = Cell::new(0);
        let lock = FlagLock(&inside, &sections);
        let core = bank(&inside);
        stop_packet(&core, &lock, 0x82, true, reads(10)).unwrap();
        assert_eq!(sections.get(), 1);
        for &(off, locked) in core.log.borrow().iter() {
            assert_eq!(locked, off == RAM_PACKET_CONFIG, "stop: offset {:#x}", off);
        }

        sections.set(0);
        let core = bank(&inside);
        let ram = bank(&inside);
        write_infoframe(&core, &ram, &lock, 0x82, &[1, 2, 3], reads(10), || {}).unwrap();
        assert_eq!(sections.get(), 2);
        // The WARN_ONCE predicate read (vc4_hdmi.c:690) is upstream's, unlocked.
        let log = core.log.borrow();
        assert_eq!(log[0], (RAM_PACKET_CONFIG, false));
        for &(off, locked) in log.iter().skip(1) {
            assert_eq!(locked, off == RAM_PACKET_CONFIG, "write: offset {:#x}", off);
        }
        assert!(log.iter().any(|&(off, _)| off == RAM_PACKET_STATUS));
        assert!(!ram.log.borrow().is_empty());
        assert!(ram.log.borrow().iter().all(|&(_, locked)| locked));
    }
}
