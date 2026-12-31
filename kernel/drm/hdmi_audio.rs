// SPDX-License-Identifier: GPL-2.0

//! Register half of HDMI audio: C-callable functions over the
//! `pigra_hdmi::audio` mirror, for the `drm_connector_hdmi_audio_funcs` thunks
//! in `hdmi_audio_shim.c` (mirror of `vc4_hdmi_audio_{startup,prepare,
//! shutdown}`, vc4_hdmi.c:1991-2254), and the audio counters.
//!
//! The C thunks own `drm_dev_enter`, the per-connector mutex (upstream
//! `vc4_hdmi->mutex`), `can_stream` (`display_info.is_hdmi`,
//! vc4_hdmi.c:1969-1989) and the audio InfoFrame. This file owns every MAI, CRP
//! and CTS register access; the C side writes no register.
//!
//! Banks and clocks come from module statics that `driver.rs` sets at the end of
//! probe and clears in `PinnedDrop` before the banks unmap. A null pointer is
//! `-ENODEV` with a log line. Every mirror `Err` is logged and returned as
//! `-EINVAL`.

use core::ffi::c_int;
use core::sync::atomic::{AtomicU32, Ordering};

use kernel::error::code::{EINVAL, ENODEV};
use kernel::prelude::*;

use crate::mirror::pigra_hdmi;
use crate::mirror::pigra_hdmi::audio::{AudioPrepareParams, Vc6Gen};
use crate::mirror::pigra_hvs::Stepping;
use crate::mmio_adapter::RawPtrBank;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::hdmi::audio::mai_ctl;
use crate::pigra_regs::hdmi::{HD0_LAYOUT, HD1_LAYOUT, HdRegLayout};

unsafe extern "C" {
    /// `clk_get_rate` wrapper (of_node_shim.c); upstream reads the audio
    /// clock rate on every prepare (vc4_hdmi.c:1918).
    fn pigra_foreign_clk_get_rate(clk: *mut core::ffi::c_void) -> core::ffi::c_ulong;
}

/// Successful `prepare` calls per instance, one per stream start (hdmi-codec
/// calls `.prepare` from its DAI prepare, sound/soc/codecs/hdmi-codec.c:648).
/// Printed in `hdmi{0,1}_regs`.
pub(crate) static AUDIO_PREP: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Shutdowns that found an error bit in `HDMI_MAI_CTL`: `ERRORE` (underflow),
/// `ERRORF` (overflow) or `DLATE` (FIFO ran empty). All are write-1-to-clear
/// (vc4_regs.h:979-999), and `startup` and `prepare` clear them (Linux 7.4
/// vc4_hdmi.c:2015-2020, :2166-2171), so the read covers the stream since its
/// last prepare: an xrun that ALSA recovered from is not counted.
pub(crate) static MAI_ERR: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// `HDMI_MAI_CTL` as read at the last shutdown, before its writes: the bits
/// behind a `MAI_ERR` step.
pub(crate) static MAI_CTL_AT_SHUTDOWN: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// `MAI_CTL` bits that count as a stream error for [`MAI_ERR`].
const MAI_CTL_ERROR_BITS: u32 = mai_ctl::DLATE | mai_ctl::ERRORE | mai_ctl::ERRORF;

/// HD bank (MAI_CTL/THR/FMT/SMP), its per-instance layout, and the HDMI
/// core bank (MAI_CONFIG, CHANNEL_MAP, AUDIO_PACKET_CONFIG, CRP_CFG, CTS,
/// RAM_PACKET_CONFIG) of `instance`, from the module statics.
fn audio_banks(instance: u32) -> Result<(RawPtrBank, &'static HdRegLayout, RawPtrBank), c_int> {
    use crate::driver::{
        HDMI_CORE_BANK_BASE, HDMI_CORE_BANK_SIZE, HDMI_HD_BANK_BASE, HDMI_HD_BANK_SIZE,
    };

    let layout = match instance {
        0 => &HD0_LAYOUT,
        1 => &HD1_LAYOUT,
        _ => {
            pr_err!("pigra-drm: HDMI audio: bad instance={}\n", instance);
            return Err(EINVAL.to_errno());
        }
    };
    let inst = instance as usize;
    let hd_ptr = HDMI_HD_BANK_BASE[inst].load(Ordering::Acquire);
    let core_ptr = HDMI_CORE_BANK_BASE[inst].load(Ordering::Acquire);
    if hd_ptr.is_null() || core_ptr.is_null() {
        pr_err!("pigra-drm: HDMI{} audio: HD/core bank not mapped\n", instance);
        return Err(ENODEV.to_errno());
    }
    let hd = RawPtrBank::new(hd_ptr, HDMI_HD_BANK_SIZE[inst].load(Ordering::Acquire));
    let core = RawPtrBank::new(core_ptr, HDMI_CORE_BANK_SIZE[inst].load(Ordering::Acquire));
    Ok((hd, layout, core))
}

/// `vc4->gen` from the HVS stepping probe detected (`VC4_GEN_6_C` on C0,
/// `VC4_GEN_6_D` on D0, vc4_drv.h:88-89; vc4_hvs.c:2691-2695).
fn vc6_gen() -> Result<Vc6Gen, c_int> {
    match crate::plane_update::load_stepping() {
        Ok(Stepping::C0) => Ok(Vc6Gen::C),
        Ok(Stepping::D0) => Ok(Vc6Gen::D),
        Err(()) => {
            pr_err!("pigra-drm: HDMI audio: HVS stepping not detected\n");
            Err(EINVAL.to_errno())
        }
    }
}

/// Byte offset of `HDMI_MAI_DATA` in the "hd" region of `instance`
/// (vc4_hdmi_regs.h:442 / :542), for the DMA destination address the C
/// shim builds as upstream does (`iomem->start + mai_data->offset`,
/// vc4_hdmi.c:2379). `-EINVAL` for a bad instance.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; a bad `instance` is logged and refused
/// before any index. No bank or clock is touched.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_audio_mai_data_offset(instance: u32) -> c_int {
    let layout = match instance {
        0 => &HD0_LAYOUT,
        1 => &HD1_LAYOUT,
        _ => {
            pr_err!("pigra-drm: HDMI audio: bad instance={}\n", instance);
            return EINVAL.to_errno();
        }
    };
    match c_int::try_from(layout.mai_data) {
        Ok(offset) => offset,
        Err(_) => EINVAL.to_errno(),
    }
}

/// Register half of `vc4_hdmi_audio_startup` (vc4_hdmi.c:2015-2020) through
/// `pigra_hdmi::audio::startup`. Called by the C thunk under its mutex and
/// inside `drm_dev_enter`, after `can_stream`.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; a bad `instance` is logged and refused
/// before any index. The bank and clock statics are null-checked and stay valid
/// until `PinnedDrop` clears them, before their owners drop.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_audio_startup(instance: u32) -> c_int {
    match audio_banks(instance) {
        Ok((hd, layout, _)) => {
            pigra_hdmi::audio::startup(&hd, layout);
            0
        }
        Err(errno) => errno,
    }
}

/// Register half of `vc4_hdmi_audio_prepare` (vc4_hdmi.c:2129-2254, with
/// `vc4_hdmi_audio_set_mai_clock` :1906-1933 and `vc4_hdmi_set_n_cts`
/// :1935-1960) through `pigra_hdmi::audio::prepare`, which computes all ten
/// words before the first write. `sample_rate`, `channels`, `iec_status0`
/// are `params->sample_rate`, `->channels`, `->iec.status[0]`.
///
/// `acr_clock_khz` below is the TMDS character rate of the mode the enable path
/// last programmed (`mode_configure::HDMI_TMDS_CHAR_RATE`, a copy of
/// `drm_connector_state.hdmi.tmds_char_rate`), not upstream's pixel clock
/// (`saved_adjusted_mode.clock`, vc4_hdmi.c:1937, :1939): deviation DEV-38. The
/// copy is zeroed at probe, and 0 is refused, so nothing plays before this
/// bind's first modeset.
///
/// # Safety
///
/// FFI-safe: scalar arguments only; a bad `instance` is logged and refused
/// before any index. The bank and clock statics are null-checked and stay valid
/// until `PinnedDrop` clears them, before their owners drop.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_audio_prepare(
    instance: u32,
    sample_rate: u32,
    channels: u32,
    iec_status0: u8,
) -> c_int {
    let (hd, layout, core) = match audio_banks(instance) {
        Ok(banks) => banks,
        Err(errno) => return errno,
    };
    let vc6_gen = match vc6_gen() {
        Ok(g) => g,
        Err(errno) => return errno,
    };
    let inst = instance as usize;
    let clk = crate::driver::HDMI_AUDIO_CLK[inst].load(Ordering::Acquire);
    if clk.is_null() {
        pr_err!("pigra-drm: HDMI{} audio: audio clock not acquired\n", instance);
        return ENODEV.to_errno();
    }
    // SAFETY: non-null; the `struct clk *` stays valid until PinnedDrop clears
    // this static, before the owning ForeignClk drops.
    let audio_clock_hz = u64::from(unsafe { pigra_foreign_clk_get_rate(clk) });
    let tmds_char_rate_hz = crate::mode_configure::HDMI_TMDS_CHAR_RATE[inst].load(Ordering::Relaxed);
    let acr_clock_khz = match pigra_hdmi::audio::tmds_char_rate_khz(tmds_char_rate_hz) {
        Ok(khz) => khz,
        Err(e) => {
            // A sound server may open the card between a bind and the first
            // mode set. deviation DEV-48: refused, where vc4 starts with CTS 0.
            pr_verbose!(
                "pigra-drm: HDMI{} audio prepare: no usable TMDS rate ({} Hz): {:?}\n",
                instance,
                tmds_char_rate_hz,
                e,
            );
            return EINVAL.to_errno();
        }
    };
    let params = AudioPrepareParams {
        audio_clock_hz,
        sample_rate,
        channels,
        iec_status0,
        acr_clock_khz,
        vc6_gen,
    };
    match pigra_hdmi::audio::prepare(&hd, layout, &core, &params) {
        Ok(()) => {
            AUDIO_PREP[inst].fetch_add(1, Ordering::Relaxed);
            0
        }
        Err(e) => {
            pr_err!(
                "pigra-drm: HDMI{} audio prepare {:?} refused: {:?}\n",
                instance,
                params,
                e,
            );
            EINVAL.to_errno()
        }
    }
}

/// Register half of `vc4_hdmi_audio_shutdown` and `vc4_hdmi_audio_reset`
/// (vc4_hdmi.c:2071-2074, :2044-2052) through `pigra_hdmi::audio::shutdown`.
/// Reads `MAI_CTL` first, for [`MAI_ERR`] and [`MAI_CTL_AT_SHUTDOWN`]. The C
/// thunk holds `connector->hdmi.infoframes.lock` across this call, and the
/// audio slot stop changes `RAM_PACKET_CONFIG` under the HDMI device's
/// `hw_lock` (vc4_hdmi.c:622-624), the lock that the runtime callbacks take for
/// that register.
///
/// A failed audio InfoFrame stop is logged as upstream does; the MAI writes
/// still run (the mirror returns the error after them).
///
/// # Safety
///
/// FFI-safe: scalar arguments only; a bad `instance` is logged and refused
/// before any index. The bank and clock statics are null-checked and stay valid
/// until `PinnedDrop` clears them, before their owners drop.
#[unsafe(no_mangle)]
pub extern "C" fn pigra_drm_hdmi_audio_shutdown(instance: u32) -> c_int {
    let (hd, layout, core) = match audio_banks(instance) {
        Ok(banks) => banks,
        Err(errno) => return errno,
    };
    let inst = instance as usize;
    let ctl = hd.read32(layout.mai_ctl);
    MAI_CTL_AT_SHUTDOWN[inst].store(ctl, Ordering::Relaxed);
    if ctl & MAI_CTL_ERROR_BITS != 0 {
        MAI_ERR[inst].fetch_add(1, Ordering::Relaxed);
    }
    match pigra_hdmi::audio::shutdown(&hd, layout, &core, &crate::hdmi_pm::DevHwLock(instance)) {
        Ok(()) => 0,
        Err(e) => {
            pr_err!(
                "pigra-drm: HDMI{} failed to stop audio infoframe: {:?}\n",
                instance,
                e,
            );
            EINVAL.to_errno()
        }
    }
}
