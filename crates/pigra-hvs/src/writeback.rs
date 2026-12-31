// SPDX-License-Identifier: GPL-2.0-only
//! HVS writeback: arms and aborts the transposer (MOP and MOPLET). Mirrors the BCM2712
//! (`bcm2712_mop_data` / `bcm2712_moplet_data`) arms of `vc4_txp_connector_atomic_commit`
//! (vc4_txp.c:299-378) and `vc4_txp_encoder_disable` (:422-448). Register operations over
//! `pigra_asm::MmioBank` only: the job queue, the framebuffer, the DRM device references and the
//! interrupt belong to the kernel module.
//!
//! Not mirrored:
//! - `TXP_POWERDOWN` on abort: upstream writes it only for `vc4->gen < VC4_GEN_6_C`
//!   (vc4_txp.c:444-445).
//! - `bcm2835_txp_data`, which is not BCM2712.

use super::error::WritebackError;
use crate::pigra_asm::MmioBank;
use crate::pigra_regs::mop::{
    MopVariant, TXP_ABORT, TXP_ALPHA_ENABLE, TXP_ALPHA_INVERT, TXP_BUSY, TXP_BYTE_ENABLE_MASK,
    TXP_BYTE_ENABLE_NORMAL, TXP_BYTE_ENABLE_SHIFT, TXP_DIM, TXP_DST_CTRL, TXP_DST_PITCH,
    TXP_DST_PTR, TXP_EI, TXP_FORMAT_MASK, TXP_FORMAT_SHIFT, TXP_GO, TXP_PROGRESS, TXP_TRANSPOSE,
    TxpFormat, pack_dim, set_field,
};

// ---------------------------------------------------------------------------
// Alignment constants (vc4_txp.c:290-292)
// ---------------------------------------------------------------------------

/// Byte-alignment required of the destination pitch (`GENMASK(3, 0)` in
/// upstream `atomic_check`). Every pitch value written to `TXP_DST_PITCH`
/// must be a multiple of this.
const PITCH_ALIGN_BYTES: u32 = 16;

/// Low-32-bit mask used to split a 40-bit destination address.
const ADDR_LOW32_MASK: u64 = 0xffff_ffff;

/// High-address byte-mask (vc4_txp.c:358 `upper_32_bits(addr) & 0xff`).
const ADDR_HIGH_BYTE_MASK: u64 = 0xff;

/// Minimum programmed dimension. Upstream uses `hdisplay ?: 1` /
/// `vdisplay ?: 1` (vc4_txp.c:362-363) before the size-minus-one adjustment.
const MIN_DIM: u32 = 1;

// ---------------------------------------------------------------------------
// WritebackJob — inputs mirroring `vc4_txp_connector_atomic_commit`
// ---------------------------------------------------------------------------

/// One writeback capture job. Mirrors the fields
/// `vc4_txp_connector_atomic_commit` (vc4_txp.c:299-378) reads from the
/// framebuffer + connector state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WritebackJob {
    /// Destination DMA address (40-bit on Pi 5). Low 32 bits go to
    /// `TXP_DST_PTR`; the high 8 bits go to the variant's high-addr reg
    /// when `supports_40bit_addresses` is set.
    pub dst_dma_addr: u64,
    /// Destination pitch in bytes. Must be a multiple of `PITCH_ALIGN_BYTES`.
    pub pitch: u32,
    /// Frame width (pre size-minus-one).
    pub width: u32,
    /// Frame height (pre size-minus-one).
    pub height: u32,
    /// Destination pixel format.
    pub format: TxpFormat,
    /// Whether the framebuffer format carries an alpha channel
    /// (vc4_txp.c:337-344 — selects `TXP_ALPHA_ENABLE` vs `TXP_ALPHA_INVERT`).
    pub has_alpha: bool,
    /// Whether the connector was configured with `DRM_MODE_TRANSPOSE`
    /// (vc4_txp.c:346-347).
    pub transpose: bool,
}

// ---------------------------------------------------------------------------
// build_ctrl — mirror vc4_txp.c:331-347
// ---------------------------------------------------------------------------

/// Compose the `TXP_DST_CTRL` word for `arm`. Mirrors vc4_txp.c:331-347
/// exactly: `GO | EI | FORMAT`, optional byte-enable (MOP only), alpha
/// enable-or-invert, optional transpose. Pilot / version fields are not
/// programmed in the arm path; upstream leaves them at reset default.
pub const fn build_ctrl(job: &WritebackJob, variant: MopVariant) -> u32 {
    let mut ctrl =
        TXP_GO | TXP_EI | set_field(job.format as u32, TXP_FORMAT_MASK, TXP_FORMAT_SHIFT);
    if variant.has_byte_enable {
        ctrl |= set_field(
            TXP_BYTE_ENABLE_NORMAL,
            TXP_BYTE_ENABLE_MASK,
            TXP_BYTE_ENABLE_SHIFT,
        );
    }
    if job.has_alpha {
        ctrl |= TXP_ALPHA_ENABLE;
    } else {
        ctrl |= TXP_ALPHA_INVERT;
    }
    if job.transpose {
        ctrl |= TXP_TRANSPOSE;
    }
    ctrl
}

// ---------------------------------------------------------------------------
// arm — mirror vc4_txp.c:355-373 in order
// ---------------------------------------------------------------------------

/// Program the transposer for one capture job.
///
/// Validates pitch and the transpose/format combination (vc4_txp.c:275-292; upstream rejects these
/// earlier, in `atomic_check`), then writes the registers in the order of vc4_txp.c:355-373. The
/// final `TXP_DST_CTRL` write contains `TXP_GO`, which starts the transfer, so it must be last.
pub fn arm<H: MmioBank>(
    bank: &H,
    variant: MopVariant,
    job: &WritebackJob,
) -> Result<(), WritebackError> {
    // ── Validation (vc4_txp.c:275-292) ─────────────────────────────────────
    if !job.pitch.is_multiple_of(PITCH_ALIGN_BYTES) {
        return Err(WritebackError::PitchNotAligned { pitch: job.pitch });
    }
    if job.transpose && job.format.is_24bpp() {
        return Err(WritebackError::TransposeWith24bpp);
    }

    // ── Ordered writes (vc4_txp.c:355-373) ────────────────────────────────
    // 1. Destination address, low 32 bits.
    bank.write32(TXP_DST_PTR, (job.dst_dma_addr & ADDR_LOW32_MASK) as u32);

    // 2. Destination address, high 8 bits (variant-gated).
    if variant.supports_40bit_addresses {
        bank.write32(
            variant.high_addr_ptr_reg,
            ((job.dst_dma_addr >> 32) & ADDR_HIGH_BYTE_MASK) as u32,
        );
    }

    // 3. Pitch.
    bank.write32(TXP_DST_PITCH, job.pitch);

    // 4. Dimensions. Upstream `hdisplay ?: 1` / `vdisplay ?: 1` guard against
    //    zero displays, then optionally subtract one for the size-minus-one
    //    variants (vc4_txp.c:362-367).
    let w0 = if job.width < MIN_DIM {
        MIN_DIM
    } else {
        job.width
    };
    let h0 = if job.height < MIN_DIM {
        MIN_DIM
    } else {
        job.height
    };
    let w = if variant.size_minus_one { w0 - 1 } else { w0 };
    let h = if variant.size_minus_one { h0 - 1 } else { h0 };
    bank.write32(TXP_DIM, pack_dim(w, h));

    // 5. Control word: contains `TXP_GO`, starts the transfer. Must be last.
    bank.write32(TXP_DST_CTRL, build_ctrl(job, variant));

    Ok(())
}

// ---------------------------------------------------------------------------
// abort — mirror vc4_txp.c:432-442
// ---------------------------------------------------------------------------

/// Terminate the current transfer. Mirrors vc4_txp.c:432-442. Reads `TXP_DST_CTRL`; if `TXP_BUSY`
/// is set, writes `TXP_ABORT` and polls until BUSY clears or `max_iters` is exhausted.
///
/// The abort write is `TXP_ABORT` alone, as in vc4_txp.c:435, not a read-modify-write: that would
/// write the self-clearing `TXP_GO` bit again while a frame is in flight.
pub fn abort<H: MmioBank>(bank: &H, max_iters: u32) -> Result<(), WritebackError> {
    let c = bank.read32(TXP_DST_CTRL);
    if c & TXP_BUSY == 0 {
        return Ok(());
    }
    bank.write32(TXP_DST_CTRL, TXP_ABORT);

    let mut i: u32 = 0;
    while i < max_iters {
        if bank.read32(TXP_DST_CTRL) & TXP_BUSY == 0 {
            return Ok(());
        }
        i += 1;
    }
    Err(WritebackError::Timeout { iters: max_iters })
}

// ---------------------------------------------------------------------------
// read_progress — trivial read helper
// ---------------------------------------------------------------------------

/// Read the current `TXP_PROGRESS` line counter (vc4_txp.c:147).
#[inline]
pub fn read_progress<H: MmioBank>(bank: &H) -> u32 {
    bank.read32(TXP_PROGRESS)
}

// ---------------------------------------------------------------------------
// Black-frame detection over a captured buffer
// ---------------------------------------------------------------------------

/// Mean byte intensity over a captured writeback buffer, in `0..=255`.
///
/// It averages every byte and does not weight R/G/B, because black-frame detection only needs "is
/// this frame dark" and the byte order of the output depends on the format. A fully black frame
/// reads `0`. Returns `0` for an empty buffer.
pub fn mean_intensity(buf: &[u8]) -> u32 {
    if buf.is_empty() {
        return 0;
    }
    let sum: u64 = buf.iter().map(|&b| u64::from(b)).sum();
    (sum / buf.len() as u64) as u32
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::mop::{MOP, MOPLET};
    use pigra_asm::MmioBank;
    use pigra_test_bank::RecordingBank;
    use std::cell::Cell;

    fn sample_job(format: TxpFormat, has_alpha: bool, transpose: bool) -> WritebackJob {
        WritebackJob {
            dst_dma_addr: 0x8_affd_c000,
            pitch: 0x3800,
            width: 3440,
            height: 1440,
            format,
            has_alpha,
            transpose,
        }
    }

    #[test]
    fn arm_mop_rgb888_write_sequence_and_bit_math() {
        let bank = RecordingBank::new();
        let job = sample_job(TxpFormat::Rgb888, false, false);
        arm(&bank, MOP, &job).expect("arm ok");

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 5, "MOP arm = 5 ordered writes");

        // Write 1: TXP_DST_PTR — low 32 bits of 0x8_affd_c000 = 0xaffdc000.
        assert_eq!(writes[0], (TXP_DST_PTR, 0xaffd_c000));

        // Write 2: TXP_DST_PTR_HIGH_MOP (0x24) — upper byte = 0x08.
        assert_eq!(writes[1], (0x24, 0x08));
        assert_eq!(writes[1].0, MOP.high_addr_ptr_reg);

        // Write 3: TXP_DST_PITCH.
        assert_eq!(writes[2], (TXP_DST_PITCH, 0x3800));

        // Write 4: TXP_DIM. size_minus_one, so 3439 × 1439.
        let expected_dim = pack_dim(3439, 1439);
        assert_eq!(writes[3], (TXP_DIM, expected_dim));
        // Cross-check the bit math:
        //   width  = 3439 = 0x0d6f
        //   height = 1439 = 0x059f -> shifted to 0x059f_0000
        assert_eq!(expected_dim, 0x059f_0000 | 0x0000_0d6f);

        // Write 5: TXP_DST_CTRL. Verify each contributor by hand.
        //   GO = 1<<0 = 0x0000_0001
        //   EI = 1<<2 = 0x0000_0004
        //   FORMAT(Rgb888 = 9) << 8 = 0x0000_0900
        //   BYTE_ENABLE(0xf) << 16  = 0x000f_0000  (MOP.has_byte_enable)
        //   ALPHA_INVERT (has_alpha=false) = 1<<12 = 0x0000_1000
        //   TRANSPOSE = 0
        let expected_ctrl: u32 =
            0x0000_0001 | 0x0000_0004 | 0x0000_0900 | 0x000f_0000 | 0x0000_1000;
        assert_eq!(writes[4], (TXP_DST_CTRL, expected_ctrl));
        assert_eq!(writes[4].1, build_ctrl(&job, MOP));
    }

    #[test]
    fn arm_moplet_no_byte_enable_alpha_invert() {
        let bank = RecordingBank::new();
        let job = sample_job(TxpFormat::Rgb888, false, false);
        arm(&bank, MOPLET, &job).expect("arm ok");

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 5);

        // Write 2 goes to the MOPLET high-addr register (0x1c), not MOP (0x24).
        assert_eq!(writes[1].0, 0x1c);
        assert_eq!(writes[1].0, MOPLET.high_addr_ptr_reg);

        // build_ctrl: no byte-enable, alpha-invert set (has_alpha=false).
        let ctrl = writes[4].1;
        assert_eq!(
            ctrl & TXP_BYTE_ENABLE_MASK,
            0,
            "MOPLET must have zero BYTE_ENABLE bits"
        );
        assert_ne!(ctrl & TXP_ALPHA_INVERT, 0, "ALPHA_INVERT set when !alpha");
        assert_eq!(ctrl & TXP_ALPHA_ENABLE, 0, "ALPHA_ENABLE clear when !alpha");
        // Sanity: GO + EI + FORMAT still present.
        assert_ne!(ctrl & TXP_GO, 0);
        assert_ne!(ctrl & TXP_EI, 0);
        assert_eq!(
            (ctrl & TXP_FORMAT_MASK) >> TXP_FORMAT_SHIFT,
            TxpFormat::Rgb888 as u32
        );
    }

    #[test]
    fn arm_rejects_misaligned_pitch() {
        let bank = RecordingBank::new();
        let mut job = sample_job(TxpFormat::Argb8888, true, false);
        job.pitch = 0x3801; // not 16-aligned
        assert_eq!(
            arm(&bank, MOP, &job),
            Err(WritebackError::PitchNotAligned { pitch: 0x3801 })
        );
        assert!(
            bank.writes.borrow().is_empty(),
            "no MMIO writes when validation fails"
        );
    }

    #[test]
    fn arm_rejects_transpose_with_24bpp() {
        let bank = RecordingBank::new();
        let job = sample_job(TxpFormat::Rgb888, false, true);
        assert_eq!(
            arm(&bank, MOP, &job),
            Err(WritebackError::TransposeWith24bpp)
        );
        // Same for BGR888.
        let job2 = sample_job(TxpFormat::Bgr888, false, true);
        assert_eq!(
            arm(&bank, MOP, &job2),
            Err(WritebackError::TransposeWith24bpp)
        );
        assert!(bank.writes.borrow().is_empty());
    }

    #[test]
    fn arm_argb8888_with_alpha_sets_alpha_enable_not_invert() {
        // Alpha channel + transpose OK on Argb8888.
        let bank = RecordingBank::new();
        let job = sample_job(TxpFormat::Argb8888, true, true);
        arm(&bank, MOP, &job).expect("arm ok");
        let ctrl = bank.writes.borrow()[4].1;
        assert_ne!(ctrl & TXP_ALPHA_ENABLE, 0);
        assert_eq!(ctrl & TXP_ALPHA_INVERT, 0);
        assert_ne!(ctrl & TXP_TRANSPOSE, 0);
    }

    // ── abort mocks — need scripted read values, so use a
    //    tiny local MmioBank stub rather than RecordingBank (reads=0 only).

    struct ScriptedBank {
        /// Sequence of values returned by successive reads of `TXP_DST_CTRL`.
        ctrl_reads: Cell<usize>,
        ctrl_script: std::vec::Vec<u32>,
        progress: u32,
        writes: std::cell::RefCell<std::vec::Vec<(usize, u32)>>,
    }

    impl ScriptedBank {
        fn new(ctrl_script: std::vec::Vec<u32>, progress: u32) -> Self {
            Self {
                ctrl_reads: Cell::new(0),
                ctrl_script,
                progress,
                writes: std::cell::RefCell::new(std::vec::Vec::new()),
            }
        }
    }

    impl MmioBank for ScriptedBank {
        fn read32(&self, offset: usize) -> u32 {
            match offset {
                x if x == TXP_DST_CTRL => {
                    let i = self.ctrl_reads.get();
                    self.ctrl_reads.set(i + 1);
                    // Clamp to last value once script is exhausted (stays busy
                    // or stays idle, depending on the caller's intent).
                    let last = self.ctrl_script.len() - 1;
                    self.ctrl_script[i.min(last)]
                }
                x if x == TXP_PROGRESS => self.progress,
                _ => 0,
            }
        }
        fn write32(&self, offset: usize, val: u32) {
            self.writes.borrow_mut().push((offset, val));
        }
    }

    #[test]
    fn abort_no_op_when_not_busy() {
        // First read shows !BUSY: no writes, Ok.
        let bank = ScriptedBank::new(std::vec![0], 0);
        assert_eq!(abort(&bank, 10), Ok(()));
        assert!(bank.writes.borrow().is_empty());
    }

    #[test]
    fn abort_writes_abort_bit_and_polls_until_clear() {
        // Initial read: BUSY | GO | EI (some other bits). Then BUSY, then clear.
        let seed = TXP_BUSY | TXP_GO | TXP_EI;
        let bank = ScriptedBank::new(std::vec![seed, TXP_BUSY, 0], 0);
        assert_eq!(abort(&bank, 10), Ok(()));

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "one abort write");
        // TXP_ABORT alone (vc4_txp.c:435), not a RMW of seed.
        assert_eq!(writes[0], (TXP_DST_CTRL, TXP_ABORT));
    }

    #[test]
    fn abort_times_out_when_busy_never_clears() {
        let bank = ScriptedBank::new(std::vec![TXP_BUSY], 0);
        assert_eq!(abort(&bank, 3), Err(WritebackError::Timeout { iters: 3 }));
    }

    #[test]
    fn mean_intensity_black_lit_and_empty() {
        // Fully black buffer: 0.
        assert_eq!(mean_intensity(&[0u8; 300]), 0);
        // Uniform 0x80 buffer: 128.
        assert_eq!(mean_intensity(&[0x80u8; 300]), 128);
        // Empty buffer: 0 (no divide-by-zero).
        assert_eq!(mean_intensity(&[]), 0);
        // Mixed: three bytes 0,60,0, so mean 20 (order-agnostic average).
        assert_eq!(mean_intensity(&[0, 60, 0]), 20);
        // A near-black frame with one bright stray pixel stays below a small
        // black threshold: 299 zero bytes + one 0xff: 255/300 = 0.
        let mut buf = [0u8; 300];
        buf[0] = 0xff;
        assert_eq!(mean_intensity(&buf), 0);
    }
}
