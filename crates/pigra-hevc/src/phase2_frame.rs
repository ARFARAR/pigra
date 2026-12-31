// SPDX-License-Identifier: GPL-2.0-only
//! Phase 2 (per-frame) register programming. Mirrors `phase2_claimed`
//! (hevc_d_h265.c:2047-2093): PU/coeff base and stride, output Y/C base and
//! stride, the 16 reference slots, CONFIG2/FRAMESIZE/CURRPOC and the collocated
//! MV registers. The interrupt claim (`hevc_d_hw_irq_active2_irq`, :2090) is
//! the kernel module's.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::argon::{phase2, refregs, vc_addr, vc_len};

/// One reference slot: `de->ref_addrs[i][0]` / `[1]`, the luma and chroma DMA
/// addresses of one DPB entry.
#[derive(Debug, Default, Clone, Copy)]
pub struct RefAddrs {
    pub luma: u64,
    pub chroma: u64,
}

/// Per-frame state programmed at Phase 2 start. Mirrors the subset of
/// `struct hevc_d_dec_env` that `phase2_claimed` reads.
#[derive(Debug, Default, Clone, Copy)]
pub struct Phase2Frame {
    /// `de->pu_base_vc`: PU-read DMA base.
    pub pu_base: u64,
    /// `de->pu_stride`: PU-read stride in bytes.
    pub pu_stride: u32,
    /// `de->coeff_base_vc`: coefficient-read DMA base.
    pub coeff_base: u64,
    /// `de->coeff_stride`: coefficient-read stride in bytes.
    pub coeff_stride: u32,

    /// `de->frame_luma_addr`: output luma DMA base.
    pub frame_luma_addr: u64,
    /// `de->frame_chroma_addr`: output chroma DMA base.
    pub frame_chroma_addr: u64,
    /// `de->luma_stride`: output and reference luma stride in bytes.
    pub luma_stride: u32,
    /// `de->chroma_stride`: output and reference chroma stride in bytes.
    pub chroma_stride: u32,

    /// `de->ref_addrs[16]`. Upstream fills the slots without a reference with
    /// the output frame's own addresses (hevc_d_h265.c:1742-1749).
    pub ref_addrs: [RefAddrs; refregs::RPI_REFREGS_COUNT],

    /// `de->rpi_config2`: the value of `phase2::mk_config2`.
    pub config2: u32,
    /// `de->rpi_framesize`: `(height << 16) | width`.
    pub framesize: u32,
    /// `de->rpi_currpoc`: the picture order count.
    pub currpoc: u32,

    /// `de->ctx->colmv_stride`, written to both COLSTRIDE and MVSTRIDE.
    pub colmv_stride: u32,
    /// `de->frame_aux->col.addr`: where this frame's motion vectors are
    /// written. `None` (no `frame_aux`) writes 0.
    pub frame_aux_col_addr: Option<u64>,
    /// `de->col_aux->col.addr`: where the collocated picture's motion vectors
    /// are read. `None` (no `col_aux`) writes 0.
    pub col_aux_addr: Option<u64>,
}

/// Programs all Phase 2 per-frame registers in the order `phase2_claimed`
/// uses, except `RPI_NUMROWS`, which starts the phase: call `trigger_phase2`
/// for that.
pub fn program_phase2_frame<B: MmioBank>(bank: &B, f: &Phase2Frame) {
    // Relaxed, as upstream's `apb_write` ("Order is unimportant",
    // hevc_d_hw.h:87-95). The RPI_NUMROWS write in trigger_phase2 is a full
    // `writel` (`apb_write_final`, :97-102) and orders them all before the
    // start.
    bank.write32_relaxed(phase2::RPI_PURBASE, vc_addr(f.pu_base));
    bank.write32_relaxed(phase2::RPI_PURSTRIDE, vc_len(f.pu_stride));
    bank.write32_relaxed(phase2::RPI_COEFFRBASE, vc_addr(f.coeff_base));
    bank.write32_relaxed(phase2::RPI_COEFFRSTRIDE, vc_len(f.coeff_stride));

    bank.write32_relaxed(phase2::RPI_OUTYBASE, vc_addr(f.frame_luma_addr));
    bank.write32_relaxed(phase2::RPI_OUTCBASE, vc_addr(f.frame_chroma_addr));
    bank.write32_relaxed(phase2::RPI_OUTYSTRIDE, vc_len(f.luma_stride));
    bank.write32_relaxed(phase2::RPI_OUTCSTRIDE, vc_len(f.chroma_stride));

    for i in 0..refregs::RPI_REFREGS_COUNT {
        let r = f.ref_addrs[i];
        bank.write32_relaxed(refregs::refy_base(i), vc_addr(r.luma));
        bank.write32_relaxed(refregs::refy_stride(i), vc_len(f.luma_stride));
        bank.write32_relaxed(refregs::refc_base(i), vc_addr(r.chroma));
        bank.write32_relaxed(refregs::refc_stride(i), vc_len(f.chroma_stride));
    }

    bank.write32_relaxed(phase2::RPI_CONFIG2, f.config2);
    bank.write32_relaxed(phase2::RPI_FRAMESIZE, f.framesize);
    bank.write32_relaxed(phase2::RPI_CURRPOC, f.currpoc);

    bank.write32_relaxed(phase2::RPI_COLSTRIDE, vc_len(f.colmv_stride));
    bank.write32_relaxed(phase2::RPI_MVSTRIDE, vc_len(f.colmv_stride));
    bank.write32_relaxed(
        phase2::RPI_MVBASE,
        vc_addr(f.frame_aux_col_addr.unwrap_or(0)),
    );
    bank.write32_relaxed(phase2::RPI_COLBASE, vc_addr(f.col_aux_addr.unwrap_or(0)));
}

/// Starts Phase 2: `apb_write_final(dev, RPI_NUMROWS,
/// de->pic_height_in_ctbs_y)` (hevc_d_h265.c:2092). `program_phase2_frame` must
/// have run, and the kernel module must be ready for the ACTIVE2 interrupt.
pub fn trigger_phase2<B: MmioBank>(bank: &B, pic_height_in_ctbs_y: u32) {
    bank.write32(phase2::RPI_NUMROWS, pic_height_in_ctbs_y);
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pigra_regs::argon::{phase2 as p2, refregs, vc_addr, vc_len};
    use pigra_test_bank::RecordingBank;

    fn default_frame() -> Phase2Frame {
        Phase2Frame {
            pu_base: 0,
            pu_stride: 0,
            coeff_base: 0,
            coeff_stride: 0,
            frame_luma_addr: 0,
            frame_chroma_addr: 0,
            luma_stride: 0,
            chroma_stride: 0,
            ref_addrs: [RefAddrs::default(); refregs::RPI_REFREGS_COUNT],
            config2: 0,
            framesize: 0,
            currpoc: 0,
            colmv_stride: 0,
            frame_aux_col_addr: None,
            col_aux_addr: None,
        }
    }

    #[test]
    fn program_phase2_frame_address_encoding() {
        let bank = RecordingBank::new();
        let f = Phase2Frame {
            pu_base: 0x4000_0000,
            frame_luma_addr: 0x5000_0000,
            frame_chroma_addr: 0x5100_0000,
            ..default_frame()
        };
        program_phase2_frame(&bank, &f);

        let writes = bank.writes.borrow();
        let find = |offset| writes.iter().find(|(o, _)| *o == offset).map(|(_, v)| *v);

        assert_eq!(find(p2::RPI_PURBASE), Some(vc_addr(0x4000_0000)));
        assert_eq!(find(p2::RPI_OUTYBASE), Some(vc_addr(0x5000_0000)));
        assert_eq!(find(p2::RPI_OUTCBASE), Some(vc_addr(0x5100_0000)));

        // verify shift-right-6 arithmetic explicitly
        assert_eq!(find(p2::RPI_PURBASE), Some(0x4000_0000_u32 >> 6));
        assert_eq!(find(p2::RPI_OUTYBASE), Some(0x5000_0000_u32 >> 6));
        assert_eq!(find(p2::RPI_OUTCBASE), Some(0x5100_0000_u32 >> 6));
    }

    #[test]
    fn program_phase2_frame_length_encoding() {
        let bank = RecordingBank::new();
        let f = Phase2Frame {
            pu_stride: 256,
            luma_stride: 64,
            chroma_stride: 32,
            ..default_frame()
        };
        program_phase2_frame(&bank, &f);

        let writes = bank.writes.borrow();
        let find = |offset| writes.iter().find(|(o, _)| *o == offset).map(|(_, v)| *v);

        // (256 + 63) >> 6 = 319 >> 6 = 4
        assert_eq!(find(p2::RPI_PURSTRIDE), Some(vc_len(256)));
        assert_eq!(find(p2::RPI_PURSTRIDE), Some(4));

        // (64 + 63) >> 6 = 127 >> 6 = 1
        assert_eq!(find(p2::RPI_OUTYSTRIDE), Some(vc_len(64)));
        assert_eq!(find(p2::RPI_OUTYSTRIDE), Some(1));

        // (32 + 63) >> 6 = 95 >> 6 = 1
        assert_eq!(find(p2::RPI_OUTCSTRIDE), Some(vc_len(32)));
        assert_eq!(find(p2::RPI_OUTCSTRIDE), Some(1));
    }

    #[test]
    fn program_phase2_frame_writes_16_ref_slots_in_order() {
        let bank = RecordingBank::new();
        let mut ref_addrs = [RefAddrs::default(); refregs::RPI_REFREGS_COUNT];
        for (i, r) in ref_addrs.iter_mut().enumerate() {
            r.luma = 0x6000_0000 + i as u64 * 0x1000;
            r.chroma = 0x7000_0000 + i as u64 * 0x1000;
        }
        let luma_stride = 128;
        let chroma_stride = 64;
        let f = Phase2Frame {
            ref_addrs,
            luma_stride,
            chroma_stride,
            ..default_frame()
        };
        program_phase2_frame(&bank, &f);

        let writes = bank.writes.borrow();

        // Locate the start of ref writes: first refy_base(0) write.
        let ref_start = writes
            .iter()
            .position(|(o, _)| *o == refregs::refy_base(0))
            .expect("refy_base(0) not found");

        // 16 slots × 4 writes = 64 ref writes
        assert_eq!(&writes[ref_start..ref_start + 64].len(), &64);

        for i in 0..refregs::RPI_REFREGS_COUNT {
            let base = ref_start + i * 4;
            let luma_addr = 0x6000_0000_u64 + i as u64 * 0x1000;
            let chroma_addr = 0x7000_0000_u64 + i as u64 * 0x1000;

            assert_eq!(
                writes[base],
                (refregs::refy_base(i), vc_addr(luma_addr)),
                "slot {i} refy_base"
            );
            assert_eq!(
                writes[base + 1],
                (refregs::refy_stride(i), vc_len(luma_stride)),
                "slot {i} refy_stride"
            );
            assert_eq!(
                writes[base + 2],
                (refregs::refc_base(i), vc_addr(chroma_addr)),
                "slot {i} refc_base"
            );
            assert_eq!(
                writes[base + 3],
                (refregs::refc_stride(i), vc_len(chroma_stride)),
                "slot {i} refc_stride"
            );
        }
    }

    #[test]
    fn program_phase2_frame_no_aux_writes_zero_for_mv_col() {
        let bank = RecordingBank::new();
        let f = Phase2Frame {
            frame_aux_col_addr: None,
            col_aux_addr: None,
            ..default_frame()
        };
        program_phase2_frame(&bank, &f);

        let writes = bank.writes.borrow();
        let find = |offset| writes.iter().find(|(o, _)| *o == offset).map(|(_, v)| *v);

        // vc_addr(0) == 0
        assert_eq!(find(p2::RPI_MVBASE), Some(vc_addr(0)));
        assert_eq!(find(p2::RPI_MVBASE), Some(0));
        assert_eq!(find(p2::RPI_COLBASE), Some(vc_addr(0)));
        assert_eq!(find(p2::RPI_COLBASE), Some(0));
    }

    #[test]
    fn program_phase2_frame_with_aux_writes_encoded_addrs() {
        let bank = RecordingBank::new();
        let f = Phase2Frame {
            frame_aux_col_addr: Some(0x8000_0000),
            col_aux_addr: Some(0x9000_0000),
            ..default_frame()
        };
        program_phase2_frame(&bank, &f);

        let writes = bank.writes.borrow();
        let find = |offset| writes.iter().find(|(o, _)| *o == offset).map(|(_, v)| *v);

        assert_eq!(find(p2::RPI_MVBASE), Some(vc_addr(0x8000_0000)));
        assert_eq!(find(p2::RPI_MVBASE), Some(0x8000_0000_u32 >> 6));
        assert_eq!(find(p2::RPI_COLBASE), Some(vc_addr(0x9000_0000)));
        assert_eq!(find(p2::RPI_COLBASE), Some(0x9000_0000_u32 >> 6));
    }

    #[test]
    fn program_phase2_frame_register_count_and_order() {
        let bank = RecordingBank::new();
        program_phase2_frame(&bank, &default_frame());

        let writes = bank.writes.borrow();

        // 4 (PU/coeff) + 4 (output) + 64 (refs) + 3 (CONFIG2/FRAMESIZE/CURRPOC) + 4 (collocated MV)
        assert_eq!(writes.len(), 79, "total write count");

        // First write must be PURBASE
        assert_eq!(writes[0].0, p2::RPI_PURBASE, "first write is PURBASE");

        // Last write must be COLBASE (program_phase2_frame does not write NUMROWS)
        assert_eq!(writes[78].0, p2::RPI_COLBASE, "last write is COLBASE");
    }

    #[test]
    fn trigger_phase2_writes_numrows_only() {
        let bank = RecordingBank::new();
        trigger_phase2(&bank, 45);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "exactly one write");
        assert_eq!(writes[0], (p2::RPI_NUMROWS, 45));
    }

    #[test]
    fn program_phase2_frame_then_trigger_full_sequence() {
        let bank = RecordingBank::new();
        program_phase2_frame(&bank, &default_frame());
        trigger_phase2(&bank, 33);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 80, "total write count after trigger");
        assert_eq!(writes[79].0, p2::RPI_NUMROWS, "last write is NUMROWS");
    }
}
