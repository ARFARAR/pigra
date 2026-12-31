// SPDX-License-Identifier: GPL-2.0
//! V3D binner overflow-memory programming.
//!
//! Mirrors the two-write hot path inside upstream `v3d_overflow_mem_work`
//! (7.4 `v3d_irq.c:81-82`):
//!
//! ```text
//! V3D_CORE_WRITE(0, V3D_PTB_BPOA, bo->node.start << V3D_MMU_PAGE_SHIFT);
//! V3D_CORE_WRITE(0, V3D_PTB_BPOS, obj->size);
//! ```
//!
//! and the `V3D_PTB_BPOS = 0` that `v3d_bin_job_run` writes where it makes a
//! bin the active job (`v3d_sched.c:191-197`), so a bin never consumes a chunk
//! that was handed to an earlier bin.
//!
//! A chunk lives as long as the render job that reads its tile lists, as upstream:
//! `v3d_overflow_mem_work` chains each fresh 256 KiB BO to
//! `bin_job->render->unref_list` (`v3d_irq.c:76`), released with the render
//! job (`v3d_submit.c:164`). That bookkeeping lives kernel-side in
//! `kernel/v3d/overflow.rs`: one chunk allocated per OOM, tagged with its
//! render job's id and freed in that render's `free_job`. This file holds the
//! register writes and the chunk size.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::ctl::ptb::{V3D_PTB_BPOA, V3D_PTB_BPOS};

/// Mirror of the per-chunk size used by `v3d_overflow_mem_work`
/// (`v3d_irq.c:46` — `256 * 1024`).
pub const CHUNK_BYTES: usize = 256 * 1024;

/// Program one binner-overflow chunk into the per-core PTB registers.
///
/// Write order mirrors upstream exactly: BPOA (base) before BPOS (size).
/// V3D treats nonzero BPOS as "overflow valid"; writing BPOS last avoids
/// the binner consuming a half-programmed pool.
pub fn program_chunk<C: MmioBank>(core: &C, dma_addr: u32, size: u32) {
    core.write32(V3D_PTB_BPOA, dma_addr);
    core.write32(V3D_PTB_BPOS, size);
}

/// Drop any overflow chunk still programmed into the binner: upstream's
/// `V3D_CORE_WRITE(0, V3D_PTB_BPOS, 0)` in `v3d_bin_job_run`
/// (`v3d_sched.c:196`), "so we don't reuse the overflow attached to a
/// previous job" (:194-195). Upstream writes it under `queue->queue_lock`
/// together with `queue->active_job = job` (:191-197), the lock under which the
/// OOM work reads `active_job` (`v3d_irq.c:67`). The kernel wrapper calls this
/// under the BIN slot's spinlock where it publishes the bin
/// (`kernel/v3d/sched_shim.c` `pigra_v3d_slot_publish`), before the bin's arm
/// ([`super::submit::submit_cl_arm_bin`]). Without it the second SUBMIT_CL
/// after a module load stalls with `CT0CA == CT0QBA` on BCM2712.
pub fn clear_bin_overflow<C: MmioBank>(core: &C) {
    core.write32(V3D_PTB_BPOS, 0);
}

#[cfg(test)]
mod tests {
    use super::*;
    use pigra_test_bank::RecordingBank;

    #[test]
    fn program_chunk_emits_bpoa_then_bpos() {
        let bank = RecordingBank::new();
        program_chunk(&bank, 0xdead_beef, CHUNK_BYTES as u32);
        let writes = bank.writes.borrow();
        assert_eq!(
            writes.len(),
            2,
            "expected exactly two writes, got: {:?}",
            *writes,
        );
        assert_eq!(
            writes[0],
            (V3D_PTB_BPOA, 0xdead_beef),
            "BPOA programmed first"
        );
        assert_eq!(
            writes[1],
            (V3D_PTB_BPOS, CHUNK_BYTES as u32),
            "BPOS programmed second",
        );
    }

    #[test]
    fn clear_bin_overflow_writes_only_bpos_zero() {
        // v3d_sched.c:196 — the one write of the bin's publish section.
        let bank = RecordingBank::new();
        clear_bin_overflow(&bank);
        assert_eq!(*bank.writes.borrow(), [(V3D_PTB_BPOS, 0)]);
    }

    #[test]
    fn chunk_size_matches_upstream() {
        // v3d_irq.c:46 — `256 * 1024`. If upstream changes this we should match.
        assert_eq!(CHUNK_BYTES, 256 * 1024);
    }
}
