// SPDX-License-Identifier: GPL-2.0

//! The two Argon HEVC register banks.

use kernel::io::mem::DevresIoMem;
use kernel::sizes::{SZ_4K, SZ_64K};

/// 7.4: `IoMem::into_devres` returns a `DevresIoMem<SIZE>` =
/// `DevresLt<IoMem<'static, SIZE>>` (rust/kernel/io/mem.rs:263, :305); its
/// `access` hands back `&'a IoMem<'a, SIZE>` (rust/kernel/devres.rs:481).
pub(crate) type HevcDevres = DevresIoMem<SZ_64K>;

/// Argon HEVC INTC bank: DT `reg` index 1 ("intc"), 0x1000 bytes
/// (bcm2712-ds.dtsi).
///
/// The INTC bank carries `ARG_IC_ICTRL` — the per-stream IRQ status/ack
/// register read in hard-IRQ context by [`crate::irq::HevcIrqHandler`].
pub(crate) const INTC_MEM_SIZE: usize = SZ_4K;
pub(crate) type IntcDevres = DevresIoMem<INTC_MEM_SIZE>;
