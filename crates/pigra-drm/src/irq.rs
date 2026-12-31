// SPDX-License-Identifier: GPL-2.0-only
//! V3D IRQ enable/disable — mirror of v3d_irq.c lines 25–35 (mask macros) and
//! 7.2 lines 300–342 (`v3d_irq_enable` / `v3d_irq_disable`). The kernel-only bits
//! (`synchronize_irq`, `cancel_work_sync`) live in the module wrapper, not here;
//! `v3d_irq_disable` is mirrored as its two halves, split at the
//! `synchronize_irq` seam ([`mask_all`] / [`clear_pending`]), so the wrapper
//! calls it between them.

use crate::pigra_asm::MmioBank;
use crate::pigra_regs::{ctl, hub};

/// Mirror of the `V3D_CORE_IRQS(ver)` macro — mask of per-core IRQs we own.
pub const fn core_irqs(ver: u32) -> u32 {
    let base = ctl::int::OUTOMEM | ctl::int::FLDONE | ctl::int::FRDONE | ctl::int::csddone(ver);
    if ver < crate::pigra_regs::V3D_GEN_71 {
        base | ctl::int::GMPV
    } else {
        base
    }
}

/// Mirror of the `V3D_HUB_IRQS(ver)` macro — mask of HUB IRQs we own.
pub const fn hub_irqs(ver: u32) -> u32 {
    let base =
        hub::hub_int::MMU_WRV | hub::hub_int::MMU_PTI | hub::hub_int::MMU_CAP | hub::hub_int::TFUC;
    if ver >= crate::pigra_regs::V3D_GEN_71 {
        base | hub::hub_int::V7_GMPV
    } else {
        base
    }
}

/// Mirror of `v3d_irq_enable` — clears any pending IRQs and unmasks our set.
/// Single-core only for now (matches the WARN_ON in `probe`).
pub fn enable<H: MmioBank, C: MmioBank>(hub_bank: &H, core_bank: &C, ver: u32) {
    let core_mask = core_irqs(ver);
    let hub_mask = hub_irqs(ver);

    core_bank.write32(ctl::V3D_CTL_INT_CLR, core_mask);
    hub_bank.write32(hub::V3D_HUB_INT_CLR, hub_mask);

    core_bank.write32(ctl::V3D_CTL_INT_MSK_SET, !core_mask);
    core_bank.write32(ctl::V3D_CTL_INT_MSK_CLR, core_mask);

    hub_bank.write32(hub::V3D_HUB_INT_MSK_SET, !hub_mask);
    hub_bank.write32(hub::V3D_HUB_INT_MSK_CLR, hub_mask);
}

/// Mirror of `v3d_irq_enable` while `v3d->cores` is 0 — probe's own resume
/// (7.2 `v3d_drv.c:392`; `cores` is assigned at `:433`). Its per-core loops
/// (`v3d_irq.c:309-310`, `:314-317`) run zero times, so only the hub's clear
/// (`:311`) and mask set / clear (`:319-320`) are written, in that order: the
/// hub half of [`enable`]. Core 0 opens at the first runtime resume or GPU
/// reset ([`enable`]).
pub fn enable_hub_only<H: MmioBank>(hub_bank: &H, ver: u32) {
    let hub_mask = hub_irqs(ver);

    hub_bank.write32(hub::V3D_HUB_INT_CLR, hub_mask);
    hub_bank.write32(hub::V3D_HUB_INT_MSK_SET, !hub_mask);
    hub_bank.write32(hub::V3D_HUB_INT_MSK_CLR, hub_mask);
}

/// First half of `v3d_irq_disable` — mask every core and hub IRQ
/// (7.2 `v3d_irq.c:329-331`). Must precede `synchronize_irq` (`:334-337`).
pub fn mask_all<H: MmioBank, C: MmioBank>(hub_bank: &H, core_bank: &C) {
    core_bank.write32(ctl::V3D_CTL_INT_MSK_SET, u32::MAX);
    hub_bank.write32(hub::V3D_HUB_INT_MSK_SET, u32::MAX);
}

/// Second half of `v3d_irq_disable` — clear any pending IRQs we own
/// (7.2 `v3d_irq.c:340-342`). Runs after `synchronize_irq`, so no handler
/// still in flight can ack-and-latch after this clear.
pub fn clear_pending<H: MmioBank, C: MmioBank>(hub_bank: &H, core_bank: &C, ver: u32) {
    core_bank.write32(ctl::V3D_CTL_INT_CLR, core_irqs(ver));
    hub_bank.write32(hub::V3D_HUB_INT_CLR, hub_irqs(ver));
}

use crate::pigra_regs::mmu;

/// Events decoded from one core-`INT_STS` read. Field-of-bools form keeps tests
/// readable; `from_intsts` constructs from the raw register value.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CoreIrqEvents {
    /// Out-of-memory: binning job exhausted memory.
    pub out_of_memory: bool,
    /// Bin (FL) job done.
    pub bin_done: bool,
    /// Render (FR) job done.
    pub render_done: bool,
    /// Compute (CSD) job done.
    pub csd_done: bool,
    /// GMP violation. V3D < 71 only; on V3D 7.x the bit lives on the HUB IRQ instead.
    pub gmp_violation: bool,
}

impl CoreIrqEvents {
    /// Mirror of the per-bit checks in `v3d_irq`. `ver` selects the right
    /// `CSDDONE` bit position.
    pub fn from_intsts(intsts: u32, ver: u32) -> Self {
        Self {
            out_of_memory: intsts & ctl::int::OUTOMEM != 0,
            bin_done: intsts & ctl::int::FLDONE != 0,
            render_done: intsts & ctl::int::FRDONE != 0,
            csd_done: intsts & ctl::int::csddone(ver) != 0,
            gmp_violation: ver < crate::pigra_regs::V3D_GEN_71 && intsts & ctl::int::GMPV != 0,
        }
    }

    /// Returns `true` if any event flag is set.
    pub fn any(&self) -> bool {
        self.out_of_memory
            || self.bin_done
            || self.render_done
            || self.csd_done
            || self.gmp_violation
    }
}

/// MMU violation kinds. A single MMU IRQ may set multiple of these at once.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct MmuViolationKind {
    /// AXI write to a read-only mapping.
    pub write_violation: bool,
    /// Page-table entry invalid.
    pub pt_invalid: bool,
    /// Address-capability exceeded.
    pub cap_exceeded: bool,
}

impl MmuViolationKind {
    /// Decodes violation kind bits from `V3D_HUB_INT_STS`.
    pub fn from_intsts(intsts: u32) -> Self {
        Self {
            write_violation: intsts & hub::hub_int::MMU_WRV != 0,
            pt_invalid: intsts & hub::hub_int::MMU_PTI != 0,
            cap_exceeded: intsts & hub::hub_int::MMU_CAP != 0,
        }
    }

    /// Returns `true` if any violation bit is set.
    pub fn any(&self) -> bool {
        self.write_violation || self.pt_invalid || self.cap_exceeded
    }
}

/// Decoded MMU violation, including the faulting AXI master and faulting VA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MmuViolation {
    /// Which violation kind(s) were signalled.
    pub kind: MmuViolationKind,
    /// AXI ID from `V3D_MMU_VIO_ID`, masked as upstream masks it before the
    /// table lookup and the log line (`& 0x7F` / `& 0xFF`, v3d_irq.c:211, :222).
    pub axi_id: u32,
    /// Faulting virtual address, shifted by `(va_width - 32)`.
    pub vio_addr: u64,
    /// Human-readable AXI client name, if the ID maps to a known master.
    pub client: Option<&'static str>,
}

/// The client name `v3d_hub_irq` prints when no table row owns the AXI ID:
/// `const char *client = "?";` (v3d_irq.c:204).
pub(crate) const AXI_CLIENT_UNKNOWN: &str = "?";

/// `v3d_hub_irq`'s report of one violation, in upstream's words and order
/// (v3d_irq.c:232-239): `MMU error from client %s (0x%x) at 0x%llx%s%s%s`,
/// the three suffixes for WRV, PTI, CAP. The trailing `\n` of the C format
/// is the printing call's, not part of the text.
impl core::fmt::Display for MmuViolation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "MMU error from client {} (0x{:x}) at 0x{:x}",
            self.client.unwrap_or(AXI_CLIENT_UNKNOWN),
            self.axi_id,
            self.vio_addr,
        )?;
        if self.kind.write_violation {
            f.write_str(", write violation")?;
        }
        if self.kind.pt_invalid {
            f.write_str(", pte invalid")?;
        }
        if self.kind.cap_exceeded {
            f.write_str(", cap exceeded")?;
        }
        Ok(())
    }
}

/// Events decoded from one hub-`INT_STS` read.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct HubIrqEvents {
    /// TFU (texture formatting unit) job done.
    pub tfu_done: bool,
    /// MMU violation bits; if any is set, [`read_mmu_violation`] has the rest.
    pub mmu: MmuViolationKind,
    /// GMP violation. V3D >= 71 only; on V3D < 71 the bit lives on the CORE IRQ instead.
    pub gmp_violation_v7: bool,
}

/// AXI violation-ID mask for V3D >= 7.1 — `axi_id & 0x7F` at v3d_irq.c:211.
/// Lives here (not pigra-regs) because it comes from the C handler logic,
/// not a register-field definition.
pub const AXI_ID_MASK_V71: u32 = 0x7f;
/// AXI violation-ID mask for V3D 4.1..7.1 — `axi_id & 0xFF` at v3d_irq.c:222.
pub const AXI_ID_MASK_V4X: u32 = 0xff;

/// One row of upstream's anonymous `{ u32 begin; u32 end; const char
/// *client; }` table type (v3d_irq.c:180-184): AXI IDs in `begin..end`
/// belong to `client` (`end` exclusive — the `axi_id < end` test at :214).
///
/// `pub(crate)`: besides [`v3d71_axi_client`], only the kernel wrapper reads
/// it, through the `#[path]` mount (`kernel/v3d/mirror.rs`) where `crate` is
/// the module crate; it is not part of this crate's public surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct AxiClientRange {
    /// First AXI ID of the range (`.begin`).
    pub(crate) begin: u32,
    /// One past the last AXI ID of the range (`.end`).
    pub(crate) end: u32,
    /// Client name as `v3d_hub_irq` prints it (`.client`).
    pub(crate) client: &'static str,
}

impl AxiClientRange {
    /// `{begin, end, client}` — the C initialiser's field order, so each
    /// table row below reads like its upstream line.
    const fn new(begin: u32, end: u32, client: &'static str) -> Self {
        Self { begin, end, client }
    }
}

/// `v3d71_axi_ids[]` (v3d_irq.c:193-203), row for row and in upstream's
/// order. Row indices are what the kernel wrapper counts violations by.
pub(crate) const V3D71_AXI_IDS: [AxiClientRange; 9] = [
    AxiClientRange::new(0x00, 0x30, "L2T"),
    AxiClientRange::new(0x30, 0x38, "CLE"),
    AxiClientRange::new(0x38, 0x39, "PTB"),
    AxiClientRange::new(0x39, 0x3A, "PSE"),
    AxiClientRange::new(0x3A, 0x3B, "CSD"),
    AxiClientRange::new(0x40, 0x60, "TLB"),
    AxiClientRange::new(0x60, 0x70, "MMU"),
    AxiClientRange::new(0x7C, 0x7E, "TFU"),
    AxiClientRange::new(0x7F, 0x80, "GMP"),
];

/// Index of the [`V3D71_AXI_IDS`] row that owns `axi_id` — the lookup loop
/// of v3d_irq.c:211-218: mask with `0x7F`, first row whose `begin..end`
/// holds the ID wins. `None` is upstream's fall-through, where `client`
/// keeps its `"?"` initialiser (:204).
pub(crate) const fn v3d71_axi_client_row(axi_id: u32) -> Option<usize> {
    let id = axi_id & AXI_ID_MASK_V71;
    let mut i = 0;
    while i < V3D71_AXI_IDS.len() {
        if id >= V3D71_AXI_IDS[i].begin && id < V3D71_AXI_IDS[i].end {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// Look up the AXI client name for a V3D 7.x master ID. Mirrors the
/// `v3d71_axi_ids[]` lookup in v3d_irq.c lines 190–215. The raw ID is masked
/// with `0x7f` before matching, so IDs >= 0x80 alias into the lower half.
pub const fn v3d71_axi_client(axi_id: u32) -> Option<&'static str> {
    match v3d71_axi_client_row(axi_id) {
        Some(row) => Some(V3D71_AXI_IDS[row].client),
        None => None,
    }
}

/// Look up the AXI client name for a V3D 4.x master ID. Mirrors the
/// `v3d41_axi_ids[]` table in v3d_irq.c lines 181–189. The raw ID is masked
/// with `0xff` before matching.
pub const fn v3d4x_axi_client(axi_id: u32) -> Option<&'static str> {
    let id = axi_id & AXI_ID_MASK_V4X;
    match id {
        0x00..=0x1f => Some("L2T"),
        0x20 => Some("PTB"),
        0x40 => Some("PSE"),
        0x60..=0x7f => Some("TLB"),
        0x80..=0x87 => Some("CLE"),
        0xa0 => Some("TFU"),
        0xc0..=0xdf => Some("MMU"),
        0xe0 => Some("GMP"),
        _ => None,
    }
}

/// Reads `V3D_CTL_INT_STS`, acks the asserted bits via `V3D_CTL_INT_CLR`, and
/// decodes the result. Mirrors the read-ack-dispatch prologue of `v3d_irq`.
pub fn handle_core<C: MmioBank>(core_bank: &C, ver: u32) -> CoreIrqEvents {
    let intsts = core_bank.read32(ctl::V3D_CTL_INT_STS);
    core_bank.write32(ctl::V3D_CTL_INT_CLR, intsts);
    CoreIrqEvents::from_intsts(intsts, ver)
}

/// Reads `V3D_HUB_INT_STS`, acks via `V3D_HUB_INT_CLR` (v3d_irq.c:164-167), and
/// decodes the result. The registers of an MMU violation are the caller's next
/// step ([`read_mmu_violation`]), after the TFU fence, as in `v3d_hub_irq`.
pub fn handle_hub<H: MmioBank>(hub_bank: &H, ver: u32) -> HubIrqEvents {
    let intsts = hub_bank.read32(hub::V3D_HUB_INT_STS);
    hub_bank.write32(hub::V3D_HUB_INT_CLR, intsts);

    HubIrqEvents {
        tfu_done: intsts & hub::hub_int::TFUC != 0,
        mmu: MmuViolationKind::from_intsts(intsts),
        gmp_violation_v7: ver >= crate::pigra_regs::V3D_GEN_71
            && intsts & hub::hub_int::V7_GMPV != 0,
    }
}

/// The MMU arm of `v3d_hub_irq` (v3d_irq.c:174-230), for a [`handle_hub`] whose
/// `mmu` has a bit set: reads `V3D_MMU_VIO_ID` and `V3D_MMU_VIO_ADDR`, acks
/// MMU_CTL by writing it back to itself (sticky bits, :207), and looks up the
/// AXI client name. `va_width` is the `V3D_MMU_VA_WIDTH`-derived width from
/// probe; the faulting VA is `(VIO_ADDR << (va_width - 32))`.
pub fn read_mmu_violation<H: MmioBank>(
    hub_bank: &H,
    ver: u32,
    va_width: u32,
    kind: MmuViolationKind,
) -> MmuViolation {
    let axi_id_raw = hub_bank.read32(mmu::V3D_MMU_VIO_ID);
    let vio_addr_raw = hub_bank.read32(mmu::V3D_MMU_VIO_ADDR);
    let vio_addr = (vio_addr_raw as u64) << (va_width - 32);
    let mmu_ctl = hub_bank.read32(mmu::V3D_MMU_CTL);
    hub_bank.write32(mmu::V3D_MMU_CTL, mmu_ctl);
    // C masks the ID in place before BOTH the table lookup and the
    // drm_dbg print (v3d_irq.c:211 `axi_id &= 0x7F` for >= 71, :222
    // `&= 0xFF` for 41..71, :232) — store the masked value so wrapper
    // diagnostics byte-match the upstream log line.
    let (axi_id, client) = if ver >= crate::pigra_regs::V3D_GEN_71 {
        let id = axi_id_raw & AXI_ID_MASK_V71;
        (id, v3d71_axi_client(id))
    } else {
        let id = axi_id_raw & AXI_ID_MASK_V4X;
        (id, v3d4x_axi_client(id))
    };
    MmuViolation {
        kind,
        axi_id,
        vio_addr,
        client,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::pigra_regs::{ctl, hub};
    use pigra_test_bank::RecordingBank;

    #[test]
    fn core_irqs_v71_no_gmpv() {
        let m = core_irqs(71);
        let expected = ctl::int::OUTOMEM | ctl::int::FLDONE | ctl::int::FRDONE | (1 << 6);
        assert_eq!(m, expected);
        assert_eq!(m & ctl::int::GMPV, 0, "GMPV must not be set for V3D >= 71");
    }

    #[test]
    fn hub_irqs_v71_includes_v7_gmpv() {
        let m = hub_irqs(71);
        let expected = hub::hub_int::MMU_WRV
            | hub::hub_int::MMU_PTI
            | hub::hub_int::MMU_CAP
            | hub::hub_int::TFUC
            | hub::hub_int::V7_GMPV;
        assert_eq!(m, expected);
    }

    #[test]
    fn core_irqs_v42_includes_gmpv() {
        let m = core_irqs(42);
        let expected =
            ctl::int::OUTOMEM | ctl::int::FLDONE | ctl::int::FRDONE | (1 << 7) | ctl::int::GMPV;
        assert_eq!(m, expected);
    }

    #[test]
    fn hub_irqs_v42_no_v7_gmpv() {
        let m = hub_irqs(42);
        let expected = hub::hub_int::MMU_WRV
            | hub::hub_int::MMU_PTI
            | hub::hub_int::MMU_CAP
            | hub::hub_int::TFUC;
        assert_eq!(m, expected);
        assert_eq!(
            m & hub::hub_int::V7_GMPV,
            0,
            "V7_GMPV must not be set for V3D < 71"
        );
    }

    #[test]
    fn enable_v71_write_sequence() {
        let hub = RecordingBank::new();
        let core = RecordingBank::new();
        enable(&hub, &core, 71);

        let m_c = core_irqs(71);
        let m_h = hub_irqs(71);

        let core_writes = core.writes.borrow();
        assert_eq!(core_writes.len(), 3);
        assert_eq!(core_writes[0], (ctl::V3D_CTL_INT_CLR, m_c));
        assert_eq!(core_writes[1], (ctl::V3D_CTL_INT_MSK_SET, !m_c));
        assert_eq!(core_writes[2], (ctl::V3D_CTL_INT_MSK_CLR, m_c));

        let hub_writes = hub.writes.borrow();
        assert_eq!(hub_writes.len(), 3);
        assert_eq!(hub_writes[0], (hub::V3D_HUB_INT_CLR, m_h));
        assert_eq!(hub_writes[1], (hub::V3D_HUB_INT_MSK_SET, !m_h));
        assert_eq!(hub_writes[2], (hub::V3D_HUB_INT_MSK_CLR, m_h));
    }

    #[test]
    fn enable_hub_only_is_the_hub_half_of_enable() {
        // `v3d_irq_enable` with `v3d->cores` = 0 (probe): the hub's three
        // writes of `enable`, in the same order, and nothing on a core.
        let hub = RecordingBank::new();
        enable_hub_only(&hub, 71);
        let full_hub = RecordingBank::new();
        let full_core = RecordingBank::new();
        enable(&full_hub, &full_core, 71);
        assert_eq!(*hub.writes.borrow(), *full_hub.writes.borrow());
        assert_eq!(hub.writes.borrow().len(), 3);
    }

    #[test]
    fn mask_all_then_clear_pending_v71_write_sequence() {
        // `v3d_irq_disable`'s halves (7.2 `v3d_irq.c:329-342`); the kernel
        // runs `synchronize_irq` between them, so mask_all must not clear.
        let hub = RecordingBank::new();
        let core = RecordingBank::new();
        mask_all(&hub, &core);
        assert_eq!(core.writes.borrow().len(), 1, "mask_all must not clear");
        assert_eq!(hub.writes.borrow().len(), 1, "mask_all must not clear");
        clear_pending(&hub, &core, 71);

        let m_c = core_irqs(71);
        let m_h = hub_irqs(71);

        let core_writes = core.writes.borrow();
        assert_eq!(core_writes.len(), 2);
        assert_eq!(core_writes[0], (ctl::V3D_CTL_INT_MSK_SET, u32::MAX));
        assert_eq!(core_writes[1], (ctl::V3D_CTL_INT_CLR, m_c));

        let hub_writes = hub.writes.borrow();
        assert_eq!(hub_writes.len(), 2);
        assert_eq!(hub_writes[0], (hub::V3D_HUB_INT_MSK_SET, u32::MAX));
        assert_eq!(hub_writes[1], (hub::V3D_HUB_INT_CLR, m_h));
    }

    // ---- CoreIrqEvents tests ------------------------------------------------

    #[test]
    fn core_irq_events_v71_outomem_fldone_csddone() {
        // On V3D 7.1: CSDDONE = BIT(6). GMPV = BIT(5) must NOT trigger gmp_violation.
        let intsts = ctl::int::OUTOMEM | ctl::int::FLDONE | (1 << 6);
        let ev = CoreIrqEvents::from_intsts(intsts, 71);
        assert!(ev.out_of_memory, "out_of_memory must be set");
        assert!(ev.bin_done, "bin_done must be set");
        assert!(ev.csd_done, "csd_done must be set");
        assert!(!ev.render_done, "render_done must not be set");
        assert!(
            !ev.gmp_violation,
            "gmp_violation must not fire on V3D >= 71"
        );
        // Confirm GMPV bit position (1<<5) does not alias CSDDONE(71)=(1<<6).
        let intsts_gmpv_only = ctl::int::GMPV; // BIT(5)
        let ev2 = CoreIrqEvents::from_intsts(intsts_gmpv_only, 71);
        assert!(!ev2.gmp_violation, "V3D 7.1: BIT(5) is PCTR, not GMPV");
    }

    #[test]
    fn core_irq_events_v42_gmpv_and_csddone() {
        // On V3D 4.2: CSDDONE = BIT(7), GMPV = BIT(5).
        let intsts = ctl::int::GMPV | (1 << 7);
        let ev = CoreIrqEvents::from_intsts(intsts, 42);
        assert!(ev.gmp_violation, "gmp_violation must fire on V3D < 71");
        assert!(ev.csd_done, "csd_done must be set (BIT(7) on V3D 4.2)");
        assert!(!ev.out_of_memory);
        assert!(!ev.bin_done);
        assert!(!ev.render_done);
    }

    // ---- MmuViolationKind tests ---------------------------------------------

    #[test]
    fn mmu_violation_kind_all_bits() {
        let intsts = hub::hub_int::MMU_WRV | hub::hub_int::MMU_PTI | hub::hub_int::MMU_CAP;
        let k = MmuViolationKind::from_intsts(intsts);
        assert!(k.write_violation && k.pt_invalid && k.cap_exceeded);

        let k2 = MmuViolationKind::from_intsts(hub::hub_int::MMU_PTI);
        assert!(!k2.write_violation && k2.pt_invalid && !k2.cap_exceeded);
    }

    // ---- AXI client table tests ---------------------------------------------

    #[test]
    fn v3d71_axi_client_table() {
        assert_eq!(v3d71_axi_client(0x00), Some("L2T"));
        assert_eq!(v3d71_axi_client(0x2f), Some("L2T"));
        assert_eq!(v3d71_axi_client(0x30), Some("CLE"));
        assert_eq!(v3d71_axi_client(0x38), Some("PTB"));
        assert_eq!(v3d71_axi_client(0x39), Some("PSE"));
        assert_eq!(v3d71_axi_client(0x3a), Some("CSD"));
        assert_eq!(v3d71_axi_client(0x60), Some("MMU"));
        assert_eq!(v3d71_axi_client(0x7c), Some("TFU"));
        assert_eq!(v3d71_axi_client(0x7f), Some("GMP"));
        // 0x80 & 0x7f == 0x00 -> L2T
        assert_eq!(v3d71_axi_client(0x80), Some("L2T"));
        // 0x3b is between CSD (0x3a) and TLB (0x40) — unmapped
        assert_eq!(v3d71_axi_client(0x3b), None);
    }

    /// `v3d71_axi_ids[]` (v3d_irq.c:193-203) as rows: every range non-empty,
    /// ascending and disjoint (so "first match wins" at :212-217 picks the
    /// only match), inside the `0x7F` mask (:211), names distinct — the
    /// kernel wrapper keys one counter per row and prints the row name.
    #[test]
    fn v3d71_axi_ids_rows_disjoint_ascending_named_once() {
        let mut prev_end = 0;
        for (i, row) in V3D71_AXI_IDS.iter().enumerate() {
            assert!(row.begin < row.end, "row {i} empty");
            assert!(row.begin >= prev_end, "row {i} overlaps or is out of order");
            assert!(row.end <= AXI_ID_MASK_V71 + 1, "row {i} outside the mask");
            prev_end = row.end;
            for other in &V3D71_AXI_IDS[i + 1..] {
                assert_ne!(row.client, other.client, "client {} twice", row.client);
            }
        }
    }

    /// The table answers as an independent `match` over the same ranges, for
    /// every masked ID and for aliases above the mask.
    #[test]
    fn v3d71_axi_client_table_equals_an_independent_match() {
        fn client_by_match(axi_id: u32) -> Option<&'static str> {
            match axi_id & 0x7f {
                0x00..=0x2f => Some("L2T"),
                0x30..=0x37 => Some("CLE"),
                0x38 => Some("PTB"),
                0x39 => Some("PSE"),
                0x3a => Some("CSD"),
                0x40..=0x5f => Some("TLB"),
                0x60..=0x6f => Some("MMU"),
                0x7c..=0x7d => Some("TFU"),
                0x7f => Some("GMP"),
                _ => None,
            }
        }
        for id in (0..=0x1ff).chain([0xffff_ff38, u32::MAX]) {
            assert_eq!(v3d71_axi_client(id), client_by_match(id), "axi_id {id:#x}");
            let by_row = v3d71_axi_client_row(id).map(|r| V3D71_AXI_IDS[r].client);
            assert_eq!(by_row, client_by_match(id), "row of axi_id {id:#x}");
        }
    }

    #[test]
    fn v3d4x_axi_client_table() {
        assert_eq!(v3d4x_axi_client(0x00), Some("L2T"));
        assert_eq!(v3d4x_axi_client(0x20), Some("PTB"));
        assert_eq!(v3d4x_axi_client(0x40), Some("PSE"));
        assert_eq!(v3d4x_axi_client(0x60), Some("TLB"));
        assert_eq!(v3d4x_axi_client(0x80), Some("CLE"));
        assert_eq!(v3d4x_axi_client(0xa0), Some("TFU"));
        assert_eq!(v3d4x_axi_client(0xc0), Some("MMU"));
        assert_eq!(v3d4x_axi_client(0xe0), Some("GMP"));
        // 0x21 is between PTB (0x20) and PSE (0x40) — unmapped
        assert_eq!(v3d4x_axi_client(0x21), None);
    }

    // ---- handle_core / handle_hub integration tests -------------------------

    #[test]
    fn handle_core_reads_intsts_and_acks() {
        extern crate std;
        use crate::pigra_regs::ctl;
        use pigra_test_bank::StatefulBank;
        use std::collections::HashMap;

        let intsts_val: u32 = ctl::int::OUTOMEM | ctl::int::FLDONE | (1 << 6);
        let mut init = HashMap::new();
        init.insert(ctl::V3D_CTL_INT_STS, intsts_val);
        let bank = StatefulBank::new(init, |_state, _off, cur, _idx| cur);

        let events = handle_core(&bank, 71);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "exactly one write (INT_CLR)");
        assert_eq!(writes[0], (ctl::V3D_CTL_INT_CLR, intsts_val));
        assert_eq!(events, CoreIrqEvents::from_intsts(intsts_val, 71));
    }

    /// Upstream signals the TFU fence before it touches the MMU registers
    /// (v3d_irq.c:169-172, then :174-207): the status read must not take them.
    #[test]
    fn handle_hub_leaves_the_mmu_registers_to_the_caller() {
        use pigra_test_bank::StatefulBank;
        use std::collections::HashMap;

        let intsts = hub::hub_int::TFUC | hub::hub_int::MMU_PTI;
        let bank = StatefulBank::new(
            HashMap::from([(hub::V3D_HUB_INT_STS, intsts)]),
            |_state, offset, cur, _idx| {
                assert_eq!(offset, hub::V3D_HUB_INT_STS, "only the status is read");
                cur
            },
        );
        let events = handle_hub(&bank, 71);
        assert!(events.tfu_done);
        assert!(events.mmu.pt_invalid);
        assert_eq!(*bank.writes.borrow(), [(hub::V3D_HUB_INT_CLR, intsts)]);
    }

    #[test]
    fn handle_hub_no_mmu() {
        extern crate std;
        use crate::pigra_regs::hub;
        use pigra_test_bank::StatefulBank;
        use std::collections::HashMap;

        let mut init = HashMap::new();
        init.insert(hub::V3D_HUB_INT_STS, hub::hub_int::TFUC);
        let bank = StatefulBank::new(init, |_state, _off, cur, _idx| cur);

        let events = handle_hub(&bank, 71);
        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 1, "only HUB_INT_CLR write, no MMU writes");
        assert_eq!(writes[0], (hub::V3D_HUB_INT_CLR, hub::hub_int::TFUC));
        assert!(events.tfu_done);
        assert!(!events.mmu.any());
        assert!(!events.gmp_violation_v7);
    }

    #[test]
    fn handle_hub_mmu_pt_invalid_pi5() {
        extern crate std;
        use crate::pigra_regs::{hub, mmu};
        use pigra_test_bank::StatefulBank;
        use std::collections::HashMap;

        let mmu_ctl_val: u32 = 0x0001_0001;
        let mut init = HashMap::new();
        init.insert(hub::V3D_HUB_INT_STS, hub::hub_int::MMU_PTI);
        init.insert(mmu::V3D_MMU_VIO_ID, 0x65_u32);
        init.insert(mmu::V3D_MMU_VIO_ADDR, 0x1234_u32);
        init.insert(mmu::V3D_MMU_CTL, mmu_ctl_val);
        let bank = StatefulBank::new(init, |_state, _off, cur, _idx| cur);

        // va_width = 32: shift is (32 - 32) = 0, so vio_addr = 0x1234.
        let events = handle_hub(&bank, 71);
        assert!(events.mmu.any());
        let vio = read_mmu_violation(&bank, 71, 32, events.mmu);

        let writes = bank.writes.borrow();
        assert_eq!(writes.len(), 2, "HUB_INT_CLR + MMU_CTL ack");
        assert_eq!(writes[0], (hub::V3D_HUB_INT_CLR, hub::hub_int::MMU_PTI));
        assert_eq!(writes[1], (mmu::V3D_MMU_CTL, mmu_ctl_val));

        assert!(vio.kind.pt_invalid);
        assert!(!vio.kind.write_violation);
        assert!(!vio.kind.cap_exceeded);
        assert_eq!(vio.axi_id, 0x65);
        assert_eq!(vio.vio_addr, 0x1234);
        // 0x65 & 0x7f = 0x65 -> in MMU range [0x60, 0x70)
        assert_eq!(vio.client, Some("MMU"));
        assert!(!events.tfu_done);
        assert!(!events.gmp_violation_v7);
    }

    // ---- v3d_hub_irq report line (v3d_irq.c:232-239) ------------------------

    /// The PTB writing tile state to V3D address 0. Expected text = upstream's
    /// format expanded by hand: "MMU error from client %s (0x%x) at 0x%llx%s%s%s" with
    /// ("PTB", 0x38, 0, "", ", pte invalid", "").
    #[test]
    fn mmu_violation_line_ptb_at_zero_matches_upstream_format() {
        extern crate std;
        use std::format;
        let vio = MmuViolation {
            kind: MmuViolationKind::from_intsts(hub::hub_int::MMU_PTI),
            axi_id: 0x38,
            vio_addr: 0,
            client: v3d71_axi_client(0x38),
        };
        assert_eq!(
            format!("{vio}"),
            "MMU error from client PTB (0x38) at 0x0, pte invalid"
        );
    }

    /// Unknown ID prints upstream's `?` (v3d_irq.c:204); every kind bit adds
    /// its suffix in upstream's order WRV, PTI, CAP (:234-239); hex is
    /// lower-case like `%x`/`%llx`.
    #[test]
    fn mmu_violation_line_unknown_client_all_kinds() {
        extern crate std;
        use std::format;
        let all = hub::hub_int::MMU_WRV | hub::hub_int::MMU_PTI | hub::hub_int::MMU_CAP;
        let vio = MmuViolation {
            kind: MmuViolationKind::from_intsts(all),
            axi_id: 0x3b,
            vio_addr: 0xAB_CDEF_0000,
            client: v3d71_axi_client(0x3b),
        };
        assert_eq!(
            format!("{vio}"),
            "MMU error from client ? (0x3b) at 0xabcdef0000, write violation, \
             pte invalid, cap exceeded"
        );
    }

    /// End to end through the decode: the raw `VIO_ID` is printed masked
    /// (0xB8 & 0x7F = 0x38, v3d_irq.c:211) and `VIO_ADDR` shifted by
    /// `va_width - 32` (:178-179).
    #[test]
    fn handle_hub_line_uses_masked_id_and_shifted_addr() {
        extern crate std;
        use crate::pigra_regs::{hub, mmu};
        use pigra_test_bank::StatefulBank;
        use std::collections::HashMap;
        use std::format;

        let mut init = HashMap::new();
        init.insert(hub::V3D_HUB_INT_STS, hub::hub_int::MMU_PTI);
        init.insert(mmu::V3D_MMU_VIO_ID, 0xB8_u32);
        init.insert(mmu::V3D_MMU_VIO_ADDR, 0x0123_4567_u32);
        let bank = StatefulBank::new(init, |_state, _off, cur, _idx| cur);

        // va_width = 36: VIO_ADDR << 4.
        let vio = read_mmu_violation(&bank, 71, 36, handle_hub(&bank, 71).mmu);
        assert_eq!(
            format!("{vio}"),
            "MMU error from client PTB (0x38) at 0x12345670, pte invalid"
        );
        assert_eq!(
            v3d71_axi_client_row(vio.axi_id).map(|r| V3D71_AXI_IDS[r].client),
            Some("PTB")
        );
    }
}
