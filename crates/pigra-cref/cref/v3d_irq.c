/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the V3D interrupt decode: the per-bit tests of `v3d_irq` and
 * the MMU arm of `v3d_hub_irq` from Linux 7.4 drivers/gpu/drm/v3d/v3d_irq.c.
 *
 * Upstream has no separate decode function; the tests are inline in the
 * handlers. `pigra_drm::irq::CoreIrqEvents::from_intsts` and
 * `MmuViolationKind::from_intsts` hold the same tests in Rust. The functions
 * here return a packed u32 so that the two sides compare without passing a
 * struct by value over FFI.
 */

#include <stdint.h>

/* v3d_regs.h:283-290. CSDDONE is BIT(6) on V3D 7.1 and later, BIT(7) before. */
#define V3D_INT_FRDONE		((uint32_t)(1u << 0))
#define V3D_INT_FLDONE		((uint32_t)(1u << 1))
#define V3D_INT_OUTOMEM		((uint32_t)(1u << 2))
#define V3D_INT_GMPV		((uint32_t)(1u << 5))
#define V3D_INT_CSDDONE(ver)	((uint32_t)(((ver) >= 71) ? (1u << 6) : (1u << 7)))
#define V3D_GEN_71		71u

/* v3d_regs.h:69-71 */
#define V3D_HUB_INT_MMU_WRV	((uint32_t)(1u << 5))
#define V3D_HUB_INT_MMU_PTI	((uint32_t)(1u << 4))
#define V3D_HUB_INT_MMU_CAP	((uint32_t)(1u << 3))

/* The packed result: the bits follow the field order of
 * `pigra_drm::irq::CoreIrqEvents`. This is a format of the tests, not of the
 * kernel. */
#define CREF_CORE_OUT_OF_MEMORY	((uint32_t)(1u << 0))
#define CREF_CORE_BIN_DONE	((uint32_t)(1u << 1))
#define CREF_CORE_RENDER_DONE	((uint32_t)(1u << 2))
#define CREF_CORE_CSD_DONE	((uint32_t)(1u << 3))
#define CREF_CORE_GMP_VIOLATION	((uint32_t)(1u << 4))

/* The same for `MmuViolationKind`. */
#define CREF_MMU_WRITE_VIOLATION ((uint32_t)(1u << 0))
#define CREF_MMU_PT_INVALID	((uint32_t)(1u << 1))
#define CREF_MMU_CAP_EXCEEDED	((uint32_t)(1u << 2))

/*
 * The decode block of `v3d_irq` (v3d_irq.c:117-146). The read and the
 * acknowledge before it (:112-115) are left out. The GMP violation arm is for
 * V3D < 7.1 only (:145).
 */
uint32_t pigra_cref_v3d_core_irq_events(uint32_t intsts, uint32_t ver)
{
	uint32_t out = 0;

	if (intsts & V3D_INT_OUTOMEM)
		out |= CREF_CORE_OUT_OF_MEMORY;
	if (intsts & V3D_INT_FLDONE)
		out |= CREF_CORE_BIN_DONE;
	if (intsts & V3D_INT_FRDONE)
		out |= CREF_CORE_RENDER_DONE;
	if (intsts & V3D_INT_CSDDONE(ver))
		out |= CREF_CORE_CSD_DONE;
	if (ver < V3D_GEN_71 && (intsts & V3D_INT_GMPV))
		out |= CREF_CORE_GMP_VIOLATION;

	return out;
}

/* The violation bits tested in `v3d_hub_irq` (v3d_irq.c:174-176, :234-239). */
uint32_t pigra_cref_v3d_mmu_violation_kind(uint32_t intsts)
{
	uint32_t out = 0;

	if (intsts & V3D_HUB_INT_MMU_WRV)
		out |= CREF_MMU_WRITE_VIOLATION;
	if (intsts & V3D_HUB_INT_MMU_PTI)
		out |= CREF_MMU_PT_INVALID;
	if (intsts & V3D_HUB_INT_MMU_CAP)
		out |= CREF_MMU_CAP_EXCEEDED;

	return out;
}


#include <stddef.h>
#include <stdio.h>

typedef uint32_t u32;
typedef uint64_t u64;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

/*
 * The MMU arm of `v3d_hub_irq` for `v3d->ver >= V3D_GEN_71`,
 * v3d_irq.c:177-239. The two register reads (:177-179) are the arguments
 * `vio_id` and `vio_addr_reg`; `drm_dbg(&v3d->drm, fmt, ...)` (:232) is
 * `snprintf(buf, len, fmt, ...)` with the same format string, its trailing
 * "\n" included. The MMU_CTL write-back (:206) is left out. Returns the value
 * of snprintf.
 */
int pigra_cref_v3d71_mmu_error_line(u32 intsts, u32 vio_id, u32 vio_addr_reg,
				    u32 va_width, char *buf, size_t len)
{
	u32 axi_id = vio_id;
	u64 vio_addr = ((u64)vio_addr_reg <<
			(va_width - 32));
	static const struct {
		u32 begin;
		u32 end;
		const char *client;
	} v3d71_axi_ids[] = {
		{0x00, 0x30, "L2T"},
		{0x30, 0x38, "CLE"},
		{0x38, 0x39, "PTB"},
		{0x39, 0x3A, "PSE"},
		{0x3A, 0x3B, "CSD"},
		{0x40, 0x60, "TLB"},
		{0x60, 0x70, "MMU"},
		{0x7C, 0x7E, "TFU"},
		{0x7F, 0x80, "GMP"},
	};
	const char *client = "?";
	size_t i;

	axi_id = axi_id & 0x7F;
	for (i = 0; i < ARRAY_SIZE(v3d71_axi_ids); i++) {
		if (axi_id >= v3d71_axi_ids[i].begin &&
		    axi_id < v3d71_axi_ids[i].end) {
			client = v3d71_axi_ids[i].client;
			break;
		}
	}

	return snprintf(buf, len, "MMU error from client %s (0x%x) at 0x%llx%s%s%s\n",
		client, axi_id, (long long)vio_addr,
		((intsts & V3D_HUB_INT_MMU_WRV) ?
		 ", write violation" : ""),
		((intsts & V3D_HUB_INT_MMU_PTI) ?
		 ", pte invalid" : ""),
		((intsts & V3D_HUB_INT_MMU_CAP) ?
		 ", cap exceeded" : ""));
}
