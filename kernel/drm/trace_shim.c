// SPDX-License-Identifier: GPL-2.0
/*
 * Scanout address trace, a diagnostic build only.
 *
 * Writes the DMA address of each plane the flush programs into the ftrace
 * ring buffer, so that it can be matched offline against the buffers another
 * device (the HEVC decoder) writes at that time.
 *
 * trace_printk() is cheap enough for the flush path and shares its timeline
 * with every other trace event. It prints the kernel's debug banner, which is
 * harmless in such a build.
 *
 * The decoder and the display sit behind different IOMMUs and name the same
 * page with different addresses, so the event also carries the physical
 * address, translated through the display's own domain.
 *
 * The Makefile links this file and compiles its one Rust caller in
 * plane_update.rs only under `make ... PIGRA_TRACE=1`. The constant format
 * below lands in __trace_printk_fmt, and loading a module with that section
 * turns on kernel debug tracing at insmod whether or not the call ever runs
 * (the Makefile comment cites the code), so the default module must not
 * contain this object.
 */

#include <linux/device.h>
#include <linux/iommu.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/types.h>

int pigra_foreign_node_get_device(const char *compatible, struct device **out);
void pigra_foreign_node_put_device(struct device *dev);

/*
 * Device whose IOMMU domain the display list addresses live in: the DRM
 * device is the HVS platform device, and imported framebuffers are mapped for
 * it. Looked up on first use, so probe has nothing to pass here.
 */
static struct device *pigra_trace_dev;

static u64 pigra_trace_phys(u64 addr)
{
	struct iommu_domain *domain;
	struct device *dev;

	if (!pigra_trace_dev) {
		if (pigra_foreign_node_get_device("brcm,bcm2712-hvs", &dev) != 0)
			return 0;
		/*
		 * The lookup's reference is dropped at once. The pointer stays
		 * valid without it: it is the HVS device pigra_drm is bound to,
		 * and the flush that calls this runs only while that binding
		 * holds the device.
		 */
		pigra_foreign_node_put_device(dev);
		pigra_trace_dev = dev;
	}

	domain = iommu_get_domain_for_dev(pigra_trace_dev);
	if (!domain)
		return addr;	/* no IOMMU: the address already is physical */

	return (u64)iommu_iova_to_phys(domain, (dma_addr_t)addr);
}

/*
 * Emit one scanout address event. `tag` names the plane, so that a parser can
 * follow each plane's buffers; `addr` is the DMA address programmed into the
 * display list, `phys` the address to compare with other devices' events.
 */
void pigra_drm_trace_scanout(u32 tag, u64 addr)
{
	trace_printk("scanout tag=%u iova=%llx phys=%llx\n", tag,
		     (unsigned long long)addr,
		     (unsigned long long)pigra_trace_phys(addr));
}
EXPORT_SYMBOL_GPL(pigra_drm_trace_scanout);
