// SPDX-License-Identifier: GPL-2.0
/*
 * Liveness gate for the v3d fops: the shape of drm_dev_unplug (7.2
 * drm_drv.c:505-512; its first call, drm_dev_synchronize_unplug :483-493,
 * sets unplugged, then synchronize_srcu) around the module's own SRCU. The
 * device is unregistered as upstream v3d unregisters it, with
 * drm_dev_unregister (7.4 v3d_drv.c:474; kernel/v3d/drm.rs
 * `V3dDrmRegistration`), which never sets `unplugged` (7.4
 * drm_drv.c:1175-1195), so drm_ioctl alone would still enter our ioctls after
 * teardown freed the module statics.
 *
 * Unbind order (7.4 drivers/base/dd.c:596-598): post_unbind_rust drops the
 * driver data (PinnedDrop, teardown_device) before devres_release_all.
 * teardown_device first unregisters the DRM device as upstream's remove does,
 * before the final pm_runtime_suspend (7.4 v3d_drv.c:472-476), then calls
 * `pigra_v3d_live_kill`. An fd opened before the unbind stays open while the
 * statics are freed, and its ioctls meet this gate. `pigra_v3d_live_revive`
 * publishes the new device right before probe registers it.
 *
 * The live device is a pointer, not a bool: an fd of the previous bind keeps
 * its drm_device alive (drm_file holds a drm_dev ref), so after a rebind its
 * ioctls still compare unequal and keep failing with ENODEV instead of
 * reaching the new bind's statics with the old bind's GEM objects (deviation
 * DEV-91).
 *
 * Every ioctl is admitted through the gate, but the core syncobj ones leave
 * it before the call (../common/ioctl_gate.h): they reach no module static
 * that teardown frees or rewrites (they read only the feature bits of the
 * drm_driver mirror, PIGRA_V3D_DRIVER_MIRROR, written once at first probe).
 * Held across their waits, the read side would be a lock lockdep forbids
 * there (drm_syncobj.c:1062), and the unbind would wait as long as the
 * caller's deadline.
 */
#include <linux/atomic.h>
#include <linux/compiler.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/srcu.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include "live_shim.h"
#include "../common/ioctl_gate.h"

DEFINE_STATIC_SRCU(pigra_v3d_live_srcu);

/* The bound drm_device; NULL outside [revive, kill). Compared, never
 * dereferenced.
 */
static struct drm_device *pigra_v3d_live_dev;

/* Ioctls refused because their device is not live. */
static atomic_t pigra_v3d_ioctl_after_dead = ATOMIC_INIT(0);

/*
 * drm_dev_enter (drm_drv.c:453-464) for our gate: returns the SRCU index
 * (>= 0) with the read side held when @dev is the live device, else -ENODEV
 * with nothing held. Pair every success with pigra_v3d_live_exit().
 */
int pigra_v3d_live_enter(const struct drm_device *dev)
{
	int idx = srcu_read_lock(&pigra_v3d_live_srcu);

	if (READ_ONCE(pigra_v3d_live_dev) != dev) {
		srcu_read_unlock(&pigra_v3d_live_srcu, idx);
		return -ENODEV;
	}
	return idx;
}
EXPORT_SYMBOL_GPL(pigra_v3d_live_enter);

/* drm_dev_exit (drm_drv.c:473-476). */
void pigra_v3d_live_exit(int idx)
{
	srcu_read_unlock(&pigra_v3d_live_srcu, idx);
}
EXPORT_SYMBOL_GPL(pigra_v3d_live_exit);

/* fops.unlocked_ioctl: drm_ioctl (drm_ioctl.c:850) refuses only unplugged
 * devices; this refuses every device that is not the live one. The drm_file
 * and its minor are those drm_ioctl itself resolves (drm_ioctl.c:837, :848).
 */
long pigra_v3d_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct drm_file *file_priv = filp->private_data;
	int idx = pigra_v3d_live_enter(file_priv->minor->dev);
	long ret;

	if (idx < 0) {
		atomic_inc(&pigra_v3d_ioctl_after_dead);
		return idx;
	}
	/* Admitted above, run with nothing held: the enter-and-leave of
	 * drm_dev_is_unplugged (drm_drv.h:502-512).
	 */
	if (pigra_ioctl_is_core_syncobj(cmd)) {
		pigra_v3d_live_exit(idx);
		return drm_ioctl(filp, cmd, arg);
	}
	ret = drm_ioctl(filp, cmd, arg);
	pigra_v3d_live_exit(idx);
	return ret;
}
EXPORT_SYMBOL_GPL(pigra_v3d_ioctl);

#ifdef CONFIG_COMPAT
/*
 * fops.compat_ioctl. DRM_GEM_FOPS in v3d_drm_fops (v3d_drv.c:240-244) fills it
 * with drm_compat_ioctl (drm_gem.h:479); left NULL, the VFS answers -ENOTTY to
 * every ioctl of a 32-bit process (fs/ioctl.c:694-697). The same gate as
 * pigra_v3d_ioctl, in xe's shape (xe_device.c:237-253): drm_compat_ioctl
 * reaches drm_ioctl, or for the core ioctls it translates drm_ioctl_kernel
 * directly (drm_ioc32.c:375-388), so the whole call sits inside the read side,
 * except for the core syncobj ioctls, which leave it as in pigra_v3d_ioctl (no
 * compat routine translates them, ../common/ioctl_gate.h). Every v3d ioctl is
 * DRM_COMMAND_BASE and up and goes to drm_ioctl untranslated
 * (drm_ioc32.c:375-376); its structs use only fixed-width __u8/__u32/__u64
 * fields and explicit padding, so armhf and arm64 share one layout.
 */
long pigra_v3d_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	struct drm_file *file_priv = filp->private_data;
	int idx = pigra_v3d_live_enter(file_priv->minor->dev);
	long ret;

	if (idx < 0) {
		atomic_inc(&pigra_v3d_ioctl_after_dead);
		return idx;
	}
	/* As in pigra_v3d_ioctl. */
	if (pigra_ioctl_is_core_syncobj(cmd)) {
		pigra_v3d_live_exit(idx);
		return drm_compat_ioctl(filp, cmd, arg);
	}
	ret = drm_compat_ioctl(filp, cmd, arg);
	pigra_v3d_live_exit(idx);
	return ret;
}
EXPORT_SYMBOL_GPL(pigra_v3d_compat_ioctl);
#endif

/* fops.release: never refused (the drm_file must be freed whatever the
 * device state), only bracketed, so pigra_v3d_live_kill waits for a release
 * already inside PigraV3dFile's drop. The drop itself re-enters the gate for
 * the device it belongs to before touching a module static.
 */
int pigra_v3d_release(struct inode *inode, struct file *filp)
{
	int idx = srcu_read_lock(&pigra_v3d_live_srcu);
	int ret = drm_release(inode, filp);

	srcu_read_unlock(&pigra_v3d_live_srcu, idx);
	return ret;
}
EXPORT_SYMBOL_GPL(pigra_v3d_release);

/* Probe, right before the device is registered with userspace. */
void pigra_v3d_live_revive(struct drm_device *dev)
{
	WRITE_ONCE(pigra_v3d_live_dev, dev);
}
EXPORT_SYMBOL_GPL(pigra_v3d_live_revive);

/*
 * drm_dev_synchronize_unplug's two steps (drm_drv.c:491-492; drm_dev_unplug
 * calls it first, :507). After this returns no ioctl that can reach a pigra
 * static teardown frees, no release and no gated GEM free that started
 * before it is still running (synchronize_srcu waits for every read-side
 * section that began before it, srcutree.c:1525-1574), and every later one
 * sees a dead device. A core syncobj ioctl admitted before it may still be
 * running, outside any section (../common/ioctl_gate.h): it reads no static that teardown frees, so this does not wait for it.
 */
void pigra_v3d_live_kill(void)
{
	WRITE_ONCE(pigra_v3d_live_dev, NULL);
	synchronize_srcu(&pigra_v3d_live_srcu);
}
EXPORT_SYMBOL_GPL(pigra_v3d_live_kill);

/* Cumulative over the module's life, printed by teardown and by probe. */
int pigra_v3d_live_ioctl_after_dead(void)
{
	return atomic_read(&pigra_v3d_ioctl_after_dead);
}
EXPORT_SYMBOL_GPL(pigra_v3d_live_ioctl_after_dead);
