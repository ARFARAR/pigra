/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_LIVE_SHIM_H
#define PIGRA_V3D_LIVE_SHIM_H

/* Liveness gate for the v3d fops (see live_shim.c). */

struct drm_device;
struct file;
struct inode;

/* drm_dev_enter shape: SRCU index (>= 0, read side held) when @dev is the
 * live device, else -ENODEV with nothing held.
 */
int pigra_v3d_live_enter(const struct drm_device *dev);
/* drm_dev_exit shape: drops the read side taken by pigra_v3d_live_enter. */
void pigra_v3d_live_exit(int idx);

/* fops.unlocked_ioctl: drm_ioctl for the live device, -ENODEV otherwise;
 * the read side is held across the call for every ioctl but the core
 * syncobj ones (../common/ioctl_gate.h).
 */
long pigra_v3d_ioctl(struct file *filp, unsigned int cmd, unsigned long arg);
#ifdef CONFIG_COMPAT
/* fops.compat_ioctl: drm_compat_ioctl, same gate. */
long pigra_v3d_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg);
#endif
/* fops.release: drm_release inside the SRCU read side, never refused. */
int pigra_v3d_release(struct inode *inode, struct file *filp);

/* Probe: publish @dev as the live device before registering it. */
void pigra_v3d_live_revive(struct drm_device *dev);
/* Teardown: no device is live, then wait out every reader. */
void pigra_v3d_live_kill(void);
/* Cumulative count of ioctls refused by pigra_v3d_ioctl and
 * pigra_v3d_compat_ioctl.
 */
int pigra_v3d_live_ioctl_after_dead(void);

#endif /* PIGRA_V3D_LIVE_SHIM_H */
