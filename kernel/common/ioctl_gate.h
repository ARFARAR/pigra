/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_COMMON_IOCTL_GATE_H
#define PIGRA_COMMON_IOCTL_GATE_H

/*
 * The ioctls a liveness gate admits but does not hold. Shared by pigra_v3d
 * (kernel/v3d/live_shim.c) and pigra_drm (kernel/drm/modeset_shim.c), whose
 * unlocked_ioctl/compat_ioctl wrappers bracket drm_ioctl with an SRCU read
 * side so that teardown's synchronize_srcu waits out every ioctl that can
 * still reach a module static it frees.
 *
 * Why the core syncobj ioctls must not run inside that read side:
 *  - lockdep counts it as a held lock (srcu_read_lock -> srcu_lock_acquire,
 *    srcu.h:247-250, srcu.h:358-367), and the syncobj waits refuse to wait
 *    for userspace with any lock held: drm_syncobj_array_wait_timeout
 *    asserts lockdep_assert_none_held_once() under WAIT_FOR_SUBMIT or
 *    WAIT_AVAILABLE (drm_syncobj.c:1059-1063), drm_syncobj_find_fence does
 *    the same for TRANSFER (drm_syncobj.c:464-471);
 *  - the wait lasts as long as the caller asks (an absolute deadline, up to
 *    MAX_SCHEDULE_TIMEOUT - 1: drm_syncobj.c:1214-1237), and WAIT_FOR_SUBMIT
 *    on a point nobody submits to never ends early (drm_syncobj.c:1095-1099,
 *    :1131-1135). After an unbind nobody can submit, so the unbind would
 *    sleep in synchronize_srcu until the waiter is killed or times out.
 *
 * Why running them unheld is sound:
 *  1. Dispatch. drm_ioctl sends a nr in [DRM_COMMAND_BASE, DRM_COMMAND_END)
 *     to the driver's table and any other nr of type DRM_IOCTL_BASE to the
 *     core table (drm_ioctl.c:853-872), which binds the nrs below to the
 *     drm_syncobj_*_ioctl handlers (drm_ioctl.c:718-741). They all lie above
 *     DRM_COMMAND_END (uapi drm.h:1260-1315; asserted below), so no driver
 *     table can own one. drm_compat_ioctl hands every nr past its own table,
 *     which ends at 0x3a (0xb8 on x86), to drm_ioctl untranslated
 *     (drm_ioc32.c:333-347, drm_ioc32.c:375-376).
 *  2. Callees. drm_syncobj.c calls no drm_driver hook and no GEM or KMS
 *     function: it reads dev->driver->driver_features through
 *     drm_core_check_feature (drm_drv.h:525-531) and otherwise works on the
 *     drm_file's syncobj xarray and on refcounted drm_syncobj and dma_fence
 *     objects. The only pigra state it can reach is through a fence's
 *     dma_fence_ops. SYNCOBJ_WAIT and SYNCOBJ_TIMELINE_WAIT also reach
 *     set_deadline on every fence they wait on when the caller sets
 *     DRM_SYNCOBJ_WAIT_FLAGS_WAIT_DEADLINE (drm_syncobj.c:1333-1334,
 *     :1377-1378 -> :1142 -> dma-fence.c:1035-1036).
 *     - pigra_v3d hands out only drm_sched finished fences (kernel/v3d/
 *       sched_shim.c pigra_v3d_submit), whose ops are gpu-sched.ko's
 *       (sched_fence.c:189-194): get_driver_name returns a constant;
 *       get_timeline_name reads fence->sched->name (sched_fence.c:92-96),
 *       reached only for an unsignalled fence since 7.4 (a signalled one
 *       gets "signaled-timeline", dma-fence.c:1225), whose job holds the
 *       device and so its drmm schedulers (kernel/v3d/sched_shim.c; the
 *       RCU window drm_sched_fini's doc names, sched_main.c:1217-1220, is
 *       upstream v3d's too); set_deadline
 *       takes the fence's own lock (sched_fence.c:219, :233-234) and
 *       forwards the hint to its parent (:178-180); release puts the
 *       scheduled fence (:149) and, with it, the parent (:134).
 *     - That parent is a pigra_v3d hardware fence, pigra_v3d_fence_ops
 *       (kernel/v3d/fence_shim.c): get_driver_name and get_timeline_name,
 *       which read the fence itself, and no signaled, enable_signaling,
 *       wait, release or set_deadline op, so the hint stops there, as
 *       upstream's (v3d_fence.c:47-50).
 *     - pigra_drm makes no fence, as vc4 makes none.
 *     A fence op added to a pigra table must reach no per-bind or module
 *     state, or this exemption is proved again. The pigra table uses the
 *     inline lock (deviation DEV-6), and a signalled fence of
 *     it drops the ops altogether (dma-fence.c:373-375).
 *  3. Lifetimes. The drm_file, its minor and the drm_device stay allocated
 *     while the file is open (drm_minor_acquire takes a device reference,
 *     drm_drv.c:241-248); the ioctl holds the file (fs/ioctl.c:585, :641);
 *     and the file pins its module: its f_op is the driver's fops, owner
 *     THIS_MODULE (drm_drv.c:1230), put only by the last fput
 *     (fs/file_table.c:517). A fence of the other pigra module is not this
 *     gate's to keep: a signalled one references no module memory.
 * Admission does not change: the wrappers still enter the gate first and
 * refuse a dead device; they only leave it before the call — the
 * enter-and-leave of drm_dev_is_unplugged (drm_drv.h:502-512) that is
 * drm_ioctl's own entry check (drm_ioctl.c:850-851). An ioctl admitted just
 * before teardown runs to completion on the refcounted objects above.
 * Upstream holds nothing either: v3d and vc4 put drm_ioctl straight into
 * their fops (v3d_drv.c:240-244, vc4_drv.c:193; drm_gem.h:478), and xe
 * brackets it with a runtime-PM reference, not a lock (xe_device.c:220-235).
 *
 * Everything else stays inside the read side: driver ioctls reach the
 * module statics, and the other core ioctls reach driver hooks (GEM_CLOSE
 * the GEM free/close, PRIME_* the prime import/export, WAIT_VBLANK and
 * MODE_* the KMS hooks). A wait inside the read side must be bounded or
 * interruptible: the unbind waits for it.
 */

#include <linux/build_bug.h>
#include <linux/types.h>
#include <drm/drm.h>
#include <drm/drm_ioctl.h>

/* SYNCOBJ_CREATE has the family's lowest nr (0xBF, uapi drm.h:1260). */
static_assert(DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_CREATE) >= DRM_COMMAND_END);

/* True iff drm_ioctl dispatches @cmd to a drm_syncobj.c handler. Keyed on
 * the nr, as drm_ioctl is (drm_ioctl.c:841, :871), so every size a caller
 * encodes for the same ioctl takes the same path.
 */
static inline bool pigra_ioctl_is_core_syncobj(unsigned int cmd)
{
	if (DRM_IOCTL_TYPE(cmd) != DRM_IOCTL_BASE)
		return false;
	switch (DRM_IOCTL_NR(cmd)) {
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_CREATE):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_DESTROY):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_HANDLE_TO_FD):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_FD_TO_HANDLE):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_WAIT):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_RESET):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_SIGNAL):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_TIMELINE_WAIT):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_QUERY):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_TRANSFER):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_TIMELINE_SIGNAL):
	case DRM_IOCTL_NR(DRM_IOCTL_SYNCOBJ_EVENTFD):
		return true;
	default:
		return false;
	}
}

#endif /* PIGRA_COMMON_IOCTL_GATE_H */
