/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PIGRA_V3D_WQ_SHIM_H
#define PIGRA_V3D_WQ_SHIM_H

struct workqueue_struct;

/* Returns the kernel's default per-CPU system workqueue, `system_percpu_wq`:
 * the queue `schedule_work()` posts to (7.2 include/linux/workqueue.h:762), and
 * therefore the queue upstream v3d's binner-overflow work runs on
 * (`schedule_work(&v3d->overflow_mem_work)`, v3d_irq.c:123). Rust in 7.4 names
 * the same queue with `kernel::workqueue::system_percpu()`; 7.2 had only
 * `system()`, the deprecated `system_wq`.
 *
 * Never NULL after `workqueue_init_early()`, which runs long before any
 * module probe.
 */
struct workqueue_struct *pigra_v3d_wq_system_percpu(void);

#endif
