// SPDX-License-Identifier: GPL-2.0
/*
 * The system per-CPU workqueue (wq_shim.h).
 */
#include <linux/workqueue.h>
#include "wq_shim.h"

struct workqueue_struct *pigra_v3d_wq_system_percpu(void)
{
	/* `system_percpu_wq` is what `schedule_work()` uses (7.2
	 * include/linux/workqueue.h:762) and what upstream v3d's
	 * `v3d_overflow_mem_work` therefore runs on (v3d_irq.c:123).
	 */
	return system_percpu_wq;
}
EXPORT_SYMBOL_GPL(pigra_v3d_wq_system_percpu);
