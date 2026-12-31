# Differences from the in-tree drivers

> **Note on the numbers.** The DEV numbers are an internal reference. They matter only to the author, for further work on
> these points. Comments in the code use the same numbers (`deviation DEV-<n>`). Gaps between them are normal: a number is
> not used again after its difference is gone.

The four modules replace these drivers of the Raspberry Pi kernel (`rpi-7.4.y`, Linux 7.4.0) on a Raspberry Pi 5:

| Module | Name in the tables | Replaces |
|---|---|---|
| `pigra_iommu` | iommu | `bcm2712-iommu` |
| `pigra_drm` | drm | `vc4` (display: HVS, pixel valves, HDMI) |
| `pigra_v3d` | v3d | `v3d` (3D and compute) |
| `pigra_hevc` | hevc | `rpi-hevc-dec` (HEVC decoder) |

They are meant to behave like the C drivers. This file lists every place where they deliberately do not, grouped by what the
difference means, and what is missing. Any other difference is a bug. The list was last checked against the source of
Linux 7.4.0, in both directions, on 31 December 2026.

| Group | Differences |
|---|---|
| [1. Avoids a problem of the C driver, confirmed](#1-avoids-a-problem-of-the-c-driver-confirmed) | 7 |
| [2. Avoids a problem of the C driver, found by reading the code](#2-avoids-a-problem-of-the-c-driver-found-by-reading-the-code) | 34 |
| [3. Faster](#3-faster) | 1 |
| [4. A compromise of pigra](#4-a-compromise-of-pigra) | 17 |
| [5. No effect on the function](#5-no-effect-on-the-function) | 35 |
| All | 94 |

What has no number is in [6. Missing or weaker, without a number](#6-missing-or-weaker-without-a-number) and [7. Outside the scope](#7-outside-the-scope).

"The C driver" is the in-tree driver of Linux 7.4.0, and `file.c:line` is a line of that version. "Unreachable" means that no
input on a Raspberry Pi 5 is known to lead there.

**Severity** in groups 1 and 2 says how bad the problem of the C driver is when it occurs, not how often it occurs:

- high: a crash, memory corruption or an endless wait
- medium: a wrong picture, wrong sound, or a request or job that fails without need
- low: bookkeeping, a missing log line, or a case that needs another failure first

Nearly all of these problems show only when a driver is unbound, after another failure or with a rare request. The closest to
normal use are DEV-38 (sound with deep colour) and DEV-132 (a plane past the edge of the screen).

## 1. Avoids a problem of the C driver, confirmed

"Confirmed" means measured on a Raspberry Pi 5 or fixed in mainline Linux.

| Reference | Module | Severity | In the C driver | In pigra | Evidence |
|---|---|---|---|---|---|
| DEV-4 | v3d | high | When no GPU address is left for an imported buffer, the driver frees the object while it still holds the scatter list of the import. The PRIME core then unmaps the same list again. | Reserves the GPU address before it creates the object, so nothing has to be freed. Where it frees an object later, it clears the pointer first. The import returns `ENOSPC`. | Measured: a use after free that crashes a kernel with slab poisoning. A patch for the C driver is in review on dri-devel. `v3d_bo.c:186`, `drm_prime.c:1013` |
| DEV-41 | drm | high | An async page flip through `DRM_IOCTL_MODE_PAGE_FLIP`. (a) While the primary plane is not visible, the driver reads the display list of a plane that has none, which is a NULL pointer access. (b) A framebuffer with another pitch, modifier or size is accepted and shown with the old layout. (c) With a multi-planar format only the first plane gets its new address. | (a), (b) Returns `EINVAL`. (c) Updates the addresses of all planes. | (a) Measured: the kernel crashes. Reported to dri-devel. `vc4_plane.c:2555`. (b), (c) By reading the code. A patch by another developer for (b) is on the dri-devel list. |
| DEV-66 | v3d | high | An unbind under load tears down the schedulers while a job may still run on the GPU, and only prints a warning. | Drops the jobs that have not started with `ESRCH`, waits up to two seconds for the running ones, then resets the GPU and completes them with `ECANCELED`. | Measured once, on Linux 7.4-rc1: unbound under an OpenGL load, the C driver printed the warning, and the machine froze about 14 seconds later. `v3d_gem.c:380` |
| DEV-139 | drm | high | An atomic async page flip of an overlay or cursor that is switched off reads the format of a framebuffer that is not there, which is a NULL pointer access. | Returns `EINVAL`. The same answer goes to an RGB overlay that is on but completely off screen, where the C driver accepts the flip. | Measured: the kernel crashes. Reported to dri-devel. `vc4_plane.c:2021` |
| DEV-135 | v3d | medium | A compute job whose last batches take long is reset although it makes progress. The timeout looks only at the number of batches that are still to be started. | The timeout also looks at the number of supergroups that are still running. | Fixed in mainline Linux by commit `d0734ce1015e`, which 7.4.0 does not have yet. pigra has the same fix. `v3d_sched.c:782` |
| DEV-63 | hevc | low | An SPS control that was never filled in (width 0) is refused, because a picture of 0x0 is too small. `v4l2-compliance` tries such a control and reports a failure. | Accepts it in `VIDIOC_TRY_EXT_CTRLS` and `VIDIOC_S_EXT_CTRLS`. Both drivers refuse to decode with it. | Measured: this test fails with the C driver and passes with pigra. `hevc_d_h265.c:2447` |
| DEV-151 | hevc | low | `VIDIOC_CREATE_BUFS` on the OUTPUT queue accepts any number of planes. `v4l2-compliance` reports that as a failure. | Returns `EINVAL` when the number is not 1. | Measured. `hevc_d_video.c:500` |

## 2. Avoids a problem of the C driver, found by reading the code

The C driver was not seen to fail on these points on the test board. Severity is high for 10, medium for 11 and low for 13 of them.

| Reference | Module | Severity | In the C driver | In pigra | Place in the C source, tests |
|---|---|---|---|---|---|
| DEV-45 | drm | high | An unbind leaves the fence callbacks of waiting async page flips armed. One that fires after the device is gone queues work on a workqueue that no longer exists. | Removes the callbacks and completes these flips. | `vc4_crtc.c:984`, `vc4_crtc.c:1457` |
| DEV-71 | hevc | high | A job has no timeout. When the decoder hangs, `STREAMOFF` waits forever. | Has a watchdog. A job without progress for two seconds is completed with an error, together with every job queued behind it, also those of other streams. The driver then checks the version of the decoder and enables its interrupts again. The decoder has no reset line, so this is not a reset. It stays powered until a later job finishes. | `hevc_d_h265.c:2300`. Tested with simulated stalls. A decoder that really hangs was never seen. |
| DEV-72 | hevc | high | An unbind does not wait for running jobs. | Waits up to 2.5 seconds and completes the rest with an error. When the decoder may still be running, its clock stays on, and that is logged. The decoder cannot be stopped, so it could still write to a buffer that was returned. | `hevc_d.c:314`. The case with jobs left over has not run on hardware. |
| DEV-82 | hevc | high | `STREAMOFF` waits forever for a decoder that does not finish. | Gives up. The buffers of the stream are leaked, because the hardware may still write to them, and `STREAMON` returns `EBUSY` until the device is bound again. | `hevc_d_h265.c:2300`. Has not run on hardware. |
| DEV-86 | drm | high | The completion of an async page flip changes the plane state without a lock. | Takes the lock of that plane. As a result, the event of a flip without a fence can arrive after the ioctl returned when other flips are queued before it. | `vc4_crtc.c:931` |
| DEV-91 | v3d | high | After an unbind, an ioctl on a file descriptor that is still open reaches the driver. | Returns `ENODEV`, also when the device is bound again. `vc4` already behaves like this. | `v3d_drv.c:474`. pigra's answer was tested on hardware. |
| DEV-104 | hevc | high | The state of the driver is freed at unbind, while file descriptors may still be open. | The state of a bind lives until its last file descriptor is closed. An old descriptor never reaches the state of a new bind. | `hevc_d.c:218` |
| DEV-114 | v3d | high | A job timeout late in an unbind can restart a scheduler that is already torn down. | After the unbind has waited for the running jobs (DEV-66), a timeout is only logged. Before that it still resets the GPU. | `v3d_sched.c:722`, `v3d_sched.c:900` |
| DEV-115 | v3d | high | The result of the final suspend is ignored. When the GPU stays active, for example because `power/control` is `on`, its page table is freed while it runs. | Logs it, masks the interrupts and stops the clock before it frees the page table. | `v3d_drv.c:476`. Measured with an early version of pigra: freeing the page table of a running GPU ended in a bus error and a watchdog reset. |
| DEV-116 | v3d | high | The CPU and cache-clean queues have no timeout handler, but the scheduler calls it without a check. | Both queues have a handler. It only lets the job go on. | `v3d_sched.c:820`, `sched_main.c:354` |
| DEV-1 | v3d | medium | The functions of a CPU job return `void`. They check neither that a buffer can be mapped nor that the workgroup counts of an indirect compute dispatch fit. With counts that do not fit, the dispatch starts with wrong ones. | The job returns `EINVAL` on its fence, and the dispatch is skipped. This covers a buffer that cannot be mapped, a workgroup count above 65535 and an overflow of the number of batches. Both drivers refuse bad offsets in the ioctl. | `v3d_bo.c:195`, `v3d_sched.c:400` |
| DEV-8 | v3d | medium | A render job whose binning failed, or a compute job whose indirect CPU job failed, starts anyway, because only the job's own fence is checked. | The second job does not start and returns the error of the first on its fence. | `v3d_sched.c:246`. pigra's answer was tested on hardware. |
| DEV-38 | drm | medium | With deep colour, the clock value for HDMI audio (CTS) is computed from the pixel clock. By calculation, a monitor then regenerates 60 kHz from 48 kHz audio at 10 bits per component. | Computes it from the TMDS character rate, as HDMI defines it. The two differ for RGB and YCbCr 4:4:4 at 10 and 12 bits, and in pixel-doubled modes. | `vc4_hdmi.c:1945`. Audio at 10 bits was not compared by ear. Audio in pixel-doubled modes is not tested. |
| DEV-43 | drm | medium | An async page flip goes on while the flip of an earlier commit is still pending. It also goes on, with a warning, when the vblank interrupt cannot be enabled, and later drops a reference that it never took. | Returns `EBUSY` in the first case and an error in the second. | `vc4_crtc.c:1044`. Patches by another developer for both cases are on the dri-devel list. |
| DEV-46 | drm | medium | A value that does not fit its register or display list field is cut off with a warning, which gives a wrong picture. | Returns an error and writes nothing. Two cases can happen, and both are refused with `EINVAL`: a framebuffer with a pitch above 131071 bytes, and a YUV444 source wider than 4096 pixels. | `vc4_regs.h:14` |
| DEV-48 | drm | medium | A sound stream that is opened after a bind and before the first mode set starts with a clock value of 0. The monitor gets no audio clock. | Returns `EINVAL` before the first write. The same goes for audio clock values that do not fit their registers, which are not known to happen. | `vc4_hdmi.c:1945`. pigra's answer was tested on hardware. |
| DEV-85 | drm | medium | The background fill is chosen for the previous mode, because the check reads the mode of the CRTC before the new one is in place. | Uses the mode that is being set. | `vc4_plane.c:2411` |
| DEV-132 | drm | medium | A plane that is completely off screen is refused, and the whole commit with it. This happens for YUV formats with several planes, because the chroma size is checked before the visibility (new in 7.4.0), and for every format when the connector has TV margins. | Accepts the plane and does not show it, whatever its format. Both drivers refuse a visible part smaller than one chroma sample. | `vc4_plane.c:626`, `vc4_plane.c:566` |
| DEV-140 | drm | medium | A cursor update that needs another prefetch buffer changes the display list in use and frees the buffer that the list still names. The comparison skips the word that holds the place of the buffer. | Such an update gets a new display list, which the hardware takes at the next frame. | `vc4_plane.c:2697` |
| DEV-143 | drm | medium | When no plane of an active output is visible, the background fill can be left off, because the value of the last plane decides. | The fill stays on. | `vc4_hvs.c:1853` |
| DEV-144 | drm | medium | The number of a line buffer or prefetch buffer is kept after its reference is dropped, when another state still holds the buffer. If the next allocation then fails, the reference is dropped a second time. For that all 64 line buffer or all 32 prefetch handles have to be in use. | The number is forgotten when its reference is dropped. | `vc4_plane.c:1127` |
| DEV-7 | v3d | low | A job takes its runtime PM reference in the ioctl. A job that an unbind cancels before it runs keeps the reference, and the GPU stays powered. | A job takes the reference when it first runs. A failed resume is therefore an error on the job's fence, not of the ioctl. | `v3d_submit.c:285`. pigra's way was tested on hardware. |
| DEV-19 | drm | low | When the vblank reference, the mode set or the write of the display list fails, the driver warns and keeps the flip event for a vblank that may not come. | Sends the event at once. The event of an enable is armed after the output runs, not before. | `vc4_hvs.c:1728` |
| DEV-83 | hevc | low | After a failed `STREAMON`, the controls of a buffer that stays queued are completed at once and again later, which triggers a kernel warning. | Completes them once, later. | `hevc_d_video.c:595` |
| DEV-89 | v3d | low | The result of `reset_control_reset()` is ignored. | A failed GPU reset is logged. Both drivers go on after it. | `v3d_gem.c:106` |
| DEV-108 | drm | low | The pixel clock of the HDMI block (BVB) is disabled without a check, also after an enable that failed. | It is disabled only when this output enabled it. | `vc4_hdmi.c:961` |
| DEV-111 | v3d | low | An unbind suspends the GPU before it ends the schedulers. | Ends the schedulers first. Ending the jobs (DEV-66) needs a powered GPU. | `v3d_drv.c:476` |
| DEV-112 | drm | low | A failed takeover of the firmware framebuffer leaves no message. | Logs it. The bind fails in both. | `vc4_drv.c:401` |
| DEV-119 | drm | low | An unbind marks the device as unplugged first. The disable path then returns early and leaves the clocks of a lit output on. | Suspends each HDMI block and waits for it. A block that is still active is suspended by force, and that is logged. An enabled CEC device is switched off too. | `vc4_drv.c:458` |
| DEV-120 | drm | low | The runtime PM reference of an output is dropped without a check, also after an enable that failed. | It is dropped only when it is held. | `vc4_hdmi.c:964` |
| DEV-121 | drm | low | A bind takes an extra reference of the HSM clock for an output that the firmware left on. Nothing drops it, so every new bind adds one. | The unbind drops it. | `vc4_hdmi.c:3354` |
| DEV-134 | drm | low | The size of the line buffer of a plane stretched to an absurd width overflows 32 bits and can come out as 0. The plane is then accepted without a buffer. | Refuses the plane with `ENOSPC`. | `vc4_plane.c:919` |
| DEV-141 | drm | low | A flip event that is still waiting when the next flip comes is overwritten and never sent. | Sends it, also when the output is switched off. Both drivers get there only after the 10 second timeout of DRM. | `vc4_hvs.c:1733` |
| DEV-145 | drm | low | After a channel of the HVS is stopped, its state is read once, and a warning is printed when it still runs. | Waits until the hardware reports the stop. | `vc4_hvs.c:1599` |

## 3. Faster

A gain in speed alone is not accepted as a reason for a difference, so this is the only one of its kind. The measurement is in
[performance.md](performance.md).

| Reference | Module | In the C driver | In pigra | Gain | Price |
|---|---|---|---|---|---|
| DEV-22 | drm | A commit waits for the previous commits on the other HVS channels in use (`vc4_kms.c:466`), so a slow output slows the other one. In a measurement both outputs ran in lockstep. | The two HDMI outputs flip independently. No state that is shared between the channels needs this wait. | With 3D on one monitor and a 4K video on the other: 9.6 against 4.0 new frames per second on the monitor with 3D, 4.0 against 4.0 on the one with the video. | The compositor draws more frames, and an OpenGL program in a window gets less of the GPU: glmark2 scored 73 instead of 93. Off screen both score 45. |

## 4. A compromise of pigra

Points where pigra is weaker than the C driver. 1 function is missing, 4 differences show in a rare case, and 12 are not noticeable in normal use.

| Reference | Module | Weight | In the C driver | In pigra | Measured, or when it happens |
|---|---|---|---|---|---|
| DEV-24 | drm | function missing | Registers a writeback connector for each of the two writeback blocks of the BCM2712, MOP and MOPLET, each with its own CRTC, encoder and planes. | Registers none, so the display hardware cannot write the composed picture to memory. The two HDMI CRTCs are the first and the second CRTC. In the C driver they are the third and the fourth. | `vc4_txp.c:685`. No program on the test system uses writeback. A program that asks the device for its CRTCs, as all of them should, does not notice the other order. |
| DEV-73 | drm | rare case | An HDMI output that is disabled in the device tree has no connector. | It still has one. The connector reports "disconnected", a mode set on it returns `ENODEV`, and it has no audio or CEC. The driver binds once and creates both connectors itself. | With the overlay parameters `nohdmi0` and `nohdmi1`. Tested with `nohdmi1`. |
| DEV-142 | drm | rare case | When the HDMI block cannot be powered, or when a clock or the PHY refuses its rate, the driver goes on and programs the rest. | The mode set stops, and the error is logged. The output stays dark, and each later page flip waits for the 10 second timeout of DRM. The commit succeeds in both. | `vc4_crtc.c:701`. By reading the code. Has not happened on hardware. |
| DEV-149 | hevc | rare case | The motion vector buffers are sized when they are allocated, so a picture that is larger than the CAPTURE format was at `STREAMON` is decoded when it is the first one. After other frames it can get a buffer that is too small. | The size of a stream is fixed at `STREAMON` of the OUTPUT queue. A larger picture is refused, and its frame is completed with an error. Stop and start both queues to change the resolution. | `hevc_d_h265.c:345`. By reading the code. |
| DEV-154 | hevc | rare case | The input buffer of a refused frame comes back when the frames before it have been parsed. | It comes back together with its picture, so the input buffer of the next frame can come back first. The pictures come back in order in both. | `hevc_d_h265.c:2111`. Measured with broken frames: 200 of 500 input buffers out of order, 0 with the C driver. |
| DEV-16 | drm | not noticeable | The HVS end-of-frame interrupt is on only while old display lists wait to be freed. | It is on from the first time an output enables vblank, and also counts the frames. The same interrupt switches the background fill: in pigra after every commit, in the C driver only after a commit that replaces an older list, so not after the first commit of an output that was just switched on. | `vc4_hvs.c:1191`. One interrupt per frame and output. |
| DEV-77 | v3d | not noticeable | The extra memory for the binner is a buffer object. | It is a 256 KiB coherent DMA allocation, because it is never exported or mapped to user space. The lifetime is the same. The memory comes from CMA, and the debugfs file `bo_stats` does not count it. | `v3d_irq.c:46`. Measured: at most 4 such blocks at a time. |
| DEV-79 | v3d | not noticeable | When the binner has run out of memory, the second MMU flush and the hand-over of the new memory run after the lock is dropped. | Both run under the lock, with interrupts off. One lock serves all hardware queues, the C driver has one for each. | `v3d_irq.c:77`. The lock is held slightly longer, and up to 100 ms when the MMU does not answer. |
| DEV-97 | drm | not noticeable | The number of display lists is limited only by the list memory, at some 200 to 400 lists. | There are at most 128 for both outputs together. When they are used up, the driver does what the C driver does when the list memory is full: it logs an error, frees the old lists and tries again. | `vc4_hvs.c:1105`. Measured: at most 48, with 950 cursor updates per second on each of two monitors. |
| DEV-98 | drm | not noticeable | The unplug lock of DRM (`drm_dev_enter()`) is held around hardware access only. | Every ioctl except those for sync objects holds it for its whole length, so the pointers it uses stay valid during an unbind. That lock is shared, so the unplug of any other DRM device also waits for such an ioctl. | Not measured. The test system has no other DRM device that can be unplugged. |
| DEV-118 | drm | not noticeable | The HDMI platform driver can be unbound through sysfs. | It has no `bind` and `unbind` files. The display device uses its devices and has to go first. | Remove the modules instead. |
| DEV-124 | drm | not noticeable | The time window of the scanout position covers only the read of the position. | It also covers the read of the line buffer level, so the vblank core may repeat the measurement more often. | `vc4_crtc.c:107`. Not measured. |
| DEV-131 | v3d | not noticeable | The list of free GPU address ranges has no limit. | It has room for 16384 ranges and never allocates memory. When it is full, an allocation can return `ENOSPC`, and a freed range can be lost until the next unbind, which is logged. | `v3d_gem.c:337`. Measured: at most 23 ranges. |
| DEV-133 | drm | not noticeable | Only the shared gamma register is changed under a lock. | One lock covers every change of the two HVS control registers that several code paths rewrite. With the end-of-frame interrupt always on (DEV-16), an unlocked change could be lost, and gamma or the colour matrix would stay off. | `vc4_hvs.c:933`. The values and the order of the writes are the same. |
| DEV-148 | iommu | not noticeable | The driver is built into the kernel. | It is a module, so the IOMMUs appear later in the boot. A driver that needs one waits for it for up to ten seconds. The installation loads `pigra_iommu` first. | `bcm2712-iommu.c:710`. Measured: 1.66 seconds after the start of the kernel, 1.2 with the C driver. |
| DEV-150 | hevc | not noticeable | A buffer for coefficients or prediction data grows until the memory runs out. | It grows at most eight times for one frame, to about 16 times its first size. Then the frame is completed with an error. | `hevc_d_h265.c:2132`. No stream that needs more is known. |
| DEV-152 | hevc | not noticeable | The next phase of the decoder is started in the interrupt handler. | It is started in the interrupt thread. | `hevc_d_hw.c:228`. Measured: the decoding speed is equal within 2 %. |

## 5. No effect on the function

### Names and texts

A script or a configuration can depend on these, most of all on DEV-137 and DEV-138.

| Reference | Module | Difference | Remark |
|---|---|---|---|
| DEV-51 | iommu | Log lines start with `pigra_iommu: `. The C driver has no such prefix. | The driver also prints a line when the probe refuses the hardware (DEV-69). |
| DEV-102 | hevc | `VIDIOC_QUERYCAP`, the media device, the video device and the platform driver say `pigra_hevc`, not `rpi-hevc-dec`. The card and bus strings and the names of the media entities differ too. In `/proc/interrupts` the line is `pigra_hevc`, not `1000800000.codec`. | The node is `/dev/video19`, as with the C driver. |
| DEV-103 | hevc | Log lines start with `pigra_hevc: ` or `pigra-hevc: ` and have their own wording. There are additional lines: one for each `STREAMON` with the sizes of its buffers, and some at probe and unbind. A warning about a refused frame is printed at most eight times for each reason while the module is loaded. The C driver prints it for every frame. | Scripts that match the messages of the C driver do not match these. |
| DEV-105 | iommu | A device tree overlay changes the compatibles to `brcm,pigra-iommu` and `brcm,pigra-iommuc`, because the C driver is built into the kernel and would bind first. The platform drivers are `pigra-iommu` and `pigra-iommu-cache`. | The kernel still needs `CONFIG_BCM2712_IOMMU=y`. That option selects the page table format, which `pigra_iommu` takes from the generic page table library of the kernel. The debugfs file `pigra_iommu/<device>/stats` counts the work of the driver. The C driver has no statistics. |
| DEV-109 | v3d, drm | The description that `DRM_IOCTL_VERSION` returns has ` (pigra-rust)` appended. | It shows which driver runs. The driver names (`v3d`, `vc4`) and version numbers are those of the C drivers. |
| DEV-122 | drm | The HDMI platform driver is called `pigra-hdmi` in sysfs and in the driver field of the CEC devices (`cec-ctl`), not `vc4_hdmi`. | Both modules can be installed on one system. |
| DEV-136 | v3d, drm | The modules and platform drivers are called `pigra_v3d` and `pigra_drm`, not `v3d` and `vc4`. The interrupts of the GPU, the pixel valves and the HVS are `pigra_v3d_hub`, `pigra_v3d_core0`, `pigra_drm_pv0_vblank`, `pigra_drm_hvs_ch0_eof` and so on in `/proc/interrupts`. | The names of GPU fences, schedulers and the reset workqueue in traces also start with `pigra`, for example `pigra-v3d-bin`. |
| DEV-137 | drm | The display device belongs to the HVS node of the device tree, not to the node `gpu`. The link in `/dev/dri/by-path` is therefore `platform-107c580000.hvs-card`, not `platform-gpu-card`, and the udev property `ID_PATH` changes in the same way. The pixel valves have no driver of their own. | A configuration with a fixed path has to be changed. The display is always `card0`, because `pigra.conf` loads it before the GPU. With the C drivers the order is not fixed. |
| DEV-138 | v3d, drm | Module parameters belong to `pigra_drm` and `pigra_v3d`, for example `pigra_drm.force_hotplug`. `fkms_max_refresh_rate` and `tv_norm` do not exist, because the parts they belong to are not replaced. Most display and GPU log lines start with `pigra-drm: ` or `pigra-v3d: ` and have their own wording. Some warnings that print a backtrace in the C drivers are plain lines. | Options for `vc4` and `v3d` in `modprobe.d` or on the kernel command line have no effect. Every module has a parameter `verbose`, off by default, which logs the normal work of the driver. |

### Structure of the modules

| Reference | Module | Difference | Remark |
|---|---|---|---|
| DEV-6 | v3d | Hardware fences use the lock inside `struct dma_fence`. The C driver passes a lock that is part of its device structure (`v3d_fence.c:18`). | A fence can outlive the device and an out-of-tree module, so it must not point into either. |
| DEV-14 | drm | The allocators for display lists, line buffers and prefetch memory live as long as the module. The C driver creates them at each bind (`vc4_hvs.c:2207`). | An atomic state of an old bind can be freed after the unbind, and still returns its memory to them. |
| DEV-27 | drm | Scrambling is set up without a driver-wide HDMI mutex. The TMDS rate comes from a saved copy of the output state. | The outputs use the simple display pipe, which has no encoder state to read the rate from. |
| DEV-28 | drm | InfoFrames are written after the HDMI FIFO is recentred. The C driver writes them before (`vc4_hdmi.c:1699`). | The monitor gets the same packets. In the simple display pipe the first hook that gets the atomic state runs after the recentring. |
| DEV-29 | drm | The disable path takes the InfoFrame mutex of the connector while it changes the packet configuration. The C driver holds its own HDMI mutex there. | The register lock is the same. |
| DEV-33 | drm | The CEC and hotplug interrupts are requested and freed by the bind and unbind of the display driver, because that bind belongs to another device than the HDMI block. The C driver uses device-managed requests (`vc4_hdmi.c:2492`, `vc4_hdmi.c:2893`). | In `/proc/interrupts` the lines are called `pigra hdmi0 hpd connected`, `pigra hdmi0 cec rx` and so on, with the number of the output. The C driver uses `vc4 hdmi hpd connected` and `vc4 hdmi cec rx` for both outputs. |
| DEV-34 | drm | The CEC functions take no driver-wide HDMI mutex, because `pigra_drm` has none. | The register lock is held as in the C driver. |
| DEV-37 | drm | CEC and audio callbacks look up the current bind. The C driver derives the device from the connector. | A callback of an old bind finds nothing. CEC enable, CEC transmit and the start of an audio stream then return `ENODEV`. CEC disable and the change of a logical address return 0. |
| DEV-39 | drm | Each HDMI audio card is registered on a child device, `pigra-hdmi-audio.N.auto`. The C driver uses the HDMI device. There is one `hdmi-audio-codec` device for each output. The C driver creates two (`vc4_hdmi.c:566`, `vc4_hdmi.c:2420`) and uses the second. | The ALSA names (`vc4hdmi0`, `vc4hdmi1`) are the same. When the audio fails or has to wait, for example for the DMA controller, the display comes up without it. In the C driver the whole display driver fails or waits with it (`vc4_hdmi.c:3379`). |
| DEV-49 | iommu | `pigra_iommu` cannot be unloaded while a device is attached to it. | The C driver is built in and cannot be unloaded at all. The IOMMU core requires a module owner for operations that live in a module (`iommu.c:295`), and each attached device holds a reference to it. |
| DEV-50 | iommu | The driver has a remove function for the module unload. It removes the debugfs files, the IOMMU and the sysfs entries. | The C driver has none, because it is built in. |
| DEV-80 | drm | Pending pixel valve interrupts are cleared after the mode setting objects are created and the outputs of the firmware are off. The C driver clears them when each CRTC binds. | This cannot be observed. |
| DEV-94 | v3d | The ids of performance monitors are unique per device. The C driver counts them per file descriptor (`v3d_perfmon.c:375`), so two clients can have the same id. | Both drivers refuse the id of another client. One sequence keeps that check simple. |
| DEV-96 | drm | The full HVS setup runs only when the driver finds the HVS disabled. Otherwise it sets only the arbiter priorities at bind, and the colour matrices at each mode set. The C driver always writes everything (`vc4_hvs.c:2769`). | The control register is not rewritten under a running picture. The HVS was enabled at every start so far, and the values found there are those that the C driver writes. The full setup has not run on hardware. |
| DEV-107 | drm | The driver takes no reference of the pixel clock (BVB) for an output that the firmware left on, and the first disable drops none. The C driver takes one at bind (`vc4_hdmi.c:3355`) and drops it at that disable. | After the first bind the result is the same. At a later bind the C driver takes the reference again, but no disable drops it. |
| DEV-110 | drm | The bind checks that each initial CRTC and plane state was created by this driver, and fails with a message when one was not. The C driver has no such check. | `pigra_drm` changes function tables that a helper created. A mistake there would otherwise stay silent. |
| DEV-147 | drm | The clocks of the HVS and the power of the HDMI blocks are switched on before the firmware is told to release the display. The C driver tells the firmware first (`vc4_drv.c:409`). | No effect was seen. |

### Another answer to a failure or to broken input

| Reference | Module | Difference | Remark |
|---|---|---|---|
| DEV-47 | drm | A CEC clock divider outside 1 to 4095 is an error, and nothing is written. The C driver writes it unchecked (`vc4_hdmi.c:269`). | Unreachable. |
| DEV-69 | iommu | The probe fails with an error when the version, the address width, the page sizes or the bypass range of the hardware is not what the driver supports, or when the DMA mask cannot be set. The C driver warns and goes on (`bcm2712-iommu.c:179`), does not check the page sizes, and ignores the result for the mask (`bcm2712-iommu.c:183`). | Unreachable. |
| DEV-81 | hevc | A slice whose command count overflows 32 bits is refused, and its frame is completed with an error. The C driver goes on with the frame (`hevc_d_h265.c:273`). | Only slice segments that are out of order lead there, and no such stream is known. Neither driver writes past its buffer. |
| DEV-84 | hevc | When the minimum clock rate cannot be set, the driver logs it and decodes at the default rate, which is slower. In the C driver the power-on fails (`hevc_d_hw.c:330`), and `STREAMON` or the probe with it. | Has not happened on hardware. |
| DEV-87 | drm | A mode with a negative timing span is not programmed into the pixel valve. The mode set stops there and logs the error `EIO`. The commit itself succeeds, and the output stays dark. In the C driver the value wraps. | Unreachable. |
| DEV-100 | drm | An HDMI node that is missing from the device tree still gets a connector, which reports "disconnected". The C driver has none. The reason is that of DEV-73. | Unreachable with the device tree of the Raspberry Pi 5. |
| DEV-130 | drm | A TMDS rate for which the PHY has no valid oscillator frequency is refused and logged. The mode set returns success, but the output stays dark. The C driver has no such check, and its search loop does not end for rate 0 (`vc4_hdmi_phy.c:616`), which DRM refuses earlier. | Only a mode with a pixel clock below about 1.6 MHz that a program makes up itself leads there. |
| DEV-146 | drm | When the pixel valve, the PHY or the packet memory of the second HDMI output cannot be mapped, the driver logs an error and goes on, and that output does not work. The C driver does not bind. | Only a broken device tree leads there. |
| DEV-153 | v3d | The probe fails when the GPU has another version than the device tree says, more than one core or a too small address width. The C driver warns and goes on (`v3d_drv.c:419`). | Unreachable. |

## 6. Missing or weaker, without a number

Writeback connectors, which are missing too, are DEV-24 above.

| What | Effect |
|---|---|
| System sleep. The display, decoder and IOMMU drivers have no suspend and resume functions. `pigra_v3d` has them, but they are not tested. | The biggest gap. The kernel that `pigra.sh` builds has suspend switched off. This stack is not for a system that has to sleep. |
| Speed of 3D off screen. | glmark2 scores 880 against 888, about 1 % less, and nearly all scenes are lower ([performance.md](performance.md)). The cause is not known. |
| Huge pages for GPU buffers. The C driver can use them when the kernel has transparent huge pages, and has the module parameter `super_pages` for it. `pigra_v3d` has no such parameter and reports no support (`DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES` is 0). | None today: transparent huge pages are off in `bcm2712_defconfig` and in the kernel of this stack. With them the C driver could be faster. Not measured. |
| Trace points. The C GPU driver has 17 trace events for submits, interrupts, CPU jobs, cache cleans and resets (`v3d_trace.h`). `pigra_v3d` has none. | Only for debugging. |
| Some debugfs files. `pigra_v3d` has `bo_stats`, but not `v3d_ident`, `v3d_regs`, `v3d_mm` and `measure_clock`. The files of `pigra_drm` are in `pigra_drm/` at the top of debugfs, not in the directory of the DRM device, and only root can read them. `hvs_regs`, `hvs_underrun`, `mop_regs` and `moplet_regs` are missing. `hdmi0_regs` and `hdmi1_regs` show a selection of the registers. The `state` file of the DRM device has no HVS block. | Only for debugging. The files `hvs_dump` and `pigra_v3d/counters` exist only here. |
| The device tree options `hpd-gpios` and `wifi-2.4ghz-coexistence` of the HDMI nodes. | None: no device tree of the Raspberry Pi 5 uses them. |

## 7. Outside the scope

The stack does not replace these parts, or was not tested with them.

| What | Why |
|---|---|
| DSI, DPI and composite video | On a Raspberry Pi 5 these outputs belong to the RP1 chip and have drivers of their own (`drivers/gpu/drm/rp1`). This stack neither replaces nor changes them, and it was not tested with them. |
| The firmware display driver (`vc4_firmware_kms.c`) | Only the full KMS driver is replaced. |
| Other Raspberry Pi models | The drivers contain only the code paths for the BCM2712. |
| BCM2712 stepping C0 | The driver detects the stepping and has the register layouts of C0 and D0, but only D0 was tested. |
