# Differences from the in-tree drivers

The four modules replace these drivers of the Raspberry Pi kernel (`rpi-7.4.y`, Linux 7.4.0) on a
Raspberry Pi 5:

| Module        | Replaces                                       |
|---------------|------------------------------------------------|
| `pigra_iommu` | `bcm2712-iommu`                                |
| `pigra_drm`   | `vc4` (display: HVS, pixel valves, HDMI)       |
| `pigra_v3d`   | `v3d` (3D and compute)                         |
| `pigra_hevc`  | `rpi-hevc-dec` (HEVC decoder)                  |

They are meant to behave like the C drivers. This file lists every place where they deliberately
do not, and what is not implemented. Any other difference is a bug. The list was last checked
against the source of Linux 7.4.0, in both directions, on 31 December 2026.

Comments in the code refer to an entry as `deviation DEV-<n>`. The numbers are not consecutive: a
number is not used again after its difference is gone.

"The C driver" is the in-tree driver of Linux 7.4.0, and `file.c:line` is a line of that version.
Where the reason is a defect of the C driver, the entry says whether the defect was *measured*
(seen on hardware) or *found by reading the code*. "Unreachable" means that no input on a
Raspberry Pi 5 is known to lead there.

## What a user can notice

### Names and log messages

- DEV-109. DRM driver description. `DRM_IOCTL_VERSION` returns the same driver names (`v3d`,
  `vc4`) and version numbers as the C drivers. The description has ` (pigra-rust)` appended, so
  that a user can tell which driver runs.
- DEV-122. Name of the HDMI platform driver. It is `pigra-hdmi` in sysfs and in the driver field
  of the CEC devices (`cec-ctl`), not `vc4_hdmi`, because both modules can be installed on one
  system.
- DEV-39. Parent of the HDMI audio cards. The C driver registers each card on the HDMI device.
  Ours registers it on a child device, `pigra-hdmi-audio.N.auto`, because the sound card needs a
  device whose driver data is free. The ALSA card names (`vc4hdmi0`, `vc4hdmi1`) are the same. The
  card is set up on its own. When that fails or has to wait, for example for the DMA controller,
  the display comes up without sound. In the C driver the whole display driver fails or waits with
  it (`vc4_hdmi.c:3379`). There is one `hdmi-audio-codec` device for each output. The C driver
  creates two (`vc4_hdmi.c:566`, `vc4_hdmi.c:2420`) and uses the second.
- DEV-102. Decoder names. `VIDIOC_QUERYCAP`, the media device, the video device and the platform
  driver say `pigra_hevc` where the C driver says `rpi-hevc-dec`. The card and bus strings and the
  names of the media entities differ too. In `/proc/interrupts` the line is `pigra_hevc`, not
  `1000800000.codec`. The node is `/dev/video19`, as with the C driver.
- DEV-105. IOMMU names. A device tree overlay changes the compatibles to `brcm,pigra-iommu` and
  `brcm,pigra-iommuc`, because the C driver is built into the kernel and would bind first. The
  platform drivers are `pigra-iommu` and `pigra-iommu-cache`. The driver counts its work in
  `pigra_iommu/<device>/stats` in debugfs. The C driver has no statistics.
- DEV-51. IOMMU log lines start with `pigra_iommu: `. The C driver has no such prefix. The driver
  also prints a line when the probe refuses the hardware (DEV-69).
- DEV-103. Decoder log lines start with `pigra_hevc: ` or `pigra-hevc: ` and have their own
  wording. Scripts that match the messages of the C driver do not match ours. The driver also
  prints lines that the C driver does not have: one for each `STREAMON` with the sizes of its
  buffers, and some at probe and unbind. A warning about a refused frame is printed at most eight
  times for each reason while the module is loaded. The C driver prints it for every frame.
- DEV-136. Names of modules, drivers and interrupts. The modules and platform drivers are called
  `pigra_v3d` and `pigra_drm`, not `v3d` and `vc4`. The interrupts of the GPU, the pixel valves
  and the HVS are `pigra_v3d_hub`, `pigra_v3d_core0`, `pigra_drm_pv0_vblank`,
  `pigra_drm_hvs_ch0_eof` and so on in `/proc/interrupts`. The names of GPU fences, schedulers and
  the reset workqueue in traces also start with `pigra`, for example `pigra-v3d-bin`.
- DEV-137. Place of the display device. It belongs to the HVS node of the device tree. The C
  driver uses the node `gpu`. The link in `/dev/dri/by-path` is therefore
  `platform-107c580000.hvs-card`, not `platform-gpu-card`, and the udev property `ID_PATH` changes
  in the same way. The pixel valves have no driver of their own. `pigra.conf` loads the display
  before the GPU, so the display is always `card0`. With the C drivers the order is not fixed.
- DEV-138. Module parameters and log lines. Options for `vc4` and `v3d` in `modprobe.d` or on the
  kernel command line go to `pigra_drm` and `pigra_v3d`, for example `pigra_drm.force_hotplug`.
  `fkms_max_refresh_rate` and `tv_norm` do not exist, because the parts they belong to are not
  replaced. Every module has a parameter `verbose`, off by default, which logs the normal work of
  the driver. Most display and GPU log lines start with `pigra-drm: ` or `pigra-v3d: ` and have
  their own wording. Some warnings with a backtrace of the C drivers are plain lines here.

### Display

- DEV-24. No writeback connectors. The C driver registers one for each of the two writeback blocks
  of the BCM2712, MOP and MOPLET (`vc4_txp.c:685`), each with its own CRTC, encoder and planes.
  Ours registers none. The two HDMI CRTCs are therefore the first and the second CRTC. In the C
  driver they are the third and the fourth. A program that asks the device for its CRTCs, as all
  of them should, does not notice.
- DEV-22. The two HDMI outputs flip independently. A commit in the C driver waits for the previous
  commits on the other HVS channels in use (`vc4_kms.c:466`), so a slow output slows the other
  one. In a measurement both outputs ran in lockstep. Our driver has no state shared between the
  channels that needs this wait, and leaves it out. Under load on two monitors more frames reach
  the screen: 9.6 against 4.0 per second on the faster output ([performance.md](performance.md)).
  The price is that the compositor draws more frames. An OpenGL program in a window on that output
  gets less of the GPU: glmark2 scored 73 instead of 93.
- DEV-41. Some async page flips are refused. A flip to a framebuffer with a different pitch,
  modifier or size returns `-EINVAL`. The C driver accepts it and scans the new buffer out with
  the old layout. A flip while the primary plane is not visible returns `-EINVAL` too. The C
  driver then writes to a display list that the plane no longer has (`vc4_plane.c:2555`), and the
  kernel crashes with a NULL pointer access. This was measured. Ours also updates the pointers of
  all planes of a multi-planar format, where the C driver updates only the first. That and the
  first case were found by reading the code.
- DEV-43. An async page flip returns `-EBUSY` while the flip of an earlier commit is still
  pending, and an error when the vblank interrupt cannot be enabled. The C driver goes on in both
  cases, in the second one with a warning (`vc4_crtc.c:1044`). Found by reading the code.
- DEV-139. An atomic async page flip of an overlay or cursor that is switched off returns
  `-EINVAL`. The C driver reads the format of a framebuffer that is not there
  (`vc4_plane.c:2021`), and the kernel crashes with a NULL pointer access. Measured. The same
  answer goes to an RGB overlay that is on but completely off screen, where the C driver accepts
  the flip.
- DEV-140. A cursor update that needs another prefetch buffer gets a new display list, which the
  hardware takes at the next frame. The C driver changes the list in use and frees the buffer that
  it still names, because its comparison skips the word that holds the place of the buffer
  (`vc4_plane.c:2697`). Found by reading the code.
- DEV-141. A flip event that is still waiting when its output is switched off, or when the next
  flip comes, is sent. The C driver overwrites it without sending it (`vc4_hvs.c:1733`). Both get
  there only after the 10 second timeout of DRM. Found by reading the code.
- DEV-132. A plane that is completely off screen is accepted and not shown, whatever its format.
  The C driver returns `-EINVAL` for a YUV format with several planes, because it checks the
  chroma size before it checks whether anything is visible (`vc4_plane.c:626`). It also does so
  for every format when the connector has TV margins, because the size that is left is 0
  (`vc4_plane.c:566`). Both drivers refuse a visible part smaller than one chroma sample. Found by
  reading the code.
- DEV-73. An HDMI output that is disabled in the device tree still has a connector. The connector
  reports "disconnected", a mode set on it returns `-ENODEV`, and it has no audio or CEC. The C
  driver has no connector for it. Our driver binds once and creates both connectors itself.
- DEV-38. HDMI audio clock with deep colour. The C driver computes the CTS value from the pixel
  clock (`vc4_hdmi.c:1945`), ours from the TMDS character rate, as HDMI defines it. The two differ
  for RGB and YCbCr 4:4:4 at 10 and 12 bits per component, and in pixel-doubled modes. By
  calculation, a sink regenerates 60 kHz from 48 kHz audio at 10 bits with the C driver. Found by
  reading the code; audio in pixel-doubled modes is not tested.

### Unbind and module removal

- DEV-91. After an unbind, every ioctl on an old file descriptor of `pigra_v3d` returns `-ENODEV`,
  also when the device is bound again. The C driver only unregisters the device (`v3d_drv.c:474`),
  so an old descriptor still reaches the driver. Found by reading the code; `vc4` already behaves
  like ours.
- DEV-66. Unbinding `pigra_v3d` under load ends the jobs. Jobs that have not started are dropped
  with `-ESRCH`. The unbind waits up to two seconds for the running ones, then resets the GPU and
  completes them with `-ECANCELED`. The C driver tears down its schedulers while a job may still
  run and only warns about it (`v3d_gem.c:380`). Measured: the C driver, unbound under an OpenGL
  load, printed the warning and the machine froze about 14 seconds later.
- DEV-118. The HDMI platform driver has no `bind` and `unbind` files in sysfs. The display device
  uses its devices and has to go first. Remove the modules instead.
- DEV-49. `pigra_iommu` cannot be unloaded while a device is attached to it. The C driver is built
  in. The IOMMU core requires a module owner for operations that live in a module (`iommu.c:295`),
  and each attached device holds a reference to it.

### HEVC decoder

- DEV-71. A decoder watchdog. When a job makes no progress for two seconds, it is completed with
  an error, together with every job queued behind it, also those of other streams. The driver then
  checks the version of the decoder and enables its interrupts again. The decoder has no reset
  line, so this is not a reset. It stays powered until a later job finishes. The C driver has no
  timeout, and `STREAMOFF` then waits forever (`hevc_d_h265.c:2300`). Found by reading the code.
  The watchdog was tested with simulated stalls, not with a decoder that really hangs.
- DEV-82. `STREAMOFF` gives up on a decoder that does not finish. The buffers of the stream are
  leaked, because the hardware may still write to them, and `STREAMON` returns `-EBUSY` until the
  device is bound again. The C driver waits forever. This path has not run on hardware.
- DEV-63. An SPS control that was never filled in (width 0) passes `VIDIOC_TRY_EXT_CTRLS` and
  `VIDIOC_S_EXT_CTRLS`. The C driver refuses it, because a picture of 0x0 is too small
  (`hevc_d_h265.c:2447`). `v4l2-compliance` tries such a control: this test fails with the C
  driver and passes with ours. Both drivers refuse to decode with it. Measured.

## pigra_v3d

### Jobs and scheduling

- DEV-1. A CPU job can fail. A job that writes or copies query results, or that reads the
  workgroup counts of an indirect compute dispatch, returns `-EINVAL` on its fence when it cannot
  map its buffer. An indirect dispatch also fails when a workgroup count is above 65535 or the
  number of batches overflows, and it is then skipped. The C functions return `void` and check
  neither (`v3d_bo.c:195`, `v3d_sched.c:400`). Found by reading the code. Both drivers refuse bad
  offsets in the ioctl.
- DEV-8. A failed first half stops the second. A render job whose binning failed, or a compute job
  whose indirect CPU job failed, does not start and returns that error on its fence. The C driver
  looks only at the job's own fence (`v3d_sched.c:246`) and starts it. Found by reading the code.
- DEV-7. The runtime PM reference of a job is taken when the job first runs. The C driver takes it
  in the ioctl (`v3d_submit.c:285`). A failed resume is therefore an error on the job's fence, not
  of the ioctl. A job that an unbind cancels before it runs then holds no reference.
- DEV-6. Hardware fences use the lock inside `struct dma_fence`. The C driver passes a lock that
  is part of its device structure (`v3d_fence.c:18`). A fence can outlive the device and an
  out-of-tree module, so it must not point into either.
- DEV-116. The CPU and cache-clean queues have a timeout handler, which only lets the job go on.
  The C driver has none for them (`v3d_sched.c:820`), while the scheduler calls it without a check
  (`sched_main.c:354`). Found by reading the code.
- DEV-135. A long compute job is not reset while it makes progress. When a job times out, the
  driver also looks at the number of supergroups that are still running, not only at the
  number still to be started. The C driver of Linux 7.4.0 looks only at the second, so it can
  reset a job whose last batches take long. This is commit `d0734ce1015e` of mainline Linux, which
  7.4.0 does not have yet.

### Memory

- DEV-4. Failed PRIME import. When no GPU address is left, the C driver frees the object while it
  still holds the scatter list of the import (`v3d_bo.c:186`). The PRIME core then unmaps the same
  list again (`drm_prime.c:1013`). Ours reserves the GPU address before it creates the object, so
  nothing has to be freed. Where it frees an object later, it clears the pointer first. Measured:
  a use after free that crashes a kernel with slab poisoning. A patch for the C driver was sent to
  dri-devel. The import returns `-ENOSPC` with ours and with the patched C driver.
- DEV-77. The extra memory for the binner is a 256 KiB coherent DMA allocation. The C driver uses
  a buffer object (`v3d_irq.c:46`). Ours is never exported or mapped to user space, so it is not a
  buffer object. The lifetime is the same, but the memory comes from CMA, and the debugfs file
  `bo_stats` does not count it.
- DEV-79. The binner's out-of-memory handler does its second MMU flush and hands over the new
  memory while it holds a lock, with interrupts off. The C driver does this after it drops the
  lock (`v3d_irq.c:77`). Our lock serves all hardware queues, the C driver has one for each. The
  lock is held slightly longer. If the MMU does not answer, the CPU waits for the timeout with
  interrupts off.
- DEV-131. The list of free GPU address ranges has room for 16384 ranges. The C driver's has no
  limit. When the list is full, an allocation can return `-ENOSPC` and a freed range can be lost
  until the next unbind, which is logged. The list never allocates memory. The largest number of
  ranges seen is 23.

### Performance monitors

- DEV-94. Performance monitor ids are unique per device. The C driver counts them per file
  descriptor (`v3d_perfmon.c:375`), so two clients can have the same id. An id of another client
  is refused by both. One sequence keeps the ownership check simple.

### Reset, power and unbind

- DEV-153. The probe fails when the GPU has another version than the device tree says, more than
  one core or a too small address width. The C driver warns and goes on (`v3d_drv.c:419`).
  Unreachable.
- DEV-89. A failed GPU reset is logged. The C driver ignores the result of `reset_control_reset()`
  (`v3d_gem.c:106`). Both go on after it.
- DEV-111. Unbind ends the schedulers before the final runtime suspend. The C driver suspends
  first (`v3d_drv.c:476`). Ending the jobs (DEV-66) needs a powered GPU.
- DEV-114. A job timeout late in the unbind does not reset the GPU. While the unbind waits for the
  running jobs (DEV-66), a timeout still resets it. After that wait it is only logged. The handler
  of the C driver can then restart a scheduler that is already torn down. Found by reading the
  code.
- DEV-115. The final suspend is checked. When the GPU is still active after it, for example
  because `power/control` is `on`, our driver logs it, masks the interrupts and stops the clock
  before it frees the page table. The C driver ignores the result (`v3d_drv.c:476`). Measured with
  our driver: freeing the page table of a running GPU ended in a bus error and a watchdog reset.

## pigra_drm

### Page flips and commits

- DEV-86. An async page flip updates the plane under the lock of that plane. The C driver changes
  the plane state without a lock (`vc4_crtc.c:931`). Found by reading the code. As a result, the
  event of a flip without a fence can arrive after the ioctl returned when other flips are queued
  before it.
- DEV-45. Unbind removes the fence callbacks of waiting async flips and completes these flips. The
  C driver leaves the callbacks armed. Found by reading the code.
- DEV-19. The event of a failed commit is sent at once. When the vblank reference, the mode set or
  the write of the display list fails, our driver sends the flip event immediately. The C driver
  warns and keeps the event for a vblank that may not come (`vc4_hvs.c:1728`). The event of an
  enable is armed after the output runs, not before. Found by reading the code.
- DEV-142. A mode set stops when the HDMI block cannot be powered, or when a clock or the PHY
  refuses its rate. The error is logged and the pixel valve stays off, so each later page flip
  waits for the timeout of DRM. The C driver goes on and programs the rest (`vc4_crtc.c:701`). In
  both the commit succeeds. Found by reading the code.
- DEV-16. The HVS end-of-frame interrupt stays on from the first time an output enables vblank.
  The C driver enables it only while old display lists wait to be freed (`vc4_hvs.c:1191`). Ours
  also uses it as a frame counter. It costs one interrupt per frame and output. The same interrupt
  switches the background fill. In ours the fill follows every commit at the next frame. In the C
  driver it follows only a commit that replaces an older list, so the first commit after an output
  is switched on does not change it. Found by reading the code.
- DEV-133. One lock covers every change of the two HVS control registers that several code paths
  rewrite. The C driver locks only the shared gamma register (`vc4_hvs.c:933`). With the
  end-of-frame interrupt always on (DEV-16), an unlocked change could be lost and gamma or the
  colour matrix would stay off. Found by reading the code.
- DEV-124. The time window of the scanout position also covers the read of the line buffer level.
  The C driver covers only the read of the position (`vc4_crtc.c:107`). The vblank core may retry
  the measurement more often.

### Planes and HVS memory

- DEV-14. The allocators for display lists, line buffers and prefetch memory live as long as the
  module. The C driver creates them at each bind (`vc4_hvs.c:2207`). An atomic state of an old
  bind can be freed after the unbind and still returns its memory to them.
- DEV-97. There are at most 128 display lists for both outputs together. The C driver has no such
  limit (`vc4_hvs.c:1105`). When they are used up, the driver does what the C driver does when the
  list memory is full: it logs an error, frees the old lists and tries again.
- DEV-96. The full HVS setup runs only when the driver finds the HVS disabled. At every start so
  far it was enabled, by the firmware or by the driver before. Then only the arbiter priorities
  are set at bind, and the colour matrices at each mode set. The C driver always writes everything
  (`vc4_hvs.c:2769`). Ours does not rewrite the control register under a running picture. The
  values found there are those that the C driver writes. The full setup has not run on hardware.
- DEV-134. A plane stretched to an absurd width is refused with `-ENOSPC`. In the C driver the size
  of its line buffer overflows 32 bits and can come out as 0 (`vc4_plane.c:919`), and the plane is
  accepted without a buffer. Found by reading the code.
- DEV-144. A line buffer or prefetch handle is forgotten when its reference is dropped. The C
  driver keeps the number when another state still holds the handle (`vc4_plane.c:1127`). If the
  next allocation then fails, the handle is dropped a second time. That takes all 64 line buffer
  or 32 prefetch handles. Found by reading the code.
- DEV-85. The background fill is decided from the mode that is being set. The C driver uses the
  mode of the CRTC at the time of the check, which is still the previous one
  (`vc4_plane.c:2411`). Found by reading the code.
- DEV-143. When no plane of an active output is visible, the background fill stays on. The C
  driver uses the value of the last plane and can leave it off (`vc4_hvs.c:1853`). Found by
  reading the code.
- DEV-46. A value that does not fit its register or display list field is an error, and nothing is
  written. The C driver warns and cuts the value off (`vc4_regs.h:14`), which gives a wrong
  picture. For a plane this can happen: a framebuffer with a pitch above 131071 bytes, or a YUV444
  source wider than 4096 pixels, is refused with `-EINVAL`. Found by reading the code.
- DEV-145. After a channel of the HVS is stopped, the driver waits until the hardware reports it.
  The C driver reads the state once and warns (`vc4_hvs.c:1599`).
- DEV-87. A mode with a negative timing span is not programmed into the pixel valve. The mode set
  stops there and logs the error `-EIO`. The commit itself succeeds and the output stays dark. In
  the C driver the value wraps. Unreachable.

### HDMI output

- DEV-27. Scrambling is set up without the driver-wide HDMI mutex. The TMDS rate comes from a
  saved copy of the output state. Our output uses the simple display pipe, which has no encoder
  state to read it from.
- DEV-28. InfoFrames are written after the HDMI FIFO is recentred. The C driver writes them
  before. In the simple display pipe the first hook that gets the atomic state runs after the
  recentring. The sink gets the same packets.
- DEV-29. The disable path takes the InfoFrame mutex of the connector while it changes the packet
  configuration. The C driver holds its own HDMI mutex there. The register lock is the same.
- DEV-130. A TMDS rate for which the PHY has no valid oscillator frequency is refused and logged.
  The C driver has no such check, and its search loop does not end for rate 0
  (`vc4_hdmi_phy.c:616`), which DRM rejects earlier. Only a mode with a pixel clock below about
  1.6 MHz that a program makes up itself gets there. The mode set then returns success, but the
  output stays dark. Found by reading the code.
- DEV-100. An HDMI node that is missing from the device tree still gets a connector, which reports
  "disconnected". The C driver has none. The reason is that of DEV-73. Unreachable with the device
  tree of the Raspberry Pi 5.

### Clocks and power

- DEV-107. The driver takes no pixel clock (BVB) reference for an output that the firmware left
  on, and the first disable drops none. The C driver takes one at bind (`vc4_hdmi.c:3355`) and
  drops it at that disable. After the first bind the result is the same. At a later bind the C
  driver takes the reference again, but no disable drops it.
- DEV-108. The BVB clock is disabled only when this output enabled it. The C driver disables it
  without a check (`vc4_hdmi.c:961`), also after an enable that failed. Found by reading the code.
- DEV-120. The runtime PM reference of an output is dropped only when it is held. The C driver
  drops it without a check (`vc4_hdmi.c:964`), also after a failed enable. Found by reading the
  code.
- DEV-121. The extra HSM clock reference for an output that the firmware left on is released at
  unbind. The C driver takes it at bind (`vc4_hdmi.c:3354`) and never drops it. Found by reading
  the code.
- DEV-119. Unbind suspends each HDMI block and waits for it. A block that is still active is
  suspended by force, and that is logged. The C driver marks the device as unplugged first
  (`vc4_drv.c:458`), so its disable path returns early and leaves the clocks of a lit output on.
  Found by reading the code. An enabled CEC device is switched off at the unbind too.

### Audio and CEC

- DEV-33. The CEC and hotplug interrupts are requested and freed by the display driver's bind and
  unbind. The C driver uses device-managed requests (`vc4_hdmi.c:2492`, `vc4_hdmi.c:2893`). Our
  bind belongs to another device. In `/proc/interrupts` the lines are called `pigra hdmi0 hpd
  connected`, `pigra hdmi0 cec rx` and so on, with the number of the output. The C driver uses
  `vc4 hdmi hpd connected` and `vc4 hdmi cec rx` for both outputs.
- DEV-34. The CEC functions do not take the driver-wide HDMI mutex, which our driver does not
  have. The register lock is held as in the C driver.
- DEV-37. CEC and audio callbacks look up the current bind. A callback for a connector of an old
  bind finds nothing: CEC enable, CEC transmit and the start of an audio stream return `-ENODEV`,
  CEC disable and the change of a logical address return 0. The C driver derives the device from
  the connector.
- DEV-47. A CEC clock divider outside 1 to 4095 is an error, and nothing is written. The C driver
  writes it unchecked (`vc4_hdmi.c:269`). Unreachable.
- DEV-48. Audio clock values that do not fit their registers are an error before the first write.
  The C driver cuts them off. Only one case can happen: a sound server that opens the card after a
  bind and before the first mode set gets `-EINVAL`. The C driver starts such a stream with a clock
  value of 0, which gives the monitor no audio clock.

### Bind and unbind

- DEV-98. Every ioctl except those for sync objects holds the unplug lock of DRM
  (`drm_dev_enter()`) for its whole length. The C driver takes it around hardware access only.
  Pointers used by an ioctl therefore stay valid during an unbind. That lock is shared, so the
  unplug of any other DRM device also waits for such an ioctl.
- DEV-80. Pending pixel valve interrupts are cleared after the mode setting objects are created
  and the firmware's outputs are off. The C driver clears them when each CRTC binds. This cannot
  be observed.
- DEV-110. The bind checks that each initial CRTC and plane state was created by this driver. If
  one was not, the bind fails with a message. The C driver has no check. Ours changes function
  tables that a helper created, and a mistake there would otherwise stay silent.
- DEV-112. A failed takeover of the firmware framebuffer is logged. The C driver fails without a
  message (`vc4_drv.c:401`). The bind fails in both.
- DEV-146. When the pixel valve, the PHY or the packet memory of the second HDMI output cannot be
  mapped, the driver logs an error and goes on, and that output does not work. The C driver does
  not bind. Only a broken device tree leads there.
- DEV-147. The clocks of the HVS and the power of the HDMI blocks are switched on before the
  firmware is told to release the display. The C driver tells the firmware first
  (`vc4_drv.c:409`). No effect was seen.

## pigra_iommu

- DEV-50. The driver has a remove function for the module unload. It removes the debugfs files,
  the IOMMU and the sysfs entries. The C driver has none, because it is built in.
- DEV-69. The probe fails with an error when the version, the address width, the page sizes or the
  bypass range of the hardware is not what the driver supports, or when the DMA mask cannot be
  set. The C driver warns and goes on (`bcm2712-iommu.c:179`), does not check the page sizes, and
  ignores the result for the mask (`bcm2712-iommu.c:183`). Unreachable.
- DEV-148. The driver is a module, so the IOMMUs appear later in the boot than with the C driver,
  which is built in. A driver that needs an IOMMU waits for it for up to ten seconds. The
  installation loads `pigra_iommu` first.

The kernel still needs `CONFIG_BCM2712_IOMMU=y`. That option selects the page table format, which
our driver takes from the kernel's generic page table library.

## pigra_hevc

- DEV-72. Unbind waits up to 2.5 seconds for running jobs and completes the rest with an error.
  When the decoder may still be running, its clock stays enabled, and that is logged. The decoder
  has no reset line, so it cannot be stopped, and it could still write to a buffer that was
  returned. The C driver does not wait. The case with jobs left over has not run on hardware.
- DEV-81. A slice whose command count overflows 32 bits is refused, and its frame is completed
  with an error. Only slice segments that are out of order lead there. In the C driver the new
  size becomes 0 and passes the check (`hevc_d_h265.c:273`), and the driver goes on with the
  frame. Found by reading the code.
- DEV-83. After a failed `STREAMON`, the controls of a buffer that stays queued are not completed.
  They are completed once, later. The C driver completes them at the failure
  (`hevc_d_video.c:595`) and again later, which triggers a warning. Found by reading the code.
- DEV-84. When the minimum clock rate cannot be set, the driver logs it and decodes at the default
  rate, which is slower. In the C driver the power-on fails (`hevc_d_hw.c:330`), and `STREAMON` or
  the probe with it.
- DEV-104. The state of a bind lives until the last file descriptor is closed, and an old
  descriptor never reaches the state of a new bind. The C driver frees its state at unbind, while
  descriptors may still be open. Found by reading the code.
- DEV-149. The size of a stream is fixed at `STREAMON` of the OUTPUT queue. A picture that is
  larger than the CAPTURE format was at that moment is refused, and its frame is completed with an
  error. The C driver sizes its buffers later (`hevc_d_h265.c:345`), so it decodes such a picture
  when it is the first one. After other frames it can use a buffer that is too small. Stop and
  start both queues to change the resolution. Found by reading the code.
- DEV-150. A buffer for coefficients or prediction data grows at most eight times for one frame,
  to about 16 times its first size. Then the frame is completed with an error. The C driver grows
  it until the memory runs out (`hevc_d_h265.c:2132`). No stream that needs more is known. Found
  by reading the code.
- DEV-151. `VIDIOC_CREATE_BUFS` on the OUTPUT queue fails with `-EINVAL` when the number of planes
  is not 1. The C driver accepts any number (`hevc_d_video.c:500`), and `v4l2-compliance` reports
  that as a failure. Measured.
- DEV-152. The driver starts the next phase of the decoder in the interrupt thread. The C driver
  does it in the interrupt handler (`hevc_d_hw.c:228`). The decoding speed is the same.
- DEV-154. The input buffer of a frame that is refused comes back together with its picture. The C
  driver returns it earlier, when the frames before it have been parsed (`hevc_d_h265.c:2111`). So
  the input buffer of the next frame can come back first. The pictures come back in order in both.

## Not implemented

These parts of the C drivers are missing here.

- Writeback connectors (DEV-24).
- System sleep. In the display, decoder and IOMMU drivers the suspend and resume functions of the
  C drivers are missing. `pigra_v3d` has them, but they are not tested. The kernel configuration
  that comes with this stack disables suspend.
- Huge pages for GPU buffers. The C driver can use them when the kernel has transparent huge
  pages, and has the module parameter `super_pages` for it. `pigra_v3d` has no such parameter and
  reports no support (`DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES` is 0).
- Some debugfs files. `pigra_v3d` has `bo_stats`, but not `v3d_ident`, `v3d_regs`, `v3d_mm` and
  `measure_clock`. The files of `pigra_drm` are in `pigra_drm/` at the top of debugfs, not in the
  directory of the DRM device, and only root can read them. `hvs_regs`, `hvs_underrun`, `mop_regs`
  and `moplet_regs` are missing. `hdmi0_regs` and `hdmi1_regs` show a selection of the registers.
  The `state` file of the DRM device has no HVS block. The files `hvs_dump` and
  `pigra_v3d/counters` are our own.
- Trace points. The C GPU driver has 17 trace events for submits, interrupts, CPU jobs, cache
  cleans and resets (`v3d_trace.h`). `pigra_v3d` has none.
- The device tree options `hpd-gpios` and `wifi-2.4ghz-coexistence` of the HDMI nodes. No device
  tree of the Raspberry Pi 5 uses them.

These are outside what the stack replaces or was tested on.

- DSI, DPI and composite video. On a Raspberry Pi 5 these outputs belong to the RP1 chip and have
  drivers of their own (`drivers/gpu/drm/rp1`). This stack neither replaces nor changes them, and
  it was not tested with them.
- The firmware display driver (`vc4_firmware_kms.c`). Only the full KMS driver is replaced.
- Other Raspberry Pi models. The drivers contain only the code paths for the BCM2712.
- BCM2712 stepping C0. The driver detects the stepping and has the register layouts of C0 and D0,
  but only D0 was tested.
