# pigra

Experimental Linux kernel drivers for the graphics and media hardware of the Raspberry Pi 5 (BCM2712), written in Rust.
They replace four in-tree C drivers behind the same device nodes, so Mesa, FFmpeg, mpv and Wayland compositors run
on them unchanged.

| module | hardware | replaces |
|---|---|---|
| `pigra_iommu` | the three BCM2712 IOMMUs | `bcm2712-iommu` |
| `pigra_drm` | display: HVS, pixel valves, HDMI video, audio and CEC | `vc4` |
| `pigra_v3d` | the V3D 7.1 GPU | `v3d` |
| `pigra_hevc` | the HEVC decoder | `rpi-hevc-dec` |

**Status: experimental.** The stack is tested by its author on one board, a Raspberry Pi 5 Model B with
the D0 stepping of the BCM2712. Everything, the kernel included, was built and tested with Rust 1.101.0 on Linux 7.4.0; other
versions are untested. Expect bugs. A bug in a kernel driver can hang the machine and lose unsaved data. This
project is not affiliated with Raspberry Pi Ltd or Broadcom.

## An experiment with AI

This project is a large experiment. It asks whether AI can carry a complex project through its whole development: rewrite
a set of kernel drivers in Rust, and then debug the rewritten drivers on real hardware until they match the originals. AI
wrote and debugged the code under the direction of the author, who made the decisions and tested the result on their board.
Judge the code with that in mind.

## What works

- OpenGL ES, OpenGL and Vulkan through Mesa's `v3d` and `v3dv`, including compute and performance counters.
- Two HDMI outputs up to 4K60, hotplug, atomic modesetting, overlay planes with scaling and YUV formats, cursor, async page
  flips, interlaced and stereo modes, gamma and colour matrix, HDMI audio, CEC.
- HEVC decoding, 8 and 10 bit, through the stateless V4L2 API, with zero-copy display.
- Unbinding and rebinding the display, GPU and decoder drivers at run time.

What is missing or behaves differently on purpose: [docs/differences.md](docs/differences.md). In short: no DSI, DPI or
composite output, no writeback connectors, no system sleep.

## Performance

The aim is parity with the C drivers. 3D alone and video decoding alone run at the same speed, to about 1 %. Both columns are
from the same overclocked board on the same day:

| | pigra | C drivers |
|---|---|---|
| glmark2 (all 33 scenes), window | 2091 | 2094 |
| glmark2 (all 33 scenes), off screen | 880 | 888 |
| HEVC 3840x2160, 8 bit, 118 Mbit/s | 95 fps | 94 fps |
| HEVC 3840x2160, 10 bit, 29 Mbit/s | 61 fps | 61 fps |

**With two monitors under load, pigra puts more frames on the screen.** With 3D in a window on one monitor and a 4K video on
the other, the C driver makes each output wait for the other, so both run at the rate of the slower one. pigra schedules
the frames of each output on its own:

| new frames per second on the screen | pigra | C drivers |
|---|---|---|
| monitor with 3D | 9.6 | 4.0 |
| monitor with the 4K video | 4.0 | 4.0 |

The price is the benchmark score: the GPU also draws the additional frames of the desktop, and glmark2 itself, with
four scenes, scores 73 against 93 in this case.

Method, clocks and the remaining numbers: [docs/performance.md](docs/performance.md).

## Installation

The drivers need a kernel built with Rust support, which Raspberry Pi OS does not ship. `pigra.sh` builds that kernel and
the modules on the Pi and installs both next to the distribution's kernel. The first boot is a one-shot trial: the next
reboot is back on the distribution's kernel until you enable the stack yourself.

```sh
./pigra.sh kernel         # fetch and build Linux 7.4.0 (rpi-7.4.y)
./pigra.sh build          # build the four modules
./pigra.sh install        # install both, prepare one trial boot
sudo reboot "0 tryboot"   # boot it once
./pigra.sh check          # PASS or FAIL
./pigra.sh enable         # every boot from now on
```

Read [docs/install.md](docs/install.md) first: it lists the packages, what is written where, and how to go back.

### mpv and ffmpeg: turn the decoder on

Both programs decode in software unless told otherwise, and then the HEVC decoder of the Pi stays idle. These are defaults
of the programs, not of the drivers.

**mpv** needs `hwdec=auto`:

```sh
mkdir -p ~/.config/mpv && echo 'hwdec=auto' >> ~/.config/mpv/mpv.conf
```

With a 4K 10 bit clip this takes the load of mpv from more than three CPU cores to 6 % of one, and from about 340 dropped
frames in 20 seconds to none.

**ffmpeg** needs `-hwaccel drm` before `-i`, for example to convert HEVC to H.264:

```sh
ffmpeg -hwaccel drm -i input.mp4 -vf scale=1920:1080,format=yuv420p -c:v libx264 -preset veryfast output.mp4
```

This made the conversion of 4K HEVC to 1080p H.264 1.8 times as fast, and that of 1080p HEVC 1.2 times, with a bit-identical
result. The encoder still runs on the CPU, because the Pi 5 has no hardware encoder. All numbers:
[docs/performance.md](docs/performance.md).

## Source layout

- `kernel/{iommu,drm,v3d,hevc}`: the kernel modules, built by Kbuild. Rust, with C shims where the kernel has no Rust
  interface yet.
- `crates/`: the hardware logic, `no_std` Rust without kernel dependencies. The modules compile these files directly.
- `crates/pigra-cref`: functions of the original C drivers, which the tests compare the Rust code with.
- `pigra.sh`, `etc/`: build and installation.

Comments cite the C driver a piece of code mirrors as `file.c:line`, in the Linux 7.4.0 tree of `raspberrypi/linux`
(`3e8f79254681`). Tests run on any machine with an AArch64 Linux or macOS toolchain:

```sh
cargo test --workspace
```

## Reporting problems

Open an issue with the output of `./pigra.sh status` and `./pigra.sh check`, the kernel log, the monitor and mode, and what
you were running. Please check first whether the distribution's kernel shows the same problem.

## Licence and authorship

Copyright (C) 2026 Aleksei Riapolov, the original author of pigra.

GPL-2.0-only, see [LICENSE](LICENSE). The drivers are derived from the C drivers in the Raspberry Pi Linux kernel, so they stay
under the licence of the kernel. You may use, change and pass them on under its terms. Whoever passes them on, changed or
not, has to keep the copyright notices, this one included, mark the changes, and offer the source code under the same licence.

[NOTICE](NOTICE) lists the source files, their copyright holders and the notices of the parts under other licences.
