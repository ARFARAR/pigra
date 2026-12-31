# Performance

Measured on one board, with both stacks on the same day, the same kernel build, the same user space and the same
settings. "pigra" is the four modules of this repository; "C drivers" is `vc4`, `v3d`, `rpi-hevc-dec` and
`bcm2712-iommu` of the same kernel.

**The board is overclocked** (CPU 2.9 GHz, V3D 1.35 GHz), for both columns alike. A Raspberry Pi 5 at its default clocks
is slower, with either stack. The point of the numbers is the comparison of the two columns, not their size.

## 3D: glmark2

`glmark2-es2-wayland -b shading -b refract -b terrain -b build:use-vbo=true` in a labwc session, 23 runs in a window
of 800x600 and 23 off screen, alternately, over 30 minutes. Median, with the 10th and 90th percentile in brackets.

| | pigra | C drivers | ratio |
|---|---|---|---|
| window: score | 1576 (1568–1583) | 1556 (1544–1580) | 101.3 % |
| window: build, fps | 3358 (3332–3379) | 3292 (3269–3380) | 102.0 % |
| window: shading, fps | 2760 (2747–2779) | 2752 (2712–2771) | 100.3 % |
| window: refract, fps | 105 (105–107) | 105 (105–106) | 100.0 % |
| window: terrain, fps | 85 (84–85) | 84 (83–86) | 101.2 % |
| off screen: score | 591 (588–592) | 589 (586–592) | 100.3 % |
| off screen: build, fps | 1131 (1126–1136) | 1133 (1129–1138) | 99.8 % |
| off screen: shading, fps | 1049 (1043–1057) | 1044 (1032–1055) | 100.5 % |
| off screen: refract, fps | 103 (101–103) | 101 (101–103) | 102.0 % |
| off screen: terrain, fps | 84 (83–84) | 83 (82–84) | 101.2 % |

## 3D next to a 4K video

With a 4K video on one monitor and glmark2 in a window on the other, the GPU is saturated. pigra then puts more than twice
as many frames on the glmark2 monitor and loses none on the video monitor, while the score of glmark2 itself is lower:

| | pigra | C drivers |
|---|---|---|
| glmark2 in a window, score (16 runs) | 73 (73–75) | 93 (91–95) |
| glmark2 off screen, score (10 runs) | 45 (44–45) | 45 (44–46) |
| new frames per second on the glmark2 monitor | 9.6 | 4.0 |
| new frames per second on the video monitor | 4.0 | 4.0 |

Brackets are minimum and maximum here. The C driver makes a flip on one output wait for the other, so both monitors run
at the rate of the slower one. pigra flips the outputs independently (DEV-22 in [differences.md](differences.md)). The
compositor then draws more frames, and glmark2 gets less of the GPU. Off screen the compositor has nothing to draw, and
the scores are equal. The video is `mpv --vo=gpu --gpu-api=vulkan --hwdec=drm-copy --fs` with a 3840x2160, 24 fps,
10 bit clip. The frames on screen are counted from the framebuffer changes in the DRM state.

## HEVC decoding

`ffmpeg -benchmark -hwaccel drm -i CLIP -f null -`, frames per second, median of three runs. The decoded frames of both
stacks are identical: the `framemd5` of every whole clip is the same.

| clip | pigra | C drivers |
|---|---|---|
| 3840x2160, 60 fps, 8 bit, 118 Mbit/s | 95 | 94 |
| 3840x2160, 24 fps, 10 bit, 3.6 Mbit/s | 59 | 60 |
| 3840x2160, 24 fps, 10 bit, 29 Mbit/s | 61 | 61 |
| 1920x1080, 24 fps, 8 bit, 7.7 Mbit/s | 356 | 356 |
| 1920x1080, 24 fps, 10 bit, 7.8 Mbit/s | 234 | 234 |

## mpv with and without `hwdec=auto`

mpv decodes in software by default. `mpv --no-config --length=20 --fs CLIP`, without and with `--hwdec=auto`, on pigra only,
two runs each. CPU is the load of the mpv process, where 100 % is one core. 20 seconds of these clips are 480 frames.

| clip | default: CPU | default: dropped frames | `hwdec=auto`: CPU | `hwdec=auto`: dropped frames |
|---|---|---|---|---|
| 3840x2160, 24 fps, 10 bit | 318 %, 332 % | 337, 347 | 6 %, 6 % | 0, 0 |
| 1920x1080, 24 fps, 8 bit | 68 %, 69 % | 31, 30 | 5 %, 5 % | 0, 0 |

With `hwdec=auto` the frames also go to the GPU without a copy. mpv 0.40.0, one monitor, 3440x1440 at 60 Hz.

## Converting HEVC to H.264 with and without `-hwaccel drm`

ffmpeg decodes in software by default. `ffmpeg [-hwaccel drm] -i CLIP -an ... -c:v libx264 -preset veryfast -f md5 -`, output
1920x1080 `yuv420p`, on pigra only, **one run each**. The MD5 of the encoded stream is the same with and without the option.
CPU time is the user time of ffmpeg, summed over all cores.

| clip | frames | default | `-hwaccel drm` | speed | CPU time |
|---|---|---|---|---|---|
| 3840x2160, 24 fps, 10 bit | 240 | 20.0 fps | 37.0 fps | 1.8x | 44 s → 20 s |
| 3840x2160, 60 fps, 8 bit | 240 | 15.4 fps | 28.0 fps | 1.8x | 61 s → 32 s |
| 1920x1080, 24 fps, 8 bit | 480 | 30.4 fps | 37.5 fps | 1.2x | 60 s → 47 s |

The rest of the time is the encoder, which runs on the CPU. A slower preset leaves less to gain.

## Setup

- Raspberry Pi 5 Model B Rev 1.1, BCM2712 stepping D0, no throttling during the runs, NVMe disk.
- `config.txt`: `arm_freq=2900`, `v3d_freq=1350`, `over_voltage_delta=20000`.
- Kernel command line: `iommu.strict=0`, as the desktop of the author runs; 320 MiB of CMA.
- Two monitors, 3440x1440 at 60 Hz and at 100 Hz.
- Linux 7.4.0 (`rpi-7.4.y`, `3e8f79254681`), rustc 1.101.0, Mesa 26.2.8, FFmpeg 7.1.6, labwc 0.20.2, glmark2 2023.01.
- CPU governor: `ondemand`.
- The tables of glmark2 alone and of HEVC decoding are from this build. The other sections were measured with the
  build before it (rustc 1.99.1).
