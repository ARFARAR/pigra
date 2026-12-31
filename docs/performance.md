# Performance

Measured on one board, with both stacks on the same day, the same kernel build, the same user space and the same
settings. "pigra" is the four modules of this repository; "C drivers" is `vc4`, `v3d`, `rpi-hevc-dec` and
`bcm2712-iommu` of the same kernel.

**The board is overclocked** (CPU 2.9 GHz, V3D 1.35 GHz), for both columns alike. A Raspberry Pi 5 at its default clocks
is slower, with either stack. The point of the numbers is the comparison of the two columns, not their size.

## 3D: glmark2

`glmark2-es2-wayland` with its default suite of 33 scenes in a labwc session, three runs in a window of 800x600 and three
off screen (`--off-screen`), alternately, each stack after a fresh boot. Median, with minimum and maximum in brackets.

| score | pigra | C drivers | ratio |
|---|---|---|---|
| window | 2091 (2080–2104) | 2094 (2014–2107) | 99.9 % |
| off screen | 880 (880–884) | 888 (883–892) | 99.1 % |

In a window the two stacks are equal. Off screen, pigra is about 1 % slower, and that holds for nearly all scenes. The
medians of the single scenes follow. Between runs a scene varies by up to 5 % with pigra and up to 14 % with the C drivers,
so a difference of a few per cent in one scene means nothing by itself.

| scene, fps | window: pigra | C drivers | ratio | off screen: pigra | C drivers | ratio |
|---|---|---|---|---|---|---|
| build (use-vbo=false) | 2472 | 2512 | 98.4 % | 1009 | 1031 | 97.9 % |
| build (use-vbo=true) | 3381 | 3358 | 100.7 % | 1109 | 1130 | 98.1 % |
| texture (nearest) | 2641 | 2696 | 98.0 % | 1031 | 1051 | 98.1 % |
| texture (linear) | 2611 | 2666 | 97.9 % | 1027 | 1048 | 98.0 % |
| texture (mipmap) | 2700 | 2765 | 97.6 % | 1048 | 1064 | 98.5 % |
| shading (gouraud) | 2664 | 2755 | 96.7 % | 1028 | 1047 | 98.2 % |
| shading (blinn-phong-inf) | 2682 | 2649 | 101.2 % | 1030 | 1047 | 98.4 % |
| shading (phong) | 2467 | 2449 | 100.7 % | 1001 | 1007 | 99.4 % |
| shading (cel) | 2419 | 2415 | 100.2 % | 996 | 1002 | 99.4 % |
| bump (high-poly) | 1252 | 1240 | 101.0 % | 725 | 727 | 99.7 % |
| bump (normals) | 3145 | 3142 | 100.1 % | 1120 | 1135 | 98.7 % |
| bump (height) | 2972 | 2970 | 100.1 % | 1091 | 1097 | 99.5 % |
| effect2d (edge) | 1266 | 1270 | 99.7 % | 722 | 725 | 99.6 % |
| effect2d (blur) | 575 | 583 | 98.6 % | 434 | 436 | 99.5 % |
| pulsar | 3363 | 3404 | 98.8 % | 1186 | 1197 | 99.1 % |
| desktop (blur) | 287 | 288 | 99.7 % | 303 | 304 | 99.7 % |
| desktop (shadow) | 1026 | 1017 | 100.9 % | 941 | 949 | 99.2 % |
| buffer (map) | 656 | 654 | 100.3 % | 589 | 582 | 101.2 % |
| buffer (subdata) | 603 | 586 | 102.9 % | 550 | 554 | 99.3 % |
| buffer (interleaved, map) | 704 | 696 | 101.1 % | 605 | 615 | 98.4 % |
| ideas | 2492 | 2476 | 100.6 % | 834 | 857 | 97.3 % |
| jellyfish | 1706 | 1705 | 100.1 % | 903 | 915 | 98.7 % |
| terrain | 83 | 84 | 98.8 % | 84 | 84 | 100.0 % |
| shadow | 321 | 322 | 99.7 % | 284 | 285 | 99.6 % |
| refract | 105 | 105 | 100.0 % | 101 | 104 | 97.1 % |
| conditionals (f-steps=0, v-steps=0) | 3642 | 3639 | 100.1 % | 1193 | 1204 | 99.1 % |
| conditionals (f-steps=5, v-steps=0) | 2864 | 2852 | 100.4 % | 1190 | 1198 | 99.3 % |
| conditionals (f-steps=0, v-steps=5) | 3636 | 3608 | 100.8 % | 1197 | 1205 | 99.3 % |
| function (f-complexity=low, f-steps=5) | 3252 | 3261 | 99.7 % | 1200 | 1208 | 99.3 % |
| function (f-complexity=medium, f-steps=5) | 2379 | 2374 | 100.2 % | 1073 | 1079 | 99.4 % |
| loop (f-loop=false, f-steps=5, v-steps=5) | 3187 | 3163 | 100.8 % | 1199 | 1207 | 99.3 % |
| loop (f-steps=5, f-uniform=false, v-steps=5) | 3166 | 3153 | 100.4 % | 1198 | 1208 | 99.2 % |
| loop (f-steps=5, f-uniform=true, v-steps=5) | 2256 | 2258 | 99.9 % | 1092 | 1097 | 99.5 % |

## 3D next to a 4K video

With a 4K video on one monitor and glmark2 in a window on the other, the GPU is saturated. glmark2 runs four scenes here
(`-b shading -b refract -b terrain -b build:use-vbo=true`), so its scores do not compare with the table above. pigra puts
more than twice as many frames on the glmark2 monitor and loses none on the video monitor, while the score of glmark2
itself is lower:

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
