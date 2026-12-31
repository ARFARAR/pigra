# Installing pigra on a Raspberry Pi 5

**This is experimental kernel code. It can hang the machine, corrupt what is on the screen, and lose data that was
not written to disk. Back up everything you care about first, and do not install it on a machine you depend on.**

The stack is four kernel modules (IOMMU, display, 3D, HEVC decoder) and a kernel of its own to run them. It is
installed *next to* the distribution's kernel. Your current kernel, its modules, its overlays and your `cmdline.txt`
are not touched, and `config.txt` changes only when you run `enable`. Until then a normal boot is exactly what it was.

## What you need

- A Raspberry Pi 5. The stack has been tested on a Raspberry Pi 5 Model B only.
- A monitor on HDMI. The display driver drives the two HDMI outputs, not DSI, DPI or composite.
- 64-bit Raspberry Pi OS based on Debian 13 (trixie), booting from an SD card, NVMe or USB disk with an ordinary
  `root=PARTUUID=...` ext4 root file system. The pigra kernel boots without an initramfs, so an encrypted, LVM or
  `root=UUID=...` root does not work; `install` refuses it.
- `dtoverlay=vc4-kms-v3d` in `config.txt` (the default of Raspberry Pi OS).
- About 15 GB of free disk space for the kernel sources and build, and about 60 MB on `/boot/firmware`.
- Cooling and a proper power supply: the kernel build loads all cores for a long time.
- A second way in: SSH from another computer, and ideally a serial console (see Troubleshooting).

System sleep (suspend) is switched off in this kernel. Overlays that you added to `/boot/firmware/overlays` yourself
are not seen by the pigra kernel, which has its own overlay directory: copy them to `/boot/firmware/pigra/overlays`
after `install`, and move them away again before `uninstall`.

## 1. Packages

```sh
sudo apt update
sudo apt install git build-essential bc bison flex libssl-dev libelf-dev libdw-dev zlib1g-dev libclang-dev kmod xz-utils
```

Install Rust with [rustup](https://rustup.rs), then exactly this toolchain and this version of bindgen:

```sh
rustup toolchain install 1.101.0 --profile minimal --component rust-src,rustfmt
cargo +1.101.0 install --locked --version 0.72.1 bindgen-cli
```

The kernel and the modules must be built by the same compiler. `pigra.sh` checks that and never picks another one. If
your Rust 1.101.0 was not installed by rustup, name it: `PIGRA_RUSTC=/path/to/rustc ./pigra.sh ...`.

## 2. Kernel

```sh
./pigra.sh kernel
```

This fetches the Raspberry Pi kernel (`rpi-7.4.y`, Linux 7.4.0, one fixed commit) into `./linux`, configures it and
builds it. The configuration is `bcm2712_defconfig` plus the options listed with their reasons in `kernel_options` in
`pigra.sh`. The build took about an hour on an overclocked board (CPU 2.9 GHz) with an NVMe disk; expect longer at the
default clocks or on an SD card. It can be interrupted and started again with the same command.

To keep the sources elsewhere, pass a directory, and pass the same one to `build` and `install`:
`./pigra.sh kernel /path/to/linux`.

## 3. Modules

```sh
./pigra.sh build
```

## 4. Install

```sh
./pigra.sh install
```

`install` asks for your password through `sudo`. It checks everything it can before the first change, and undoes its
changes if a later step fails. It creates:

| path | content |
|---|---|
| `/boot/firmware/pigra/` | kernel, device trees, overlays, `cmdline.txt` |
| `/boot/firmware/tryboot.txt` | your `config.txt` plus a block that selects the directory above |
| `/lib/modules/<release>/` | the modules of the pigra kernel, ours in `extra/pigra/` |
| `/etc/modprobe.d/pigra.conf` | the order in which the modules load |
| `/etc/udev/rules.d/61-pigra-dma-heap.rules` | the right memory heap for video buffers |
| `/var/lib/pigra/manifest` | the list of all of these, for `uninstall` |

The `cmdline.txt` in there is a copy of the one your system booted with, plus a blacklist of the in-tree drivers for
the same hardware. Later changes to your own `cmdline.txt` do not reach it.

If `config.txt` already contains `kernel=`, `os_prefix=`, `cmdline=` or a similar line, `install` stops. The block
sets the same names again further down, and the Raspberry Pi documentation does not say which of two values wins.
Remove those lines, or use `./pigra.sh install --force-config` and see whether the trial boot passes `check`.

## 5. Trial boot

```sh
sudo reboot "0 tryboot"
```

This boots pigra **once**. The next reboot, or switching the power off and on, brings the distribution's kernel back.
Once you are logged in again:

```sh
./pigra.sh check
```

It prints one `PASS` or `FAIL` line for each thing it looks at and changes nothing. Then use the machine for a while:
start your desktop, play a video, run a 3D program. Run `check` again afterwards, because it also looks for errors in
the kernel log.

## 6. Enable

When the trial boot is good, and while it is still running:

```sh
./pigra.sh enable
```

From now on every boot is a pigra boot. `enable` runs `check` first and refuses if it fails. It keeps your previous
`config.txt` as `config.txt.pre-pigra`.

## Going back

```sh
./pigra.sh disable        # the next boot is the distribution's kernel; also prepares a new trial boot
sudo reboot
./pigra.sh uninstall      # only while the distribution's kernel runs
```

`uninstall` removes exactly the files that `install` recorded. If it finds other files in the two directories it is
about to delete, it lists them and stops. The kernel tree in `./linux` is yours to delete.

**If the machine no longer boots after `enable`**, take the SD card or disk to another computer, open the boot
partition, and in `config.txt` delete everything from the line `# >>> pigra.sh >>>` to the line `# <<< pigra.sh <<<`,
or replace `config.txt` by `config.txt.pre-pigra`. Back on the Pi, run `./pigra.sh disable` and `./pigra.sh uninstall`.

## Updating

After pulling a new version of this repository: `disable`, reboot, `uninstall`, then `kernel` if the kernel commit
changed, `build`, `install`, and a trial boot again. There is no update in place.

While the pigra kernel runs, do not use `rpi-update`: it writes into the boot directory of the running kernel.
Ordinary `apt upgrade` is fine; it updates the distribution's kernel, which stays bootable.

## Troubleshooting

**The screen stays black, or the machine hangs, on a trial boot.** Wait a minute and try SSH. If that fails too,
switch the power off and on: the distribution's kernel boots.

**`check` says the running kernel is not ours, right after `sudo reboot "0 tryboot"`.** The firmware did not use
`tryboot.txt`, or did not accept the `pigra/` directory. `tr '\0' '\n' < /proc/device-tree/chosen/user-warnings` shows
what the firmware complained about; a line about a missing initramfs is normal.

**`./pigra.sh kernel` stops with "the kernel cannot use this Rust toolchain".** The lines above it come from the kernel
and name the missing piece: `rust-src`, `bindgen` or `libclang`.

**The power failed during `install` or `uninstall`.** Run `./pigra.sh uninstall`: it removes whatever is there. Then
install again.

**You are about to report a bug.** The modules log little by default. Each one has a parameter that adds the steps of
its normal work to the kernel log; switch it on before you reproduce the problem:
`echo 1 | sudo tee /sys/module/pigra_{iommu,drm,v3d,hevc}/parameters/verbose`

**The display works but 3D is slow.** `glxinfo -B` (package `mesa-utils`) should name V3D, not llvmpipe.

**Logs.** The kernel log of the running boot, and of the one before it:

```sh
journalctl -k -b 0 > this-boot.txt
journalctl -k -b -1 > previous-boot.txt
```

The second works only if the journal survives a reboot. To make it persistent, before the trial boot:

```sh
sudo mkdir -p /etc/systemd/journald.conf.d
printf '[Journal]\nStorage=persistent\n' | sudo tee /etc/systemd/journald.conf.d/persistent.conf
sudo systemctl restart systemd-journald
```

**Serial console.** A hang often leaves nothing in the journal. The Raspberry Pi 5 has a three-pin debug connector
labelled `UART`; a Raspberry Pi Debug Probe fits it. `console=serial0,115200` in `cmdline.txt` sends the kernel log
there. Take `quiet` out of `/boot/firmware/pigra/cmdline.txt` to see all of it, and record it on the other
computer at 115200 baud.

**Reporting a problem.** Include the output of `./pigra.sh status` and `./pigra.sh check`, the kernel log, your board
revision (`tr -d '\0' < /proc/device-tree/model`), the monitor and its mode, and what you were running. A kernel log
contains the Ethernet and Wi-Fi addresses and the serial numbers of your devices: look through it before you post it.
