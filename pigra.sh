#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
#
# pigra.sh - build, install, try, enable and remove the pigra driver stack on a Raspberry Pi 5.
#
#   ./pigra.sh kernel [DIR]                      fetch, configure and build the kernel the drivers need (default ./linux)
#   ./pigra.sh build [KDIR]                      build the four modules and the device-tree overlay against KDIR
#   ./pigra.sh install [--force-config] [KDIR]   install both next to the distribution's kernel, prepare one trial boot
#   ./pigra.sh check                             judge the running boot: PASS/FAIL lines, exit code 0 or 1
#   ./pigra.sh enable                            make every boot a pigra boot; only from a trial boot that passes check
#   ./pigra.sh disable                           back to the distribution's kernel from the next boot
#   ./pigra.sh uninstall                         remove what install put there, and nothing else
#   ./pigra.sh status                            show what is installed, enabled and running
#   ./pigra.sh --self-test                       run every command against a sandbox (Linux or macOS, no root)
#
# The distribution's kernel, modules, overlays and cmdline.txt are never changed. Everything lives in places of its own:
#   /boot/firmware/pigra/          kernel image, device trees, overlays and cmdline.txt, selected through os_prefix
#   /boot/firmware/tryboot.txt     config.txt plus the selection block: read for one boot by `reboot "0 tryboot"`
#   /lib/modules/<release>/        the modules of that kernel, ours in extra/pigra/
#   /etc/modprobe.d/pigra.conf, /etc/udev/rules.d/61-pigra-dma-heap.rules
#   /var/lib/pigra/manifest        every path above, for uninstall
# Our modules exist only under the release of our kernel, so no other kernel can load them, and our cmdline.txt
# blacklists the in-tree drivers of the same devices: the two driver stacks never run in one boot. config.txt is
# changed by `enable` and `disable` only.
#
# Each change is recorded before it is made and undone, newest first, when a later one fails or the script is
# interrupted. A file is written under a temporary name and renamed.
#
# Exit codes: 0 done or PASS; 1 failed, changes rolled back, or FAIL; 2 refused, nothing changed; 3 rollback failed.

set -uo pipefail
export LC_ALL=C
umask 022
export PATH="$PATH:/usr/sbin:/sbin"     # modinfo, depmod and modprobe are not on a normal user's PATH

readonly FAIL_RC=1 REFUSED_RC=2 ROLLBACK_RC=3
SELF_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd) || exit $REFUSED_RC
R=${PIGRA_TEST_ROOT:-}                  # root of every system path below; set by --self-test only

readonly KERNEL_URL=https://github.com/raspberrypi/linux.git
readonly KERNEL_COMMIT=3e8f79254681ef05e03aa559d7c7ac5b2776ffa0      # rpi-7.4.y, Linux 7.4.0
readonly RUST_TOOLCHAIN=1.101.0
readonly KDIR_DEFAULT=$SELF_DIR/linux

readonly DRIVERS="iommu drm v3d hevc"
readonly INTREE_DRIVERS=v3d,vc4,rpi_hevc_dec,pisp_be   # the same devices' in-tree drivers (pisp_be: see etc/pigra.conf)
# LSE atomics, RCpc loads and Cortex-A76 scheduling for the Rust code. Not -Ctarget-cpu: that would let the
# compiler use FP/SIMD registers, which the kernel does not save.
readonly MODULE_RUSTFLAGS='-Ctarget-feature=+lse,+rcpc -Ztune-cpu=cortex-a76'

readonly BOOT=$R/boot/firmware
readonly BOOT_DIR=$BOOT/pigra
readonly KERNEL_IMAGE=kernel_pigra.img
readonly CONFIG=$BOOT/config.txt
readonly CONFIG_BACKUP=$BOOT/config.txt.pre-pigra
readonly TRYBOOT=$BOOT/tryboot.txt
readonly MODULES=$R/lib/modules
readonly STATE_DIR=$R/var/lib/pigra
readonly MANIFEST=$STATE_DIR/manifest
readonly ETC_FILES="pigra.conf:/etc/modprobe.d/pigra.conf 61-pigra-dma-heap.rules:/etc/udev/rules.d/61-pigra-dma-heap.rules"
readonly NEW=.pigra-new OLD=.pigra-old  # suffixes of a file or directory being written / being removed
readonly SPACE_MARGIN_KB=16384          # kept free on each file system beyond what is copied

# The selection block. All names are relative, so they follow os_prefix: when the firmware rejects the prefix
# (no kernel or device tree there), it does not pick up our command line or overlay with the distribution's kernel.
readonly MARK_ID='pigra.sh >>>'
readonly MARK_BEGIN='# >>> pigra.sh >>>'
readonly MARK_JOINED='# >>> pigra.sh >>> (config.txt had no newline at its end)'
readonly MARK_END='# <<< pigra.sh <<<'
readonly BLOCK_BODY="[all]
os_prefix=pigra/
kernel=$KERNEL_IMAGE
cmdline=cmdline.txt
dtoverlay=pigra-iommu"

# Kernel options on top of bcm2712_defconfig: NAME VALUE REASON. VALUE is y, m, n, a quoted string, or `any`: y or
# m, selected by the other options and only checked. Every line is checked again after olddefconfig.
kernel_options() {
    cat <<'EOF'
LOCALVERSION "-v8-16k-pigra" a release name, and so a /lib/modules directory, of its own
RUST y the drivers are written in Rust
MODVERSIONS y the default; with it RUST needs GENDWARFKSYMS
DEBUG_INFO_NONE n GENDWARFKSYMS reads debug information
DEBUG_INFO_DWARF5 y GENDWARFKSYMS reads debug information
GENDWARFKSYMS y symbol versions for Rust symbols; replaces GENKSYMS
DRM y the kernel crate has its drm module only when DRM is built in (rust/kernel/lib.rs)
BCM2712_IOMMU y selects the page-table format pigra_iommu calls; the overlay takes its devices away
IOMMU_PT any page-table library, selected by BCM2712_IOMMU
IOMMU_PT_BCM2712 any page-table format, selected by BCM2712_IOMMU
DRM_V3D m selects the helpers pigra_v3d links to; a module, so that it can stay unloaded
DRM_SCHED any GPU scheduler, selected by DRM_V3D
DRM_EXEC any buffer locking, selected by DRM_V3D
DRM_GEM_SHMEM_HELPER any buffer objects, selected by DRM_V3D
DRM_VC4 m selects the helpers pigra_drm links to; a module, so that it can stay unloaded
DRM_VC4_HDMI_CEC y pigra_drm registers CEC adapters
DRM_DISPLAY_HELPER any HDMI helpers, selected by DRM_VC4
DRM_GEM_DMA_HELPER any buffer objects of the display, selected by DRM_VC4
SND_SOC_HDMI_CODEC any HDMI audio, selected by DRM_VC4
CEC_CORE any selected by DRM_VC4_HDMI_CEC
I2C_BRCMSTB m the DDC bus of the HDMI connectors; etc/pigra.conf loads it by name
VIDEO_RPI_HEVC_DEC m selects the V4L2 parts pigra_hevc links to; a module, so that it can stay unloaded
V4L2_MEM2MEM_DEV any selected by VIDEO_RPI_HEVC_DEC
VIDEOBUF2_DMA_CONTIG any selected by VIDEO_RPI_HEVC_DEC
VIDEO_RASPBERRYPI_PISP_BE m shares the decoder's IOMMU, so it must load after it: not built in
DMABUF_HEAPS_SYSTEM y video buffers behind the IOMMU
SUSPEND n the stack has no tested system sleep support
PM_SLEEP n follows from SUSPEND
DPM_WATCHDOG n watches device sleep, which is off
DRM_PANIC n the stack is tested without it
PREEMPT_DYNAMIC n the stack is tested without it
EOF
}

# ---------- messages, privileges, rollback ----------
UNDO=(); WORK=""
refuse() { echo "REFUSED: $*" >&2; exit $REFUSED_RC; }     # only before the first change
die() { echo "FAIL: $*" >&2; exit $FAIL_RC; }              # the EXIT trap rolls back
step() { echo "--- $*"; }
usage() { sed -n '4,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2; exit $REFUSED_RC; }
need() { local c; for c in "$@"; do command -v "$c" > /dev/null || refuse "$c not found; see docs/install.md for the packages"; done; }

# as_root CMD...: the only way this script changes the system.
as_root() { if [ "$(id -u)" = 0 ]; then "$@"; else sudo "$@"; fi; }

on_exit() {
    local rc=$? i bad=0
    trap - EXIT
    trap '' INT TERM HUP                # nothing may interrupt the rollback
    if [ ${#UNDO[@]} -gt 0 ]; then
        echo "=== undoing ${#UNDO[@]} change(s), newest first"
        for ((i = ${#UNDO[@]} - 1; i >= 0; i--)); do
            eval "${UNDO[i]}" || { echo "ROLLBACK FAILED: ${UNDO[i]}" >&2; bad=1; }
        done
        sync
        if [ $bad = 1 ]; then rc=$ROLLBACK_RC; elif [ "$rc" = 0 ]; then rc=$FAIL_RC; fi
    fi
    [ -z "$WORK" ] || rm -rf "$WORK"
    exit "$rc"
}
begin() {
    WORK=$(mktemp -d "${TMPDIR:-/tmp}/pigra.XXXXXX") || refuse "cannot create a temporary directory"
    trap on_exit EXIT
    trap 'exit 130' INT TERM HUP
    trap ':' PIPE                       # a closed output pipe must not skip the rollback
}
commit() { UNDO=(); sync; }
undo() { UNDO+=("$(printf '%q ' "$@")"); }

restore_file() { as_root cp "$2" "$1$NEW" && as_root mv -f "$1$NEW" "$1"; }
remove_file() { [ ! -e "$1" ] || as_root rm -f "$1"; }
move_back() { [ ! -e "$1" ] || as_root mv "$1" "$2"; }
remove_dir() { [ ! -d "$1" ] || as_root rmdir "$1"; }
# remove_tree PATH: a recursive delete, only of the two directories this script creates and their temporary names.
remove_tree() {
    case $1 in
        "$BOOT_DIR" | "$BOOT_DIR$NEW" | "$BOOT_DIR$OLD") ;;
        "$MODULES/$REL" | "$MODULES/$REL$NEW" | "$MODULES/$REL$OLD") [ -n "$REL" ] || return 1 ;;
        *) echo "remove_tree: $1 is not ours" >&2; return 1 ;;
    esac
    [ ! -e "$1" ] || as_root rm -rf "$1"
}
# put DST SRC: DST gets the bytes of SRC. unput DST: DST is removed.
put() {
    undo remove_file "$1$NEW"
    remember "$1"
    { as_root cp "$2" "$1$NEW" && as_root mv -f "$1$NEW" "$1" && cmp -s "$2" "$1"; } || die "cannot write $1"
    echo "    wrote $1"
}
unput() {
    [ -e "$1" ] || return 0
    remember "$1"
    as_root rm -f "$1" || die "cannot remove $1"
    echo "    removed $1"
}
remember() {
    local copy=$WORK/undo.${#UNDO[@]}
    if [ -e "$1" ]; then
        cp "$1" "$copy" || die "cannot save $1"
        undo restore_file "$1" "$copy"
    else
        undo remove_file "$1"
    fi
}
# put_tree DST SRC: DST does not exist yet; it appears complete or not at all.
put_tree() {
    undo remove_tree "$1$NEW"
    as_root cp -R "$2" "$1$NEW" || die "cannot write $1$NEW"
    undo remove_tree "$1"
    as_root mv "$1$NEW" "$1" || die "cannot create $1"
    echo "    wrote $1/"
}

# ---------- config.txt and the command line ----------
# read_text FILE: TEXT = its bytes, a missing final newline included.
read_text() { TEXT=$(cat "$1" && printf x) || return 1; TEXT=${TEXT%x}; }
mentions_us() { grep -qF "$MARK_ID" "$1" || grep -qE '^[[:space:]]*os_prefix=pigra/' "$1"; }
# add_block IN OUT / strip_block IN OUT: exact inverses; strip_block fails on a block that was edited.
add_block() {
    read_text "$1" || return 1
    case $TEXT in
        '' | *$'\n') printf '%s%s\n%s\n%s\n' "$TEXT" "$MARK_BEGIN" "$BLOCK_BODY" "$MARK_END" > "$2" ;;
        *) printf '%s\n%s\n%s\n%s\n' "$TEXT" "$MARK_JOINED" "$BLOCK_BODY" "$MARK_END" > "$2" ;;
    esac
}
strip_block() {
    local before after mark
    read_text "$1" || return 1
    for mark in "$MARK_BEGIN" "$MARK_JOINED"; do
        case $TEXT in *"$mark"$'\n'"$BLOCK_BODY"$'\n'"$MARK_END"$'\n'*) ;; *) continue ;; esac
        before=${TEXT%%"$mark"$'\n'*}
        after=${TEXT#*"$MARK_END"$'\n'}
        # The newline added in front of the block goes too, unless lines were added behind the block since.
        if [ "$mark" = "$MARK_JOINED" ] && [ -z "$after" ]; then before=${before%$'\n'}; fi
        printf '%s%s' "$before" "$after" > "$2" || return 1
        ! mentions_us "$2"
        return
    done
    return 1
}
# conflicts FILE [DEPTH]: the lines of FILE, and of the files it includes, that set what the block sets or that would
# make the firmware load other boot files than ours.
conflicts() {
    local file name depth=${2:-0}
    grep -nE '^[[:space:]]*((kernel|os_prefix|overlay_prefix|cmdline|device_tree|ramfsfile|upstream_kernel)[[:space:]]*=|initramfs[[:space:]])' "$1" \
        | sed "s|^|    $(basename "$1"):|"
    [ "$depth" -lt 5 ] || return 0      # an include cycle ends here
    sed -nE 's/^[[:space:]]*include[[:space:]]+([^[:space:]]+).*/\1/p' "$1" | while IFS= read -r name; do
        file=$BOOT/$name
        [ ! -f "$file" ] || conflicts "$file" $((depth + 1))
    done
}
check_config() {        # check_config FORCE
    local found
    [ -f "$CONFIG" ] || refuse "$CONFIG not found"
    ! mentions_us "$CONFIG" || refuse "$CONFIG already selects pigra, but there is no manifest: remove those lines by hand"
    grep -qE '^[[:space:]]*dtoverlay=vc4-kms-v3d(-pi5)?([,[:space:]]|$)' "$CONFIG" \
        || refuse "$CONFIG has no dtoverlay=vc4-kms-v3d: that overlay enables the display and GPU devices"
    found=$(conflicts "$CONFIG")
    [ -n "$found" ] || return 0
    if [ "$1" = 1 ]; then
        echo "note: the block will follow these settings (--force-config):"; echo "$found"; return 0
    fi
    echo "$found" >&2
    refuse "config.txt already selects boot files (lines above). Raspberry Pi's documentation does not say which value" \
        "wins when a setting is repeated. Remove those lines, or accept the risk with: install --force-config"
}
# chosen NAME: a string the firmware left in /chosen ("" when absent).
chosen() { [ ! -e "$R/proc/device-tree/chosen/$1" ] || tr -d '\0\n' < "$R/proc/device-tree/chosen/$1"; }
# running_cmdline: CMDLINE = the one line of the cmdline file this boot was started with.
running_cmdline() {
    local name file word booted
    local -a words
    name=$(vcgencmd get_config cmdline 2> /dev/null)
    case $name in cmdline=?*) name=${name#cmdline=}; name=${name#/} ;; *) name=cmdline.txt ;; esac
    file=$BOOT/$(chosen os_prefix)$name                 # the firmware tries this first, even for an absolute name
    [ -f "$file" ] || file=$BOOT/$name
    [ -f "$file" ] || refuse "cannot find the command line file of this boot ($name)"
    read_text "$file" || refuse "cannot read $file"
    CMDLINE=${TEXT%$'\n'}
    case $CMDLINE in '' | *$'\n'* | *$'\r'*) refuse "$file is not exactly one line" ;; esac
    booted=" $(tr '\n' ' ' < "$R/proc/cmdline") "
    read -r -a words <<< "$CMDLINE"
    for word in "${words[@]}"; do
        case $word in console=*) continue ;; esac       # the firmware rewrites console=serial0
        case $booted in *" $word "*) ;; *) refuse "$file has '$word', the running kernel was started without it: reboot first" ;; esac
    done
    echo "command line taken from $file"
}
# check_root: our kernel boots without an initramfs, so it must find and mount the root file system by itself.
check_root() {
    local word root="" fs
    local -a words
    read -r -a words <<< "$CMDLINE"
    for word in "${words[@]}"; do case $word in root=*) root=${word#root=} ;; esac; done
    case $root in
        PARTUUID=* | PARTLABEL=* | /dev/mmcblk* | /dev/nvme* | /dev/sd*) ;;
        *) refuse "root=$root needs an initramfs, which this kernel boots without; use root=PARTUUID=..." ;;
    esac
    fs=$(findmnt -n -o FSTYPE /) || refuse "cannot tell the type of the root file system"
    grep -q "^kernel/fs/$fs/" "$1" || refuse "the kernel has no built-in $fs, the type of the root file system"
}
# blacklist LINE: LINE with INTREE_DRIVERS added to its modprobe.blacklist=, or with one appended.
blacklist() {
    local old new name
    local -a names
    if [[ " $1" =~ [[:space:]]modprobe\.blacklist=([^[:space:]]*) ]]; then
        old=${BASH_REMATCH[1]}; new=$old
        IFS=, read -r -a names <<< "$INTREE_DRIVERS"
        for name in "${names[@]}"; do case ",$new," in *",$name,"*) ;; *) new=${new:+$new,}$name ;; esac; done
        printf '%s\n' "${1/"modprobe.blacklist=$old"/modprobe.blacklist=$new}"
    else
        printf '%s modprobe.blacklist=%s\n' "$1" "$INTREE_DRIVERS"
    fi
}

# ---------- kernel, build ----------
check_build_host() {
    [ "$(uname -s)/$(uname -m)" = Linux/aarch64 ] || refuse "build on the Raspberry Pi 5 itself (64-bit Linux), not on $(uname -s)/$(uname -m)"
}
# find_rustc: RUSTC_BIN = the compiler itself, not rustup's proxy, which picks a toolchain by directory.
find_rustc() {
    local rustup
    RUSTC_BIN=${PIGRA_RUSTC:-}
    if [ -z "$RUSTC_BIN" ]; then
        rustup=$(command -v rustup || echo "$HOME/.cargo/bin/rustup")
        [ -x "$rustup" ] || refuse "rustup not found; see docs/install.md, or set PIGRA_RUSTC to a rustc $RUST_TOOLCHAIN"
        RUSTC_BIN=$("$rustup" which --toolchain "$RUST_TOOLCHAIN" rustc) || refuse "Rust $RUST_TOOLCHAIN is not installed; see docs/install.md"
    fi
    RUSTC_VERSION=$("$RUSTC_BIN" --version) || refuse "$RUSTC_BIN does not run"
}
kernel_make() { make -C "$KDIR" ARCH=arm64 RUSTC="$RUSTC_BIN" HOSTRUSTC="$RUSTC_BIN" BINDGEN="$BINDGEN_BIN" "$@"; }
apply_options() {       # apply_options CONFIG_TOOL CONFIG
    local name value _
    local -a args
    while read -r name value _; do
        case $value in
            y) args=(--enable "$name") ;;
            m) args=(--module "$name") ;;
            n) args=(--disable "$name") ;;
            any) continue ;;
            *) value=${value#\"}; args=(--set-str "$name" "${value%\"}") ;;
        esac
        "$1" --file "$2" "${args[@]}" || return 1
    done < <(kernel_options)
}
# check_options CONFIG: every line of kernel_options holds in CONFIG.
check_options() {
    local name value reason got bad=0
    while read -r name value reason; do
        got=$(sed -n "s/^CONFIG_$name=//p" "$1")
        case $value/$got in
            n/ | any/y | any/m) continue ;;
        esac
        [ "$got" != "$value" ] || continue
        echo "CONFIG_$name is ${got:-not set}, want $value: $reason" >&2; bad=1
    done < <(kernel_options)
    return $bad
}
cmd_kernel() {
    local head
    [ $# -le 1 ] || usage
    KDIR=${1:-$KDIR_DEFAULT}
    check_build_host
    need git make gcc bc bison flex xz
    find_rustc
    case $RUSTC_VERSION in "rustc $RUST_TOOLCHAIN "*) ;; *) refuse "$RUSTC_BIN is '$RUSTC_VERSION', want $RUST_TOOLCHAIN" ;; esac
    BINDGEN_BIN=$(command -v bindgen || echo "$HOME/.cargo/bin/bindgen")
    [ -x "$BINDGEN_BIN" ] || refuse "bindgen not found; see docs/install.md"
    export PATH="${RUSTC_BIN%/*}:$PATH"         # bindgen runs rustfmt

    step "source: $KERNEL_COMMIT in $KDIR"
    if [ -e "$KDIR" ] && [ ! -d "$KDIR/.git" ]; then refuse "$KDIR exists and is not a git tree"; fi
    [ -d "$KDIR/.git" ] || git init -q "$KDIR" || die "git init $KDIR"
    if ! head=$(git -C "$KDIR" rev-parse -q --verify HEAD); then
        git -C "$KDIR" fetch --depth 1 "$KERNEL_URL" "$KERNEL_COMMIT" || die "git fetch"
        git -C "$KDIR" checkout -q --detach FETCH_HEAD || die "git checkout"
        head=$(git -C "$KDIR" rev-parse HEAD)
    fi
    [ "$head" = "$KERNEL_COMMIT" ] || refuse "$KDIR is at $head, want $KERNEL_COMMIT"

    step "configuration: bcm2712_defconfig and the options of kernel_options"
    kernel_make bcm2712_defconfig || die "bcm2712_defconfig"
    apply_options "$KDIR/scripts/config" "$KDIR/.config" || die "scripts/config"
    kernel_make rustavailable || die "the kernel cannot use this Rust toolchain (message above)"
    kernel_make olddefconfig || die "olddefconfig"
    check_options "$KDIR/.config" || die "the kernel configuration lost the options above"

    step "build"
    kernel_make -j"$(getconf _NPROCESSORS_ONLN)" Image modules dtbs || die "the kernel build failed (message above)"
    echo "=== built $(cat "$KDIR/include/config/kernel.release") in $KDIR; next: ./pigra.sh build${1:+ $1}"
}

module() { echo "$SELF_DIR/kernel/$1/pigra_$1.ko"; }
OVERLAY=$SELF_DIR/kernel/iommu/pigra-iommu.dtbo
# read_release: REL = the release of the kernel built in KDIR.
read_release() {
    REL=$(cat "$KDIR/include/config/kernel.release" 2> /dev/null) || refuse "$KDIR holds no built kernel: run ./pigra.sh kernel"
    [[ $REL =~ ^[0-9]+\.[0-9]+[A-Za-z0-9.+_-]*$ ]] || refuse "$KDIR has an odd kernel release: '$REL'"
}
check_vermagic() {      # check_vermagic REACTION: every module is built for REL
    local d magic
    for d in $DRIVERS; do
        [ -f "$(module "$d")" ] || "$1" "$(module "$d") is missing: run ./pigra.sh build"
        magic=$(modinfo -F vermagic "$(module "$d")") || "$1" "modinfo $(module "$d")"
        [ "${magic%% *}" = "$REL" ] || "$1" "$(module "$d") is built for '${magic%% *}', the kernel in $KDIR is $REL"
    done
}
cmd_build() {
    local want d
    [ $# -le 1 ] || usage
    KDIR=$(cd "${1:-$KDIR_DEFAULT}" 2> /dev/null && pwd) || refuse "no kernel tree in ${1:-$KDIR_DEFAULT}: run ./pigra.sh kernel"
    check_build_host
    need make gcc modinfo
    read_release
    find_rustc
    # A module links the kernel's compiled Rust crates, which only the very same compiler can read.
    want=$(sed -n 's/^CONFIG_RUSTC_VERSION_TEXT="\(.*\)"$/\1/p' "$KDIR/.config")
    [ "$RUSTC_VERSION" = "$want" ] || refuse "the kernel was built by '$want', $RUSTC_BIN is '$RUSTC_VERSION'"
    for d in $DRIVERS; do
        step "pigra_$d"
        make -C "$KDIR" ARCH=arm64 M="$SELF_DIR/kernel/$d" RUSTC="$RUSTC_BIN" KRUSTFLAGS="$MODULE_RUSTFLAGS" modules \
            || die "building pigra_$d failed (message above)"
    done
    check_vermagic die
    step "pigra-iommu.dtbo"
    "$KDIR/scripts/dtc/dtc" -@ -I dts -O dtb -o "$OVERLAY" "$SELF_DIR/kernel/iommu/pigra-iommu.dts" || die "dtc"
    echo "=== built for $REL; next: ./pigra.sh install${1:+ $1}"
}

# ---------- install ----------
check_board() {
    local compatible=""
    [ ! -e "$R/proc/device-tree/compatible" ] || compatible=$(tr '\0' ' ' < "$R/proc/device-tree/compatible")
    case " $compatible" in *" brcm,bcm2712 "*) ;; *) refuse "this is not a Raspberry Pi 5 (no brcm,bcm2712 device tree)" ;; esac
    mountpoint -q "$BOOT" || refuse "$BOOT is not mounted"
}
# check_free: nothing install creates is there yet.
check_free() {
    local p suffix
    [ ! -e "$MANIFEST" ] || refuse "already installed ($MANIFEST): to replace it, run disable, reboot, uninstall, install"
    for p in "/lib/modules/$REL" "/usr/lib/modules/$REL"; do      # packages record either spelling
        ! dpkg-query -S "$p" > /dev/null 2>&1 || refuse "kernel release $REL belongs to a distribution package"
    done
    for suffix in "" "$NEW" "$OLD"; do
        for p in "$MODULES/$REL$suffix" "$BOOT_DIR$suffix"; do [ ! -e "$p" ] || refuse "$p exists and was not recorded by this script: move it away"; done
    done
    for p in $ETC_FILES; do [ ! -e "$R${p#*:}" ] || refuse "$R${p#*:} exists and was not recorded by this script: move it away"; done
    [ ! -e "$TRYBOOT" ] || refuse "$TRYBOOT exists and is not ours: move it away"
    ! grep -qE '^[[:space:]]*tryboot_a_b[[:space:]]*=[[:space:]]*1' "$BOOT/autoboot.txt" 2> /dev/null \
        || refuse "$BOOT/autoboot.txt sets tryboot_a_b=1, with which the firmware ignores tryboot.txt"
}
# in_order TEXT MODULE...: `modprobe --show-depends` output TEXT loads each MODULE after the one before it.
in_order() {
    local text=$1 m
    shift
    for m in "$@"; do
        case $text in *"/$m.ko"*) text=${text#*"/$m.ko"} ;; *) return 1 ;; esac
    done
}
# stage: STAGE = an image of every new directory and file, complete before anything on the system is touched.
stage() {
    local d p boot mods arm64=$KDIR/arch/arm64/boot
    STAGE=$WORK/stage; boot=$STAGE/boot/firmware/pigra; mods=$STAGE/lib/modules/$REL
    mkdir -p "$boot/overlays" "$STAGE/lib/modules" || die "mkdir"
    [ -f "$arm64/Image" ] || refuse "$arm64/Image is missing: run ./pigra.sh kernel"
    [ -f "$OVERLAY" ] || refuse "$OVERLAY is missing: run ./pigra.sh build"
    # overlays/README makes the firmware use this directory, overlay_map.dtb gives it the board-specific overlay names.
    { cp "$arm64/Image" "$boot/$KERNEL_IMAGE" && cp "$arm64"/dts/broadcom/bcm2712*.dtb "$boot/" \
        && cp "$arm64"/dts/overlays/*.dtbo "$arm64/dts/overlays/overlay_map.dtb" "$arm64/dts/overlays/README" "$OVERLAY" "$boot/overlays/" \
        && blacklist "$CMDLINE" > "$boot/cmdline.txt"; } || die "collecting the boot files"
    make -s -C "$KDIR" ARCH=arm64 INSTALL_MOD_PATH="$STAGE" INSTALL_MOD_STRIP=1 modules_install > "$WORK/modules_install.log" 2>&1 \
        || { tail -n 20 "$WORK/modules_install.log" >&2; die "make modules_install"; }
    mkdir -p "$mods/extra/pigra" || die "mkdir"
    for d in $DRIVERS; do cp "$(module "$d")" "$mods/extra/pigra/" || die "copying pigra_$d"; done
    for p in $ETC_FILES; do { mkdir -p "$(dirname "$STAGE${p#*:}")" && cp "$SELF_DIR/etc/${p%%:*}" "$STAGE${p#*:}"; } || die "copying ${p%%:*}"; done
    depmod -b "$STAGE" "$REL" || die "depmod"
    in_order "$(modprobe -d "$STAGE" -C "$STAGE/etc/modprobe.d" -S "$REL" --show-depends pigra_v3d)" pigra_iommu i2c-brcmstb pigra_drm pigra_v3d \
        || die "modprobe would not load pigra_iommu, i2c-brcmstb, pigra_drm, pigra_v3d in this order"
    in_order "$(modprobe -d "$STAGE" -C "$STAGE/etc/modprobe.d" -S "$REL" --show-depends pigra_hevc)" pigra_iommu pigra_hevc pisp-be \
        || die "modprobe would not load pigra_iommu, pigra_hevc, pisp-be in this order"
}
check_space() {         # check_space DIR TREE: the file system of DIR has room for TREE
    local need_kb free_kb
    need_kb=$(($(du -sk "$2" | cut -f1) + SPACE_MARGIN_KB))
    free_kb=$(df -Pk "$1" | awk 'NR == 2 { print $4 }')
    [ "${free_kb:-0}" -ge "$need_kb" ] || refuse "$1 has ${free_kb:-0} KiB free, $need_kb KiB are needed"
}
write_manifest() {
    local p
    echo "release $REL"
    (cd "$STAGE" && find boot/firmware/pigra "lib/modules/$REL" -type d) | sed 's|^|dir /|' | sort
    (cd "$STAGE" && find boot/firmware/pigra "lib/modules/$REL" ! -type d) | sed 's|^|file /|' | sort
    for p in $ETC_FILES; do echo "file ${p#*:}"; done
}
cmd_install() {
    local force=0 p
    if [ "${1:-}" = --force-config ]; then force=1; shift; fi
    [ $# -le 1 ] || usage
    KDIR=$(cd "${1:-$KDIR_DEFAULT}" 2> /dev/null && pwd) || refuse "no kernel tree in ${1:-$KDIR_DEFAULT}: run ./pigra.sh kernel"
    check_board
    need make modinfo depmod modprobe dpkg-query findmnt
    read_release
    check_vermagic refuse
    check_free
    check_config "$force"
    running_cmdline
    begin
    step "staging $REL"
    stage
    check_root "$STAGE/lib/modules/$REL/modules.builtin"
    check_space "$BOOT" "$STAGE/boot"
    check_space "$MODULES" "$STAGE/lib"
    write_manifest > "$WORK/manifest" || die "writing the manifest"
    add_block "$CONFIG" "$WORK/tryboot" || die "reading $CONFIG"

    step "installing"
    # The manifest first: after a power cut in the middle, uninstall still knows everything.
    if [ ! -d "$STATE_DIR" ]; then
        undo remove_dir "$STATE_DIR"
        as_root mkdir "$STATE_DIR" || die "mkdir $STATE_DIR"
    fi
    put "$MANIFEST" "$WORK/manifest"
    put_tree "$MODULES/$REL" "$STAGE/lib/modules/$REL"
    put_tree "$BOOT_DIR" "$STAGE/boot/firmware/pigra"
    for p in $ETC_FILES; do put "$R${p#*:}" "$STAGE${p#*:}"; done
    put "$TRYBOOT" "$WORK/tryboot"
    commit
    cat <<'EOF'
=== installed. config.txt is unchanged: a normal boot is still the distribution's kernel. Boot pigra once with
    sudo reboot "0 tryboot"
then run ./pigra.sh check. If the trial boot hangs or stays dark, switch the power off and on.
EOF
}

# ---------- check ----------
CHECK_FAILED=0
# verdict NAME DETAIL: one line, PASS when OK is 1. OK goes back to 0, so a condition that is not met can only fail.
verdict() {
    if [ "$OK" = 1 ]; then echo "PASS $1: $2"; else echo "FAIL $1: $2"; CHECK_FAILED=1; fi
    OK=0
}
live() { [ -d "$R/sys/module/$1" ]; }
link_name() { basename "$(readlink "$1" 2> /dev/null || echo none)"; }
bound() {               # bound DRIVER: the number of platform devices bound to it
    local l n=0
    for l in "$R/sys/bus/platform/drivers/$1"/*; do
        if [ -L "$l" ] && [ "${l##*/}" != module ]; then n=$((n + 1)); fi
    done
    echo $n
}
kernel_log() { journalctl -k -b --no-pager -o cat "$@" 2> /dev/null; }
judge() {
    local OK=0 release d n want line name log node=none
    release=$(sed -n 's/^release //p' "$MANIFEST" 2> /dev/null)
    [ -n "$release" ] && [ "$(uname -r)" = "$release" ] && OK=1
    verdict kernel "running $(uname -r), installed ${release:-none}"
    [ "$(chosen os_prefix)" = pigra/ ] && OK=1
    verdict os_prefix "'$(chosen os_prefix)', want 'pigra/'"
    line=$(tr '\n' ' ' < "$R/proc/cmdline")
    [ "$(blacklist "$line")" = "$line" ] && OK=1
    verdict blacklist "$INTREE_DRIVERS on the kernel command line"
    for d in iommu:pigra-iommu:3 drm:pigra_drm:1 v3d:pigra_v3d:1 hevc:pigra_hevc:1; do
        want=${d##*:}; name=${d#*:}; name=${name%:*}; n=$(bound "$name"); d=pigra_${d%%:*}
        live "$d" && [ "$n" = "$want" ] && OK=1
        verdict "$d" "$(live "$d" || echo 'not ')loaded, bound to $n of $want device(s)"
    done
    n=$(for d in v3d vc4 rpi_hevc_dec; do ! live "$d" || printf ' %s' "$d"; done)
    [ -z "$n" ] && [ "$(bound bcm2712-iommu)" = 0 ] && OK=1
    verdict in-tree "in-tree drivers loaded:${n:- none}, devices on the built-in IOMMU driver: $(bound bcm2712-iommu)"
    n=$(link_name "$R/sys/class/drm/card0/device/driver")
    [ "$n" = pigra_drm ] && [ -e "$R/dev/dri/card0" ] && OK=1
    verdict card0 "driver $n"
    n=$(link_name "$R/sys/class/drm/renderD128/device/driver")
    [ "$n" = pigra_v3d ] && [ -e "$R/dev/dri/renderD128" ] && OK=1
    verdict renderD128 "driver $n"
    for d in "$R"/sys/class/video4linux/video*; do
        if [ "$(cat "$d/name" 2> /dev/null)" = pigra_hevc ] && [ -e "$R/dev/${d##*/}" ]; then node=/dev/${d##*/}; OK=1; fi
    done
    verdict video "HEVC decoder node $node"
    n=$(link_name "$R/dev/dma_heap/vidbuf_cached")
    [ "$n" = system ] && OK=1
    verdict dma-heap "vidbuf_cached -> $n, want system"
    # A stack trace names the module of each frame in brackets; the IOMMU line is the core's warning about a client
    # that bound before its IOMMU.
    log=$(kernel_log)
    case $log in
        *'Booting Linux'*)
            n=$( { kernel_log -p err | grep -i pigra; printf '%s\n' "$log" | grep -E '\[pigra_[a-z0-9]+[] ]|late IOMMU probe at driver bind'; } | sort -u)
            [ -z "$n" ] && OK=1
            verdict kernel-log "errors and stack traces of the pigra modules since boot: $(grep -c . <<< "$n")"
            [ -z "$n" ] || printf '%s\n' "$n" | sed 's/^/    /' ;;
        *) verdict kernel-log "cannot read this boot's kernel log from its start (be a member of group adm, or run check with sudo)" ;;
    esac
    return $CHECK_FAILED
}
cmd_check() {
    [ $# = 0 ] || usage
    judge && echo "=== PASS" && return
    echo "=== FAIL"; return $FAIL_RC
}

# ---------- enable, disable, uninstall, status ----------
need_installed() {
    [ -f "$MANIFEST" ] || refuse "not installed"
    REL=$(sed -n 's/^release //p' "$MANIFEST")
    [ -n "$REL" ] || refuse "$MANIFEST names no kernel release"
    mountpoint -q "$BOOT" || refuse "$BOOT is not mounted"
}
cmd_enable() {
    [ $# = 0 ] || usage
    need_installed
    ! mentions_us "$CONFIG" || refuse "already enabled"
    begin
    judge || refuse "the running boot does not pass check: enable works only from a trial boot (sudo reboot \"0 tryboot\") that passes"
    add_block "$CONFIG" "$WORK/config" || die "reading $CONFIG"
    cmp -s "$WORK/config" "$TRYBOOT" \
        || refuse "$TRYBOOT is not config.txt plus the pigra block: config.txt changed since the trial was prepared. Run ./pigra.sh disable to prepare a new one, and boot it"
    cp "$CONFIG" "$WORK/config.before" || die "reading $CONFIG"
    step "enabling"
    put "$CONFIG_BACKUP" "$WORK/config.before"
    put "$CONFIG" "$WORK/config"
    unput "$TRYBOOT"
    commit
    echo "=== enabled: every boot is a pigra boot. Undo with ./pigra.sh disable"
}
cmd_disable() {
    [ $# = 0 ] || usage
    need_installed
    begin
    if mentions_us "$CONFIG"; then
        strip_block "$CONFIG" "$WORK/config" || refuse "the pigra block in $CONFIG was edited: remove it by hand"
        step "disabling"
        put "$CONFIG" "$WORK/config"
        if cmp -s "$CONFIG_BACKUP" "$WORK/config"; then unput "$CONFIG_BACKUP"
        elif [ -e "$CONFIG_BACKUP" ]; then echo "note: config.txt was edited while pigra was enabled; the older copy stays in $CONFIG_BACKUP"; fi
    else
        cp "$CONFIG" "$WORK/config" || die "reading $CONFIG"
    fi
    if [ -e "$TRYBOOT" ] && ! mentions_us "$TRYBOOT"; then
        echo "note: $TRYBOOT is not ours, left alone: no trial boot is prepared"
    else
        add_block "$WORK/config" "$WORK/tryboot" || die "preparing $TRYBOOT"
        put "$TRYBOOT" "$WORK/tryboot"
    fi
    commit
    echo "=== disabled: the next boot is the distribution's kernel. A new trial: sudo reboot \"0 tryboot\""
}
cmd_uninstall() {
    local p extra
    [ $# = 0 ] || usage
    need_installed
    [ "$(uname -r)" != "$REL" ] || refuse "$REL is running: run ./pigra.sh disable, reboot, then uninstall"
    ! mentions_us "$CONFIG" || refuse "$CONFIG still selects pigra: run ./pigra.sh disable first"
    begin
    # The two directories are removed whole, so they must hold nothing that install did not record.
    sed -nE 's/^(dir|file) //p' "$MANIFEST" | sort > "$WORK/recorded"
    for p in "$BOOT_DIR" "$MODULES/$REL"; do [ ! -e "$p" ] || find "$p"; done | sed "s|^$R||" | sort > "$WORK/present"
    extra=$(comm -13 "$WORK/recorded" "$WORK/present")
    [ -z "$extra" ] || { echo "$extra" >&2; refuse "the files above were not installed by this script: move them away first"; }
    step "uninstalling $REL"
    if [ -e "$TRYBOOT" ] && mentions_us "$TRYBOOT"; then unput "$TRYBOOT"; fi
    for p in $ETC_FILES; do unput "$R${p#*:}"; done
    for p in "$BOOT_DIR" "$MODULES/$REL"; do
        [ -e "$p" ] || continue
        [ ! -e "$p$OLD" ] || remove_tree "$p$OLD" || die "cannot remove $p$OLD"
        undo move_back "$p$OLD" "$p"
        as_root mv "$p" "$p$OLD" || die "cannot remove $p"
        echo "    removed $p/"
    done
    unput "$MANIFEST"
    undo as_root mkdir -p "$STATE_DIR"
    as_root rmdir "$STATE_DIR" || die "cannot remove $STATE_DIR"
    commit
    # Nothing refers to these any more; a failure here leaves dead files, not a broken system.
    for p in "$BOOT_DIR$OLD" "$BOOT_DIR$NEW" "$MODULES/$REL$OLD" "$MODULES/$REL$NEW"; do
        remove_tree "$p" || { echo "FAIL: uninstalled, but $p could not be deleted: delete it by hand" >&2; exit $FAIL_RC; }
    done
    [ ! -e "$CONFIG_BACKUP" ] || echo "note: $CONFIG_BACKUP is your older config.txt, kept"
    echo "=== uninstalled"
}
cmd_status() {
    [ $# = 0 ] || usage
    REL=$(sed -n 's/^release //p' "$MANIFEST" 2> /dev/null)
    echo "installed: ${REL:-no}"
    echo "running:   $(uname -r)$([ "$(uname -r)" != "$REL" ] || echo ' (pigra)')"
    if [ -f "$CONFIG" ] && mentions_us "$CONFIG"; then echo "enabled:   yes, every boot"; else echo "enabled:   no"; fi
    if [ ! -e "$TRYBOOT" ]; then echo "trial:     no tryboot.txt"
    elif mentions_us "$TRYBOOT"; then echo "trial:     prepared (sudo reboot \"0 tryboot\")"
    else echo "trial:     tryboot.txt is not ours"; fi
}

# ---------- self-test ----------
# Every command runs as a separate process against a sandbox root, with stubs for the programs that touch a real
# system. The sudo stub counts its calls and can fail one of them, before or after running it, or signal the script.
self_test() {
    local rc=0 cases=0 st sb repo kdir rel=7.4.0-v8-16k-pigra+ stock=6.18.65+rpt-rpi-2712
    st=$(mktemp -d "${TMPDIR:-/tmp}/pigra-test.XXXXXX") || return 1
    # shellcheck disable=SC2064  # the path of now
    trap "rm -rf '$st'" EXIT
    sb=$st/root; repo=$st/repo; kdir=$repo/linux
    t() { cases=$((cases + 1)); [ "$2" = "$3" ] || { printf 'FAIL %s\n  got  %s\n  want %s\n' "$1" "$2" "$3"; rc=1; }; }
    stub() { { echo '#!/usr/bin/env bash'; cat; } > "$st/bin/$1"; chmod +x "$st/bin/$1"; }
    # run ARGS...: pigra.sh in the sandbox; prints its exit code, output in $st/out
    run() {
        rm -f "$st/calls"
        PATH="$st/bin:$PATH" ST=$st PIGRA_TEST_ROOT=$sb PIGRA_RUSTC=$st/bin/rustc TMPDIR=$st/tmp "$BASH" "$repo/pigra.sh" "$@" > "$st/out" 2>&1
        echo $?
    }
    # state: names, types, link targets and contents of the whole sandbox, and no temporary file left behind
    state() {
        (cd "$sb" && find . -type d | sort && find . -type l | sort | while IFS= read -r f; do echo "$f -> $(readlink "$f")"; done \
            && find . -type f | sort | while IFS= read -r f; do cksum "$f"; done)
        ls "$st/tmp"
    }
    save() { rm -rf "$st/saved"; cp -R "$sb" "$st/saved"; }
    load() { rm -rf "$sb"; cp -R "$st/saved" "$sb"; }
    says() { if grep -qF -- "$1" "$st/out"; then echo yes; else cat "$st/out"; fi; }
    # inject NAME ARGS...: fail each privileged call of a command in turn; every time the sandbox comes back as it was
    inject() {
        local name=$1 n calls before mode got
        shift
        before=$(state); save
        t "$name-runs" "$(run "$@")" 0
        calls=$(cat "$st/calls"); load
        t "$name-has-steps" "$([ "$calls" -ge 3 ] && echo yes)" yes
        for ((n = 1; n <= calls; n++)); do
            for mode in before after signal; do
                got=$(FAIL_AT=$n FAIL_MODE=$mode run "$@")
                if [ "$name" = uninstall ] && [ "$n" -gt $((calls - 2)) ]; then
                    # past the commit: the last two calls delete renamed directories that nothing refers to any more
                    t "$name-$n-$mode-uninstalled" "$([ -e "$sb/var/lib/pigra" ] || echo gone)" gone
                    load; continue
                fi
                t "$name-$n-$mode-rc" "$([ "$got" = 1 ] || [ "$got" = 130 ] && echo failed)" failed
                t "$name-$n-$mode-state" "$(state)" "$before"
            done
        done
    }

    mkdir -p "$st/bin" "$st/tmp" "$repo/kernel" "$repo/etc"
    cp "$SELF_DIR/pigra.sh" "$repo/"; cp "$SELF_DIR"/etc/* "$repo/etc/"
    # shellcheck disable=SC2016  # the stubs expand their own variables
    {
        stub sudo <<< 'n=$(($(cat "$ST/calls" 2> /dev/null || echo 0) + 1)); echo $n > "$ST/calls"
[ "$n" != "${FAIL_AT:-0}" ] && exec "$@"
[ "$FAIL_MODE" = before ] && exit 1
"$@"; [ "$FAIL_MODE" = signal ] && { kill -TERM $PPID; exit 0; }; exit 1'
        stub id <<< 'echo 1000'
        stub uname <<< 'case $1 in -r) cat "$ST/uname-r" ;; -s) echo Linux ;; -m) echo aarch64 ;; esac'
        stub mountpoint <<< '[ -z "${UNMOUNTED:-}" ]'
        stub findmnt <<< 'echo ext4'
        stub sync <<< ':'
        stub vcgencmd <<< 'echo "cmdline=cmdline.txt"'
        stub dpkg-query <<< 'grep -qx "$2" "$ST/dpkg"'
        stub modinfo <<< 'sed -n "s/^vermagic=//p" "$3"'
        stub journalctl <<< 'case "$*" in *"-p err"*) cat "$ST/log-err" ;; *) cat "$ST/log" ;; esac'
        stub depmod <<< 'cd "$2/lib/modules/$3" && find . -name "*.ko" | sort > modules.dep'
        stub modprobe <<< 'for m in ${BAD_ORDER:+pigra_drm} pigra_iommu i2c-brcmstb ${BAD_ORDER:-pigra_drm} pigra_v3d pigra_hevc pisp-be; do echo "insmod /x/$m.ko"; done'
        stub rustc <<< 'echo "rustc ${RUSTC_IS:-1.101.0} (4fe83d837 2026-12-22)"'
        stub bindgen <<< ':'
        stub gcc <<< ':'; stub bc <<< ':'; stub bison <<< ':'; stub flex <<< ':'; stub xz <<< ':'
        stub git <<< 'case "$*" in
init*) mkdir -p "$3/.git/x" ;;
*fetch*) echo "$7" > "$2/.git/fetched" ;;
*checkout*) mv "$2/.git/fetched" "$2/.git/head" ;;
*rev-parse*) cat "$2/.git/head" 2> /dev/null ;;
esac'
        stub make <<< 'mod="" path="" k=""
while [ $# -gt 0 ]; do case $1 in -C) k=$2; shift ;; M=*) mod=${1#M=} ;; INSTALL_MOD_PATH=*) path=${1#*=} ;; *_defconfig) echo "CONFIG_MODVERSIONS=y" > "$k/.config" ;;
olddefconfig)
    sed -n "s/^\([A-Z0-9_]*\) any .*/CONFIG_\1=m/p" "$ST/options" >> "$k/.config"
    grep -v "^CONFIG_${LOSE:-none}=" "$k/.config" > "$k/.c"; mv "$k/.c" "$k/.config" ;;
Image) mkdir -p "$k/include/config"; echo 7.4.0-v8-16k-pigra+ > "$k/include/config/kernel.release" ;;
modules) if [ -n "$mod" ]; then echo "vermagic=$(cat "$k/include/config/kernel.release") SMP" > "$mod/pigra_${mod##*/}.ko"; fi ;;
modules_install)
    d=$path/lib/modules/$(cat "$k/include/config/kernel.release"); mkdir -p "$d/kernel"; echo ko > "$d/kernel/v3d.ko"
    ln -s "$k" "$d/build"; echo kernel/fs/ext4/ext4.ko > "$d/modules.builtin" ;;
esac; shift; done'
    }
    kernel_options > "$st/options"

    # ---- pure parts
    local f got
    for f in 'a=1\n' 'a=1' '' 'a=1\r\n' '[pi4]\nb\n\n'; do
        printf '%b' "$f" > "$st/in"
        add_block "$st/in" "$st/with"; strip_block "$st/with" "$st/back"
        t "block-inverse-'$f'" "$(cmp "$st/in" "$st/back" 2>&1)" ""
        printf 'later=1\n' >> "$st/with"; strip_block "$st/with" "$st/back"
        t "block-inverse-lines-behind-'$f'" "$(tail -n 1 "$st/back")/$(mentions_us "$st/back" || echo clean)" later=1/clean
    done
    printf 'a=1' > "$st/in"; add_block "$st/in" "$st/with"; sed 's/^kernel=.*/kernel=x.img/' "$st/with" > "$st/edited"
    t block-edited "$(strip_block "$st/edited" "$st/back" || echo refused)" refused
    t blacklist-append "$(blacklist 'root=x quiet')" "root=x quiet modprobe.blacklist=$INTREE_DRIVERS"
    t blacklist-extend "$(blacklist 'a modprobe.blacklist=vc4,foo b')" "a modprobe.blacklist=vc4,foo,v3d,rpi_hevc_dec,pisp_be b"
    t blacklist-first "$(blacklist 'modprobe.blacklist= b')" "modprobe.blacklist=$INTREE_DRIVERS b"
    t blacklist-idempotent "$(blacklist "$(blacklist 'a b')")" "$(blacklist 'a b')"
    t order-good "$(in_order "x/a.ko y/b-c.ko" a b-c && echo yes)" yes
    t order-bad "$(in_order "x/b.ko y/a.ko" a b || echo no)" no
    t options-line "$(kernel_options | grep -cvE '^[A-Z0-9_]+ (y|m|n|any|"[^" ]*") [^ ].*$')" 0
    t options-twice "$(kernel_options | cut -d' ' -f1 | sort | uniq -d)" ""

    # ---- kernel, build
    mkdir -p "$kdir.template/scripts/dtc" "$kdir.template/arch/arm64/boot/dts/broadcom" "$kdir.template/arch/arm64/boot/dts/overlays"
    for f in $DRIVERS; do mkdir -p "$repo/kernel/$f"; done
    : > "$repo/kernel/iommu/pigra-iommu.dts"
    # shellcheck disable=SC2016
    printf '#!/usr/bin/env bash\ncase $3 in --enable) v=y ;; --module) v=m ;; --disable) v=n ;; *) v="\\"$5\\"" ;; esac\ngrep -v "^CONFIG_$4=" "$2" > "$2.n"; mv "$2.n" "$2"\n[ $v = n ] || echo "CONFIG_$4=$v" >> "$2"\n' > "$kdir.template/scripts/config"
    # shellcheck disable=SC2016
    printf '#!/usr/bin/env bash\necho dtbo > "$7"\n' > "$kdir.template/scripts/dtc/dtc"
    chmod +x "$kdir.template/scripts/config" "$kdir.template/scripts/dtc/dtc"
    f=$kdir.template/arch/arm64/boot
    echo image > "$f/Image"; echo d0 > "$f/dts/broadcom/bcm2712d0-rpi-5-b.dtb"; echo dtb > "$f/dts/broadcom/bcm2712-rpi-5-b.dtb"
    echo old > "$f/dts/broadcom/bcm2711-rpi-4-b.dtb"
    for got in vc4-kms-v3d-pi5.dtbo overlay_map.dtb README; do echo "$got" > "$f/dts/overlays/$got"; done
    mkdir "$kdir"; t kernel-foreign-directory "$(run kernel)/$(says 'not a git tree')" 2/yes; rmdir "$kdir"
    t kernel-wrong-rustc "$(RUSTC_IS=1.98.0 run kernel)/$(says 'want 1.101.0')/$(ls "$kdir" 2> /dev/null)" 2/yes/
    mkdir -p "$kdir/.git" && cp -R "$kdir.template"/* "$kdir/"
    t kernel-option-lost "$(LOSE=RUST run kernel)/$(says 'CONFIG_RUST is not set, want y')" 1/yes
    t kernel-selected-option-lost "$(LOSE=DRM_SCHED run kernel)/$(says 'CONFIG_DRM_SCHED is not set, want any')" 1/yes
    t kernel-runs "$(run kernel)/$(cat "$kdir/.git/head")" "0/$KERNEL_COMMIT"
    t kernel-localversion "$(grep -c '^CONFIG_LOCALVERSION="-v8-16k-pigra"$' "$kdir/.config")" 1
    echo 0123 > "$kdir/.git/head"; t kernel-other-commit "$(run kernel)/$(says 'is at 0123')" 2/yes
    echo 'CONFIG_RUSTC_VERSION_TEXT="rustc 1.101.0 (4fe83d837 2026-12-22)"' >> "$kdir/.config"
    t build-other-rustc "$(RUSTC_IS=1.101.1 run build)/$(says 'the kernel was built by')" 2/yes
    t build-runs "$(run build)/$(cat "$repo/kernel/hevc/pigra_hevc.ko")/$(cat "$repo/kernel/iommu/pigra-iommu.dtbo")" "0/vermagic=$rel SMP/dtbo"

    # ---- a board with Raspberry Pi OS
    mkdir -p "$sb/boot/firmware/overlays" "$sb/etc/modprobe.d" "$sb/etc/udev/rules.d" "$sb/var/lib" "$sb/lib/modules/$stock/kernel" \
        "$sb/proc/device-tree/chosen" "$sb/sys/module" "$sb/dev/dri"
    printf 'raspberrypi,5-model-b\0brcm,bcm2712\0' > "$sb/proc/device-tree/compatible"
    printf '# comment kernel=x\ndtparam=audio=on\nauto_initramfs=1\ndtoverlay=vc4-kms-v3d\n[cm5]\ndtoverlay=dwc2,dr_mode=host\n[all]\n' > "$sb/boot/firmware/config.txt"
    echo 'console=serial0,115200 console=tty1 root=PARTUUID=1234-02 rootfstype=ext4 rootwait quiet' > "$sb/boot/firmware/cmdline.txt"
    echo 'reboot=w console=ttyAMA10,115200 console=tty1 root=PARTUUID=1234-02 rootfstype=ext4 rootwait quiet' > "$sb/proc/cmdline"
    echo stock > "$sb/boot/firmware/kernel_2712.img"; echo stock > "$sb/lib/modules/$stock/kernel/v3d.ko"
    echo "$stock" > "$st/uname-r"; echo "/usr/lib/modules/$stock" > "$st/dpkg"
    echo 'Booting Linux on physical CPU 0x0' > "$st/log"; : > "$st/log-err"
    local pristine B=$sb/boot/firmware
    pristine=$(state)

    # refused NAME TEXT ARGS...: exit code 2, TEXT in the message, nothing changed
    refused() { local name=$1 text=$2 before; before=$(state); shift 2; t "$name" "$(run "$@")/$(says "$text")" 2/yes; t "$name-state" "$(state)" "$before"; }
    # with FILE CONTENT NAME TEXT ARGS...: refused while FILE holds CONTENT
    with() {
        local file=$1 content=$2; shift 2
        save; printf '%b' "$content" > "$file"; refused "$@"; load
    }
    refused enable-not-installed 'not installed' enable
    refused disable-not-installed 'not installed' disable
    refused uninstall-not-installed 'not installed' uninstall
    refused unknown-command 'pigra.sh install' frobnicate
    refused install-extra-argument 'pigra.sh install' install a b
    with "$sb/proc/device-tree/compatible" 'raspberrypi,4-model-b\0brcm,bcm2711\0' install-pi4 'not a Raspberry Pi 5' install
    UNMOUNTED=1 refused install-unmounted 'not mounted' install
    with "$B/tryboot.txt" 'kernel=other.img\n' install-foreign-tryboot 'is not ours' install
    with "$B/autoboot.txt" '[all]\ntryboot_a_b=1\n' install-tryboot-a-b 'ignores tryboot.txt' install
    with "$sb/etc/modprobe.d/pigra.conf" 'x\n' install-foreign-etc 'move it away' install
    for f in kernel=other.img os_prefix=other/ cmdline=/c.txt 'initramfs x followkernel' device_tree=; do
        with "$B/config.txt" "$f\ndtoverlay=vc4-kms-v3d\n" "install-config-$f" 'config.txt already selects boot files' install
    done
    echo 'os_prefix=x/' > "$B/more.txt"
    with "$B/config.txt" 'include more.txt\ndtoverlay=vc4-kms-v3d\n' install-config-included 'more.txt:1:os_prefix=x/' install
    rm "$B/more.txt"
    with "$B/config.txt" 'dtparam=audio=on\n#dtoverlay=vc4-kms-v3d\n' install-no-kms 'has no dtoverlay=vc4-kms-v3d' install
    with "$B/cmdline.txt" 'root=PARTUUID=1234-02 new=1\n' install-cmdline-edited "has 'new=1'" install
    with "$B/cmdline.txt" 'a\nb\n' install-cmdline-two-lines 'not exactly one line' install
    save; echo 'root=UUID=ab' > "$B/cmdline.txt"; echo 'root=UUID=ab' > "$sb/proc/cmdline"
    refused install-root-uuid 'needs an initramfs' install; load
    BAD_ORDER=pigra_v3d; export BAD_ORDER
    t install-load-order "$(run install)/$(says 'in this order')/$([ "$(state)" = "$pristine" ] && echo same)" 1/yes/same; unset BAD_ORDER
    echo "/usr/lib/modules/$rel" >> "$st/dpkg"; refused install-dpkg-release 'belongs to a distribution package' install; echo > "$st/dpkg"
    mkdir "$sb/lib/modules/$rel"; refused install-release-exists 'was not recorded' install; rmdir "$sb/lib/modules/$rel"
    echo 'vermagic=6.18.0 SMP' > "$repo/kernel/v3d/pigra_v3d.ko"
    refused install-wrong-vermagic "is built for '6.18.0'" install
    rm "$repo/kernel/v3d/pigra_v3d.ko"; refused install-module-missing 'run ./pigra.sh build' install
    echo "vermagic=$rel SMP" > "$repo/kernel/v3d/pigra_v3d.ko"

    # ---- install
    inject install install
    t install "$(run install)" 0
    t install-boot-files "$(cd "$B/pigra" && find . -type f | sort | tr '\n' ' ')" \
        "./bcm2712-rpi-5-b.dtb ./bcm2712d0-rpi-5-b.dtb ./cmdline.txt ./kernel_pigra.img ./overlays/README ./overlays/overlay_map.dtb ./overlays/pigra-iommu.dtbo ./overlays/vc4-kms-v3d-pi5.dtbo "
    t install-cmdline "$(cat "$B/pigra/cmdline.txt")" "$(cat "$B/cmdline.txt") modprobe.blacklist=$INTREE_DRIVERS"
    t install-modules "$(cd "$sb/lib/modules" && echo */extra/pigra/*)" "$rel/extra/pigra/pigra_drm.ko $rel/extra/pigra/pigra_hevc.ko $rel/extra/pigra/pigra_iommu.ko $rel/extra/pigra/pigra_v3d.ko"
    t install-tryboot "$(cat "$B/tryboot.txt")" "$(cat "$B/config.txt"; printf '%s\n%s\n%s' "$MARK_BEGIN" "$BLOCK_BODY" "$MARK_END")"
    t install-line-length "$(awk 'length > 98' "$B/tryboot.txt")" ""       # the firmware ignores what is beyond
    local installed; installed=$(state)
    refused install-twice 'already installed' install
    t status "$(run status)/$(tr -s ' ' < "$st/out" | tr '\n' ';')" "0/installed: $rel;running: $stock;enabled: no;trial: prepared (sudo reboot \"0 tryboot\");"
    refused enable-stock-boot 'does not pass check' enable
    t check-stock-boot "$(run check)/$(says 'FAIL kernel:')" 1/yes

    # ---- the trial boot
    boot_pigra() {
        local m
        echo "$rel" > "$st/uname-r"; printf 'pigra/\n\0' > "$sb/proc/device-tree/chosen/os_prefix"
        sed 's/$/ modprobe.blacklist='$INTREE_DRIVERS'/' "$sb/proc/cmdline" > "$st/c"; cp "$st/c" "$sb/proc/cmdline"
        for m in $DRIVERS; do mkdir -p "$sb/sys/module/pigra_$m"; done
        mkdir -p "$sb/sys/bus/platform/drivers/pigra-iommu" "$sb/sys/bus/platform/drivers/bcm2712-iommu" "$sb/sys/class/video4linux/video19" "$sb/dev/dma_heap"
        for m in 1000005100 1000005200 1000005280; do ln -s /x "$sb/sys/bus/platform/drivers/pigra-iommu/$m.iommu"; done
        for m in drm:hvs:card0 v3d:gpu:renderD128 hevc:codec:; do
            mkdir -p "$sb/sys/bus/platform/drivers/pigra_${m%%:*}"
            ln -s /x "$sb/sys/bus/platform/drivers/pigra_${m%%:*}/$(cut -d: -f2 <<< "$m")"
            ln -s /x "$sb/sys/bus/platform/drivers/pigra_${m%%:*}/module"
            [ -n "${m##*:}" ] || continue
            mkdir -p "$sb/sys/class/drm/${m##*:}/device"; ln -s "/x/pigra_${m%%:*}" "$sb/sys/class/drm/${m##*:}/device/driver"
            : > "$sb/dev/dri/${m##*:}"
        done
        echo pigra_hevc > "$sb/sys/class/video4linux/video19/name"; : > "$sb/dev/video19"
        ln -s system "$sb/dev/dma_heap/vidbuf_cached"
    }
    boot_stock() { echo "$stock" > "$st/uname-r"; rm -rf "${sb:?}/proc" "${sb:?}/sys" "${sb:?}/dev"; cp -R "$st/board/proc" "$st/board/sys" "$st/board/dev" "$sb/"; }
    cp -R "$sb" "$st/board"
    boot_pigra
    t check "$(run check)/$(grep -c '^PASS ' "$st/out")/$(tail -n 1 "$st/out")" "0/13/=== PASS"
    # fails NAME COMMAND: after COMMAND the verdict NAME, and check, fail
    fails() {
        save; cp "$st/log" "$st/log.ok"; eval "$2"
        t "check-fails-$1: $2" "$(run check)/$(grep -c "^FAIL $1: " "$st/out")" 1/1
        load; cp "$st/log.ok" "$st/log"; : > "$st/log-err"; echo "$rel" > "$st/uname-r"
    }
    # shellcheck disable=SC2016  # the commands are expanded by eval, in the prepared sandbox
    {
    fails kernel 'echo 7.4.0 > "$st/uname-r"'
    fails os_prefix 'rm "$sb/proc/device-tree/chosen/os_prefix"'
    fails blacklist 'echo "modprobe.blacklist=v3d,vc4" > "$sb/proc/cmdline"'
    fails pigra_iommu 'rm "$sb/sys/bus/platform/drivers/pigra-iommu/1000005280.iommu"'
    fails pigra_drm 'rmdir "$sb/sys/module/pigra_drm"'
    fails pigra_v3d 'rm "$sb/sys/bus/platform/drivers/pigra_v3d/gpu"'
    fails pigra_hevc 'rm -r "$sb/sys/bus/platform/drivers/pigra_hevc"'
    fails in-tree 'mkdir "$sb/sys/module/vc4"'
    fails in-tree 'ln -s /x "$sb/sys/bus/platform/drivers/bcm2712-iommu/1000005100.iommu"'
    fails card0 'rm "$sb/sys/class/drm/card0/device/driver"; ln -s /x/pigra_v3d "$sb/sys/class/drm/card0/device/driver"'
    fails renderD128 'rm "$sb/dev/dri/renderD128"'
    fails video 'echo other > "$sb/sys/class/video4linux/video19/name"'
    fails dma-heap 'rm "$sb/dev/dma_heap/vidbuf_cached"; ln -s linux,cma "$sb/dev/dma_heap/vidbuf_cached"'
    fails kernel-log 'echo " pigra_x+0x10/0x20 [pigra_drm]" >> "$st/log"'
    fails kernel-log 'echo "pigra_v3d 1002000000.gpu: reset failed" > "$st/log-err"'
    fails kernel-log ': > "$st/log"'
    }
    echo 'pigra_iommu: loading out-of-tree module taints kernel.' >> "$st/log"; t check-taint-line-is-fine "$(run check)" 0

    # ---- enable, disable, uninstall
    save; echo 'arm_boost=1' >> "$B/config.txt"
    refused enable-config-changed 'config.txt changed since' enable
    t trial-again "$(run disable)/$(run enable)" 0/0
    load
    inject enable enable
    t enable "$(run enable)" 0
    t enable-config "$(cmp "$B/config.txt" "$st/saved/boot/firmware/tryboot.txt" 2>&1)/$(cmp "$B/config.txt.pre-pigra" "$st/saved/boot/firmware/config.txt" 2>&1)" /
    t enable-tryboot-gone "$([ -e "$B/tryboot.txt" ] || echo gone)" gone
    refused enable-twice 'already enabled' enable
    refused uninstall-running 'is running' uninstall
    boot_stock; refused uninstall-enabled 'still selects pigra' uninstall
    save; sed 's/^kernel=.*/kernel=x/' "$st/saved/boot/firmware/config.txt" > "$B/config.txt"
    refused disable-edited-block 'was edited' disable; load
    inject disable disable
    save; echo 'arm_boost=1' >> "$B/config.txt"        # edited while enabled: the edit survives
    t disable-keeps-edits "$(run disable)/$(tail -n 1 "$B/config.txt")/$(says 'the older copy stays')" 0/arm_boost=1/yes
    load
    t disable "$(run disable)" 0
    t disable-state "$(state)" "$installed"
    save; echo x > "$sb/lib/modules/$rel/extra/other.ko"
    refused uninstall-unrecorded-file "extra/other.ko" uninstall; load
    inject uninstall uninstall
    save; mkdir "$sb/lib/modules/$rel.pigra-new"; rm -r "$B/pigra"      # what a power cut during install can leave
    t uninstall-partial "$(run uninstall)/$([ "$(state)" = "$pristine" ] && echo same)" 0/same
    load
    t uninstall "$(run uninstall)" 0
    t uninstall-state "$(state)" "$pristine"

    # ---- config.txt without a final newline, and one that needs --force-config: the whole cycle
    for f in 'dtoverlay=vc4-kms-v3d' 'kernel=a.img\nos_prefix=a/\n[pi4]\ndtoverlay=vc4-kms-v3d\n'; do
        printf '%b' "$f" > "$B/config.txt"; got=$(state)
        t "cycle-install-'$f'" "$(run install --force-config)" 0
        boot_pigra; t "cycle-enable-'$f'" "$(run enable)" 0
        t "cycle-block-last-'$f'" "$(tail -n 1 "$B/config.txt")" "$MARK_END"
        boot_stock; t "cycle-end-'$f'" "$(run disable)/$(run uninstall)" 0/0
        t "cycle-state-'$f'" "$(state)" "$got"
    done

    # ---- installed from a boot whose command line file lies under an os_prefix
    mkdir "$B/other"; sed 's/quiet/quiet x=1/' "$B/cmdline.txt" > "$B/other/cmdline.txt"
    printf 'other/\n\0' > "$sb/proc/device-tree/chosen/os_prefix"; sed 's/quiet/quiet x=1/' "$st/board/proc/cmdline" > "$sb/proc/cmdline"
    t install-prefixed-cmdline "$(run install --force-config)/$(grep -c 'x=1 modprobe' "$B/pigra/cmdline.txt")" 0/1

    if [ $rc = 0 ]; then echo "self-test: $cases checks, all passed"; else echo "self-test: FAILED"; fi
    return $rc
}

REL="" KDIR="" STAGE="" TEXT="" CMDLINE="" RUSTC_BIN="" RUSTC_VERSION="" BINDGEN_BIN=""
command=${1:-}
[ $# = 0 ] || shift
case $command in
    kernel | build | install | check | enable | disable | uninstall | status) "cmd_$command" "$@" ;;
    --self-test) [ $# = 0 ] || usage; self_test ;;
    *) usage ;;
esac
