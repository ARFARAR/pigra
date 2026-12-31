// SPDX-License-Identifier: GPL-2.0

//! Locally-restated v3d UAPI. Mirrors 7.2 include/uapi/drm/v3d_drm.h.
//!
//! v3d_drm.h is not in rust/uapi/uapi_helper.h (only nova_drm.h and
//! panthor_drm.h are), so kernel::uapi::drm_v3d_get_param does not exist and
//! kernel::declare_drm_ioctls!{} cannot be used. The items are restated below,
//! with their sizes and offsets checked at compile time.

use kernel::drm::ioctl::{IOW, IOWR};
use kernel::uapi::DRM_COMMAND_BASE;

/// DRM command index for CREATE_BO. Mirrors v3d_drm.h line 35.
pub(crate) const DRM_V3D_CREATE_BO: u32 = 0x02;
/// DRM command index for MMAP_BO. Mirrors v3d_drm.h line 36.
pub(crate) const DRM_V3D_MMAP_BO: u32 = 0x03;
/// DRM command index for GET_PARAM. Mirrors v3d_drm.h line 37.
pub(crate) const DRM_V3D_GET_PARAM: u32 = 0x04;

// drm_v3d_param enum positions — mirrors v3d_drm.h lines 282-293.
/// `DRM_V3D_PARAM_V3D_UIFCFG` (enum position 0). v3d_drm.h line 282.
pub(crate) const DRM_V3D_PARAM_V3D_UIFCFG: u32 = 0;
/// `DRM_V3D_PARAM_V3D_HUB_IDENT1` (enum position 1). v3d_drm.h line 283.
pub(crate) const DRM_V3D_PARAM_V3D_HUB_IDENT1: u32 = 1;
/// `DRM_V3D_PARAM_V3D_HUB_IDENT2` (enum position 2). v3d_drm.h line 284.
pub(crate) const DRM_V3D_PARAM_V3D_HUB_IDENT2: u32 = 2;
/// `DRM_V3D_PARAM_V3D_HUB_IDENT3` (enum position 3). v3d_drm.h line 285.
pub(crate) const DRM_V3D_PARAM_V3D_HUB_IDENT3: u32 = 3;
/// `DRM_V3D_PARAM_V3D_CORE0_IDENT0` (enum position 4). v3d_drm.h line 286.
pub(crate) const DRM_V3D_PARAM_V3D_CORE0_IDENT0: u32 = 4;
/// `DRM_V3D_PARAM_V3D_CORE0_IDENT1` (enum position 5). v3d_drm.h line 287.
pub(crate) const DRM_V3D_PARAM_V3D_CORE0_IDENT1: u32 = 5;
/// `DRM_V3D_PARAM_V3D_CORE0_IDENT2` (enum position 6). v3d_drm.h line 288.
pub(crate) const DRM_V3D_PARAM_V3D_CORE0_IDENT2: u32 = 6;

/// `DRM_V3D_PARAM_SUPPORTS_TFU` (enum position 7). v3d_drm.h line 289.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_TFU: u32 = 7;
/// `DRM_V3D_PARAM_SUPPORTS_CSD` (enum position 8). v3d_drm.h line 290.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_CSD: u32 = 8;
/// `DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH` (enum position 9). v3d_drm.h line 291.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH: u32 = 9;
/// `DRM_V3D_PARAM_SUPPORTS_PERFMON` (enum position 10). v3d_drm.h line 292.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_PERFMON: u32 = 10;
/// `DRM_V3D_PARAM_SUPPORTS_MULTISYNC_EXT` (enum position 11). v3d_drm.h line 293.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_MULTISYNC_EXT: u32 = 11;

/// `DRM_V3D_PARAM_SUPPORTS_CPU_QUEUE` (enum position 12). v3d_drm.h line 294.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_CPU_QUEUE: u32 = 12;
/// `DRM_V3D_PARAM_MAX_PERF_COUNTERS` (enum position 13). v3d_drm.h line 295.
pub(crate) const DRM_V3D_PARAM_MAX_PERF_COUNTERS: u32 = 13;
/// `DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES` (enum position 14). v3d_drm.h line 296.
pub(crate) const DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES: u32 = 14;
/// `DRM_V3D_PARAM_GLOBAL_RESET_COUNTER` (enum position 15). v3d_drm.h line 297.
pub(crate) const DRM_V3D_PARAM_GLOBAL_RESET_COUNTER: u32 = 15;
/// `DRM_V3D_PARAM_CONTEXT_RESET_COUNTER` (enum position 16). v3d_drm.h line 298.
pub(crate) const DRM_V3D_PARAM_CONTEXT_RESET_COUNTER: u32 = 16;

// Compile-time sequential-ordering check for the param enum.
// Any accidental reordering against the upstream enum will fail here.
const _: () = assert!(DRM_V3D_PARAM_V3D_HUB_IDENT1 == DRM_V3D_PARAM_V3D_UIFCFG + 1);
const _: () = assert!(DRM_V3D_PARAM_V3D_HUB_IDENT2 == DRM_V3D_PARAM_V3D_HUB_IDENT1 + 1);
const _: () = assert!(DRM_V3D_PARAM_V3D_HUB_IDENT3 == DRM_V3D_PARAM_V3D_HUB_IDENT2 + 1);
const _: () = assert!(DRM_V3D_PARAM_V3D_CORE0_IDENT0 == DRM_V3D_PARAM_V3D_HUB_IDENT3 + 1);
const _: () = assert!(DRM_V3D_PARAM_V3D_CORE0_IDENT1 == DRM_V3D_PARAM_V3D_CORE0_IDENT0 + 1);
const _: () = assert!(DRM_V3D_PARAM_V3D_CORE0_IDENT2 == DRM_V3D_PARAM_V3D_CORE0_IDENT1 + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_TFU == DRM_V3D_PARAM_V3D_CORE0_IDENT2 + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_CSD == DRM_V3D_PARAM_SUPPORTS_TFU + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH == DRM_V3D_PARAM_SUPPORTS_CSD + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_PERFMON == DRM_V3D_PARAM_SUPPORTS_CACHE_FLUSH + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_MULTISYNC_EXT == DRM_V3D_PARAM_SUPPORTS_PERFMON + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_CPU_QUEUE == DRM_V3D_PARAM_SUPPORTS_MULTISYNC_EXT + 1);
const _: () = assert!(DRM_V3D_PARAM_MAX_PERF_COUNTERS == DRM_V3D_PARAM_SUPPORTS_CPU_QUEUE + 1);
const _: () = assert!(DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES == DRM_V3D_PARAM_MAX_PERF_COUNTERS + 1);
const _: () = assert!(DRM_V3D_PARAM_GLOBAL_RESET_COUNTER == DRM_V3D_PARAM_SUPPORTS_SUPER_PAGES + 1);
const _: () =
    assert!(DRM_V3D_PARAM_CONTEXT_RESET_COUNTER == DRM_V3D_PARAM_GLOBAL_RESET_COUNTER + 1);

/// Mirrors `struct drm_v3d_get_param` from v3d_drm.h lines 301-305.
#[repr(C)]
pub(crate) struct DrmV3dGetParam {
    pub(crate) param: u32,
    pub(crate) pad: u32,
    pub(crate) value: u64,
}

// Must equal `_IOC_SIZE(DRM_IOCTL_V3D_GET_PARAM)` = sizeof(struct drm_v3d_get_param) = 16.
const _: () = assert!(core::mem::size_of::<DrmV3dGetParam>() == 16);

/// Ioctl number — `DRM_IOWR(DRM_COMMAND_BASE + DRM_V3D_GET_PARAM, struct drm_v3d_get_param)`.
/// Mirrors v3d_drm.h line 52.
pub(crate) const DRM_IOCTL_V3D_GET_PARAM: u32 =
    IOWR::<DrmV3dGetParam>(DRM_COMMAND_BASE + DRM_V3D_GET_PARAM);

/// Mirrors `struct drm_v3d_create_bo` from v3d_drm.h lines 246-260.
///
/// Fields are in canonical header order: size, flags (inputs), then handle and
/// offset (outputs filled in by the ioctl).
#[repr(C)]
pub(crate) struct DrmV3dCreateBo {
    pub(crate) size: u32,
    pub(crate) flags: u32,
    /// Returned GEM handle for the BO.
    pub(crate) handle: u32,
    /// Returned offset of the BO in the V3D address space (`create_bo`: the
    /// IOVA start << `V3D_MMU_PAGE_SHIFT`, upstream `v3d_bo.c:225`).
    pub(crate) offset: u32,
}

// Must equal `_IOC_SIZE(DRM_IOCTL_V3D_CREATE_BO)` = sizeof(struct drm_v3d_create_bo) = 16.
const _: () = assert!(core::mem::size_of::<DrmV3dCreateBo>() == 16);

/// Mirrors `struct drm_v3d_mmap_bo` from v3d_drm.h lines 273-279.
///
/// `offset` is u64 to match the 8-byte-aligned layout in the C struct; the
/// 4-byte `flags` field is followed by implicit 4-byte padding before `offset`.
#[repr(C)]
pub(crate) struct DrmV3dMmapBo {
    /// Handle for the object being mapped.
    pub(crate) handle: u32,
    pub(crate) flags: u32,
    /// Returned offset into the DRM node for a subsequent mmap(2) call.
    pub(crate) offset: u64,
}

// Must equal `_IOC_SIZE(DRM_IOCTL_V3D_MMAP_BO)` = sizeof(struct drm_v3d_mmap_bo) = 16.
const _: () = assert!(core::mem::size_of::<DrmV3dMmapBo>() == 16);

/// Ioctl number — `DRM_IOWR(DRM_COMMAND_BASE + DRM_V3D_CREATE_BO, struct drm_v3d_create_bo)`.
/// Mirrors v3d_drm.h line 50.
pub(crate) const DRM_IOCTL_V3D_CREATE_BO: u32 =
    IOWR::<DrmV3dCreateBo>(DRM_COMMAND_BASE + DRM_V3D_CREATE_BO);

/// Ioctl number — `DRM_IOWR(DRM_COMMAND_BASE + DRM_V3D_MMAP_BO, struct drm_v3d_mmap_bo)`.
/// Mirrors v3d_drm.h line 51.
pub(crate) const DRM_IOCTL_V3D_MMAP_BO: u32 =
    IOWR::<DrmV3dMmapBo>(DRM_COMMAND_BASE + DRM_V3D_MMAP_BO);

/// DRM command index for SUBMIT_CL. Mirrors v3d_drm.h line 33.
pub(crate) const DRM_V3D_SUBMIT_CL: u32 = 0x00;

/// `DRM_V3D_SUBMIT_CL_FLUSH_CACHE` flag. Mirrors v3d_drm.h line 68.
pub(crate) const DRM_V3D_SUBMIT_CL_FLUSH_CACHE: u32 = 0x01;

/// Mirrors `struct drm_v3d_submit_cl` from v3d_drm.h lines 153-224.
///
/// Layout is the verbatim C struct: 14 × u32 + 2 × u64 = 72 bytes. The
/// SUBMIT_CL handler (`drm.rs` `submit_cl`) copies it from userspace and
/// handles every field as upstream's `v3d_submit_cl_ioctl` does
/// (`v3d_submit.c`): the in/out syncobjs, the perfmon, the flags
/// (`DRM_V3D_SUBMIT_CL_FLUSH_CACHE`, `DRM_V3D_SUBMIT_EXTENSION`) and the
/// extension chain.
#[repr(C)]
pub(crate) struct DrmV3dSubmitCl {
    /// Binner command list start address.
    pub(crate) bcl_start: u32,
    /// Binner command list end address (first byte after).
    pub(crate) bcl_end: u32,
    /// Render command list start address.
    pub(crate) rcl_start: u32,
    /// Render command list end address (first byte after).
    pub(crate) rcl_end: u32,
    /// An optional sync object to wait on before starting the BCL.
    pub(crate) in_sync_bcl: u32,
    /// An optional sync object to wait on before starting the RCL.
    pub(crate) in_sync_rcl: u32,
    /// An optional sync object to place the completion fence in.
    pub(crate) out_sync: u32,
    /// Tile-alloc memory base address.
    pub(crate) qma: u32,
    /// Tile-alloc memory size.
    pub(crate) qms: u32,
    /// Tile state data array offset.
    pub(crate) qts: u32,
    /// Userspace pointer to a `__u32[]` array of BO handles.
    pub(crate) bo_handles: u64,
    /// Number of entries in `bo_handles`.
    pub(crate) bo_handle_count: u32,
    /// `DRM_V3D_SUBMIT_*` flags (`FLUSH_CACHE`, `EXTENSION`).
    pub(crate) flags: u32,
    /// ID of the perfmon to attach to this job; 0 means no perfmon.
    pub(crate) perfmon_id: u32,
    /// Pad word (must be 0).
    pub(crate) pad: u32,
    /// Userspace pointer to an extension chain (with `DRM_V3D_SUBMIT_EXTENSION`).
    pub(crate) extensions: u64,
}

// Must equal sizeof(struct drm_v3d_submit_cl) = 14×u32 + 2×u64 = 72.
const _: () = assert!(core::mem::size_of::<DrmV3dSubmitCl>() == 72);
// Layout sanity — bo_handles must be at offset 40 (8-byte aligned after 10×u32).
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCl, bo_handles) == 40);
// extensions must be at offset 64 (8-byte aligned after preceding 4×u32).
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCl, extensions) == 64);

/// Ioctl number — `DRM_IOWR(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_CL, struct drm_v3d_submit_cl)`.
/// Mirrors v3d_drm.h line 48.
pub(crate) const DRM_IOCTL_V3D_SUBMIT_CL: u32 =
    IOWR::<DrmV3dSubmitCl>(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_CL);

/// DRM command index for WAIT_BO. Mirrors v3d_drm.h line 34.
pub(crate) const DRM_V3D_WAIT_BO: u32 = 0x01;

/// Mirrors `struct drm_v3d_wait_bo` from v3d_drm.h lines 234-238.
///
/// `pad` must be 0 (upstream contract: v3d_bo.c line 286).
#[repr(C)]
pub(crate) struct DrmV3dWaitBo {
    pub(crate) handle: u32,
    pub(crate) pad: u32,
    pub(crate) timeout_ns: u64,
}

// Must equal `_IOC_SIZE(DRM_IOCTL_V3D_WAIT_BO)` = sizeof(struct drm_v3d_wait_bo) = 16.
const _: () = assert!(core::mem::size_of::<DrmV3dWaitBo>() == 16);

/// Ioctl number — `DRM_IOWR(DRM_COMMAND_BASE + DRM_V3D_WAIT_BO, struct drm_v3d_wait_bo)`.
/// Mirrors v3d_drm.h line 49.
pub(crate) const DRM_IOCTL_V3D_WAIT_BO: u32 =
    IOWR::<DrmV3dWaitBo>(DRM_COMMAND_BASE + DRM_V3D_WAIT_BO);

/// DRM command index for GET_BO_OFFSET. Mirrors v3d_drm.h line 38.
pub(crate) const DRM_V3D_GET_BO_OFFSET: u32 = 0x05;

/// Mirrors `struct drm_v3d_get_bo_offset` from v3d_drm.h lines 312-315.
///
/// `handle` is the input GEM handle to query; `offset` is the BO's address in
/// the V3D MMU's address space. Mesa's `v3d_bufmgr.c::v3d_bo_open_handle`
/// asserts `offset != 0`.
#[repr(C)]
pub(crate) struct DrmV3dGetBoOffset {
    pub(crate) handle: u32,
    pub(crate) offset: u32,
}

// Must equal `_IOC_SIZE(DRM_IOCTL_V3D_GET_BO_OFFSET)` = sizeof(struct drm_v3d_get_bo_offset) = 8.
const _: () = assert!(core::mem::size_of::<DrmV3dGetBoOffset>() == 8);

/// Ioctl number — `DRM_IOWR(DRM_COMMAND_BASE + DRM_V3D_GET_BO_OFFSET, struct drm_v3d_get_bo_offset)`.
/// Mirrors v3d_drm.h line 53.
pub(crate) const DRM_IOCTL_V3D_GET_BO_OFFSET: u32 =
    IOWR::<DrmV3dGetBoOffset>(DRM_COMMAND_BASE + DRM_V3D_GET_BO_OFFSET);

/// DRM command index for SUBMIT_TFU. Mirrors v3d_drm.h line 39.
pub(crate) const DRM_V3D_SUBMIT_TFU: u32 = 0x06;

/// Mirrors `struct drm_v3d_submit_tfu` from v3d_drm.h lines 317-347.
///
/// Layout: 7 + 4 + 4 + 3 = 18 × u32 + 1 × u64 + 2 × u32 (v71 inline struct) = 88 bytes.
/// `bo_handles` is an inline 4-element u32 array (not a userspace pointer
/// like `submit_cl`). Index 0 is the output BO; indices 1-3 are inputs;
/// `0` marks "unused".
#[repr(C)]
pub(crate) struct DrmV3dSubmitTfu {
    pub(crate) icfg: u32,
    pub(crate) iia: u32,
    pub(crate) iis: u32,
    pub(crate) ica: u32,
    pub(crate) iua: u32,
    pub(crate) ioa: u32,
    pub(crate) ios: u32,
    pub(crate) coef: [u32; 4],
    pub(crate) bo_handles: [u32; 4],
    pub(crate) in_sync: u32,
    pub(crate) out_sync: u32,
    pub(crate) flags: u32,
    pub(crate) extensions: u64,
    /// v71.ioc — image output config (V3D 7.1+ only).
    pub(crate) ioc: u32,
    /// v71.pad — must be 0.
    pub(crate) v71_pad: u32,
}

// Must equal sizeof(struct drm_v3d_submit_tfu) = 88.
const _: () = assert!(core::mem::size_of::<DrmV3dSubmitTfu>() == 88);
// bo_handles must be at offset 44 (after 7 + 4 = 11 × u32).
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitTfu, bo_handles) == 44);
// extensions must be at offset 72 (8-byte aligned after preceding 18 × u32).
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitTfu, extensions) == 72);
// v71.ioc at offset 80.
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitTfu, ioc) == 80);

/// Ioctl number — `DRM_IOW(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_TFU, struct drm_v3d_submit_tfu)`.
/// Mirrors v3d_drm.h line 54. Upstream uses `DRM_IOW` (not IOWR) — no values
/// are returned to userspace through the struct.
pub(crate) const DRM_IOCTL_V3D_SUBMIT_TFU: u32 =
    IOW::<DrmV3dSubmitTfu>(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_TFU);

/// DRM command index for SUBMIT_CSD. Mirrors v3d_drm.h line 40.
pub(crate) const DRM_V3D_SUBMIT_CSD: u32 = 0x07;

/// `DRM_V3D_SUBMIT_EXTENSION`: when set in `flags`, the `extensions` field
/// points to a `drm_v3d_extension` linked list. Mirrors v3d_drm.h line 69.
pub(crate) const DRM_V3D_SUBMIT_EXTENSION: u32 = 0x02;

/// Mirrors `struct drm_v3d_submit_csd` from v3d_drm.h lines 353-382.
///
/// Layout (C ABI; Rust `repr(C)` matches, including the 4-byte compiler-
/// inserted pad after `coef` to 8-byte-align `bo_handles`):
/// - `cfg[7]`         offset 0  (28 B): workgroup counts + addresses + supergroup config.
/// - `coef[4]`        offset 28 (16 B): unused on V3D 7.1 (always 0) but ABI-required.
/// - `_pad0`          offset 44 (4 B):  compiler-inserted alignment hole.
/// - `bo_handles`     offset 48 (8 B):  userspace ptr to `__u32[bo_handle_count]`.
/// - `bo_handle_count` offset 56 (4 B).
/// - `in_sync`        offset 60 (4 B).
/// - `out_sync`       offset 64 (4 B).
/// - `perfmon_id`     offset 68 (4 B).
/// - `extensions`     offset 72 (8 B):  chain pointer.
/// - `flags`          offset 80 (4 B):  `DRM_V3D_SUBMIT_EXTENSION`.
/// - `pad`            offset 84 (4 B):  mbz.
///
/// Total = 88 bytes (matches upstream `sizeof(struct drm_v3d_submit_csd)`).
#[repr(C)]
pub(crate) struct DrmV3dSubmitCsd {
    pub(crate) cfg: [u32; 7],
    pub(crate) coef: [u32; 4],
    pub(crate) bo_handles: u64,
    pub(crate) bo_handle_count: u32,
    pub(crate) in_sync: u32,
    pub(crate) out_sync: u32,
    pub(crate) perfmon_id: u32,
    pub(crate) extensions: u64,
    pub(crate) flags: u32,
    pub(crate) pad: u32,
}

// Must equal sizeof(struct drm_v3d_submit_csd) = 88.
const _: () = assert!(core::mem::size_of::<DrmV3dSubmitCsd>() == 88);
// `bo_handles` must be 8-byte aligned at offset 48 (4-byte hole after `coef`).
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCsd, bo_handles) == 48);
// `extensions` at offset 72 (after bo_handles + 4 × u32 scalars = 48+8+16).
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCsd, extensions) == 72);
// `flags` at offset 80, `pad` at 84.
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCsd, flags) == 80);
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCsd, pad) == 84);

// SAFETY: `DrmV3dSubmitCsd` is `#[repr(C)]`, matches the C ABI layout, and
// every field is either an integer primitive, `[u32; N]`, or `u64` — all
// valid for any bit pattern. The 4-byte hole between `coef` and `bo_handles`
// is implicit padding that Rust does not observe on read. `FromBytes` is
// required because `DrmV3dIndirectCsd` embeds this struct and is read from
// userspace via `UserSlice::reader().read()`.
unsafe impl kernel::transmute::FromBytes for DrmV3dSubmitCsd {}

// Also allow Clone/Copy on the CSD submit struct so `DrmV3dIndirectCsd`
// can extract its `.submit` by value; its `cfg` seeds the chained CSD job's
// words that INDIRECT_CSD's CPU job rewrites (`CsdWords`). C ABI + POD.
impl Clone for DrmV3dSubmitCsd {
    fn clone(&self) -> Self {
        // SAFETY: `#[repr(C)]` POD, no padding that Rust reads through.
        Self {
            cfg: self.cfg,
            coef: self.coef,
            bo_handles: self.bo_handles,
            bo_handle_count: self.bo_handle_count,
            in_sync: self.in_sync,
            out_sync: self.out_sync,
            perfmon_id: self.perfmon_id,
            extensions: self.extensions,
            flags: self.flags,
            pad: self.pad,
        }
    }
}
impl Copy for DrmV3dSubmitCsd {}

/// Ioctl number — `DRM_IOW(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_CSD, struct drm_v3d_submit_csd)`.
/// Mirrors v3d_drm.h line 55. Upstream uses `DRM_IOW` (no struct values returned).
pub(crate) const DRM_IOCTL_V3D_SUBMIT_CSD: u32 =
    IOW::<DrmV3dSubmitCsd>(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_CSD);

// ---------------------------------------------------------------------------
// Submit-extension chain UAPI (v3d_drm.h lines 71-136).
//
// `drm_v3d_extension` is a singly-linked list of ioctl extensions;
// `id` selects the concrete extension type reachable via
// `container_of(base, drm_v3d_multi_sync, base)` and friends.
// Pigra implements MULTI_SYNC (id 0x01) on every submit ioctl, and the six
// CPU-job extensions (ids 0x02..=0x07) on DRM_V3D_SUBMIT_CPU.
// ---------------------------------------------------------------------------

/// Extension id for `struct drm_v3d_multi_sync`. Mirrors v3d_drm.h line 80.
pub(crate) const DRM_V3D_EXT_ID_MULTI_SYNC: u32 = 0x01;
/// Extension id for `struct drm_v3d_indirect_csd`. Mirrors v3d_drm.h line 81.
pub(crate) const DRM_V3D_EXT_ID_CPU_INDIRECT_CSD: u32 = 0x02;
/// Extension id for `struct drm_v3d_timestamp_query`. Mirrors v3d_drm.h line 82.
pub(crate) const DRM_V3D_EXT_ID_CPU_TIMESTAMP_QUERY: u32 = 0x03;
/// Extension id for `struct drm_v3d_reset_timestamp_query`. Mirrors v3d_drm.h line 83.
pub(crate) const DRM_V3D_EXT_ID_CPU_RESET_TIMESTAMP_QUERY: u32 = 0x04;
/// Extension id for `struct drm_v3d_copy_timestamp_query`. Mirrors v3d_drm.h line 84.
pub(crate) const DRM_V3D_EXT_ID_CPU_COPY_TIMESTAMP_QUERY: u32 = 0x05;
/// Extension id for `struct drm_v3d_reset_performance_query`. Mirrors v3d_drm.h line 85.
pub(crate) const DRM_V3D_EXT_ID_CPU_RESET_PERFORMANCE_QUERY: u32 = 0x06;
/// Extension id for `struct drm_v3d_copy_performance_query`. Mirrors v3d_drm.h line 86.
pub(crate) const DRM_V3D_EXT_ID_CPU_COPY_PERFORMANCE_QUERY: u32 = 0x07;

/// `enum v3d_queue::V3D_CPU` (position 5) — the `wait_stage` value in a
/// MULTI_SYNC extension that attaches its `in_syncs` to the CPU-job queue.
/// Mirrors v3d_drm.h lines 104-111.
pub(crate) const V3D_QUEUE_CPU: u32 = 5;

/// `enum v3d_queue::V3D_TFU` (position 2) — the `wait_stage` value in a
/// MULTI_SYNC extension that attaches its `in_syncs` to the TFU queue.
/// Mirrors v3d_drm.h lines 104-111 (`V3D_BIN=0, V3D_RENDER=1, V3D_TFU=2,
/// V3D_CSD=3, V3D_CACHE_CLEAN=4, V3D_CPU=5`). `submit_tfu` makes these
/// `in_syncs` its job's scheduler dependencies (`v3d_job_add_syncobjs`).
pub(crate) const V3D_QUEUE_TFU: u32 = 2;

/// `enum v3d_queue::V3D_BIN` (position 0) — the `wait_stage` value in a
/// MULTI_SYNC extension that attaches its `in_syncs` to the BIN half of
/// SUBMIT_CL. Mirrors v3d_drm.h lines 104-111.
pub(crate) const V3D_QUEUE_BIN: u32 = 0;

/// `enum v3d_queue::V3D_RENDER` (position 1) — the `wait_stage` value in a
/// MULTI_SYNC extension that attaches its `in_syncs` to the RENDER half of
/// SUBMIT_CL. Mirrors v3d_drm.h lines 104-111.
pub(crate) const V3D_QUEUE_RENDER: u32 = 1;

/// `enum v3d_queue::V3D_CSD` (position 3) — the `wait_stage` value in a
/// MULTI_SYNC extension that attaches its `in_syncs` to SUBMIT_CSD. Mirrors
/// v3d_drm.h lines 104-111.
pub(crate) const V3D_QUEUE_CSD: u32 = 3;

/// `enum v3d_queue::V3D_CACHE_CLEAN` (position 4). Mirrors v3d_drm.h lines
/// 104-111. The cache-clean scheduler's queue (`V3D_QUEUE_CLEAN_SCHED`) and the
/// fdinfo/`gpu_stats` slot its jobs are accounted under, as upstream
/// `v3d_cache_clean_job_run` does (7.2 `v3d_sched.c:699-712`).
pub(crate) const V3D_QUEUE_CACHE_CLEAN: u32 = 4;

// The extension chain's length and a MULTI_SYNC `out_sync_count` have no cap.
// Upstream bounds neither: `v3d_get_extensions` walks `while (user_ext)`
// (v3d_submit.c:1023), ended by its duplicate / unknown-id refusals
// (:640-643, :676-684, :1053-1055), and `v3d_get_multisync_post_deps`
// allocates `kvmalloc_objs(..., count)` (:592-595). See the walkers in drm.rs.

/// Mirrors `struct drm_v3d_extension` from v3d_drm.h lines 77-88.
///
/// This is the link head of the extension chain. `id` selects the concrete
/// extension type reachable via `container_of(base, T, base)`; the full-sized
/// concrete struct is read from userspace after inspecting the id, as
/// upstream's `copy_from_user` of the extension-specific struct.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dExtension {
    pub(crate) next: u64,
    pub(crate) id: u32,
    /// v3d_drm.h line 87: `__u32 flags; /* mbz */`.
    pub(crate) flags: u32,
}

// SAFETY: `DrmV3dExtension` is `#[repr(C)]`, has no padding
// (u64 + u32 + u32 = 16 bytes; u32 fields are 4-byte-aligned inside a
// u64-aligned struct), and its component types are all valid for any
// bit pattern (`FromBytes` blanket rule for integer primitives).
unsafe impl kernel::transmute::FromBytes for DrmV3dExtension {}

// Must equal sizeof(struct drm_v3d_extension) = 16.
const _: () = assert!(core::mem::size_of::<DrmV3dExtension>() == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dExtension, next) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dExtension, id) == 8);
const _: () = assert!(core::mem::offset_of!(DrmV3dExtension, flags) == 12);

/// Mirrors `struct drm_v3d_sem` from v3d_drm.h lines 95-101.
///
/// Wait/signal semaphore descriptor. `handle` is a `drm_syncobj` handle;
/// `flags` and `point` are reserved for timeline semaphores (pigra treats
/// every syncobj as binary and ignores them, as upstream does).
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dSem {
    pub(crate) handle: u32,
    pub(crate) flags: u32,
    pub(crate) point: u64,
    /// v3d_drm.h line 100: `__u64 mbz[2]; /* must be zero, rsv */`.
    pub(crate) mbz: [u64; 2],
}

// SAFETY: `DrmV3dSem` is `#[repr(C)]`; layout is u32+u32+u64+[u64;2] with no
// padding on a natural-alignment target (AArch64). All component types are
// primitive-FromBytes; blanket array impl covers `[u64; 2]`.
unsafe impl kernel::transmute::FromBytes for DrmV3dSem {}

// Must equal sizeof(struct drm_v3d_sem) = 32.
const _: () = assert!(core::mem::size_of::<DrmV3dSem>() == 32);
const _: () = assert!(core::mem::offset_of!(DrmV3dSem, handle) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dSem, flags) == 4);
const _: () = assert!(core::mem::offset_of!(DrmV3dSem, point) == 8);
const _: () = assert!(core::mem::offset_of!(DrmV3dSem, mbz) == 16);

/// Mirrors `struct drm_v3d_multi_sync` from v3d_drm.h lines 122-136.
///
/// Extension body for `DRM_V3D_EXT_ID_MULTI_SYNC`. Carries wait-fence and
/// signal-fence arrays that replace the single `in_sync` / `out_sync` field
/// on `drm_v3d_submit_cl` / `_tfu` / `_csd`. Layout: `base` (16 B) + 2×u64 +
/// 4×u32 = 48 B.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dMultiSync {
    pub(crate) base: DrmV3dExtension,
    /// Userspace pointer to a `struct drm_v3d_sem[in_sync_count]` array.
    pub(crate) in_syncs: u64,
    /// Userspace pointer to a `struct drm_v3d_sem[out_sync_count]` array.
    pub(crate) out_syncs: u64,
    pub(crate) in_sync_count: u32,
    pub(crate) out_sync_count: u32,
    /// v3d_queue enum position (0..=5) selecting the CT/TFU/CSD stage that
    /// waits on `in_syncs`. Upstream `v3d_job_add_syncobjs` (7.2
    /// v3d_submit.c:201-238; gate at :220) attaches wait fences only when
    /// `se->wait_stage == job->queue`, and so does every submit ioctl here.
    pub(crate) wait_stage: u32,
    /// v3d_drm.h line 135: `__u32 pad; /* mbz */`.
    pub(crate) pad: u32,
}

// SAFETY: `DrmV3dMultiSync` is `#[repr(C)]`, all fields are FromBytes types
// or FromBytes structs (DrmV3dExtension); layout matches C ABI with no
// padding (16 + 8 + 8 + 4 + 4 + 4 + 4 = 48 B).
unsafe impl kernel::transmute::FromBytes for DrmV3dMultiSync {}

// Must equal sizeof(struct drm_v3d_multi_sync) = 48.
const _: () = assert!(core::mem::size_of::<DrmV3dMultiSync>() == 48);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, in_syncs) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, out_syncs) == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, in_sync_count) == 32);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, out_sync_count) == 36);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, wait_stage) == 40);
const _: () = assert!(core::mem::offset_of!(DrmV3dMultiSync, pad) == 44);

// ---------------------------------------------------------------------------
// Perfmon UAPI (v3d_drm.h:41-46, :56-66, :713-787).
// ---------------------------------------------------------------------------

/// DRM command index for PERFMON_CREATE. Mirrors v3d_drm.h:41.
pub(crate) const DRM_V3D_PERFMON_CREATE: u32 = 0x08;
/// DRM command index for PERFMON_DESTROY. Mirrors v3d_drm.h:42.
pub(crate) const DRM_V3D_PERFMON_DESTROY: u32 = 0x09;
/// DRM command index for PERFMON_GET_VALUES. Mirrors v3d_drm.h:43.
pub(crate) const DRM_V3D_PERFMON_GET_VALUES: u32 = 0x0a;
/// DRM command index for SUBMIT_CPU. Mirrors v3d_drm.h:44. Mesa's v3dv 26.2
/// uses the CPU queue for its Vulkan queries and indirect dispatches and
/// requires `SUPPORTS_CPU_QUEUE=1`. Every job, of all six types, runs on the
/// CPU queue after its MULTI_SYNC `in_syncs`.
pub(crate) const DRM_V3D_SUBMIT_CPU: u32 = 0x0b;
/// DRM command index for PERFMON_GET_COUNTER. Mirrors v3d_drm.h:45.
pub(crate) const DRM_V3D_PERFMON_GET_COUNTER: u32 = 0x0c;
/// DRM command index for PERFMON_SET_GLOBAL. Mirrors v3d_drm.h:46.
pub(crate) const DRM_V3D_PERFMON_SET_GLOBAL: u32 = 0x0d;

/// Maximum number of counters per perfmon (u8 selectors, hardware EN-mask is 32 bits).
/// Mirrors `DRM_V3D_MAX_PERF_COUNTERS` at v3d_drm.h:713.
pub(crate) const DRM_V3D_MAX_PERF_COUNTERS: usize = 32;

/// `DRM_V3D_PERFCNT_MAX_NAME`. Mirrors v3d_drm.h:740.
pub(crate) const DRM_V3D_PERFCNT_MAX_NAME: usize = 64;
/// `DRM_V3D_PERFCNT_MAX_CATEGORY`. Mirrors v3d_drm.h:741.
pub(crate) const DRM_V3D_PERFCNT_MAX_CATEGORY: usize = 32;
/// `DRM_V3D_PERFCNT_MAX_DESCRIPTION`. Mirrors v3d_drm.h:742.
pub(crate) const DRM_V3D_PERFCNT_MAX_DESCRIPTION: usize = 256;

/// Flag bit for `drm_v3d_perfmon_set_global`. Mirrors v3d_drm.h:774.
pub(crate) const DRM_V3D_PERFMON_CLEAR_GLOBAL: u32 = 0x0001;

/// Mirrors `struct drm_v3d_perfmon_create` at v3d_drm.h:715-719.
///
/// Layout: `u32 id` (OUTPUT) + `u32 ncounters` + `u8 counters[32]` = 40 bytes.
/// `counters[..ncounters]` are the HW counter selectors; the tail is ignored
/// by the kernel (upstream v3d_perfmon.c:427-430 only iterates up to
/// `req->ncounters`).
#[repr(C)]
pub(crate) struct DrmV3dPerfmonCreate {
    /// Kernel-assigned perfmon id (OUTPUT). Non-zero on success.
    pub(crate) id: u32,
    /// Number of active counters (INPUT). Must be 1..=32 and each entry
    /// in `counters[..ncounters]` must be a valid counter index for the
    /// running V3D generation.
    pub(crate) ncounters: u32,
    /// Counter selectors (INPUT). Only the first `ncounters` bytes are used.
    pub(crate) counters: [u8; DRM_V3D_MAX_PERF_COUNTERS],
}

// Must equal `_IOC_SIZE(DRM_IOCTL_V3D_PERFMON_CREATE)` = 4 + 4 + 32 = 40.
const _: () = assert!(core::mem::size_of::<DrmV3dPerfmonCreate>() == 40);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonCreate, id) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonCreate, ncounters) == 4);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonCreate, counters) == 8);

/// Ioctl number for PERFMON_CREATE. Mirrors v3d_drm.h:56-57.
pub(crate) const DRM_IOCTL_V3D_PERFMON_CREATE: u32 =
    IOWR::<DrmV3dPerfmonCreate>(DRM_COMMAND_BASE + DRM_V3D_PERFMON_CREATE);

/// Mirrors `struct drm_v3d_perfmon_destroy` at v3d_drm.h:721-723.
#[repr(C)]
pub(crate) struct DrmV3dPerfmonDestroy {
    pub(crate) id: u32,
}

const _: () = assert!(core::mem::size_of::<DrmV3dPerfmonDestroy>() == 4);

/// Ioctl number for PERFMON_DESTROY. Mirrors v3d_drm.h:58-59.
pub(crate) const DRM_IOCTL_V3D_PERFMON_DESTROY: u32 =
    IOWR::<DrmV3dPerfmonDestroy>(DRM_COMMAND_BASE + DRM_V3D_PERFMON_DESTROY);

/// Mirrors `struct drm_v3d_perfmon_get_values` at v3d_drm.h:734-738.
///
/// Layout: `u32 id` + `u32 pad` + `u64 values_ptr` = 16 bytes.
/// `values_ptr` is a userspace pointer to `u64[ncounters]` output buffer.
#[repr(C)]
pub(crate) struct DrmV3dPerfmonGetValues {
    pub(crate) id: u32,
    /// mbz per v3d_drm.h:736; upstream v3d_perfmon.c:484-485 rejects non-zero.
    pub(crate) pad: u32,
    pub(crate) values_ptr: u64,
}

const _: () = assert!(core::mem::size_of::<DrmV3dPerfmonGetValues>() == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetValues, id) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetValues, pad) == 4);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetValues, values_ptr) == 8);

/// Ioctl number for PERFMON_GET_VALUES. Mirrors v3d_drm.h:60-61.
pub(crate) const DRM_IOCTL_V3D_PERFMON_GET_VALUES: u32 =
    IOWR::<DrmV3dPerfmonGetValues>(DRM_COMMAND_BASE + DRM_V3D_PERFMON_GET_VALUES);

/// Mirrors `struct drm_v3d_perfmon_get_counter` at v3d_drm.h:752-772.
///
/// Layout: `u8 counter` + `u8 name[64]` + `u8 category[32]` +
/// `u8 description[256]` + `u8 reserved[7]` = 1 + 64 + 32 + 256 + 7 = 360 bytes.
/// C compilers pack this tight because all fields are u8 arrays (no
/// alignment padding). `counter` is INPUT (counter id, must be
/// `< max_counters`); the strings are OUTPUT (kernel writes NUL-terminated
/// then zero-fills). `reserved[7]` is INPUT and must all be zero.
#[repr(C)]
pub(crate) struct DrmV3dPerfmonGetCounter {
    pub(crate) counter: u8,
    pub(crate) name: [u8; DRM_V3D_PERFCNT_MAX_NAME],
    pub(crate) category: [u8; DRM_V3D_PERFCNT_MAX_CATEGORY],
    pub(crate) description: [u8; DRM_V3D_PERFCNT_MAX_DESCRIPTION],
    /// mbz per v3d_drm.h:771; upstream v3d_perfmon.c:513-516 rejects non-zero.
    pub(crate) reserved: [u8; 7],
}

// Must equal sizeof(struct drm_v3d_perfmon_get_counter) = 1 + 64 + 32 + 256 + 7 = 360.
const _: () = assert!(core::mem::size_of::<DrmV3dPerfmonGetCounter>() == 360);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetCounter, counter) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetCounter, name) == 1);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetCounter, category) == 65);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetCounter, description) == 97);
const _: () = assert!(core::mem::offset_of!(DrmV3dPerfmonGetCounter, reserved) == 353);

/// Ioctl number for PERFMON_GET_COUNTER. Mirrors v3d_drm.h:63-64.
pub(crate) const DRM_IOCTL_V3D_PERFMON_GET_COUNTER: u32 =
    IOWR::<DrmV3dPerfmonGetCounter>(DRM_COMMAND_BASE + DRM_V3D_PERFMON_GET_COUNTER);

/// Mirrors `struct drm_v3d_perfmon_set_global` at v3d_drm.h:784-787.
#[repr(C)]
pub(crate) struct DrmV3dPerfmonSetGlobal {
    /// Bitfield; only `DRM_V3D_PERFMON_CLEAR_GLOBAL` (0x0001) is defined.
    pub(crate) flags: u32,
    pub(crate) id: u32,
}

const _: () = assert!(core::mem::size_of::<DrmV3dPerfmonSetGlobal>() == 8);

/// Ioctl number for PERFMON_SET_GLOBAL. Mirrors v3d_drm.h:65-66. Upstream
/// uses `DRM_IOW` (no struct outputs).
pub(crate) const DRM_IOCTL_V3D_PERFMON_SET_GLOBAL: u32 =
    IOW::<DrmV3dPerfmonSetGlobal>(DRM_COMMAND_BASE + DRM_V3D_PERFMON_SET_GLOBAL);


// ---------------------------------------------------------------------------
// SUBMIT_CPU UAPI (v3d_drm.h:394-610). Six CPU-job extension structs plus the
// outer submit struct. Every struct is `#[repr(C)]`; layouts + offsets match
// the C ABI (`u64` fields are 8-byte-aligned). `FromBytes` is required so
// `UserSlice::reader().read::<T>()` can copy from userspace.
// ---------------------------------------------------------------------------

/// Mirrors `struct drm_v3d_submit_cpu` at v3d_drm.h:579-610.
///
/// Layout: `u64 bo_handles` + `u32 bo_handle_count` + `u32 flags` +
/// `u64 extensions` = 24 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dSubmitCpu {
    pub(crate) bo_handles: u64,
    pub(crate) bo_handle_count: u32,
    pub(crate) flags: u32,
    pub(crate) extensions: u64,
}

// SAFETY: `#[repr(C)]`, no padding on AArch64 (u64+u32+u32+u64 = 24). All
// component types are FromBytes.
unsafe impl kernel::transmute::FromBytes for DrmV3dSubmitCpu {}

// Must equal sizeof(struct drm_v3d_submit_cpu) = 24.
const _: () = assert!(core::mem::size_of::<DrmV3dSubmitCpu>() == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCpu, bo_handles) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCpu, bo_handle_count) == 8);
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCpu, flags) == 12);
const _: () = assert!(core::mem::offset_of!(DrmV3dSubmitCpu, extensions) == 16);

/// Ioctl number — `DRM_IOW(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_CPU, struct drm_v3d_submit_cpu)`.
/// Mirrors v3d_drm.h line 62.
pub(crate) const DRM_IOCTL_V3D_SUBMIT_CPU: u32 =
    IOW::<DrmV3dSubmitCpu>(DRM_COMMAND_BASE + DRM_V3D_SUBMIT_CPU);

/// Mirrors `struct drm_v3d_indirect_csd` at v3d_drm.h:394-416.
///
/// Layout: `base` (16 B) + embedded `submit` (88 B, `DrmV3dSubmitCsd`) +
/// `u32 indirect` + `u32 offset` + `u32 wg_size` + `u32 wg_uniform_offsets[3]`
/// = 16 + 88 + 4 + 4 + 4 + 12 = 128 bytes. The embedded `submit` starts at
/// offset 16, which is 8-byte aligned; `submit`'s inner alignment (`u64
/// bo_handles`) is already handled inside `DrmV3dSubmitCsd`.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dIndirectCsd {
    pub(crate) base: DrmV3dExtension,
    pub(crate) submit: DrmV3dSubmitCsd,
    pub(crate) indirect: u32,
    pub(crate) offset: u32,
    pub(crate) wg_size: u32,
    pub(crate) wg_uniform_offsets: [u32; 3],
}

// SAFETY: `#[repr(C)]`; every field is FromBytes (`DrmV3dExtension`,
// `DrmV3dSubmitCsd`, integer primitives, arrays of `u32`).
unsafe impl kernel::transmute::FromBytes for DrmV3dIndirectCsd {}

// Must equal sizeof(struct drm_v3d_indirect_csd) = 128.
const _: () = assert!(core::mem::size_of::<DrmV3dIndirectCsd>() == 128);
const _: () = assert!(core::mem::offset_of!(DrmV3dIndirectCsd, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dIndirectCsd, submit) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dIndirectCsd, indirect) == 104);
const _: () = assert!(core::mem::offset_of!(DrmV3dIndirectCsd, offset) == 108);
const _: () = assert!(core::mem::offset_of!(DrmV3dIndirectCsd, wg_size) == 112);
const _: () = assert!(core::mem::offset_of!(DrmV3dIndirectCsd, wg_uniform_offsets) == 116);

/// Mirrors `struct drm_v3d_timestamp_query` at v3d_drm.h:428-442.
///
/// Layout: `base` (16 B) + `u64 offsets` + `u64 syncs` + `u32 count` +
/// `u32 pad` = 40 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dTimestampQuery {
    pub(crate) base: DrmV3dExtension,
    pub(crate) offsets: u64,
    pub(crate) syncs: u64,
    pub(crate) count: u32,
    pub(crate) pad: u32,
}

// SAFETY: `#[repr(C)]`; every field is FromBytes.
unsafe impl kernel::transmute::FromBytes for DrmV3dTimestampQuery {}

const _: () = assert!(core::mem::size_of::<DrmV3dTimestampQuery>() == 40);
const _: () = assert!(core::mem::offset_of!(DrmV3dTimestampQuery, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dTimestampQuery, offsets) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dTimestampQuery, syncs) == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dTimestampQuery, count) == 32);
const _: () = assert!(core::mem::offset_of!(DrmV3dTimestampQuery, pad) == 36);

/// Mirrors `struct drm_v3d_reset_timestamp_query` at v3d_drm.h:454-465.
///
/// Layout: `base` (16 B) + `u64 syncs` + `u32 offset` + `u32 count` = 32 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dResetTimestampQuery {
    pub(crate) base: DrmV3dExtension,
    pub(crate) syncs: u64,
    pub(crate) offset: u32,
    pub(crate) count: u32,
}

// SAFETY: `#[repr(C)]`; every field is FromBytes.
unsafe impl kernel::transmute::FromBytes for DrmV3dResetTimestampQuery {}

const _: () = assert!(core::mem::size_of::<DrmV3dResetTimestampQuery>() == 32);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetTimestampQuery, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetTimestampQuery, syncs) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetTimestampQuery, offset) == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetTimestampQuery, count) == 28);

/// Mirrors `struct drm_v3d_copy_timestamp_query` at v3d_drm.h:476-505.
///
/// Layout: `base` (16 B) + 4 × `u8` (do_64bit, do_partial, availability_bit,
/// pad) = 4 B + `u32 offset` + `u32 stride` + `u32 count` (12 B, 4-aligned) +
/// `u64 offsets` (8-aligned, so preceding u32s bring us to offset 32) +
/// `u64 syncs` = 16 + 4 + 12 + 8 + 8 = 48 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dCopyTimestampQuery {
    pub(crate) base: DrmV3dExtension,
    pub(crate) do_64bit: u8,
    pub(crate) do_partial: u8,
    pub(crate) availability_bit: u8,
    /// mbz per v3d_drm.h:485.
    pub(crate) pad: u8,
    pub(crate) offset: u32,
    pub(crate) stride: u32,
    pub(crate) count: u32,
    pub(crate) offsets: u64,
    pub(crate) syncs: u64,
}

// SAFETY: `#[repr(C)]`; every field is FromBytes.
unsafe impl kernel::transmute::FromBytes for DrmV3dCopyTimestampQuery {}

const _: () = assert!(core::mem::size_of::<DrmV3dCopyTimestampQuery>() == 48);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, do_64bit) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, do_partial) == 17);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, availability_bit) == 18);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, pad) == 19);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, offset) == 20);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, stride) == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, count) == 28);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, offsets) == 32);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyTimestampQuery, syncs) == 40);

/// Mirrors `struct drm_v3d_reset_performance_query` at v3d_drm.h:517-531.
///
/// Layout: `base` (16 B) + `u64 syncs` + `u32 count` + `u32 nperfmons` +
/// `u64 kperfmon_ids` = 40 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dResetPerformanceQuery {
    pub(crate) base: DrmV3dExtension,
    pub(crate) syncs: u64,
    pub(crate) count: u32,
    pub(crate) nperfmons: u32,
    pub(crate) kperfmon_ids: u64,
}

// SAFETY: `#[repr(C)]`; every field is FromBytes.
unsafe impl kernel::transmute::FromBytes for DrmV3dResetPerformanceQuery {}

const _: () = assert!(core::mem::size_of::<DrmV3dResetPerformanceQuery>() == 40);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetPerformanceQuery, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetPerformanceQuery, syncs) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetPerformanceQuery, count) == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetPerformanceQuery, nperfmons) == 28);
const _: () = assert!(core::mem::offset_of!(DrmV3dResetPerformanceQuery, kperfmon_ids) == 32);

/// Mirrors `struct drm_v3d_copy_performance_query` at v3d_drm.h:542-577.
///
/// Layout: `base` (16 B) + 4 × `u8` (do_64bit, do_partial, availability_bit,
/// pad) = 4 B + `u32 offset` + `u32 stride` + `u32 nperfmons` +
/// `u32 ncounters` + `u32 count` (5 × u32 = 20 B, brings offset to 40) +
/// `u64 syncs` + `u64 kperfmon_ids` = 16 + 4 + 20 + 8 + 8 = 56 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
pub(crate) struct DrmV3dCopyPerformanceQuery {
    pub(crate) base: DrmV3dExtension,
    pub(crate) do_64bit: u8,
    pub(crate) do_partial: u8,
    pub(crate) availability_bit: u8,
    /// mbz per v3d_drm.h:550.
    pub(crate) pad: u8,
    pub(crate) offset: u32,
    pub(crate) stride: u32,
    pub(crate) nperfmons: u32,
    pub(crate) ncounters: u32,
    pub(crate) count: u32,
    pub(crate) syncs: u64,
    pub(crate) kperfmon_ids: u64,
}

// SAFETY: `#[repr(C)]`; every field is FromBytes.
unsafe impl kernel::transmute::FromBytes for DrmV3dCopyPerformanceQuery {}

const _: () = assert!(core::mem::size_of::<DrmV3dCopyPerformanceQuery>() == 56);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, base) == 0);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, do_64bit) == 16);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, offset) == 20);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, stride) == 24);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, nperfmons) == 28);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, ncounters) == 32);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, count) == 36);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, syncs) == 40);
const _: () = assert!(core::mem::offset_of!(DrmV3dCopyPerformanceQuery, kperfmon_ids) == 48);

// ---------------------------------------------------------------------------
// No sanity bound for SUBMIT_CPU: neither a MULTI_SYNC `in_sync_count`, nor a
// CPU query's `count`, nor a performance query's `nperfmons`. Upstream bounds
// none of them (`v3d_submit.c:218-236`; the query arrays are `kvmalloc_objs`
// by the user count at :750, :808, :864, :990, :1030; `nperfmons` at
// :900-902), and a Vulkan client may exceed any fixed limit.
// ---------------------------------------------------------------------------

/// Map a `drm_v3d_extension.id` to the CPU-job type it decodes to. Returns
/// `None` for MULTI_SYNC (0x01) or unknown IDs, which the caller handles. Mirrors the switch at v3d_submit.c:1027-1056.
pub(crate) const fn cpu_job_type_from_ext_id(
    id: u32,
) -> Option<crate::mirror::cpu_job::CpuJobType> {
    // Use `if` because match with non-const-comparable patterns is not const
    // in stable Rust for repr(u32) enums via associated consts.
    if id == DRM_V3D_EXT_ID_CPU_INDIRECT_CSD {
        Some(crate::mirror::cpu_job::CpuJobType::IndirectCsd)
    } else if id == DRM_V3D_EXT_ID_CPU_TIMESTAMP_QUERY {
        Some(crate::mirror::cpu_job::CpuJobType::TimestampQuery)
    } else if id == DRM_V3D_EXT_ID_CPU_RESET_TIMESTAMP_QUERY {
        Some(crate::mirror::cpu_job::CpuJobType::ResetTimestampQuery)
    } else if id == DRM_V3D_EXT_ID_CPU_COPY_TIMESTAMP_QUERY {
        Some(crate::mirror::cpu_job::CpuJobType::CopyTimestampQuery)
    } else if id == DRM_V3D_EXT_ID_CPU_RESET_PERFORMANCE_QUERY {
        Some(crate::mirror::cpu_job::CpuJobType::ResetPerformanceQuery)
    } else if id == DRM_V3D_EXT_ID_CPU_COPY_PERFORMANCE_QUERY {
        Some(crate::mirror::cpu_job::CpuJobType::CopyPerformanceQuery)
    } else {
        None
    }
}
