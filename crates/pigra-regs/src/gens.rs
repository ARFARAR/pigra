// SPDX-License-Identifier: GPL-2.0-only
//! V3D hardware generations carried by `compatible` strings in the device tree.
//! Mirrors `enum v3d_gen` in v3d_drv.h.
/// V3D generation 3.3, encoded as major*10+minor = 33.
pub const V3D_GEN_33: u32 = 33;
/// V3D generation 4.1, encoded as major*10+minor = 41.
pub const V3D_GEN_41: u32 = 41;
/// V3D generation 4.2, encoded as major*10+minor = 42.
pub const V3D_GEN_42: u32 = 42;
/// V3D generation 7.1, encoded as major*10+minor = 71. Pi 5 / BCM2712.
pub const V3D_GEN_71: u32 = 71;
