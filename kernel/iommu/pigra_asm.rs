// SPDX-License-Identifier: GPL-2.0
//! Bridge to `crates/pigra-asm/src/bank.rs` via `#[path]`-include — exposes
//! the `MmioBank` trait alone, without the AArch64 asm helpers.
// `unreachable_pub`: the trait's `pub` items are crate-internal here.
#![allow(dead_code, unused_attributes, unreachable_pub)]
#[path = "../../crates/pigra-asm/src/bank.rs"]
pub(crate) mod bank;
pub(crate) use bank::MmioBank;
