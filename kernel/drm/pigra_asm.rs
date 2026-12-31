// SPDX-License-Identifier: GPL-2.0
//! `crates/pigra-asm/src/bank.rs`, included by `#[path]`: the `MmioBank`
//! traits alone, without that crate's AArch64 assembly helpers.
// `unused_imports`: re-exports below that this module's code does not name.
// `unreachable_pub`: the traits' `pub` items are crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-asm/src/bank.rs"]
pub(crate) mod bank;
pub(crate) use bank::{MmioBank, MmioBankRead, MmioBankWrite};
