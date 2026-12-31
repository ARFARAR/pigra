// SPDX-License-Identifier: GPL-2.0
//! `crates/pigra-hdmi`, included by `#[path]`; `mirror.rs` says why it has its
//! own file.
// `unused_imports`: the crate root's `pub use` re-exports that this consumer does not name.
// `unreachable_pub`: the mirror's `pub` API is crate-internal here.
#![allow(dead_code, unused_attributes, unused_imports, unreachable_pub)]
#[path = "../../crates/pigra-hdmi/src/lib.rs"]
pub(crate) mod inner;
pub(crate) use inner::*;
