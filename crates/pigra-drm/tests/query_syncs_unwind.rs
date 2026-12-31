// SPDX-License-Identifier: GPL-2.0-only
//! A SUBMIT_CPU query extension that fails to parse gives back every syncobj
//! reference and array it took, once, whatever index fails (the promise 7.4.0
//! made upstream: v3d_submit.c:752, :772, v3d_sched.c:98-134).
//!
//! The parser lives in `kernel/v3d/drm.rs`, which cargo never compiles. This
//! test takes the parser's own items out of that file and compiles them with
//! `query_syncs/harness.rs`: stub kernel types that count references and
//! allocations and fail on demand.

use std::path::{Path, PathBuf};
use std::process::Command;

/// First line of each item the harness needs; an item ends at the first line
/// that is a lone `}`.
const ITEMS: [&str; 6] = [
    "struct OutSyncGuard {",
    "impl OutSyncGuard {",
    "impl Drop for OutSyncGuard {",
    "fn read_user_u32_array(",
    "fn resolve_syncs_array(",
    "fn read_kperfmon_ids(",
];

fn item<'a>(source: &'a str, head: &str) -> &'a str {
    let start = source
        .find(&format!("\n{head}"))
        .unwrap_or_else(|| panic!("kernel/v3d/drm.rs has no `{head}`"));
    let end = source[start..].find("\n}\n").expect("item end") + start;
    &source[start..end + "\n}\n".len()]
}

fn run(command: &mut Command) {
    let out = command.output().expect("spawn");
    assert!(
        out.status.success(),
        "{command:?}\n{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}

#[test]
fn failed_query_parse_puts_each_reference_once() {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    let source = std::fs::read_to_string(here.join("../../kernel/v3d/drm.rs")).expect("drm.rs");
    let items: String = ITEMS.iter().map(|head| item(&source, head)).collect();

    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let extracted = dir.join("query_syncs_items.rs");
    std::fs::write(&extracted, items).expect("write the items");
    let harness = dir.join("query_syncs_harness");

    // Edition 2021 and no overflow wrap, as Kbuild compiles the file.
    run(Command::new("rustc")
        .args(["--edition=2021", "-Coverflow-checks=on", "-Adead_code"])
        .env("QUERY_SYNCS_ITEMS", &extracted)
        .arg(here.join("tests/query_syncs/harness.rs"))
        .arg("-o")
        .arg(&harness));
    run(&mut Command::new(&harness));
}
