//! Manifest bank selection on the real NUCLEO-H753ZI (D-013, D-017).
//!
//! Each case writes a blob, a damaged blob, or erased flash to manifest
//! banks A and B with `probe-rs download`, then flashes and runs
//! crates/coxswain-conn-h753's boot_check and reads back which bank it
//! booted from, or that it fell to safe mode, and why. The host-side
//! selection logic has its own tests (coxswain-manifest/tests/bank_select.rs);
//! this one proves the firmware reads the right flash with the right key.
//!
//! Opt-in (`COXSWAIN_H753_PROBE=1`) like the xprofile board test: it
//! rewrites the board's program flash and both manifest banks.

use std::path::Path;

mod common;
use common::{
    BANK_A, BANK_B, Content, EXAMPLE, RUDDERBOAT, blob, build_h753_bin, require_h753, run_on_h753,
    scratch_dir, write_bank,
};

fn bad_crc(mut blob: Vec<u8>) -> Content {
    blob[20] ^= 0x01;
    Content::Blob(blob)
}

fn bad_signature(mut blob: Vec<u8>) -> Content {
    *blob.last_mut().unwrap() ^= 0x01;
    Content::Blob(blob)
}

/// The firmware's one-line verdict: the `BOOT` line and any `REJECTED A`.
#[derive(Debug, PartialEq)]
struct Verdict {
    boot: String,
    rejected_a: Option<String>,
}

fn run_case(elf: &Path, dir: &Path, a: &Content, b: &Content) -> Verdict {
    write_bank(dir, "bank_a.bin", BANK_A, a);
    write_bank(dir, "bank_b.bin", BANK_B, b);
    let (status, raw) = run_on_h753(elf);
    assert!(
        status.success(),
        "boot_check exited with {status:?}; raw output:\n{raw}"
    );
    assert!(
        raw.lines().any(|l| l.trim_end().ends_with("KEY test")),
        "firmware not built with the test key; raw output:\n{raw}"
    );
    let field = |prefix: &str| {
        raw.lines().find_map(|l| {
            l.find(prefix)
                .map(|at| l[at + prefix.len()..].trim().to_string())
        })
    };
    Verdict {
        boot: field("BOOT ").unwrap_or_else(|| panic!("no BOOT line; raw output:\n{raw}")),
        rejected_a: field("REJECTED A "),
    }
}

fn boot_line(bank: &str, blob: &[u8], source: &str) -> String {
    let manifest = coxswain_manifest::compile(source).unwrap();
    let hash: String = coxswain_manifest::manifest_hash(blob)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    format!(
        "bank={bank} hash={hash} vessel={} revision={}",
        manifest.vessel_id.as_str(),
        manifest.revision
    )
}

/// One test, not one per case: the cases share one board and must not run
/// in parallel.
#[test]
fn manifest_bank_selection_on_nucleo_h753() {
    let Some(()) = require_h753("h753_boot") else {
        return;
    };
    let elf = build_h753_bin("boot_check");
    let dir = scratch_dir("h753-boot");

    let example = blob(EXAMPLE);
    let rudderboat = blob(RUDDERBOAT);
    let valid_b = Content::Blob(rudderboat.clone());

    let cases: [(&str, Content, Content, Verdict); 5] = [
        (
            "both valid: A wins",
            Content::Blob(example.clone()),
            valid_b.clone(),
            Verdict {
                boot: boot_line("A", &example, EXAMPLE),
                rejected_a: None,
            },
        ),
        (
            "A erased: B",
            Content::Erased,
            valid_b.clone(),
            Verdict {
                boot: boot_line("B", &rudderboat, RUDDERBOAT),
                rejected_a: Some("bad-magic".into()),
            },
        ),
        (
            "A bad CRC: B",
            bad_crc(example.clone()),
            valid_b.clone(),
            Verdict {
                boot: boot_line("B", &rudderboat, RUDDERBOAT),
                rejected_a: Some("bad-crc".into()),
            },
        ),
        (
            "A bad signature: B, as for a bad CRC (D-017)",
            bad_signature(example.clone()),
            valid_b.clone(),
            Verdict {
                boot: boot_line("B", &rudderboat, RUDDERBOAT),
                rejected_a: Some("bad-signature".into()),
            },
        ),
        (
            "neither verifies: safe mode",
            Content::Erased,
            bad_crc(rudderboat.clone()),
            Verdict {
                boot: "safe-mode a=bad-magic b=bad-crc".into(),
                rejected_a: None,
            },
        ),
    ];

    for (name, a, b, expected) in &cases {
        let got = run_case(&elf, &dir, a, b);
        assert_eq!(&got, expected, "case: {name}");
        eprintln!("h753_boot: ok: {name}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
