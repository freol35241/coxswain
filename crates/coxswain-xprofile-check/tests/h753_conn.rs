//! The conn node's boot modes on the real NUCLEO-H753ZI (D-013, TASKS
//! Phase 8).
//!
//! crates/coxswain-conn-h753's `conn`, built with its bench hooks: it stalls
//! at tick 15, so the watchdog resets it, and exits at tick 25 on the boot
//! after. `probe-rs run --no-catch-reset` captures both boots. Two runs:
//!
//! - A manifest whose `conn_grant_default` gives autonomy the conn at boot,
//!   with a 300 ms watchdog. The first boot is normal: the 300 ms timeout,
//!   autonomy holding the conn. After the watchdog reset it is safe mode:
//!   same manifest, conn unheld.
//! - No manifest. Both boots are safe mode with the firmware's default
//!   timeout and no supervisor; the default watchdog fires as the
//!   manifest's does.
//!
//! No sensors are attached, so the estimator reports a fault and the
//! supervisor a degraded position: the expected state of a node with no
//! inputs.
//!
//! Opt-in (`COXSWAIN_H753_PROBE=1`) like the other board tests: it rewrites
//! the board's program flash and both manifest banks.

use std::path::Path;

mod common;
use common::{
    BANK_A, BANK_B, Content, EXAMPLE, blob, build_h753_bench_bin, require_h753, run_on_h753_with,
    scratch_dir, write_bank,
};

/// The example vessel, but autonomy holds the conn from boot, so safe mode
/// has something to take away, and a watchdog timeout unlike the default,
/// to show it comes from the manifest.
fn autonomy_manifest() -> String {
    let anchors = [
        (
            "conn_grant_default      = \"none\"",
            "conn_grant_default      = \"autonomy\"",
        ),
        ("watchdog_ms    = 250", "watchdog_ms    = 300"),
    ];
    let mut source = EXAMPLE.to_string();
    for (from, to) in anchors {
        assert!(
            source.contains(from),
            "anchor not in example.toml: {from:?}"
        );
        source = source.replace(from, to);
    }
    source
}

/// The firmware's own lines, in order, without probe-rs's interleaved
/// warnings (such as its RTT re-attach after the reset).
fn firmware_lines(raw: &str) -> Vec<String> {
    const PREFIXES: [&str; 7] = [
        "RESET ",
        "MANIFEST ",
        "MODE ",
        "WATCHDOG ",
        "TICK ",
        "STALL",
        "DONE",
    ];
    raw.lines()
        .map(str::trim)
        .filter(|l| PREFIXES.iter().any(|p| l.starts_with(p)))
        .map(String::from)
        .collect()
}

fn run(elf: &Path, dir: &Path, a: &Content, b: &Content) -> Vec<String> {
    write_bank(dir, "bank_a.bin", BANK_A, a);
    write_bank(dir, "bank_b.bin", BANK_B, b);
    let (status, raw) = run_on_h753_with(elf, &["--no-catch-reset"]);
    assert!(
        status.success(),
        "conn exited with {status:?} (the bench build exits only on the boot after a \
         watchdog reset); raw output:\n{raw}"
    );
    let lines = firmware_lines(&raw);
    assert_eq!(
        lines.first().map(String::as_str),
        Some("RESET cause=software"),
        "the first boot must follow the probe's reset; a stale watchdog flag would skip \
         the normal boot. raw output:\n{raw}"
    );
    lines
}

#[test]
fn conn_boot_modes_on_nucleo_h753() {
    let Some(()) = require_h753("h753_conn") else {
        return;
    };
    let elf = build_h753_bench_bin(
        "conn",
        &[
            ("COXSWAIN_CONN_STALL_AT_TICK", "15"),
            ("COXSWAIN_CONN_EXIT_AFTER_TICKS", "25"),
        ],
    );
    let dir = scratch_dir("h753-conn");

    let source = autonomy_manifest();
    let a = blob(&source);
    let hash: String = coxswain_manifest::manifest_hash(&a)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    let manifest_line = format!("MANIFEST bank=A hash={hash} vessel=example-vessel-01 revision=7");
    let no_inputs = "arming=disarmed level=fault failsafe=position-degraded";

    let lines = run(&elf, &dir, &Content::Blob(a), &Content::Erased);
    assert_eq!(
        lines,
        [
            "RESET cause=software".to_string(),
            manifest_line.clone(),
            "MODE normal".into(),
            "WATCHDOG timeout_ms=300".into(),
            format!("TICK 10 conn=held:0 {no_inputs}"),
            "STALL".into(),
            "RESET cause=iwdg".into(),
            manifest_line,
            "MODE safe reason=watchdog-reset".into(),
            "WATCHDOG timeout_ms=300".into(),
            format!("TICK 10 conn=unheld:0 {no_inputs}"),
            format!("TICK 20 conn=unheld:0 {no_inputs}"),
            "DONE".into(),
        ],
        "manifest run"
    );
    eprintln!("h753_conn: ok: normal boot, then safe mode after the watchdog reset");

    let lines = run(&elf, &dir, &Content::Erased, &Content::Erased);
    assert_eq!(
        lines,
        [
            "RESET cause=software",
            "MANIFEST none a=bad-magic b=bad-magic",
            "MODE safe reason=no-manifest",
            "WATCHDOG timeout_ms=500",
            "TICK 10 supervisor=none",
            "STALL",
            "RESET cause=iwdg",
            "MANIFEST none a=bad-magic b=bad-magic",
            "MODE safe reason=no-manifest",
            "WATCHDOG timeout_ms=500",
            "TICK 10 supervisor=none",
            "TICK 20 supervisor=none",
            "DONE",
        ],
        "no-manifest run"
    );
    eprintln!("h753_conn: ok: no manifest, safe mode on both boots");

    let _ = std::fs::remove_dir_all(&dir);
}
