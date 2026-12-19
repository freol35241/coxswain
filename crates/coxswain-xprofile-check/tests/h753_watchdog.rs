//! The independent watchdog and the reset cause on the real NUCLEO-H753ZI.
//!
//! Runs crates/coxswain-conn-h753's watchdog_check, which arms IWDG1, feeds
//! it for three timeouts, then stops. The watchdog resets the chip, and the
//! next boot must report the watchdog as the reset cause. `probe-rs run
//! --no-catch-reset` lets the reset happen under the probe instead of
//! stopping at it, so both boots land in one captured output.
//!
//! Opt-in (`COXSWAIN_H753_PROBE=1`) like the other board tests: it reflashes
//! the board.

mod common;
use common::{build_h753_bin, require_h753, run_on_h753_with};

#[test]
fn watchdog_resets_a_stalled_loop_on_nucleo_h753() {
    let Some(()) = require_h753("h753_watchdog") else {
        return;
    };
    let elf = build_h753_bin("watchdog_check");
    let (status, raw) = run_on_h753_with(&elf, &["--no-catch-reset"]);
    assert!(
        status.success(),
        "watchdog_check exited with {status:?} (it exits only after a watchdog reset); raw \
         output:\n{raw}"
    );

    // The firmware's own lines, in order, without probe-rs's interleaved
    // warnings (such as its RTT re-attach after the reset).
    let lines: Vec<&str> = raw
        .lines()
        .map(str::trim)
        .filter(|l| {
            ["RESET ", "ARMED ", "FED ", "STALL", "DONE"]
                .iter()
                .any(|p| l.starts_with(p))
        })
        .collect();
    let first_boot = lines.first().copied().unwrap_or_default();
    assert!(
        first_boot.starts_with("RESET cause=") && first_boot != "RESET cause=iwdg",
        "the first boot already saw a watchdog reset, so a stale reset flag would make this \
         pass without the watchdog firing; raw output:\n{raw}"
    );
    assert_eq!(
        lines[1..],
        [
            "ARMED timeout_us=500000",
            "FED 15 times",
            "STALL",
            "RESET cause=iwdg",
            "DONE",
        ],
        "raw output:\n{raw}"
    );
}
