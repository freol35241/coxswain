//! Bring-up rung 3: manifest bank selection from flash (D-013, D-017).
//! Reads banks A and B in flash bank 2, boots from A if it verifies, else
//! from B, else reports safe mode, then exits. Lines, for
//! coxswain-xprofile-check's bench test:
//!
//! ```text
//! KEY test|build               which public key the firmware carries
//! REJECTED A <reason>          only when booting from the fallback
//! BOOT bank=<A|B> hash=<hex> vessel=<id> revision=<n>
//! BOOT safe-mode a=<reason> b=<reason>
//! TIMING select <cycles> cycles (<us> us)
//! DONE
//! ```
//!
//! Safe mode here is only reported: nothing on the H7 runs the supervisor
//! yet. Once it does, safe mode means it runs but never grants the conn to
//! autonomy (D-013).
#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use cortex_m_rt::entry;
use cortex_m_semihosting::debug;
use defmt::println;
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::boot::{self, MANIFEST_PUBKEY_IS_TEST, reason};
use coxswain_conn_h753::{SYSCLK_HZ, clocks};
use coxswain_manifest::{Bank, CompiledManifest, Selection};

/// Lowercase hex of a 32-byte hash.
fn hex(bytes: &[u8; 32]) -> [u8; 64] {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    let mut out = [0u8; 64];
    for (pair, byte) in out.chunks_exact_mut(2).zip(bytes) {
        pair[0] = DIGITS[usize::from(byte >> 4)];
        pair[1] = DIGITS[usize::from(byte & 0x0f)];
    }
    out
}

#[entry]
fn main() -> ! {
    let _p = embassy_stm32::init(clocks());

    let mut cp = cortex_m::Peripherals::take().unwrap();
    cp.SCB.enable_icache();
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    println!(
        "KEY {=str}",
        if MANIFEST_PUBKEY_IS_TEST {
            "test"
        } else {
            "build"
        }
    );

    // The slot lives in a static, not on the stack; see boot::select.
    let manifest = cortex_m::singleton!(: Option<CompiledManifest> = None).unwrap();

    let start = DWT::cycle_count();
    let selection = boot::select(manifest);
    let cycles = DWT::cycle_count().wrapping_sub(start);

    match (selection, manifest.as_ref()) {
        (
            Selection::Active {
                bank,
                hash,
                a_rejected,
            },
            Some(manifest),
        ) => {
            if let Some(e) = a_rejected {
                println!("REJECTED A {=str}", reason(e));
            }
            let hash = hex(&hash);
            println!(
                "BOOT bank={=str} hash={=str} vessel={=str} revision={=u32}",
                match bank {
                    Bank::A => "A",
                    Bank::B => "B",
                },
                // The digits are ASCII by construction.
                core::str::from_utf8(&hash).unwrap(),
                manifest.vessel_id.as_str(),
                manifest.revision,
            );
        }
        (Selection::SafeMode { a, b }, _) => {
            println!("BOOT safe-mode a={=str} b={=str}", reason(a), reason(b));
        }
        (Selection::Active { .. }, None) => {
            unreachable!("select fills the manifest whenever a bank is active")
        }
    }
    println!(
        "TIMING select {=u32} cycles ({=u64} us)",
        cycles,
        u64::from(cycles) * 1_000_000 / u64::from(SYSCLK_HZ),
    );
    println!("DONE");

    debug::exit(debug::EXIT_SUCCESS);
    loop {
        cortex_m::asm::wfi();
    }
}
