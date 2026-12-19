//! Bring-up rung 4: the independent watchdog and the reset cause.
//!
//! After any reset other than the watchdog's: arms IWDG1, feeds it every
//! 100 ms for three timeouts (feeding holds it off), then stops feeding.
//! The watchdog resets the chip; on that boot the reset cause is the
//! watchdog's, and the firmware reports it and exits. Lines, for
//! coxswain-xprofile-check's bench test:
//!
//! ```text
//! RESET cause=<name>       every boot
//! ARMED timeout_ms=<n>
//! FED <n> times
//! STALL                    stops feeding; the watchdog fires
//! DONE                     only after a watchdog reset
//! ```
#![no_std]
#![no_main]

use cortex_m_rt::entry;
use cortex_m_semihosting::debug;
use defmt::println;
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::reset::{self, Cause};
use coxswain_conn_h753::{SYSCLK_HZ, clocks, watchdog};

/// The control tick.
const TICK_CYCLES: u32 = SYSCLK_HZ / 10;
/// Feed for three timeouts' worth of ticks.
const FEEDS: u32 = 3 * watchdog::DEFAULT_TIMEOUT_MS / 100;

#[entry]
fn main() -> ! {
    // Before anything else, so nothing can reset in between unnoticed.
    let cause = reset::take_cause();
    let p = embassy_stm32::init(clocks());
    // After the watchdog's reset the probe has to find the RTT block again;
    // without this the second boot's lines go out before it does.
    coxswain_conn_h753::rtt::wait_for_host();
    println!("RESET cause={=str}", cause.name());

    if cause == Cause::IndependentWatchdog {
        println!("DONE");
        debug::exit(debug::EXIT_SUCCESS);
        loop {
            cortex_m::asm::wfi();
        }
    }

    let mut wdg = watchdog::start(p.IWDG1, watchdog::DEFAULT_TIMEOUT_MS);
    println!("ARMED timeout_ms={=u32}", watchdog::DEFAULT_TIMEOUT_MS);
    for _ in 0..FEEDS {
        cortex_m::asm::delay(TICK_CYCLES);
        wdg.pet();
    }
    println!("FED {=u32} times", FEEDS);

    println!("STALL");
    loop {
        cortex_m::asm::nop();
    }
}
