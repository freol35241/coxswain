//! Bring-up rung 2: the coxswain-xprofile-scenario run on the real H7, the
//! bench half of the Phase 8 milestone "same scenario on host and on the H7,
//! byte-identical supervisor decisions". Prints the same `TICK <index> <hex
//! u64 fields...>` lines and final `DONE` as the QEMU harness, over defmt
//! instead of semihosting, so coxswain-xprofile-check's parser reads both.
//!
//! Also measures each tick's compute with the DWT cycle counter, excluding
//! the line printing, and reports the worst and mean against the 100 ms
//! control tick: the first number the bench has on whether the H7 carries
//! the loop and with how much headroom.
#![no_std]
#![no_main]

use core::fmt::Write as _;

use cortex_m::peripheral::DWT;
use cortex_m_rt::entry;
use cortex_m_semihosting::debug;
use defmt::println;
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::{SYSCLK_HZ, clocks};
use coxswain_xprofile_scenario::{FIELDS_PER_RECORD, NUM_TICKS, run};

// 16 hex chars + 1 space per field, plus the "TICK <index> " prefix and
// slack; NUM_TICKS never exceeds 4 digits.
const LINE_CAP: usize = FIELDS_PER_RECORD * 17 + 32;

/// The control tick (coxswain-hosted's 100 ms period), in core cycles.
const TICK_BUDGET_CYCLES: u64 = SYSCLK_HZ as u64 / 10;

struct LineBuf {
    buf: [u8; LINE_CAP],
    len: usize,
}

impl LineBuf {
    const fn new() -> Self {
        Self {
            buf: [0; LINE_CAP],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("<non-utf8>")
    }
}

impl core::fmt::Write for LineBuf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let end = self.len + bytes.len();
        if end > self.buf.len() {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
        Ok(())
    }
}

#[entry]
fn main() -> ! {
    let _p = embassy_stm32::init(clocks());

    let mut cp = cortex_m::Peripherals::take().unwrap();
    // I-cache only: code fetch from flash is the bottleneck it removes, and
    // flash is never written at runtime. Data lives in DTCM (memory.x),
    // which the D-cache does not cover.
    cp.SCB.enable_icache();
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    coxswain_conn_h753::rtt::wait_for_host();
    println!("SCENARIO start, {=u32} ticks", NUM_TICKS as u32);

    let mut line = LineBuf::new();
    let mut worst: u32 = 0;
    let mut total: u64 = 0;
    let mut mark = DWT::cycle_count();

    run(|i, record| {
        // Wrapping subtraction: the 32-bit counter wraps every ~10.7 s at
        // 400 MHz, far longer than any one tick.
        let cycles = DWT::cycle_count().wrapping_sub(mark);
        worst = worst.max(cycles);
        total += u64::from(cycles);

        line.len = 0;
        write!(line, "TICK {i}").unwrap();
        record.for_each_field(|bits| {
            write!(line, " {bits:016x}").unwrap();
        });
        println!("{=str}", line.as_str());

        mark = DWT::cycle_count();
    });

    let mean = total / NUM_TICKS as u64;
    println!(
        "TIMING worst {=u32} cycles ({=u64} us), mean {=u64} cycles, budget {=u64} cycles per tick",
        worst,
        u64::from(worst) * 1_000_000 / u64::from(SYSCLK_HZ),
        mean,
        TICK_BUDGET_CYCLES,
    );
    println!("DONE");

    debug::exit(debug::EXIT_SUCCESS);
    loop {
        cortex_m::asm::wfi();
    }
}
