//! Bring-up rung 1: clocks, executor, time driver, GPIO, and defmt over RTT,
//! before anything links the core crates. LD1 (green, PB0) blinks at 1 Hz and
//! each blink logs a line. Run with `cargo run --release --bin hello`.
#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

use coxswain_conn_h753::clocks;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(clocks());
    info!("coxswain-conn-h753 hello, sysclk 400 MHz");

    let mut green = Output::new(p.PB0, Level::Low, Speed::Low);

    let mut n: u32 = 0;
    loop {
        green.set_high();
        Timer::after_millis(500).await;
        green.set_low();
        Timer::after_millis(500).await;
        n = n.wrapping_add(1);
        info!("tick {}", n);
    }
}
