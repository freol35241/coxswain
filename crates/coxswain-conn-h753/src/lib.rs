//! Board support shared by the bring-up binaries in src/bin.
#![no_std]

/// Core clock the configuration below produces, for converting DWT cycle
/// counts to time.
pub const SYSCLK_HZ: u32 = 400_000_000;

/// 400 MHz from the internal oscillator: HSI 64 MHz / 4 * 50 = 800 MHz VCO,
/// /2 for the core. HSI rather than HSE because the NUCLEO's 8 MHz HSE is the
/// ST-LINK's MCO output, which depends on solder-bridge settings; the board
/// spec is an output (D-016), so the first rung takes no dependency on them.
/// 400 MHz needs VOS1 only; 480 MHz needs VOS0 and revision V silicon.
pub fn clocks() -> embassy_stm32::Config {
    use embassy_stm32::rcc::*;

    let mut config = embassy_stm32::Config::default();
    config.rcc.hsi = Some(HSIPrescaler::DIV1);
    config.rcc.csi = true;
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL50,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV8),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale1;
    config
}
