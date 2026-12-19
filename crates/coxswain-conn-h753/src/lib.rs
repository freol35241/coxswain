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

/// Boot-time manifest bank selection (D-013, D-017) over the H7's flash.
pub mod boot {
    use coxswain_manifest::{CompiledManifest, ReadError, Selection};

    include!(concat!(env!("OUT_DIR"), "/manifest_pubkey.rs"));

    /// Manifest bank A: the first 128 KiB sector of flash bank 2, which
    /// memory.x leaves out of the program's FLASH region. One sector per
    /// bank, so either can be erased and rewritten without touching the
    /// other.
    pub const BANK_A: usize = 0x0810_0000;
    /// Manifest bank B: the second sector of flash bank 2.
    pub const BANK_B: usize = 0x0812_0000;
    /// One H7 flash sector.
    pub const BANK_LEN: usize = 128 * 1024;

    /// Reads both banks in place and picks one (see
    /// `coxswain_manifest::select`), decoding into `manifest`. Pass a slot
    /// in a static: the manifest is ~16 KiB and the decode alone needs
    /// tens of KiB of stack.
    pub fn select(manifest: &mut Option<CompiledManifest>) -> Selection {
        // SAFETY: both ranges are internal flash, always mapped and readable
        // on the STM32H753; nothing in this firmware writes flash, so the
        // bytes cannot change while borrowed.
        let (a, b) = unsafe {
            (
                core::slice::from_raw_parts(BANK_A as *const u8, BANK_LEN),
                core::slice::from_raw_parts(BANK_B as *const u8, BANK_LEN),
            )
        };
        coxswain_manifest::select(a, b, &MANIFEST_PUBKEY, manifest)
    }

    /// A short, stable name for each rejection, for logs and the bench test.
    pub fn reason(e: ReadError) -> &'static str {
        match e {
            ReadError::Truncated => "truncated",
            ReadError::BadMagic => "bad-magic",
            ReadError::BadVersion(_) => "bad-version",
            ReadError::BadCrc => "bad-crc",
            ReadError::BadSignature => "bad-signature",
            ReadError::Decode => "decode",
        }
    }
}
