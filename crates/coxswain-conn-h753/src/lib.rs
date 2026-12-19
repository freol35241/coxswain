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

/// Why the chip last reset, from RCC_RSR (RM0433 8.7.36).
pub mod reset {
    use embassy_stm32::pac::RCC;

    #[derive(Copy, Clone, Debug, PartialEq, Eq, defmt::Format)]
    pub enum Cause {
        /// IWDG1 expired: the firmware stopped feeding it. Boots into safe
        /// mode once there are outputs to make safe (TASKS Phase 8, D-027).
        IndependentWatchdog,
        WindowWatchdog,
        /// An illegal Stop or Standby entry.
        LowPower,
        /// SYSRESETREQ: a debug probe's reset, or the firmware's own.
        Software,
        PowerOn,
        Brownout,
        /// NRST pulled low from outside, such as the NUCLEO's reset button.
        Pin,
        /// No flag set: the flags were cleared and nothing reset since.
        Unknown,
    }

    impl Cause {
        /// A short, stable name for logs and the bench test.
        pub fn name(self) -> &'static str {
            match self {
                Self::IndependentWatchdog => "iwdg",
                Self::WindowWatchdog => "wwdg",
                Self::LowPower => "low-power",
                Self::Software => "software",
                Self::PowerOn => "power-on",
                Self::Brownout => "brownout",
                Self::Pin => "pin",
                Self::Unknown => "unknown",
            }
        }
    }

    /// Reads the reset cause and clears the flags, so the next boot sees only
    /// its own reset. Call once, early in boot.
    ///
    /// The flags accumulate until cleared, and several are set together:
    /// every internal reset also drives NRST, setting the pin flag, and a
    /// power-on sets the brownout flag too. So the most specific cause wins.
    pub fn take_cause() -> Cause {
        let rsr = RCC.rsr().read();
        let cause = if rsr.iwdg1rstf() {
            Cause::IndependentWatchdog
        } else if rsr.wwdg1rstf() {
            Cause::WindowWatchdog
        } else if rsr.lpwrrstf() {
            Cause::LowPower
        } else if rsr.sftrstf() {
            Cause::Software
        } else if rsr.porrstf() {
            Cause::PowerOn
        } else if rsr.borrstf() {
            Cause::Brownout
        } else if rsr.pinrstf() {
            Cause::Pin
        } else {
            Cause::Unknown
        };
        RCC.rsr().modify(|w| w.set_rmvf(true));
        cause
    }
}

/// The independent watchdog (IWDG1), clocked from the LSI and so
/// independent of the main clock tree.
pub mod watchdog {
    use embassy_stm32::Peri;
    use embassy_stm32::peripherals::IWDG1;
    use embassy_stm32::wdg::IndependentWatchdog;

    /// Five 100 ms control ticks. Short enough that a hung loop is reset
    /// well within a second; long enough not to trip on boot work such as
    /// manifest selection (~9 ms). A first choice, cheap to change.
    pub const TIMEOUT_US: u32 = 500_000;

    /// Starts IWDG1. Once started it cannot be stopped short of a reset;
    /// call `pet` at least every `TIMEOUT_US`. It keeps counting while a
    /// debugger halts the core, so halting on the bench resets the board.
    pub fn start(iwdg: Peri<'static, IWDG1>) -> IndependentWatchdog<'static, IWDG1> {
        let mut wdg = IndependentWatchdog::new(iwdg, TIMEOUT_US);
        wdg.unleash();
        wdg
    }
}

/// The defmt RTT channel the probe reads.
pub mod rtt {
    /// Spins until a host has attached to RTT, so no tick line is lost.
    ///
    /// defmt-rtt starts its up channel in non-blocking mode, dropping writes
    /// that do not fit its buffer, and `probe-rs run` only finds the control
    /// block after the firmware is already running: a ~1 KB tick line every
    /// ~1 ms overflows the buffer before the host attaches, and the first few
    /// ticks vanish (3 to 9 on the bench). The same after a reset with the
    /// probe attached: probe-rs re-attaches only once the new boot has set the
    /// control block up again. On attaching, probe-rs switches the
    /// channel to block-if-full, the same flag defmt-rtt reads as "host
    /// connected"; from then on writes wait for the host instead of dropping.
    /// The flags word sits at a fixed offset in the SEGGER RTT control block:
    /// 16-byte id, max_up and max_down (u32 each), then up channel 0's name,
    /// buffer, size, write and read (u32 each) before its flags.
    pub fn wait_for_host() {
        const UP0_FLAGS_OFFSET: usize = 16 + 4 + 4 + 5 * 4;
        const MODE_MASK: u32 = 0b11;
        const MODE_BLOCK_IF_FULL: u32 = 2;

        unsafe extern "C" {
            static _SEGGER_RTT: u8;
        }
        let flags = (&raw const _SEGGER_RTT)
            .wrapping_add(UP0_FLAGS_OFFSET)
            .cast::<u32>();
        // SAFETY: defmt-rtt defines _SEGGER_RTT with the layout above, and the
        // flags word is an aligned u32 the probe writes over the debug port.
        while unsafe { flags.read_volatile() } & MODE_MASK != MODE_BLOCK_IF_FULL {}
    }
}
