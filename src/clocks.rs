//! Clock configuration ([`ClockConfig`], applied by [`crate::init`]) and the frequencies it gives.
//!
//! The default leaves the boot state: main clock = FRO 12 MHz, AHB divider 1. For the Waveshare USB-CAN-FD-B
//! (12 MHz crystal) at the LPC54616's maximum:
//!
//! ```rust,ignore
//! let mut config = lpc54616_hal::Config::default();
//! config.clocks = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
//! let p = lpc54616_hal::init(config);
//! ```
//!
//! What `init` does, in this order (the NXP SDK's sequence, as in Zephyr's `clock_init()` for this board):
//! 1. FRO 12 MHz on, main clock = FRO 12 MHz, so that everything below happens at 12 MHz or less.
//! 2. Core voltages (the undocumented POWER block, SDK `POWER_SetVoltageForFreq`) and flash wait states (SYSCON
//!    FLASHCFG) for the new system clock. Both are safe at 12 MHz whatever they are set to, so the same order works
//!    for raising and for lowering the clock. The flash prefetch (FLASHCFG.PREFEN, off at reset) is turned on: code
//!    runs from flash with up to 9 wait states, and the prefetch made a firmware's hot path about 12 % faster at
//!    180 MHz.
//! 3. Crystal oscillator on (if [`ClkIn`] is used), system PLL powered down, set up, powered up, locked. The PLL is
//!    left powered down when unused.
//! 4. AHB divider, then the main clock switched to its source.
//!
//! Peripheral clocks (CAN, USB, Flexcomm, ...) are left to their drivers.
//!
//! [`ClockConfig::validate`] is a `const fn`: check a configuration at compile time with
//! `const _: () = assert!(CLOCKS.validate().is_ok());`.

mod pll;

use core::sync::atomic::{AtomicU32, Ordering};

use crate::pac;
use crate::pac::power::vals::VoltageLevel;
use crate::pac::syscon::vals::{Flashtim, Mainclksela, Mainclkselb, Syspllclksel};

/// FRO 12 MHz output frequency.
pub const FRO_12M_HZ: u32 = 12_000_000;

/// Maximum system (AHB, CPU) clock of the LPC54616.
pub const MAX_SYSTEM_CLOCK_HZ: u32 = 180_000_000;

/// The external clock input `clk_in` (UM10912: "the internal clock that comes from the external crystal oscillator
/// through dedicated pins", XTALIN/XTALOUT).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClkIn {
    /// A crystal on XTALIN/XTALOUT, frequency in Hz (1 to 25 MHz).
    Crystal(u32),
    /// A clock signal driven into XTALIN, oscillator bypassed, frequency in Hz (up to 25 MHz).
    External(u32),
}

impl ClkIn {
    /// Frequency in Hz.
    pub const fn hz(&self) -> u32 {
        match *self {
            ClkIn::Crystal(hz) | ClkIn::External(hz) => hz,
        }
    }
}

/// System PLL input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PllSource {
    /// FRO 12 MHz (±1 %: not precise enough for USB high speed or CAN at high bit rates).
    Fro12M,
    /// The crystal oscillator or external clock.
    ClkIn(ClkIn),
}

impl PllSource {
    /// Frequency in Hz.
    pub const fn hz(&self) -> u32 {
        match self {
            PllSource::Fro12M => FRO_12M_HZ,
            PllSource::ClkIn(c) => c.hz(),
        }
    }
}

/// Main clock source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum MainClock {
    /// FRO 12 MHz (the boot state).
    Fro12M,
    /// The system PLL, from `source`, at exactly `hz`: `init` finds the dividers (the output must be reachable
    /// exactly, with erratum PLL.1's P = 4 avoided; see [`ClockConfig::validate`]).
    Pll {
        /// PLL input.
        source: PllSource,
        /// PLL output (= main clock) in Hz.
        hz: u32,
    },
}

/// Clock configuration, part of [`crate::Config`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct ClockConfig {
    /// Main clock source.
    pub main_clock: MainClock,
    /// System (AHB, CPU) clock = main clock / `ahb_div`, 1 to 256.
    pub ahb_div: u16,
}

impl Default for ClockConfig {
    fn default() -> Self {
        Self::fro_12m()
    }
}

/// What is wrong with a [`ClockConfig`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ClockError {
    /// `ahb_div` is not in 1..=256.
    AhbDivOutOfRange,
    /// A crystal outside 1 to 25 MHz, or an external clock above 25 MHz (or 0).
    ClkInOutOfRange,
    /// PLL input outside 32 kHz to 25 MHz.
    PllInputOutOfRange,
    /// No PLL dividers give exactly the requested frequency (CCO 275 to 550 MHz, reference 100 kHz to 20 MHz,
    /// post-divider P = 2 and 4 avoided for erratum PLL.1).
    PllNoExactSetting,
    /// The system clock would exceed [`MAX_SYSTEM_CLOCK_HZ`].
    SystemClockTooHigh,
}

/// The frequencies a valid [`ClockConfig`] gives, in Hz (0 = off).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Frequencies {
    /// Main clock.
    pub main_clk: u32,
    /// System (AHB, CPU) clock.
    pub ahb_clk: u32,
    /// System PLL output (0 when unused).
    pub sys_pll: u32,
    /// `clk_in` (0 when unused).
    pub clk_in: u32,
}

impl ClockConfig {
    /// Main clock = FRO 12 MHz, AHB divider 1: the boot state.
    pub const fn fro_12m() -> Self {
        Self {
            main_clock: MainClock::Fro12M,
            ahb_div: 1,
        }
    }

    /// Main clock = system clock = system PLL at `hz` from `source`.
    pub const fn pll(source: PllSource, hz: u32) -> Self {
        Self {
            main_clock: MainClock::Pll { source, hz },
            ahb_div: 1,
        }
    }

    /// Checks the configuration and returns the frequencies it gives.
    pub const fn validate(&self) -> Result<Frequencies, ClockError> {
        match self.plan() {
            Ok(plan) => Ok(plan.freqs),
            Err(e) => Err(e),
        }
    }

    const fn plan(&self) -> Result<Plan, ClockError> {
        if self.ahb_div < 1 || self.ahb_div > 256 {
            return Err(ClockError::AhbDivOutOfRange);
        }
        let (main_clk, sys_pll, clk_in, pll) = match self.main_clock {
            MainClock::Fro12M => (FRO_12M_HZ, 0, None, None),
            MainClock::Pll { source, hz } => {
                let clk_in = match source {
                    PllSource::Fro12M => None,
                    PllSource::ClkIn(c) => {
                        let ok = match c {
                            ClkIn::Crystal(hz) => hz >= 1_000_000 && hz <= 25_000_000,
                            ClkIn::External(hz) => hz > 0 && hz <= 25_000_000,
                        };
                        if !ok {
                            return Err(ClockError::ClkInOutOfRange);
                        }
                        Some(c)
                    }
                };
                let dividers = match pll::find(source.hz(), hz) {
                    Ok(d) => d,
                    Err(pll::PllError::InputOutOfRange) => return Err(ClockError::PllInputOutOfRange),
                    Err(pll::PllError::NoExactSetting) => return Err(ClockError::PllNoExactSetting),
                };
                (hz, hz, clk_in, Some((source, dividers.regs())))
            }
        };
        let ahb_clk = main_clk / self.ahb_div as u32;
        if ahb_clk > MAX_SYSTEM_CLOCK_HZ {
            return Err(ClockError::SystemClockTooHigh);
        }
        Ok(Plan {
            freqs: Frequencies {
                main_clk,
                ahb_clk,
                sys_pll,
                clk_in: match clk_in {
                    Some(c) => c.hz(),
                    None => 0,
                },
            },
            clk_in,
            pll,
        })
    }
}

/// A validated configuration: what to write.
struct Plan {
    freqs: Frequencies,
    clk_in: Option<ClkIn>,
    pll: Option<(PllSource, pll::PllRegs)>,
}

static MAIN_CLK_HZ: AtomicU32 = AtomicU32::new(FRO_12M_HZ);
static AHB_CLK_HZ: AtomicU32 = AtomicU32::new(FRO_12M_HZ);
static SYS_PLL_HZ: AtomicU32 = AtomicU32::new(0);
static CLK_IN_HZ: AtomicU32 = AtomicU32::new(0);

/// System (AHB) clock in Hz: the CPU, the AHB and synchronous APB peripherals (CTIMER0..2 among them).
pub fn ahb_clk() -> u32 {
    AHB_CLK_HZ.load(Ordering::Relaxed)
}

/// Main clock in Hz (before the AHB divider; the source of several peripheral clock muxes).
pub fn main_clk() -> u32 {
    MAIN_CLK_HZ.load(Ordering::Relaxed)
}

/// System PLL output in Hz, 0 when `init` left it off.
pub fn sys_pll_clk() -> u32 {
    SYS_PLL_HZ.load(Ordering::Relaxed)
}

/// `clk_in` (crystal oscillator or external clock) in Hz, 0 when `init` left it off.
pub fn clk_in() -> u32 {
    CLK_IN_HZ.load(Ordering::Relaxed)
}

/// All the frequencies `init` set up.
pub fn frequencies() -> Frequencies {
    Frequencies {
        main_clk: main_clk(),
        ahb_clk: ahb_clk(),
        sys_pll: sys_pll_clk(),
        clk_in: clk_in(),
    }
}

/// Applies `config` (see the module docs for the sequence). Panics if it is invalid.
pub(crate) fn init(config: &ClockConfig) {
    let plan = match config.plan() {
        Ok(plan) => plan,
        Err(e) => panic!("invalid clock config: {:?}", e),
    };
    let sys = pac::SYSCON;

    // 1. Run from FRO 12 MHz while changing things (A first: B = 0 selects A).
    sys.pdruncfgclr0().write(|w| w.set_pden_fro(true));
    sys.mainclksela().write(|w| w.set_sel(Mainclksela::Fro12Mhz));
    sys.mainclkselb().write(|w| w.set_sel(Mainclkselb::Mainclksela));

    // 2. Voltages and flash wait states for the new system clock, flash prefetch on.
    set_voltages(plan.freqs.ahb_clk);
    sys.flashcfg().modify(|w| {
        w.set_flashtim(flash_wait_states(plan.freqs.ahb_clk));
        w.set_prefen(true);
    });

    // 3. Clock sources. The PLL isn't in use now; power it down whatever comes next.
    sys.pdruncfgset0().write(|w| w.set_pden_sys_pll(true));
    if let Some(c) = plan.clk_in {
        enable_clk_in(c);
    }
    if let Some((source, regs)) = plan.pll {
        start_pll(source, regs);
    }

    // 4. Divider, then the main clock.
    sys.ahbclkdiv().write(|w| w.set_div((config.ahb_div - 1) as u8));
    if plan.pll.is_some() {
        sys.mainclkselb().write(|w| w.set_sel(Mainclkselb::SystemPllOutput));
    }

    MAIN_CLK_HZ.store(plan.freqs.main_clk, Ordering::Relaxed);
    AHB_CLK_HZ.store(plan.freqs.ahb_clk, Ordering::Relaxed);
    SYS_PLL_HZ.store(plan.freqs.sys_pll, Ordering::Relaxed);
    CLK_IN_HZ.store(plan.freqs.clk_in, Ordering::Relaxed);
    debug!("clocks: {:?}", plan.freqs);
}

/// VD1..VD6 for a system clock (SDK `POWER_SetVoltageForFreq`; the ≤ 100 MHz table is the reset state).
fn set_voltages(ahb_hz: u32) {
    use VoltageLevel::*;
    let levels = if ahb_hz <= 100_000_000 {
        [V1200, V1250, V1200, V1200, V1200, V1200]
    } else {
        [V1300, V1250, V1200, V1300, V1200, V1200]
    };
    for (n, level) in levels.into_iter().enumerate() {
        pac::POWER.vdctrl(n).write(|w| w.set_level(level));
    }
}

/// FLASHCFG.FLASHTIM for a system clock (UM10912 table 184; SDK `CLOCK_SetFLASHAccessCyclesForFreq`).
const fn flash_wait_states(ahb_hz: u32) -> Flashtim {
    const MHZ: u32 = 1_000_000;
    if ahb_hz <= 12 * MHZ {
        Flashtim::N1ClockCycle
    } else if ahb_hz <= 24 * MHZ {
        Flashtim::N2ClockCycles
    } else if ahb_hz <= 36 * MHZ {
        Flashtim::N3ClockCycles
    } else if ahb_hz <= 60 * MHZ {
        Flashtim::N4ClockCycles
    } else if ahb_hz <= 96 * MHZ {
        Flashtim::N5ClockCycles
    } else if ahb_hz <= 120 * MHZ {
        Flashtim::N6ClockCycles
    } else if ahb_hz <= 144 * MHZ {
        Flashtim::N7ClockCycles
    } else if ahb_hz <= 168 * MHZ {
        Flashtim::N8ClockCycles
    } else {
        Flashtim::N9ClockCycles
    }
}

/// Crystal oscillator on (SDK `CLOCK_Enable_SysOsc`): its analog supply (VD2_ANA) and the oscillator itself. There
/// is no ready flag; the PLL lock wait covers its start-up.
fn enable_clk_in(c: ClkIn) {
    let sys = pac::SYSCON;
    sys.sysoscctrl().modify(|w| {
        w.set_bypass(matches!(c, ClkIn::External(_)));
        // false: 1 to 20 MHz, true: 15 to 25 MHz.
        w.set_freqrange(c.hz() > 20_000_000);
    });
    sys.pdruncfgclr0().write(|w| w.set_pden_vd2_ana(true));
    sys.pdruncfgclr1().write(|w| w.set_pden_sysosc(true));
}

/// System PLL setup (UM10912 7.6.4.5.2; SDK `CLOCK_SetPLLFreq` without its undocumented lock speed-up, which writes
/// reserved SYSPLLMDEC bit 18). The PLL is powered down on entry.
fn start_pll(source: PllSource, regs: pll::PllRegs) {
    use pac::syscon::regs::{Syspllctrl, Syspllmdec, Syspllndec, Syspllpdec};
    let sys = pac::SYSCON;

    sys.syspllclksel().write(|w| {
        w.set_sel(match source {
            PllSource::Fro12M => Syspllclksel::Fro12Mhz,
            PllSource::ClkIn(_) => Syspllclksel::Clkin,
        })
    });

    // VD3 powers the PLLs (SDK `POWER_SetPLL`).
    sys.pdruncfgclr0().write(|w| w.set_pden_vd3(true));
    while !pac::POWER.mreg_vdok().read().vd_ok_load(2) {}

    // Dividers, each latched by a 0 -> 1 edge of its *REQ bit. Written while powered down, they take effect at
    // power-up.
    sys.syspllctrl().write_value(Syspllctrl(regs.ctrl));
    sys.syspllndec().write_value(Syspllndec(regs.ndec));
    sys.syspllndec().write(|w| {
        *w = Syspllndec(regs.ndec);
        w.set_nreq(true);
    });
    sys.syspllpdec().write_value(Syspllpdec(regs.pdec));
    sys.syspllpdec().write(|w| {
        *w = Syspllpdec(regs.pdec);
        w.set_preq(true);
    });
    sys.syspllmdec().write_value(Syspllmdec(regs.mdec));
    sys.syspllmdec().write(|w| {
        *w = Syspllmdec(regs.mdec);
        w.set_mreq(true);
    });

    sys.pdruncfgclr0().write(|w| w.set_pden_sys_pll(true));
    // Dependable for a reference of 100 kHz to 20 MHz, which `pll::find` guarantees.
    while !sys.syspllstat().read().lock() {}
}
