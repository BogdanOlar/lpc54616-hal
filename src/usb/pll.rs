//! USB PLL settings for USB1's 48 MHz clock (UM10912 7.5.81.2, 7.6.5; NXP SDK `CLOCK_SetUsbPLLFreq`).
//!
//! Pure arithmetic, no hardware access and no crate dependencies, so it can be tested on the host:
//! `rustc --edition 2021 --test src/usb/pll.rs -o /tmp/usb_pll && /tmp/usb_pll`.

/// USB1 clock (UM10912 39.4.5: "a 48 MHz clock used for USB functions").
pub(crate) const USB_CLK_HZ: u32 = 48_000_000;

/// USB PLL input range (UM10912 7.6.5.1; the input is always clk_in).
const FIN_MIN: u32 = 1_000_000;
const FIN_MAX: u32 = 25_000_000;
/// CCO range (UM10912 7.6.5.1, SDK `USB_PLL_MIN/MAX_CCO_FREQ_MHZ`).
const FCCO_MIN: u64 = 156_000_000;
const FCCO_MAX: u64 = 320_000_000;
/// Lowest reference (input / N) this HAL uses. UM10912 gives no range for this PLL, only that LOCK "does not
/// reliably indicate" lock at "low input clock frequencies, such as, 32 kHz"; 1 MHz is the lowest allowed input.
const FREF_MIN: u32 = 1_000_000;
const N_MAX: u32 = 4;
const M_MAX: u32 = 256;
/// Post-divider values: 2P with P = 1, 2, 4, 8 (PSEL 0..3).
const P_VALUES: [u32; 4] = [1, 2, 4, 8];

/// USB PLL dividers in non-integer mode (FBSEL = DIRECT = BYPASS = 0, as the SDK uses it):
/// Fcco = M * Fin / N, Fout = Fcco / (2 * P).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct UsbPllSetting {
    pub n: u32,
    pub m: u32,
    pub p: u32,
}

impl UsbPllSetting {
    /// USBPLLCTRL.MSEL (M - 1).
    pub(crate) const fn msel(&self) -> u8 {
        (self.m - 1) as u8
    }

    /// USBPLLCTRL.NSEL (N - 1).
    pub(crate) const fn nsel(&self) -> u8 {
        (self.n - 1) as u8
    }

    /// USBPLLCTRL.PSEL (log2 P).
    pub(crate) const fn psel(&self) -> u8 {
        self.p.trailing_zeros() as u8
    }

    /// CCO frequency for input `fin`.
    #[cfg(test)]
    pub(crate) const fn fcco(&self, fin: u32) -> u64 {
        fin as u64 * self.m as u64 / self.n as u64
    }

    /// Output frequency for input `fin`.
    #[cfg(test)]
    pub(crate) const fn fout(&self, fin: u32) -> u64 {
        self.fcco(fin) / (2 * self.p as u64)
    }
}

/// Finds dividers that give exactly 48 MHz from `fin`, or `None`.
///
/// Only 2P = 4 puts the CCO in range (192 MHz), so `fin` must satisfy M * fin / N = 192 MHz with N <= 4 and
/// M <= 256: 12, 16, 24 and 19.2 MHz work, 10, 20 and 25 MHz don't (the USB driver falls back to the system PLL
/// then). Among the settings, the largest N whose reference stays at or above 1 MHz is taken: for 12 MHz that is
/// the SDK's N = 4, M = 64 (MSEL 0x3F, NSEL 3, PSEL 1), the setting tested on the board.
pub(crate) const fn find(fin: u32) -> Option<UsbPllSetting> {
    if fin < FIN_MIN || fin > FIN_MAX {
        return None;
    }
    let mut i = 0;
    while i < P_VALUES.len() {
        let p = P_VALUES[i];
        let fcco = USB_CLK_HZ as u64 * 2 * p as u64;
        if fcco >= FCCO_MIN && fcco <= FCCO_MAX {
            let mut n = N_MAX;
            while n >= 1 {
                // Fref = fin / n >= FREF_MIN, without rounding.
                let fref_ok = fin as u64 >= FREF_MIN as u64 * n as u64;
                // Fcco = M * fin / n, so M = fcco * n / fin, exactly.
                let num = fcco * n as u64;
                if fref_ok && num.is_multiple_of(fin as u64) {
                    let m = num / fin as u64;
                    if m >= 1 && m <= M_MAX as u64 {
                        return Some(UsbPllSetting { n, m: m as u32, p });
                    }
                }
                n -= 1;
            }
        }
        i += 1;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    const MHZ: u32 = 1_000_000;

    #[test]
    fn board_12mhz_is_the_sdk_setting() {
        let s = find(12 * MHZ).unwrap();
        assert_eq!(s, UsbPllSetting { n: 4, m: 64, p: 2 });
        // SDK `CLOCK_EnableUsbhs0DeviceClock`: {msel 0x3F, psel 0x01, nsel 0x03}.
        assert_eq!((s.msel(), s.psel(), s.nsel()), (0x3F, 0x01, 0x03));
    }

    #[test]
    fn common_crystals() {
        assert_eq!(find(16 * MHZ), Some(UsbPllSetting { n: 4, m: 48, p: 2 }));
        assert_eq!(find(24 * MHZ), Some(UsbPllSetting { n: 4, m: 32, p: 2 }));
        assert_eq!(find(8 * MHZ), Some(UsbPllSetting { n: 4, m: 96, p: 2 }));
        assert_eq!(find(19_200_000), Some(UsbPllSetting { n: 4, m: 40, p: 2 }));
        assert_eq!(find(9 * MHZ), Some(UsbPllSetting { n: 3, m: 64, p: 2 }));
        assert_eq!(find(MHZ), Some(UsbPllSetting { n: 1, m: 192, p: 2 }));
        for fin in [10 * MHZ, 20 * MHZ, 25 * MHZ, 26 * MHZ, 14_745_600, 0, 999_999] {
            assert_eq!(find(fin), None, "{fin}");
        }
    }

    #[test]
    fn every_input_in_range() {
        // Every input from 1 to 25 MHz in 1 kHz steps: a setting found is exact and in range.
        let mut found = 0;
        let mut fin = FIN_MIN;
        while fin <= FIN_MAX {
            if let Some(s) = find(fin) {
                found += 1;
                assert_eq!(s.fout(fin), USB_CLK_HZ as u64, "{fin}");
                assert_eq!(s.fcco(fin) * s.n as u64, fin as u64 * s.m as u64, "{fin}: not exact");
                assert!((FCCO_MIN..=FCCO_MAX).contains(&s.fcco(fin)), "{fin}");
                assert!((1..=N_MAX).contains(&s.n) && (1..=M_MAX).contains(&s.m), "{fin}");
                assert!(fin / s.n >= FREF_MIN, "{fin}");
                assert_eq!(1 << s.psel(), s.p);
            }
            fin += 1_000;
        }
        assert!(found > 30, "{found}");
    }
}
