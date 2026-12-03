//! System PLL settings: divider search and register encodings (UM10912 7.5.81, 7.6.4; NXP SDK `fsl_clock.c`).
//!
//! Pure arithmetic, no hardware access and no crate dependencies, so it can be tested on the host:
//! `rustc --edition 2021 --test src/clocks/pll.rs -o /tmp/pll && /tmp/pll`.

/// CCO range (UM10912 7.6.4.3.1).
const FCCO_MIN: u64 = 275_000_000;
const FCCO_MAX: u64 = 550_000_000;
/// PLL input range (UM10912 7.6.4.5.1).
pub(crate) const FIN_MIN: u32 = 32_000;
pub(crate) const FIN_MAX: u32 = 25_000_000;
/// Reference (input / N) range in which SYSPLLSTAT.LOCK is dependable (UM10912 7.6.4.2.1). The PLL itself accepts
/// 4 kHz to 25 MHz, but outside this range lock must be waited for with a timer instead; this HAL doesn't do that.
const FREF_MIN: u32 = 100_000;
const FREF_MAX: u32 = 20_000_000;
const N_MAX: u32 = 256;
const P_MAX: u32 = 32;
const M_MIN: u64 = 3;
const M_MAX: u64 = 32_768;

/// Why no PLL setting was found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PllError {
    /// The PLL input is outside 32 kHz to 25 MHz.
    InputOutOfRange,
    /// No N, M, P give exactly the requested output with the CCO in 275 to 550 MHz and the reference in 100 kHz to
    /// 20 MHz (P = 4, and P = 2, avoided: erratum PLL.1).
    NoExactSetting,
}

/// System PLL dividers: Fout = 2 * M * Fin / N / (2 * P), with P = 0 meaning the post-divider is bypassed and N = 1
/// the pre-divider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PllDividers {
    pub n: u32,
    pub m: u32,
    pub p: u32,
}

/// Register values for SYSPLLCTRL, SYSPLLNDEC, SYSPLLPDEC and SYSPLLMDEC (without the *REQ bits).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PllRegs {
    pub ctrl: u32,
    pub ndec: u32,
    pub pdec: u32,
    pub mdec: u32,
}

/// Finds dividers that give exactly `fout` from `fin`.
///
/// Like the SDK, it prefers the lowest CCO frequency (least power): post-divider bypassed if `fout` is itself a
/// valid CCO frequency, else the smallest P. Then the smallest N (pre-divider bypassed if possible: better jitter).
///
/// Erratum PLL.1 (ES_LPC546XX 3.29): "the P-divider when set for divide by 4 mode can erroneously arrive in divide
/// by 2 mode". Its workaround says P != 4, but the post-divider divides by 2P, so "divide by 4 mode" may also mean
/// P = 2. Both are skipped.
pub(crate) const fn find(fin: u32, fout: u32) -> Result<PllDividers, PllError> {
    if fin < FIN_MIN || fin > FIN_MAX {
        return Err(PllError::InputOutOfRange);
    }
    let mut p = 0;
    while p <= P_MAX {
        if p != 2 && p != 4 {
            let fcco = if p == 0 {
                fout as u64
            } else {
                fout as u64 * 2 * p as u64
            };
            if fcco >= FCCO_MIN && fcco <= FCCO_MAX {
                let mut n = 1;
                while n <= N_MAX {
                    // Fref = fin / n within [FREF_MIN, FREF_MAX], without rounding.
                    let fref_ok = fin as u64 >= FREF_MIN as u64 * n as u64 && fin as u64 <= FREF_MAX as u64 * n as u64;
                    // Fcco = 2 * M * fin / n, so M = fcco * n / (2 * fin), exactly.
                    let num = fcco * n as u64;
                    let den = 2 * fin as u64;
                    if fref_ok && num.is_multiple_of(den) {
                        let m = num / den;
                        if m >= M_MIN && m <= M_MAX {
                            return Ok(PllDividers { n, m: m as u32, p });
                        }
                    }
                    n += 1;
                }
            }
        }
        p += 1;
    }
    Err(PllError::NoExactSetting)
}

impl PllDividers {
    /// The output frequency these dividers give from `fin`.
    #[cfg(test)]
    pub(crate) const fn fout(&self, fin: u32) -> u32 {
        let fcco = 2 * self.m as u64 * fin as u64 / self.n as u64;
        (if self.p == 0 { fcco } else { fcco / (2 * self.p as u64) }) as u32
    }

    /// Register values (UM10912 7.5.81.1; SDK `CLOCK_GetPllConfigInternal`).
    pub(crate) const fn regs(&self) -> PllRegs {
        let (selp, seli, selr) = bandwidth(self.m);
        let directi = (self.n == 1) as u32;
        let directo = (self.p == 0) as u32;
        PllRegs {
            // SELR 3:0, SELI 9:4, SELP 14:10, BYPASS 15 = 0, UPLIMOFF 17 = 0, DIRECTI 19, DIRECTO 20.
            ctrl: selr | (seli << 4) | (selp << 10) | (directi << 19) | (directo << 20),
            ndec: encode_n(self.n),
            pdec: encode_p(self.p),
            mdec: encode_m(self.m),
        }
    }
}

/// SELP, SELI, SELR for a multiplier M (UM10912 7.5.81.1.1 pseudo-code; SDK `pllFindSel`).
const fn bandwidth(m: u32) -> (u32, u32, u32) {
    let selp = if m < 60 { (m >> 1) + 1 } else { P_MAX - 1 };
    let seli = if m > 16384 {
        1
    } else if m > 8192 {
        2
    } else if m > 2048 {
        4
    } else if m >= 501 {
        8
    } else if m >= 60 {
        4 * (1024 / (m + 9))
    } else {
        (m & 0x3C) + 4
    };
    let seli = if seli > 0x3F { 0x3F } else { seli };
    (selp, seli, 0)
}

/// NDEC (10 bits) for N (UM10912 7.5.81.1.2; SDK `pllEncodeN`).
const fn encode_n(n: u32) -> u32 {
    let x = match n {
        0 => 0x3FF,
        1 => 0x302,
        2 => 0x202,
        _ => {
            let mut x: u32 = 0x080;
            let mut i = n;
            while i <= N_MAX {
                x = (((x ^ (x >> 2) ^ (x >> 3) ^ (x >> 4)) & 1) << 7) | ((x >> 1) & 0x7F);
                i += 1;
            }
            x
        }
    };
    x & 0x3FF
}

/// PDEC (7 bits) for P, 0 = post-divider bypassed (UM10912 7.5.81.1.3; SDK `pllEncodeP`).
const fn encode_p(p: u32) -> u32 {
    let x = match p {
        0 => 0x7F,
        1 => 0x62,
        2 => 0x42,
        _ => {
            let mut x: u32 = 0x10;
            let mut i = p;
            while i <= P_MAX {
                x = (((x ^ (x >> 2)) & 1) << 4) | ((x >> 1) & 0xF);
                i += 1;
            }
            x
        }
    };
    x & 0x7F
}

/// MDEC (17 bits) for M (UM10912 7.5.81.1.4; SDK `pllEncodeM`).
const fn encode_m(m: u32) -> u32 {
    let x = match m {
        0 => 0x1FFFF,
        1 => 0x18003,
        2 => 0x10003,
        _ => {
            let mut x: u32 = 0x4000;
            let mut i = m;
            while i <= M_MAX as u32 {
                x = (((x ^ (x >> 1)) & 1) << 14) | ((x >> 1) & 0x3FFF);
                i += 1;
            }
            x
        }
    };
    x & 0x1FFFF
}

#[cfg(test)]
mod tests {
    // `core::` because inside the HAL the bare macros are `fmt.rs`'s (defmt's with the `defmt` feature), which don't
    // take inline format arguments like `{m}`. Compiled on its own (`rustc --test`), the file has no `fmt.rs`.
    use super::*;

    /// Expected values from the SDK's own `CLOCK_GetPllConfigInternal` (built with gcc on the host).
    #[test]
    fn board_180mhz_from_12mhz_crystal() {
        let d = find(12_000_000, 180_000_000).unwrap();
        core::assert_eq!(d, PllDividers { n: 1, m: 15, p: 1 });
        core::assert_eq!(d.fout(12_000_000), 180_000_000);
        let r = d.regs();
        core::assert_eq!(r.ctrl, (8 << 10) | (16 << 4) | (1 << 19));
        core::assert_eq!(r.ndec, 0x302);
        core::assert_eq!(r.pdec, 0x62);
    }

    #[test]
    fn avoids_p_2_and_4() {
        for fout in (4_000_000..=550_000_000u32).step_by(1_000_000) {
            if let Ok(d) = find(12_000_000, fout) {
                core::assert!(d.p != 2 && d.p != 4, "{fout}: {d:?}");
                core::assert_eq!(d.fout(12_000_000), fout);
            }
        }
    }

    #[test]
    fn encodings_are_bijective() {
        let mut seen = std::collections::HashSet::new();
        for m in 1..=M_MAX as u32 {
            core::assert!(seen.insert(encode_m(m)), "M {m}");
        }
        let mut seen = std::collections::HashSet::new();
        for n in 1..=N_MAX {
            core::assert!(seen.insert(encode_n(n)), "N {n}");
        }
        let mut seen = std::collections::HashSet::new();
        for p in 0..=P_MAX {
            core::assert!(seen.insert(encode_p(p)), "P {p}");
        }
    }

    #[test]
    fn rejects() {
        core::assert_eq!(find(10_000, 180_000_000), Err(PllError::InputOutOfRange));
        core::assert_eq!(find(12_000_000, 180_000_001), Err(PllError::NoExactSetting));
    }
}
