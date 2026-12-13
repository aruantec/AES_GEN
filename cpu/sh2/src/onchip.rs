//! The SH7604's on-chip modules: interrupt controller registers, the
//! division unit, the 16-bit free-running timer, the watchdog timer, the
//! two-channel DMA controller, the serial interface and the bus state
//! controller's registers (SH7604 hardware manual).

/// The division unit's register table (Hitachi SH7604 hardware manual,
/// table 10.1 and the register map): DVSR $FFFFFF00, DVDNT $04, DVCR $08,
/// VCRDIV $0C, DVDNTH $10, DVDNTL $14; $18-$3F are listed as reserved.
/// Reads in the reserved range, as games use them (measured, not from
/// the manual): Sonic R's number printer divides by 10 through DVDNT and
/// reads the quotient at $1C and the remainder (the digit it prints) at
/// $18. So a read of $18 gives DVDNTH, $1C DVDNTL. Everything else there
/// stays as before: other reads in $18-$3F (address bits 0-4) give DVDNTL,
/// writes to $18 / $1C do nothing, $20-$37 decode like $00-$17.
#[inline]
pub(crate) fn divu_reg(a: u32) -> u32 {
    a & 0x1F
}

/// Division unit.
#[derive(Clone, Default)]
pub(crate) struct Divu {
    pub(crate) dvsr: u32,
    pub(crate) dvcr: u32,
    pub(crate) vcrdiv: u32,
    /// Remainder (DVDNTH) and quotient (DVDNTL; DVDNT reads the same).
    pub(crate) dvdnth: u32,
    pub(crate) dvdntl: u32,
    /// Chip clock the running division ends at.
    pub(crate) busy_until: u64,
}

impl Divu {
    /// Signed 64 / 32 division; on overflow the quotient saturates
    /// (interrupt disabled) or keeps the partial value (enabled), and
    /// the remainder holds the partial value after three steps.
    fn divide(&mut self, hi: u32, lo: u32, now: u64) {
        let n = ((hi as u64) << 32 | lo as u64) as i64;
        let d = self.dvsr as i32 as i64;
        // Overflow (manual 10.3.3): a quotient outside signed 32 bits, a
        // zero divisor, and two negative operands giving the largest
        // quotient with a (negative) remainder.
        let q = if d == 0 {
            None
        } else {
            n.checked_div(d).filter(|q| {
                *q >= i32::MIN as i64
                    && *q <= i32::MAX as i64
                    && !(n < 0 && d < 0 && *q == i32::MAX as i64 && n % d != 0)
            })
        };
        match q {
            Some(q) => {
                self.dvdntl = q as u32;
                self.dvdnth = (n - q * d) as u32;
                self.busy_until = now + 39;
            }
            None => {
                self.dvcr |= 1;
                // Three non-restoring steps on the dividend.
                let (mut rh, mut rl) = (hi, lo);
                let neg_d = (self.dvsr as i32) < 0;
                for _ in 0..3 {
                    let same = ((rh as i32) < 0) == neg_d;
                    rh = rh << 1 | rl >> 31;
                    rl <<= 1;
                    rh = if same {
                        rh.wrapping_sub(self.dvsr)
                    } else {
                        rh.wrapping_add(self.dvsr)
                    };
                }
                self.dvdnth = rh;
                if self.dvcr & 2 == 0 {
                    let positive = (n < 0) == (d < 0);
                    self.dvdntl = if positive { 0x7FFF_FFFF } else { 0x8000_0000 };
                } else {
                    self.dvdntl = rl;
                }
                self.busy_until = now + 6;
            }
        }
    }
}

/// 16-bit free-running timer.
#[derive(Clone)]
pub(crate) struct Frt {
    pub(crate) tier: u8,
    pub(crate) ftcsr: u8,
    pub(crate) frc: u16,
    pub(crate) ocra: u16,
    pub(crate) ocrb: u16,
    pub(crate) tcr: u8,
    pub(crate) tocr: u8,
    pub(crate) icr: u16,
    pub(crate) temp: u8,
    /// Chip clocks not yet turned into counts.
    pub(crate) acc: u32,
    /// Counts before the next compare match / overflow (0 = recompute).
    pub(crate) left: u32,
}

impl Frt {
    fn new() -> Frt {
        Frt {
            tier: 1,
            ftcsr: 0,
            frc: 0,
            ocra: 0xFFFF,
            ocrb: 0xFFFF,
            tcr: 0,
            tocr: 0xE0,
            icr: 0,
            temp: 0,
            acc: 0,
            left: 0,
        }
    }

    pub(crate) fn divider(&self) -> u32 {
        match self.tcr & 3 {
            0 => 8,
            1 => 32,
            2 => 128,
            // External clock: no input on the boards modelled.
            _ => 0,
        }
    }

    /// Advance by `cycles` chip clocks; true when a flag was set.
    #[inline]
    pub(crate) fn run(&mut self, cycles: u32) -> bool {
        let div = self.divider();
        if div == 0 {
            return false;
        }
        self.acc += cycles;
        if self.acc < div {
            return false;
        }
        let n = self.acc >> div.trailing_zeros();
        self.acc &= div - 1;
        if n < self.left {
            self.left -= n;
            self.frc = self.frc.wrapping_add(n as u16);
            return false;
        }
        self.count(n)
    }

    fn until_event(&self) -> u32 {
        let f = self.frc as u32;
        let dist = |target: u16| -> u32 {
            let t = target as u32;
            if t > f { t - f } else { t + 0x10000 - f }
        };
        dist(self.ocra).min(dist(self.ocrb)).min(0x10000 - f)
    }

    fn count(&mut self, mut n: u32) -> bool {
        let mut flagged = false;
        while n > 0 {
            let f = self.frc as u32;
            let dist = |target: u16| -> u32 {
                let t = target as u32;
                if t > f { t - f } else { t + 0x10000 - f }
            };
            let da = dist(self.ocra);
            let db = dist(self.ocrb);
            let dov = 0x10000 - f;
            let step = da.min(db).min(dov).min(n);
            n -= step;
            self.frc = (f + step) as u16;
            if step == dov {
                self.ftcsr |= 0x02;
                flagged = true;
            }
            if step == db {
                self.ftcsr |= 0x04;
                flagged = true;
            }
            if step == da {
                self.ftcsr |= 0x08;
                flagged = true;
                if self.ftcsr & 1 != 0 {
                    self.frc = 0;
                }
            }
        }
        self.left = self.until_event();
        flagged
    }
}

/// Watchdog timer (interval mode interrupts; watchdog mode sets WOVF).
#[derive(Clone)]
pub(crate) struct Wdt {
    pub(crate) wtcsr: u8,
    pub(crate) wtcnt: u8,
    pub(crate) rstcsr: u8,
    pub(crate) acc: u32,
}

pub(crate) const WDT_DIV: [u32; 8] = [2, 64, 128, 256, 512, 1024, 4096, 8192];

impl Wdt {
    fn new() -> Wdt {
        Wdt {
            wtcsr: 0x18,
            wtcnt: 0,
            rstcsr: 0x1F,
            acc: 0,
        }
    }

    pub(crate) fn run(&mut self, cycles: u32) -> bool {
        if self.wtcsr & 0x20 == 0 {
            return false;
        }
        let div = WDT_DIV[(self.wtcsr & 7) as usize];
        self.acc += cycles;
        let n = self.acc / div;
        self.acc %= div;
        if n == 0 {
            return false;
        }
        let v = self.wtcnt as u32 + n;
        self.wtcnt = v as u8;
        if v > 0xFF {
            if self.wtcsr & 0x40 == 0 {
                self.wtcsr |= 0x80;
            } else {
                self.rstcsr |= 0x80;
            }
            return true;
        }
        false
    }
}

/// Two-channel DMA controller.
#[derive(Clone, Default)]
pub(crate) struct Dmac {
    pub(crate) sar: [u32; 2],
    pub(crate) dar: [u32; 2],
    pub(crate) tcr: [u32; 2],
    pub(crate) chcr: [u32; 2],
    pub(crate) vcr: [u32; 2],
    pub(crate) drcr: [u8; 2],
    pub(crate) dmaor: u32,
    /// Bus cycles the controller may still use (it runs alongside the
    /// CPU).
    pub(crate) budget: i64,
    /// Round-robin: channel that goes first next.
    pub(crate) rr: usize,
}

impl Dmac {
    #[inline]
    pub(crate) fn enabled(&self, ch: usize) -> bool {
        self.dmaor & 7 == 1 && self.chcr[ch] & 3 == 1
    }
}

/// Serial communication interface.
#[derive(Clone)]
pub(crate) struct Sci {
    pub(crate) smr: u8,
    pub(crate) brr: u8,
    pub(crate) scr: u8,
    pub(crate) tdr: u8,
    pub(crate) ssr: u8,
    pub(crate) rdr: u8,
    /// Character being shifted out and the chip clock it is done at.
    pub(crate) shifting: Option<(u8, u64)>,
}

impl Sci {
    fn new() -> Sci {
        Sci {
            smr: 0,
            brr: 0xFF,
            scr: 0,
            tdr: 0xFF,
            ssr: 0x84,
            rdr: 0,
            shifting: None,
        }
    }

    /// Chip clocks one character takes on the line.
    fn char_time(&self) -> u64 {
        let n = (self.smr & 3) as u32;
        let per_bit = if self.smr & 0x80 != 0 {
            4 << (2 * n)
        } else {
            32 << (2 * n)
        };
        let bits = if self.smr & 0x80 != 0 { 8 } else { 10 };
        per_bit as u64 * (self.brr as u64 + 1) * bits
    }
}

/// The on-chip modules and their registers.
#[derive(Clone)]
pub struct OnChip {
    pub(crate) ipra: u16,
    pub(crate) iprb: u16,
    pub(crate) vcra: u16,
    pub(crate) vcrb: u16,
    pub(crate) vcrc: u16,
    pub(crate) vcrd: u16,
    pub(crate) vcrwdt: u16,
    pub(crate) icr: u16,
    pub(crate) divu: Divu,
    pub(crate) frt: Frt,
    pub(crate) wdt: Wdt,
    pub(crate) dma: Dmac,
    pub(crate) sci: Sci,
    /// BCR1, BCR2, WCR, MCR, RTCSR, RTCNT, RTCOR.
    pub(crate) bsc: [u16; 7],
    pub(crate) sbycr: u8,
    /// User break controller registers ($FF40-$FF7F), kept as written.
    pub(crate) ubc: [u8; 64],
    /// Highest pending on-chip interrupt: (level, vector).
    pub(crate) irq: (u8, u8),
}

impl OnChip {
    pub(crate) fn new(slave: bool) -> OnChip {
        OnChip {
            ipra: 0,
            iprb: 0,
            vcra: 0,
            vcrb: 0,
            vcrc: 0,
            vcrd: 0,
            vcrwdt: 0,
            // The NMI pin is held high.
            icr: 0x8000,
            divu: Divu::default(),
            frt: Frt::new(),
            wdt: Wdt::new(),
            dma: Dmac::default(),
            sci: Sci::new(),
            bsc: [0x03F0 | (slave as u16) << 15, 0x00FC, 0xAAFF, 0, 0, 0, 0],
            sbycr: 0,
            ubc: [0; 64],
            irq: (0, 0),
        }
    }

    /// FRT input capture (the FTI pin): ICR takes FRC and ICF is set
    /// (an interrupt when TIER.ICIE allows).
    pub fn input_capture(&mut self) {
        self.frt.icr = self.frt.frc;
        self.frt.ftcsr |= 0x80;
        self.update_irq();
    }

    /// Set the FRT's vector registers as a program would write them:
    /// VCRC (input capture << 8 | compare match), VCRD (overflow << 8).
    pub fn set_frt_vectors(&mut self, vcrc: u16, vcrd: u16) {
        self.vcrc = vcrc & 0x7F7F;
        self.vcrd = vcrd & 0x7F00;
        self.update_irq();
    }

    /// The FRT's free-running counter.
    pub fn frc(&self) -> u16 {
        self.frt.frc
    }

    /// Recompute the highest pending on-chip interrupt (default order:
    /// DIVU, DMAC0, DMAC1, WDT, SCI, FRT).
    pub(crate) fn update_irq(&mut self) {
        let mut best = (0u8, 0u8);
        let mut offer = |level: u16, vector: u32| {
            let l = (level & 15) as u8;
            if l > best.0 {
                best = (l, (vector & 0x7F) as u8);
            }
        };
        if self.divu.dvcr & 3 == 3 {
            offer(self.ipra >> 12, self.divu.vcrdiv);
        }
        for ch in 0..2 {
            if self.dma.chcr[ch] & 6 == 6 {
                offer(self.ipra >> 8, self.dma.vcr[ch]);
            }
        }
        if self.wdt.wtcsr & 0xC0 == 0x80 {
            offer(self.ipra >> 4, (self.vcrwdt >> 8) as u32);
        }
        let (scr, ssr) = (self.sci.scr, self.sci.ssr);
        if scr & 0x40 != 0 && ssr & 0x38 != 0 {
            offer(self.iprb >> 12, (self.vcra >> 8) as u32);
        } else if scr & 0x40 != 0 && ssr & 0x40 != 0 {
            offer(self.iprb >> 12, self.vcra as u32);
        } else if scr & 0x80 != 0 && ssr & 0x80 != 0 {
            offer(self.iprb >> 12, (self.vcrb >> 8) as u32);
        } else if scr & 0x04 != 0 && ssr & 0x04 != 0 {
            offer(self.iprb >> 12, self.vcrb as u32);
        }
        let (tier, f) = (self.frt.tier, self.frt.ftcsr);
        if tier & 0x80 != 0 && f & 0x80 != 0 {
            offer(self.iprb >> 8, (self.vcrc >> 8) as u32);
        } else if (tier & 0x08 != 0 && f & 0x08 != 0) || (tier & 0x04 != 0 && f & 0x04 != 0) {
            offer(self.iprb >> 8, self.vcrc as u32);
        } else if tier & 0x02 != 0 && f & 0x02 != 0 {
            offer(self.iprb >> 8, (self.vcrd >> 8) as u32);
        }
        self.irq = best;
    }

    /// Clocks a CPU access to the division unit waits for a running
    /// division.
    #[inline]
    pub(crate) fn divu_wait(&self, now: u64) -> u32 {
        self.divu.busy_until.saturating_sub(now) as u32
    }

    pub(crate) fn read8(&mut self, a: u32) -> u8 {
        let a = a & 0x1FF;
        match a {
            0x000 => self.sci.smr,
            0x001 => self.sci.brr,
            0x002 => self.sci.scr,
            0x003 => self.sci.tdr,
            0x004 => self.sci.ssr,
            0x005 => self.sci.rdr,
            0x010 => self.frt.tier,
            0x011 => self.frt.ftcsr,
            0x012 => {
                self.frt.temp = self.frt.frc as u8;
                (self.frt.frc >> 8) as u8
            }
            0x013 => self.frt.temp,
            0x014 | 0x015 => {
                let v = if self.frt.tocr & 0x10 != 0 {
                    self.frt.ocrb
                } else {
                    self.frt.ocra
                };
                if a == 0x014 { (v >> 8) as u8 } else { v as u8 }
            }
            0x016 => self.frt.tcr,
            0x017 => self.frt.tocr,
            0x018 => {
                self.frt.temp = self.frt.icr as u8;
                (self.frt.icr >> 8) as u8
            }
            0x019 => self.frt.temp,
            0x071 => self.dma.drcr[0],
            0x072 => self.dma.drcr[1],
            0x080 => self.wdt.wtcsr,
            0x081 => self.wdt.wtcnt,
            0x083 => self.wdt.rstcsr,
            0x091 => self.sbycr,
            0x0E0..=0x0E5 | 0x060..=0x069 => {
                let w = self.read16(a & !1);
                if a & 1 == 0 { (w >> 8) as u8 } else { w as u8 }
            }
            0x140..=0x17F => self.ubc[a as usize - 0x140],
            0x100..=0x13F | 0x180..=0x1BF | 0x1E0..=0x1FF => {
                let l = self.read32(a & !3);
                (l >> ((3 - (a & 3)) * 8)) as u8
            }
            _ => 0,
        }
    }

    pub(crate) fn read16(&mut self, a: u32) -> u16 {
        let a = a & 0x1FE;
        match a {
            0x060 => self.iprb,
            0x062 => self.vcra,
            0x064 => self.vcrb,
            0x066 => self.vcrc,
            0x068 => self.vcrd,
            0x0E0 => self.icr,
            0x0E2 => self.ipra,
            0x0E4 => self.vcrwdt,
            // BSC registers: 16-bit reads at the odd half.
            // ($1FC-$1FF holds no register.)
            0x1E0..=0x1FF => self
                .bsc
                .get(((a - 0x1E0) / 4) as usize)
                .copied()
                .unwrap_or(0),
            0x100..=0x13F | 0x180..=0x1BF => {
                let l = self.read32(a & !3);
                if a & 2 == 0 {
                    (l >> 16) as u16
                } else {
                    l as u16
                }
            }
            _ => (self.read8(a) as u16) << 8 | self.read8(a + 1) as u16,
        }
    }

    pub(crate) fn read32(&mut self, a: u32) -> u32 {
        let a = a & 0x1FC;
        match a {
            0x100..=0x13F => match divu_reg(a) {
                0x00 => self.divu.dvsr,
                0x08 => self.divu.dvcr,
                0x0C => self.divu.vcrdiv,
                // DVDNTH, and the remainder as games read it at $18.
                0x10 | 0x18 => self.divu.dvdnth,
                // DVDNT / DVDNTL (and $1C).
                _ => self.divu.dvdntl,
            },
            0x180 => self.dma.sar[0],
            0x184 => self.dma.dar[0],
            0x188 => self.dma.tcr[0] & 0xFF_FFFF,
            0x18C => self.dma.chcr[0],
            0x190 => self.dma.sar[1],
            0x194 => self.dma.dar[1],
            0x198 => self.dma.tcr[1] & 0xFF_FFFF,
            0x19C => self.dma.chcr[1],
            0x1A0 => self.dma.vcr[0],
            0x1A8 => self.dma.vcr[1],
            0x1B0 => self.dma.dmaor,
            0x1E0..=0x1FC => self
                .bsc
                .get(((a - 0x1E0) / 4) as usize)
                .copied()
                .unwrap_or(0) as u32,
            // Registers of the 8- and 16-bit module buses.
            0x000..=0x0FF | 0x140..=0x17F => {
                let mut v = 0;
                for i in 0..4 {
                    v = v << 8 | self.read8(a + i) as u32;
                }
                v
            }
            _ => 0,
        }
    }

    pub(crate) fn write8(&mut self, a: u32, v: u8, now: u64) {
        let a = a & 0x1FF;
        if (0x010..=0x017).contains(&a) {
            // The counter or a compare register changes: recompute the
            // distance to the next event.
            self.frt.left = 0;
        }
        match a {
            0x000 => self.sci.smr = v,
            0x001 => self.sci.brr = v,
            0x002 => {
                self.sci.scr = v;
                if v & 0x20 == 0 {
                    self.sci.ssr |= 0x84;
                    self.sci.shifting = None;
                }
            }
            0x003 => self.sci.tdr = v,
            0x004 => {
                // Flags can only be cleared; TDRE cleared = data ready.
                let keep = v | 0x07;
                let was = self.sci.ssr;
                self.sci.ssr = (self.sci.ssr & keep & 0xFE) | (v & 1);
                if was & 0x80 != 0 && self.sci.ssr & 0x80 == 0 {
                    self.sci.ssr &= !0x04;
                    self.sci_start(now);
                }
            }
            0x010 => self.frt.tier = (v & 0x8E) | 1,
            0x011 => self.frt.ftcsr = (self.frt.ftcsr & (v | 0x01) & 0x8E) | (v & 1),
            0x012 => self.frt.temp = v,
            0x013 => self.frt.frc = (self.frt.temp as u16) << 8 | v as u16,
            0x014 => self.frt.temp = v,
            0x015 => {
                let w = (self.frt.temp as u16) << 8 | v as u16;
                if self.frt.tocr & 0x10 != 0 {
                    self.frt.ocrb = w;
                } else {
                    self.frt.ocra = w;
                }
            }
            0x016 => self.frt.tcr = v & 0x83,
            0x017 => self.frt.tocr = v | 0xE0,
            0x071 => self.dma.drcr[0] = v & 3,
            0x072 => self.dma.drcr[1] = v & 3,
            0x091 => self.sbycr = v,
            0x092 => {}
            0x0E0..=0x0E5 | 0x060..=0x069 => {
                let old = self.read16(a & !1);
                let w = if a & 1 == 0 {
                    (old & 0xFF) | (v as u16) << 8
                } else {
                    (old & 0xFF00) | v as u16
                };
                self.write16(a & !1, w, now);
            }
            0x140..=0x17F => self.ubc[a as usize - 0x140] = v,
            _ => {}
        }
        self.update_irq();
    }

    pub(crate) fn write16(&mut self, a: u32, v: u16, now: u64) {
        let a = a & 0x1FE;
        match a {
            0x060 => self.iprb = v & 0xFF00,
            0x062 => self.vcra = v & 0x7F7F,
            0x064 => self.vcrb = v & 0x7F7F,
            0x066 => self.vcrc = v & 0x7F7F,
            0x068 => self.vcrd = v & 0x7F00,
            0x0E0 => self.icr = (self.icr & 0x8000) | (v & 0x0101),
            0x0E2 => self.ipra = v & 0xFFF0,
            0x0E4 => self.vcrwdt = v & 0x7F7F,
            0x080 => match v >> 8 {
                0x5A => self.wdt.wtcnt = v as u8,
                0xA5 => {
                    let b = v as u8;
                    self.wdt.wtcsr = (self.wdt.wtcsr & (b | 0x7F) & 0x80) | (b & 0x67) | 0x18;
                    if b & 0x20 == 0 {
                        self.wdt.wtcnt = 0;
                    }
                }
                _ => {}
            },
            0x082 => match v >> 8 {
                0xA5 if v & 0xFF == 0 => self.wdt.rstcsr &= 0x7F,
                0x5A => self.wdt.rstcsr = (self.wdt.rstcsr & 0x80) | (v as u8 & 0x60) | 0x1F,
                _ => {}
            },
            0x100..=0x13F | 0x180..=0x1BF => {
                let old = self.read32(a & !3);
                let l = if a & 2 == 0 {
                    (old & 0xFFFF) | (v as u32) << 16
                } else {
                    (old & 0xFFFF_0000) | v as u32
                };
                self.write32(a & !3, l, now);
            }
            // 16-bit writes to the bus state controller are ignored.
            0x1E0..=0x1FF => {}
            _ => {
                self.write8(a, (v >> 8) as u8, now);
                self.write8(a + 1, v as u8, now);
            }
        }
        self.update_irq();
    }

    pub(crate) fn write32(&mut self, a: u32, v: u32, now: u64) {
        let a = a & 0x1FC;
        match a {
            0x100..=0x13F => match divu_reg(a) {
                0x00 => self.divu.dvsr = v,
                0x04 => {
                    let hi = ((v as i32) >> 31) as u32;
                    self.divu.divide(hi, v, now);
                }
                0x08 => self.divu.dvcr = (self.divu.dvcr & v & 1) | (v & 2),
                0x0C => self.divu.vcrdiv = v & 0xFFFF,
                0x10 => self.divu.dvdnth = v,
                0x14 => {
                    let hi = self.divu.dvdnth;
                    self.divu.divide(hi, v, now);
                }
                _ => {}
            },
            0x180 => self.dma.sar[0] = v,
            0x184 => self.dma.dar[0] = v,
            0x188 => self.dma.tcr[0] = v & 0xFF_FFFF,
            0x18C => self.dma.chcr[0] = (self.dma.chcr[0] & (v | !2) & 2) | (v & 0xFFFD),
            0x190 => self.dma.sar[1] = v,
            0x194 => self.dma.dar[1] = v,
            0x198 => self.dma.tcr[1] = v & 0xFF_FFFF,
            0x19C => self.dma.chcr[1] = (self.dma.chcr[1] & (v | !2) & 2) | (v & 0xFFFD),
            0x1A0 => self.dma.vcr[0] = v & 0xFF,
            0x1A8 => self.dma.vcr[1] = v & 0xFF,
            0x1B0 => self.dma.dmaor = (self.dma.dmaor & (v | !6) & 6) | (v & 9),
            0x1E0..=0x1FC => {
                if v >> 16 == 0xA55A && a < 0x1FC {
                    let i = ((a - 0x1E0) / 4) as usize;
                    self.bsc[i] = if i == 0 {
                        (self.bsc[0] & 0x8000) | (v as u16 & 0x1FF7)
                    } else {
                        v as u16
                    };
                }
            }
            _ => {
                for i in 0..4 {
                    self.write8(a + i, (v >> ((3 - i) * 8)) as u8, now);
                }
            }
        }
        self.update_irq();
    }

    /// Move TDR to the shift register if it is free and data is ready.
    pub(crate) fn sci_start(&mut self, now: u64) {
        if self.sci.scr & 0x20 == 0 || self.sci.shifting.is_some() || self.sci.ssr & 0x80 != 0 {
            return;
        }
        let t = self.sci.char_time();
        self.sci.shifting = Some((self.sci.tdr, now + t));
        self.sci.ssr |= 0x80;
    }
}
