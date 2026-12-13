//! FPU instructions: single precision (PR = 0), double precision
//! (PR = 1), 64-bit moves (SZ = 1), the vector operations (FIPR, FTRV)
//! and the approximations (FSRRA, FSCA). Rounding is to nearest in all
//! modes (see the crate notes); FPSCR's flag and cause bits are not
//! maintained.

use crate::exec::{rd, wr};
use crate::{Bus, FPSCR_FR, FPSCR_PR, FPSCR_SZ, SR_FD, Sh4, evt};

/// Clocks from issue to result of FDIV / FSQRT (single, double): the
/// divider's latency.
pub(crate) const FDIV_LAT: [u32; 2] = [10, 23];
pub(crate) const FSQRT_LAT: [u32; 2] = [9, 22];

/// What an instruction after a divide does with the divider's result.
#[derive(PartialEq)]
enum Hazard {
    /// Nothing: it issues at once.
    None,
    /// It needs the result (or the divider, or the FPU's mode): it waits.
    Waits,
    /// A jump (delayed when `true`): the straight-line look ahead ends.
    Jumps(bool),
}

/// Whether `op` (FPU modes `pr` / `sz` as the divide saw them) must wait
/// for a divide into FR `dest` (DR `dest & 0xE` when `div_pr`).
fn hazard(op: u16, dest: usize, div_pr: bool, pr: bool, sz: bool) -> Hazard {
    let n = ((op >> 8) & 0xF) as usize;
    let m = ((op >> 4) & 0xF) as usize;
    // A register field naming FRi (or a pair when `pair`).
    let hit = |r: usize, pair: bool| {
        if pair || div_pr { r & 0xE == dest & 0xE } else { r == dest }
    };
    let w = |b: bool| if b { Hazard::Waits } else { Hazard::None };
    match op >> 12 {
        0xF => match op & 0xF {
            // FADD .. FCMP; FDIV also needs the divider.
            0x3 => Hazard::Waits,
            0x0..=0x5 => w(hit(n, pr) || hit(m, pr)),
            0x6 | 0x8 | 0x9 => w(hit(n, sz)),
            0x7 | 0xA | 0xB => w(hit(m, sz)),
            0xC => w(hit(n, sz) || hit(m, sz)),
            0xE => w(hit(n, false) || hit(m, false) || hit(0, false)),
            0xD => match m {
                0x0 | 0x1 | 0x7 | 0x8 | 0x9 => w(hit(n, false)),
                0x2..=0x5 => w(hit(n, pr)),
                0xA | 0xB => w(hit(n, true)),
                // FSQRT needs the divider.
                0x6 => Hazard::Waits,
                // FIPR FVm, FVn.
                0xE => w(dest >> 2 == n >> 2 || dest >> 2 == n & 3),
                0xF if op & 0x3FF == 0x1FD => w(dest >> 2 == n >> 2),
                0xF if op & 0x1FF == 0x0FD => w(hit(n, true)),
                // FSCHG / FRCHG and the undefined forms.
                _ => Hazard::Waits,
            },
            _ => Hazard::Waits,
        },
        // BRA / BSR.
        0xA | 0xB => Hazard::Jumps(true),
        // TRAPA.
        0xC if n == 3 => Hazard::Waits,
        0x0 => match op & 0xFF {
            0x03 | 0x23 => Hazard::Jumps(true),
            _ if op == 0x000B || op == 0x002B => Hazard::Jumps(true),
            // SLEEP, STS FPSCR.
            _ if op == 0x001B || op & 0xFF == 0x6A => Hazard::Waits,
            _ => Hazard::None,
        },
        0x4 => match op & 0xFF {
            0x0B | 0x2B => Hazard::Jumps(true),
            // LDC SR (both forms), LDS / LDS.L FPSCR, STS.L FPSCR.
            0x0E | 0x07 | 0x6A | 0x66 | 0x62 => Hazard::Waits,
            _ => Hazard::None,
        },
        _ => Hazard::None,
    }
}

/// Clocks an FDIV / FSQRT costs where it is issued. The SH-4 issues a
/// divide in one clock; the divider then works for `lat` clocks on its
/// own, and only an instruction that needs its result, the divider or
/// the FPU's mode waits for it (SH7750 hardware manual, pipelining:
/// divide latency vs. issue rate). Games schedule their vertex loops
/// around that: Dead or Alive 2 issues a reciprocal with FDIV and uses
/// it 18 instructions later. Charging the whole latency at the divide
/// made its frame (game logic + vertices) last slightly longer than a
/// video frame, and the game dropped to 30 frames a second.
///
/// The model (both engines, the same bytes): the instructions after the
/// divide count one clock each; the first one that must wait, at
/// distance `k`, adds the `lat - k` clocks it waits to the divide. The
/// look ahead follows the straight line (conditional branches fall
/// through) and stops at a jump: its delay slot is still looked at, then
/// the code after the jump is taken to need the result. `op_at(k)` is
/// the k-th halfword after the divide; `None` = no look ahead (a divide
/// in a delay slot), the whole latency.
pub(crate) fn divide_clocks(
    lat: u32,
    dest: usize,
    pr: bool,
    sz: bool,
    op_at: Option<&mut dyn FnMut(u32) -> u16>,
) -> u32 {
    let Some(op_at) = op_at else { return lat };
    let mut k = 1;
    while k < lat {
        match hazard(op_at(k), dest, pr, pr, sz) {
            Hazard::None => k += 1,
            Hazard::Waits => return 1 + lat - k,
            Hazard::Jumps(_) => {
                if k + 1 < lat && hazard(op_at(k + 1), dest, pr, pr, sz) == Hazard::Waits {
                    return lat - k;
                }
                return (1 + lat).saturating_sub(k + 2).max(1);
            }
        }
    }
    1
}

/// The SH-4's quiet NaNs (single, double).
pub(crate) const QNAN32: u32 = 0x7FBF_FFFF;
const QNAN64: u64 = 0x7FF7_FFFF_FFFF_FFFF;

impl Sh4 {
    /// `divide_clocks` for the divide at `pc`, looking ahead in the code
    /// after it (by physical address, as the recompiler reads it).
    fn divide_cost<B: Bus>(&mut self, b: &mut B, pc: u32, in_slot: bool, lat: u32, dest: usize) -> u32 {
        let pr = self.fpscr & FPSCR_PR != 0;
        let sz = self.fpscr & FPSCR_SZ != 0;
        let (exc, at) = (self.exc, self.exc_addr);
        let phys = self.code_phys(pc);
        (self.exc, self.exc_addr) = (exc, at);
        match phys {
            Some(p) if !in_slot => {
                let mut f = |k: u32| b.peek16(p.wrapping_add(2 * k));
                divide_clocks(lat, dest, pr, sz, Some(&mut f))
            }
            _ => lat,
        }
    }

    #[inline]
    pub fn f(&self, i: usize) -> f32 {
        f32::from_bits(self.fr[i])
    }
    /// Store an arithmetic result. A NaN result is the SH-4's qNaN
    /// (0x7FBFFFFF: the SH-4 marks quiet NaNs with the fraction's top
    /// bit clear) rather than whatever NaN the host produced, so the
    /// result never depends on the host's NaN propagation (operand
    /// order) — the recompiler gets the same bits.
    #[inline]
    fn set_f(&mut self, i: usize, v: f32) {
        self.fr[i] = if v.is_nan() { QNAN32 } else { v.to_bits() };
    }
    #[inline]
    pub fn d(&self, i: usize) -> f64 {
        let i = i & 0xE;
        f64::from_bits((self.fr[i] as u64) << 32 | self.fr[i + 1] as u64)
    }
    #[inline]
    fn set_d(&mut self, i: usize, v: f64) {
        let i = i & 0xE;
        let b = if v.is_nan() { QNAN64 } else { v.to_bits() };
        self.fr[i] = (b >> 32) as u32;
        self.fr[i + 1] = b as u32;
    }

    /// A 64-bit register pair for SZ = 1 moves: an odd number selects
    /// the XD pair (the other bank).
    #[inline]
    fn pair(&self, i: usize) -> u64 {
        let (bank, j) = if i & 1 != 0 {
            (&self.xf, i & 0xE)
        } else {
            (&self.fr, i)
        };
        bank[j] as u64 | (bank[j + 1] as u64) << 32
    }
    #[inline]
    fn set_pair(&mut self, i: usize, v: u64) {
        let (bank, j) = if i & 1 != 0 {
            (&mut self.xf, i & 0xE)
        } else {
            (&mut self.fr, i)
        };
        bank[j] = v as u32;
        bank[j + 1] = (v >> 32) as u32;
    }

    #[inline]
    fn fpu_off(&mut self, in_slot: bool) -> bool {
        if self.sr & SR_FD != 0 && !self.flat {
            self.exc = if in_slot {
                evt::SLOT_FPU_DISABLED
            } else {
                evt::FPU_DISABLED
            };
            return true;
        }
        false
    }

    /// STS / LDS / STS.L / LDS.L of FPUL and FPSCR.
    pub(crate) fn fpu_sys<B: Bus>(&mut self, b: &mut B, op: u16, _pc: u32, in_slot: bool) -> u32 {
        if self.fpu_off(in_slot) {
            return 1;
        }
        let n = ((op >> 8) & 0xF) as usize;
        match (op >> 12, op & 0xFF) {
            (0x0, 0x5A) => self.r[n] = self.fpul,
            (0x0, 0x6A) => self.r[n] = self.fpscr,
            (0x4, 0x5A) => self.fpul = self.r[n],
            (0x4, 0x6A) => {
                let v = self.r[n];
                self.set_fpscr(v);
            }
            (0x4, 0x52) | (0x4, 0x62) => {
                let v = if op & 0xFF == 0x52 {
                    self.fpul
                } else {
                    self.fpscr
                };
                let a = self.r[n].wrapping_sub(4);
                wr!(self, b, write32, a, v);
                self.r[n] = a;
            }
            (0x4, 0x56) | (0x4, 0x66) => {
                let v = rd!(self, b, read32, self.r[n]);
                self.r[n] = self.r[n].wrapping_add(4);
                if op & 0xFF == 0x56 {
                    self.fpul = v;
                } else {
                    self.set_fpscr(v);
                }
            }
            _ => unreachable!(),
        }
        1
    }

    pub(crate) fn exec_fpu<B: Bus>(&mut self, b: &mut B, op: u16, pc: u32, in_slot: bool) -> u32 {
        if self.fpu_off(in_slot) {
            return 1;
        }
        let n = ((op >> 8) & 0xF) as usize;
        let m = ((op >> 4) & 0xF) as usize;
        let pr = self.fpscr & FPSCR_PR != 0;
        let sz = self.fpscr & FPSCR_SZ != 0;
        match op & 0xF {
            0x0..=0x3 => {
                let k = op & 3;
                if pr {
                    let (x, y) = (self.d(n), self.d(m));
                    let r = match k {
                        0 => x + y,
                        1 => x - y,
                        2 => x * y,
                        _ => x / y,
                    };
                    self.set_d(n, r);
                    return if k == 3 { self.divide_cost(b, pc, in_slot, FDIV_LAT[1], n) } else { 2 };
                }
                let (x, y) = (self.f(n), self.f(m));
                let r = match k {
                    0 => x + y,
                    1 => x - y,
                    2 => x * y,
                    _ => x / y,
                };
                self.set_f(n, r);
                return if k == 3 { self.divide_cost(b, pc, in_slot, FDIV_LAT[0], n) } else { 1 };
            }
            0x4 => {
                let t = if pr {
                    self.d(n) == self.d(m)
                } else {
                    self.f(n) == self.f(m)
                };
                self.set_t(t);
            }
            0x5 => {
                let t = if pr {
                    self.d(n) > self.d(m)
                } else {
                    self.f(n) > self.f(m)
                };
                self.set_t(t);
            }
            0x6 => {
                let a = self.r[m].wrapping_add(self.r[0]);
                if sz {
                    let v = rd!(self, b, read64, a);
                    self.set_pair(n, v);
                } else {
                    self.fr[n] = rd!(self, b, read32, a);
                }
            }
            0x7 => {
                let a = self.r[n].wrapping_add(self.r[0]);
                if sz {
                    wr!(self, b, write64, a, self.pair(m));
                } else {
                    wr!(self, b, write32, a, self.fr[m]);
                }
            }
            0x8 | 0x9 => {
                let a = self.r[m];
                if sz {
                    let v = rd!(self, b, read64, a);
                    self.set_pair(n, v);
                } else {
                    self.fr[n] = rd!(self, b, read32, a);
                }
                if op & 0xF == 0x9 {
                    self.r[m] = a.wrapping_add(if sz { 8 } else { 4 });
                }
            }
            0xA => {
                let a = self.r[n];
                if sz {
                    wr!(self, b, write64, a, self.pair(m));
                } else {
                    wr!(self, b, write32, a, self.fr[m]);
                }
            }
            0xB => {
                let a = self.r[n].wrapping_sub(if sz { 8 } else { 4 });
                if sz {
                    wr!(self, b, write64, a, self.pair(m));
                } else {
                    wr!(self, b, write32, a, self.fr[m]);
                }
                self.r[n] = a;
            }
            0xC => {
                if sz {
                    let v = self.pair(m);
                    self.set_pair(n, v);
                } else {
                    self.fr[n] = self.fr[m];
                }
            }
            0xD => return self.fpu_misc(b, op, pc, in_slot, n, m, pr),
            0xE => {
                // FMAC FR0,FRm,FRn
                if pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                let r = (self.f(0) as f64 * self.f(m) as f64 + self.f(n) as f64) as f32;
                self.set_f(n, r);
            }
            _ => return self.undefined_fpu(b, op, pc, in_slot),
        }
        1
    }

    fn undefined_fpu<B: Bus>(&mut self, b: &mut B, op: u16, pc: u32, in_slot: bool) -> u32 {
        if !in_slot && b.undefined(pc, op) {
            self.exc = u32::MAX;
            return 1;
        }
        self.illegal = Some((pc, op));
        self.exc = if in_slot {
            evt::SLOT_ILLEGAL
        } else {
            evt::ILLEGAL
        };
        1
    }

    #[allow(clippy::too_many_arguments)]
    fn fpu_misc<B: Bus>(
        &mut self,
        b: &mut B,
        op: u16,
        pc: u32,
        in_slot: bool,
        n: usize,
        m: usize,
        pr: bool,
    ) -> u32 {
        match m {
            0x0 => self.fr[n] = self.fpul,
            0x1 => self.fpul = self.fr[n],
            0x2 => {
                // FLOAT FPUL
                let v = self.fpul as i32;
                if pr {
                    self.set_d(n, v as f64);
                } else {
                    self.set_f(n, v as f32);
                }
            }
            0x3 => {
                // FTRC: saturating, NaN -> the most negative value.
                let x = if pr { self.d(n) } else { self.f(n) as f64 };
                self.fpul = if x.is_nan() {
                    0x8000_0000
                } else if x >= 2147483648.0 {
                    0x7FFF_FFFF
                } else if x <= -2147483649.0 {
                    0x8000_0000
                } else {
                    x as i32 as u32
                };
            }
            0x4 => {
                let i = if pr { n & 0xE } else { n };
                self.fr[i] ^= 0x8000_0000;
            }
            0x5 => {
                let i = if pr { n & 0xE } else { n };
                self.fr[i] &= 0x7FFF_FFFF;
            }
            0x6 => {
                if pr {
                    let v = self.d(n).sqrt();
                    self.set_d(n, v);
                    return self.divide_cost(b, pc, in_slot, FSQRT_LAT[1], n);
                }
                let v = self.f(n).sqrt();
                self.set_f(n, v);
                return self.divide_cost(b, pc, in_slot, FSQRT_LAT[0], n);
            }
            0x7 => {
                // FSRRA
                if pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                let v = 1.0 / self.f(n).sqrt();
                self.set_f(n, v);
            }
            0x8 => {
                if pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                self.fr[n] = 0;
            }
            0x9 => {
                if pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                self.fr[n] = 0x3F80_0000;
            }
            0xA => {
                // FCNVSD FPUL,DRn
                if !pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                let v = f32::from_bits(self.fpul) as f64;
                self.set_d(n, v);
            }
            0xB => {
                // FCNVDS DRm,FPUL
                if !pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                self.fpul = (self.d(n) as f32).to_bits();
            }
            0xE => {
                // FIPR FVm,FVn
                if pr {
                    return self.undefined_fpu(b, op, pc, in_slot);
                }
                let vn = n & 0xC;
                let vm = (n & 3) << 2;
                let mut s = 0.0f64;
                for i in 0..4 {
                    s += self.f(vn + i) as f64 * self.f(vm + i) as f64;
                }
                self.set_f(vn + 3, s as f32);
            }
            0xF => {
                if n & 1 == 0 {
                    // FSCA FPUL,DRn
                    if pr {
                        return self.undefined_fpu(b, op, pc, in_slot);
                    }
                    let ang = (self.fpul & 0xFFFF) as f64 * (std::f64::consts::TAU / 65536.0);
                    self.set_f(n, ang.sin() as f32);
                    self.set_f(n + 1, ang.cos() as f32);
                    return 3;
                }
                match n {
                    0x1 | 0x5 | 0x9 | 0xD => {
                        // FTRV XMTRX,FVn
                        if pr {
                            return self.undefined_fpu(b, op, pc, in_slot);
                        }
                        let vn = n & 0xC;
                        let v = [self.f(vn), self.f(vn + 1), self.f(vn + 2), self.f(vn + 3)];
                        let mut out = [0.0f32; 4];
                        for (i, o) in out.iter_mut().enumerate() {
                            let mut s = 0.0f64;
                            for (j, &x) in v.iter().enumerate() {
                                s += f32::from_bits(self.xf[i + 4 * j]) as f64 * x as f64;
                            }
                            *o = s as f32;
                        }
                        for (i, &o) in out.iter().enumerate() {
                            self.set_f(vn + i, o);
                        }
                        return 4;
                    }
                    0x3 => {
                        let v = self.fpscr ^ FPSCR_SZ;
                        self.set_fpscr(v);
                    }
                    0xB => {
                        if pr {
                            return self.undefined_fpu(b, op, pc, in_slot);
                        }
                        let v = self.fpscr ^ FPSCR_FR;
                        self.set_fpscr(v);
                    }
                    _ => return self.undefined_fpu(b, op, pc, in_slot),
                }
            }
            _ => return self.undefined_fpu(b, op, pc, in_slot),
        }
        1
    }
}
