//! ARM7 interpreter (ARMv4 ARM state) for embedded sound processors:
//! all data processing with the barrel shifter, PSR transfers,
//! multiplies (32 and 64-bit), single / halfword / signed loads and
//! stores, block transfers, swaps, branches, software interrupts,
//! undefined-instruction traps for coprocessor opcodes, the seven
//! processor modes with their banked registers, IRQ and FIQ.
//!
//! The Thumb state is not executed (a BX into it sets T and the core
//! then idles): the sound processors this serves have no Thumb.
//!
//! R15 reads as the instruction's address + 8 (+ 12 for a register-
//! specified shift amount), as on the three-stage pipeline.

use aruan_snap::{Reader, Result, Writer};

pub trait Bus {
    fn read8(&mut self, a: u32) -> u8;
    /// Halfword read at an even address.
    fn read16(&mut self, a: u32) -> u16;
    /// Word read at a word-aligned address.
    fn read32(&mut self, a: u32) -> u32;
    fn write8(&mut self, a: u32, v: u8);
    fn write16(&mut self, a: u32, v: u16);
    fn write32(&mut self, a: u32, v: u32);
    fn fetch32(&mut self, a: u32) -> u32 {
        self.read32(a)
    }
    /// The interrupt lines (IRQ, FIQ) when the board drives them; `None`
    /// = the core's own `irq` / `fiq` fields.
    fn lines(&mut self) -> Option<(bool, bool)> {
        None
    }
}

pub const MODE_USR: u32 = 0x10;
pub const MODE_FIQ: u32 = 0x11;
pub const MODE_IRQ: u32 = 0x12;
pub const MODE_SVC: u32 = 0x13;
pub const MODE_ABT: u32 = 0x17;
pub const MODE_UND: u32 = 0x1B;
pub const MODE_SYS: u32 = 0x1F;

const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;
const I: u32 = 1 << 7;
const F: u32 = 1 << 6;
const T: u32 = 1 << 5;

#[derive(Clone)]
pub struct Arm7 {
    /// R0-R14 of the current mode, R15 = address of the instruction
    /// to execute next.
    pub r: [u32; 16],
    pub cpsr: u32,
    /// SPSRs: fiq, svc, abt, irq, und.
    pub spsr: [u32; 5],
    /// Banked R8-R14: [user/system, fiq].
    pub bank_hi: [[u32; 7]; 2],
    /// Banked R13-R14: svc, abt, irq, und.
    pub bank_sp: [[u32; 2]; 4],
    pub irq: bool,
    pub fiq: bool,
    pub cycles: u64,
    pub halted: bool,
}

impl Default for Arm7 {
    fn default() -> Self {
        Self::new()
    }
}

fn spsr_index(mode: u32) -> Option<usize> {
    match mode {
        MODE_FIQ => Some(0),
        MODE_SVC => Some(1),
        MODE_ABT => Some(2),
        MODE_IRQ => Some(3),
        MODE_UND => Some(4),
        _ => None,
    }
}

fn sp_index(mode: u32) -> Option<usize> {
    match mode {
        MODE_SVC => Some(0),
        MODE_ABT => Some(1),
        MODE_IRQ => Some(2),
        MODE_UND => Some(3),
        _ => None,
    }
}

impl Arm7 {
    pub fn new() -> Arm7 {
        Arm7 {
            r: [0; 16],
            cpsr: MODE_SVC | I | F,
            spsr: [0; 5],
            bank_hi: [[0; 7]; 2],
            bank_sp: [[0; 2]; 4],
            irq: false,
            fiq: false,
            cycles: 0,
            halted: false,
        }
    }

    pub fn reset(&mut self) {
        let c = self.cycles;
        *self = Arm7::new();
        self.cycles = c;
    }

    pub fn mode(&self) -> u32 {
        self.cpsr & 0x1F
    }

    /// Store the current mode's banked registers.
    fn save_bank(&mut self, mode: u32) {
        if mode == MODE_FIQ {
            self.bank_hi[1].copy_from_slice(&self.r[8..15]);
            return;
        }
        self.bank_hi[0][..5].copy_from_slice(&self.r[8..13]);
        match sp_index(mode) {
            Some(i) => self.bank_sp[i] = [self.r[13], self.r[14]],
            None => self.bank_hi[0][5..].copy_from_slice(&self.r[13..15]),
        }
    }

    fn load_bank(&mut self, mode: u32) {
        if mode == MODE_FIQ {
            let b = self.bank_hi[1];
            self.r[8..15].copy_from_slice(&b);
            return;
        }
        let b = self.bank_hi[0];
        self.r[8..13].copy_from_slice(&b[..5]);
        match sp_index(mode) {
            Some(i) => {
                self.r[13] = self.bank_sp[i][0];
                self.r[14] = self.bank_sp[i][1];
            }
            None => self.r[13..15].copy_from_slice(&b[5..]),
        }
    }

    /// Write the current mode's R8-R14 back to their bank storage.
    pub fn bank_out(&mut self) {
        let m = self.mode();
        self.save_bank(m);
    }

    /// Reload R8-R14 of the current mode from their bank storage.
    pub fn bank_in(&mut self) {
        let m = self.mode();
        self.load_bank(m);
    }

    /// Switch mode, banking registers.
    pub fn set_mode(&mut self, mode: u32) {
        let old = self.mode();
        if old != mode {
            self.save_bank(old);
            // User and system share the user bank; R13/R14 of user mode
            // live in bank_hi[0] (indices 5, 6).
            self.load_bank(mode);
        }
        self.cpsr = (self.cpsr & !0x1F) | mode;
    }

    /// Write the CPSR (mode bit 4 always reads as set).
    pub fn set_cpsr(&mut self, v: u32) {
        let v = v | 0x10;
        self.set_mode(v & 0x1F);
        self.cpsr = v;
    }

    /// The current mode's SPSR (user / system have none: it reads as
    /// the CPSR).
    pub fn spsr(&self) -> u32 {
        spsr_index(self.mode()).map_or(self.cpsr, |i| self.spsr[i])
    }

    fn set_spsr(&mut self, v: u32) {
        if let Some(i) = spsr_index(self.mode()) {
            self.spsr[i] = v;
        }
    }

    /// A user-bank register (for STM / LDM with the S bit).
    fn user_reg(&self, i: usize) -> u32 {
        let m = self.mode();
        if i < 8 || i == 15 {
            return self.r[i];
        }
        if m == MODE_FIQ {
            return self.bank_hi[0][i - 8];
        }
        if i >= 13 && sp_index(m).is_some() {
            return self.bank_hi[0][i - 8];
        }
        self.r[i]
    }

    fn set_user_reg(&mut self, i: usize, v: u32) {
        let m = self.mode();
        if i < 8 || i == 15 {
            self.r[i] = v;
        } else if m == MODE_FIQ || (i >= 13 && sp_index(m).is_some()) {
            self.bank_hi[0][i - 8] = v;
        } else {
            self.r[i] = v;
        }
    }

    /// Take an exception: mode, return address in R14, vector.
    fn exception(&mut self, mode: u32, vector: u32, ret: u32) {
        let old = self.cpsr;
        self.set_mode(mode);
        self.set_spsr(old);
        self.r[14] = ret;
        self.cpsr = (self.cpsr & !T) | I | if mode == MODE_FIQ { F } else { 0 };
        self.r[15] = vector;
    }

    #[inline]
    fn cond(&self, c: u32) -> bool {
        let f = self.cpsr;
        let (n, z, cc, v) = (f & N != 0, f & Z != 0, f & C != 0, f & V != 0);
        match c {
            0 => z,
            1 => !z,
            2 => cc,
            3 => !cc,
            4 => n,
            5 => !n,
            6 => v,
            7 => !v,
            8 => cc && !z,
            9 => !cc || z,
            10 => n == v,
            11 => n != v,
            12 => !z && n == v,
            13 => z || n != v,
            14 => true,
            _ => false,
        }
    }

    #[inline]
    fn set_nz(&mut self, v: u32) {
        self.cpsr = (self.cpsr & !(N | Z)) | (v & N) | if v == 0 { Z } else { 0 };
    }

    #[inline]
    fn set_c(&mut self, c: bool) {
        self.cpsr = (self.cpsr & !C) | if c { C } else { 0 };
    }

    #[inline]
    fn set_v(&mut self, v: bool) {
        self.cpsr = (self.cpsr & !V) | if v { V } else { 0 };
    }

    /// Run until `cycles` reaches `until`.
    pub fn run<B: Bus>(&mut self, b: &mut B, until: u64) {
        while self.cycles < until {
            if let Some((irq, fiq)) = b.lines() {
                self.irq = irq;
                self.fiq = fiq;
            }
            if self.fiq && self.cpsr & F == 0 {
                let ret = self.r[15].wrapping_add(4);
                self.exception(MODE_FIQ, 0x1C, ret);
                self.halted = false;
            } else if self.irq && self.cpsr & I == 0 {
                let ret = self.r[15].wrapping_add(4);
                self.exception(MODE_IRQ, 0x18, ret);
                self.halted = false;
            }
            if self.halted || self.cpsr & T != 0 {
                self.cycles = until;
                break;
            }
            let c = self.step(b);
            self.cycles += c as u64;
        }
    }

    /// Execute one instruction; returns the clocks used.
    pub fn step<B: Bus>(&mut self, b: &mut B) -> u32 {
        let pc = self.r[15] & !3;
        let op = b.fetch32(pc);
        self.r[15] = pc.wrapping_add(4);
        if !self.cond(op >> 28) {
            return 1;
        }
        self.exec(b, op, pc)
    }

    /// R15 as an operand.
    #[inline]
    fn reg(&self, i: usize, pc: u32) -> u32 {
        if i == 15 {
            pc.wrapping_add(8)
        } else {
            self.r[i]
        }
    }

    fn exec<B: Bus>(&mut self, b: &mut B, op: u32, pc: u32) -> u32 {
        match (op >> 25) & 7 {
            0 => {
                if op & 0x0FFF_FFF0 == 0x012F_FF10 {
                    // BX
                    let t = self.reg((op & 15) as usize, pc);
                    if t & 1 != 0 {
                        self.cpsr |= T;
                    }
                    self.r[15] = t & !1;
                    return 3;
                }
                if op & 0x0FC0_00F0 == 0x0000_0090 {
                    return self.multiply(op, pc);
                }
                if op & 0x0F80_00F0 == 0x0080_0090 {
                    return self.multiply_long(op, pc);
                }
                if op & 0x0FB0_0FF0 == 0x0100_0090 {
                    return self.swap(b, op, pc);
                }
                if op & 0x0E00_0090 == 0x0000_0090 && op & 0x60 != 0 {
                    return self.halfword(b, op, pc);
                }
                if op & 0x0190_0000 == 0x0100_0000 {
                    return self.psr(op, pc);
                }
                self.data_proc(op, pc)
            }
            1 => {
                if op & 0x0190_0000 == 0x0100_0000 {
                    return self.psr(op, pc);
                }
                self.data_proc(op, pc)
            }
            2 | 3 => {
                if (op >> 25) & 7 == 3 && op & 0x10 != 0 {
                    return self.undefined(pc);
                }
                self.single(b, op, pc)
            }
            4 => self.block(b, op, pc),
            5 => {
                let off = (((op & 0xFF_FFFF) << 8) as i32 >> 6) as u32;
                if op & (1 << 24) != 0 {
                    self.r[14] = pc.wrapping_add(4);
                }
                self.r[15] = pc.wrapping_add(8).wrapping_add(off);
                3
            }
            6 => self.undefined(pc),
            _ => {
                if op & (1 << 24) != 0 {
                    // SWI
                    self.exception(MODE_SVC, 0x08, pc.wrapping_add(4));
                    3
                } else {
                    self.undefined(pc)
                }
            }
        }
    }

    fn undefined(&mut self, pc: u32) -> u32 {
        self.exception(MODE_UND, 0x04, pc.wrapping_add(4));
        3
    }

    /// Barrel shifter: (value, carry out).
    fn shift(&self, kind: u32, v: u32, amount: u32, imm: bool) -> (u32, bool) {
        let c = self.cpsr & C != 0;
        match kind {
            0 => match amount {
                0 => (v, c),
                1..=31 => (v << amount, (v >> (32 - amount)) & 1 != 0),
                32 => (0, v & 1 != 0),
                _ => (0, false),
            },
            1 => {
                let amount = if imm && amount == 0 { 32 } else { amount };
                match amount {
                    0 => (v, c),
                    1..=31 => (v >> amount, (v >> (amount - 1)) & 1 != 0),
                    32 => (0, v >> 31 != 0),
                    _ => (0, false),
                }
            }
            2 => {
                let amount = if imm && amount == 0 { 32 } else { amount };
                match amount {
                    0 => (v, c),
                    1..=31 => (((v as i32) >> amount) as u32, (v >> (amount - 1)) & 1 != 0),
                    _ => (((v as i32) >> 31) as u32, v >> 31 != 0),
                }
            }
            _ => {
                if imm && amount == 0 {
                    // RRX
                    ((v >> 1) | (c as u32) << 31, v & 1 != 0)
                } else if amount == 0 {
                    (v, c)
                } else {
                    let a = amount & 31;
                    if a == 0 {
                        (v, v >> 31 != 0)
                    } else {
                        (v.rotate_right(a), (v >> (a - 1)) & 1 != 0)
                    }
                }
            }
        }
    }

    /// The second operand of a data-processing instruction.
    fn operand2(&self, op: u32, pc: u32) -> (u32, bool, bool) {
        if op & (1 << 25) != 0 {
            let imm = op & 0xFF;
            let rot = ((op >> 8) & 15) * 2;
            let v = imm.rotate_right(rot);
            let c = if rot == 0 {
                self.cpsr & C != 0
            } else {
                v >> 31 != 0
            };
            return (v, c, false);
        }
        let rm = (op & 15) as usize;
        let kind = (op >> 5) & 3;
        if op & 0x10 != 0 {
            // Register-specified amount: R15 reads 12 ahead.
            let rs = ((op >> 8) & 15) as usize;
            let amount = self.reg(rs, pc) & 0xFF;
            let v = if rm == 15 {
                pc.wrapping_add(12)
            } else {
                self.r[rm]
            };
            let (r, c) = self.shift(kind, v, amount, false);
            (r, c, true)
        } else {
            let amount = (op >> 7) & 31;
            let (r, c) = self.shift(kind, self.reg(rm, pc), amount, true);
            (r, c, false)
        }
    }

    fn data_proc(&mut self, op: u32, pc: u32) -> u32 {
        let opc = (op >> 21) & 15;
        let s = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 15) as usize;
        let rd = ((op >> 12) & 15) as usize;
        let (op2, sc, regshift) = self.operand2(op, pc);
        let a = if rn == 15 && regshift {
            pc.wrapping_add(12)
        } else {
            self.reg(rn, pc)
        };
        let cin = (self.cpsr & C != 0) as u32;
        let (res, write) = match opc {
            0 | 8 => (a & op2, opc == 0),
            1 | 9 => (a ^ op2, opc == 1),
            2 | 10 => (a.wrapping_sub(op2), opc == 2),
            3 => (op2.wrapping_sub(a), true),
            4 | 11 => (a.wrapping_add(op2), opc == 4),
            5 => (a.wrapping_add(op2).wrapping_add(cin), true),
            6 => (a.wrapping_sub(op2).wrapping_sub(1 - cin), true),
            7 => (op2.wrapping_sub(a).wrapping_sub(1 - cin), true),
            12 => (a | op2, true),
            13 => (op2, true),
            14 => (a & !op2, true),
            _ => (!op2, true),
        };
        if s {
            if rd == 15 && spsr_index(self.mode()).is_some() {
                // Return from exception (and the TSTP / TEQP / CMPP /
                // CMNP forms): CPSR from SPSR. Modes without an SPSR
                // just set the flags.
                let sp = self.spsr();
                self.set_cpsr(sp);
            } else {
                self.set_nz(res);
                match opc {
                    2 | 10 => {
                        self.set_c(a >= op2);
                        self.set_v(((a ^ op2) & (a ^ res)) >> 31 != 0);
                    }
                    3 => {
                        self.set_c(op2 >= a);
                        self.set_v(((op2 ^ a) & (op2 ^ res)) >> 31 != 0);
                    }
                    4 | 11 => {
                        self.set_c(res < a);
                        self.set_v((!(a ^ op2) & (a ^ res)) >> 31 != 0);
                    }
                    5 => {
                        let full = a as u64 + op2 as u64 + cin as u64;
                        self.set_c(full >> 32 != 0);
                        self.set_v((!(a ^ op2) & (a ^ res)) >> 31 != 0);
                    }
                    6 => {
                        self.set_c(a as u64 >= op2 as u64 + (1 - cin) as u64);
                        self.set_v(((a ^ op2) & (a ^ res)) >> 31 != 0);
                    }
                    7 => {
                        self.set_c(op2 as u64 >= a as u64 + (1 - cin) as u64);
                        self.set_v(((op2 ^ a) & (op2 ^ res)) >> 31 != 0);
                    }
                    _ => self.set_c(sc),
                }
            }
        }
        if write {
            self.r[rd] = res;
            if rd == 15 {
                return 3;
            }
        }
        1 + regshift as u32
    }

    fn psr(&mut self, op: u32, pc: u32) -> u32 {
        let spsr = op & (1 << 22) != 0;
        if op & (1 << 21) == 0 {
            // MRS
            let rd = ((op >> 12) & 15) as usize;
            self.r[rd] = if spsr { self.spsr() } else { self.cpsr };
            return 1;
        }
        // MSR
        let v = if op & (1 << 25) != 0 {
            (op & 0xFF).rotate_right(((op >> 8) & 15) * 2)
        } else {
            self.reg((op & 15) as usize, pc)
        };
        let mut mask = 0u32;
        for (bit, m) in [
            (19, 0xFF00_0000u32),
            (18, 0x00FF_0000),
            (17, 0x0000_FF00),
            (16, 0x0000_00FF),
        ] {
            if op & (1 << bit) != 0 {
                mask |= m;
            }
        }
        if self.mode() == MODE_USR && !spsr {
            mask &= 0xFF00_0000;
        }
        if spsr {
            if spsr_index(self.mode()).is_some() {
                let old = self.spsr();
                self.set_spsr((old & !mask) | (v & mask));
            }
        } else {
            // MSR never changes the state bit.
            let new = (self.cpsr & !mask) | (v & mask & !T);
            self.set_cpsr(new);
        }
        1
    }

    fn multiply(&mut self, op: u32, pc: u32) -> u32 {
        let rd = ((op >> 16) & 15) as usize;
        let rn = ((op >> 12) & 15) as usize;
        let rs = ((op >> 8) & 15) as usize;
        let rm = (op & 15) as usize;
        let mut res = self.reg(rm, pc).wrapping_mul(self.reg(rs, pc));
        if op & (1 << 21) != 0 {
            res = res.wrapping_add(self.reg(rn, pc));
        }
        self.r[rd] = res;
        if op & (1 << 20) != 0 {
            self.set_nz(res);
            self.set_c(false);
        }
        3
    }

    fn multiply_long(&mut self, op: u32, pc: u32) -> u32 {
        let hi = ((op >> 16) & 15) as usize;
        let lo = ((op >> 12) & 15) as usize;
        let (a, b) = (
            self.reg((op & 15) as usize, pc),
            self.reg(((op >> 8) & 15) as usize, pc),
        );
        let signed = op & (1 << 22) != 0;
        let mut res: u64 = if signed {
            ((a as i32 as i64) * (b as i32 as i64)) as u64
        } else {
            a as u64 * b as u64
        };
        if op & (1 << 21) != 0 {
            res = res.wrapping_add((self.r[hi] as u64) << 32 | self.r[lo] as u64);
        }
        self.r[lo] = res as u32;
        self.r[hi] = (res >> 32) as u32;
        if op & (1 << 20) != 0 {
            self.cpsr = (self.cpsr & !(N | Z | C))
                | if res >> 63 != 0 { N } else { 0 }
                | if res == 0 { Z } else { 0 };
        }
        4
    }

    fn swap<B: Bus>(&mut self, b: &mut B, op: u32, pc: u32) -> u32 {
        let rn = ((op >> 16) & 15) as usize;
        let rd = ((op >> 12) & 15) as usize;
        let rm = (op & 15) as usize;
        let a = self.reg(rn, pc);
        let src = self.reg(rm, pc);
        if op & (1 << 22) != 0 {
            let v = b.read8(a);
            b.write8(a, src as u8);
            self.r[rd] = v as u32;
        } else {
            let v = b.read32(a & !3).rotate_right((a & 3) * 8);
            b.write32(a & !3, src);
            self.r[rd] = v;
        }
        4
    }

    fn halfword<B: Bus>(&mut self, b: &mut B, op: u32, pc: u32) -> u32 {
        let pre = op & (1 << 24) != 0;
        let up = op & (1 << 23) != 0;
        let wb = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 15) as usize;
        let rd = ((op >> 12) & 15) as usize;
        let off = if op & (1 << 22) != 0 {
            (op >> 4) & 0xF0 | op & 15
        } else {
            self.reg((op & 15) as usize, pc)
        };
        let base = self.reg(rn, pc);
        let moved = if up {
            base.wrapping_add(off)
        } else {
            base.wrapping_sub(off)
        };
        let a = if pre { moved } else { base };
        let kind = (op >> 5) & 3;
        if load {
            let v = match kind {
                1 => {
                    let h = b.read16(a & !1) as u32;
                    h.rotate_right((a & 1) * 8)
                }
                2 => b.read8(a) as i8 as i32 as u32,
                _ => {
                    // At an odd address: the sign-extended high byte.
                    let h = b.read16(a & !1) as i16 as i32;
                    (if a & 1 != 0 { h >> 8 } else { h }) as u32
                }
            };
            if !pre || wb {
                self.r[rn] = moved;
            }
            self.r[rd] = v;
            3
        } else {
            let v = if rd == 15 {
                pc.wrapping_add(12)
            } else {
                self.r[rd]
            };
            b.write16(a & !1, v as u16);
            if !pre || wb {
                self.r[rn] = moved;
            }
            2
        }
    }

    fn single<B: Bus>(&mut self, b: &mut B, op: u32, pc: u32) -> u32 {
        let pre = op & (1 << 24) != 0;
        let up = op & (1 << 23) != 0;
        let byte = op & (1 << 22) != 0;
        let wb = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 15) as usize;
        let rd = ((op >> 12) & 15) as usize;
        let off = if op & (1 << 25) == 0 {
            op & 0xFFF
        } else {
            let (v, _) = self.shift(
                (op >> 5) & 3,
                self.reg((op & 15) as usize, pc),
                (op >> 7) & 31,
                true,
            );
            v
        };
        let base = self.reg(rn, pc);
        let moved = if up {
            base.wrapping_add(off)
        } else {
            base.wrapping_sub(off)
        };
        let a = if pre { moved } else { base };
        if load {
            let v = if byte {
                b.read8(a) as u32
            } else {
                b.read32(a & !3).rotate_right((a & 3) * 8)
            };
            if !pre || wb {
                self.r[rn] = moved;
            }
            self.r[rd] = v;
            if rd == 15 {
                return 5;
            }
            3
        } else {
            let v = if rd == 15 {
                pc.wrapping_add(12)
            } else {
                self.r[rd]
            };
            if byte {
                b.write8(a, v as u8);
            } else {
                b.write32(a & !3, v);
            }
            if !pre || wb {
                self.r[rn] = moved;
            }
            2
        }
    }

    fn block<B: Bus>(&mut self, b: &mut B, op: u32, pc: u32) -> u32 {
        let pre = op & (1 << 24) != 0;
        let up = op & (1 << 23) != 0;
        let s = op & (1 << 22) != 0;
        let wb = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 15) as usize;
        let mut list = op & 0xFFFF;
        let base = self.reg(rn, pc);
        let empty = list == 0;
        if empty {
            // An empty list moves R15 and steps the base by 64 bytes.
            list = 1 << 15;
        }
        let n = if empty { 16 } else { list.count_ones() };
        let mut a = match (up, pre) {
            (true, false) => base,
            (true, true) => base.wrapping_add(4),
            (false, true) => base.wrapping_sub(n * 4),
            (false, false) => base.wrapping_sub(n * 4).wrapping_add(4),
        };
        let end = if up {
            base.wrapping_add(n * 4)
        } else {
            base.wrapping_sub(n * 4)
        };
        let user = s && !(load && list & (1 << 15) != 0);
        let mut first = true;
        if load {
            if wb {
                if user {
                    self.set_user_reg(rn, end)
                } else {
                    self.r[rn] = end
                }
            }
            for i in 0..16 {
                if list & (1 << i) == 0 {
                    continue;
                }
                let v = b.read32(a & !3);
                a = a.wrapping_add(4);
                if user {
                    self.set_user_reg(i, v);
                } else {
                    self.r[i] = v;
                }
                if i == 15 {
                    if s {
                        let sp = self.spsr();
                        self.set_cpsr(sp);
                    }
                }
            }
        } else {
            for i in 0..16 {
                if list & (1 << i) == 0 {
                    continue;
                }
                let v = if i == 15 {
                    pc.wrapping_add(12)
                } else if i == rn && !first && wb {
                    end
                } else if user {
                    self.user_reg(i)
                } else {
                    self.r[i]
                };
                b.write32(a & !3, v);
                a = a.wrapping_add(4);
                first = false;
            }
            if wb {
                // A user-bank transfer writes the user bank's base back.
                if user {
                    self.set_user_reg(rn, end)
                } else {
                    self.r[rn] = end
                }
            }
        }
        n + 2
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32s(&self.r);
        w.u32(self.cpsr);
        w.u32s(&self.spsr);
        for b in &self.bank_hi {
            w.u32s(b);
        }
        for b in &self.bank_sp {
            w.u32s(b);
        }
        w.bool(self.irq);
        w.bool(self.fiq);
        w.u64(self.cycles);
        w.bool(self.halted);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let regs = r.u32s()?;
        if regs.len() != 16 {
            return Err("ARM7 registers".into());
        }
        self.r.copy_from_slice(&regs);
        self.cpsr = r.u32()?;
        let sp = r.u32s()?;
        if sp.len() != 5 {
            return Err("ARM7 SPSRs".into());
        }
        self.spsr.copy_from_slice(&sp);
        for b in self.bank_hi.iter_mut() {
            let v = r.u32s()?;
            if v.len() != 7 {
                return Err("ARM7 banks".into());
            }
            b.copy_from_slice(&v);
        }
        for b in self.bank_sp.iter_mut() {
            let v = r.u32s()?;
            if v.len() != 2 {
                return Err("ARM7 banks".into());
            }
            b.copy_from_slice(&v);
        }
        self.irq = r.bool()?;
        self.fiq = r.bool()?;
        self.cycles = r.u64()?;
        self.halted = r.bool()?;
        Ok(())
    }
}
