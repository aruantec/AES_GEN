//! Integer and system instructions. FPU opcodes (group F and the FPU
//! system-register moves) are in `fpu.rs`.

use crate::{Bus, SR_M, SR_MD, SR_Q, SR_S, SR_T, Sh4, evt, sext8, sext12, sext16};

/// Read through the core; an exception ends the instruction at once
/// (nothing after the access happens).
macro_rules! rd {
    ($s:ident, $b:ident, $f:ident, $a:expr) => {{
        let v = $s.$f($b, $a);
        if $s.exc != 0 {
            return 1;
        }
        v
    }};
}
macro_rules! wr {
    ($s:ident, $b:ident, $f:ident, $a:expr, $v:expr) => {{
        $s.$f($b, $a, $v);
        if $s.exc != 0 {
            return 1;
        }
    }};
}
pub(crate) use {rd, wr};

impl Sh4 {
    /// The delay-slot instruction of a branch at `branch_pc`, then the
    /// jump to `target`. PC-relative operands in the slot count from the
    /// branch destination (the manual's Delay_Slot operation).
    pub(crate) fn delay<B: Bus>(&mut self, b: &mut B, branch_pc: u32, target: u32) -> u32 {
        let slot = branch_pc.wrapping_add(2);
        let op = self.fetch(b, slot);
        if self.exc != 0 {
            return 1;
        }
        self.pc = target;
        let c = self.exec(b, op, target, true);
        if self.exc != 0 && self.exc != u32::MAX {
            // An exception in the slot returns to the branch.
            return c;
        }
        self.pc = target;
        c + 1
    }

    fn undefined<B: Bus>(&mut self, b: &mut B, op: u16, pc: u32, in_slot: bool) -> u32 {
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

    /// A branch placed in a delay slot.
    fn slot_branch(&mut self, op: u16, pc: u32) -> u32 {
        self.illegal = Some((pc, op));
        self.exc = evt::SLOT_ILLEGAL;
        1
    }

    pub(crate) fn exec<B: Bus>(&mut self, b: &mut B, op: u16, pc: u32, in_slot: bool) -> u32 {
        let o = op as u32;
        let n = ((op >> 8) & 0xF) as usize;
        let m = ((op >> 4) & 0xF) as usize;
        let imm = o & 0xFF;
        let d4 = o & 0xF;
        match op >> 12 {
            0x0 => match op & 0xF {
                0x2 => {
                    // STC
                    if m & 8 != 0 {
                        self.r[n] = self.rb[m & 7];
                        return 2;
                    }
                    self.r[n] = match m {
                        0 => self.sr,
                        1 => self.gbr,
                        2 => self.vbr,
                        3 => self.ssr,
                        4 => self.spc,
                        _ => return self.undefined(b, op, pc, in_slot),
                    };
                    return 2;
                }
                0x3 => match m {
                    0 | 2 => {
                        // BSRF / BRAF
                        if in_slot {
                            return self.slot_branch(op, pc);
                        }
                        let t = pc.wrapping_add(4).wrapping_add(self.r[n]);
                        if m == 0 {
                            self.pr = pc.wrapping_add(4);
                        }
                        return self.delay(b, pc, t) + 1;
                    }
                    8 => {
                        let a = self.r[n];
                        self.pref(b, a);
                        if self.exc != 0 {
                            return 1;
                        }
                    }
                    9 | 0xA | 0xB => {} // OCBI / OCBP / OCBWB: no cache model
                    0xC => {
                        // MOVCA.L R0,@Rn
                        wr!(self, b, write32, self.r[n], self.r[0]);
                    }
                    _ => return self.undefined(b, op, pc, in_slot),
                },
                0x4 => wr!(
                    self,
                    b,
                    write8,
                    self.r[n].wrapping_add(self.r[0]),
                    self.r[m] as u8
                ),
                0x5 => wr!(
                    self,
                    b,
                    write16,
                    self.r[n].wrapping_add(self.r[0]),
                    self.r[m] as u16
                ),
                0x6 => wr!(
                    self,
                    b,
                    write32,
                    self.r[n].wrapping_add(self.r[0]),
                    self.r[m]
                ),
                0x7 => {
                    self.macl = self.r[n].wrapping_mul(self.r[m]);
                    return 2;
                }
                0x8 => match op {
                    0x0008 => self.sr &= !SR_T,
                    0x0018 => self.sr |= SR_T,
                    0x0028 => {
                        self.mach = 0;
                        self.macl = 0;
                    }
                    0x0038 => {
                        // LDTLB
                        let (hi, lo, a) = (self.oc.pteh, self.oc.ptel, self.oc.ptea);
                        let urc = ((self.oc.mmucr >> 10) & 0x3F) as usize;
                        self.tlb.load_entry(urc, hi, lo, a);
                    }
                    0x0048 => self.sr &= !SR_S,
                    0x0058 => self.sr |= SR_S,
                    _ => return self.undefined(b, op, pc, in_slot),
                },
                0x9 => match op & 0xFF {
                    0x09 if n == 0 => {}
                    0x19 if n == 0 => self.sr &= !(SR_M | SR_Q | SR_T),
                    0x29 => self.r[n] = self.sr & SR_T,
                    _ => return self.undefined(b, op, pc, in_slot),
                },
                0xA => match m {
                    0 => self.r[n] = self.mach,
                    1 => self.r[n] = self.macl,
                    2 => self.r[n] = self.pr,
                    3 => self.r[n] = self.sgr,
                    5 | 6 => return self.fpu_sys(b, op, pc, in_slot),
                    0xF => self.r[n] = self.dbr,
                    _ => return self.undefined(b, op, pc, in_slot),
                },
                0xB => match op {
                    0x000B => {
                        // RTS
                        if in_slot {
                            return self.slot_branch(op, pc);
                        }
                        let t = self.pr;
                        return self.delay(b, pc, t) + 1;
                    }
                    0x001B => {
                        self.sleeping = true;
                        return 4;
                    }
                    0x002B => {
                        // RTE: the slot still runs on the old SR's bank.
                        if in_slot {
                            return self.slot_branch(op, pc);
                        }
                        let t = self.spc;
                        let sr = self.ssr;
                        let c = self.delay(b, pc, t);
                        self.set_sr(sr);
                        self.oc.update_irq();
                        return c + 3;
                    }
                    _ => return self.undefined(b, op, pc, in_slot),
                },
                0xC => {
                    self.r[n] = sext8(rd!(self, b, read8, self.r[m].wrapping_add(self.r[0])) as u32)
                }
                0xD => {
                    self.r[n] =
                        sext16(rd!(self, b, read16, self.r[m].wrapping_add(self.r[0])) as u32)
                }
                0xE => self.r[n] = rd!(self, b, read32, self.r[m].wrapping_add(self.r[0])),
                0xF => {
                    // MAC.L @Rm+,@Rn+
                    let x = rd!(self, b, read32, self.r[n]) as i32 as i64;
                    let rn = self.r[n].wrapping_add(4);
                    let rm = if n == m { rn } else { self.r[m] };
                    let y = rd!(self, b, read32, rm) as i32 as i64;
                    self.r[n] = rn;
                    self.r[m] = rm.wrapping_add(4);
                    let acc = ((self.mach as u64) << 32 | self.macl as u64) as i64;
                    let mut res = acc.wrapping_add(x * y);
                    if self.sr & SR_S != 0 {
                        res = res.clamp(-(1i64 << 47), (1i64 << 47) - 1);
                    }
                    self.mach = (res >> 32) as u32;
                    self.macl = res as u32;
                    return 2;
                }
                _ => return self.undefined(b, op, pc, in_slot),
            },
            0x1 => wr!(self, b, write32, self.r[n].wrapping_add(d4 * 4), self.r[m]),
            0x2 => match op & 0xF {
                0x0 => wr!(self, b, write8, self.r[n], self.r[m] as u8),
                0x1 => wr!(self, b, write16, self.r[n], self.r[m] as u16),
                0x2 => wr!(self, b, write32, self.r[n], self.r[m]),
                0x4 => {
                    let a = self.r[n].wrapping_sub(1);
                    wr!(self, b, write8, a, self.r[m] as u8);
                    self.r[n] = a;
                }
                0x5 => {
                    let a = self.r[n].wrapping_sub(2);
                    wr!(self, b, write16, a, self.r[m] as u16);
                    self.r[n] = a;
                }
                0x6 => {
                    let a = self.r[n].wrapping_sub(4);
                    wr!(self, b, write32, a, self.r[m]);
                    self.r[n] = a;
                }
                0x7 => {
                    // DIV0S
                    let q = self.r[n] >> 31 != 0;
                    let mm = self.r[m] >> 31 != 0;
                    self.sr = (self.sr & !(SR_Q | SR_M | SR_T))
                        | if q { SR_Q } else { 0 }
                        | if mm { SR_M } else { 0 }
                        | (q != mm) as u32;
                }
                0x8 => self.set_t(self.r[n] & self.r[m] == 0),
                0x9 => self.r[n] &= self.r[m],
                0xA => self.r[n] ^= self.r[m],
                0xB => self.r[n] |= self.r[m],
                0xC => {
                    let x = self.r[n] ^ self.r[m];
                    let any = x & 0xFF00_0000 == 0
                        || x & 0xFF_0000 == 0
                        || x & 0xFF00 == 0
                        || x & 0xFF == 0;
                    self.set_t(any);
                }
                0xD => self.r[n] = (self.r[n] >> 16) | (self.r[m] << 16),
                0xE => {
                    self.macl = (self.r[n] & 0xFFFF) * (self.r[m] & 0xFFFF);
                    return 2;
                }
                0xF => {
                    self.macl = ((self.r[n] as i16 as i32) * (self.r[m] as i16 as i32)) as u32;
                    return 2;
                }
                _ => return self.undefined(b, op, pc, in_slot),
            },
            0x3 => match op & 0xF {
                0x0 => self.set_t(self.r[n] == self.r[m]),
                0x2 => self.set_t(self.r[n] >= self.r[m]),
                0x3 => self.set_t(self.r[n] as i32 >= self.r[m] as i32),
                0x4 => self.div1(n, m),
                0x5 => {
                    let p = (self.r[n] as u64) * (self.r[m] as u64);
                    self.mach = (p >> 32) as u32;
                    self.macl = p as u32;
                    return 2;
                }
                0x6 => self.set_t(self.r[n] > self.r[m]),
                0x7 => self.set_t(self.r[n] as i32 > self.r[m] as i32),
                0x8 => self.r[n] = self.r[n].wrapping_sub(self.r[m]),
                0xA => {
                    let (x, y) = (self.r[n], self.r[m]);
                    let c = self.t() as u64;
                    self.r[n] = x.wrapping_sub(y).wrapping_sub(c as u32);
                    self.set_t((x as u64) < y as u64 + c);
                }
                0xB => {
                    let (r, o) = (self.r[n] as i32).overflowing_sub(self.r[m] as i32);
                    self.r[n] = r as u32;
                    self.set_t(o);
                }
                0xC => self.r[n] = self.r[n].wrapping_add(self.r[m]),
                0xD => {
                    let p = (self.r[n] as i32 as i64) * (self.r[m] as i32 as i64);
                    self.mach = (p >> 32) as u32;
                    self.macl = p as u32;
                    return 2;
                }
                0xE => {
                    let s = self.r[n] as u64 + self.r[m] as u64 + self.t() as u64;
                    self.r[n] = s as u32;
                    self.set_t(s >> 32 != 0);
                }
                0xF => {
                    let (r, o) = (self.r[n] as i32).overflowing_add(self.r[m] as i32);
                    self.r[n] = r as u32;
                    self.set_t(o);
                }
                _ => return self.undefined(b, op, pc, in_slot),
            },
            0x4 => return self.exec4(b, op, pc, n, m, in_slot),
            0x5 => self.r[n] = rd!(self, b, read32, self.r[m].wrapping_add(d4 * 4)),
            0x6 => match op & 0xF {
                0x0 => self.r[n] = sext8(rd!(self, b, read8, self.r[m]) as u32),
                0x1 => self.r[n] = sext16(rd!(self, b, read16, self.r[m]) as u32),
                0x2 => self.r[n] = rd!(self, b, read32, self.r[m]),
                0x3 => self.r[n] = self.r[m],
                0x4 => {
                    let v = sext8(rd!(self, b, read8, self.r[m]) as u32);
                    self.r[m] = self.r[m].wrapping_add(1);
                    self.r[n] = v;
                }
                0x5 => {
                    let v = sext16(rd!(self, b, read16, self.r[m]) as u32);
                    self.r[m] = self.r[m].wrapping_add(2);
                    self.r[n] = v;
                }
                0x6 => {
                    let v = rd!(self, b, read32, self.r[m]);
                    self.r[m] = self.r[m].wrapping_add(4);
                    self.r[n] = v;
                }
                0x7 => self.r[n] = !self.r[m],
                0x8 => {
                    self.r[n] = (self.r[m] & 0xFFFF_0000)
                        | ((self.r[m] & 0xFF) << 8)
                        | ((self.r[m] >> 8) & 0xFF)
                }
                0x9 => self.r[n] = self.r[m].rotate_left(16),
                0xA => {
                    let c = self.t() as u32;
                    let v = 0u32.wrapping_sub(self.r[m]).wrapping_sub(c);
                    self.set_t(self.r[m] != 0 || c != 0);
                    self.r[n] = v;
                }
                0xB => self.r[n] = 0u32.wrapping_sub(self.r[m]),
                0xC => self.r[n] = self.r[m] & 0xFF,
                0xD => self.r[n] = self.r[m] & 0xFFFF,
                0xE => self.r[n] = sext8(self.r[m]),
                0xF => self.r[n] = sext16(self.r[m]),
                _ => unreachable!(),
            },
            0x7 => self.r[n] = self.r[n].wrapping_add(sext8(imm)),
            0x8 => match n {
                0x0 => wr!(self, b, write8, self.r[m].wrapping_add(d4), self.r[0] as u8),
                0x1 => wr!(
                    self,
                    b,
                    write16,
                    self.r[m].wrapping_add(d4 * 2),
                    self.r[0] as u16
                ),
                0x4 => self.r[0] = sext8(rd!(self, b, read8, self.r[m].wrapping_add(d4)) as u32),
                0x5 => {
                    self.r[0] = sext16(rd!(self, b, read16, self.r[m].wrapping_add(d4 * 2)) as u32)
                }
                0x8 => self.set_t(self.r[0] == sext8(imm)),
                0x9 | 0xB | 0xD | 0xF => {
                    // BT / BF / BT/S / BF/S
                    if in_slot {
                        return self.slot_branch(op, pc);
                    }
                    let want = n == 0x9 || n == 0xD;
                    let taken = self.t() == want;
                    let t = pc.wrapping_add(4).wrapping_add(sext8(imm) << 1);
                    if n == 0x9 || n == 0xB {
                        if taken {
                            self.pc = t;
                            return 2;
                        }
                    } else if taken {
                        return self.delay(b, pc, t) + 1;
                    }
                }
                _ => return self.undefined(b, op, pc, in_slot),
            },
            0x9 => {
                let a = pc.wrapping_add(4).wrapping_add(imm * 2);
                self.r[n] = sext16(rd!(self, b, read16, a) as u32);
            }
            0xA | 0xB => {
                // BRA / BSR
                if in_slot {
                    return self.slot_branch(op, pc);
                }
                let t = pc.wrapping_add(4).wrapping_add(sext12(o) << 1);
                if op >> 12 == 0xB {
                    self.pr = pc.wrapping_add(4);
                }
                return self.delay(b, pc, t) + 1;
            }
            0xC => return self.exec_c(b, op, pc, in_slot),
            0xD => {
                let a = (pc & !3).wrapping_add(4).wrapping_add(imm * 4);
                self.r[n] = rd!(self, b, read32, a);
            }
            0xE => self.r[n] = sext8(imm),
            _ => return self.exec_fpu(b, op, pc, in_slot),
        }
        1
    }

    fn exec_c<B: Bus>(&mut self, b: &mut B, op: u16, pc: u32, in_slot: bool) -> u32 {
        let imm = op as u32 & 0xFF;
        match (op >> 8) & 0xF {
            0x0 => wr!(self, b, write8, self.gbr.wrapping_add(imm), self.r[0] as u8),
            0x1 => wr!(
                self,
                b,
                write16,
                self.gbr.wrapping_add(imm * 2),
                self.r[0] as u16
            ),
            0x2 => wr!(self, b, write32, self.gbr.wrapping_add(imm * 4), self.r[0]),
            0x3 => {
                // TRAPA
                if in_slot {
                    return self.slot_branch(op, pc);
                }
                self.oc.tra = imm << 2;
                self.oc.expevt = evt::TRAP;
                self.enter_trap(pc.wrapping_add(2));
                return 7;
            }
            0x4 => self.r[0] = sext8(rd!(self, b, read8, self.gbr.wrapping_add(imm)) as u32),
            0x5 => self.r[0] = sext16(rd!(self, b, read16, self.gbr.wrapping_add(imm * 2)) as u32),
            0x6 => self.r[0] = rd!(self, b, read32, self.gbr.wrapping_add(imm * 4)),
            0x7 => self.r[0] = (pc & !3).wrapping_add(4).wrapping_add(imm * 4),
            0x8 => self.set_t(self.r[0] & imm == 0),
            0x9 => self.r[0] &= imm,
            0xA => self.r[0] ^= imm,
            0xB => self.r[0] |= imm,
            0xC => {
                let v = rd!(self, b, read8, self.gbr.wrapping_add(self.r[0]));
                self.set_t(v as u32 & imm == 0);
                return 3;
            }
            0xD => {
                let a = self.gbr.wrapping_add(self.r[0]);
                let v = rd!(self, b, read8, a);
                wr!(self, b, write8, a, v & imm as u8);
                return 3;
            }
            0xE => {
                let a = self.gbr.wrapping_add(self.r[0]);
                let v = rd!(self, b, read8, a);
                wr!(self, b, write8, a, v ^ imm as u8);
                return 3;
            }
            _ => {
                let a = self.gbr.wrapping_add(self.r[0]);
                let v = rd!(self, b, read8, a);
                wr!(self, b, write8, a, v | imm as u8);
                return 3;
            }
        }
        1
    }

    fn enter_trap(&mut self, spc: u32) {
        self.spc = spc;
        self.ssr = self.sr;
        self.sgr = self.r[15];
        let sr = self.sr | SR_MD | crate::SR_RB | crate::SR_BL;
        self.set_sr(sr);
        self.pc = self.vbr.wrapping_add(0x100);
    }

    fn div1(&mut self, n: usize, m: usize) {
        let old_q = self.sr & SR_Q != 0;
        let mm = self.sr & SR_M != 0;
        let mut q = self.r[n] >> 31 != 0;
        let rm = self.r[m];
        self.r[n] = (self.r[n] << 1) | self.t() as u32;
        let tmp0 = self.r[n];
        let tmp1;
        if old_q == mm {
            self.r[n] = self.r[n].wrapping_sub(rm);
            tmp1 = self.r[n] > tmp0;
        } else {
            self.r[n] = self.r[n].wrapping_add(rm);
            tmp1 = self.r[n] < tmp0;
        }
        // The manual's table reduces to: new Q = old bit 31 XOR the
        // carry / borrow XOR M, for the add and the subtract case alike.
        q = q ^ tmp1 ^ mm;
        let t = q == mm;
        self.sr = (self.sr & !(SR_Q | SR_T)) | if q { SR_Q } else { 0 } | t as u32;
    }

    fn exec4<B: Bus>(
        &mut self,
        b: &mut B,
        op: u16,
        pc: u32,
        n: usize,
        m: usize,
        in_slot: bool,
    ) -> u32 {
        match op & 0xF {
            0xC => {
                // SHAD
                let s = self.r[m] as i32;
                let v = self.r[n];
                self.r[n] = if s >= 0 {
                    v << (s & 31)
                } else if s & 31 == 0 {
                    ((v as i32) >> 31) as u32
                } else {
                    ((v as i32) >> ((!s & 31) + 1)) as u32
                };
                return 1;
            }
            0xD => {
                // SHLD
                let s = self.r[m] as i32;
                let v = self.r[n];
                self.r[n] = if s >= 0 {
                    v << (s & 31)
                } else if s & 31 == 0 {
                    0
                } else {
                    v >> ((!s & 31) + 1)
                };
                return 1;
            }
            0xF => {
                // MAC.W @Rm+,@Rn+
                let x = rd!(self, b, read16, self.r[n]) as i16 as i64;
                let rn = self.r[n].wrapping_add(2);
                let rm = if n == m { rn } else { self.r[m] };
                let y = rd!(self, b, read16, rm) as i16 as i64;
                self.r[n] = rn;
                self.r[m] = rm.wrapping_add(2);
                if self.sr & SR_S != 0 {
                    let acc = self.macl as i32 as i64 + x * y;
                    if acc > i32::MAX as i64 {
                        self.macl = i32::MAX as u32;
                        self.mach |= 1;
                    } else if acc < i32::MIN as i64 {
                        self.macl = i32::MIN as u32;
                        self.mach |= 1;
                    } else {
                        self.macl = acc as u32;
                    }
                } else {
                    let acc = ((self.mach as u64) << 32 | self.macl as u64) as i64;
                    let r = acc.wrapping_add(x * y);
                    self.mach = (r >> 32) as u32;
                    self.macl = r as u32;
                }
                return 2;
            }
            _ => {}
        }
        let low = op & 0xFF;
        // Banked-register forms: 0100 nnnn 1mmm 0011 / 0111 / 1110.
        if low & 0x80 != 0 {
            let k = ((op >> 4) & 7) as usize;
            match op & 0xF {
                0x3 => {
                    let a = self.r[n].wrapping_sub(4);
                    wr!(self, b, write32, a, self.rb[k]);
                    self.r[n] = a;
                    return 2;
                }
                0x7 => {
                    let v = rd!(self, b, read32, self.r[n]);
                    self.r[n] = self.r[n].wrapping_add(4);
                    self.rb[k] = v;
                    return 2;
                }
                0xE => {
                    self.rb[k] = self.r[n];
                    return 2;
                }
                _ => {}
            }
        }
        match low {
            0x00 => {
                self.set_t(self.r[n] >> 31 != 0);
                self.r[n] <<= 1;
            }
            0x01 => {
                self.set_t(self.r[n] & 1 != 0);
                self.r[n] >>= 1;
            }
            0x02 | 0x12 | 0x22 => {
                let v = match low {
                    0x02 => self.mach,
                    0x12 => self.macl,
                    _ => self.pr,
                };
                let a = self.r[n].wrapping_sub(4);
                wr!(self, b, write32, a, v);
                self.r[n] = a;
            }
            0x32 | 0xF2 => {
                let v = if low == 0x32 { self.sgr } else { self.dbr };
                let a = self.r[n].wrapping_sub(4);
                wr!(self, b, write32, a, v);
                self.r[n] = a;
                return 2;
            }
            0x52 | 0x62 | 0x56 | 0x66 | 0x5A | 0x6A => return self.fpu_sys(b, op, pc, in_slot),
            0x03 | 0x13 | 0x23 | 0x33 | 0x43 => {
                let v = match low {
                    0x03 => self.sr,
                    0x13 => self.gbr,
                    0x23 => self.vbr,
                    0x33 => self.ssr,
                    _ => self.spc,
                };
                let a = self.r[n].wrapping_sub(4);
                wr!(self, b, write32, a, v);
                self.r[n] = a;
                return 2;
            }
            0x04 => {
                self.set_t(self.r[n] >> 31 != 0);
                self.r[n] = self.r[n].rotate_left(1);
            }
            0x05 => {
                self.set_t(self.r[n] & 1 != 0);
                self.r[n] = self.r[n].rotate_right(1);
            }
            0x06 | 0x16 | 0x26 => {
                let v = rd!(self, b, read32, self.r[n]);
                self.r[n] = self.r[n].wrapping_add(4);
                match low {
                    0x06 => self.mach = v,
                    0x16 => self.macl = v,
                    _ => self.pr = v,
                }
            }
            0x07 | 0x17 | 0x27 | 0x37 | 0x47 | 0xF6 => {
                let v = rd!(self, b, read32, self.r[n]);
                self.r[n] = self.r[n].wrapping_add(4);
                match low {
                    0x07 => {
                        self.set_sr(v);
                        self.oc.update_irq();
                    }
                    0x17 => self.gbr = v,
                    0x27 => self.vbr = v,
                    0x37 => self.ssr = v,
                    0x47 => self.spc = v,
                    _ => self.dbr = v,
                }
                return 2;
            }
            0x08 => self.r[n] <<= 2,
            0x09 => self.r[n] >>= 2,
            0x18 => self.r[n] <<= 8,
            0x19 => self.r[n] >>= 8,
            0x28 => self.r[n] <<= 16,
            0x29 => self.r[n] >>= 16,
            0x0A => self.mach = self.r[n],
            0x1A => self.macl = self.r[n],
            0x2A => self.pr = self.r[n],
            0xFA => self.dbr = self.r[n],
            0x0B | 0x2B => {
                // JSR / JMP
                if in_slot {
                    return self.slot_branch(op, pc);
                }
                let t = self.r[n];
                if low == 0x0B {
                    self.pr = pc.wrapping_add(4);
                }
                return self.delay(b, pc, t) + 1;
            }
            0x0E | 0x1E | 0x2E | 0x3E | 0x4E => {
                let v = self.r[n];
                match low {
                    0x0E => {
                        self.set_sr(v);
                        self.oc.update_irq();
                    }
                    0x1E => self.gbr = v,
                    0x2E => self.vbr = v,
                    0x3E => self.ssr = v,
                    _ => self.spc = v,
                }
                return 2;
            }
            0x10 => {
                self.r[n] = self.r[n].wrapping_sub(1);
                self.set_t(self.r[n] == 0);
            }
            0x11 => self.set_t(self.r[n] as i32 >= 0),
            0x15 => self.set_t(self.r[n] as i32 > 0),
            0x1B => {
                // TAS.B
                let a = self.r[n];
                let v = rd!(self, b, read8, a);
                wr!(self, b, write8, a, v | 0x80);
                self.set_t(v == 0);
                return 4;
            }
            0x20 => {
                self.set_t(self.r[n] >> 31 != 0);
                self.r[n] <<= 1;
            }
            0x21 => {
                self.set_t(self.r[n] & 1 != 0);
                self.r[n] = ((self.r[n] as i32) >> 1) as u32;
            }
            0x24 => {
                let c = self.t() as u32;
                self.set_t(self.r[n] >> 31 != 0);
                self.r[n] = (self.r[n] << 1) | c;
            }
            0x25 => {
                let c = self.t() as u32;
                self.set_t(self.r[n] & 1 != 0);
                self.r[n] = (self.r[n] >> 1) | (c << 31);
            }
            _ => return self.undefined(b, op, pc, in_slot),
        }
        1
    }
}
