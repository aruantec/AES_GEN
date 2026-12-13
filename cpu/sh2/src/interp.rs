//! The interpreter: the CPU's view of memory through the cache and the
//! on-chip modules, and the instruction set (SH-1/SH-2 programming
//! manual). Big-endian, 16-bit fixed instructions, delayed branches.

use crate::cache::{CCR_ID, CCR_OD, Cache, TAG_MASK, VALID};
use crate::{Board, F_EXC, F_MISS, F_NONPLAIN, F_STORED, M, Q, S, SR_MASK, Sh7604, Src, T};

#[inline]
pub(crate) fn sext8(v: u32) -> u32 {
    v as u8 as i8 as i32 as u32
}
#[inline]
pub(crate) fn sext12(v: u32) -> u32 {
    (((v & 0xFFF) << 20) as i32 >> 20) as u32
}
#[inline]
pub(crate) fn sext16(v: u32) -> u32 {
    v as u16 as i16 as i32 as u32
}

impl Sh7604 {
    /// Chip clock at the current instruction's start.
    #[inline]
    pub(crate) fn now(&self) -> u64 {
        self.clock + self.rt.used as u64
    }

    #[inline]
    fn io_wait(&mut self, a: u32) {
        self.rt.flags |= F_NONPLAIN;
        if (0xFFFF_FF00..0xFFFF_FF40).contains(&a) {
            let w = self.io.divu_wait(self.now() + self.rt.extra as u64);
            self.rt.extra += w;
        }
    }

    #[inline]
    fn io_now(&self) -> u64 {
        self.now() + self.rt.extra as u64
    }

    /// A read on the external bus: the idle-loop test notes reads with
    /// side effects.
    #[inline]
    fn note_read(&mut self, b: &mut impl Board, phys: u32) {
        if self.rt.track != 0 && !b.is_plain_memory(phys) {
            self.rt.flags |= F_NONPLAIN;
        }
    }

    // ---- the cache -----------------------------------------------------

    /// The way holding `addr` (filling it on a miss when replacement is
    /// allowed); None = read the external bus directly.
    #[inline]
    pub(crate) fn line_for(&mut self, b: &mut impl Board, addr: u32, inst: bool) -> Option<usize> {
        if let Some(w) = self.cache.find(addr) {
            self.cache.stats[0] += 1;
            self.cache.touch((addr as usize >> 4) & 63, w);
            return Some(w);
        }
        self.miss(b, addr, inst)
    }

    #[cold]
    #[inline(never)]
    fn miss(&mut self, b: &mut impl Board, addr: u32, inst: bool) -> Option<usize> {
        self.cache.stats[1] += 1;
        self.rt.flags |= F_MISS;
        let no_replace = if inst {
            self.cache.ccr & CCR_ID != 0
        } else {
            self.cache.ccr & CCR_OD != 0
        };
        if no_replace {
            return None;
        }
        let e = (addr as usize >> 4) & 63;
        let w = self.cache.victim(e);
        let mut line = [0u32; 4];
        b.read_line(addr & 0x1FFF_FFF0, &mut line);
        let base = w * 1024 + e * 16;
        for (i, v) in line.iter().enumerate() {
            self.cache.data[base + i * 4..base + i * 4 + 4].copy_from_slice(&v.to_be_bytes());
        }
        self.cache.tag[e][w] = (addr & TAG_MASK) | VALID;
        self.cache.touch(e, w);
        Some(w)
    }

    // ---- data accesses -------------------------------------------------

    #[inline]
    pub(crate) fn rd8(&mut self, b: &mut impl Board, a: u32) -> u8 {
        match a >> 29 {
            0 if self.cache.enabled() => match self.line_for(b, a, false) {
                Some(w) => self.cache.data[Cache::off(w, a)],
                None => self.bus_rd8(b, a & 0x1FFF_FFFF),
            },
            0 | 1 => self.bus_rd8(b, a & 0x1FFF_FFFF),
            6 => {
                self.rt.flags |= F_NONPLAIN;
                self.cache.data[a as usize & 0xFFF]
            }
            7 if a == 0xFFFF_FE92 => {
                self.rt.flags |= F_NONPLAIN;
                self.cache.ccr
            }
            7 if a >= 0xFFFF_FE00 => {
                self.io_wait(a);
                self.io.read8(a)
            }
            _ => 0,
        }
    }

    #[inline]
    pub(crate) fn rd16(&mut self, b: &mut impl Board, a: u32) -> u16 {
        match a >> 29 {
            0 if self.cache.enabled() => match self.line_for(b, a, false) {
                Some(w) => self.cache.get(Cache::off(w, a), 2) as u16,
                None => self.bus_rd16(b, a & 0x1FFF_FFFF),
            },
            0 | 1 => self.bus_rd16(b, a & 0x1FFF_FFFF),
            6 => {
                self.rt.flags |= F_NONPLAIN;
                self.cache.get(a as usize & 0xFFF, 2) as u16
            }
            7 if a & !1 == 0xFFFF_FE92 => {
                self.rt.flags |= F_NONPLAIN;
                self.cache.ccr as u16
            }
            7 if a >= 0xFFFF_FE00 => {
                self.io_wait(a);
                self.io.read16(a)
            }
            _ => 0,
        }
    }

    #[inline]
    pub(crate) fn rd32(&mut self, b: &mut impl Board, a: u32) -> u32 {
        match a >> 29 {
            0 if self.cache.enabled() => match self.line_for(b, a, false) {
                Some(w) => self.cache.get(Cache::off(w, a), 4),
                None => self.bus_rd32(b, a & 0x1FFF_FFFF),
            },
            0 | 1 => self.bus_rd32(b, a & 0x1FFF_FFFF),
            3 => {
                self.rt.flags |= F_NONPLAIN;
                self.cache.addr_read(a)
            }
            6 => {
                self.rt.flags |= F_NONPLAIN;
                self.cache.get(a as usize & 0xFFF, 4)
            }
            7 if a >= 0xFFFF_FE00 => {
                self.io_wait(a);
                self.io.read32(a)
            }
            _ => 0,
        }
    }

    #[inline]
    pub(crate) fn bus_rd8(&mut self, b: &mut impl Board, p: u32) -> u8 {
        self.note_read(b, p);
        b.read8(p)
    }
    #[inline]
    pub(crate) fn bus_rd16(&mut self, b: &mut impl Board, p: u32) -> u16 {
        self.note_read(b, p);
        b.read16(p)
    }
    #[inline]
    pub(crate) fn bus_rd32(&mut self, b: &mut impl Board, p: u32) -> u32 {
        self.note_read(b, p);
        b.read32(p)
    }

    #[inline]
    pub(crate) fn wr8(&mut self, b: &mut impl Board, a: u32, v: u8) {
        self.rt.flags |= F_STORED;
        match a >> 29 {
            0 | 1 => {
                if a >> 29 == 0 {
                    self.cache.write(a, 1, v as u32);
                }
                b.write8(a & 0x1FFF_FFFF, v);
            }
            2 => self.cache.purge(a),
            6 => self.cache.put(a as usize & 0xFFF, 1, v as u32),
            7 if a >= 0xFFFF_FE00 => {
                if a == 0xFFFF_FE92 {
                    self.rt.flags |= F_NONPLAIN;
                    self.cache.write_ccr(v);
                } else {
                    self.io_wait(a);
                    let now = self.io_now();
                    self.io.write8(a, v, now);
                }
            }
            _ => {}
        }
    }

    #[inline]
    pub(crate) fn wr16(&mut self, b: &mut impl Board, a: u32, v: u16) {
        self.rt.flags |= F_STORED;
        match a >> 29 {
            0 | 1 => {
                if a >> 29 == 0 {
                    self.cache.write(a, 2, v as u32);
                }
                b.write16(a & 0x1FFF_FFFF, v);
            }
            2 => self.cache.purge(a),
            6 => self.cache.put(a as usize & 0xFFF, 2, v as u32),
            7 if a >= 0xFFFF_FE00 => {
                if a & !1 == 0xFFFF_FE92 {
                    self.rt.flags |= F_NONPLAIN;
                    self.cache.write_ccr(v as u8);
                } else {
                    self.io_wait(a);
                    let now = self.io_now();
                    self.io.write16(a, v, now);
                }
            }
            _ => {}
        }
    }

    #[inline]
    pub(crate) fn wr32(&mut self, b: &mut impl Board, a: u32, v: u32) {
        self.rt.flags |= F_STORED;
        match a >> 29 {
            0 | 1 => {
                if a >> 29 == 0 {
                    self.cache.write(a, 4, v);
                }
                b.write32(a & 0x1FFF_FFFF, v);
            }
            2 => self.cache.purge(a),
            3 => self.cache.addr_write(a, v),
            6 => self.cache.put(a as usize & 0xFFF, 4, v),
            7 if a >= 0xFFFF_FE00 => {
                self.io_wait(a);
                let now = self.io_now();
                self.io.write32(a, v, now);
            }
            _ => {}
        }
    }

    /// An instruction fetch.
    #[inline]
    pub(crate) fn fetch16(&mut self, b: &mut impl Board, a: u32) -> u16 {
        match a >> 29 {
            0 if self.cache.enabled() => match self.line_for(b, a, true) {
                Some(w) => self.cache.get(Cache::off(w, a), 2) as u16,
                None => self.bus_rd16(b, a & 0x1FFF_FFFF),
            },
            0 | 1 => self.bus_rd16(b, a & 0x1FFF_FFFF),
            6 => self.cache.get(a as usize & 0xFFF, 2) as u16,
            _ => self.rd16(b, a),
        }
    }

    // ---- the CPU -------------------------------------------------------

    pub(crate) fn exception(&mut self, b: &mut impl Board, vector: u32, ret_pc: u32) {
        self.rt.flags |= F_EXC;
        let c = &mut self.cpu;
        c.r[15] = c.r[15].wrapping_sub(4);
        let (sp, sr) = (c.r[15], c.sr);
        self.wr32(b, sp, sr);
        self.cpu.r[15] = sp.wrapping_sub(4);
        self.wr32(b, sp.wrapping_sub(4), ret_pc);
        let a = self.cpu.vbr.wrapping_add(vector * 4);
        self.cpu.pc = self.rd32(b, a);
    }

    /// Take the presented interrupt (`take`) or execute one instruction
    /// (a branch together with its delay slot). Returns its own states.
    #[inline]
    pub(crate) fn cpu_step(&mut self, b: &mut impl Board, take: bool, src: Src) -> u32 {
        if take {
            return self.interrupt(b, src);
        }
        if self.cpu.sleeping {
            return 4;
        }
        let pc = self.cpu.pc;
        let op = self.fetch16(b, pc);
        self.cpu.pc = pc.wrapping_add(2);
        self.exec(b, op, pc, false)
    }

    #[cold]
    fn interrupt(&mut self, b: &mut impl Board, src: Src) -> u32 {
        let level = self.cpu.irq_level;
        let v = match src {
            Src::OnChip(v) => v as u32,
            Src::Ext(v) => {
                self.ext = None;
                self.accepted = Some((level, v));
                v as u32
            }
            Src::Irl => b.int_ack(level).map_or(64 + level as u32 / 2, u32::from),
        };
        self.cpu.sleeping = false;
        let pc = self.cpu.pc;
        self.exception(b, v, pc);
        self.cpu.sr = (self.cpu.sr & !0xF0) | (u32::from(level) << 4);
        13
    }

    /// Run the delay-slot instruction of a branch at `branch_pc`, then
    /// jump to `target`. The PC has already changed when the slot runs
    /// (the manual's Delay_Slot operation): PC-relative operands of a
    /// slot instruction count from the branch destination.
    fn delay(&mut self, b: &mut impl Board, branch_pc: u32, target: u32) -> u32 {
        let slot = branch_pc.wrapping_add(2);
        let op = self.fetch16(b, slot);
        self.cpu.pc = slot.wrapping_add(2);
        let c = self.exec(b, op, target, true);
        self.cpu.pc = target;
        c + 1
    }

    /// The delay slot of a branch whose slot word was already fetched.
    pub(crate) fn exec_slot(&mut self, b: &mut impl Board, op: u16, slot: u32, target: u32) -> u32 {
        self.cpu.pc = slot.wrapping_add(2);
        let c = self.exec(b, op, target, true);
        self.cpu.pc = target;
        c
    }

    pub(crate) fn exec(&mut self, b: &mut impl Board, op: u16, pc: u32, in_slot: bool) -> u32 {
        let op32 = op as u32;
        let n = ((op >> 8) & 0xF) as usize;
        let m = ((op >> 4) & 0xF) as usize;
        let imm = op32 & 0xFF;
        let d4 = op32 & 0xF;
        match op >> 12 {
            0x0 => match op & 0xF {
                0x2 => match m {
                    0 => self.cpu.r[n] = self.cpu.sr,
                    1 => self.cpu.r[n] = self.cpu.gbr,
                    2 => self.cpu.r[n] = self.cpu.vbr,
                    _ => return self.illegal(b, op, pc),
                },
                0x3 => match m {
                    0 => {
                        // BSRF Rn
                        if in_slot {
                            return self.illegal(b, op, pc);
                        }
                        self.cpu.pr = pc.wrapping_add(4);
                        let t = pc.wrapping_add(4).wrapping_add(self.cpu.r[n]);
                        return self.delay(b, pc, t) + 1;
                    }
                    2 => {
                        // BRAF Rn
                        if in_slot {
                            return self.illegal(b, op, pc);
                        }
                        let t = pc.wrapping_add(4).wrapping_add(self.cpu.r[n]);
                        return self.delay(b, pc, t) + 1;
                    }
                    _ => return self.illegal(b, op, pc),
                },
                0x4 => {
                    let a = self.cpu.r[n].wrapping_add(self.cpu.r[0]);
                    self.wr8(b, a, self.cpu.r[m] as u8)
                }
                0x5 => {
                    let a = self.cpu.r[n].wrapping_add(self.cpu.r[0]);
                    self.wr16(b, a, self.cpu.r[m] as u16)
                }
                0x6 => {
                    let a = self.cpu.r[n].wrapping_add(self.cpu.r[0]);
                    self.wr32(b, a, self.cpu.r[m])
                }
                0x7 => {
                    self.cpu.macl = self.cpu.r[n].wrapping_mul(self.cpu.r[m]);
                    return 2;
                }
                0x8 => match op {
                    0x0008 => self.cpu.sr &= !T,
                    0x0018 => self.cpu.sr |= T,
                    0x0028 => {
                        self.cpu.mach = 0;
                        self.cpu.macl = 0;
                    }
                    _ => return self.illegal(b, op, pc),
                },
                0x9 => match op & 0x00FF {
                    0x09 if n == 0 => {}
                    0x19 if n == 0 => self.cpu.sr &= !(M | Q | T),
                    0x29 => self.cpu.r[n] = self.cpu.sr & T,
                    _ => return self.illegal(b, op, pc),
                },
                0xA => match m {
                    0 => self.cpu.r[n] = self.cpu.mach,
                    1 => self.cpu.r[n] = self.cpu.macl,
                    2 => self.cpu.r[n] = self.cpu.pr,
                    _ => return self.illegal(b, op, pc),
                },
                0xB => match op {
                    0x000B => {
                        if in_slot {
                            return self.illegal(b, op, pc);
                        }
                        let t = self.cpu.pr;
                        return self.delay(b, pc, t) + 1;
                    }
                    0x001B => {
                        self.cpu.sleeping = true;
                        return 3;
                    }
                    0x002B => {
                        if in_slot {
                            return self.illegal(b, op, pc);
                        }
                        let sp = self.cpu.r[15];
                        let t = self.rd32(b, sp);
                        self.cpu.r[15] = sp.wrapping_add(4);
                        let sr = self.rd32(b, sp.wrapping_add(4));
                        self.cpu.r[15] = sp.wrapping_add(8);
                        self.cpu.sr = sr & SR_MASK;
                        return self.delay(b, pc, t) + 3;
                    }
                    _ => return self.illegal(b, op, pc),
                },
                0xC => {
                    let a = self.cpu.r[m].wrapping_add(self.cpu.r[0]);
                    self.cpu.r[n] = sext8(self.rd8(b, a) as u32)
                }
                0xD => {
                    let a = self.cpu.r[m].wrapping_add(self.cpu.r[0]);
                    self.cpu.r[n] = sext16(self.rd16(b, a) as u32)
                }
                0xE => {
                    let a = self.cpu.r[m].wrapping_add(self.cpu.r[0]);
                    self.cpu.r[n] = self.rd32(b, a)
                }
                0xF => {
                    // MAC.L @Rm+,@Rn+
                    let an = self.cpu.r[n];
                    let vb = self.rd32(b, an) as i32 as i64;
                    self.cpu.r[n] = an.wrapping_add(4);
                    let am = self.cpu.r[m];
                    let va = self.rd32(b, am) as i32 as i64;
                    self.cpu.r[m] = am.wrapping_add(4);
                    self.mac_l(va, vb);
                    return 3;
                }
                _ => return self.illegal(b, op, pc),
            },
            0x1 => {
                let a = self.cpu.r[n].wrapping_add(d4 * 4);
                self.wr32(b, a, self.cpu.r[m])
            }
            0x2 => match op & 0xF {
                0x0 => self.wr8(b, self.cpu.r[n], self.cpu.r[m] as u8),
                0x1 => self.wr16(b, self.cpu.r[n], self.cpu.r[m] as u16),
                0x2 => self.wr32(b, self.cpu.r[n], self.cpu.r[m]),
                0x4 => {
                    let a = self.cpu.r[n].wrapping_sub(1);
                    self.wr8(b, a, self.cpu.r[m] as u8);
                    self.cpu.r[n] = a;
                }
                0x5 => {
                    let a = self.cpu.r[n].wrapping_sub(2);
                    self.wr16(b, a, self.cpu.r[m] as u16);
                    self.cpu.r[n] = a;
                }
                0x6 => {
                    let a = self.cpu.r[n].wrapping_sub(4);
                    self.wr32(b, a, self.cpu.r[m]);
                    self.cpu.r[n] = a;
                }
                0x7 => {
                    // DIV0S
                    let q = self.cpu.r[n] >> 31 != 0;
                    let mm = self.cpu.r[m] >> 31 != 0;
                    self.cpu.sr = (self.cpu.sr & !(Q | M | T))
                        | if q { Q } else { 0 }
                        | if mm { M } else { 0 }
                        | if q != mm { T } else { 0 };
                }
                0x8 => self.cpu.set_t(self.cpu.r[n] & self.cpu.r[m] == 0),
                0x9 => self.cpu.r[n] &= self.cpu.r[m],
                0xA => self.cpu.r[n] ^= self.cpu.r[m],
                0xB => self.cpu.r[n] |= self.cpu.r[m],
                0xC => {
                    let x = self.cpu.r[n] ^ self.cpu.r[m];
                    let any = x & 0xFF000000 == 0
                        || x & 0xFF0000 == 0
                        || x & 0xFF00 == 0
                        || x & 0xFF == 0;
                    self.cpu.set_t(any);
                }
                0xD => self.cpu.r[n] = (self.cpu.r[n] >> 16) | (self.cpu.r[m] << 16),
                0xE => self.cpu.macl = (self.cpu.r[n] & 0xFFFF) * (self.cpu.r[m] & 0xFFFF),
                0xF => {
                    self.cpu.macl =
                        ((self.cpu.r[n] as i16 as i32) * (self.cpu.r[m] as i16 as i32)) as u32
                }
                _ => return self.illegal(b, op, pc),
            },
            0x3 => {
                let c = &mut self.cpu;
                match op & 0xF {
                    0x0 => c.set_t(c.r[n] == c.r[m]),
                    0x2 => c.set_t(c.r[n] >= c.r[m]),
                    0x3 => c.set_t(c.r[n] as i32 >= c.r[m] as i32),
                    0x4 => self.div1(n, m),
                    0x5 => {
                        let p = (c.r[n] as u64) * (c.r[m] as u64);
                        c.mach = (p >> 32) as u32;
                        c.macl = p as u32;
                        return 2;
                    }
                    0x6 => c.set_t(c.r[n] > c.r[m]),
                    0x7 => c.set_t(c.r[n] as i32 > c.r[m] as i32),
                    0x8 => c.r[n] = c.r[n].wrapping_sub(c.r[m]),
                    0xA => {
                        let (a, bb) = (c.r[n], c.r[m]);
                        let t = c.t() as u32;
                        let r = a.wrapping_sub(bb).wrapping_sub(t);
                        c.set_t((a as u64) < (bb as u64) + t as u64);
                        c.r[n] = r;
                    }
                    0xB => {
                        let (r, o) = (c.r[n] as i32).overflowing_sub(c.r[m] as i32);
                        c.r[n] = r as u32;
                        c.set_t(o);
                    }
                    0xC => c.r[n] = c.r[n].wrapping_add(c.r[m]),
                    0xD => {
                        let p = (c.r[n] as i32 as i64) * (c.r[m] as i32 as i64);
                        c.mach = (p >> 32) as u32;
                        c.macl = p as u32;
                        return 2;
                    }
                    0xE => {
                        let s = c.r[n] as u64 + c.r[m] as u64 + c.t() as u64;
                        c.r[n] = s as u32;
                        c.set_t(s >> 32 != 0);
                    }
                    0xF => {
                        let (r, o) = (c.r[n] as i32).overflowing_add(c.r[m] as i32);
                        c.r[n] = r as u32;
                        c.set_t(o);
                    }
                    _ => return self.illegal(b, op, pc),
                }
            }
            0x4 => return self.exec4(b, op, pc, n, m, in_slot),
            0x5 => {
                let a = self.cpu.r[m].wrapping_add(d4 * 4);
                self.cpu.r[n] = self.rd32(b, a)
            }
            0x6 => match op & 0xF {
                0x0 => self.cpu.r[n] = sext8(self.rd8(b, self.cpu.r[m]) as u32),
                0x1 => self.cpu.r[n] = sext16(self.rd16(b, self.cpu.r[m]) as u32),
                0x2 => self.cpu.r[n] = self.rd32(b, self.cpu.r[m]),
                0x3 => self.cpu.r[n] = self.cpu.r[m],
                0x4 => {
                    let v = sext8(self.rd8(b, self.cpu.r[m]) as u32);
                    if n != m {
                        self.cpu.r[m] = self.cpu.r[m].wrapping_add(1);
                    }
                    self.cpu.r[n] = v;
                }
                0x5 => {
                    let v = sext16(self.rd16(b, self.cpu.r[m]) as u32);
                    if n != m {
                        self.cpu.r[m] = self.cpu.r[m].wrapping_add(2);
                    }
                    self.cpu.r[n] = v;
                }
                0x6 => {
                    let v = self.rd32(b, self.cpu.r[m]);
                    if n != m {
                        self.cpu.r[m] = self.cpu.r[m].wrapping_add(4);
                    }
                    self.cpu.r[n] = v;
                }
                0x7 => self.cpu.r[n] = !self.cpu.r[m],
                0x8 => {
                    let v = self.cpu.r[m];
                    self.cpu.r[n] = (v & 0xFFFF0000) | ((v & 0xFF) << 8) | ((v >> 8) & 0xFF);
                }
                0x9 => self.cpu.r[n] = self.cpu.r[m].rotate_left(16),
                0xA => {
                    let v = self.cpu.r[m];
                    let c = self.cpu.t() as u32;
                    let r = 0u32.wrapping_sub(v).wrapping_sub(c);
                    self.cpu.set_t(v != 0 || c != 0);
                    self.cpu.r[n] = r;
                }
                0xB => self.cpu.r[n] = self.cpu.r[m].wrapping_neg(),
                0xC => self.cpu.r[n] = self.cpu.r[m] & 0xFF,
                0xD => self.cpu.r[n] = self.cpu.r[m] & 0xFFFF,
                0xE => self.cpu.r[n] = sext8(self.cpu.r[m]),
                _ => self.cpu.r[n] = sext16(self.cpu.r[m]),
            },
            0x7 => self.cpu.r[n] = self.cpu.r[n].wrapping_add(sext8(imm)),
            0x8 => match n {
                0x0 => {
                    let a = self.cpu.r[m].wrapping_add(d4);
                    self.wr8(b, a, self.cpu.r[0] as u8)
                }
                0x1 => {
                    let a = self.cpu.r[m].wrapping_add(d4 * 2);
                    self.wr16(b, a, self.cpu.r[0] as u16)
                }
                0x4 => {
                    let a = self.cpu.r[m].wrapping_add(d4);
                    self.cpu.r[0] = sext8(self.rd8(b, a) as u32)
                }
                0x5 => {
                    let a = self.cpu.r[m].wrapping_add(d4 * 2);
                    self.cpu.r[0] = sext16(self.rd16(b, a) as u32)
                }
                0x8 => self.cpu.set_t(self.cpu.r[0] == sext8(imm)),
                0x9 | 0xB => {
                    if in_slot {
                        return self.illegal(b, op, pc);
                    }
                    let taken = self.cpu.t() == (n == 0x9);
                    if taken {
                        self.cpu.pc = pc.wrapping_add(4).wrapping_add(sext8(imm) << 1);
                        return 3;
                    }
                }
                0xD | 0xF => {
                    if in_slot {
                        return self.illegal(b, op, pc);
                    }
                    let taken = self.cpu.t() == (n == 0xD);
                    if taken {
                        let t = pc.wrapping_add(4).wrapping_add(sext8(imm) << 1);
                        return self.delay(b, pc, t) + 1;
                    }
                }
                _ => return self.illegal(b, op, pc),
            },
            0x9 => {
                let a = pc.wrapping_add(4).wrapping_add(imm * 2);
                self.cpu.r[n] = sext16(self.rd16(b, a) as u32);
            }
            0xA | 0xB => {
                if in_slot {
                    return self.illegal(b, op, pc);
                }
                if op >> 12 == 0xB {
                    self.cpu.pr = pc.wrapping_add(4);
                }
                let t = pc.wrapping_add(4).wrapping_add(sext12(op32) << 1);
                return self.delay(b, pc, t) + 1;
            }
            0xC => match n {
                0x0 => {
                    let a = self.cpu.gbr.wrapping_add(imm);
                    self.wr8(b, a, self.cpu.r[0] as u8)
                }
                0x1 => {
                    let a = self.cpu.gbr.wrapping_add(imm * 2);
                    self.wr16(b, a, self.cpu.r[0] as u16)
                }
                0x2 => {
                    let a = self.cpu.gbr.wrapping_add(imm * 4);
                    self.wr32(b, a, self.cpu.r[0])
                }
                0x3 => {
                    if in_slot {
                        return self.illegal(b, op, pc);
                    }
                    let ret = pc.wrapping_add(2);
                    self.exception(b, imm, ret);
                    return 8;
                }
                0x4 => {
                    let a = self.cpu.gbr.wrapping_add(imm);
                    self.cpu.r[0] = sext8(self.rd8(b, a) as u32)
                }
                0x5 => {
                    let a = self.cpu.gbr.wrapping_add(imm * 2);
                    self.cpu.r[0] = sext16(self.rd16(b, a) as u32)
                }
                0x6 => {
                    let a = self.cpu.gbr.wrapping_add(imm * 4);
                    self.cpu.r[0] = self.rd32(b, a)
                }
                0x7 => self.cpu.r[0] = (pc.wrapping_add(4) & !3).wrapping_add(imm * 4),
                0x8 => self.cpu.set_t(self.cpu.r[0] & imm == 0),
                0x9 => self.cpu.r[0] &= imm,
                0xA => self.cpu.r[0] ^= imm,
                0xB => self.cpu.r[0] |= imm,
                0xC => {
                    let a = self.cpu.gbr.wrapping_add(self.cpu.r[0]);
                    let v = self.rd8(b, a) as u32;
                    self.cpu.set_t(v & imm == 0);
                    return 3;
                }
                _ => {
                    let a = self.cpu.gbr.wrapping_add(self.cpu.r[0]);
                    let v = self.rd8(b, a) as u32;
                    let r = match n {
                        0xD => v & imm,
                        0xE => v ^ imm,
                        _ => v | imm,
                    };
                    self.wr8(b, a, r as u8);
                    return 3;
                }
            },
            0xD => {
                let a = (pc.wrapping_add(4) & !3).wrapping_add(imm * 4);
                self.cpu.r[n] = self.rd32(b, a);
            }
            0xE => self.cpu.r[n] = sext8(imm),
            _ => return self.illegal(b, op, pc),
        }
        1
    }

    fn exec4(
        &mut self,
        b: &mut impl Board,
        op: u16,
        pc: u32,
        n: usize,
        m: usize,
        in_slot: bool,
    ) -> u32 {
        let c = &mut self.cpu;
        match op & 0xFF {
            0x00 | 0x20 => {
                c.set_t(c.r[n] >> 31 != 0);
                c.r[n] <<= 1;
            }
            0x10 => {
                c.r[n] = c.r[n].wrapping_sub(1);
                c.set_t(c.r[n] == 0);
            }
            0x01 => {
                c.set_t(c.r[n] & 1 != 0);
                c.r[n] >>= 1;
            }
            0x11 => c.set_t(c.r[n] as i32 >= 0),
            0x21 => {
                c.set_t(c.r[n] & 1 != 0);
                c.r[n] = ((c.r[n] as i32) >> 1) as u32;
            }
            0x15 => c.set_t(c.r[n] as i32 > 0),
            0x04 => {
                c.set_t(c.r[n] >> 31 != 0);
                c.r[n] = c.r[n].rotate_left(1);
            }
            0x24 => {
                let t = c.t() as u32;
                c.set_t(c.r[n] >> 31 != 0);
                c.r[n] = (c.r[n] << 1) | t;
            }
            0x05 => {
                c.set_t(c.r[n] & 1 != 0);
                c.r[n] = c.r[n].rotate_right(1);
            }
            0x25 => {
                let t = c.t() as u32;
                c.set_t(c.r[n] & 1 != 0);
                c.r[n] = (c.r[n] >> 1) | (t << 31);
            }
            0x08 => c.r[n] <<= 2,
            0x18 => c.r[n] <<= 8,
            0x28 => c.r[n] <<= 16,
            0x09 => c.r[n] >>= 2,
            0x19 => c.r[n] >>= 8,
            0x29 => c.r[n] >>= 16,
            0x02 | 0x12 | 0x22 | 0x03 | 0x13 | 0x23 => {
                let v = match op & 0xFF {
                    0x02 => c.mach,
                    0x12 => c.macl,
                    0x22 => c.pr,
                    0x03 => c.sr,
                    0x13 => c.gbr,
                    _ => c.vbr,
                };
                let a = c.r[n].wrapping_sub(4);
                self.wr32(b, a, v);
                self.cpu.r[n] = a;
                return 2;
            }
            0x06 | 0x16 | 0x26 | 0x07 | 0x17 | 0x27 => {
                let a = c.r[n];
                let v = self.rd32(b, a);
                let c = &mut self.cpu;
                c.r[n] = c.r[n].wrapping_add(4);
                match op & 0xFF {
                    0x06 => c.mach = v,
                    0x16 => c.macl = v,
                    0x26 => c.pr = v,
                    0x07 => c.sr = v & SR_MASK,
                    0x17 => c.gbr = v,
                    _ => c.vbr = v,
                }
                return 3;
            }
            0x0A => c.mach = c.r[n],
            0x1A => c.macl = c.r[n],
            0x2A => c.pr = c.r[n],
            0x0E => c.sr = c.r[n] & SR_MASK,
            0x1E => c.gbr = c.r[n],
            0x2E => c.vbr = c.r[n],
            0x0B | 0x2B => {
                if in_slot {
                    return self.illegal(b, op, pc);
                }
                if op & 0xFF == 0x0B {
                    c.pr = pc.wrapping_add(4);
                }
                let t = c.r[n];
                return self.delay(b, pc, t) + 1;
            }
            0x1B => {
                let a = c.r[n];
                let v = self.rd8(b, a);
                self.cpu.set_t(v == 0);
                self.wr8(b, a, v | 0x80);
                return 4;
            }
            _ if op & 0xF == 0xF => {
                // MAC.W @Rm+,@Rn+
                let an = c.r[n];
                let vb = self.rd16(b, an) as i16 as i64;
                self.cpu.r[n] = an.wrapping_add(2);
                let am = self.cpu.r[m];
                let va = self.rd16(b, am) as i16 as i64;
                self.cpu.r[m] = am.wrapping_add(2);
                self.mac_w(va, vb);
                return 3;
            }
            _ => return self.illegal(b, op, pc),
        }
        1
    }

    /// The accumulation of MAC.L.
    #[inline]
    pub(crate) fn mac_l(&mut self, a: i64, b: i64) {
        let c = &mut self.cpu;
        let acc = ((c.mach as u64) << 32 | c.macl as u64) as i64;
        let mut res = acc.wrapping_add(a * b);
        if c.sr & S != 0 {
            res = res.clamp(-(1i64 << 47), (1i64 << 47) - 1);
        }
        c.mach = (res >> 32) as u32;
        c.macl = res as u32;
    }

    /// The accumulation of MAC.W.
    #[inline]
    pub(crate) fn mac_w(&mut self, a: i64, b: i64) {
        let c = &mut self.cpu;
        if c.sr & S != 0 {
            let r = (c.macl as i32 as i64) + a * b;
            if r > i32::MAX as i64 || r < i32::MIN as i64 {
                c.mach |= 1;
                c.macl = if r > 0 {
                    i32::MAX as u32
                } else {
                    i32::MIN as u32
                };
            } else {
                c.macl = r as u32;
            }
        } else {
            let acc = ((c.mach as u64) << 32 | c.macl as u64) as i64;
            let r = acc.wrapping_add(a * b);
            c.mach = (r >> 32) as u32;
            c.macl = r as u32;
        }
    }

    /// DIV1 Rm,Rn — one step of the non-restoring division.
    pub(crate) fn div1(&mut self, n: usize, m: usize) {
        let c = &mut self.cpu;
        let old_q = c.sr & Q != 0;
        let mm = c.sr & M != 0;
        let mut q = c.r[n] >> 31 != 0;
        c.r[n] = (c.r[n] << 1) | c.t() as u32;
        let tmp0 = c.r[n];
        // Subtract when the old Q equals M, else add; the new Q is the
        // shifted-out bit, the carry / borrow and M combined (the
        // manual's eight-case table reduces to this).
        let cy = if old_q == mm {
            c.r[n] = c.r[n].wrapping_sub(c.r[m]);
            c.r[n] > tmp0
        } else {
            c.r[n] = c.r[n].wrapping_add(c.r[m]);
            c.r[n] < tmp0
        };
        q = q ^ cy ^ mm;
        if q {
            c.sr |= Q
        } else {
            c.sr &= !Q
        }
        c.set_t(q == mm);
    }

    fn illegal(&mut self, b: &mut impl Board, op: u16, pc: u32) -> u32 {
        self.cpu.illegal = Some((pc, op));
        self.exception(b, 4, pc);
        8
    }
}
