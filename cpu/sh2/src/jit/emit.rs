//! The block compiler: one SH-2 block into x86-64 code (see the module
//! above for the rules it keeps).

use super::x64::{Alu, Asm, Cc, Label, R, Sh, m};
use super::*;
use crate::SPIN_SPAN;
use crate::interp::sext8;

const MAX_INSTS: usize = 48;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Br {
    Bra,
    Bsr,
    Braf,
    Bsrf,
    Jmp,
    Jsr,
    Rts,
    Rte,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Class {
    /// Registers only.
    Alu,
    /// Memory accesses.
    Mem,
    /// Changes SR (the block ends after it).
    EndAfter,
    EndAfterMem,
    /// BT / BF.
    Cond,
    /// BT/S / BF/S.
    CondD,
    Branch(Br),
    /// Left to the interpreter (TRAPA, SLEEP, illegal words).
    No,
}

fn class(op: u16) -> Class {
    use Class::*;
    let n = (op >> 8) & 0xF;
    let mm = (op >> 4) & 0xF;
    match op >> 12 {
        0x0 => match op & 0xF {
            0x2 if mm <= 2 => Alu,
            0x3 if mm == 0 => Branch(Br::Bsrf),
            0x3 if mm == 2 => Branch(Br::Braf),
            0x4..=0x6 => Mem,
            0x7 => Alu,
            0x8 if matches!(op, 0x0008 | 0x0018 | 0x0028) => Alu,
            0x9 if (op & 0xFF == 0x09 || op & 0xFF == 0x19) && n == 0 => Alu,
            0x9 if op & 0xFF == 0x29 => Alu,
            0xA if mm <= 2 => Alu,
            0xB if op == 0x000B => Branch(Br::Rts),
            0xB if op == 0x002B => Branch(Br::Rte),
            0xC..=0xF => Mem,
            _ => No,
        },
        0x1 => Mem,
        0x2 => match op & 0xF {
            0x0..=0x2 | 0x4..=0x6 => Mem,
            0x3 => No,
            _ => Alu,
        },
        0x3 => match op & 0xF {
            0x1 | 0x9 => No,
            _ => Alu,
        },
        0x4 => match op & 0xFF {
            0x00 | 0x20 | 0x10 | 0x01 | 0x11 | 0x21 | 0x15 | 0x04 | 0x24 | 0x05 | 0x25 | 0x08
            | 0x18 | 0x28 | 0x09 | 0x19 | 0x29 | 0x0A | 0x1A | 0x2A | 0x1E | 0x2E => Alu,
            0x0E => EndAfter,
            0x02 | 0x12 | 0x22 | 0x03 | 0x13 | 0x23 | 0x06 | 0x16 | 0x26 | 0x17 | 0x27 | 0x1B => {
                Mem
            }
            0x07 => EndAfterMem,
            0x0B => Branch(Br::Jsr),
            0x2B => Branch(Br::Jmp),
            _ if op & 0xF == 0xF => Mem,
            _ => No,
        },
        0x5 => Mem,
        0x6 => match op & 0xF {
            0x0..=0x2 | 0x4..=0x6 => Mem,
            _ => Alu,
        },
        0x7 => Alu,
        0x8 => match n {
            0x0 | 0x1 | 0x4 | 0x5 => Mem,
            0x8 => Alu,
            0x9 | 0xB => Cond,
            0xD | 0xF => CondD,
            _ => No,
        },
        0x9 => Mem,
        0xA => Branch(Br::Bra),
        0xB => Branch(Br::Bsr),
        0xC => match n {
            0x3 => No,
            0x7..=0xB => Alu,
            _ => Mem,
        },
        0xD => Mem,
        0xE => Alu,
        _ => No,
    }
}

/// Reads the PC (the branch target, in a delay slot).
fn pc_relative(op: u16) -> bool {
    op >> 12 == 0x9 || op >> 12 == 0xD || op & 0xFF00 == 0xC700
}

fn touches_memory(c: Class) -> bool {
    matches!(c, Class::Mem | Class::EndAfterMem | Class::Branch(Br::Rte))
}

/// What a delay slot may hold in compiled code.
fn slot_ok(op: u16, static_target: bool) -> bool {
    matches!(
        class(op),
        Class::Alu | Class::Mem | Class::EndAfter | Class::EndAfterMem
    ) && (static_target || !pc_relative(op))
}

#[derive(Clone, Copy)]
enum Exit {
    /// Leave with a fixed PC and exit code.
    Pc(u32, u32),
    /// Leave with the PC in `Rt::jt`.
    Dyn(u32),
    /// A jump to be linked: target, position of its rel32.
    Link(u32, usize),
    Loop(u32, usize),
}

struct Cg {
    a: Asm,
    st: Stubs,
    h: Helpers,
    at: u64,
    start: u32,
    cached: bool,
    /// Wait clocks of one cache-through fetch.
    fw: u32,
    exits: Vec<(Label, Exit)>,
    pools: Vec<(Label, [u8; POOL])>,
}

fn rm(n: usize) -> x64::Mem {
    m(R::Rbx, R_OFF + 4 * n as i32)
}

fn sr() -> x64::Mem {
    m(R::Rbx, SR_OFF)
}

impl Cg {
    fn exit(&mut self, e: Exit) -> Label {
        let l = self.a.label();
        self.exits.push((l, e));
        l
    }

    /// Flags -> T.
    fn set_t(&mut self, cc: Cc) {
        self.a.setcc(cc, R::Rdx);
        self.a.alu8_mi(Alu::And, sr(), 0xFE);
        self.a.alu8_mr(Alu::Or, sr(), R::Rdx);
    }

    /// T -> CF (clobbers edx).
    fn t_to_cf(&mut self) {
        self.a.mov_rm(false, R::Rdx, sr());
        self.a.bt_ri(4, false, R::Rdx, 0);
    }

    fn ld(&mut self, r: R, n: usize) {
        self.a.mov_rm(false, r, rm(n));
    }

    fn st(&mut self, n: usize, r: R) {
        self.a.mov_mr(false, rm(n), r);
    }

    fn rd(&mut self, k: usize) {
        self.a.call_rel(self.st.rd[k]);
    }

    fn wr(&mut self, k: usize) {
        self.a.call_rel(self.st.wr[k]);
    }

    /// Sign-extend a loaded value of size index `k` in eax.
    fn sext(&mut self, k: usize) {
        match k {
            0 => self.a.movsx8_rr32(R::Rax, R::Rax),
            1 => self.a.movsx16_rr32(R::Rax, R::Rax),
            _ => {}
        }
    }

    /// Clocks at the instruction's end: its states, then (when it may
    /// have called a helper) its waits.
    fn end(&mut self, c: u32, fold: bool) {
        if c != 0 {
            self.a.alu_ri(Alu::Add, false, R::R14, c as i32);
        }
        if fold {
            self.a.alu_rr(Alu::Add, false, R::R14, R::Rbp);
            self.a.alu_rr(Alu::Xor, false, R::Rbp, R::Rbp);
        }
    }

    /// Leave after the instruction when a helper asked for it.
    fn req_check(&mut self, e: Exit) {
        let l = self.exit(e);
        self.a.alu_mi(Alu::Cmp, false, m(R::Rbx, REQ_OFF), 0);
        self.a.jcc(Cc::Ne, l);
    }

    fn budget_check(&mut self, e: Exit) {
        let l = self.exit(e);
        self.a.alu_rr(Alu::Cmp, false, R::R14, R::R15);
        self.a.jcc(Cc::Ae, l);
    }

    /// Continue at a fixed target: the block there (patched in once it
    /// exists), or the loop exit for a short loop back to this block.
    fn chain(&mut self, from: u32, target: u32) {
        self.budget_check(Exit::Pc(target, EXIT_PC));
        let site = self.a.pos() + 1;
        let e = if target == self.start && target <= from && from - target <= SPIN_SPAN {
            Exit::Loop(target, site)
        } else {
            Exit::Link(target, site)
        };
        let l = self.exit(e);
        self.a.jmp(l);
    }

    /// The fetch of the word at `pc`: a cache lookup + comparison when
    /// `check` (else only its hit is counted); `mis` = where a
    /// different word goes.
    fn fetch(&mut self, pc: u32, check: Option<[u8; POOL]>, mis: Label) {
        if !self.cached {
            return;
        }
        match check {
            Some(pool) => {
                let l = self.a.label();
                self.pools.push((l, pool));
                let done = self.a.label();
                let cid = u32::from_le_bytes([pool[48], pool[49], pool[50], pool[51]]);
                if cid != 0 {
                    // The line still owns its entry: nothing to look at.
                    let full = self.a.label();
                    let owner = m(R::Rbx, OWNER_OFF + 4 * ((pc >> 4) & 63) as i32);
                    self.a.alu_mi(Alu::Cmp, false, owner, cid as i32);
                    self.a.jcc(Cc::Ne, full);
                    self.a.alu_ri(Alu::Add, true, R::R12, 1);
                    self.a.jmp(done);
                    self.a.bind(full);
                }
                self.a.mov_ri32(R::Rax, pc);
                self.a.lea_rip(R::Rdx, l);
                self.a.call_rel(self.st.fchk);
                self.a.test_rr(false, R::Rax, R::Rax);
                self.a.jcc(Cc::Ne, mis);
                self.a.bind(done);
            }
            None => self.a.alu_ri(Alu::Add, true, R::R12, 1),
        }
    }

    /// Call `mac(chip, eax, [tmp0], word)`.
    fn call_mac(&mut self, word: bool) {
        self.a.mov_rr(false, ARGS[1], R::Rax);
        self.a.mov_rm(false, ARGS[2], m(R::Rbx, TMP0_OFF));
        self.a.mov_ri32(ARGS[3], word as u32);
        self.a.mov_rr(true, ARGS[0], R::Rbx);
        self.a.mov_ri(R::Rax, self.h.mac);
        self.a.call_r(R::Rax);
    }

    /// The body of a non-branch instruction (`pcp` = the PC its
    /// PC-relative operands count from); returns its states.
    fn inst(&mut self, op: u16, pcp: u32) -> u32 {
        let n = ((op >> 8) & 0xF) as usize;
        let mm = ((op >> 4) & 0xF) as usize;
        let imm = op as u32 & 0xFF;
        let d4 = op as u32 & 0xF;
        match op >> 12 {
            0x0 => match op & 0xF {
                0x2 => {
                    let f = [SR_OFF, GBR_OFF, VBR_OFF][mm];
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, f));
                    self.st(n, R::Rax);
                }
                0x4..=0x6 => {
                    let k = (op & 0xF) as usize - 4;
                    self.ld(R::Rax, 0);
                    self.a.alu_rm(Alu::Add, false, R::Rax, rm(n));
                    self.ld(R::Rcx, mm);
                    self.wr(k);
                }
                0x7 => {
                    self.ld(R::Rax, n);
                    self.ld(R::Rcx, mm);
                    self.a.imul_rr(false, R::Rax, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), R::Rax);
                    return 2;
                }
                0x8 => match op {
                    0x0008 => self.a.alu8_mi(Alu::And, sr(), 0xFE),
                    0x0018 => self.a.alu8_mi(Alu::Or, sr(), 1),
                    _ => {
                        self.a.mov_mi(false, m(R::Rbx, MACH_OFF), 0);
                        self.a.mov_mi(false, m(R::Rbx, MACL_OFF), 0);
                    }
                },
                0x9 => match op & 0xFF {
                    0x09 => {}
                    0x19 => self.a.alu_mi(Alu::And, false, sr(), !0x301),
                    _ => {
                        self.a.mov_rm(false, R::Rax, sr());
                        self.a.alu_ri(Alu::And, false, R::Rax, 1);
                        self.st(n, R::Rax);
                    }
                },
                0xA => {
                    let f = [MACH_OFF, MACL_OFF, PR_OFF][mm];
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, f));
                    self.st(n, R::Rax);
                }
                0xC..=0xE => {
                    let k = (op & 0xF) as usize - 0xC;
                    self.ld(R::Rax, 0);
                    self.a.alu_rm(Alu::Add, false, R::Rax, rm(mm));
                    self.rd(k);
                    self.sext(k);
                    self.st(n, R::Rax);
                }
                _ => {
                    // MAC.L @Rm+,@Rn+
                    self.mac_ops(n, mm, 2);
                    self.call_mac(false);
                    return 3;
                }
            },
            0x1 => {
                self.ld(R::Rax, n);
                self.a.alu_ri(Alu::Add, false, R::Rax, (d4 * 4) as i32);
                self.ld(R::Rcx, mm);
                self.wr(2);
            }
            0x2 => match op & 0xF {
                0x0..=0x2 => {
                    self.ld(R::Rax, n);
                    self.ld(R::Rcx, mm);
                    self.wr((op & 0xF) as usize);
                }
                0x4..=0x6 => {
                    let k = (op & 0xF) as usize - 4;
                    self.ld(R::Rax, n);
                    self.a.alu_ri(Alu::Sub, false, R::Rax, 1 << k);
                    self.a.mov_mr(false, m(R::Rbx, TMP0_OFF), R::Rax);
                    self.ld(R::Rcx, mm);
                    self.wr(k);
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, TMP0_OFF));
                    self.st(n, R::Rax);
                }
                0x7 => {
                    // DIV0S
                    self.ld(R::Rax, n);
                    self.a.shift_ri(Sh::Shr, false, R::Rax, 31);
                    self.ld(R::Rcx, mm);
                    self.a.shift_ri(Sh::Shr, false, R::Rcx, 31);
                    self.a.mov_rm(false, R::Rdx, sr());
                    self.a.alu_ri(Alu::And, false, R::Rdx, !0x301);
                    self.a.mov_rr(false, R::R8, R::Rax);
                    self.a.shift_ri(Sh::Shl, false, R::R8, 8);
                    self.a.alu_rr(Alu::Or, false, R::Rdx, R::R8);
                    self.a.mov_rr(false, R::R8, R::Rcx);
                    self.a.shift_ri(Sh::Shl, false, R::R8, 9);
                    self.a.alu_rr(Alu::Or, false, R::Rdx, R::R8);
                    self.a.alu_rr(Alu::Xor, false, R::Rax, R::Rcx);
                    self.a.alu_rr(Alu::Or, false, R::Rdx, R::Rax);
                    self.a.mov_mr(false, sr(), R::Rdx);
                }
                0x8 => {
                    self.ld(R::Rax, n);
                    self.ld(R::Rcx, mm);
                    self.a.test_rr(false, R::Rax, R::Rcx);
                    self.set_t(Cc::E);
                }
                0x9..=0xB => {
                    let op2 = [Alu::And, Alu::Xor, Alu::Or][(op & 0xF) as usize - 9];
                    self.ld(R::Rax, n);
                    self.a.alu_rm(op2, false, R::Rax, rm(mm));
                    self.st(n, R::Rax);
                }
                0xC => {
                    // CMP/STR: some byte equal.
                    self.ld(R::Rax, n);
                    self.a.alu_rm(Alu::Xor, false, R::Rax, rm(mm));
                    self.a.alu_rr(Alu::Xor, false, R::Rdx, R::Rdx);
                    for mask in [0xFF00_0000u32, 0xFF_0000, 0xFF00, 0xFF] {
                        self.a.alu_rr(Alu::Xor, false, R::R8, R::R8);
                        self.a.test_ri(false, R::Rax, mask);
                        self.a.setcc(Cc::E, R::R8);
                        self.a.alu_rr(Alu::Or, false, R::Rdx, R::R8);
                    }
                    self.a.alu8_mi(Alu::And, sr(), 0xFE);
                    self.a.alu8_mr(Alu::Or, sr(), R::Rdx);
                }
                0xD => {
                    self.ld(R::Rax, n);
                    self.a.shift_ri(Sh::Shr, false, R::Rax, 16);
                    self.ld(R::Rcx, mm);
                    self.a.shift_ri(Sh::Shl, false, R::Rcx, 16);
                    self.a.alu_rr(Alu::Or, false, R::Rax, R::Rcx);
                    self.st(n, R::Rax);
                }
                0xE => {
                    self.a.movzx16_rm(R::Rax, rm(n));
                    self.a.movzx16_rm(R::Rcx, rm(mm));
                    self.a.imul_rr(false, R::Rax, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), R::Rax);
                }
                _ => {
                    self.a.movsx16_rm32(R::Rax, rm(n));
                    self.a.movsx16_rm32(R::Rcx, rm(mm));
                    self.a.imul_rr(false, R::Rax, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), R::Rax);
                }
            },
            0x3 => match op & 0xF {
                0x0 | 0x2 | 0x3 | 0x6 | 0x7 => {
                    let cc = match op & 0xF {
                        0x0 => Cc::E,
                        0x2 => Cc::Ae,
                        0x3 => Cc::Ge,
                        0x6 => Cc::A,
                        _ => Cc::G,
                    };
                    self.ld(R::Rax, n);
                    self.a.alu_rm(Alu::Cmp, false, R::Rax, rm(mm));
                    self.set_t(cc);
                }
                0x4 => self.div1(n, mm),
                0x5 | 0xD => {
                    self.ld(R::Rax, n);
                    self.ld(R::Rcx, mm);
                    self.a
                        .f7(if op & 0xF == 0x5 { 4 } else { 5 }, false, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACH_OFF), R::Rdx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), R::Rax);
                    return 2;
                }
                0x8 | 0xC => {
                    self.ld(R::Rax, n);
                    self.a.alu_rm(
                        if op & 0xF == 0x8 { Alu::Sub } else { Alu::Add },
                        false,
                        R::Rax,
                        rm(mm),
                    );
                    self.st(n, R::Rax);
                }
                0xA | 0xE => {
                    self.ld(R::Rax, n);
                    self.ld(R::Rcx, mm);
                    self.t_to_cf();
                    self.a.alu_rr(
                        if op & 0xF == 0xA { Alu::Sbb } else { Alu::Adc },
                        false,
                        R::Rax,
                        R::Rcx,
                    );
                    self.st(n, R::Rax);
                    self.set_t(Cc::B);
                }
                _ => {
                    // SUBV / ADDV
                    self.ld(R::Rax, n);
                    self.a.alu_rm(
                        if op & 0xF == 0xB { Alu::Sub } else { Alu::Add },
                        false,
                        R::Rax,
                        rm(mm),
                    );
                    self.st(n, R::Rax);
                    self.set_t(Cc::O);
                }
            },
            0x4 => return self.inst4(op, n, mm),
            0x5 => {
                self.ld(R::Rax, mm);
                self.a.alu_ri(Alu::Add, false, R::Rax, (d4 * 4) as i32);
                self.rd(2);
                self.st(n, R::Rax);
            }
            0x6 => match op & 0xF {
                0x0..=0x2 => {
                    let k = (op & 0xF) as usize;
                    self.ld(R::Rax, mm);
                    self.rd(k);
                    self.sext(k);
                    self.st(n, R::Rax);
                }
                0x3 => {
                    self.ld(R::Rax, mm);
                    self.st(n, R::Rax);
                }
                0x4..=0x6 => {
                    let k = (op & 0xF) as usize - 4;
                    self.ld(R::Rax, mm);
                    self.rd(k);
                    self.sext(k);
                    if n != mm {
                        self.a.alu_mi(Alu::Add, false, rm(mm), 1 << k);
                    }
                    self.st(n, R::Rax);
                }
                0x7 => {
                    self.ld(R::Rax, mm);
                    self.a.not(false, R::Rax);
                    self.st(n, R::Rax);
                }
                0x8 => {
                    self.ld(R::Rax, mm);
                    self.a.xchg_al_ah();
                    self.st(n, R::Rax);
                }
                0x9 => {
                    self.ld(R::Rax, mm);
                    self.a.shift_ri(Sh::Rol, false, R::Rax, 16);
                    self.st(n, R::Rax);
                }
                0xA => {
                    self.a.alu_rr(Alu::Xor, false, R::Rax, R::Rax);
                    self.ld(R::Rcx, mm);
                    self.t_to_cf();
                    self.a.alu_rr(Alu::Sbb, false, R::Rax, R::Rcx);
                    self.st(n, R::Rax);
                    self.set_t(Cc::B);
                }
                0xB => {
                    self.ld(R::Rax, mm);
                    self.a.neg(false, R::Rax);
                    self.st(n, R::Rax);
                }
                0xC => {
                    self.a.movzx8_rm(R::Rax, rm(mm));
                    self.st(n, R::Rax);
                }
                0xD => {
                    self.a.movzx16_rm(R::Rax, rm(mm));
                    self.st(n, R::Rax);
                }
                0xE => {
                    self.a.movsx8_rm32(R::Rax, rm(mm));
                    self.st(n, R::Rax);
                }
                _ => {
                    self.a.movsx16_rm32(R::Rax, rm(mm));
                    self.st(n, R::Rax);
                }
            },
            0x7 => self.a.alu_mi(Alu::Add, false, rm(n), sext8(imm) as i32),
            0x8 => match n {
                0x0 | 0x1 => {
                    let k = n;
                    self.ld(R::Rax, mm);
                    self.a.alu_ri(Alu::Add, false, R::Rax, (d4 << k) as i32);
                    self.ld(R::Rcx, 0);
                    self.wr(k);
                }
                0x4 | 0x5 => {
                    let k = n - 4;
                    self.ld(R::Rax, mm);
                    self.a.alu_ri(Alu::Add, false, R::Rax, (d4 << k) as i32);
                    self.rd(k);
                    self.sext(k);
                    self.st(0, R::Rax);
                }
                _ => {
                    // CMP/EQ #imm,R0
                    self.a.alu_mi(Alu::Cmp, false, rm(0), sext8(imm) as i32);
                    self.set_t(Cc::E);
                }
            },
            0x9 => {
                self.a
                    .mov_ri32(R::Rax, pcp.wrapping_add(4).wrapping_add(imm * 2));
                self.rd(1);
                self.sext(1);
                self.st(n, R::Rax);
            }
            0xC => match n {
                0x0..=0x2 => {
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, GBR_OFF));
                    self.a.alu_ri(Alu::Add, false, R::Rax, (imm << n) as i32);
                    self.ld(R::Rcx, 0);
                    self.wr(n);
                }
                0x4..=0x6 => {
                    let k = n - 4;
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, GBR_OFF));
                    self.a.alu_ri(Alu::Add, false, R::Rax, (imm << k) as i32);
                    self.rd(k);
                    self.sext(k);
                    self.st(0, R::Rax);
                }
                0x7 => self.a.mov_mi(
                    false,
                    rm(0),
                    ((pcp.wrapping_add(4) & !3).wrapping_add(imm * 4)) as i32,
                ),
                0x8 => {
                    self.a.test_mi(rm(0), imm);
                    self.set_t(Cc::E);
                }
                0x9..=0xB => {
                    let op2 = [Alu::And, Alu::Xor, Alu::Or][n - 9];
                    self.a.alu_mi(op2, false, rm(0), imm as i32);
                }
                0xC => {
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, GBR_OFF));
                    self.a.alu_rm(Alu::Add, false, R::Rax, rm(0));
                    self.rd(0);
                    self.a.test_ri(false, R::Rax, imm);
                    self.set_t(Cc::E);
                    return 3;
                }
                _ => {
                    let op2 = [Alu::And, Alu::Xor, Alu::Or][n - 0xD];
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, GBR_OFF));
                    self.a.alu_rm(Alu::Add, false, R::Rax, rm(0));
                    self.a.mov_mr(false, m(R::Rbx, TMP0_OFF), R::Rax);
                    self.rd(0);
                    self.a.alu_ri(op2, false, R::Rax, imm as i32);
                    self.a.mov_rr(false, R::Rcx, R::Rax);
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, TMP0_OFF));
                    self.wr(0);
                    return 3;
                }
            },
            0xD => {
                self.a
                    .mov_ri32(R::Rax, (pcp.wrapping_add(4) & !3).wrapping_add(imm * 4));
                self.rd(2);
                self.st(n, R::Rax);
            }
            0xE => self.a.mov_mi(false, rm(n), sext8(imm) as i32),
            _ => unreachable!("not compiled: {op:04X}"),
        }
        1
    }

    fn inst4(&mut self, op: u16, n: usize, mm: usize) -> u32 {
        let shift = |s: &mut Cg, k: Sh, by: u8, t: bool| {
            s.ld(R::Rax, n);
            s.a.shift_ri(k, false, R::Rax, by);
            s.st(n, R::Rax);
            if t {
                s.set_t(Cc::B);
            }
        };
        match op & 0xFF {
            0x00 | 0x20 => shift(self, Sh::Shl, 1, true),
            0x01 => shift(self, Sh::Shr, 1, true),
            0x21 => shift(self, Sh::Sar, 1, true),
            0x04 => shift(self, Sh::Rol, 1, true),
            0x05 => shift(self, Sh::Ror, 1, true),
            0x24 | 0x25 => {
                self.t_to_cf();
                self.ld(R::Rax, n);
                self.a.shift_ri(
                    if op & 0xFF == 0x24 { Sh::Rcl } else { Sh::Rcr },
                    false,
                    R::Rax,
                    1,
                );
                self.st(n, R::Rax);
                self.set_t(Cc::B);
            }
            0x08 => shift(self, Sh::Shl, 2, false),
            0x18 => shift(self, Sh::Shl, 8, false),
            0x28 => shift(self, Sh::Shl, 16, false),
            0x09 => shift(self, Sh::Shr, 2, false),
            0x19 => shift(self, Sh::Shr, 8, false),
            0x29 => shift(self, Sh::Shr, 16, false),
            0x10 => {
                self.ld(R::Rax, n);
                self.a.alu_ri(Alu::Sub, false, R::Rax, 1);
                self.st(n, R::Rax);
                self.set_t(Cc::E);
            }
            0x11 | 0x15 => {
                self.a.alu_mi(Alu::Cmp, false, rm(n), 0);
                self.set_t(if op & 0xFF == 0x11 { Cc::Ge } else { Cc::G });
            }
            0x02 | 0x12 | 0x22 | 0x03 | 0x13 | 0x23 => {
                let f = match op & 0xFF {
                    0x02 => MACH_OFF,
                    0x12 => MACL_OFF,
                    0x22 => PR_OFF,
                    0x03 => SR_OFF,
                    0x13 => GBR_OFF,
                    _ => VBR_OFF,
                };
                self.ld(R::Rax, n);
                self.a.alu_ri(Alu::Sub, false, R::Rax, 4);
                self.a.mov_mr(false, m(R::Rbx, TMP0_OFF), R::Rax);
                self.a.mov_rm(false, R::Rcx, m(R::Rbx, f));
                self.wr(2);
                self.a.mov_rm(false, R::Rax, m(R::Rbx, TMP0_OFF));
                self.st(n, R::Rax);
                return 2;
            }
            0x06 | 0x16 | 0x26 | 0x07 | 0x17 | 0x27 => {
                let f = match op & 0xFF {
                    0x06 => MACH_OFF,
                    0x16 => MACL_OFF,
                    0x26 => PR_OFF,
                    0x07 => SR_OFF,
                    0x17 => GBR_OFF,
                    _ => VBR_OFF,
                };
                self.ld(R::Rax, n);
                self.rd(2);
                self.a.alu_mi(Alu::Add, false, rm(n), 4);
                if op & 0xFF == 0x07 {
                    self.a
                        .alu_ri(Alu::And, false, R::Rax, crate::SR_MASK as i32);
                }
                self.a.mov_mr(false, m(R::Rbx, f), R::Rax);
                return 3;
            }
            0x0A | 0x1A | 0x2A | 0x0E | 0x1E | 0x2E => {
                let f = match op & 0xFF {
                    0x0A => MACH_OFF,
                    0x1A => MACL_OFF,
                    0x2A => PR_OFF,
                    0x0E => SR_OFF,
                    0x1E => GBR_OFF,
                    _ => VBR_OFF,
                };
                self.ld(R::Rax, n);
                if op & 0xFF == 0x0E {
                    self.a
                        .alu_ri(Alu::And, false, R::Rax, crate::SR_MASK as i32);
                }
                self.a.mov_mr(false, m(R::Rbx, f), R::Rax);
            }
            0x1B => {
                // TAS.B @Rn
                self.ld(R::Rax, n);
                self.a.mov_mr(false, m(R::Rbx, TMP0_OFF), R::Rax);
                self.rd(0);
                self.a.test_rr(false, R::Rax, R::Rax);
                self.set_t(Cc::E);
                self.a.alu_ri(Alu::Or, false, R::Rax, 0x80);
                self.a.mov_rr(false, R::Rcx, R::Rax);
                self.a.mov_rm(false, R::Rax, m(R::Rbx, TMP0_OFF));
                self.wr(0);
                return 4;
            }
            _ => {
                // MAC.W @Rm+,@Rn+
                self.mac_ops(n, mm, 1);
                self.call_mac(true);
                return 3;
            }
        }
        1
    }

    /// The two reads of MAC.L / MAC.W (size index `k`): b from @Rn into
    /// tmp0, a from @Rm into eax, both registers stepped.
    fn mac_ops(&mut self, n: usize, mm: usize, k: usize) {
        self.ld(R::Rax, n);
        self.rd(k);
        self.a.mov_mr(false, m(R::Rbx, TMP0_OFF), R::Rax);
        self.a.alu_mi(Alu::Add, false, rm(n), 1 << k);
        self.ld(R::Rax, mm);
        self.rd(k);
        self.a.alu_mi(Alu::Add, false, rm(mm), 1 << k);
    }

    /// DIV1 Rm,Rn.
    fn div1(&mut self, n: usize, mm: usize) {
        let a = &mut self.a;
        let (add, done) = (a.label(), a.label());
        a.mov_rm(false, R::Rdx, sr());
        a.mov_rm(false, R::Rax, rm(n));
        a.mov_rr(false, R::R8, R::Rax);
        a.shift_ri(Sh::Shr, false, R::R8, 31);
        a.alu_rr(Alu::Add, false, R::Rax, R::Rax);
        a.mov_rr(false, R::Rcx, R::Rdx);
        a.alu_ri(Alu::And, false, R::Rcx, 1);
        a.alu_rr(Alu::Or, false, R::Rax, R::Rcx);
        a.mov_rr(false, R::R9, R::Rdx);
        a.shift_ri(Sh::Shr, false, R::R9, 8);
        a.alu_ri(Alu::And, false, R::R9, 1);
        a.mov_rr(false, R::R10, R::Rdx);
        a.shift_ri(Sh::Shr, false, R::R10, 9);
        a.alu_ri(Alu::And, false, R::R10, 1);
        // Rm is read after Rn was shifted (the same register when n == m).
        if n == mm {
            a.mov_rr(false, R::Rcx, R::Rax);
        } else {
            a.mov_rm(false, R::Rcx, rm(mm));
        }
        a.alu_rr(Alu::Cmp, false, R::R9, R::R10);
        a.jcc(Cc::Ne, add);
        a.alu_rr(Alu::Sub, false, R::Rax, R::Rcx);
        a.setcc(Cc::B, R::R11);
        a.jmp(done);
        a.bind(add);
        a.alu_rr(Alu::Add, false, R::Rax, R::Rcx);
        a.setcc(Cc::B, R::R11);
        a.bind(done);
        a.movzx8_rr(R::R11, R::R11);
        a.mov_mr(false, rm(n), R::Rax);
        a.alu_rr(Alu::Xor, false, R::R8, R::R11);
        a.alu_rr(Alu::Xor, false, R::R8, R::R10);
        a.mov_rr(false, R::Rcx, R::R8);
        a.alu_rr(Alu::Xor, false, R::Rcx, R::R10);
        a.alu_ri(Alu::Xor, false, R::Rcx, 1);
        a.alu_ri(Alu::And, false, R::Rdx, !0x101);
        a.shift_ri(Sh::Shl, false, R::R8, 8);
        a.alu_rr(Alu::Or, false, R::Rdx, R::R8);
        a.alu_rr(Alu::Or, false, R::Rdx, R::Rcx);
        a.mov_mr(false, sr(), R::Rdx);
    }
}

/// Compile the block at `pc` (key `k`); None when the code there can't
/// be compiled (not in the cache or the fast RAM, or an instruction left
/// to the interpreter first).
pub(crate) fn compile<B: Board>(
    jit: &mut Jit,
    chip: &Sh7604,
    _b: &mut B,
    pc: u32,
    k: u64,
) -> Option<u64> {
    let mode = (k >> 32) as u32 & 0xFF;
    let cached = mode & 1 != 0;
    let id = mode & 2 != 0;
    let h = jit.helpers?;
    if pc >> 29 > 1 {
        return None;
    }
    let fast = h.fast;
    let word = |a: u32| -> Option<u16> {
        if cached && let Some(w) = chip.cache.find(a) {
            return Some(chip.cache.get(Cache::off(w, a), 2) as u16);
        }
        let f = fast?;
        let p = a & 0x1FFF_FFFF;
        f.contains(p).then(|| f.peek16(p))
    };
    // The words, in address order; the units (instructions, a branch
    // with its slot) by their first word.
    let mut words: Vec<u16> = Vec::new();
    let mut units: Vec<(usize, Class)> = Vec::new();
    let at_word = |words: &mut Vec<u16>, i: usize| -> Option<u16> {
        if i < words.len() {
            return Some(words[i]);
        }
        let w = word(pc.wrapping_add(2 * i as u32))?;
        words.push(w);
        Some(w)
    };
    let mut i = 0usize;
    while units.len() < MAX_INSTS {
        let Some(op) = at_word(&mut words, i) else {
            break;
        };
        let c = class(op);
        match c {
            Class::No => break,
            Class::Alu | Class::Mem | Class::Cond => {
                units.push((i, c));
                i += 1;
            }
            Class::EndAfter | Class::EndAfterMem => {
                units.push((i, c));
                break;
            }
            Class::CondD => {
                let Some(s) = at_word(&mut words, i + 1) else {
                    break;
                };
                if !slot_ok(s, true) {
                    break;
                }
                units.push((i, c));
                i += 1;
            }
            Class::Branch(br) => {
                let Some(s) = at_word(&mut words, i + 1) else {
                    break;
                };
                if !slot_ok(s, matches!(br, Br::Bra | Br::Bsr)) {
                    break;
                }
                units.push((i, c));
                break;
            }
        }
    }
    if units.is_empty() {
        return None;
    }
    // Words used: up to the last unit's delay slot.
    let nwords = units
        .iter()
        .map(|&(j, c)| {
            j + if matches!(c, Class::CondD | Class::Branch(_)) {
                2
            } else {
                1
            }
        })
        .max()
        .unwrap_or(0);
    words.truncate(nwords);
    let classes: Vec<Class> = words.iter().map(|&w| class(w)).collect();
    let line = |j: usize| pc.wrapping_add(2 * j as u32) >> 4;
    // A fetch looks the line up when it starts the block or a line, or
    // follows a data access.
    let needs_check = |j: usize| {
        cached && (id || j == 0 || line(j) != line(j - 1) || touches_memory(classes[j - 1]))
    };
    // The words a lookup compares: up to the next check.
    let run_of = |j: usize| -> [u8; 32] {
        let mut p = [0u8; 32];
        let mut x = j;
        loop {
            let a = pc.wrapping_add(2 * x as u32);
            let o = a as usize & 0xE;
            p[o..o + 2].copy_from_slice(&words[x].to_be_bytes());
            p[16 + o] = 0xFF;
            p[17 + o] = 0xFF;
            x += 1;
            if x >= words.len() || needs_check(x) {
                break;
            }
        }
        p
    };
    // The whole line as compiled (for the owner id).
    let line_bytes = |a: u32| -> Option<[u8; 16]> {
        let l = a & !0xF;
        let mut b = [0u8; 16];
        for k in 0..8 {
            b[2 * k..2 * k + 2].copy_from_slice(&word(l + 2 * k as u32)?.to_be_bytes());
        }
        Some(b)
    };
    let mut pools: Vec<Option<[u8; POOL]>> = Vec::with_capacity(words.len());
    for j in 0..words.len() {
        pools.push(needs_check(j).then(|| {
            let mut p = [0u8; POOL];
            p[..32].copy_from_slice(&run_of(j));
            let a = pc.wrapping_add(2 * j as u32);
            if let Some(lb) = line_bytes(a) {
                // The compiled words must be the line's (they are, unless
                // the cache and the fast RAM disagree mid-line).
                if (0..16).all(|i| (lb[i] ^ p[i]) & p[16 + i] == 0) {
                    p[32..48].copy_from_slice(&lb);
                    let id = jit.line_id(a & 0x1FFF_FFF0, lb);
                    p[48..52].copy_from_slice(&id.to_le_bytes());
                }
            }
            p
        }));
    }
    let chk = |j: usize| pools[j];
    // Cache-through code: its bytes inside the fast RAM, compared at entry.
    let phys0 = pc & 0x1FFF_FFFF;
    let len = 2 * words.len() as u32;
    if !cached {
        let f = fast?;
        let off0 = phys0 & f.off_mask;
        if !f.contains(phys0.wrapping_add(len - 1)) || off0 + len - 1 > f.off_mask {
            return None;
        }
    }
    let at = jit.next_at();
    let mut g = Cg {
        a: Asm::new(),
        st: jit.stubs,
        h,
        at,
        start: pc,
        cached,
        fw: if cached {
            0
        } else {
            fast.map_or(0, |f| f.read_wait[1])
        },
        exits: Vec::new(),
        pools: Vec::new(),
    };
    g.a.nop5();
    let entry_exit = g.exit(Exit::Pc(pc, EXIT_PC));
    if !cached {
        let f = fast?;
        let stale = g.exit(Exit::Pc(pc, EXIT_STALE));
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_be_bytes()).collect();
        let off0 = (phys0 & f.off_mask) as usize;
        g.a.mov_ri(R::Rdx, f.ptr as u64 + off0 as u64);
        let mut o = 0usize;
        while o < bytes.len() {
            let left = bytes.len() - o;
            let mem = m(R::Rdx, o as i32);
            if left >= 8 {
                g.a.mov_rm(true, R::Rax, mem);
                g.a.mov_ri(
                    R::Rcx,
                    u64::from_le_bytes(bytes[o..o + 8].try_into().unwrap()),
                );
                g.a.alu_rr(Alu::Cmp, true, R::Rax, R::Rcx);
                o += 8;
            } else if left >= 4 {
                g.a.mov_rm(false, R::Rax, mem);
                g.a.alu_ri(
                    Alu::Cmp,
                    false,
                    R::Rax,
                    u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap()) as i32,
                );
                o += 4;
            } else {
                g.a.movzx16_rm(R::Rax, mem);
                g.a.alu_ri(
                    Alu::Cmp,
                    false,
                    R::Rax,
                    u16::from_le_bytes([bytes[o], bytes[o + 1]]) as i32,
                );
                o += 2;
            }
            g.a.jcc(Cc::Ne, stale);
        }
        g.a.mov_mi(false, m(R::Rbx, BLK_LO_OFF), phys0 as i32);
        g.a.mov_mi(false, m(R::Rbx, BLK_LEN_OFF), len as i32);
    } else {
        g.a.mov_mi(false, m(R::Rbx, BLK_LEN_OFF), 0);
    }
    let fw = g.fw;
    for (u, &(j, c)) in units.iter().enumerate() {
        let ipc = pc.wrapping_add(2 * j as u32);
        let next = ipc.wrapping_add(2);
        if u > 0 {
            g.budget_check(Exit::Pc(ipc, EXIT_PC));
        }
        let check = chk(j);
        let fold_j = check.is_some() || touches_memory(c);
        let mis = if check.is_some() {
            g.exit(Exit::Pc(ipc, EXIT_MISFETCH))
        } else {
            g.a.label()
        };
        g.fetch(ipc, check, mis);
        let op = words[j];
        match c {
            Class::Alu | Class::Mem | Class::EndAfter | Class::EndAfterMem => {
                let cy = g.inst(op, ipc);
                g.end(cy + fw, fold_j);
                if fold_j {
                    g.req_check(Exit::Pc(next, EXIT_PC));
                }
                if matches!(c, Class::EndAfter | Class::EndAfterMem) {
                    let l = g.exit(Exit::Pc(next, EXIT_PC));
                    g.a.jmp(l);
                }
            }
            Class::Cond => {
                let target = ipc
                    .wrapping_add(4)
                    .wrapping_add(sext8(op as u32 & 0xFF) << 1);
                let bt = (op >> 8) & 0xF == 0x9;
                let nt = g.a.label();
                g.a.test8_mi(sr(), 1);
                g.a.jcc(if bt { Cc::E } else { Cc::Ne }, nt);
                g.end(3 + fw, fold_j);
                if fold_j {
                    g.req_check(Exit::Pc(target, EXIT_PC));
                }
                g.chain(ipc, target);
                g.a.bind(nt);
                g.end(1 + fw, fold_j);
                if fold_j {
                    g.req_check(Exit::Pc(next, EXIT_PC));
                }
            }
            Class::CondD => {
                let target = ipc
                    .wrapping_add(4)
                    .wrapping_add(sext8(op as u32 & 0xFF) << 1);
                let bt = (op >> 8) & 0xF == 0xD;
                let nt = g.a.label();
                g.a.test8_mi(sr(), 1);
                g.a.jcc(if bt { Cc::E } else { Cc::Ne }, nt);
                // Taken: the slot, then the target.
                let s = words[j + 1];
                let sc = class(s);
                let scheck = chk(j + 1);
                let fold = fold_j || scheck.is_some() || touches_memory(sc);
                let smis = g.a.label();
                g.fetch(next, scheck, smis);
                let cy = g.inst(s, target);
                g.end(cy + 2 + 2 * fw, fold);
                let after = g.a.label();
                g.a.bind(after);
                if fold {
                    g.req_check(Exit::Pc(target, EXIT_PC));
                }
                if matches!(sc, Class::EndAfter | Class::EndAfterMem) {
                    let l = g.exit(Exit::Pc(target, EXIT_PC));
                    g.a.jmp(l);
                } else {
                    g.chain(ipc, target);
                }
                slot_miss(&mut g, smis, next, Some(target), 2 + 2 * fw);
                g.a.bind(nt);
                g.end(1 + fw, fold_j);
                if fold_j {
                    g.req_check(Exit::Pc(next, EXIT_PC));
                }
            }
            Class::Branch(br) => {
                let n = ((op >> 8) & 0xF) as usize;
                let stat = match br {
                    Br::Bra | Br::Bsr => {
                        if br == Br::Bsr {
                            g.a.mov_mi(false, m(R::Rbx, PR_OFF), ipc.wrapping_add(4) as i32);
                        }
                        Some(
                            ipc.wrapping_add(4)
                                .wrapping_add(crate::interp::sext12(op as u32) << 1),
                        )
                    }
                    Br::Braf | Br::Bsrf => {
                        if br == Br::Bsrf {
                            g.a.mov_mi(false, m(R::Rbx, PR_OFF), ipc.wrapping_add(4) as i32);
                        }
                        g.ld(R::Rax, n);
                        g.a.alu_ri(Alu::Add, false, R::Rax, ipc.wrapping_add(4) as i32);
                        g.a.mov_mr(false, m(R::Rbx, JT_OFF), R::Rax);
                        None
                    }
                    Br::Jmp | Br::Jsr => {
                        if br == Br::Jsr {
                            g.a.mov_mi(false, m(R::Rbx, PR_OFF), ipc.wrapping_add(4) as i32);
                        }
                        g.ld(R::Rax, n);
                        g.a.mov_mr(false, m(R::Rbx, JT_OFF), R::Rax);
                        None
                    }
                    Br::Rts => {
                        g.a.mov_rm(false, R::Rax, m(R::Rbx, PR_OFF));
                        g.a.mov_mr(false, m(R::Rbx, JT_OFF), R::Rax);
                        None
                    }
                    Br::Rte => {
                        // PC, then SR from the stack.
                        g.ld(R::Rax, 15);
                        g.rd(2);
                        g.a.mov_mr(false, m(R::Rbx, JT_OFF), R::Rax);
                        g.ld(R::Rax, 15);
                        g.a.alu_ri(Alu::Add, false, R::Rax, 4);
                        g.st(15, R::Rax);
                        g.rd(2);
                        g.a.alu_ri(Alu::And, false, R::Rax, crate::SR_MASK as i32);
                        g.a.mov_mr(false, sr(), R::Rax);
                        g.a.alu_mi(Alu::Add, false, rm(15), 4);
                        None
                    }
                };
                let s = words[j + 1];
                let sc = class(s);
                let scheck = chk(j + 1);
                let fold = fold_j || scheck.is_some() || touches_memory(sc);
                let smis = g.a.label();
                g.fetch(next, scheck, smis);
                let cy = g.inst(s, stat.unwrap_or(0));
                let extra = if br == Br::Rte { 4 } else { 2 };
                g.end(cy + extra + 2 * fw, fold);
                let to_exit = |t: Option<u32>| match t {
                    Some(t) => Exit::Pc(t, EXIT_PC),
                    None => Exit::Dyn(EXIT_PC),
                };
                if fold {
                    g.req_check(to_exit(stat));
                }
                let ends = matches!(sc, Class::EndAfter | Class::EndAfterMem) || br == Br::Rte;
                match stat {
                    Some(t) if !ends => g.chain(ipc, t),
                    None if !ends => {
                        g.budget_check(Exit::Dyn(EXIT_PC));
                        g.a.mov_rm(false, R::Rax, m(R::Rbx, JT_OFF));
                        g.a.jmp_abs(g.st.ind);
                    }
                    _ => {
                        let l = g.exit(to_exit(stat));
                        g.a.jmp(l);
                    }
                }
                slot_miss(&mut g, smis, next, stat, extra + 2 * fw);
            }
            Class::No => unreachable!(),
        }
    }
    // Falling off the end (no branch ended the block).
    let last = units.last().unwrap();
    if !matches!(
        last.1,
        Class::Branch(_) | Class::EndAfter | Class::EndAfterMem
    ) {
        // The next instruction is the one after the last unit: after a BT/S /
        // BF/S not taken that is its delay slot's word (the slot is counted
        // in `nwords` for the taken path only).
        let end_pc = pc.wrapping_add(2 * (last.0 as u32 + 1));
        g.chain(end_pc.wrapping_sub(2), end_pc);
    }
    // The exits.
    let epilogue = g.st.epilogue;
    let mut entry_off = 0usize;
    for (l, e) in std::mem::take(&mut g.exits) {
        g.a.bind(l);
        if l == entry_exit {
            entry_off = g.a.pos();
        }
        let code = match e {
            Exit::Pc(p, c) => {
                g.a.mov_mi(false, m(R::Rbx, PC_OFF), p as i32);
                c
            }
            Exit::Dyn(c) => {
                g.a.mov_rm(false, R::Rax, m(R::Rbx, JT_OFF));
                g.a.mov_mr(false, m(R::Rbx, PC_OFF), R::Rax);
                c
            }
            Exit::Link(p, site) | Exit::Loop(p, site) => {
                g.a.mov_mi(false, m(R::Rbx, PC_OFF), p as i32);
                g.a.mov_ri(R::Rax, g.at + site as u64);
                g.a.mov_mr(true, m(R::Rbx, LINK_OFF), R::Rax);
                if matches!(e, Exit::Link(..)) {
                    EXIT_LINK
                } else {
                    EXIT_LOOP
                }
            }
        };
        g.a.mov_mi(false, m(R::Rbx, BLK_PC_OFF), pc as i32);
        g.a.mov_ri32(R::Rax, code);
        g.a.jmp_abs(epilogue);
    }
    for (l, p) in std::mem::take(&mut g.pools) {
        g.a.bind(l);
        g.a.raw(&p);
    }
    Some(jit.place(k, &mut g.a, at, entry_off))
}

/// The out-of-line path of a delay slot whose word was not the compiled
/// one: the interpreter runs it, the branch's own states are added and
/// the block leaves to be retired.
fn slot_miss(g: &mut Cg, l: Label, slot: u32, target: Option<u32>, states: u32) {
    if !g.cached {
        return;
    }
    let skip = g.a.label();
    g.a.jmp(skip);
    g.a.bind(l);
    match target {
        Some(t) => g.a.mov_ri32(ARGS[3], t),
        None => g.a.mov_rm(false, ARGS[3], m(R::Rbx, JT_OFF)),
    }
    g.a.mov_ri32(ARGS[2], slot);
    g.a.mov_mr(false, m(R::Rbx, USED_OFF), R::R14);
    g.a.mov_rm(true, ARGS[1], m(R::Rbx, BOARD_OFF));
    g.a.mov_rr(true, ARGS[0], R::Rbx);
    g.a.mov_ri(R::Rax, g.h.slot);
    g.a.call_r(R::Rax);
    take_iw(&mut g.a);
    g.end(states, true);
    let e = match target {
        Some(t) => Exit::Pc(t, EXIT_CHANGED),
        None => Exit::Dyn(EXIT_CHANGED),
    };
    let x = g.exit(e);
    g.a.jmp(x);
    g.a.bind(skip);
}
