//! A small x86-64 machine-code writer (the SH-4 recompiler's, with the
//! forms the SH-2 compiler adds): the instruction forms the block
//! compiler uses, encoded from the Intel/AMD manuals' tables (REX, ModRM,
//! SIB, displacement, immediate), plus labels for local jumps and
//! fix-ups for jumps out of the block.

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum R {
    Rax = 0,
    Rcx = 1,
    Rdx = 2,
    Rbx = 3,
    Rsp = 4,
    Rbp = 5,
    Rsi = 6,
    Rdi = 7,
    R8 = 8,
    R9 = 9,
    R10 = 10,
    R11 = 11,
    R12 = 12,
    R13 = 13,
    R14 = 14,
    R15 = 15,
}

impl R {
    #[inline]
    fn n(self) -> u8 {
        self as u8
    }
}

/// Condition codes (the low nibble of Jcc / SETcc / CMOVcc).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Cc {
    O = 0x0,
    B = 0x2,
    Ae = 0x3,
    E = 0x4,
    Ne = 0x5,
    Be = 0x6,
    A = 0x7,
    S = 0x8,
    P = 0xA,
    Np = 0xB,
    L = 0xC,
    Ge = 0xD,
    Le = 0xE,
    G = 0xF,
}

/// Group-1 ALU operations (the /digit and the opcode row).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Alu {
    Add = 0,
    Or = 1,
    Adc = 2,
    Sbb = 3,
    And = 4,
    Sub = 5,
    Xor = 6,
    Cmp = 7,
}

/// Group-2 shifts.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Sh {
    Rol = 0,
    Ror = 1,
    Rcl = 2,
    Rcr = 3,
    Shl = 4,
    Shr = 5,
    Sar = 7,
}

/// `[base + disp]` or `[base + index*scale + disp]`.
#[derive(Clone, Copy, Debug)]
pub struct Mem {
    pub base: R,
    pub index: Option<(R, u8)>,
    pub disp: i32,
}

pub fn m(base: R, disp: i32) -> Mem {
    Mem {
        base,
        index: None,
        disp,
    }
}

pub fn mi(base: R, index: R, disp: i32) -> Mem {
    Mem {
        base,
        index: Some((index, 1)),
        disp,
    }
}

/// xmm register `x` in a register-direct ModRM field.
fn xr(x: u8) -> R {
    const ALL: [R; 16] = [
        R::Rax,
        R::Rcx,
        R::Rdx,
        R::Rbx,
        R::Rsp,
        R::Rbp,
        R::Rsi,
        R::Rdi,
        R::R8,
        R::R9,
        R::R10,
        R::R11,
        R::R12,
        R::R13,
        R::R14,
        R::R15,
    ];
    ALL[x as usize & 15]
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Label(u32);

enum Rm {
    R(R),
    M(Mem),
}

pub struct Asm {
    pub buf: Vec<u8>,
    labels: Vec<Option<usize>>,
    /// (position of a rel32, label).
    fix: Vec<(usize, Label)>,
    /// (position of a rel32, absolute target): resolved on placement.
    ext: Vec<(usize, u64)>,
}

impl Asm {
    pub fn new() -> Self {
        Asm {
            buf: Vec::with_capacity(4096),
            labels: Vec::new(),
            fix: Vec::new(),
            ext: Vec::new(),
        }
    }

    pub fn pos(&self) -> usize {
        self.buf.len()
    }

    #[inline]
    fn b(&mut self, v: u8) {
        self.buf.push(v);
    }

    fn d(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn q(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn label(&mut self) -> Label {
        self.labels.push(None);
        Label(self.labels.len() as u32 - 1)
    }

    pub fn bind(&mut self, l: Label) {
        self.labels[l.0 as usize] = Some(self.buf.len());
    }

    /// Resolve the local labels; returns the absolute fix-ups (rel32
    /// position, target) for the caller to patch once the code is placed.
    pub fn finish(&mut self) -> Vec<(usize, u64)> {
        for &(at, l) in &self.fix {
            let to = self.labels[l.0 as usize].expect("unbound label");
            let rel = to as i64 - (at as i64 + 4);
            self.buf[at..at + 4].copy_from_slice(&(rel as i32).to_le_bytes());
        }
        self.fix.clear();
        std::mem::take(&mut self.ext)
    }

    // ---- encoding core -------------------------------------------------

    /// REX prefix for `reg` (ModRM.reg) and `rm`; `byte` forces one when
    /// a byte register 4-7 is named (SPL..DIL instead of AH..BH).
    fn rex(&mut self, w: bool, reg: u8, rm: &Rm, byte: bool) {
        let (x, bb) = match rm {
            Rm::R(r) => (0, r.n()),
            Rm::M(mm) => (mm.index.map_or(0, |(i, _)| i.n()), mm.base.n()),
        };
        let v =
            0x40 | ((w as u8) << 3) | ((reg >> 3) & 1) << 2 | ((x >> 3) & 1) << 1 | ((bb >> 3) & 1);
        let need_byte =
            byte && ((4..8).contains(&reg) || matches!(rm, Rm::R(r) if (4..8).contains(&r.n())));
        if v != 0x40 || need_byte {
            self.b(v);
        }
    }

    fn modrm(&mut self, reg: u8, rm: &Rm) {
        let reg = (reg & 7) << 3;
        match rm {
            Rm::R(r) => self.b(0xC0 | reg | (r.n() & 7)),
            Rm::M(mm) => {
                let base = mm.base.n() & 7;
                let disp = mm.disp;
                let md = if disp == 0 && base != 5 {
                    0x00
                } else if (-128..=127).contains(&disp) {
                    0x40
                } else {
                    0x80
                };
                match mm.index {
                    Some((ix, scale)) => {
                        let ss = match scale {
                            1 => 0,
                            2 => 1,
                            4 => 2,
                            _ => 3,
                        };
                        self.b(md | reg | 4);
                        self.b((ss << 6) | ((ix.n() & 7) << 3) | base);
                    }
                    None if base == 4 => {
                        self.b(md | reg | 4);
                        self.b(0x24);
                    }
                    None => self.b(md | reg | base),
                }
                match md {
                    0x40 => self.b(disp as i8 as u8),
                    0x80 => self.d(disp as u32),
                    _ => {}
                }
            }
        }
    }

    /// prefix66? REX opcode ModRM [SIB] [disp].
    fn op(&mut self, p66: bool, w: bool, opc: &[u8], reg: u8, rm: Rm, byte: bool) {
        if p66 {
            self.b(0x66);
        }
        self.rex(w, reg, &rm, byte);
        for &o in opc {
            self.b(o);
        }
        self.modrm(reg, &rm);
    }

    // ---- moves ---------------------------------------------------------

    pub fn mov_rr(&mut self, w: bool, dst: R, src: R) {
        self.op(false, w, &[0x89], src.n(), Rm::R(dst), false);
    }

    pub fn mov_rm(&mut self, w: bool, dst: R, mem: Mem) {
        self.op(false, w, &[0x8B], dst.n(), Rm::M(mem), false);
    }

    pub fn mov_mr(&mut self, w: bool, mem: Mem, src: R) {
        self.op(false, w, &[0x89], src.n(), Rm::M(mem), false);
    }

    pub fn mov8_mr(&mut self, mem: Mem, src: R) {
        self.op(false, false, &[0x88], src.n(), Rm::M(mem), true);
    }

    pub fn mov16_mr(&mut self, mem: Mem, src: R) {
        self.op(true, false, &[0x89], src.n(), Rm::M(mem), false);
    }

    /// Register = 64-bit constant, in the shortest form.
    pub fn mov_ri(&mut self, dst: R, v: u64) {
        if v <= u32::MAX as u64 {
            if v == 0 {
                self.alu_rr(Alu::Xor, false, dst, dst);
                return;
            }
            self.rex(false, 0, &Rm::R(dst), false);
            self.b(0xB8 + (dst.n() & 7));
            self.d(v as u32);
        } else if v as i64 >= i32::MIN as i64 && v as i64 <= i32::MAX as i64 {
            self.op(false, true, &[0xC7], 0, Rm::R(dst), false);
            self.d(v as u32);
        } else {
            self.rex(true, 0, &Rm::R(dst), false);
            self.b(0xB8 + (dst.n() & 7));
            self.q(v);
        }
    }

    /// `mov byte [mem], imm8`.
    pub fn mov_mi8(&mut self, mem: Mem, v: u8) {
        self.op(false, false, &[0xC6], 0, Rm::M(mem), false);
        self.b(v);
    }

    /// `mov [mem], imm32` (sign-extended when `w`).
    pub fn mov_mi(&mut self, w: bool, mem: Mem, v: i32) {
        self.op(false, w, &[0xC7], 0, Rm::M(mem), false);
        self.d(v as u32);
    }

    pub fn movsxd(&mut self, dst: R, src: R) {
        self.op(false, true, &[0x63], dst.n(), Rm::R(src), false);
    }

    pub fn movsxd_rm(&mut self, dst: R, mem: Mem) {
        self.op(false, true, &[0x63], dst.n(), Rm::M(mem), false);
    }

    /// dst(32, zero-extending) = byte at mem.
    pub fn movzx8_rm(&mut self, dst: R, mem: Mem) {
        self.op(false, false, &[0x0F, 0xB6], dst.n(), Rm::M(mem), false);
    }

    /// dst(32) = sign-extended low byte of src.
    pub fn movsx8_rr32(&mut self, dst: R, src: R) {
        self.op(false, false, &[0x0F, 0xBE], dst.n(), Rm::R(src), true);
    }

    /// dst(32) = sign-extended low word of src.
    pub fn movsx16_rr32(&mut self, dst: R, src: R) {
        self.op(false, false, &[0x0F, 0xBF], dst.n(), Rm::R(src), false);
    }

    /// dst(32) = zero-extended word at mem.
    pub fn movzx16_rm(&mut self, dst: R, mem: Mem) {
        self.op(false, false, &[0x0F, 0xB7], dst.n(), Rm::M(mem), false);
    }

    /// dst(32) = sign-extended word at mem.
    pub fn movsx16_rm32(&mut self, dst: R, mem: Mem) {
        self.op(false, false, &[0x0F, 0xBF], dst.n(), Rm::M(mem), false);
    }

    /// dst(32) = sign-extended byte at mem.
    pub fn movsx8_rm32(&mut self, dst: R, mem: Mem) {
        self.op(false, false, &[0x0F, 0xBE], dst.n(), Rm::M(mem), false);
    }

    /// `bt [mem], r` (64-bit bit offset: the bit string starts at mem).
    pub fn bt_mr(&mut self, mem: Mem, bit: R) {
        self.op(false, true, &[0x0F, 0xA3], bit.n(), Rm::M(mem), false);
    }

    /// `bsr dst, src` (ZF = src was zero).
    pub fn bsr_rr(&mut self, dst: R, src: R) {
        self.op(false, false, &[0x0F, 0xBD], dst.n(), Rm::R(src), false);
    }

    pub fn lea(&mut self, w: bool, dst: R, mem: Mem) {
        self.op(false, w, &[0x8D], dst.n(), Rm::M(mem), false);
    }

    // ---- arithmetic ----------------------------------------------------

    pub fn alu_rr(&mut self, op: Alu, w: bool, dst: R, src: R) {
        self.op(false, w, &[(op as u8) * 8 + 1], src.n(), Rm::R(dst), false);
    }

    pub fn alu_rm(&mut self, op: Alu, w: bool, dst: R, mem: Mem) {
        self.op(false, w, &[(op as u8) * 8 + 3], dst.n(), Rm::M(mem), false);
    }

    pub fn alu_ri(&mut self, op: Alu, w: bool, dst: R, v: i32) {
        if (-128..=127).contains(&v) {
            self.op(false, w, &[0x83], op as u8, Rm::R(dst), false);
            self.b(v as i8 as u8);
        } else {
            self.op(false, w, &[0x81], op as u8, Rm::R(dst), false);
            self.d(v as u32);
        }
    }

    pub fn alu_mi(&mut self, op: Alu, w: bool, mem: Mem, v: i32) {
        if (-128..=127).contains(&v) {
            self.op(false, w, &[0x83], op as u8, Rm::M(mem), false);
            self.b(v as i8 as u8);
        } else {
            self.op(false, w, &[0x81], op as u8, Rm::M(mem), false);
            self.d(v as u32);
        }
    }

    /// `cmp byte [mem], imm8` and friends.
    pub fn alu8_mi(&mut self, op: Alu, mem: Mem, v: u8) {
        self.op(false, false, &[0x80], op as u8, Rm::M(mem), false);
        self.b(v);
    }

    pub fn test_rr(&mut self, w: bool, a: R, b: R) {
        self.op(false, w, &[0x85], b.n(), Rm::R(a), false);
    }

    pub fn test_ri(&mut self, w: bool, a: R, v: u32) {
        self.op(false, w, &[0xF7], 0, Rm::R(a), false);
        self.d(v);
    }

    pub fn test_mi(&mut self, mem: Mem, v: u32) {
        self.op(false, false, &[0xF7], 0, Rm::M(mem), false);
        self.d(v);
    }

    pub fn shift_ri(&mut self, k: Sh, w: bool, r: R, n: u8) {
        self.op(false, w, &[0xC1], k as u8, Rm::R(r), false);
        self.b(n);
    }

    /// Shift by CL.
    pub fn shift_rcl(&mut self, k: Sh, w: bool, r: R) {
        self.op(false, w, &[0xD3], k as u8, Rm::R(r), false);
    }

    pub fn imul_rr(&mut self, w: bool, dst: R, src: R) {
        self.op(false, w, &[0x0F, 0xAF], dst.n(), Rm::R(src), false);
    }

    /// F7 group: 2 not, 3 neg, 4 mul, 5 imul, 6 div, 7 idiv.
    pub fn f7(&mut self, digit: u8, w: bool, r: R) {
        self.op(false, w, &[0xF7], digit, Rm::R(r), false);
    }

    pub fn not(&mut self, w: bool, r: R) {
        self.f7(2, w, r);
    }

    pub fn neg(&mut self, w: bool, r: R) {
        self.f7(3, w, r);
    }

    pub fn setcc(&mut self, cc: Cc, r: R) {
        self.op(false, false, &[0x0F, 0x90 + cc as u8], 0, Rm::R(r), true);
    }

    pub fn setcc_m(&mut self, cc: Cc, mem: Mem) {
        self.op(false, false, &[0x0F, 0x90 + cc as u8], 0, Rm::M(mem), false);
    }

    pub fn cmov(&mut self, cc: Cc, w: bool, dst: R, src: R) {
        self.op(
            false,
            w,
            &[0x0F, 0x40 + cc as u8],
            dst.n(),
            Rm::R(src),
            false,
        );
    }

    // ---- SSE scalar ----------------------------------------------------

    /// prefix [REX] 0F opc ModRM: the scalar SSE forms (xmm registers
    /// are numbered like the general ones).
    fn sse(&mut self, prefix: u8, w: bool, opc: u8, reg: u8, rm: Rm) {
        if prefix != 0 {
            self.b(prefix);
        }
        self.rex(w, reg, &rm, false);
        self.b(0x0F);
        self.b(opc);
        self.modrm(reg, &rm);
    }

    /// cvt(t)ss/sd2si r, xmm: `trunc` rounds toward zero, else by MXCSR.
    pub fn cvt_x_int(&mut self, dbl: bool, long: bool, trunc: bool, r: R, x: u8) {
        let opc = if trunc { 0x2C } else { 0x2D };
        self.sse(
            if dbl { 0xF2 } else { 0xF3 },
            long,
            opc,
            r.n(),
            Rm::R(xr(x)),
        );
    }

    /// movd r32, xmm / movq r64, xmm.
    pub fn movd_rx(&mut self, w: bool, r: R, x: u8) {
        self.sse(0x66, w, 0x7E, x, Rm::R(r));
    }

    /// movd xmm, r32 / movq xmm, r64.
    pub fn movd_xr(&mut self, w: bool, x: u8, r: R) {
        self.sse(0x66, w, 0x6E, x, Rm::R(r));
    }

    /// Scalar arithmetic xmm op= xmm (opcodes as `arith_xm`).
    pub fn arith_xx(&mut self, dbl: bool, opc: u8, x: u8, y: u8) {
        self.sse(if dbl { 0xF2 } else { 0xF3 }, false, opc, x, Rm::R(xr(y)));
    }

    /// cvtsi2ss/sd xmm, r32 / r64.
    pub fn cvt_int_xr(&mut self, dbl: bool, long: bool, x: u8, r: R) {
        self.sse(if dbl { 0xF2 } else { 0xF3 }, long, 0x2A, x, Rm::R(r));
    }

    /// ucomiss/ucomisd xmm, xmm.
    pub fn ucomi_xx(&mut self, dbl: bool, x: u8, y: u8) {
        self.sse(if dbl { 0x66 } else { 0 }, false, 0x2E, x, Rm::R(xr(y)));
    }

    /// 0F BA group: 4 bt, 5 bts, 6 btr, 7 btc `r, imm8`.
    pub fn bt_ri(&mut self, digit: u8, w: bool, r: R, bit: u8) {
        self.op(false, w, &[0x0F, 0xBA], digit, Rm::R(r), false);
        self.b(bit);
    }

    pub fn ldmxcsr(&mut self, mem: Mem) {
        self.sse(0, false, 0xAE, 2, Rm::M(mem));
    }

    pub fn stmxcsr(&mut self, mem: Mem) {
        self.sse(0, false, 0xAE, 3, Rm::M(mem));
    }

    // ---- forms added for the SH-4 compiler -------------------------------

    /// `op [mem], reg` (32 / 64 bits).
    pub fn alu_mr(&mut self, op: Alu, w: bool, mem: Mem, src: R) {
        self.op(false, w, &[(op as u8) * 8 + 1], src.n(), Rm::M(mem), false);
    }

    /// `op byte [mem], reg8`.
    pub fn alu8_mr(&mut self, op: Alu, mem: Mem, src: R) {
        self.op(false, false, &[(op as u8) * 8], src.n(), Rm::M(mem), true);
    }

    /// `test byte [mem], imm8`.
    pub fn test8_mi(&mut self, mem: Mem, v: u8) {
        self.op(false, false, &[0xF6], 0, Rm::M(mem), false);
        self.b(v);
    }

    /// `mov r32, imm32` that leaves the flags alone (never the xor form).
    pub fn mov_ri32(&mut self, dst: R, v: u32) {
        self.rex(false, 0, &Rm::R(dst), false);
        self.b(0xB8 + (dst.n() & 7));
        self.d(v);
    }

    /// dst(32) = zero-extended low byte of src.
    pub fn movzx8_rr(&mut self, dst: R, src: R) {
        self.op(false, false, &[0x0F, 0xB6], dst.n(), Rm::R(src), true);
    }

    /// `xchg al, ah`.
    pub fn xchg_al_ah(&mut self) {
        self.b(0x86);
        self.b(0xE0);
    }

    /// `cmp dword [base + disp32], imm32` in a fixed 10-byte form (base
    /// rbp or another low register without SIB): the immediate sits at
    /// +6 and can be rewritten in place.
    pub fn cmp_m32_imm32_fixed(&mut self, base: R, disp: i32, v: u32) {
        debug_assert!(base.n() < 8 && base.n() != 4);
        self.b(0x81);
        self.b(0x80 | (7 << 3) | base.n());
        self.d(disp as u32);
        self.d(v);
    }

    /// `lea rax, [r14 + disp32]` in a fixed form; returns the position
    /// of the disp32.
    pub fn lea_rax_r14_disp32(&mut self) -> usize {
        self.b(0x49);
        self.b(0x8D);
        self.b(0x86);
        let at = self.pos();
        self.d(0);
        at
    }

    pub fn patch32(&mut self, at: usize, v: u32) {
        self.buf[at..at + 4].copy_from_slice(&v.to_le_bytes());
    }

    /// An SSE instruction `prefix [REX] 0F opc /r` with a register
    /// operand (prefix 0 = none).
    pub fn sse_xx(&mut self, prefix: u8, opc: u8, x: u8, y: u8) {
        self.sse(prefix, false, opc, x, Rm::R(xr(y)));
    }

    /// The same with a memory operand.
    pub fn sse_xm(&mut self, prefix: u8, opc: u8, x: u8, mem: Mem) {
        self.sse(prefix, false, opc, x, Rm::M(mem));
    }

    /// With a register operand and an immediate byte (pshufd, shufps).
    pub fn sse_xxi(&mut self, prefix: u8, opc: u8, x: u8, y: u8, imm: u8) {
        self.sse(prefix, false, opc, x, Rm::R(xr(y)));
        self.b(imm);
    }

    /// Where things stand, to take back what was emitted after it.
    pub fn mark(&self) -> (usize, usize, usize, usize) {
        (
            self.buf.len(),
            self.labels.len(),
            self.fix.len(),
            self.ext.len(),
        )
    }

    pub fn rewind(&mut self, m: (usize, usize, usize, usize)) {
        self.buf.truncate(m.0);
        self.labels.truncate(m.1);
        self.fix.truncate(m.2);
        self.ext.truncate(m.3);
    }

    /// `jcc rel32` to an absolute address outside the block.
    pub fn jcc_abs(&mut self, cc: Cc, target: u64) {
        self.b(0x0F);
        self.b(0x80 + cc as u8);
        let at = self.pos();
        self.d(0);
        self.ext.push((at, target));
    }

    // ---- forms added for the SH-2 compiler -------------------------------

    /// `lea dst, [rip + label]`.
    pub fn lea_rip(&mut self, dst: R, l: Label) {
        self.b(0x48 | ((dst.n() >> 3) & 1) << 2);
        self.b(0x8D);
        self.b(0x05 | (dst.n() & 7) << 3);
        let at = self.pos();
        self.d(0);
        self.fix.push((at, l));
    }

    /// Raw bytes (data placed in the code).
    pub fn raw(&mut self, v: &[u8]) {
        self.buf.extend_from_slice(v);
    }

    /// A 5-byte no-op that can be patched into a `jmp rel32`.
    pub fn nop5(&mut self) {
        self.raw(&[0x0F, 0x1F, 0x44, 0x00, 0x00]);
    }

    /// `bswap r32`.
    pub fn bswap(&mut self, r: R) {
        if r.n() >= 8 {
            self.b(0x41);
        }
        self.b(0x0F);
        self.b(0xC8 + (r.n() & 7));
    }

    /// Pad with `int3` to a multiple of `n`.
    pub fn align(&mut self, n: usize) {
        while !self.buf.len().is_multiple_of(n) {
            self.b(0xCC);
        }
    }

    // ---- control flow --------------------------------------------------

    pub fn jcc(&mut self, cc: Cc, l: Label) {
        self.b(0x0F);
        self.b(0x80 + cc as u8);
        let at = self.pos();
        self.d(0);
        self.fix.push((at, l));
    }

    pub fn jmp(&mut self, l: Label) {
        self.b(0xE9);
        let at = self.pos();
        self.d(0);
        self.fix.push((at, l));
    }

    /// `jmp rel32` to an absolute address outside the block; returns the
    /// position of the rel32 (for later re-patching).
    pub fn jmp_abs(&mut self, target: u64) -> usize {
        self.b(0xE9);
        let at = self.pos();
        self.d(0);
        self.ext.push((at, target));
        at
    }

    /// `call rel32` to an absolute address outside the block.
    pub fn call_rel(&mut self, target: u64) {
        self.b(0xE8);
        let at = self.pos();
        self.d(0);
        self.ext.push((at, target));
    }

    /// `call r` (indirect, any distance).
    pub fn call_r(&mut self, r: R) {
        self.op(false, false, &[0xFF], 2, Rm::R(r), false);
    }

    pub fn jmp_r(&mut self, r: R) {
        self.op(false, false, &[0xFF], 4, Rm::R(r), false);
    }

    pub fn push(&mut self, r: R) {
        if r.n() >= 8 {
            self.b(0x41);
        }
        self.b(0x50 + (r.n() & 7));
    }

    pub fn pop(&mut self, r: R) {
        if r.n() >= 8 {
            self.b(0x41);
        }
        self.b(0x58 + (r.n() & 7));
    }

    pub fn ret(&mut self) {
        self.b(0xC3);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn enc(f: impl FnOnce(&mut Asm)) -> Vec<u8> {
        let mut a = Asm::new();
        f(&mut a);
        a.finish();
        a.buf
    }

    /// Encodings checked against the opcode tables by hand.
    #[test]
    fn encodings() {
        assert_eq!(enc(|a| a.mov_rr(true, R::Rax, R::Rcx)), [0x48, 0x89, 0xC8]);
        assert_eq!(enc(|a| a.mov_rr(true, R::R12, R::Rsi)), [0x49, 0x89, 0xF4]);
        assert_eq!(
            enc(|a| a.mov_rm(true, R::Rax, m(R::Rbx, 8))),
            [0x48, 0x8B, 0x43, 0x08]
        );
        // rbp/r13 bases need a displacement byte; rsp/r12 need a SIB.
        assert_eq!(
            enc(|a| a.mov_rm(true, R::Rax, m(R::Rbp, 0))),
            [0x48, 0x8B, 0x45, 0x00]
        );
        assert_eq!(
            enc(|a| a.mov_rm(true, R::Rax, m(R::R12, 0))),
            [0x49, 0x8B, 0x04, 0x24]
        );
        assert_eq!(
            enc(|a| a.mov_rm(false, R::Rax, mi(R::R15, R::Rcx, 0))),
            [0x41, 0x8B, 0x04, 0x0F]
        );
        assert_eq!(
            enc(|a| a.mov_mr(true, m(R::Rbx, 0x100), R::R9)),
            [0x4C, 0x89, 0x8B, 0x00, 0x01, 0x00, 0x00]
        );
        assert_eq!(
            enc(|a| a.mov8_mr(mi(R::R15, R::Rcx, 0), R::Rax)),
            [0x41, 0x88, 0x04, 0x0F]
        );
        assert_eq!(enc(|a| a.mov_ri(R::Rax, 0)), [0x31, 0xC0]);
        assert_eq!(enc(|a| a.mov_ri(R::R8, 5)), [0x41, 0xB8, 5, 0, 0, 0]);
        assert_eq!(
            enc(|a| a.mov_ri(R::Rcx, 0xFFFF_FFFF_8000_0000)),
            [0x48, 0xC7, 0xC1, 0x00, 0x00, 0x00, 0x80]
        );
        assert_eq!(enc(|a| a.movsxd(R::Rsi, R::Rax)), [0x48, 0x63, 0xF0]);
        assert_eq!(
            enc(|a| a.alu_ri(Alu::Add, true, R::Rax, 1)),
            [0x48, 0x83, 0xC0, 0x01]
        );
        assert_eq!(
            enc(|a| a.alu_ri(Alu::Sub, false, R::Rcx, 0x8000_0000u32 as i32)),
            [0x81, 0xE9, 0x00, 0x00, 0x00, 0x80]
        );
        assert_eq!(
            enc(|a| a.alu_rr(Alu::Cmp, true, R::R13, R::R14)),
            [0x4D, 0x39, 0xF5]
        );
        assert_eq!(
            enc(|a| a.shift_ri(Sh::Sar, true, R::Rax, 63)),
            [0x48, 0xC1, 0xF8, 63]
        );
        assert_eq!(enc(|a| a.shift_rcl(Sh::Shl, false, R::Rax)), [0xD3, 0xE0]);
        assert_eq!(enc(|a| a.setcc(Cc::S, R::Rsi)), [0x40, 0x0F, 0x98, 0xC6]);
        assert_eq!(enc(|a| a.setcc(Cc::E, R::Rax)), [0x0F, 0x94, 0xC0]);
        assert_eq!(
            enc(|a| a.cmov(Cc::Ne, true, R::Rax, R::Rcx)),
            [0x48, 0x0F, 0x45, 0xC1]
        );
        assert_eq!(enc(|a| a.f7(7, true, R::Rcx)), [0x48, 0xF7, 0xF9]);
        assert_eq!(
            enc(|a| a.imul_rr(true, R::Rax, R::Rcx)),
            [0x48, 0x0F, 0xAF, 0xC1]
        );
        assert_eq!(enc(|a| a.jmp_r(R::Rdx)), [0xFF, 0xE2]);
        assert_eq!(enc(|a| a.push(R::R12)), [0x41, 0x54]);
        assert_eq!(enc(|a| a.pop(R::Rbx)), [0x5B]);
        assert_eq!(
            enc(|a| a.alu8_mi(Alu::Cmp, mi(R::Rbp, R::Rdx, 0x40), 0)),
            [0x80, 0x7C, 0x15, 0x40, 0x00]
        );
        assert_eq!(
            enc(|a| a.lea(false, R::Rax, m(R::Rsi, -4))),
            [0x8D, 0x46, 0xFC]
        );
        assert_eq!(
            enc(|a| a.movzx8_rm(R::Rax, mi(R::R15, R::Rcx, 0))),
            [0x41, 0x0F, 0xB6, 0x04, 0x0F]
        );
        assert_eq!(
            enc(|a| a.cvt_x_int(false, false, true, R::Rax, 0)),
            [0xF3, 0x0F, 0x2C, 0xC0]
        );
        assert_eq!(
            enc(|a| a.cvt_x_int(true, true, false, R::Rax, 0)),
            [0xF2, 0x48, 0x0F, 0x2D, 0xC0]
        );
        assert_eq!(enc(|a| a.ldmxcsr(m(R::Rsp, 0))), [0x0F, 0xAE, 0x14, 0x24]);
        assert_eq!(
            enc(|a| a.movd_xr(false, 1, R::Rax)),
            [0x66, 0x0F, 0x6E, 0xC8]
        );
        assert_eq!(
            enc(|a| a.movd_xr(true, 0, R::R8)),
            [0x66, 0x49, 0x0F, 0x6E, 0xC0]
        );
        assert_eq!(
            enc(|a| a.arith_xx(false, 0x59, 0, 1)),
            [0xF3, 0x0F, 0x59, 0xC1]
        );
        assert_eq!(
            enc(|a| a.arith_xx(true, 0x5A, 0, 0)),
            [0xF2, 0x0F, 0x5A, 0xC0]
        );
        assert_eq!(
            enc(|a| a.cvt_int_xr(false, true, 0, R::Rax)),
            [0xF3, 0x48, 0x0F, 0x2A, 0xC0]
        );
        assert_eq!(enc(|a| a.ucomi_xx(false, 0, 1)), [0x0F, 0x2E, 0xC1]);
        assert_eq!(enc(|a| a.ucomi_xx(true, 0, 1)), [0x66, 0x0F, 0x2E, 0xC1]);
        assert_eq!(
            enc(|a| a.bt_ri(7, true, R::Rax, 63)),
            [0x48, 0x0F, 0xBA, 0xF8, 63]
        );
        assert_eq!(
            enc(|a| a.ldmxcsr(mi(R::R11, R::R9, 0))),
            [0x43, 0x0F, 0xAE, 0x14, 0x0B]
        );
        assert_eq!(
            enc(|a| a.stmxcsr(m(R::Rbp, 0x10))),
            [0x0F, 0xAE, 0x5D, 0x10]
        );
        let l = enc(|a| {
            let l = a.label();
            a.bind(l);
            a.jcc(Cc::Ne, l);
        });
        assert_eq!(l, [0x0F, 0x85, 0xFA, 0xFF, 0xFF, 0xFF]);
        assert_eq!(enc(|a| a.bswap(R::Rcx)), [0x0F, 0xC9]);
        assert_eq!(enc(|a| a.bswap(R::R10)), [0x41, 0x0F, 0xCA]);
        let l = enc(|a| {
            let l = a.label();
            a.lea_rip(R::Rdx, l);
            a.bind(l);
        });
        assert_eq!(l, [0x48, 0x8D, 0x15, 0, 0, 0, 0]);
        let l = enc(|a| {
            let l = a.label();
            a.lea_rip(R::R11, l);
            a.bind(l);
        });
        assert_eq!(l, [0x4C, 0x8D, 0x1D, 0, 0, 0, 0]);
    }
}
