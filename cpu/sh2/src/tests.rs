//! Tests: the interpreter against `aruan_sh2::soc::Sh7604` (the
//! reference) on random programs, instruction for instruction and clock
//! for clock; the recompiler against the interpreter; the idle-loop
//! skip; the on-chip hooks.

use super::*;
use aruan_snap::Writer;

// ---- a test board ---------------------------------------------------------

/// RAM A at $0000000 (256 KiB, mirrored over 16 MiB: the recompiler's
/// fast RAM), RAM B at $2000000 (64 KiB, plain memory with slower
/// waits), devices at $5000000 (register 0 = the IRL level, 1 = a
/// counter that counts its reads, 2 = the vector `int_ack` answers
/// with, 0 = auto-vector), open bus elsewhere.
#[derive(Clone)]
pub(crate) struct TBoard {
    pub ram_a: Vec<u8>,
    pub ram_b: Vec<u8>,
    pub dev: [u32; 8],
    pub wait: u32,
    pub log: Vec<(u8, u32, u32)>,
    pub acks: u32,
    pub vectored: bool,
    pub fast: bool,
}

pub(crate) const RAM_A: usize = 0x40000;
pub(crate) const RAM_B: usize = 0x10000;

impl TBoard {
    pub fn new() -> TBoard {
        TBoard {
            ram_a: vec![0; RAM_A],
            ram_b: vec![0; RAM_B],
            dev: [0; 8],
            wait: 0,
            log: Vec::new(),
            acks: 0,
            vectored: false,
            fast: true,
        }
    }

    pub fn put16(&mut self, a: u32, v: u16) {
        let o = a as usize & (RAM_A - 1);
        self.ram_a[o..o + 2].copy_from_slice(&v.to_be_bytes());
    }

    pub fn put32(&mut self, a: u32, v: u32) {
        let o = a as usize & (RAM_A - 1);
        self.ram_a[o..o + 4].copy_from_slice(&v.to_be_bytes());
    }

    fn rd(&mut self, a: u32, n: usize) -> u32 {
        let a = a & 0x1FFF_FFFF;
        let (mem, o, w): (&[u8], usize, u32) = match a >> 24 {
            0x00 => (&self.ram_a, a as usize & (RAM_A - 1), [1, 1, 2][n / 2]),
            0x02 => (&self.ram_b, a as usize & (RAM_B - 1), 3),
            0x05 => {
                self.wait += 5;
                let i = (a as usize >> 2) & 7;
                let v = self.dev[i];
                if i == 1 {
                    self.dev[1] = v.wrapping_add(1);
                }
                self.log.push((0x10 | n as u8, a, v));
                let sh = (4 - n - (a as usize & (4 - n))) * 8;
                return (v >> sh) & if n == 4 { !0 } else { (1u32 << (8 * n)) - 1 };
            }
            _ => {
                return if n == 4 {
                    0xFFFF_FFFF
                } else {
                    (1u32 << (8 * n)) - 1
                };
            }
        };
        self.wait += w;
        let mut v = 0u32;
        for i in 0..n {
            v = v << 8 | mem[(o + i) & (mem.len() - 1)] as u32;
        }
        v
    }

    fn wr(&mut self, a: u32, n: usize, v: u32) {
        let a = a & 0x1FFF_FFFF;
        self.log.push((n as u8, a, v));
        let (mem, o) = match a >> 24 {
            0x00 => {
                self.wait += [0, 0, 1][n / 2];
                (&mut self.ram_a, a as usize & (RAM_A - 1))
            }
            0x02 => {
                self.wait += 2;
                (&mut self.ram_b, a as usize & (RAM_B - 1))
            }
            0x05 => {
                self.wait += 5;
                self.dev[(a as usize >> 2) & 7] = v;
                return;
            }
            _ => return,
        };
        let len = mem.len();
        for i in 0..n {
            mem[(o + i) & (len - 1)] = (v >> (8 * (n - 1 - i))) as u8;
        }
    }
}

impl Board for TBoard {
    fn read8(&mut self, a: u32) -> u8 {
        self.rd(a, 1) as u8
    }
    fn read16(&mut self, a: u32) -> u16 {
        self.rd(a, 2) as u16
    }
    fn read32(&mut self, a: u32) -> u32 {
        self.rd(a, 4)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.wr(a, 1, v as u32)
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.wr(a, 2, v as u32)
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.wr(a, 4, v)
    }
    fn take_wait(&mut self) -> u32 {
        std::mem::take(&mut self.wait)
    }
    fn irl(&mut self) -> u8 {
        (self.dev[0] & 15) as u8
    }
    fn int_ack(&mut self, level: u8) -> Option<u8> {
        if !self.vectored {
            return None;
        }
        self.acks += 1;
        self.dev[0] = 0;
        Some((self.dev[2] as u8 & 0x7F).max(64) | level & 1)
    }
    fn dreq(&mut self, ch: usize) -> bool {
        self.dev[3] >> ch & 1 != 0
    }
    fn is_plain_memory(&mut self, a: u32) -> bool {
        matches!(a >> 24, 0x00 | 0x02)
    }
    fn fast_ram(&mut self) -> Option<FastRam> {
        self.fast.then(|| FastRam {
            ptr: self.ram_a.as_mut_ptr(),
            area_mask: 0x1F00_0000,
            area_val: 0,
            off_mask: RAM_A as u32 - 1,
            read_wait: [1, 1, 2],
            write_wait: [0, 0, 1],
        })
    }
}

impl aruan_sh2::soc::Board for TBoard {
    fn read8(&mut self, a: u32) -> u8 {
        self.rd(a, 1) as u8
    }
    fn read16(&mut self, a: u32) -> u16 {
        self.rd(a, 2) as u16
    }
    fn read32(&mut self, a: u32) -> u32 {
        self.rd(a, 4)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.wr(a, 1, v as u32)
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.wr(a, 2, v as u32)
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.wr(a, 4, v)
    }
    fn take_wait(&mut self) -> u32 {
        std::mem::take(&mut self.wait)
    }
    fn irl(&mut self) -> u8 {
        (self.dev[0] & 15) as u8
    }
    fn dreq(&mut self, ch: usize) -> bool {
        self.dev[3] >> ch & 1 != 0
    }
}

// ---- random programs ------------------------------------------------------

pub(crate) struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    pub fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
    pub fn pick<T: Copy>(&mut self, v: &[T]) -> T {
        v[self.below(v.len() as u32) as usize]
    }
    pub fn chance(&mut self, pct: u32) -> bool {
        self.below(100) < pct
    }
}

/// Data registers (r14 counts loops; r8-r13 and r15 are pointers).
const DATA: [u16; 8] = [0, 1, 2, 3, 4, 5, 6, 7];

/// Where a test program lives.
pub(crate) const CODE: u32 = 0x1000;
pub(crate) const VECTORS: u32 = 0x400;
pub(crate) const HANDLERS: u32 = 0x800;

#[derive(Clone, Copy)]
enum Fix {
    /// 8-bit displacement (BT / BF / BT.S / BF.S) to label.
    D8(usize),
    /// 12-bit displacement (BRA / BSR) to label.
    D12(usize),
    /// MOV #imm,Rn with the BRAF / BSRF offset to label; the branch is
    /// the next word.
    Braf(usize),
    /// MOV.L @(disp,PC),Rn of the literal (at word index) for label.
    Lit(usize, usize),
    /// MOV.L @(disp,PC),Rn of a literal already in place (word index).
    LitAt(usize),
}

pub(crate) struct Gen {
    code: Vec<u16>,
    labels: Vec<Option<usize>>,
    fix: Vec<(usize, Fix)>,
    base: u32,
}

impl Gen {
    fn new(base: u32) -> Gen {
        Gen {
            code: Vec::new(),
            labels: Vec::new(),
            fix: Vec::new(),
            base,
        }
    }
    fn label(&mut self) -> usize {
        self.labels.push(None);
        self.labels.len() - 1
    }
    fn bind(&mut self, l: usize) {
        self.labels[l] = Some(self.code.len());
    }
    fn w(&mut self, op: u16) {
        self.code.push(op);
    }
    fn fixed(&mut self, op: u16, f: Fix) {
        self.fix.push((self.code.len(), f));
        self.code.push(op);
    }

    /// Resolve labels; literals go into a pool after the code.
    fn finish(mut self) -> Vec<u16> {
        if !self.code.len().is_multiple_of(2) {
            self.code.push(0x0009);
        }
        for &(at, f) in &self.fix.clone() {
            let addr = |i: usize| i as i64 * 2;
            match f {
                Fix::D8(l) => {
                    let to = addr(self.labels[l].unwrap());
                    let d = (to - (addr(at) + 4)) / 2;
                    assert!((-128..128).contains(&d), "d8 {d}");
                    self.code[at] |= (d as u8) as u16;
                }
                Fix::D12(l) => {
                    let to = addr(self.labels[l].unwrap());
                    let d = (to - (addr(at) + 4)) / 2;
                    assert!((-2048..2048).contains(&d));
                    self.code[at] |= (d as u16) & 0xFFF;
                }
                Fix::Braf(l) => {
                    let to = addr(self.labels[l].unwrap());
                    let d = to - (addr(at + 1) + 4);
                    assert!((-128..128).contains(&d));
                    self.code[at] |= (d as u8) as u16;
                }
                Fix::Lit(_, lit_at) | Fix::LitAt(lit_at) => {
                    if let Fix::Lit(l, _) = f {
                        let target = self.base + self.labels[l].unwrap() as u32 * 2;
                        self.code[lit_at] = (target >> 16) as u16;
                        self.code[lit_at + 1] = target as u16;
                    }
                    let pc4 = ((at as u32 * 2 + 4) & !3) as i64;
                    let d = (lit_at as i64 * 2 - pc4) / 4;
                    assert!((0..256).contains(&d));
                    self.code[at] |= d as u16;
                }
            }
        }
        self.code
    }
}

/// `MOV.L @(disp,PC),Rx` of label's address, the literal placed inline
/// behind a branch over it.
fn lit_load(g: &mut Gen, x: u16, l: usize) {
    let at = g.code.len();
    g.code.push(0xD000 | x << 8);
    let over = g.label();
    g.fixed(0xA000, Fix::D12(over));
    g.w(0x0009);
    // The base is 4-aligned: align the literal's word index to 2.
    if !g.code.len().is_multiple_of(2) {
        g.w(0x0009);
    }
    let lit_at = g.code.len();
    g.w(0);
    g.w(0);
    g.fix.push((at, Fix::Lit(l, lit_at)));
    g.bind(over);
}

/// `MOV.L @(disp,PC),Rx` of `v`, placed like `lit_load`'s.
fn lit_value(g: &mut Gen, x: u16, v: u32) {
    let at = g.code.len();
    g.code.push(0xD000 | x << 8);
    let over = g.label();
    g.fixed(0xA000, Fix::D12(over));
    g.w(0x0009);
    if !g.code.len().is_multiple_of(2) {
        g.w(0x0009);
    }
    let lit_at = g.code.len();
    g.w((v >> 16) as u16);
    g.w(v as u16);
    g.fix.push((at, Fix::LitAt(lit_at)));
    g.bind(over);
}

fn rn(r: &mut Rng) -> u16 {
    r.pick(&DATA)
}

/// One instruction that is safe in a delay slot (no branch, a single
/// word).
fn single(r: &mut Rng, g: &mut Gen) {
    let n = rn(r);
    let m = rn(r);
    let op = match r.below(30) {
        0..=9 => {
            let alu: [u16; 32] = [
                0x6003, 0x300C, 0x300E, 0x300F, 0x3008, 0x300A, 0x300B, 0x2009, 0x200B, 0x200A,
                0x6007, 0x600B, 0x600A, 0x600C, 0x600D, 0x600E, 0x600F, 0x6008, 0x6009, 0x200D,
                0x3000, 0x3002, 0x3003, 0x3006, 0x3007, 0x200C, 0x2008, 0x2007, 0x3004, 0x300D,
                0x3005, 0x0007,
            ];
            r.pick(&alu) | n << 8 | m << 4
        }
        10 => r.pick(&[0x200E, 0x200F]) | n << 8 | m << 4,
        11..=13 => {
            let sh: [u16; 18] = [
                0x4000, 0x4020, 0x4001, 0x4021, 0x4004, 0x4005, 0x4024, 0x4025, 0x4008, 0x4018,
                0x4028, 0x4009, 0x4019, 0x4029, 0x4011, 0x4015, 0x4010, 0x0029,
            ];
            r.pick(&sh) | n << 8
        }
        14 => r.pick(&[0x0008, 0x0018, 0x0009, 0x0019, 0x0028]),
        15 => 0xE000 | n << 8 | r.below(256) as u16,
        16 => 0x7000 | n << 8 | r.below(256) as u16,
        17 => r.pick(&[0x8800, 0xC800, 0xC900, 0xCA00, 0xCB00]) | r.below(256) as u16,
        18 => r.pick(&[0x000A, 0x001A, 0x002A, 0x0002, 0x0012, 0x0022]) | n << 8,
        19 => r.pick(&[0x400A, 0x401A]) | m << 8,
        // Loads and stores through the pointers.
        20 => 0x6002 | n << 8 | r.pick(&[8u16, 9, 15]) << 4,
        21 => 0x2002 | r.pick(&[8u16, 9]) << 8 | m << 4,
        22 => 0x5000 | n << 8 | r.pick(&[8u16, 9, 15]) << 4 | r.below(16) as u16,
        23 => 0x1000 | r.pick(&[8u16, 9]) << 8 | m << 4 | r.below(16) as u16,
        24 => ptr_form(r.pick(&[0x6000, 0x6001, 0x2000, 0x2001]), n, 11),
        25 => {
            r.pick(&[0x8400, 0x8500, 0x8000, 0x8100])
                | r.pick(&[8u16, 9, 11]) << 4
                | r.below(16) as u16
        }
        26 => r.pick(&[0xC000, 0xC100, 0xC200, 0xC400, 0xC500, 0xC600]) | r.below(256) as u16,
        27 => {
            // PC-relative loads (they read the code / the pool) and MOVA.
            match r.below(3) {
                0 => 0x9000 | n << 8 | r.below(64) as u16,
                1 => 0xD000 | n << 8 | r.below(64) as u16,
                _ => 0xC700 | r.below(64) as u16,
            }
        }
        28 => ptr_form(r.pick(&[0x6004, 0x2004, 0x6000, 0x2000]), n, 10),
        _ => match r.below(3) {
            0 => ptr_form(r.pick(&[0x6005, 0x2005]), n, 11),
            1 => ptr_form(r.pick(&[0x6006, 0x2006]), n, r.pick(&[8, 9])),
            // Pops / pushes of a data register.
            _ => ptr_form(r.pick(&[0x6006, 0x2006]), n, 15),
        },
    };
    g.w(op);
}

/// A load (`6nmX`: Rn = data, Rm = pointer) or store (`2nmX`: Rn =
/// pointer, Rm = data).
fn ptr_form(op: u16, data: u16, ptr: u16) -> u16 {
    if op & 0xF000 == 0x6000 {
        op | data << 8 | ptr << 4
    } else {
        op | ptr << 8 | data << 4
    }
}

/// Options for a program.
#[derive(Clone, Copy)]
pub(crate) struct Opts {
    pub items: usize,
    /// Device / on-chip accesses (interrupts, side effects).
    pub io: bool,
    /// Stores into the program's own code.
    pub smc: bool,
    /// Compared with `aruan_sh2` (see `onchip_disp`).
    pub reference: bool,
}

/// An on-chip register displacement. Where ours deliberately differs
/// from `aruan_sh2` (documented in `onchip.rs`: a read of the division
/// unit's $18 / $38 gives DVDNTH), programs compared with the reference
/// stay below $18.
fn onchip_disp(r: &mut Rng, o: Opts) -> u16 {
    if o.reference {
        r.below(6) as u16
    } else {
        r.below(16) as u16
    }
}

/// A random program at `base`: a run of items (single instructions,
/// small sequences, branches, loops, calls, traps), subroutines, a
/// final idle loop and a literal pool.
pub(crate) fn program(r: &mut Rng, base: u32, o: Opts) -> Vec<u16> {
    let mut g = Gen::new(base);
    let end = g.label();
    let mut subs: Vec<usize> = Vec::new();
    // Labels to bind before item i.
    let mut pending: Vec<(usize, usize)> = Vec::new();
    // Items a store rewrites: kept single instructions.
    let mut rewritten: Vec<usize> = Vec::new();
    for i in 0..o.items {
        pending.retain(|&(at, l)| {
            if at == i {
                g.labels[l] = Some(g.code.len());
                false
            } else {
                true
            }
        });
        let fwd = |r: &mut Rng, g: &mut Gen, pending: &mut Vec<(usize, usize)>| {
            let l = g.label();
            pending.push((i + 1 + r.below(4) as usize, l));
            l
        };
        if rewritten.contains(&i) {
            single(r, &mut g);
            continue;
        }
        match r.below(100) {
            0..=44 => single(r, &mut g),
            45..=48 => {
                // @(R0,Rn) forms.
                g.w(0xE000 | (r.below(8) as u16 * 4));
                let n = rn(r);
                let ptr = r.pick(&[8u16, 9]);
                let op = r.pick(&[0x000C, 0x000D, 0x000E, 0x0004, 0x0005, 0x0006]);
                g.w(if op & 0xF >= 0xC {
                    op | n << 8 | ptr << 4
                } else {
                    op | ptr << 8 | n << 4
                });
            }
            49..=50 => {
                // GBR byte logic.
                g.w(0xE000 | r.below(16) as u16);
                g.w(r.pick(&[0xCC00, 0xCD00, 0xCE00, 0xCF00]) | r.below(256) as u16);
            }
            51..=53 => {
                // Push / pop pairs of the system registers.
                let (st, ld) = r.pick(&[
                    (0x4F02u16, 0x4F06u16),
                    (0x4F12, 0x4F16),
                    (0x4F22, 0x4F26),
                    (0x4F13, 0x4F17),
                    (0x4F03, 0x4F07),
                ]);
                if st == 0x4F03 {
                    // SR through the stack: keep the mask.
                    g.w(st);
                    single(r, &mut g);
                    g.w(ld);
                } else {
                    g.w(st);
                    single(r, &mut g);
                    g.w(ld);
                }
            }
            54..=56 => {
                // Conditional branch forward.
                let l = fwd(r, &mut g, &mut pending);
                let op = r.pick(&[0x8900, 0x8B00, 0x8D00, 0x8F00]);
                g.fixed(op, Fix::D8(l));
                if op & 0x0400 != 0 {
                    single(r, &mut g);
                }
            }
            57..=58 => {
                let l = fwd(r, &mut g, &mut pending);
                g.fixed(0xA000, Fix::D12(l));
                single(r, &mut g);
            }
            59..=61 => {
                // A loop: MOV #k,R14; body; DT R14; BF / BF.S.
                g.w(0xEE00 | (1 + r.below(6)) as u16);
                let top = g.label();
                g.bind(top);
                for _ in 0..1 + r.below(4) {
                    single(r, &mut g);
                }
                g.w(0x4E10);
                if r.chance(50) {
                    g.fixed(0x8B00, Fix::D8(top));
                } else {
                    g.fixed(0x8F00, Fix::D8(top));
                    single(r, &mut g);
                }
            }
            62..=64 => {
                // Calls: BSR / BSRF / JSR to a subroutine.
                let s = g.label();
                subs.push(s);
                match r.below(3) {
                    0 => {
                        g.fixed(0xB000, Fix::D12(s));
                        single(r, &mut g);
                    }
                    1 => {
                        lit_load(&mut g, 3, s);
                        g.w(0x430B);
                        single(r, &mut g);
                    }
                    _ => {
                        g.w(0x4F22);
                        g.w(0x4F26);
                        g.fixed(0xB000, Fix::D12(s));
                        single(r, &mut g);
                    }
                }
            }
            65..=66 => {
                let l = fwd(r, &mut g, &mut pending);
                let x = r.pick(&[1u16, 2, 3]);
                g.fixed(0xE000 | x << 8, Fix::Braf(l));
                g.w(r.pick(&[0x0023, 0x0003]) | x << 8);
                single(r, &mut g);
            }
            67..=68 => {
                let l = fwd(r, &mut g, &mut pending);
                lit_load(&mut g, 3, l);
                g.w(0x432B);
                single(r, &mut g);
            }
            69..=70 => g.w(0xC300 | (32 + r.below(8)) as u16),
            71..=73 => {
                // MAC.L / MAC.W.
                if r.chance(50) {
                    g.w(0x000F | r.pick(&[8u16, 9]) << 8 | r.pick(&[8u16, 9]) << 4);
                } else {
                    g.w(0x4BBF);
                }
            }
            74 => g.w(0x4A1B),
            75..=77 if o.io => {
                // Device registers: the IRL level, the counter.
                let n = rn(r);
                if r.chance(50) {
                    g.w(0x5000 | n << 8 | 12 << 4 | r.below(4) as u16);
                } else {
                    g.w(0xE000 | n << 8 | r.pick(&[0u16, 3, 5, 9, 15]));
                    g.w(0x1C00 | n << 4 | r.pick(&[0u16, 0, 2, 1]));
                }
            }
            78..=80 if o.io => {
                // On-chip registers through r13.
                let n = rn(r);
                match r.below(4) {
                    0 => g.w(0x5000 | n << 8 | 13 << 4 | onchip_disp(r, o)),
                    1 => g.w(0x1D00 | n << 4 | onchip_disp(r, o)),
                    2 => g.w(0x6000 | n << 8 | 13 << 4 | r.below(2) as u16),
                    _ => g.w(0x6002 | n << 8 | 13 << 4),
                }
            }
            81 if o.io => {
                // The interrupt mask.
                g.w(0xE300 | r.pick(&[0x00u16, 0x30, 0x70, 0xF0, 0x50]));
                g.w(0x430E);
            }
            82 => g.w(r.pick(&[0xFFFF, 0x0001, 0x4FFE])),
            83 => {
                // A branch in a delay slot (illegal there).
                let l = fwd(r, &mut g, &mut pending);
                g.fixed(0xA000, Fix::D12(l));
                g.w(0x000B);
            }
            84 if o.io => g.w(0x001B),
            85..=87 if o.smc && i + 2 < o.items => {
                // Rewrite a later instruction (through the cache or past
                // it) with another plain one.
                let at = i + 1 + r.below(6.min((o.items - i - 1) as u32)) as usize;
                if !rewritten.contains(&at) {
                    rewritten.push(at);
                }
                let l = g.label();
                pending.push((at, l));
                lit_load(&mut g, 3, l);
                if r.chance(40) {
                    lit_value(&mut g, 1, 0x2000_0000);
                    g.w(0x231A);
                }
                lit_value(
                    &mut g,
                    4,
                    r.pick(&[0x0009u32, 0x7501, 0x6053, 0x3128, 0x4501]),
                );
                g.w(if r.chance(70) { 0x2341 } else { 0x2342 });
            }
            88 if o.io => {
                // CCR through r13 (when it points at $FFFFFE90).
                g.w(0xE000 | r.pick(&[0x00u16, 0x01, 0x11, 0x09, 0x03, 0x05, 0x19]));
                g.w(0x80D2);
            }
            _ => single(r, &mut g),
        }
    }
    for &(_, l) in &pending {
        g.labels[l] = Some(g.code.len());
    }
    // The end: an idle loop.
    g.bind(end);
    g.fixed(0xA000, Fix::D12(end));
    g.w(0x0009);
    for s in subs {
        g.bind(s);
        for _ in 0..1 + r.below(4) {
            single(r, &mut g);
        }
        g.w(0x000B);
        single(r, &mut g);
    }
    g.finish()
}

/// Exception handlers: the generic one returns, the illegal-instruction
/// one steps over the instruction, the trap one counts in r4, the IRL
/// one clears the device's level.
pub(crate) fn install(b: &mut TBoard, region: u32) {
    let h = |i: u32| region | (HANDLERS + i * 0x20);
    let handlers: [&[u16]; 4] = [
        &[0x002B, 0x0009],
        &[0x63F2, 0x7302, 0x2F32, 0x002B, 0x0009],
        &[0x7401, 0x002B, 0x0009],
        &[0xE300, 0x1C30, 0x002B, 0x0009],
    ];
    for (i, code) in handlers.iter().enumerate() {
        for (k, &w) in code.iter().enumerate() {
            b.put16(HANDLERS + i as u32 * 0x20 + k as u32 * 2, w);
        }
    }
    for v in 0..256u32 {
        let k = match v {
            4 | 6 => 1,
            32..=63 => 2,
            64..=79 => 3,
            _ => 0,
        };
        b.put32(VECTORS + v * 4, h(k));
    }
}

/// A machine state to start from.
#[derive(Clone)]
pub(crate) struct Start {
    pub regs: [u32; 16],
    pub sr: u32,
    pub mach: u32,
    pub macl: u32,
    pub pc: u32,
    pub vbr: u32,
    pub gbr: u32,
    pub ccr: u8,
}

pub(crate) fn start(r: &mut Rng, cached_code: bool) -> Start {
    let mut regs = [0u32; 16];
    for v in regs.iter_mut() {
        *v = r.next() ^ r.next() << 16;
    }
    regs[8] = 0x0000_8000 + r.below(64) * 4;
    regs[9] = 0x2000_A000 + r.below(64) * 4;
    regs[10] = r.pick(&[0x0200_0100u32, 0x2200_0300, 0x0000_D000]) + r.below(64);
    regs[11] = 0x0000_C000 + r.below(64) * 2;
    regs[12] = 0x2500_0000;
    regs[13] = r.pick(&[
        0xFFFF_FF00u32,
        0xFFFF_FE10,
        0xFFFF_FE60,
        0xFFFF_FE90,
        0xFFFF_FF80,
    ]);
    regs[15] = 0x0000_F000;
    let region = if cached_code { 0 } else { 0x2000_0000 };
    Start {
        regs,
        sr: r.pick(&[0xF0u32, 0x00, 0x30, 0x3F3, 0x301]),
        mach: r.next(),
        macl: r.next(),
        pc: region | CODE,
        vbr: region | VECTORS,
        gbr: 0x0000_E000,
        ccr: r.pick(&[0x00u8, 0x01, 0x01, 0x01, 0x09, 0x05, 0x03, 0x0F, 0x41, 0x81]),
    }
}

pub(crate) fn setup(seed: u64, o: Opts) -> (TBoard, Start) {
    let mut r = Rng::new(seed);
    let cached = r.chance(70);
    let s = start(&mut r, cached);
    let mut b = TBoard::new();
    for (i, v) in b.ram_a.iter_mut().enumerate() {
        *v = (i as u32 ^ seed as u32).wrapping_mul(2654435761) as u8;
    }
    for (i, v) in b.ram_b.iter_mut().enumerate() {
        *v = (i as u32 * 7 + seed as u32).wrapping_mul(40503) as u8;
    }
    install(&mut b, s.pc & 0xE000_0000);
    let code = program(&mut r, s.pc, o);
    for (k, &w) in code.iter().enumerate() {
        b.put16(CODE + k as u32 * 2, w);
    }
    b.dev[2] = r.pick(&[0u32, 70, 100]);
    (b, s)
}

pub(crate) fn mine(s: &Start, b: &mut TBoard) -> Sh7604 {
    let mut c = Sh7604::new(false);
    c.reset(b);
    c.cpu.r = s.regs;
    c.cpu.sr = s.sr;
    c.cpu.mach = s.mach;
    c.cpu.macl = s.macl;
    c.cpu.pc = s.pc;
    c.cpu.vbr = s.vbr;
    c.cpu.gbr = s.gbr;
    c.cpu.pr = s.pc;
    c.cache.write_ccr(s.ccr);
    b.log.clear();
    c
}

fn reference(s: &Start, b: &mut TBoard) -> aruan_sh2::soc::Sh7604 {
    let mut c = aruan_sh2::soc::Sh7604::new(false);
    c.reset(b);
    c.cpu.r = s.regs;
    c.cpu.sr = s.sr;
    c.cpu.mach = s.mach;
    c.cpu.macl = s.macl;
    c.cpu.pc = s.pc;
    c.cpu.vbr = s.vbr;
    c.cpu.gbr = s.gbr;
    c.cpu.pr = s.pc;
    c.cache.write_ccr(s.ccr);
    b.log.clear();
    c
}

fn save_mine(c: &Sh7604) -> Vec<u8> {
    let mut w = Writer::new();
    c.save(&mut w);
    w.buf
}

fn save_ref(c: &aruan_sh2::soc::Sh7604) -> Vec<u8> {
    let mut w = Writer::new();
    c.save(&mut w);
    w.buf
}

/// Everything compared: the reference's state image is a prefix of
/// ours.
fn same_as_reference(
    a: &Sh7604,
    ba: &TBoard,
    r: &aruan_sh2::soc::Sh7604,
    br: &TBoard,
) -> std::result::Result<(), String> {
    let (sa, sr) = (save_mine(a), save_ref(r));
    if sa[..sr.len()] != sr[..] {
        let at = sa
            .iter()
            .zip(sr.iter())
            .position(|(x, y)| x != y)
            .unwrap_or(sr.len());
        return Err(format!(
            "state differs at byte {at}: pc {:08X}/{:08X} r {:08X?} / {:08X?} sr {:X}/{:X} clock {}/{}",
            a.cpu.pc, r.cpu.pc, a.cpu.r, r.cpu.r, a.cpu.sr, r.cpu.sr, a.clock, r.clock
        ));
    }
    if a.cpu.illegal != r.cpu.illegal || a.cpu.irq_vector != r.cpu.irq_vector {
        return Err("illegal / irq vector differ".into());
    }
    if a.cache.stats != r.cache.stats {
        return Err(format!(
            "cache stats {:?} / {:?}",
            a.cache.stats, r.cache.stats
        ));
    }
    if ba.log != br.log || ba.dev != br.dev || ba.ram_a != br.ram_a || ba.ram_b != br.ram_b {
        return Err(format!(
            "board differs: {} / {} accesses",
            ba.log.len(),
            br.log.len()
        ));
    }
    Ok(())
}

/// The interpreter against the reference, one instruction at a time.
#[test]
fn interpreter_matches_the_reference_step_by_step() {
    // `SH2_REF_SEEDS=<from>-<to>` runs other programs.
    let range = std::env::var("SH2_REF_SEEDS")
        .ok()
        .and_then(|v| {
            v.split_once('-')
                .map(|(a, b)| (a.parse().unwrap_or(0), b.parse().unwrap_or(600)))
        })
        .map_or(0..600u64, |(a, b)| a..b);
    for seed in range {
        let o = Opts {
            items: 60 + (seed as usize % 5) * 30,
            io: seed % 3 != 0,
            smc: seed % 2 == 0,
            reference: true,
        };
        let (b0, s) = setup(seed, o);
        let (mut ba, mut br) = (b0.clone(), b0.clone());
        let mut a = mine(&s, &mut ba);
        let mut r = reference(&s, &mut br);
        for i in 0..1500 {
            let pc = a.cpu.pc;
            let ca = a.step(&mut ba);
            // The reference panics on a misaligned access that runs off
            // the end of its cache data array (ours wraps): such a
            // program ends there.
            let Ok(cr) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| r.step(&mut br)))
            else {
                eprintln!("seed {seed}: the reference panicked at {pc:08X}");
                break;
            };
            if ca != cr {
                panic!("seed {seed} step {i} at {pc:08X}: clocks {ca} / {cr}");
            }
            if (i % 7 == 0 || i > 1490)
                && let Err(e) = same_as_reference(&a, &ba, &r, &br)
            {
                panic!("seed {seed} step {i} at {pc:08X}: {e}");
            }
        }
    }
}

/// `run` against the reference's `run` in batches of odd sizes (the
/// idle-loop skip must not change anything).
#[test]
fn batched_runs_match_the_reference() {
    for seed in 1000..1300u64 {
        let o = Opts {
            items: 80,
            io: seed % 2 == 0,
            smc: seed % 3 == 0,
            reference: true,
        };
        let (b0, s) = setup(seed, o);
        let (mut ba, mut br) = (b0.clone(), b0.clone());
        let mut a = mine(&s, &mut ba);
        a.set_jit(false);
        let mut r = reference(&s, &mut br);
        let mut rng = Rng::new(seed);
        let mut acc = (0u64, 0u64, 0u64);
        for i in 0..200 {
            let budget = rng.pick(&[1u32, 7, 48, 61, 331, 1777]);
            let ua = a.run(&mut ba, budget);
            let ur = r.run(&mut br, budget);
            assert_eq!(ua, ur, "seed {seed} run {i}: used");
            if let Err(e) = same_as_reference(&a, &ba, &r, &br) {
                panic!("seed {seed} run {i}: {e}");
            }
            if a.sleeping() {
                ba.dev[0] = 7;
                br.dev[0] = 7;
            }
        }
        acc.0 += a.idle_skipped;
        acc.1 += a.clock;
        acc.2 += a.cache.stats[0];
        if seed % 50 == 0 {
            eprintln!(
                "seed {seed}: skipped {} of {} clocks, {} hits, writes {}",
                acc.0,
                acc.1,
                acc.2,
                ba.log.len()
            );
        }
    }
}

// ---- the recompiler -------------------------------------------------------

/// Everything two of our chips can differ in (the idle-loop statistics
/// aside: where a loop head is noticed may differ, the result not).
#[cfg(target_arch = "x86_64")]
fn same_chips(a: &Sh7604, ba: &TBoard, r: &Sh7604, br: &TBoard) -> std::result::Result<(), String> {
    let (sa, sr) = (save_mine(a), save_mine(r));
    if sa != sr {
        let at = sa
            .iter()
            .zip(sr.iter())
            .position(|(x, y)| x != y)
            .unwrap_or(0);
        return Err(format!(
            "state differs at byte {at}: pc {:08X}/{:08X} r {:08X?} / {:08X?} sr {:X}/{:X} gbr {:X}/{:X} mac {:X}:{:X}/{:X}:{:X} pr {:X}/{:X} clock {}/{}",
            a.cpu.pc,
            r.cpu.pc,
            a.cpu.r,
            r.cpu.r,
            a.cpu.sr,
            r.cpu.sr,
            a.cpu.gbr,
            r.cpu.gbr,
            a.cpu.mach,
            a.cpu.macl,
            r.cpu.mach,
            r.cpu.macl,
            a.cpu.pr,
            r.cpu.pr,
            a.clock,
            r.clock
        ));
    }
    if a.cpu.illegal != r.cpu.illegal || a.cpu.irq_vector != r.cpu.irq_vector {
        return Err("illegal / irq vector differ".into());
    }
    if a.cache.stats != r.cache.stats {
        return Err(format!(
            "cache stats {:?} / {:?}",
            a.cache.stats, r.cache.stats
        ));
    }
    // Fast RAM accesses do not reach the board's log (its contents are
    // compared below).
    let outside = |l: &[(u8, u32, u32)]| -> Vec<(u8, u32, u32)> {
        l.iter().copied().filter(|e| e.1 >> 24 != 0).collect()
    };
    let (la, lr) = (outside(&ba.log), outside(&br.log));
    if la != lr {
        let at = la
            .iter()
            .zip(lr.iter())
            .position(|(x, y)| x != y)
            .unwrap_or(la.len().min(lr.len()));
        return Err(format!(
            "accesses differ at {at}: {:X?} / {:X?} ({} / {})",
            la.get(at),
            lr.get(at),
            la.len(),
            lr.len()
        ));
    }
    if ba.dev != br.dev || ba.ram_a != br.ram_a || ba.ram_b != br.ram_b || ba.acks != br.acks {
        return Err("board memory differs".into());
    }
    Ok(())
}

/// Run `seed`'s program on the interpreter and the recompiler in slices
/// of `budgets`, comparing everything after each slice.
#[cfg(target_arch = "x86_64")]
fn compare_engines(
    seed: u64,
    o: Opts,
    slices: usize,
    budgets: &[u32],
    fast: bool,
) -> std::result::Result<Sh7604, String> {
    let (mut b0, s) = setup(seed, o);
    b0.fast = fast;
    b0.vectored = seed % 4 == 1;
    let (mut ba, mut br) = (b0.clone(), b0.clone());
    let mut a = mine(&s, &mut ba);
    a.set_jit(true);
    let mut r = mine(&s, &mut br);
    r.set_jit(false);
    let mut rng = Rng::new(seed ^ 0x5555);
    for i in 0..slices {
        let budget = rng.pick(budgets);
        let pc = a.cpu.pc;
        let ua = a.run(&mut ba, budget);
        let ur = r.run(&mut br, budget);
        if ua != ur {
            return Err(format!(
                "seed {seed} run {i} from {pc:08X}: used {ua} / {ur}"
            ));
        }
        same_chips(&a, &ba, &r, &br)
            .map_err(|e| format!("seed {seed} run {i} from {pc:08X} (budget {budget}): {e}"))?;
        if a.sleeping() || rng.chance(3) {
            let l = rng.pick(&[0u32, 3, 7, 12]);
            ba.dev[0] = l;
            br.dev[0] = l;
        }
        if rng.chance(2) {
            // An external request, as a board would make it between runs.
            let (l, v) = (rng.pick(&[0u8, 4, 9, 15]), rng.pick(&[0x41u8, 0x50]));
            a.request_interrupt(l, v);
            r.request_interrupt(l, v);
        }
    }
    Ok(a)
}

#[cfg(target_arch = "x86_64")]
#[test]
fn recompiler_matches_the_interpreter_on_random_programs() {
    let mut stats = jit::JitStats::default();
    // `SH2_SEEDS` runs more (or other) programs: `<count>` or `<from>-<to>`.
    let range = match std::env::var("SH2_SEEDS").ok() {
        Some(v) => match v.split_once('-') {
            Some((a, b)) => a.parse().unwrap_or(0)..b.parse().unwrap_or(3000),
            None => 0..v.parse().unwrap_or(3000),
        },
        None => 0..3000u64,
    };
    for seed in range {
        let o = Opts {
            items: 40 + (seed as usize % 7) * 25,
            io: seed % 3 != 0,
            smc: seed % 2 == 0,
            reference: false,
        };
        let budgets: &[u32] = match seed % 3 {
            0 => &[7, 61, 331, 1777],
            1 => &[48, 48, 96, 1],
            _ => &[13, 500, 4000],
        };
        match compare_engines(seed, o, 120, budgets, seed % 8 != 7) {
            Ok(a) => {
                let s = a.jit_stats().unwrap();
                stats.blocks += s.blocks;
                stats.runs += s.runs;
                stats.links += s.links;
                stats.interpreted += s.interpreted;
                stats.misfetches += s.misfetches;
                stats.stale += s.stale;
                stats.loops += s.loops;
            }
            Err(e) => panic!("{e}"),
        }
    }
    eprintln!("{stats:?}");
    assert!(stats.blocks > 10_000 && stats.links > 1000, "{stats:?}");
}

/// Debugging aid: `SH2_SEED=<n>` replays `compare_engines` for that
/// seed and, at the first difference, steps the interpreter through the
/// failing run from a copy, printing every instruction.
#[cfg(target_arch = "x86_64")]
#[test]
#[ignore]
fn recompiler_divergence_trace() {
    let seed: u64 = std::env::var("SH2_SEED")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let o = Opts {
        items: 40 + (seed as usize % 7) * 25,
        io: !seed.is_multiple_of(3),
        smc: seed.is_multiple_of(2),
        reference: false,
    };
    let budgets: &[u32] = match seed % 3 {
        0 => &[7, 61, 331, 1777],
        1 => &[48, 48, 96, 1],
        _ => &[13, 500, 4000],
    };
    let (mut b0, s) = setup(seed, o);
    b0.fast = seed % 8 != 7;
    b0.vectored = seed % 4 == 1;
    let (mut ba, mut br) = (b0.clone(), b0.clone());
    let mut a = mine(&s, &mut ba);
    a.set_jit(true);
    let mut r = mine(&s, &mut br);
    r.set_jit(false);
    let mut rng = Rng::new(seed ^ 0x5555);
    for i in 0..120 {
        let budget = rng.pick(budgets);
        let (r0, br0) = (r.clone(), br.clone());
        let (a0, ba0) = (a.clone(), ba.clone());
        let ua = a.run(&mut ba, budget);
        let ur = r.run(&mut br, budget);
        if ua != ur || same_chips(&a, &ba, &r, &br).is_err() {
            eprintln!(
                "run {i} budget {budget}: used {ua} / {ur}: {:?}",
                same_chips(&a, &ba, &r, &br)
            );
            // The smallest budget that shows it.
            for b in 1..=budget {
                let (mut x, mut bx) = (a0.clone(), ba0.clone());
                let (mut y, mut by) = (r0.clone(), br0.clone());
                x.set_jit(true);
                y.set_jit(false);
                let ux = x.run(&mut bx, b);
                let uy = y.run(&mut by, b);
                if ux != uy || same_chips(&x, &bx, &y, &by).is_err() {
                    eprintln!(
                        "budget {b}: used {ux} / {uy} pc {:08X} / {:08X}: {:?}",
                        x.cpu.pc,
                        y.cpu.pc,
                        same_chips(&x, &bx, &y, &by)
                    );
                    break;
                }
            }
            let (mut c, mut bb) = (r0, br0);
            c.set_jit(false);
            let mut used = 0;
            while used < budget {
                let pc = c.cpu.pc;
                let op = {
                    let o = (pc & 0x3FFFF) as usize;
                    u16::from_be_bytes([bb.ram_a[o], bb.ram_a[o + 1]])
                };
                let t = c.step(&mut bb);
                used += t;
                eprintln!(
                    "  {pc:08X} {op:04X} +{t} = {used} sr {:03X} r {:08X?} ccr {:02X}",
                    c.cpu.sr, c.cpu.r, c.cache.ccr
                );
            }
            panic!("differ");
        }
        if a.sleeping() || rng.chance(3) {
            let l = rng.pick(&[0u32, 3, 7, 12]);
            ba.dev[0] = l;
            br.dev[0] = l;
        }
        if rng.chance(2) {
            let (l, v) = (rng.pick(&[0u8, 4, 9, 15]), rng.pick(&[0x41u8, 0x50]));
            a.request_interrupt(l, v);
            r.request_interrupt(l, v);
        }
    }
}

// ---- targeted tests ------------------------------------------------------

/// A board, a chip (JIT on or off) with `code` at `pc` (region bits
/// included) and the cache set by `ccr`.
fn small(code: &[u16], pc: u32, ccr: u8, jit: bool) -> (Sh7604, TBoard) {
    let mut b = TBoard::new();
    install(&mut b, pc & 0xE000_0000);
    for (k, &w) in code.iter().enumerate() {
        b.put16((pc & 0x3FFFF) + 2 * k as u32, w);
    }
    let mut c = Sh7604::new(false);
    c.reset(&mut b);
    c.cpu.pc = pc;
    c.cpu.vbr = (pc & 0xE000_0000) | VECTORS;
    c.cpu.r[15] = 0xF000;
    c.cpu.sr = 0xF0;
    c.cache.write_ccr(ccr);
    c.set_jit(jit);
    (c, b)
}

/// Run both engines on the same program in slices; everything must
/// match after each slice. Returns the recompiler's chip and board.
#[cfg(target_arch = "x86_64")]
fn both(code: &[u16], pc: u32, ccr: u8, regs: &[(usize, u32)], slices: &[u32]) -> (Sh7604, TBoard) {
    let (mut a, mut ba) = small(code, pc, ccr, true);
    let (mut r, mut br) = small(code, pc, ccr, false);
    for &(i, v) in regs {
        a.cpu.r[i] = v;
        r.cpu.r[i] = v;
    }
    for (k, &s) in slices.iter().enumerate() {
        let ua = a.run(&mut ba, s);
        let ur = r.run(&mut br, s);
        assert_eq!(ua, ur, "slice {k}: used");
        if let Err(e) = same_chips(&a, &ba, &r, &br) {
            panic!("slice {k}: {e}");
        }
    }
    (a, ba)
}

/// A loop that rewrites one of its own instructions through the cache
/// (the write-through hit updates the cached line): from the second
/// pass on the new word runs. The recompiled block notices at its fetch
/// check and gives the interpreter's result.
#[cfg(target_arch = "x86_64")]
#[test]
fn cached_code_rewritten_through_the_cache_runs_the_new_word() {
    // r1 = address of the ADD below, r2 = the new word (ADD #2,R5).
    let code = [
        0xE40A, // MOV #10,R4
        0x2121, // loop: MOV.W R2,@R1
        0x7501, // ADD #1,R5   <- rewritten to ADD #2,R5
        0x4410, // DT R4
        0x8BFB, // BF loop
        0x0009, // NOP
        0xAFFE, // BRA .
        0x0009,
    ];
    let (a, _) = both(
        &code,
        0x1000,
        0x01,
        &[(1, 0x1004), (2, 0x7502), (5, 0)],
        &[3, 40, 200, 1000],
    );
    // (The first store already lands before the first ADD's fetch.)
    assert_eq!(a.cpu.r[5], 2 * 10);
    assert!(a.jit_stats().unwrap().misfetches > 0);
}

/// The same rewrite through the cache-through alias reaches RAM only:
/// the cached line keeps the old word, and so does the recompiled code.
#[cfg(target_arch = "x86_64")]
#[test]
fn cache_through_store_leaves_cached_code_stale() {
    let code = [
        0xE40A, 0x2121, 0x7501, 0x4410, 0x8BFB, 0x0009, 0xAFFE, 0x0009,
    ];
    let (a, b) = both(
        &code,
        0x1000,
        0x01,
        &[(1, 0x2000_1004), (2, 0x7502), (5, 0)],
        &[3, 40, 200, 1000],
    );
    assert_eq!(a.cpu.r[5], 10);
    assert_eq!(
        u16::from_be_bytes([b.ram_a[0x1004], b.ram_a[0x1005]]),
        0x7502
    );
}

/// Cache-through code that stores into its own block: the block ends
/// after the store and the new word runs on the next pass.
#[cfg(target_arch = "x86_64")]
#[test]
fn uncached_block_sees_its_own_stores() {
    let code = [
        0xE40A, 0x2121, 0x7501, 0x4410, 0x8BFB, 0x0009, 0xAFFE, 0x0009,
    ];
    let (a, _) = both(
        &code,
        0x2000_1000,
        0x01,
        &[(1, 0x2000_1004), (2, 0x7502), (5, 0)],
        &[3, 40, 200, 1000],
    );
    assert_eq!(a.cpu.r[5], 2 * 10);
    // And with the cache off, region 0 code is fetched through the bus.
    let (a, _) = both(
        &code,
        0x1000,
        0x00,
        &[(1, 0x1004), (2, 0x7502), (5, 0)],
        &[3, 40, 200, 1000],
    );
    assert_eq!(a.cpu.r[5], 2 * 10);
}

/// Code the board changes between runs (another CPU, DMA): cache-through
/// blocks compare their words at entry and are compiled again.
#[cfg(target_arch = "x86_64")]
#[test]
fn code_changed_between_runs_is_compiled_again() {
    let code = [0x7501, 0xAFFD, 0x0009]; // loop: ADD #1,R5 ; BRA loop ; NOP
    let (mut a, mut ba) = small(&code, 0x2000_1000, 0, true);
    let (mut r, mut br) = small(&code, 0x2000_1000, 0, false);
    for i in 0..6 {
        let (ua, ur) = (a.run(&mut ba, 100), r.run(&mut br, 100));
        assert_eq!(ua, ur);
        same_chips(&a, &ba, &r, &br).unwrap();
        let w = if i % 2 == 0 { 0x7502 } else { 0x7501 };
        ba.put16(0x1000, w);
        br.put16(0x1000, w);
    }
    assert!(a.jit_stats().unwrap().stale > 0);
}

/// Regression: a CCR write in the middle of a block (cache on -> cache
/// on + no instruction replacement) must end it — the rest of the block
/// was compiled for the old fetch mode and lost the fetch waits.
#[cfg(target_arch = "x86_64")]
#[test]
fn ccr_written_mid_block_changes_the_fetch_mode() {
    let code = [
        0xE003, // MOV #3,R0 (CE | ID)
        0x80D2, // MOV.B R0,@(2,R13)  -> CCR
        0x7501, // ADD #1,R5
        0x7501, 0x7501, 0x7501, 0x7501, 0x7501, //
        0xAFFE, 0x0009,
    ];
    for budget in [5u32, 9, 26, 40] {
        both(&code, 0x1000, 0x01, &[(13, 0xFFFF_FE90)], &[budget, 100]);
    }
}

/// A polling loop on plain memory is skipped to the end of the budget
/// with exactly the result of running it; a loop reading a device is
/// run.
#[test]
fn idle_loop_is_skipped_with_the_same_result() {
    // loop: MOV.L @R1,R0 ; TST R0,R0 ; BT loop ; NOP...
    let code = [0x6012, 0x2008, 0x89FC, 0x0009, 0xAFFE, 0x0009];
    for jit in [false, true] {
        if jit && !cfg!(target_arch = "x86_64") {
            continue;
        }
        for (ptr, plain) in [
            (0x2000_8000u32, true),
            (0x0000_8000, true),
            (0x2500_0040, false),
        ] {
            let (mut a, mut ba) = small(&code, 0x1000, 0x01, jit);
            let (mut r, mut br) = small(&code, 0x1000, 0x01, false);
            r.skip_idle = false;
            a.cpu.r[1] = ptr;
            r.cpu.r[1] = ptr;
            ba.put32(0x8000, 0);
            br.put32(0x8000, 0);
            for k in 0..20 {
                let budget = [48u32, 1000, 7, 333][k % 4];
                assert_eq!(a.run(&mut ba, budget), r.run(&mut br, budget));
                #[cfg(target_arch = "x86_64")]
                same_chips(&a, &ba, &r, &br).unwrap();
                assert_eq!(save_mine(&a), save_mine(&r));
            }
            assert_eq!(a.idle_skipped > 0, plain, "jit {jit} ptr {ptr:08X}");
            assert_eq!(a.cache.stats, r.cache.stats);
        }
    }
}

/// An IRL interrupt in external vector mode: the board's vector, its
/// acknowledge called once, the mask raised to the level.
#[test]
fn irl_with_external_vector_is_acknowledged_once() {
    for jit in [false, true] {
        let (mut c, mut b) = small(&[0x7501, 0xAFFD, 0x0009], 0x1000, 0x01, jit);
        c.cpu.sr = 0x30;
        b.vectored = true;
        b.dev[2] = 0x47;
        b.put32(VECTORS + 0x47 * 4, HANDLERS + 0x100);
        b.put16(HANDLERS + 0x100, 0xAFFE);
        b.put16(HANDLERS + 0x102, 0x0009);
        c.run(&mut b, 100);
        assert_eq!(b.acks, 0);
        b.dev[0] = 5;
        c.run(&mut b, 100);
        assert_eq!(b.acks, 1);
        assert_eq!(c.cpu.pc & 0xFFFF, (HANDLERS + 0x100));
        assert_eq!((c.cpu.sr >> 4) & 15, 5);
        assert_eq!(b.dev[0], 0);
    }
}

/// A directly requested interrupt waits for the mask, is taken with its
/// vector and reported once.
#[test]
fn requested_interrupt_is_taken_and_reported() {
    for jit in [false, true] {
        let (mut c, mut b) = small(&[0x7501, 0xAFFD, 0x0009], 0x1000, 0x01, jit);
        b.put32(VECTORS + 0x43 * 4, HANDLERS + 0x100);
        b.put16(HANDLERS + 0x100, 0xAFFE);
        b.put16(HANDLERS + 0x102, 0x0009);
        c.cpu.sr = 0xF0;
        c.request_interrupt(6, 0x43);
        c.run(&mut b, 100);
        assert_eq!(c.take_accepted(), None);
        assert_eq!(c.requested_interrupt(), Some((6, 0x43)));
        c.cpu.sr = 0x50;
        c.run(&mut b, 100);
        assert_eq!(c.take_accepted(), Some((6, 0x43)));
        assert_eq!(c.take_accepted(), None);
        assert_eq!(c.requested_interrupt(), None);
        assert_eq!(c.cpu.pc & 0xFFFF, (HANDLERS + 0x100));
        assert_eq!((c.cpu.sr >> 4) & 15, 6);
        // The return frame: PC then SR on the stack.
        let sp = c.cpu.r[15] as usize & (RAM_A - 1);
        assert_eq!(
            u32::from_be_bytes(b.ram_a[sp + 4..sp + 8].try_into().unwrap()) & 0xF0,
            0x50
        );
    }
}

/// FRT input capture: ICR = FRC, ICF set, and with TIER.ICIE the
/// interrupt at the IPRB level with VCRC's input-capture vector.
#[test]
fn input_capture_interrupts_through_the_frt_vectors() {
    let (mut c, mut b) = small(&[0x7501, 0xAFFD, 0x0009], 0x1000, 0x01, false);
    c.set_frt_vectors(0x6465, 0x6600);
    // FRC counting (clock / 8), ICIE, IPRB FRT level 9.
    c.io.frt.tcr = 0;
    c.io.frt.tier = 0x81;
    c.io.iprb = 0x0900;
    c.cpu.sr = 0x00;
    c.idle(800, &mut b);
    let frc = c.io.frc();
    assert_eq!(frc, 100);
    assert_eq!(c.onchip_irq_level(), 0);
    c.input_capture();
    assert_eq!(c.io.frt.icr, 100);
    assert_eq!(c.io.frt.ftcsr & 0x80, 0x80);
    assert_eq!(c.onchip_irq_level(), 9);
    b.put32(VECTORS + 0x64 * 4, HANDLERS + 0x100);
    b.put16(HANDLERS + 0x100, 0xAFFE);
    b.put16(HANDLERS + 0x102, 0x0009);
    c.step(&mut b);
    assert_eq!(c.cpu.pc & 0xFFFF, (HANDLERS + 0x100));
    assert_eq!(c.cpu.irq_vector, Some(0x64));
}

/// A state saved mid-run continues identically on a fresh chip (the
/// recompiler builds its code again).
#[cfg(target_arch = "x86_64")]
#[test]
fn savestate_round_trip_continues_identically() {
    for seed in [3u64, 17, 40, 77] {
        let (b0, s) = setup(
            seed,
            Opts {
                items: 150,
                io: true,
                smc: true,
                reference: false,
            },
        );
        let mut ba = b0.clone();
        let mut a = mine(&s, &mut ba);
        a.request_interrupt(3, 0x50);
        for _ in 0..30 {
            a.run(&mut ba, 61);
        }
        let mut w = Writer::new();
        a.save(&mut w);
        let mut c = Sh7604::new(false);
        c.load(&mut aruan_snap::Reader::new(&w.buf)).unwrap();
        // (Debug only, not in the state.)
        c.cpu.illegal = a.cpu.illegal;
        c.cache.stats = a.cache.stats;
        let mut bc = ba.clone();
        for _ in 0..60 {
            assert_eq!(a.run(&mut ba, 97), c.run(&mut bc, 97));
            same_chips(&a, &ba, &c, &bc).unwrap();
        }
    }
}

/// Long loops (busy, not idle) end up jumping to themselves; long runs
/// of compiled code match the interpreter.
#[cfg(target_arch = "x86_64")]
#[test]
fn recompiler_matches_the_interpreter_on_long_loops() {
    // r4 = 3000 passes of a loop summing / copying through both aliases.
    let code = [
        0x6112, // loop: MOV.L @R1,R1? (r1 = [r1]) -- reads
        0x3218, // SUB R1,R2
        0x2922, // MOV.L R2,@R9
        0x7904, // ADD #4,R9
        0x6893, // MOV R9,R8
        0x4410, // DT R4
        0x8BF8, // BF loop
        0x0009, //
        0xAFFE, 0x0009,
    ];
    let (a, _) = both(
        &code,
        0x1000,
        0x01,
        &[(1, 0x0000_8000), (4, 3000), (9, 0x2000_9000)],
        &[48, 48, 1000, 7, 100_000, 100_000],
    );
    assert!(a.jit_stats().unwrap().links > 0);
}

// ---- the division unit (SH7604 hardware manual, section 10) --------------

fn divu_chip() -> (Sh7604, TBoard) {
    small(&[0x0009, 0xAFFE, 0x0009], 0x1000, 0, false)
}

fn dw(c: &mut Sh7604, b: &mut TBoard, a: u32, v: u32) {
    c.rt.used = 0;
    c.wr32(b, a, v);
    c.rt.extra = 0;
}

fn dr(c: &mut Sh7604, b: &mut TBoard, a: u32) -> u32 {
    c.rt.used = 0;
    let v = c.rd32(b, a);
    c.rt.extra = 0;
    v
}

/// Table 10.1: DVSR $FFFFFF00, DVDNT $04, DVCR $08, VCRDIV $0C, DVDNTH
/// $10, DVDNTL $14. 10.2.2 / 10.3.2: a write to DVDNT also sets DVDNTL,
/// sign-extends into DVDNTH and starts the 32 / 32 division; the
/// remainder goes to DVDNTH, the quotient to DVDNT (= DVDNTL).
#[test]
fn divu_32_by_32_starts_on_dvdnt() {
    let (mut c, mut b) = divu_chip();
    dw(&mut c, &mut b, 0xFFFF_FF00, 7);
    dw(&mut c, &mut b, 0xFFFF_FF04, (-100i32) as u32);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF04) as i32, -14);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14) as i32, -14);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF10) as i32, -2);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF08), 0);
}

/// 10.3.1: DVDNTH first, the write to DVDNTL starts the 64 / 32
/// division; writing DVDNTH alone starts nothing.
#[test]
fn divu_64_by_32_starts_on_dvdntl() {
    let (mut c, mut b) = divu_chip();
    dw(&mut c, &mut b, 0xFFFF_FF00, 0x10000);
    dw(&mut c, &mut b, 0xFFFF_FF10, 0x0000_1234);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF10), 0x1234, "no division yet");
    dw(&mut c, &mut b, 0xFFFF_FF14, 0x5678_9ABC);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14), 0x1234_5678);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF10), 0x9ABC);
}

/// 10.1.1 / 10.4.1: an operation takes 39 cycles, 6 on overflow; an
/// access to the unit meanwhile is extended until it ends.
#[test]
fn divu_access_waits_for_the_operation() {
    let (mut c, mut b) = divu_chip();
    dw(&mut c, &mut b, 0xFFFF_FF00, 3);
    dw(&mut c, &mut b, 0xFFFF_FF04, 30);
    c.rt.used = 0;
    c.rd32(&mut b, 0xFFFF_FF14);
    assert_eq!(c.rt.extra, 39);
    c.rt.extra = 0;
    dw(&mut c, &mut b, 0xFFFF_FF00, 0);
    c.clock += 100;
    dw(&mut c, &mut b, 0xFFFF_FF04, 30);
    c.rt.used = 0;
    c.rd32(&mut b, 0xFFFF_FF14);
    assert_eq!(c.rt.extra, 6);
}

/// 10.3.3 / table 10.2: overflow (zero divisor, quotient outside 32
/// bits, two negatives giving the largest quotient with a remainder)
/// sets OVF (never cleared by the unit); with OVFIE = 0 DVDNTL holds
/// H'7FFFFFFF / H'80000000 by the quotient's sign and there is no
/// interrupt; with OVFIE = 1 DVDNTL keeps the partial result and OVFI is
/// requested at IPRA's DIVU level with VCRDIV's vector.
#[test]
fn divu_overflow_saturates_or_interrupts() {
    let (mut c, mut b) = divu_chip();
    c.io.ipra = 0xA000;
    dw(&mut c, &mut b, 0xFFFF_FF0C, 0x55);
    // Zero divisor, positive dividend: maximum.
    dw(&mut c, &mut b, 0xFFFF_FF00, 0);
    dw(&mut c, &mut b, 0xFFFF_FF04, 5);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14), 0x7FFF_FFFF);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF08), 1);
    assert_eq!(c.onchip_irq_level(), 0);
    // Too large a quotient, negative: minimum; OVF stays set.
    dw(&mut c, &mut b, 0xFFFF_FF00, 2);
    dw(&mut c, &mut b, 0xFFFF_FF10, (-0x4000_0000i32) as u32);
    dw(&mut c, &mut b, 0xFFFF_FF14, 0);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14), 0x8000_0000);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF08), 1);
    // Two negatives, quotient H'7FFFFFFF with a remainder: overflow.
    dw(&mut c, &mut b, 0xFFFF_FF08, 0);
    dw(&mut c, &mut b, 0xFFFF_FF00, (-2i32) as u32);
    let n = -(0x7FFF_FFFFi64 * 2) - 1;
    dw(&mut c, &mut b, 0xFFFF_FF10, (n >> 32) as u32);
    dw(&mut c, &mut b, 0xFFFF_FF14, n as u32);
    c.clock += 100;
    assert_eq!(
        dr(&mut c, &mut b, 0xFFFF_FF08),
        1,
        "negative / negative with a remainder"
    );
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14), 0x7FFF_FFFF);
    // The same without a remainder is not an overflow.
    dw(&mut c, &mut b, 0xFFFF_FF08, 0);
    let n = -(0x7FFF_FFFFi64 * 2);
    dw(&mut c, &mut b, 0xFFFF_FF10, (n >> 32) as u32);
    dw(&mut c, &mut b, 0xFFFF_FF14, n as u32);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF08), 0);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14), 0x7FFF_FFFF);
    // OVFIE: the interrupt, the partial result kept.
    dw(&mut c, &mut b, 0xFFFF_FF08, 2);
    dw(&mut c, &mut b, 0xFFFF_FF00, 0);
    dw(&mut c, &mut b, 0xFFFF_FF04, 5);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF08), 3);
    assert_ne!(dr(&mut c, &mut b, 0xFFFF_FF14), 0x7FFF_FFFF);
    assert_eq!(c.onchip_irq_level(), 0xA);
    assert_eq!(c.io.irq, (0xA, 0x55));
    // Clearing OVF ends the request.
    dw(&mut c, &mut b, 0xFFFF_FF08, 2);
    assert_eq!(c.onchip_irq_level(), 0);
}

/// Reads of $18 / $1C give DVDNTH / DVDNTL (table 10.1 lists $18-$3F as
/// reserved; measured game behaviour: Sonic R prints its numbers by
/// dividing by 10 through DVDNT and reading the quotient at $1C, the
/// digit at $18). Regression: the digits read back as quotients. Writes
/// there do nothing.
#[test]
fn divu_remainder_and_quotient_read_at_18_and_1c() {
    let (mut c, mut b) = divu_chip();
    dw(&mut c, &mut b, 0xFFFF_FF00, 10);
    dw(&mut c, &mut b, 0xFFFF_FF04, 1234);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF1C), 123);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF18), 4);
    dw(&mut c, &mut b, 0xFFFF_FF18, 77);
    dw(&mut c, &mut b, 0xFFFF_FF1C, 99);
    c.clock += 100;
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF10), 4);
    assert_eq!(dr(&mut c, &mut b, 0xFFFF_FF14), 123);
    // The program: digits of 1234, lowest first, into r4..r7 (r7 =
    // $FFFFFF00): MOV #10,R0 ; MOV.L R0,@(0,R7) ; MOV.L R1,@(4,R7) ; NOP ;
    // MOV.L @(28,R7),R2 ; MOV.L @(24,R7),R3 ; MOV.L R2,@(4,R7) ; ...
    let code = [
        0xE00A, 0x1700, 0x1711, 0x0009, 0x5277, 0x5476, 0x1721, 0x0009, 0x5277, 0x5576, 0x1721,
        0x0009, 0x5277, 0x5676, 0x1721, 0x0009, 0x5277, 0x5376, 0xAFFE, 0x0009,
    ];
    for jit in [false, true] {
        let (mut c, mut b) = small(&code, 0x1000, 0x01, jit);
        c.cpu.r[7] = 0xFFFF_FF00;
        c.cpu.r[1] = 1234;
        c.run(&mut b, 1000);
        assert_eq!(
            [c.cpu.r[4], c.cpu.r[5], c.cpu.r[6], c.cpu.r[3]],
            [4, 3, 2, 1],
            "jit {jit}"
        );
    }
}

/// Regression: a block that ends (48 instructions) with a BT/S / BF/S not
/// taken continues at the delay slot's word; the compiled block went on
/// after it and skipped that instruction (Sonic 3D Blast: BF/S at
/// $0604B1B6, `MOV #88,R1` skipped, the game crashed into data later).
#[test]
fn block_ending_in_a_delayed_branch_not_taken_runs_the_slot_word() {
    for n in [46usize, 47, 48] {
        let mut code = vec![0x7501u16; n]; // ADD #1,R5
        code.push(0x8F04); // BF/S +4 (T = 1: not taken)
        code.push(0xE158); // MOV #88,R1
        code.push(0x7601); // ADD #1,R6
        code.extend([0xAFFE, 0x0009]);
        for jit in [false, true] {
            let (mut c, mut b) = small(&code, 0x1000, 0x01, jit);
            c.cpu.sr |= 1;
            c.run(&mut b, 2000);
            assert_eq!(
                (c.cpu.r[1], c.cpu.r[5], c.cpu.r[6]),
                (88, n as u32, 1),
                "n {n} jit {jit}"
            );
        }
    }
}
