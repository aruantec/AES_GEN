//! Small programs run on a flat RAM board.

use crate::{Bus, Sh4};

struct Ram(Vec<u8>);

impl Bus for Ram {
    fn read8(&mut self, a: u32) -> u8 {
        self.0[(a & 0xFFFF) as usize]
    }
    fn read16(&mut self, a: u32) -> u16 {
        let i = (a & 0xFFFF) as usize;
        u16::from_le_bytes([self.0[i], self.0[i + 1]])
    }
    fn read32(&mut self, a: u32) -> u32 {
        let i = (a & 0xFFFF) as usize;
        u32::from_le_bytes(self.0[i..i + 4].try_into().unwrap())
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.0[(a & 0xFFFF) as usize] = v;
    }
    fn write16(&mut self, a: u32, v: u16) {
        let i = (a & 0xFFFF) as usize;
        self.0[i..i + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn write32(&mut self, a: u32, v: u32) {
        let i = (a & 0xFFFF) as usize;
        self.0[i..i + 4].copy_from_slice(&v.to_le_bytes());
    }
}

fn board(prog: &[u16]) -> (Sh4, Ram) {
    let mut ram = Ram(vec![0; 0x10000]);
    for (i, w) in prog.iter().enumerate() {
        ram.write16(0x1000 + i as u32 * 2, *w);
    }
    let mut cpu = Sh4::new();
    cpu.pc = 0x8C00_1000;
    (cpu, ram)
}

#[test]
fn loop_counts_down() {
    // mov #5,r0 ; loop: dt r0 ; bf loop ; nop ; sleep
    let (mut cpu, mut ram) = board(&[0xE005, 0x4010, 0x8BFD, 0x0009, 0x001B]);
    for _ in 0..20 {
        cpu.step(&mut ram);
    }
    assert_eq!(cpu.r[0], 0);
    assert!(cpu.sleeping);
}

#[test]
fn timer_underflow_interrupts() {
    // The TMU0 interrupt arrives at VBR + 0x600 with INTEVT 0x400.
    let (mut cpu, mut ram) = board(&[0x0009, 0xAFFE, 0x0009]);
    ram.write16(0x2600, 0xAFFE);
    ram.write16(0x2602, 0x0009);
    cpu.vbr = 0x8C00_2000;
    cpu.set_sr(0x4000_0000); // privileged, IMASK 0, unblocked
    cpu.write32(&mut ram, 0xFFD0_0004, 0x8000); // IPRA: TMU0 priority 8
    cpu.write32(&mut ram, 0xFFD8_0008, 99); // TCOR0
    cpu.write32(&mut ram, 0xFFD8_000C, 99); // TCNT0
    cpu.write16(&mut ram, 0xFFD8_0010, 0x20); // TCR0: UNIE, Pclk/4
    cpu.write8(&mut ram, 0xFFD8_0004, 1); // start
    cpu.run(&mut ram, 100 * 16 + 50);
    assert_eq!(cpu.oc.intevt, 0x400);
    assert!(
        cpu.pc >= 0x8C00_2600 && cpu.pc < 0x8C00_2610,
        "pc {:08X} expevt {:X} {:?}",
        cpu.pc,
        cpu.oc.expevt,
        cpu.illegal
    );
}

#[test]
fn store_queue_flushes_to_qacr_area() {
    let (mut cpu, mut ram) = board(&[]);
    cpu.write32(&mut ram, 0xFF00_0038, 0x0C); // QACR0: area 3
    for i in 0..8 {
        cpu.write32(&mut ram, 0xE000_0000 + i * 4, 0x1111_1111 * (i + 1));
    }
    cpu.pref(&mut ram, 0xE000_2000);
    // Area 3 maps to 0x0C002000; the test RAM keeps the low 16 bits.
    assert_eq!(ram.read32(0x2000), 0x1111_1111);
    assert_eq!(ram.read32(0x201C), 0x8888_8888);
}

#[test]
fn operand_cache_ram() {
    let (mut cpu, mut ram) = board(&[]);
    cpu.write32(&mut ram, 0xFF00_001C, 0x20); // CCR.ORA
    cpu.write32(&mut ram, 0x7C00_1000, 0xDEAD_BEEF);
    assert_eq!(cpu.read32(&mut ram, 0x7C00_1000), 0xDEAD_BEEF);
    assert_eq!(ram.read32(0x1000), 0, "nothing reaches the bus");
}

#[test]
fn savestate_round_trip() {
    let (mut cpu, mut ram) = board(&[0xE005, 0x4010, 0x8BFD, 0x0009, 0x001B]);
    cpu.step(&mut ram);
    cpu.fr[3] = 0x4040_0000;
    let mut w = aruan_snap::Writer::new();
    cpu.save(&mut w);
    let mut other = Sh4::new();
    other.load(&mut aruan_snap::Reader::new(&w.buf)).unwrap();
    assert_eq!(other.r, cpu.r);
    assert_eq!(other.pc, cpu.pc);
    assert_eq!(other.fr[3], 0x4040_0000);
}

#[test]
fn idle_polling_loop_is_skipped_until_the_timer() {
    // loop: mov.l @r8,r0 ; tst r0,r0 ; bt loop ; nop - waits for a word
    // that only the timer interrupt sets. The wait is skipped to the
    // timer's underflow, and the interrupt still arrives then.
    let (mut cpu, mut ram) = board(&[0x6082, 0x2008, 0x89FC, 0x0009, 0xAFFE, 0x0009]);
    // Handler at VBR + 0x600: mov #1,r2 ; mov.l r2,@r8 ; bra . ; nop
    ram.write16(0x2600, 0xE201);
    ram.write16(0x2602, 0x2822);
    ram.write16(0x2604, 0xAFFE);
    ram.write16(0x2606, 0x0009);
    cpu.vbr = 0x8C00_2000;
    cpu.r[8] = 0x8C00_3000;
    cpu.set_sr(0x4000_0000);
    cpu.write32(&mut ram, 0xFFD0_0004, 0x8000);
    cpu.write32(&mut ram, 0xFFD8_0008, 9999);
    cpu.write32(&mut ram, 0xFFD8_000C, 9999);
    cpu.write16(&mut ram, 0xFFD8_0010, 0x20);
    cpu.write8(&mut ram, 0xFFD8_0004, 1);
    cpu.run(&mut ram, 10_000 * 16 + 2_000);
    assert!(cpu.idle_skipped > 100_000, "skipped {}", cpu.idle_skipped);
    assert_eq!(ram.read32(0x3000), 1, "the handler ran");
    assert_eq!(cpu.oc.intevt, 0x400);
}

/// A RAM board that versions its 1 KiB pages (for the recompiler).
#[derive(Clone)]
struct VRam {
    mem: Vec<u8>,
    ver: Vec<u32>,
}

impl VRam {
    fn new() -> VRam {
        VRam {
            mem: vec![0; 0x10008],
            ver: vec![0; 64],
        }
    }
    fn bump(&mut self, a: u32, n: usize) {
        let i = (a & 0xFFFF) as usize;
        for p in (i >> 10)..=((i + n - 1) >> 10) {
            self.ver[p & 63] = self.ver[p & 63].wrapping_add(1);
        }
    }
}

impl Bus for VRam {
    fn read8(&mut self, a: u32) -> u8 {
        self.mem[(a & 0xFFFF) as usize]
    }
    fn read16(&mut self, a: u32) -> u16 {
        let i = (a & 0xFFFF) as usize;
        u16::from_le_bytes([self.mem[i], self.mem[i + 1]])
    }
    fn read32(&mut self, a: u32) -> u32 {
        let i = (a & 0xFFFF) as usize;
        u32::from_le_bytes(self.mem[i..i + 4].try_into().unwrap())
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.bump(a, 1);
        self.mem[(a & 0xFFFF) as usize] = v;
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.bump(a, 2);
        let i = (a & 0xFFFF) as usize;
        self.mem[i..i + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.bump(a, 4);
        let i = (a & 0xFFFF) as usize;
        self.mem[i..i + 4].copy_from_slice(&v.to_le_bytes());
    }
    // Main memory for the recompiler: 2 MiB at 0x0C000000, the 64 KiB
    // mirrored through it (so code can sit megabytes apart).
    fn code_version(&self, a: u32) -> Option<u32> {
        (a >> 21 == 0x0C00_0000 >> 21).then(|| self.ver[((a & 0xFFFF) >> 10) as usize])
    }
    fn jit_ram(&mut self) -> Option<crate::JitRam> {
        Some(crate::JitRam {
            base: self.mem.as_mut_ptr(),
            ver: self.ver.as_mut_ptr(),
            area_mask: 0x1FE0_0000,
            area_val: 0x0C00_0000,
            off_mask: 0xFFFF,
        })
    }
}

/// Run `prog` at 0x8C001000 on both engines for `clocks` in slices of
/// `slice`, comparing the whole state after every slice.
#[cfg(target_arch = "x86_64")]
fn both_engines(
    prog: &[u16],
    clocks: u64,
    slice: u64,
    setup: &dyn Fn(&mut Sh4, &mut VRam),
) -> crate::jit::JitStats {
    let mut ram = VRam::new();
    for (i, w) in prog.iter().enumerate() {
        let a = 0x1000 + i * 2;
        ram.mem[a..a + 2].copy_from_slice(&w.to_le_bytes());
    }
    let mut a = Sh4::new();
    a.pc = 0x8C00_1000;
    setup(&mut a, &mut ram);
    let mut ram_b = ram.clone();
    let mut b = a.clone();
    assert!(b.set_jit(true), "no executable memory");
    let mut t = 0;
    let mut before = a.pc;
    while t < clocks {
        t += slice;
        a.run(&mut ram, t);
        b.run(&mut ram_b, t);
        let st = |c: &Sh4| {
            (
                c.r, c.sr, c.mach, c.macl, c.pr, c.pc, c.gbr, c.cycles, c.sleeping, c.fr,
                (c.xf, c.fpul, c.fpscr, c.spc, c.ssr),
            )
        };
        if st(&a) != st(&b) || ram.mem != ram_b.mem {
            if slice > 1 {
                // Find the instruction: again, one clock at a time.
                both_engines(prog, clocks, 1, &setup);
            }
            let i = (before & 0xFFFF) as usize;
            let ops: Vec<String> = (0..4)
                .map(|k| format!("{:04X}", u16::from_le_bytes([ram.mem[i + 2 * k], ram.mem[i + 2 * k + 1]])))
                .collect();
            assert_eq!(st(&a), st(&b), "state after {t} clocks; was at {before:08X}: {ops:?}");
            panic!("memory after {t} clocks; was at {before:08X}: {ops:?}");
        }
        before = a.pc;
    }
    b.jit_stats().unwrap()
}

#[cfg(target_arch = "x86_64")]
#[test]
fn recompiler_runs_a_loop_like_the_interpreter() {
    // The sh4bench loop: PC-relative load, post-increment load, add,
    // displacement store, dt, bf, bra.
    // r1 = table, r5 = 100; loop: mov.l @r1+,r2; add r2,r3;
    // mov.l r3,@(4,r4); dt r5; bf loop; then mov.l @(disp,pc),r1
    // reloads the table address and bra starts over.
    let prog = [
        0xE564, 0x6216, 0x332C, 0x1431, 0x4510, 0x8BFB, 0xD101, 0xAFF8, 0x0009, 0x0009, 0x8000,
        0x8C00,
    ];
    let st = both_engines(&prog, 200_000, 997, &|c, _| {
        c.r[1] = 0x8C00_8000;
        c.r[4] = 0x8C00_C000;
    });
    assert!(st.runs > 0 && st.links > 0 && st.native > 0, "{st:?}");
}

/// A small deterministic generator (xorshift).
#[cfg(target_arch = "x86_64")]
struct Rng(u64);

#[cfg(target_arch = "x86_64")]
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    fn pick(&mut self, n: u32) -> u32 {
        self.next() % n
    }
}

/// A random instruction from the forms the recompiler emits inline and
/// a few it hands to the interpreter. r0-r7 / FR0-FR15 are data;
/// r8-r11 point into RAM (only the addressing forms change them, by
/// small steps); branches stay inside the program.
#[cfg(target_arch = "x86_64")]
fn random_op(g: &mut Rng, i: usize, len: usize) -> u16 {
    let d = || 0u16;
    let _ = d;
    let n = g.pick(8) as u16;
    let m = g.pick(8) as u16;
    let p = 8 + g.pick(4) as u16;
    let f = g.pick(16) as u16;
    let f2 = g.pick(16) as u16;
    let imm = g.pick(256) as u16;
    let back = |g: &mut Rng| -> u16 {
        // A displacement to somewhere in the program.
        let to = g.pick(len as u32) as i32;
        let disp = (to - (i as i32 + 2)).clamp(-128, 127);
        (disp as i8 as u8) as u16
    };
    match g.pick(72) {
        0 => 0x6003 | n << 8 | m << 4,           // mov rm,rn
        1 => 0xE000 | n << 8 | imm,              // mov #imm
        2 => 0x300C | n << 8 | m << 4,           // add
        3 => 0x3008 | n << 8 | m << 4,           // sub
        4 => 0x7000 | n << 8 | imm,              // add #imm
        5 => 0x2009 | n << 8 | m << 4 | g.pick(3) as u16, // and/xor/or
        6 => 0x3000 | n << 8 | m << 4 | [0, 2, 3, 6, 7][g.pick(5) as usize], // cmp
        7 => 0x2008 | n << 8 | m << 4,           // tst
        8 => 0x4000 | n << 8 | [0x00, 0x01, 0x04, 0x05, 0x20, 0x21, 0x10, 0x11, 0x15][g.pick(9) as usize],
        9 => 0x4008 | n << 8 | [0x00, 0x01, 0x10, 0x11, 0x20, 0x21][g.pick(6) as usize],
        10 => 0x6007 | n << 8 | m << 4 | [0, 2, 4, 5, 6, 7, 8][g.pick(7) as usize], // not swap neg ext
        11 => 0xC800 | imm | [0, 0x100, 0x200, 0x300][g.pick(4) as usize], // tst/and/xor/or #imm
        12 => 0x8800 | imm,                      // cmp/eq #imm
        13 => 0x6000 | n << 8 | p << 4 | g.pick(3) as u16, // mov.x @rp,rn
        14 => 0x2000 | p << 8 | m << 4 | g.pick(3) as u16, // mov.x rm,@rp
        15 => 0x6006 | n << 8 | p << 4,          // mov.l @rp+,rn
        16 => 0x2006 | p << 8 | m << 4,          // mov.l rm,@-rp
        17 => 0x5000 | n << 8 | p << 4 | g.pick(16) as u16, // mov.l @(d,rp),rn
        18 => 0x1000 | p << 8 | m << 4 | g.pick(16) as u16, // mov.l rm,@(d,rp)
        19 => 0x000C | n << 8 | p << 4,          // mov.b @(r0,rp),rn
        20 => 0x8400 | p << 4 | g.pick(16) as u16, // mov.b @(d,rp),r0
        21 => 0x8000 | p << 4 | g.pick(16) as u16, // mov.b r0,@(d,rp)
        22 => 0xC400 | g.pick(64) as u16 | (g.pick(3) as u16) << 8, // mov.x @(d,gbr),r0
        23 => 0xC000 | g.pick(64) as u16 | (g.pick(3) as u16) << 8, // mov.x r0,@(d,gbr)
        24 => [0x0008, 0x0018, 0x0009, 0x0019][g.pick(4) as usize],
        25 => 0x0029 | n << 8,                   // movt
        26 => 0x000A | n << 8 | (g.pick(3) as u16) << 4, // sts mach/macl/pr
        27 => 0x400A | n << 8 | (g.pick(3) as u16) << 4, // lds
        28 => 0x0007 | n << 8 | m << 4,          // mul.l
        29 => 0xF000 | f << 8 | f2 << 4 | g.pick(6) as u16, // fadd..fcmp/gt
        30 => 0xF00C | f << 8 | f2 << 4,         // fmov
        31 => 0xF00E | f << 8 | f2 << 4,         // fmac
        32 => 0xF00D | f << 8 | [0, 1, 2, 4, 5, 6, 8, 9, 3][g.pick(9) as usize] << 4,
        33 => 0xF008 | f << 8 | p << 4 | [0, 1][g.pick(2) as usize], // fmov.s @rp(+),frn
        34 => 0xF00A | p << 8 | f2 << 4 | [0, 1][g.pick(2) as usize], // fmov.s frm,@rp / @-rp
        35 => 0x8900 | back(g) | [0, 0x200, 0x400, 0x600][g.pick(4) as usize], // bt/bf(/s)
        36 => 0x400C | n << 8 | m << 4 | g.pick(2) as u16, // shad/shld (interpreter)
        37 => 0x300E | n << 8 | m << 4,          // addc (interpreter)
        38 => 0xC700 | imm,                      // mova
        39 if g.pick(2) == 0 => {
            // bra / bsr within the program
            let to = g.pick(len as u32) as i32;
            let disp = (to - (i as i32 + 2)) as u16 & 0xFFF;
            [0xA000, 0xB000][g.pick(2) as usize] | disp
        }
        40 => 0x300A | n << 8 | m << 4 | [0, 1, 4, 5][g.pick(4) as usize], // subc subv addc addv
        41 => 0x600A | n << 8 | m << 4,          // negc
        42 => 0x4024 | n << 8 | g.pick(2) as u16, // rotcl / rotcr
        43 => 0x200D | n << 8 | m << 4 | g.pick(3) as u16, // xtrct mulu muls
        44 => 0x3005 | n << 8 | m << 4 | [0, 8][g.pick(2) as usize], // dmulu / dmuls
        45 => 0x6008 | n << 8 | m << 4,          // swap.b
        46 => 0x3004 | n << 8 | m << 4,          // div1 (interpreter)
        47 => 0x2007 | n << 8 | m << 4,          // div0s (interpreter)
        48 => 0x4022 | p << 8,                   // sts.l pr,@-rp
        49 => 0x4002 | p << 8 | (g.pick(2) as u16) << 4, // sts.l mach/macl,@-rp
        50 => 0x4006 | p << 8 | (g.pick(2) as u16) << 4, // lds.l @rp+,mach/macl
        51 => 0x0002 | n << 8 | (g.pick(2) as u16) << 4, // stc sr/gbr,rn
        52 => 0x005A | n << 8 | (g.pick(2) as u16) << 4, // sts fpul/fpscr
        53 => 0x405A | n << 8,                   // lds rm,fpul
        54 => 0x00C3 | p << 8,                   // movca.l r0,@rp
        55 => 0x0083 | [8, 9, 15][g.pick(3) as usize] << 8, // pref @rp / @r15 (store queue)
        56 => 0x1F00 | m << 4 | g.pick(8) as u16, // mov.l rm,@(d,r15): store queue
        57 => 0x50F0 | n << 8 | g.pick(8) as u16, // mov.l @(d,r15),rn: store queue
        58 => 0xF00D | f << 8 | [7, 0xA, 0xB, 0xE][g.pick(4) as usize] << 4, // fsrra fcnv fipr
        59 => 0xF0FD | [1, 5, 9, 13, 0, 2][g.pick(6) as usize] << 8, // ftrv / fsca
        60 if g.pick(4) == 0 => 0xF3FD,          // fschg
        61 => 0x0004 | p << 8 | m << 4 | g.pick(3) as u16, // mov.x rm,@(r0,rp)
        62 => 0x000C | n << 8 | p << 4 | g.pick(3) as u16, // mov.x @(r0,rp),rn
        63 => 0x9000 | n << 8 | g.pick(8) as u16, // mov.w @(d,pc)
        64 => 0x8500 | p << 4 | g.pick(8) as u16, // mov.w @(d,rp),r0
        65 => 0x8100 | p << 4 | g.pick(8) as u16, // mov.w r0,@(d,rp)
        66 => 0x6004 | n << 8 | p << 4 | g.pick(3) as u16, // mov.x @rp+,rn
        67 => 0x2004 | p << 8 | m << 4 | g.pick(3) as u16, // mov.x rm,@-rp
        68 => 0xF006 | f << 8 | p << 4 | g.pick(2) as u16, // fmov @(r0,rp),frn / frm,@(r0,rp)
        69 if g.pick(3) == 0 => [0x4D2B, 0x4E0B, 0x0723, 0x0703][g.pick(4) as usize], // jmp jsr braf bsrf (r7)
        70 if g.pick(4) == 0 => 0x000B,          // rts
        71 if g.pick(4) == 0 => 0x4D26,          // lds.l @r13+,pr ... a code address
        _ => 0xD000 | n << 8 | g.pick(8) as u16, // mov.l @(d,pc)
    }
}

#[cfg(target_arch = "x86_64")]
#[test]
fn recompiler_matches_the_interpreter_on_random_programs() {
    let mut total = crate::jit::JitStats::default();
    for seed in 1..=400u64 {
        let mut g = Rng(seed * 0x9E37_79B9_7F4A_7C15);
        let len = 200;
        let mut prog: Vec<u16> = (0..len).map(|i| random_op(&mut g, i, len)).collect();
        // A delay slot after a delayed branch must not be a branch.
        for i in 0..len - 1 {
            let d = crate::jit::is_delayed_jump(prog[i]) || matches!(prog[i] >> 8, 0x8D | 0x8F);
            if d && crate::jit::is_branch(prog[i + 1]) {
                prog[i + 1] = 0x0009;
            }
        }
        // End: back to the start.
        let back = (-(len as i32 + 2)).max(-2048) as u16 & 0xFFF;
        prog.push(0xA000 | back);
        prog.push(0x0009);
        let seed_regs = g.next();
        let st = both_engines(&prog, 20_000, [61, 1777, 7, 331][seed as usize % 4], &|c, ram| {
            let mut h = Rng(seed_regs as u64 | 1);
            for i in 0..8 {
                c.r[i] = h.next();
            }
            c.r[0] &= 0xFC;
            for i in 8..12 {
                c.r[i] = 0x8C00_8000 + (i as u32 - 8) * 0x400;
            }
            c.gbr = 0x8C00_A000;
            // Code addresses for the register jumps (r13: jmp, and
            // lds.l reads return addresses through it; r14: jsr), the
            // store queues behind r15. braf / bsrf go by r7, anywhere.
            c.r[13] = 0x8C00_1000 + 2 * h.pick(190);
            c.r[14] = 0x8C00_1000 + 2 * h.pick(190);
            c.pr = 0x8C00_1000 + 2 * h.pick(190);
            c.r[15] = 0xE000_0020;
            for i in 0..16 {
                c.fr[i] = match h.pick(4) {
                    0 => (h.next() as f32 / 65536.0).to_bits(),
                    1 => ((h.next() % 200) as f32 - 100.0).to_bits(),
                    2 => h.next(),
                    _ => 0x3F80_0000,
                };
            }
            c.fpul = h.next();
            // Every third program runs with 64-bit moves, every third
            // with double precision (the interpreter's paths).
            match seed % 3 {
                1 => c.set_fpscr(crate::FPSCR_SZ),
                2 => c.set_fpscr(crate::FPSCR_PR),
                _ => {}
            }
            for k in (0x8000..0xB000).step_by(4) {
                let v = h.next();
                ram.mem[k..k + 4].copy_from_slice(&v.to_le_bytes());
            }
            // Jumps that leave the program land on rts / nop pairs.
            for k in (0..0x1000).chain(0x1194..0x8000).chain(0xB000..0x10000).step_by(4) {
                ram.mem[k..k + 4].copy_from_slice(&[0x0B, 0x00, 0x09, 0x00]);
            }
            // Exceptions (address errors from odd pointers) return past
            // the instruction: stc spc,r12; add #2,r12; ldc r12,spc; rte;
            // nop.
            c.vbr = 0x8C00_C000;
            for (k, w) in [0x0C42u16, 0x7C02, 0x4C4E, 0x002B, 0x0009].iter().enumerate() {
                ram.mem[0xC100 + 2 * k..0xC102 + 2 * k].copy_from_slice(&w.to_le_bytes());
            }
        });
        total.runs += st.runs;
        total.blocks += st.blocks;
        total.native += st.native;
        total.fallback += st.fallback;
        total.links += st.links;
    }
    // The programs really ran through compiled code, mostly inline.
    eprintln!("{total:?}");
    assert!(
        total.runs > 10_000 && total.native > total.fallback && total.links > 100,
        "{total:?}"
    );
}

/// A board that asks for attention (and a stop) from the start.
#[cfg(target_arch = "x86_64")]
struct Needy(VRam, bool);

#[cfg(target_arch = "x86_64")]
impl Bus for Needy {
    fn read8(&mut self, a: u32) -> u8 {
        self.0.read8(a)
    }
    fn read16(&mut self, a: u32) -> u16 {
        self.0.read16(a)
    }
    fn read32(&mut self, a: u32) -> u32 {
        self.0.read32(a)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.0.write8(a, v)
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.0.write16(a, v)
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.0.write32(a, v)
    }
    fn code_version(&self, a: u32) -> Option<u32> {
        self.0.code_version(a)
    }
    fn jit_ram(&mut self) -> Option<crate::JitRam> {
        self.0.jit_ram()
    }
    fn attention(&self) -> bool {
        self.1
    }
    fn acknowledge(&mut self) -> (u8, bool) {
        self.1 = false;
        (15, true)
    }
}

#[cfg(target_arch = "x86_64")]
#[test]
fn recompiler_stops_after_one_instruction_when_the_board_waits() {
    // The board set its attention flag between runs (a line event): the
    // interpreter stops after one instruction, and so must compiled code
    // (it ran the whole block, a Resident Evil 3 trace drifted).
    let prog = [0x7001u16, 0x7001, 0x7001, 0x7001, 0xAFFA, 0x0009];
    for jit in [false, true] {
        let mut ram = VRam::new();
        for (i, w) in prog.iter().enumerate() {
            ram.mem[0x1000 + 2 * i..0x1002 + 2 * i].copy_from_slice(&w.to_le_bytes());
        }
        let mut cpu = Sh4::new();
        cpu.pc = 0x8C00_1000;
        cpu.set_jit(jit);
        // Compile the block first (a run without attention).
        let mut b = Needy(ram, false);
        cpu.run(&mut b, 1);
        let r0 = cpu.r[0];
        b.1 = true;
        cpu.run(&mut b, 1000);
        assert_eq!(cpu.r[0], r0 + 1, "jit {jit}");
        assert!(cpu.stopped);
    }
}

#[cfg(target_arch = "x86_64")]
#[test]
fn recompiled_timer_reads_see_the_interpreters_clock() {
    // TMU0 counts down at Pck/4; the loop stores each TCNT0 it reads.
    // A load's own clock must count after the access, as in the
    // interpreter (it was added before: every read came one clock late
    // and a Resident Evil 3 trace drifted).
    // sts.l macl,@-r8 (TSTR = 1, through the interpreter: the start
    // time is the same on both engines); loop: mov.l @r9,r1;
    // mov.l r1,@r10; add #4,r10; bra loop; nop
    let prog = [0x4812u16, 0x6192, 0x2A12, 0x7A04, 0xAFFB, 0x0009];
    let st = both_engines(&prog, 20_000, 13, &|c, _| {
        c.macl = 1;
        c.r[8] = 0xFFD8_0008;
        c.r[9] = 0xFFD8_000C;
        c.r[10] = 0x8C00_4000;
    });
    assert!(st.native > 0);
}

#[cfg(target_arch = "x86_64")]
#[test]
fn recompiler_follows_code_the_program_rewrites() {
    // A loop that keeps rewriting an instruction of the block it runs in
    // (the immediate of the add at 8C001008, with what r3 counts), then
    // one in another block that is already chained to (8C001100, called
    // every pass): compiled blocks must notice both, wherever they are
    // entered from.
    //   8C001000  mov.w @(disp,pc),r4   ; 0xE100 = "mov #0,r1"
    //   8C001002  add #1,r3
    //   8C001004  extu.b r3,r2 ; or r4,r2      ; "mov #r3,r1"
    //   8C001008  mov.w r2... (stored to 8C00100C and 8C001100)
    //   8C00100C  mov #0,r1            <- rewritten
    //   8C00100E  add r1,r5
    //   8C001010  bsr 8C001100 ; nop
    //   8C001014  bra 8C001002 ; nop
    //   8C001100  mov #0,r1            <- rewritten ; add r1,r6 ; rts ; nop
    let mut prog = vec![0x0009u16; 0x90];
    let head = [
        0x9408u16, // mov.w @(0x14,pc),r4 -> 8C001014... patched below
        0x7301,    // add #1,r3
        0x623C,    // extu.b r3,r2
        0x224B,    // or r4,r2
        0x2821,    // mov.w r2,@r8
        0x2921,    // mov.w r2,@r9
        0xE100,    // mov #0,r1 (8C00100C)
        0x351C,    // add r1,r5
        0xB076,    // bsr 8C001100
        0x0009,
        0xAFF4,    // bra 8C001002
        0x0009,
        0xE100,    // the constant for r4 (8C001018)
    ];
    prog[..head.len()].copy_from_slice(&head);
    // mov.w @(disp,pc): pc + 4 + disp * 2 = 8C001018 -> disp = 0x0A.
    prog[0] = 0x940A;
    let sub = [0xE100u16, 0x361C, 0x000B, 0x0009];
    prog[0x80..0x84].copy_from_slice(&sub);
    for slice in [1u64, 13, 997] {
        let st = both_engines(&prog, 30_000, slice, &|c, _| {
            c.r[8] = 0x8C00_100C;
            c.r[9] = 0x8C00_1100;
        });
        if slice == 997 {
            assert!(st.changed > 0 && st.links > 0, "{st:?}");
        }
    }
}

#[cfg(target_arch = "x86_64")]
#[test]
fn blocks_far_apart_do_not_evict_each_other() {
    // Three subroutines 512 KiB apart, called in turn through registers
    // (the dispatcher's table, not chained jumps). With a table indexed
    // by the low address bits alone they shared a slot and each call
    // compiled its target again: Capcom vs. SNK Pro (2 MiB of code)
    // compiled 1.4 million blocks in 30 seconds and ran at half speed.
    // The high address bits are hashed into the index now, and a bucket
    // holds two blocks.
    //   8C001000  mov.l @(disp,pc),r1 / r2 / r4     (8C001024 / 28 / 2C)
    //   8C001006  jsr @r1 ; nop ; jsr @r2 ; nop ; jsr @r4 ; nop
    //   8C001012  bra 8C001006 ; nop
    //   8C001100  rts ; add #1,r3   (the same bytes at 8C081100, 8C101100)
    let mut prog = vec![0x0009u16; 0x90];
    let head = [
        0xD108u16, 0xD209, 0xD409, 0x410B, 0x0009, 0x420B, 0x0009, 0x440B, 0x0009, 0xAFF8,
        0x0009,
    ];
    prog[..head.len()].copy_from_slice(&head);
    for (k, v) in [(18usize, 0x8C00_1100u32), (20, 0x8C08_1100), (22, 0x8C10_1100)] {
        prog[k] = v as u16;
        prog[k + 1] = (v >> 16) as u16;
    }
    prog[0x80] = 0x000B;
    prog[0x81] = 0x7301;
    let st = both_engines(&prog, 200_000, 1777, &|_, _| {});
    assert!(st.blocks < 40, "{st:?}");
}

/// Main memory (area 3, any of its mirrors and cache areas) is reached
/// through the operand cache: a load or store costs only its own clock.
/// Other areas keep one bus clock per access. At one bus clock for main
/// memory too, Dead or Alive 2's attract story could not finish a frame
/// inside a video frame and played its training scene at half speed.
#[test]
fn main_memory_accesses_cost_no_bus_clock() {
    // mov.l @r1,r0 ; mov.l r0,@r1 ; mov.l @r2,r3 ; mov.l r3,@r2 ;
    // fmov.s @r1,fr0 ; mov.l @r4,r5
    let (mut cpu, mut ram) = board(&[0x6012, 0x2102, 0x6322, 0x2232, 0xF018, 0x6542]);
    cpu.r[1] = 0x8C00_2000; // P1 main memory
    cpu.r[2] = 0xA070_2000; // sound registers (area 0)
    cpu.r[4] = 0xAC00_2000; // main memory through P2
    let clocks: Vec<u64> = (0..6)
        .map(|_| {
            // `step` returns the instruction's clock; bus clocks go to
            // the counter.
            let c = cpu.cycles;
            let own = cpu.step(&mut ram) as u64;
            own + cpu.cycles - c
        })
        .collect();
    assert_eq!(clocks, [1, 1, 2, 2, 1, 1]);
}

/// FDIV / FSQRT issue in one clock; only an instruction that needs the
/// result waits for the divider (`fpu::divide_clocks`). Dead or Alive 2
/// schedules its reciprocals 18 instructions ahead of their use; charged
/// the whole latency at the divide, its frames ran past the video frame
/// and the game dropped to 30 frames a second.
#[test]
fn a_divide_costs_only_the_wait_of_the_instruction_that_needs_it() {
    // fdiv fr1,fr2 ; then `gap` nops ; fadd fr2,fr3
    let cost = |gap: usize, sqrt: bool| {
        let mut prog = vec![if sqrt { 0xF26D } else { 0xF213 }];
        prog.extend(std::iter::repeat_n(0x0009, gap));
        prog.push(0xF320);
        let (mut cpu, mut ram) = board(&prog);
        cpu.flat = true;
        cpu.fr[1] = 2f32.to_bits();
        cpu.fr[2] = 3f32.to_bits();
        cpu.step(&mut ram)
    };
    assert_eq!(cost(0, false), 10, "used at once: the whole latency");
    assert_eq!(cost(4, false), 6);
    assert_eq!(cost(9, false), 1);
    assert_eq!(cost(30, false), 1);
    assert_eq!(cost(0, true), 9);
    assert_eq!(cost(3, true), 6);
    // An independent FPU instruction issues at once; another divide
    // waits for the divider.
    let indep = |op: u16| {
        let (mut cpu, mut ram) = board(&[0xF213, op, 0xF320]);
        cpu.flat = true;
        cpu.step(&mut ram)
    };
    assert_eq!(indep(0xF450), 9, "fadd fr5,fr4 then the use");
    assert_eq!(indep(0xF453), 10, "fdiv fr5,fr4 waits for the divider");
    // A jump ends the look ahead: the code after its slot counts as a use.
    let (mut cpu, mut ram) = board(&[0xF213, 0x0009, 0xA010, 0x0009]);
    cpu.flat = true;
    assert_eq!(cpu.step(&mut ram), 7);
}
