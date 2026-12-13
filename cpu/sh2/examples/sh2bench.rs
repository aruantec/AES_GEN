//! SH-2 speed: the same program on a flat-RAM board through the
//! interpreter, the recompiler and `aruan_sh2` (the reference
//! interpreter), in runs of 48 clocks (the Saturn's CPU turns) and of
//! 100,000 clocks. Prints emulated MIPS.
//!
//! `cargo run --release --example sh2bench [seconds-per-case]`

use aruangen_sh2::{Board, FastRam, Sh7604};
use std::time::Instant;

const BASE: u32 = 0x0600_0000;
const RAM: usize = 1 << 20;

/// 1 MiB of RAM at $6000000 (mirrored to $7FFFFFF), the Saturn's work RAM
/// high waits: 2 per word / long read, a line fill 8, writes free.
struct Flat {
    ram: Vec<u8>,
    wait: u32,
}

impl Flat {
    fn off(a: u32) -> usize {
        a as usize & (RAM - 1)
    }
    fn r(&mut self, a: u32, n: usize) -> u32 {
        let o = Self::off(a);
        let mut v = 0;
        for i in 0..n {
            v = v << 8 | self.ram[(o + i) & (RAM - 1)] as u32;
        }
        v
    }
    fn w(&mut self, a: u32, n: usize, v: u32) {
        let o = Self::off(a);
        for i in 0..n {
            self.ram[(o + i) & (RAM - 1)] = (v >> (8 * (n - 1 - i))) as u8;
        }
    }
}

macro_rules! board_fns {
    () => {
        fn read8(&mut self, a: u32) -> u8 {
            self.r(a, 1) as u8
        }
        fn read16(&mut self, a: u32) -> u16 {
            self.wait += 2;
            self.r(a, 2) as u16
        }
        fn read32(&mut self, a: u32) -> u32 {
            self.wait += 2;
            self.r(a, 4)
        }
        fn write8(&mut self, a: u32, v: u8) {
            self.w(a, 1, v as u32)
        }
        fn write16(&mut self, a: u32, v: u16) {
            self.w(a, 2, v as u32)
        }
        fn write32(&mut self, a: u32, v: u32) {
            self.w(a, 4, v)
        }
        fn read_line(&mut self, a: u32, out: &mut [u32; 4]) {
            for (i, o) in out.iter_mut().enumerate() {
                *o = self.r(a + 4 * i as u32, 4);
            }
            self.wait += 8;
        }
        fn take_wait(&mut self) -> u32 {
            std::mem::take(&mut self.wait)
        }
    };
}

impl Board for Flat {
    board_fns!();
    fn is_plain_memory(&mut self, _a: u32) -> bool {
        true
    }
    fn fast_ram(&mut self) -> Option<FastRam> {
        Some(FastRam {
            ptr: self.ram.as_mut_ptr(),
            area_mask: 0x0600_0000,
            area_val: 0x0600_0000,
            off_mask: RAM as u32 - 1,
            read_wait: [0, 2, 2],
            write_wait: [0, 0, 0],
        })
    }
}

impl aruan_sh2::soc::Board for Flat {
    board_fns!();
}

/// The benchmark program: a word checksum loop, a copy loop, a call
/// with a stack frame, a multiply, a division by DIV1 steps, forever.
fn program() -> Vec<u16> {
    vec![
        // 0x00 outer:
        0x6183, // MOV R8,R1
        0xE220, // MOV #32,R2
        0xE300, // MOV #0,R3
        // 0x06 cks:
        0x6016, // MOV.L @R1+,R0
        0x330C, // ADD R0,R3
        0x2309, // AND R0,R3 -> keeps it moving: AND
        0x330C, // ADD R0,R3
        0x4300, // SHLL R3
        0x4210, // DT R2
        0x8BF8, // BF cks (0x06)
        // 0x14 copy 16 longs
        0x6183, // MOV R8,R1
        0x6493, // MOV R9,R4
        0xE210, // MOV #16,R2
        // 0x1A cpy:
        0x6016, // MOV.L @R1+,R0
        0x2402, // MOV.L R0,@R4
        0x7404, // ADD #4,R4
        0x4210, // DT R2
        0x8BFA, // BF cpy (0x1A)
        // 0x24 call
        0xB00D, // BSR func (0x42)
        0x0009, // NOP
        // 0x28 division: R5 / R6 in 8 steps
        0x6533, // MOV R3,R5
        0xE607, // MOV #7,R6
        0x0019, // DIV0U
        0x3564, // DIV1 R6,R5
        0x3564, 0x3564, 0x3564, 0x3564, 0x3564, 0x3564, 0x3564,
        // 0x3E
        0xAFDF, // BRA outer (0x00)
        0x0009, // NOP
        // 0x42 func:
        0x2F36, // MOV.L R3,@-R15
        0x303C, // ADD R3,R0
        0x0307, // MUL.L R0,R3
        0x001A, // STS MACL,R0
        0x63F6, // MOV.L @R15+,R3
        0x000B, // RTS
        0x0009, // NOP
    ]
}

fn board() -> Flat {
    let mut b = Flat {
        ram: vec![0; RAM],
        wait: 0,
    };
    let code = program();
    for (i, &w) in code.iter().enumerate() {
        b.w(BASE + 0x1000 + 2 * i as u32, 2, w as u32);
    }
    for i in 0..256u32 {
        b.w(BASE + 0x8000 + 4 * i, 4, i.wrapping_mul(0x9E37_79B9));
    }
    b
}

fn setup_regs(r: &mut [u32; 16], pc: &mut u32) {
    r[8] = BASE + 0x8000;
    r[9] = BASE + 0x9000;
    r[15] = BASE + 0xF000;
    *pc = BASE + 0x1000;
}

fn main() {
    let secs: f64 = std::env::args()
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or(1.0);
    // Instructions per clock, counted once by stepping.
    let mut b = board();
    let mut c = Sh7604::new(false);
    c.reset(&mut b);
    setup_regs(&mut c.cpu.r, &mut c.cpu.pc);
    c.cache.write_ccr(1);
    let (mut n, mut clocks) = (0u64, 0u64);
    while clocks < 2_000_000 {
        clocks += c.step(&mut b) as u64;
        n += 1;
    }
    let ipc = n as f64 / clocks as f64;
    println!("program: {ipc:.3} instructions per clock");
    for slice in [48u32, 100_000] {
        for engine in ["aruan-sh2", "interpreter", "recompiler"] {
            let mut b = board();
            let mut used = 0u64;
            let t;
            if engine == "aruan-sh2" {
                let mut c = aruan_sh2::soc::Sh7604::new(false);
                c.reset(&mut b);
                setup_regs(&mut c.cpu.r, &mut c.cpu.pc);
                c.cache.write_ccr(1);
                let s = Instant::now();
                while s.elapsed().as_secs_f64() < secs {
                    for _ in 0..(2_000_000 / slice).max(1) {
                        used += c.run(&mut b, slice) as u64;
                    }
                }
                t = s.elapsed().as_secs_f64();
            } else {
                let mut c = Sh7604::new(false);
                c.reset(&mut b);
                setup_regs(&mut c.cpu.r, &mut c.cpu.pc);
                c.cache.write_ccr(1);
                c.set_jit(engine == "recompiler");
                let s = Instant::now();
                while s.elapsed().as_secs_f64() < secs {
                    for _ in 0..(2_000_000 / slice).max(1) {
                        used += c.run(&mut b, slice) as u64;
                    }
                }
                t = s.elapsed().as_secs_f64();
                if let Some(st) = c.jit_stats().filter(|_| engine == "recompiler") {
                    println!("    {st:?}");
                }
            }
            let mips = used as f64 * ipc / t / 1e6;
            let mhz = used as f64 / t / 1e6;
            println!(
                "runs of {slice:>6} clocks  {engine:<12} {mips:8.1} MIPS  ({mhz:7.1} emulated MHz, {:.2}x a 28.6 MHz SH-2)",
                mhz / 28.636
            );
        }
    }
}
