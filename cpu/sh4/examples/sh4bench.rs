//! `sh4bench`: interpreter speed on a loop of typical instructions
//! (loads, ALU, compare, branch) over a flat RAM board.
use aruangen_sh4::{Bus, Sh4};

struct Ram(Vec<u8>);

impl Bus for Ram {
    fn read8(&mut self, a: u32) -> u8 {
        self.0[(a & 0xFFFFFF) as usize]
    }
    fn read16(&mut self, a: u32) -> u16 {
        let i = (a & 0xFFFFFF) as usize;
        u16::from_le_bytes([self.0[i], self.0[i + 1]])
    }
    fn read32(&mut self, a: u32) -> u32 {
        let i = (a & 0xFFFFFF) as usize;
        u32::from_le_bytes(self.0[i..i + 4].try_into().unwrap())
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.0[(a & 0xFFFFFF) as usize] = v;
    }
    fn write16(&mut self, a: u32, v: u16) {
        let i = (a & 0xFFFFFF) as usize;
        self.0[i..i + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn write32(&mut self, a: u32, v: u32) {
        let i = (a & 0xFFFFFF) as usize;
        self.0[i..i + 4].copy_from_slice(&v.to_le_bytes());
    }
}

fn main() {
    let mut ram = Ram(vec![0; 1 << 24]);
    // r1 = 0x8C100000 table pointer; loop: mov.l @r1+,r2; add r2,r3;
    // mov.l r3,@(4,r4); dt r5; bf loop (nop slot via bf/s? plain bf)
    let prog: [u16; 12] = [
        0xD103, // mov.l @(disp,pc),r1  (table address)
        0xE564, // mov #100,r5
        0x6216, // mov.l @r1+,r2
        0x332C, // add r2,r3
        0x1431, // mov.l r3,@(4,r4)
        0x4510, // dt r5
        0x8BFB, // bf -> mov.l @r1+
        0xAFF8, // bra start
        0x0009, // nop
        0x0009, 0x0000, 0x8C10, // table address high half
    ];
    for (i, w) in prog.iter().enumerate() {
        ram.write16(0x1000 + i as u32 * 2, *w);
    }
    let mut cpu = Sh4::new();
    cpu.pc = 0x8C00_1000;
    cpu.r[4] = 0x8C20_0000;
    let t = std::time::Instant::now();
    let mut n = 0u64;
    while t.elapsed().as_secs_f64() < 2.0 {
        let until = cpu.cycles + 10_000_000;
        cpu.run(&mut ram, until);
        n += 1;
    }
    let el = t.elapsed().as_secs_f64();
    println!(
        "{:.1} M clocks/s ({} runs)",
        cpu.cycles as f64 / el / 1e6,
        n
    );
}
