//! `mdtrace <rom> <frames> <count>`: run `frames` frames, then print the
//! next `count` 68000 instructions (pc, opcode word, sr, d0-d1, a0, the
//! VDP line) — for chasing hangs.
use aruan_m68k::Bus as _;
use aruangen::md::MegaDrive;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut md = MegaDrive::load(a[1].as_ref()).unwrap_or_else(|e| panic!("{e}"));
    let frames: u64 = a[2].parse().unwrap();
    let count: usize = a[3].parse().unwrap();
    for _ in 0..frames {
        md.run_frame();
    }
    let mut seen = std::collections::HashMap::new();
    for i in 0..count {
        let pc = md.cpu.pc;
        let op = md.bus.fetch16(pc & 0xFF_FFFF);
        *seen.entry(pc).or_insert(0) += 1;
        if count <= 5000 {
            println!(
                "{i:6} {pc:06X} {op:04X} sr {:04X} d0 {:08X} d1 {:08X} a0 {:08X} line {} irq {}",
                md.cpu.sr,
                md.cpu.d[0],
                md.cpu.d[1],
                md.cpu.a[0],
                md.bus.vdp.line,
                md.bus.vdp.irq_level()
            );
        }
        md.step_instruction();
    }
    let mut v: Vec<_> = seen.into_iter().collect();
    v.sort_by_key(|e| std::cmp::Reverse(e.1));
    for (pc, n) in v.iter().take(20) {
        println!("hot {pc:06X} x{n}");
    }
}
