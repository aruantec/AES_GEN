//! `marstrace <rom> <frames> <count> [stop_pc]`: run `frames` frames of a
//! 32X game, then trace the 68000 instruction by instruction (pc, opcode
//! word, sr, d0-d1, a0-a1, the line). With `stop_pc` (hex), the last
//! `count` instructions before the 68000 first reaches it are printed
//! instead (within 600 frames). `BIOS=<dir>` boots with Sega's ROMs.
use std::collections::VecDeque;

use aruan_m68k::Bus as _;
use aruangen::mars::{Bios32x, Mars};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let bios = std::env::var("BIOS")
        .ok()
        .map(|d| Bios32x::from_dir(d.as_ref()).unwrap());
    let mut m = Mars::load_with_bios(a[1].as_ref(), bios).unwrap_or_else(|e| panic!("{e}"));
    let frames: u64 = a[2].parse().unwrap();
    let count: usize = a[3].parse().unwrap();
    let stop = a.get(4).map(|s| u32::from_str_radix(s, 16).unwrap());
    for _ in 0..frames {
        m.run_frame();
    }
    let md = &mut m.md;
    let mut ring: VecDeque<String> = VecDeque::new();
    let limit = if stop.is_some() { 600 * 130_000 } else { count };
    for i in 0..limit {
        let pc = md.cpu.pc & 0xFF_FFFF;
        if stop == Some(pc) {
            for l in &ring {
                println!("{l}");
            }
            println!("reached {pc:06X} after {i} instructions");
            return;
        }
        let op = md.bus.fetch16(pc);
        let line = format!(
            "{i:8} {pc:06X} {op:04X} sr {:04X} d0 {:08X} d1 {:08X} a0 {:08X} a1 {:08X} line {}",
            md.cpu.sr, md.cpu.d[0], md.cpu.d[1], md.cpu.a[0], md.cpu.a[1], md.bus.vdp.line
        );
        if stop.is_some() {
            ring.push_back(line);
            if ring.len() > count {
                ring.pop_front();
            }
        } else {
            println!("{line}");
        }
        md.step_instruction();
    }
    println!("not reached");
}
