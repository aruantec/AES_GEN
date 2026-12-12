//! Start-up without Sega's boot ROMs.
//!
//! The 32X has three small ROMs: a 256-byte 68000 vector table that
//! replaces $000000-$0000FF once the adapter is enabled, and a boot
//! program for each SH-2. Their documented behaviour (32X hardware
//! manual, chapter 5 and figure 3.1) is reproduced here by our own code:
//!
//! - 68000 vectors: entry n (n >= 1) jumps to $880200 + (n - 1) x 6, the
//!   jump table every 32X cartridge holds at $200; entry 0 (the stack)
//!   is 0. The level-4 (H interrupt) vector is RAM the 68000 can set.
//!   Games also call a service routine at $0000C0 (the unassigned
//!   vectors 48-49) with A1 = $A130F1 and D0 = the value for the
//!   cartridge's control register, the Z80 bus held: it stores D0's low
//!   byte at (A1) and returns with N, Z, V, C clear (behaviour checked
//!   against the console's outcome: no other register, memory or
//!   adapter state changes).
//! - Master SH-2: purge and enable the cache, sum the cartridge
//!   ($200 to the end address in the header) and post the sum in
//!   communication word 8 for the cartridge's initial program to check,
//!   copy the initial data the user header at $3C0 describes from the
//!   cartridge to SDRAM, load VBR, write "M_OK" to communication word 0
//!   and jump to the start address.
//! - Slave SH-2: purge and enable the cache, wait for "M_OK", load VBR,
//!   write "S_OK" to communication word 4 and jump to its start address.
//!
//! Neither waits for the 68000 to clear its word (the manual's flow
//! charts end there): the applications synchronize themselves, and
//! several (NFL Quarterback Club, R.B.I. Baseball '95, Star Wars
//! Arcade) never clear them before their SH-2 code has started.
//!
//! The registers a program finds at its start address match what the
//! console leaves there (compared as outcomes): GBR = R14 = $20004000
//! (the system registers; R.B.I. Baseball '95 polls them through GBR
//! before setting it), R13 = the cache-through address of the start
//! address in the header, R15 = $06040000 (master) / $0603F800 (slave),
//! SR = $F1, R0 = "M_OK" / "S_OK", the master's R9 = the end of the
//! copied data in SDRAM. The console's start-up runs an SDRAM test
//! first and reaches the start addresses about 20 frames later than
//! this one.
//!
//! The SH-2 programs are real SH-2 code assembled here, so the CPUs
//! leave reset and boot the way the hardware does (same timing shape:
//! the 68000 waits on the checksum while the master sums the ROM).

/// The 68000 vector table the adapter shows at $000000.
pub fn vector_rom() -> [u8; 256] {
    let mut v = [0u8; 256];
    for n in 1..64u32 {
        let target = 0x88_0200 + (n - 1) * 6;
        v[n as usize * 4..n as usize * 4 + 4].copy_from_slice(&target.to_be_bytes());
    }
    // $C0: MOVE.B D0,(A1); ANDI #$F0,CCR; RTS
    v[0xC0..0xC8].copy_from_slice(&[0x12, 0x80, 0x02, 0x3C, 0x00, 0xF0, 0x4E, 0x75]);
    v
}

/// Initial value of the RAM-backed level-4 vector.
pub fn hint_vector() -> u32 {
    0x88_0200 + (28 - 1) * 6
}

pub const MASTER_SIZE: usize = 2048;
pub const SLAVE_SIZE: usize = 1024;

/// Where the code starts (after the vectors the boot could ever take).
const CODE: u32 = 0x120;

/// A small SH-2 assembler: labels, forward branches, a literal pool.
pub(crate) struct Asm {
    w: Vec<u16>,
    labels: Vec<(&'static str, usize)>,
    branches: Vec<(usize, &'static str)>,
    lits: Vec<(usize, u32)>,
}

impl Asm {
    pub(crate) fn new() -> Asm {
        Asm {
            w: Vec::new(),
            labels: Vec::new(),
            branches: Vec::new(),
            lits: Vec::new(),
        }
    }
    pub(crate) fn op(&mut self, w: u16) {
        self.w.push(w);
    }
    pub(crate) fn label(&mut self, l: &'static str) {
        self.labels.push((l, self.w.len()));
    }
    /// MOV.L @(disp,PC),Rn with `v` from the pool.
    pub(crate) fn li(&mut self, rn: u16, v: u32) {
        self.lits.push((self.w.len(), v));
        self.op(0xD000 | rn << 8);
    }
    pub(crate) fn mov_imm(&mut self, rn: u16, imm: i8) {
        self.op(0xE000 | rn << 8 | imm as u8 as u16);
    }
    /// BT / BF to a label (bits filled in by `finish`).
    pub(crate) fn bt(&mut self, l: &'static str) {
        self.branches.push((self.w.len(), l));
        self.op(0x8900);
    }
    pub(crate) fn bf(&mut self, l: &'static str) {
        self.branches.push((self.w.len(), l));
        self.op(0x8B00);
    }
    /// Resolve branches and append the literal pool; `base` = address of
    /// the first word.
    pub(crate) fn finish(mut self, base: u32) -> Vec<u8> {
        let find = |labels: &[(&str, usize)], l: &str| {
            labels
                .iter()
                .find(|x| x.0 == l)
                .map(|x| x.1)
                .expect("label")
        };
        for &(at, l) in &self.branches {
            let to = find(&self.labels, l) as i32;
            let disp = to - (at as i32 + 2);
            let w = &mut self.w[at];
            assert!((-128..128).contains(&disp));
            *w |= (disp as u16) & 0xFF;
        }
        if (base as usize / 2 + self.w.len()) % 2 != 0 {
            self.w.push(0x0009);
        }
        let pool = base as usize + self.w.len() * 2;
        let mut words = self.w.clone();
        for (i, &(at, v)) in self.lits.iter().enumerate() {
            let a = pool + i * 4;
            let pc = base as usize + at * 2;
            let disp = (a - ((pc + 4) & !3)) / 4;
            assert!(disp < 256);
            words[at] |= disp as u16;
            words.push((v >> 16) as u16);
            words.push(v as u16);
        }
        words.iter().flat_map(|w| w.to_be_bytes()).collect()
    }
}

/// CCR: purge, then enable (four-way mode).
fn cache_on(a: &mut Asm) {
    a.li(1, 0xFFFF_FE92);
    a.mov_imm(0, 0x10);
    a.op(0x2100); // MOV.B R0,@R1
    a.mov_imm(0, 0x01);
    a.op(0x2100);
}

/// GBR and R14 on the system registers; SR = $F1 (all masked, T set).
fn start_regs(a: &mut Asm) {
    a.li(14, 0x2000_4000);
    a.op(0x4E1E); // LDC R14,GBR
    a.li(0, 0xF1);
    a.op(0x400E); // LDC R0,SR
}

/// The vector table: reset PC and SP, every other entry to a loop.
fn image(size: usize, sp: u32, code: Vec<u8>) -> Vec<u8> {
    let mut rom = vec![0u8; size];
    let hang = CODE + code.len() as u32;
    for n in 0..(CODE / 4) as usize {
        let v = match n {
            0 | 2 => CODE,
            1 | 3 => sp,
            _ => hang,
        };
        rom[n * 4..n * 4 + 4].copy_from_slice(&v.to_be_bytes());
    }
    let at = CODE as usize;
    rom[at..at + code.len()].copy_from_slice(&code);
    // hang: BRA hang; NOP
    rom[hang as usize..hang as usize + 4].copy_from_slice(&[0xAF, 0xFE, 0x00, 0x09]);
    rom
}

const M_OK: u32 = u32::from_be_bytes(*b"M_OK");
const S_OK: u32 = u32::from_be_bytes(*b"S_OK");

/// The master SH-2's boot program.
pub fn master() -> Vec<u8> {
    let mut a = Asm::new();
    cache_on(&mut a);
    // Checksum: words $200 .. header end address (inclusive), the end
    // clamped to the 4 MiB cartridge window.
    a.li(1, 0x0200_01A4);
    a.op(0x6312); // MOV.L @R1,R3
    a.li(2, 0x0200_0001);
    a.op(0x332C); // ADD R2,R3        (end + 1 + ROM base)
    a.li(2, 0x0240_0000);
    a.op(0x3326); // CMP/HI R2,R3
    a.bf("in_window");
    a.op(0x6323); // MOV R2,R3
    a.label("in_window");
    a.li(1, 0x0200_0200);
    a.mov_imm(0, 0);
    a.op(0x3312); // CMP/HS R1,R3     (end <= start: nothing to sum)
    a.bf("sum_done");
    a.label("sum");
    a.op(0x6415); // MOV.W @R1+,R4
    a.op(0x644D); // EXTU.W R4,R4
    a.op(0x304C); // ADD R4,R0
    a.op(0x3132); // CMP/HS R3,R1
    a.bf("sum");
    a.label("sum_done");
    a.li(5, 0x2000_4028);
    a.op(0x2501); // MOV.W R0,@R5     (communication word 8)
    // Initial data: source, destination, size from $3D4.
    a.li(1, 0x0200_03D4);
    a.op(0x6216); // MOV.L @R1+,R2
    a.op(0x6316); // MOV.L @R1+,R3
    a.op(0x6416); // MOV.L @R1+,R4
    a.li(5, 0x0200_0000);
    a.op(0x325C); // ADD R5,R2
    a.li(5, 0x2600_0000);
    a.op(0x335C); // ADD R5,R3        (SDRAM, cache-through)
    a.op(0x4409); // SHLR2 R4
    a.op(0x2448); // TST R4,R4
    a.bt("copy_done");
    a.label("copy");
    a.op(0x6026); // MOV.L @R2+,R0
    a.op(0x2302); // MOV.L R0,@R3
    a.op(0x7304); // ADD #4,R3
    a.op(0x4410); // DT R4
    a.bf("copy");
    a.label("copy_done");
    a.li(1, 0x0200_03E8);
    a.op(0x6012); // MOV.L @R1,R0
    a.op(0x402E); // LDC R0,VBR
    a.li(1, 0x0200_03E0);
    a.op(0x6812); // MOV.L @R1,R8
    a.op(0x6933); // MOV R3,R9
    a.li(5, 0xE000_0000);
    a.op(0x395C); // ADD R5,R9        (end of the data, cached address)
    a.li(13, 0x2200_03E0);
    start_regs(&mut a);
    a.li(0, M_OK);
    a.li(1, 0x2000_4020);
    a.op(0x2102); // MOV.L R0,@R1
    a.op(0x482B); // JMP @R8
    a.op(0x0009);
    image(MASTER_SIZE, 0x0604_0000, a.finish(CODE))
}

/// The slave SH-2's boot program.
pub fn slave() -> Vec<u8> {
    let mut a = Asm::new();
    cache_on(&mut a);
    a.li(0, M_OK);
    a.li(1, 0x2000_4020);
    a.label("wait_m");
    a.op(0x6212); // MOV.L @R1,R2
    a.op(0x3200); // CMP/EQ R0,R2
    a.bf("wait_m");
    a.li(1, 0x0200_03EC);
    a.op(0x6012);
    a.op(0x402E); // LDC R0,VBR
    a.li(1, 0x0200_03E4);
    a.op(0x6812); // MOV.L @R1,R8
    a.li(13, 0x2200_03E4);
    start_regs(&mut a);
    a.li(0, S_OK);
    a.li(1, 0x2000_4024);
    a.op(0x2102);
    a.op(0x482B); // JMP @R8
    a.op(0x0009);
    image(SLAVE_SIZE, 0x0603_F800, a.finish(CODE))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vector_rom_points_into_the_jump_table() {
        let v = vector_rom();
        assert_eq!(&v[0..4], &[0, 0, 0, 0]);
        assert_eq!(u32::from_be_bytes(v[4..8].try_into().unwrap()), 0x88_0200);
        assert_eq!(
            u32::from_be_bytes(v[0x70..0x74].try_into().unwrap()),
            hint_vector()
        );
        assert_eq!(
            u32::from_be_bytes(v[0xFC..0x100].try_into().unwrap()),
            0x88_0200 + 62 * 6
        );
        assert_eq!(&v[0xC0..0xC2], &[0x12, 0x80]);
    }

    #[test]
    fn boot_programs_fit() {
        let m = master();
        let s = slave();
        assert_eq!(m.len(), MASTER_SIZE);
        assert_eq!(s.len(), SLAVE_SIZE);
        assert_eq!(u32::from_be_bytes(m[0..4].try_into().unwrap()), CODE);
    }
}
