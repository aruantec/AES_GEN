//! A small 32X program of our own, built here: the 68000 side enables
//! the adapter, releases the SH-2s, waits for "M_OK" / "S_OK", hands
//! the VDP to the SH-2s and posts a command; the master SH-2 draws a red
//! packed-pixel screen, swaps the frame buffers and answers in a
//! communication word. It checks the built-in boot end to end without
//! any commercial ROM.

use super::boot::Asm;
use super::*;
use crate::md::Cart;

/// 68000 code builder (hand-encoded instructions).
struct M68k {
    w: Vec<u16>,
}

impl M68k {
    fn long(&mut self, v: u32) {
        self.w.push((v >> 16) as u16);
        self.w.push(v as u16);
    }
    /// MOVE.B #imm,(abs).L
    fn move_b(&mut self, imm: u8, a: u32) {
        self.w.extend([0x13FC, imm as u16]);
        self.long(a);
    }
    /// MOVE.W #imm,(abs).L
    fn move_w(&mut self, imm: u16, a: u32) {
        self.w.extend([0x33FC, imm]);
        self.long(a);
    }
    /// MOVE.L #imm,(abs).L
    fn move_l(&mut self, imm: u32, a: u32) {
        self.w.push(0x23FC);
        self.long(imm);
        self.long(a);
    }
    /// Loop until BTST #n,(abs).L reads 1.
    fn wait_bit(&mut self, n: u16, a: u32) {
        self.w.extend([0x0839, n]);
        self.long(a);
        self.w.push(0x67F6); // BEQ.S back to the BTST (10 bytes)
    }
    /// Loop until (abs).L holds `v`.
    fn wait_long(&mut self, v: u32, a: u32) {
        self.w.push(0x0CB9);
        self.long(v);
        self.long(a);
        self.w.push(0x66F4); // BNE.S back (12 bytes)
    }
    fn wait_word(&mut self, v: u16, a: u32) {
        self.w.extend([0x0C79, v]);
        self.long(a);
        self.w.push(0x66F6); // BNE.S back (10 bytes)
    }
    fn jmp(&mut self, a: u32) {
        self.w.push(0x4EF9);
        self.long(a);
    }
    fn bytes(&self) -> Vec<u8> {
        self.w.iter().flat_map(|w| w.to_be_bytes()).collect()
    }
}

const SYS: u32 = 0xA1_5100;
const MASTER_ENTRY: u32 = 0x0600_0000;
const SLAVE_ENTRY: u32 = 0x0600_0400;

fn put(rom: &mut [u8], at: usize, b: &[u8]) {
    rom[at..at + b.len()].copy_from_slice(b);
}

/// The test cartridge.
fn cartridge() -> Vec<u8> {
    let mut rom = vec![0u8; 0x10000];
    // 68000 vectors: stack, entry at $3F0.
    put(&mut rom, 0, &0x00FF_FE00u32.to_be_bytes());
    put(&mut rom, 4, &0x0000_03F0u32.to_be_bytes());
    put(&mut rom, 0x100, b"SEGA 32X        ");
    put(&mut rom, 0x1A4, &0x0000_FFFFu32.to_be_bytes());
    put(&mut rom, 0x1F0, b"JUE");
    // Jump table at $200 the adapter's vectors point into: everything
    // to an RTE.
    for i in 0..64 {
        let mut j = M68k { w: vec![] };
        j.jmp(0x88_0380);
        put(&mut rom, 0x200 + i * 6, &j.bytes());
    }
    put(&mut rom, 0x380, &[0x4E, 0x73]);
    // User header: SH-2 code from $1000, 2 KiB, to the start of SDRAM.
    put(&mut rom, 0x3C0, b"MARS TEST       ");
    for (i, v) in [
        0u32,
        0x1000,
        0,
        0x800,
        MASTER_ENTRY,
        SLAVE_ENTRY,
        MASTER_ENTRY,
        SLAVE_ENTRY,
    ]
    .iter()
    .enumerate()
    {
        put(&mut rom, 0x3D0 + i * 4, &v.to_be_bytes());
    }
    // 68000 program at $3F0: our own start-up, then the test.
    let mut m = M68k { w: vec![] };
    m.wait_bit(7, SYS + 1); // REN
    m.move_b(1, SYS + 1); // ADEN
    m.jmp(0x88_0400 + 0x10); // continue through the fixed ROM window
    put(&mut rom, 0x3F0, &m.bytes());
    let mut m = M68k { w: vec![] };
    m.move_b(3, SYS + 1); // ADEN | RES: the SH-2s boot
    m.wait_long(u32::from_be_bytes(*b"M_OK"), SYS + 0x20);
    m.wait_long(u32::from_be_bytes(*b"S_OK"), SYS + 0x24);
    m.move_l(0, SYS + 0x20);
    m.move_l(0, SYS + 0x24);
    m.move_b(0x80, SYS); // FM: the VDP to the SH-2s
    m.move_w(0x1234, SYS + 0x28);
    m.wait_word(0xBEEF, SYS + 0x2C);
    m.w.push(0x60FE); // BRA.S self
    put(&mut rom, 0x410, &m.bytes());
    // Master SH-2.
    let mut a = Asm::new();
    a.li(1, 0x2000_4028);
    a.li(2, 0x1234);
    a.label("cmd");
    a.op(0x6011); // MOV.W @R1,R0
    a.op(0x600D); // EXTU.W R0,R0
    a.op(0x3020); // CMP/EQ R2,R0
    a.bf("cmd");
    a.li(3, 0x2000_4100);
    a.mov_imm(0, 1);
    a.op(0x2301); // MOV.W R0,@R3      packed pixel mode
    a.li(4, 0x2000_4202);
    a.mov_imm(0, 0x1F);
    a.op(0x2401); // MOV.W R0,@R4      palette 1 = red
    a.li(5, 0x2400_0000);
    a.li(6, 0x100);
    a.li(7, 224);
    a.label("table");
    a.op(0x2561); // MOV.W R6,@R5
    a.op(0x7502); // ADD #2,R5
    a.op(0x4710); // DT R7
    a.bf("table");
    a.li(5, 0x2400_0200);
    a.li(6, 0x0101);
    a.li(7, 160);
    a.label("pixels");
    a.op(0x2561);
    a.op(0x7502);
    a.op(0x4710);
    a.bf("pixels");
    a.li(3, 0x2000_410A);
    a.mov_imm(0, 1);
    a.op(0x2301); // FS = 1 at the next vertical blank
    a.li(1, 0x2000_402C);
    a.li(0, 0xBEEF);
    a.op(0x2101); // MOV.W R0,@R1
    a.label("done");
    a.op(0x0018); // SETT
    a.bt("done");
    put(&mut rom, 0x1000, &a.finish(MASTER_ENTRY));
    // Slave SH-2: idle.
    let mut a = Asm::new();
    a.label("idle");
    a.op(0x0018);
    a.bt("idle");
    put(&mut rom, 0x1400, &a.finish(SLAVE_ENTRY));
    rom
}

fn machine() -> Mars {
    Mars::new(Cart::new(cartridge()).unwrap(), Some(Region::Usa), None)
}

#[test]
fn built_in_boot_runs_a_32x_program() {
    let mut m = machine();
    m.adapter_mut().break_pc = [Some(MASTER_ENTRY), Some(SLAVE_ENTRY)];
    for _ in 0..120 {
        m.run_frame();
    }
    let a = m.adapter();
    assert_eq!(a.s.comm[6], 0xBEEF, "master answered\n{}", m.debug_report());
    // The picture: red 32X pixels through the blank Mega Drive screen.
    let (px, w, h) = m.framebuffer();
    assert_eq!((w, h), (320, 224));
    assert_eq!(px[0], 0xFF0000);
    assert_eq!(px[w * 100 + 200], 0xFF0000);
}

/// What a program finds at its start address (the console's outcome).
#[test]
fn start_registers_match_the_console() {
    let mut m = machine();
    m.adapter_mut().break_pc = [Some(MASTER_ENTRY), Some(SLAVE_ENTRY)];
    for _ in 0..60 {
        m.run_frame();
    }
    let a = m.adapter();
    let ms = a.break_hit[0].as_ref().expect("master started");
    let sl = a.break_hit[1].as_ref().expect("slave started");
    for c in [ms, sl] {
        assert_eq!(c.gbr, 0x2000_4000);
        assert_eq!(c.r[14], 0x2000_4000);
        assert_eq!(c.sr, 0xF1);
    }
    assert_eq!(ms.r[15], 0x0604_0000);
    assert_eq!(sl.r[15], 0x0603_F800);
    assert_eq!(ms.r[0], u32::from_be_bytes(*b"M_OK"));
    assert_eq!(sl.r[0], u32::from_be_bytes(*b"S_OK"));
    assert_eq!(ms.r[13], 0x2200_03E0);
    assert_eq!(sl.r[13], 0x2200_03E4);
    assert_eq!(ms.r[9], 0x0600_0800, "end of the copied data");
    assert_eq!(ms.vbr, MASTER_ENTRY);
    assert_eq!(sl.vbr, SLAVE_ENTRY);
}

/// The SH-2s start without waiting for the 68000 to clear "M_OK" /
/// "S_OK" (games that clear them only later hung in the boot ROM).
#[test]
fn boot_does_not_wait_for_the_handshake_to_clear() {
    let mut rom = cartridge();
    // The 68000 never clears the words: replace the clears with NOPs.
    for i in 0..10 {
        put(&mut rom, 0x430 + i * 2, &[0x4E, 0x71]);
    }
    let mut m = Mars::new(Cart::new(rom).unwrap(), Some(Region::Usa), None);
    m.adapter_mut().break_pc = [Some(MASTER_ENTRY), Some(SLAVE_ENTRY)];
    for _ in 0..60 {
        m.run_frame();
    }
    assert!(m.adapter().break_hit.iter().all(|h| h.is_some()));
}

/// With the adapter enabled, $000000-$0000FF stays the vector ROM even
/// in ROM-to-VRAM DMA mode (RV only adds the cartridge at $000100 up);
/// the level-4 vector is writable and the service routine at $C0 is
/// there.
#[test]
fn vector_rom_and_rv_mapping() {
    use aruan_m68k::Bus as _;
    let mut m = machine();
    for _ in 0..60 {
        m.run_frame();
    }
    let b = &mut m.md.bus;
    assert!(b.mars.as_ref().unwrap().s.aden);
    assert_eq!(b.read16(4), 0x0088);
    assert_eq!(b.read16(6), 0x0200);
    assert_eq!(b.read16(0xC0), 0x1280);
    b.write16(0xA1_5106, 1); // RV
    assert_eq!(b.read16(6), 0x0200);
    assert_eq!(b.read16(0x3C0), u16::from_be_bytes(*b"MA"));
    b.write16(0xA1_5106, 0);
    b.write16(0x70, 0x00FF);
    b.write16(0x72, 0x1234);
    assert_eq!(b.read16(0x70), 0x00FF);
    assert_eq!(b.read16(0x72), 0x1234);
}

/// A savestate brings back the composited picture and replays exactly.
#[test]
fn savestate_round_trip() {
    let mut m = machine();
    for _ in 0..100 {
        m.run_frame();
    }
    let st = m.save_state();
    let shown = m.framebuffer().0.to_vec();
    for _ in 0..20 {
        m.run_frame();
    }
    let after = (
        m.framebuffer().0.to_vec(),
        m.adapter().cpu[0].cpu.pc,
        m.adapter().time,
    );
    let mut n = machine();
    n.load_state(&st).unwrap();
    assert_eq!(n.framebuffer().0, &shown[..]);
    for _ in 0..20 {
        n.run_frame();
    }
    assert_eq!(
        (
            n.framebuffer().0.to_vec(),
            n.adapter().cpu[0].cpu.pc,
            n.adapter().time
        ),
        after
    );
    assert!(n.load_state(b"AGMXST01garbage").is_err());
    assert_eq!(
        n.framebuffer().0,
        &after.0[..],
        "a bad state leaves the machine as it was"
    );
}

#[test]
fn detects_32x_images() {
    let rom = cartridge();
    assert!(is_32x_image(&rom));
    let mut md = vec![0u8; 0x400];
    md[0x100..0x110].copy_from_slice(b"SEGA MEGA DRIVE ");
    assert!(!is_32x_image(&md));
    md[0x3C0..0x3C4].copy_from_slice(b"MARS");
    assert!(is_32x_image(&md));
}
