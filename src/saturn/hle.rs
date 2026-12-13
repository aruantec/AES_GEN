//! The built-in start-up: boots a Saturn disc without Sega's boot ROM.
//!
//! What a program finds when the console's start-up hands over is
//! documented in Sega's disc format standards and system library
//! manuals; this module reproduces that with our own code:
//!
//! - The system area (the first 16 sectors, IP.BIN) is loaded to
//!   $06002000; the system ID names the master / slave stacks and the
//!   address of the 1st read file, the first file of the root directory,
//!   which is loaded there. The security code and area codes of the IP
//!   are not run (they draw the licence screen and check the region:
//!   this start-up is region-free); the application initial program
//!   (AIP, after the area codes) is called like a subroutine, then the
//!   start-up jumps to the 1st read address.
//! - VBR = $06000000 (master) / $06000400 (slave). Every interrupt
//!   vector points to a dispatcher of ours that saves the registers a C
//!   function may change and calls the routine registered with
//!   SYS_SETUINT for that vector (none = return); SYS_SETSINT writes the
//!   vector itself. Once a program gave its interrupt priority table
//!   (SYS_CHGUIPR, $06000280: 32 SCU masks, one per SCU interrupt), a
//!   master dispatcher runs the routine with the SCU mask of its entry
//!   and the SH-2 mask open (the table decides what may interrupt it),
//!   and restores the mask after it.
//! - The service-call table at $06000200-$060003FF (the BIOS function
//!   pointers documented by the system library: SYS_SETUINT $300,
//!   SYS_GETUINT $304, SYS_SETSINT $310, SYS_GETSINT $314, SYS_CHGSYSCK
//!   $320 with the clock-mode variable at $324, SYS_TASSEM $330,
//!   SYS_CLRSEM $334, SYS_SETSCUMSK $340, SYS_CHGSCUMSK $344 with the
//!   mask variable at $348, SYS_EXECDMP $26C, SYS_CHKMPEG $274) points to
//!   stubs in our ROM. A stub passes its id and R4-R7 to the host through
//!   a port in the ROM's address range (writes to ROM do nothing on the
//!   console) and returns the host's answer in R0. Slots nobody
//!   documented answer 0 and are listed in the debug report.
//! - The slave SH-2 waits at reset until the master starts it (SMPC
//!   SSHON); it then waits for an entry address at $06000250 and jumps
//!   there with VBR = $06000400.
//!
//! The ROM image is built here (SH-2 code assembled by `mars::boot::Asm`
//! and a few hand-encoded words) so the CPUs run real code, like the
//! console, with no special cases in the CPU loop.

use crate::mars::boot::Asm;

/// Size of the boot ROM area.
pub const ROM_SIZE: usize = 0x80000;
/// The host port (cache-through address the stubs use, and the
/// physical one the bus sees).
pub const PORT: u32 = 0x2007_FF00;
pub const PORT_PHYS: u32 = 0x0007_FF00;
/// Port registers: R4-R7 at +0..+12, call id at +16 (the write that
/// calls), answer at +20.
pub const PORT_CALL: u32 = 16;
pub const PORT_ANSWER: u32 = 20;

pub const MASTER_VBR: u32 = 0x0600_0000;
pub const SLAVE_VBR: u32 = 0x0600_0400;
/// Where the start-up's routines registered with SYS_SETUINT live (one
/// table per CPU, 128 entries).
pub const USER_TABLE: [u32; 2] = [0x0600_0600, 0x0600_0800];
/// Semaphores of SYS_TASSEM / SYS_CLRSEM.
pub const SEMAPHORES: u32 = 0x0600_0A00;
/// A work area in the start-up's RAM ($06000260 points to it).
pub const WORK_AREA: u32 = 0x0600_0B00;
pub const SCU_MASK_VAR: u32 = 0x0600_0348;
pub const SYSCK_VAR: u32 = 0x0600_0324;
/// The slave's entry address (0 = keep waiting).
pub const SLAVE_ENTRY: u32 = 0x0600_0250;

/// SYS_EXECDMP ($0600026C): "starts and executes the CD multiplayer;
/// does not return" (System Library User's Guide 6.1). There is no CD
/// player here: the stub reports the call (listed as an unanswered slot)
/// and stays, instead of returning into a program that does not expect it
/// (X-Men vs. Street Fighter without its RAM cartridge, Virtua Cop on a
/// file-system error).
pub const SYS_EXECDMP: u32 = 0x1B;

/// Call ids: a service slot (0-127: $06000200 + 4 x id), an exception
/// (0x200 + vector), the master's reset (0x300), the AIP's return (0x301).
pub const ID_EXCEPTION: u32 = 0x200;
pub const ID_MASTER_RESET: u32 = 0x300;
pub const ID_AIP_DONE: u32 = 0x301;
pub const ID_ENTER: u32 = 0x302;
pub const ID_LEAVE: u32 = 0x303;

const RESET_CODE: u32 = 0x0800;
const EXC_STUBS: u32 = 0x1000;
const SERVICE_STUBS: u32 = 0x2000;
pub(super) const DISPATCH: [u32; 2] = [0x4000, 0x6000];
/// The backup library's table in the ROM.
pub const BUP_TABLE: u32 = 0x0000_7E00;
/// Where the AIP returns to.
pub const AIP_RETURN: u32 = 0x0000_7F00;

/// Address of service stub `id` in the ROM.
pub fn service_stub(id: u32) -> u32 {
    SERVICE_STUBS + id * 32
}

/// Address of the dispatcher of `vector` for CPU `cpu` (0 master).
pub fn dispatcher(cpu: usize, vector: u32) -> u32 {
    DISPATCH[cpu] + 0x200 + vector * 8
}

pub fn exception_stub(vector: u32) -> u32 {
    EXC_STUBS + vector * 16
}

/// A stub that hands `id` and R4-R7 to the host; R0 = its answer.
fn call_stub(id: u32, then_hang: bool) -> Vec<u8> {
    let mut a = Asm::new();
    a.li(1, PORT);
    a.op(0x1140); // MOV.L R4,@(0,R1)
    a.op(0x1151); // MOV.L R5,@(4,R1)
    a.op(0x1162); // MOV.L R6,@(8,R1)
    a.op(0x1173); // MOV.L R7,@(12,R1)
    a.op(0x002A); // STS PR,R0
    a.op(0x1106); // MOV.L R0,@(24,R1)  (the caller, for logs)
    a.li(0, id);
    a.op(0x1104); // MOV.L R0,@(16,R1)
    if then_hang {
        a.label("hang");
        a.op(0xAFFE); // BRA hang
        a.op(0x0009);
    } else {
        a.op(0x000B); // RTS
        a.op(0x5015); // MOV.L @(20,R1),R0
    }
    a.finish(0)
}

fn put(rom: &mut [u8], at: u32, code: &[u8]) {
    rom[at as usize..at as usize + code.len()].copy_from_slice(code);
}

/// The dispatcher body shared by every vector of one CPU: R1 = vector,
/// R0 / R1 already pushed.
fn dispatch_common(cpu: usize, base: u32) -> Vec<u8> {
    let mut a = Asm::new();
    for r in 2..8u16 {
        a.op(0x2F06 | r << 4); // MOV.L Rr,@-R15
    }
    a.op(0x4F22); // STS.L PR,@-R15
    a.op(0x4F02); // STS.L MACH,@-R15
    a.op(0x4F12); // STS.L MACL,@-R15
    // Enter: the host sets the SCU mask of the priority table and
    // answers the SR level to run the routine at (-1 = unchanged).
    a.op(0x6413); // MOV R1,R4
    a.li(2, PORT);
    a.op(0x1240); // MOV.L R4,@(0,R2)
    a.li(0, ID_ENTER);
    a.op(0x1204); // MOV.L R0,@(16,R2)
    a.op(0x5025); // MOV.L @(20,R2),R0
    a.op(0x88FF); // CMP/EQ #-1,R0
    a.bt("keep");
    a.op(0x6503); // MOV R0,R5
    a.op(0x0002); // STC SR,R0
    a.op(0xC90F); // AND #$0F,R0
    a.op(0x205B); // OR R5,R0
    a.op(0x400E); // LDC R0,SR
    a.label("keep");
    a.op(0x4108); // SHLL2 R1
    a.li(0, USER_TABLE[cpu] | 0x2000_0000);
    a.op(0x001E); // MOV.L @(R0,R1),R0
    a.op(0x2008); // TST R0,R0
    a.bt("skip");
    a.op(0x400B); // JSR @R0
    a.op(0x0009);
    a.label("skip");
    // Leave: the host restores the SCU mask (RTE restores SR).
    a.li(2, PORT);
    a.li(0, ID_LEAVE);
    a.op(0x1204); // MOV.L R0,@(16,R2)
    a.op(0x4F16); // LDS.L @R15+,MACL
    a.op(0x4F06); // LDS.L @R15+,MACH
    a.op(0x4F26); // LDS.L @R15+,PR
    for r in (2..8u16).rev() {
        a.op(0x60F6 | r << 8); // MOV.L @R15+,Rr
    }
    a.op(0x60F6); // MOV.L @R15+,R0
    a.op(0x61F6); // MOV.L @R15+,R1
    a.op(0x002B); // RTE (pops PC and SR before its slot runs)
    a.op(0x0009);
    a.finish(base)
}

/// The slave's stack when the system ID gives none: the disc format
/// standard's default area is $06000D00-$06000FFF.
pub const SLAVE_STACK: u32 = 0x0600_1000;

/// The boot ROM image of the built-in start-up (default slave stack).
pub fn rom() -> Vec<u8> {
    rom_for(0)
}

/// The boot ROM for a disc: the slave starts with the stack its system ID
/// names (STACK-S, $EC; 0 = the default). Panzer Dragoon Zwei names
/// $06004000; started at $06001000 its slave ran its stack down through
/// the start-up's tables and returned to address 0.
pub fn rom_for(slave_stack: u32) -> Vec<u8> {
    let slave_sp = if slave_stack == 0 { SLAVE_STACK } else { slave_stack & !3 };
    let mut rom = vec![0u8; ROM_SIZE];
    // Reset vectors (power-on and manual): PC, SP.
    for e in [0usize, 2] {
        rom[e * 4..e * 4 + 4].copy_from_slice(&RESET_CODE.to_be_bytes());
        rom[e * 4 + 4..e * 4 + 8].copy_from_slice(&0x0600_1000u32.to_be_bytes());
    }
    // Other vectors of the ROM table (used before a VBR is set).
    for v in 4..256u32 {
        rom[v as usize * 4..v as usize * 4 + 4].copy_from_slice(&exception_stub(v).to_be_bytes());
    }
    // Reset: BCR1's MASTER bit tells the slave.
    let mut a = Asm::new();
    a.li(1, 0xFFFF_FFE0);
    a.op(0x6012); // MOV.L @R1,R0
    a.li(2, 0x8000);
    a.op(0x2028); // TST R2,R0
    a.bt("master");
    // Slave: VBR, stack, wait for an entry address.
    a.li(0, SLAVE_VBR);
    a.op(0x402E); // LDC R0,VBR
    a.li(15, slave_sp);
    a.li(3, SLAVE_ENTRY | 0x2000_0000);
    a.label("wait");
    a.op(0x6032); // MOV.L @R3,R0
    a.op(0x2008); // TST R0,R0
    a.bt("wait");
    a.op(0x402B); // JMP @R0
    a.op(0x0009);
    a.label("master");
    a.li(4, 0);
    a.li(1, PORT);
    a.li(0, ID_MASTER_RESET);
    a.op(0x1104); // MOV.L R0,@(16,R1)
    a.label("hang");
    a.op(0xAFFE);
    a.op(0x0009);
    put(&mut rom, RESET_CODE, &a.finish(RESET_CODE));
    // Exception stubs: report and stop (16 bytes each is too small for a
    // call stub, so they branch to per-vector call stubs further on).
    let exc_calls = 0x1_0000u32;
    for v in 0..256u32 {
        let target = exc_calls + v * 32;
        let at = exception_stub(v);
        let mut a = Asm::new();
        a.li(0, target);
        a.op(0x402B); // JMP @R0
        a.op(0x0009);
        put(&mut rom, at, &a.finish(at));
        put(&mut rom, target, &call_stub(ID_EXCEPTION + v, true));
    }
    for id in 0..0x90u32 {
        put(&mut rom, service_stub(id), &call_stub(id, id == SYS_EXECDMP));
    }
    put(&mut rom, AIP_RETURN, &call_stub(ID_AIP_DONE, true));
    // The backup library's function table before BUP_Init has run
    // ($06000354 points here at start: Burning Rangers calls through it
    // before initializing the library).
    for i in 0..16u32 {
        let v = if i == 0 { 0 } else { service_stub(0x80 + i - 1) };
        put(&mut rom, BUP_TABLE + i * 4, &v.to_be_bytes());
    }
    for cpu in 0..2 {
        let common = DISPATCH[cpu];
        put(&mut rom, common, &dispatch_common(cpu, common));
        // Until ID_ENTER installs the selected SCU priority mask the
        // old one is still live. A V-blank interrupt in this window can
        // wait on the very DMA completion it preempted. Mask interrupts
        // after saving R0, then enter the shared prologue at its usual
        // address so existing states retain their return addresses.
        let guarded = common + 0x100;
        if cpu == 0 {
            let bra = (common as i64 - (guarded as i64 + 8)) / 2;
            let words = [
                0x9002u16, // MOV.W @(2,PC),R0
                0x400E,    // LDC R0,SR
                0xA000 | (bra as u16 & 0x0FFF),
                0x0009,
                0x00F0,
            ];
            let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_be_bytes()).collect();
            put(&mut rom, guarded, &bytes);
        }
        for v in 0..128u32 {
            let at = dispatcher(cpu, v);
            let target = if cpu == 0 && (0x40..0x60).contains(&v) { guarded } else { common };
            // MOV.L R1,@-R15; MOV #v,R1; BRA common; MOV.L R0,@-R15
            let bra = (target as i64 - (at as i64 + 4 + 4)) / 2;
            let words = [
                0x2F16u16,
                0xE100 | (v as u16 & 0xFF),
                0xA000 | (bra as u16 & 0x0FFF),
                0x2F06,
            ];
            let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_be_bytes()).collect();
            put(&mut rom, at, &bytes);
        }
    }
    rom
}

/// The area code the SMPC reports for a disc's compatible areas
/// (region-free: an NTSC area is preferred, PAL only for PAL-only discs).
pub fn area_for(symbols: &str) -> u8 {
    for (c, code) in [('U', 4), ('J', 1), ('T', 2), ('B', 5), ('K', 6), ('A', 0xA), ('E', 0xC), ('L', 0xD)] {
        if symbols.contains(c) {
            return code;
        }
    }
    4
}

pub fn pal_area(area: u8) -> bool {
    area >= 0xC
}

/// Offset of the AIP in the system area: after the security code and the
/// area-code group (32-byte entries whose text starts "For ").
pub fn aip_offset(ip: &[u8]) -> Option<usize> {
    let mut at = 0xE00;
    let mut n = 0;
    while at + 32 <= ip.len() && n < 16 && ip[at + 4..at + 8] == *b"For " {
        at += 32;
        n += 1;
    }
    if n == 0 {
        return None;
    }
    // An AIP of all zero words (or none at all) is skipped.
    let size = u32::from_be_bytes(ip[0xE0..0xE4].try_into().ok()?) as usize;
    let end = size.clamp(0, ip.len());
    if at + 2 > end || ip[at..end.min(at + 64)].iter().all(|&b| b == 0) {
        return None;
    }
    Some(at)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rom_has_the_reset_vectors_and_stubs() {
        let r = rom();
        assert_eq!(u32::from_be_bytes(r[0..4].try_into().unwrap()), RESET_CODE);
        // Every service stub starts with MOV.L @(disp,PC),R1.
        let s = service_stub(0x40) as usize;
        assert_eq!(r[s] & 0xF0, 0xD0);
    }

    #[test]
    fn region_free_prefers_ntsc() {
        assert_eq!(area_for("JTUE"), 4);
        assert_eq!(area_for("J"), 1);
        assert_eq!(area_for("E"), 0xC);
        assert!(pal_area(area_for("E")));
    }

    #[test]
    fn the_slave_starts_with_the_stack_of_the_system_id() {
        // The slave's start-up loads its stack from a literal in the reset
        // code: the system ID's STACK-S, else the standard's default.
        let lit = |rom: &[u8], v: u32| {
            let code = &rom[RESET_CODE as usize..RESET_CODE as usize + 0x100];
            code.windows(4).any(|w| w == v.to_be_bytes())
        };
        assert!(lit(&rom(), SLAVE_STACK));
        let r = rom_for(0x0600_4000);
        assert!(lit(&r, 0x0600_4000));
        assert!(!lit(&r, SLAVE_STACK));
    }

    #[test]
    fn sys_execdmp_does_not_return() {
        let r = rom();
        let at = service_stub(SYS_EXECDMP) as usize;
        let words: Vec<u16> = r[at..at + 32].chunks(2).map(|w| u16::from_be_bytes([w[0], w[1]])).collect();
        assert!(words.contains(&0xAFFE), "a branch to itself");
        assert!(!words.contains(&0x000B), "no RTS");
        let other = service_stub(0x40) as usize;
        assert!(r[other..other + 32].chunks(2).any(|w| w == [0x00, 0x0B]));
    }
}
