//! The built-in start-up and system calls: no BIOS is needed.
//!
//! The start-up does what the console does before a game runs — load
//! the bootstrap (IP.BIN) to 0x8C008000 and the boot program to
//! 0x8C010000 (descrambled on CD-ROMs), set the video mode, fill the
//! system flash and the system-call vectors — and enters the bootstrap
//! after its licence screen. The system calls (system information, ROM
//! font, flash, GD-ROM, misc) are answered here from their published
//! descriptions: each vector points at a stub holding an opcode the
//! SH-4 leaves undefined, which stops the CPU so `call` can run.

use aruan_snap::{Reader, Result, Writer};
use aruangen_sh4::Sh4;

use super::bus::{CABLE_RGB, CABLE_VGA, Ev, Sys};
use super::holly::nrm;
use super::disc::{self, FAD_OFFSET};
use super::gdrom::Request;
use super::pvr::regs as pr;

/// Stub area (in the BIOS work RAM that system calls live in).
pub const STUB_BASE: u32 = 0x8C00_0800;
/// The ROM font's place in the boot ROM area.
pub const FONT_ADDR: u32 = 0xA010_0020;

/// Stub numbers.
const S_SYSINFO: u32 = 0;
const S_FONT: u32 = 1;
const S_FLASH: u32 = 2;
const S_GDROM: u32 = 3;
const S_GDROM2: u32 = 4;
const S_SYSTEM: u32 = 5;
const S_CALLBACK_RET: u32 = 6;
const S_EXIT: u32 = 7;

/// Time a GD-ROM read keeps the drive busy (SH-4 clocks): 1 ms to reach
/// the data, then 0.1 ms a sector (shorter than a real drive, so loading
/// stays fast). The system calls run one command at a time: until a read
/// has completed AND its result was collected with CHECK_COMMAND, a new
/// request is refused (id 0). Capcom vs. SNK Pro's file system polls the
/// subcode from its wait loop and relies on that: accepted, the subcode
/// request replaced the read as the library's current request, the read
/// was never collected and the game waited forever.
const READ_BASE_CLOCKS: u64 = 200_000;
const READ_SECTOR_CLOCKS: u64 = 20_000;
/// G1 DMA status registers (system-bus offsets): end address, length.
const SB_GDSTARD: u32 = 0xCF8;
const SB_GDLEND: u32 = 0xCFC;

// Once the BIOS has loaded the disc and the second bootstrap starts,
// use the built-in GD service. The real drive init otherwise retries
// its packet handshake and returns to the menu. Leave the other BIOS
// services (including flash and font) and the ROM itself alone.
pub(super) fn handoff_drive(sys: &mut Sys) {
    if !sys.gd.region_free || &sys.ram[0x8000..0x8010] != b"SEGA SEGAKATANA " {
        return;
    }
    sys.hle_base = STUB_BASE;
    for n in [S_GDROM, S_GDROM2, S_CALLBACK_RET] {
        sys.write_bytes(stub_addr(n), &stub_op(n).to_le_bytes());
    }
    sys.ram_write32(0x8C00_00BC, stub_addr(S_GDROM));
    sys.ram_write32(0x8C00_00C0, stub_addr(S_GDROM2));
}

pub(super) fn restore_drive(sys: &mut Sys) {
    if sys.bios_mode {
        let installed = [S_GDROM, S_GDROM2, S_CALLBACK_RET]
            .into_iter()
            .all(|n| sys.ram_read32(stub_addr(n)) as u16 == stub_op(n));
        sys.hle_base = if installed { STUB_BASE } else { u32::MAX };
    }
}

fn stub_addr(n: u32) -> u32 {
    STUB_BASE + n * 0x10
}

/// The undefined opcode used as the stub's trap (0000 nnnn mmmm 0001).
fn stub_op(n: u32) -> u16 {
    0x0001 | ((n as u16 & 0xFF) << 4)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum DrivePoll {
    Command(u32, u32),
    Drive(u32, u32),
}

#[derive(Default, Clone)]
pub struct Hle {
    /// User superfunction handlers 1-7 of the GD-ROM / misc vector.
    pub superfuncs: [u32; 8],
    pub font_locked: bool,
    /// PR saved while a callback runs on our behalf.
    pub callback_pr: u32,
    pub callback_r0: u32,
    /// The program asked to leave (system call "exit to menu").
    pub exited: bool,
    pub calls: u64,
    /// Last few system calls (for the debug report).
    pub log: std::collections::VecDeque<String>,
    last_poll: Option<DrivePoll>,
    /// SH-4 clock of the call being handled (log time stamps).
    pub clock: u64,
    /// System calls nothing here answers, each listed once (the debug
    /// report shows them).
    pub unknown: Vec<String>,
}

/// Region / language picked from the disc's area symbols.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    Japan,
    Usa,
    Europe,
}

pub fn region_from_ip(ip: &[u8]) -> Region {
    let area = &ip[0x30..0x38];
    if area.contains(&b'U') {
        Region::Usa
    } else if area.contains(&b'E') {
        Region::Europe
    } else {
        Region::Japan
    }
}

/// CRC used by the flash's logical blocks (CRC-16/CCITT, inverted).
pub fn flash_crc(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    !crc
}

/// System languages (the flash's factory byte '0' + n, the settings
/// block's byte n): Japanese, English, German, French, Spanish, Italian.
pub const LANG_JAPANESE: u8 = 0;
pub const LANG_ENGLISH: u8 = 1;
pub const LANG_NAMES: [&str; 6] = ["Japanese", "English", "German", "French", "Spanish", "Italian"];

/// Set the system language in a flash image: the factory partition's
/// language byte (0x1A003, an ASCII digit) and the language byte of the
/// newest settings block (logical block 5 of partition 2, byte 7, its
/// CRC rewritten). `factory` = false leaves the factory byte (a real
/// console's identity) alone. Returns false for an unknown language.
pub fn set_flash_language(f: &mut [u8], lang: u8, factory: bool) -> bool {
    if lang as usize >= LANG_NAMES.len() || f.len() < 0x20000 {
        return false;
    }
    if factory {
        f[0x1A003] = b'0' + lang;
    }
    let (off, size) = (FLASH_PARTS[2].0 as usize, FLASH_PARTS[2].1 as usize);
    // Block 0 is the partition header; the last ones hold the bitmap.
    let blocks = size / 64;
    let newest = (1..blocks).rev().find(|&k| {
        let b = &f[off + k * 64..off + k * 64 + 64];
        u16::from_le_bytes([b[0], b[1]]) == 5
            && flash_crc(&b[..62]) == u16::from_le_bytes([b[62], b[63]])
    });
    if let Some(k) = newest {
        let b = &mut f[off + k * 64..off + k * 64 + 64];
        b[7] = lang;
        let crc = flash_crc(&b[..62]);
        b[62..64].copy_from_slice(&crc.to_le_bytes());
    }
    true
}

/// Flash partitions: (offset, size).
pub const FLASH_PARTS: [(u32, u32); 5] = [
    (0x1A000, 0x2000),
    (0x18000, 0x2000),
    (0x1C000, 0x4000),
    (0x10000, 0x8000),
    (0x00000, 0x10000),
];

/// A configured console's flash: factory data (region, broadcast
/// system), and the user settings block (language, stereo, auto start)
/// in the block-allocated partition.
pub fn build_flash(region: Region, pal: bool) -> Vec<u8> {
    let mut f = vec![0xFFu8; super::bus::FLASH_SIZE];
    // Factory partition.
    let sys = 0x1A000;
    f[sys..sys + 0x2000].fill(0);
    let reg = match region {
        Region::Japan => b'0',
        Region::Usa => b'1',
        Region::Europe => b'2',
    };
    let bc = if pal { b'1' } else { b'0' };
    // English by default (`Dreamcast::set_language` changes it); the
    // region byte alone decides what the console is.
    let lang = b'0' + LANG_ENGLISH;
    // Region, language, broadcast system. Programs read the broadcast
    // byte at 0x1A004 directly from the flash: with the language there
    // ('1' = English) Dino Crisis (USA) set up PAL video (625 lines,
    // 50 Hz) on an NTSC console.
    f[sys..sys + 5].copy_from_slice(&[b'0', b'0', reg, lang, bc]);
    f[sys + 5..sys + 16].copy_from_slice(b"Dreamcast  ");
    // Console ID.
    f[sys + 0x56..sys + 0x5E].copy_from_slice(&[0x41, 0x47, 0x44, 0x43, 0x00, 0x01, 0x02, 0x03]);
    // Reserved partition: zeros.
    f[0x18000..0x1A000].fill(0);
    // Block-allocated partitions: a header block naming the partition,
    // blocks of 64 bytes (id, data, CRC), an allocation bitmap at the end.
    for (part, &(off, size)) in FLASH_PARTS.iter().enumerate().skip(2) {
        let off = off as usize;
        let mut hdr = [0xFFu8; 64];
        hdr[..16].copy_from_slice(b"KATANA_FLASH____");
        hdr[16] = part as u8;
        hdr[17] = 0;
        hdr[18] = 1; // version
        f[off..off + 64].copy_from_slice(&hdr);
        if part == 2 {
            // Logical block 5: system settings.
            let mut b = [0u8; 64];
            b[0..2].copy_from_slice(&5u16.to_le_bytes());
            // Date (seconds since 1950) of the last clock setting: the
            // power-on clock, never the host's (determinism).
            let t = super::aica::POWER_ON_CLOCK;
            b[2..6].copy_from_slice(&t.to_le_bytes());
            b[6] = 0xFF;
            b[7] = LANG_ENGLISH; // language
            b[8] = 0; // stereo
            b[9] = 1; // auto start
            let crc = flash_crc(&b[..62]);
            b[62..64].copy_from_slice(&crc.to_le_bytes());
            f[off + 64..off + 128].copy_from_slice(&b);
            // Bitmap: blocks 0 (header) and 1 used (bits cleared).
            let blocks = size as usize / 64;
            let bitmap_bytes = blocks.div_ceil(8);
            let bm = off + size as usize - bitmap_bytes.div_ceil(64) * 64;
            f[bm] = 0x3F;
        }
    }
    f
}

/// IP.BIN peripherals field: bit 4 advertises VGA box support.
pub(super) fn supports_vga(ip: &[u8]) -> bool {
    let periph = ip[0x38..0x3F]
        .iter()
        .fold(0u32, |a, &c| a << 4 | (c as char).to_digit(16).unwrap_or(0));
    periph & 0x10 != 0
}

impl Hle {
    /// Prepare RAM, vectors and the CPU to run the disc's bootstrap.
    pub fn boot(&mut self, cpu: &mut Sh4, sys: &mut Sys) -> std::result::Result<(), String> {
        let d = sys.gd.disc.as_mut().ok_or("no disc")?;
        let ip = d.ip_bin().ok_or("the disc has no bootstrap (IP.BIN)")?;
        let name = String::from_utf8_lossy(&ip[0x60..0x70]).trim().to_string();
        let name = if name.is_empty() {
            "1ST_READ.BIN".to_string()
        } else {
            name
        };
        let (lba, size) = d
            .find_file(&name)
            .ok_or_else(|| format!("boot program {name} not found"))?;
        let mut prog = d.read_file(lba, size).ok_or("boot program unreadable")?;
        if !d.gd {
            prog = disc::descramble(&prog);
        }
        let region = region_from_ip(&ip);
        let pal = region == Region::Europe && !ip[0x30..0x38].contains(&b'U');
        let vga = supports_vga(&ip);
        sys.cable = if vga { CABLE_VGA } else { CABLE_RGB };
        sys.flash = build_flash(region, false);
        let _ = pal;

        sys.write_bytes(0x8C00_8000, &ip);
        sys.write_bytes(0x8C01_0000, &prog);

        self.setup(cpu, sys, vga);
        Ok(())
    }

    pub(super) fn setup(&mut self, cpu: &mut Sh4, sys: &mut Sys, vga: bool) {
        // System-call vectors and stubs.
        sys.hle_base = STUB_BASE;
        for n in 0..8 {
            let a = stub_addr(n);
            sys.write_bytes(a, &stub_op(n).to_le_bytes());
            sys.write_bytes(a + 2, &0x0009u16.to_le_bytes());
        }
        for (vec, n) in [
            (0xB0, S_SYSINFO),
            (0xB4, S_FONT),
            (0xB8, S_FLASH),
            (0xBC, S_GDROM),
            (0xC0, S_GDROM2),
            (0xE0, S_SYSTEM),
        ] {
            sys.ram_write32(0x8C00_0000 + vec, stub_addr(n));
        }
        self.system_info(sys);
        super::font::install(&mut sys.rom, (FONT_ADDR & 0x1F_FFFF) as usize);

        // The video mode the start-up leaves: 640 x 480.
        let p = &mut sys.pvr;
        if vga {
            p.set(pr::SPG_LOAD, 0x020C_0359);
            p.set(pr::SPG_CONTROL, 0x0000_0100);
            p.set(pr::FB_R_CTRL, 0x0080_000D);
            p.set(pr::SPG_VBLANK_INT, 0x0015_0208);
            p.set(pr::SPG_VBLANK, 0x0028_0208);
        } else {
            p.set(pr::SPG_LOAD, 0x020C_0359);
            p.set(pr::SPG_CONTROL, 0x0000_0150);
            p.set(pr::FB_R_CTRL, 0x0000_000D);
            p.set(pr::SPG_VBLANK_INT, 0x0015_0104);
            p.set(pr::SPG_VBLANK, 0x0012_0104);
        }
        p.set(pr::FB_R_SIZE, 0x1DF2_7D3F);
        p.set(pr::FB_R_SOF1, 0x0020_0000);
        p.set(pr::FB_R_SOF2, 0x0020_0500);

        // The CPU as the bootstrap finds it.
        cpu.reset();
        cpu.set_sr(0x6000_00F0);
        cpu.r[15] = 0x8C00_F400;
        cpu.vbr = 0x8C00_0000;
        cpu.set_fpscr(0x0004_0001);
        cpu.pr = stub_addr(S_EXIT);
        cpu.pc = 0x8C00_B800;
        // The AICA's ARM stays in reset until the program releases it.
        sys.aica.write_reg(0x0070_2C00, 1, 4);
        // The sound CPU's interrupt routing as the boot ROM leaves it.
        sys.aica.boot_rom_routing();
        // CD audio (mixer inputs 16 / 17) at full level, left / right.
        sys.aica.write_reg(0x0070_2040, 0x0F1F, 2);
        sys.aica.write_reg(0x0070_2044, 0x0F0F, 2);
    }

    /// The block the SYSINFO calls read (0x8C000068-0x8C00007F).
    fn system_info(&mut self, sys: &mut Sys) {
        let id = sys.flash[0x1A056..0x1A05E].to_vec();
        let reg = sys.flash[0x1A000..0x1A005].to_vec();
        sys.write_bytes(0x8C00_0068, &id);
        let mut rest = reg;
        rest.resize(16, 0);
        sys.write_bytes(0x8C00_0070, &rest);
    }

    // A loading loop can check one request millions of times. Keep
    // counting each call but format only changes to the status line.
    fn log_poll(&mut self, poll: DrivePoll) {
        if self.last_poll == Some(poll) {
            self.calls += 1;
            return;
        }
        self.log(match poll {
            DrivePoll::Command(id, ret) => format!("GD_CHECK id {id} -> {ret}"),
            DrivePoll::Drive(st, ty) => format!("GD_DRIVE -> {st} {ty:X}"),
        });
        self.last_poll = Some(poll);
    }

    fn log(&mut self, s: String) {
        self.last_poll = None;
        self.calls += 1;
        if self.log.len() >= 4000 {
            self.log.pop_front();
        }
        // Time stamp in frames of 60 Hz (3,333,333 SH-4 clocks).
        self.log.push_back(format!("[{:7.1}] {s}", self.clock as f64 / 3_333_333.0));
    }

    /// Note a call that is not implemented (once per kind).
    fn unknown(&mut self, what: String) {
        if self.unknown.len() < 32 && !self.unknown.contains(&what) {
            self.unknown.push(what);
        }
    }

    /// Return from a system call with `r0`.
    fn ret(cpu: &mut Sh4, r0: u32) {
        cpu.r[0] = r0;
        cpu.pc = cpu.pr;
    }

    /// The CPU stopped on stub `op` at `pc`.
    pub fn call(&mut self, cpu: &mut Sh4, sys: &mut Sys, pc: u32, op: u16) {
        let n = ((op >> 4) & 0xFF) as u32;
        let (r4, r5, r6, r7) = (cpu.r[4], cpu.r[5], cpu.r[6], cpu.r[7]);
        let _ = pc;
        self.clock = cpu.cycles;
        match n {
            0x40..=0x5f if sys.maple.bridge.is_some() => {
                let value = super::jvs::credit_service(sys, n - 0x40, r4, r5, r6, r7, cpu.r[15]);
                Self::ret(cpu, value);
            }
            S_SYSINFO => {
                match r7 {
                    0 => {
                        self.system_info(sys);
                        Self::ret(cpu, 0)
                    }
                    2 => {
                        let mut icon = vec![0u8; 704];
                        icon[0] = r4 as u8;
                        sys.write_bytes(r5, &icon);
                        Self::ret(cpu, 704)
                    }
                    3 => Self::ret(cpu, 0x8C00_0068),
                    _ => {
                        self.unknown(format!("SYSINFO function {r7}"));
                        Self::ret(cpu, 0xFFFF_FFFF)
                    }
                }
                self.log(format!("SYSINFO r7={r7}"));
            }
            S_FONT => {
                let r1 = cpu.r[1];
                match r1 {
                    0 => Self::ret(cpu, FONT_ADDR),
                    1 => {
                        let v = if self.font_locked { 0xFFFF_FFFF } else { 0 };
                        self.font_locked = true;
                        Self::ret(cpu, v)
                    }
                    2 => {
                        self.font_locked = false;
                        Self::ret(cpu, 0)
                    }
                    _ => {
                        self.unknown(format!("ROMFONT function {r1}"));
                        Self::ret(cpu, 0xFFFF_FFFF)
                    }
                }
                self.log(format!("ROMFONT r1={r1}"));
            }
            S_FLASH => {
                if r7 > 3 {
                    self.unknown(format!("FLASHROM function {r7}"));
                }
                let r = self.flash_call(sys, r4, r5, r6, r7);
                Self::ret(cpu, r);
                self.log(format!("FLASHROM r7={r7} r4={r4:X} -> {r:X}"));
            }
            S_GDROM | S_GDROM2 => {
                if r6 == 0xFFFF_FFFF {
                    // MISC superfunction.
                    match r7 {
                        0 => {
                            self.superfuncs = [0; 8];
                            Self::ret(cpu, 0);
                        }
                        1 => {
                            let k = (r4 & 7) as usize;
                            let ok = if r5 == 0 || self.superfuncs[k] == 0 {
                                self.superfuncs[k] = r5;
                                0
                            } else {
                                0xFFFF_FFFF
                            };
                            Self::ret(cpu, ok);
                        }
                        _ => {
                            self.unknown(format!("MISC function {r7}"));
                            Self::ret(cpu, 0)
                        }
                    }
                    self.log(format!("MISC r7={r7}"));
                } else if r6 == 0 {
                    self.gdrom_call(cpu, sys, r4, r5, r7);
                } else if (1..8).contains(&r6) && self.superfuncs[r6 as usize] != 0 {
                    // A program-installed superfunction: jump to it, it
                    // returns to our caller.
                    cpu.pc = self.superfuncs[r6 as usize];
                } else {
                    self.unknown(format!("superfunction {r6:X} (function {r7})"));
                    Self::ret(cpu, 0xFFFF_FFFF);
                }
            }
            S_SYSTEM if r4 == 2 => {
                // Check the disc (measured, not documented): the program
                // finds the 256-byte header of the bootstrap of the disc in
                // the drive at 0x8C008100 afterwards and the call returns 0
                // (negative = not ready, the caller retries; positive = no
                // usable disc). Alone in the Dark: The New Nightmare (two
                // discs) calls it at its title menu and then reads the disc
                // number ("GD-ROM1/2") and the product number there; taken
                // as "exit to the menu" it quit to the BIOS.
                let ip = sys.gd.disc.as_mut().and_then(|d| d.ip_bin());
                self.log(format!("SYSTEM r4=2 disc check (from {:08X})", cpu.pr));
                match ip {
                    Some(ip) => {
                        sys.write_bytes(0x8C00_8100, &ip[..0x100]);
                        Self::ret(cpu, 0);
                    }
                    None => Self::ret(cpu, 1),
                }
            }
            S_SYSTEM => {
                // Reset / exit to the menu: the program is done.
                self.exited = true;
                self.log(format!("SYSTEM r4={r4:X} r5={r5:X} r6={r6:X} r7={r7:X} (from {:08X})", cpu.pr));
                cpu.sleeping = true;
                cpu.pc = pc;
                cpu.set_sr(cpu.sr | 0xF0);
            }
            S_CALLBACK_RET => {
                cpu.r[0] = self.callback_r0;
                cpu.pc = self.callback_pr;
            }
            S_EXIT => {
                self.exited = true;
                cpu.sleeping = true;
                cpu.pc = pc;
                cpu.set_sr(cpu.sr | 0xF0);
            }
            _ => {
                self.unknown(format!("system-call stub {n}"));
                Self::ret(cpu, 0xFFFF_FFFF)
            }
        }
    }

    fn flash_call(&mut self, sys: &mut Sys, r4: u32, r5: u32, r6: u32, r7: u32) -> u32 {
        match r7 {
            0 => match FLASH_PARTS.get(r4 as usize) {
                Some(&(off, size)) => {
                    sys.ram_write32(r5, off);
                    sys.ram_write32(r5 + 4, size);
                    0
                }
                None => 0xFFFF_FFFF,
            },
            1 => {
                let (off, n) = (r4 as usize, r6 as usize);
                if off + n > sys.flash.len() {
                    return 0xFFFF_FFFF;
                }
                let data = sys.flash[off..off + n].to_vec();
                sys.write_bytes(r5, &data);
                n as u32
            }
            2 => {
                let (off, n) = (r4 as usize, r6 as usize);
                if off + n > sys.flash.len() {
                    return 0xFFFF_FFFF;
                }
                let data = sys.read_bytes(r5, n);
                for (i, b) in data.iter().enumerate() {
                    sys.flash[off + i] &= b;
                }
                sys.flash_dirty = true;
                n as u32
            }
            3 => match FLASH_PARTS.iter().find(|p| p.0 == r4) {
                Some(&(off, size)) => {
                    sys.flash[off as usize..(off + size) as usize].fill(0xFF);
                    sys.flash_dirty = true;
                    0
                }
                None => 0xFFFF_FFFF,
            },
            _ => 0xFFFF_FFFF,
        }
    }

    fn gdrom_call(&mut self, cpu: &mut Sh4, sys: &mut Sys, r4: u32, r5: u32, r7: u32) {
        let now = cpu.cycles;
        sys.gd.advance(now);
        let gd = &mut sys.gd;
        match r7 {
            0 if gd.lid_open(now) => {
                // Nothing runs with the lid open: the request fails with
                // "no disc" when it is checked.
                let id = gd.next_id;
                gd.next_id = gd.next_id.wrapping_add(1).max(1);
                gd.reqs.push(Request {
                    id,
                    cmd: r4,
                    params: [0; 4],
                    state: -1,
                    size: 0,
                    fad: 0,
                    left: 0,
                    buf: Vec::new(),
                    err: 1,
                    due: 0,
                });
                self.log(format!("GD_SEND cmd={r4} with the lid open -> id {id} fails"));
                Self::ret(cpu, id);
            }
            0 if gd.busy(now) => {
                // One command at a time: a request sent while a read is
                // still in progress is refused (request id 0).
                self.log(format!("GD_SEND cmd={r4} refused: drive busy (from {:08X})", cpu.pr));
                Self::ret(cpu, 0);
            }
            0 => {
                // SEND_COMMAND
                let params = [
                    sys.ram_read32(r5),
                    sys.ram_read32(r5 + 4),
                    sys.ram_read32(r5 + 8),
                    sys.ram_read32(r5 + 12),
                ];
                let id = sys.gd.next_id;
                sys.gd.next_id = sys.gd.next_id.wrapping_add(1).max(1);
                let mut req = Request {
                    id,
                    cmd: r4,
                    params,
                    state: 2,
                    size: 0,
                    fad: 0,
                    left: 0,
                    buf: Vec::new(),
                    err: 0,
                    due: 0,
                };
                self.gd_execute(sys, &mut req);
                if matches!(r4, 16 | 17) && req.state == 2 {
                    // A read keeps the drive busy for a while (seek, then
                    // the sectors); the data is in place when it completes.
                    req.state = 1;
                    let time = READ_BASE_CLOCKS + READ_SECTOR_CLOCKS * params[1] as u64;
                    req.due = now + time;
                    if r4 == 17 {
                        // DMAREAD moves the data over the G1 bus DMA: its
                        // registers show the finished transfer and its end
                        // interrupt (ISTNRM bit 14) arrives with the
                        // completion. Legacy of Kain waits for that
                        // interrupt, not for CHECK_COMMAND.
                        let dst = params[2] & 0x1FFF_FFE0;
                        sys.sb_set(SB_GDSTARD, dst.wrapping_add(req.size));
                        sys.sb_set(SB_GDLEND, req.size);
                        sys.schedule(time, Ev::Irq(nrm::GD_DMA));
                    }
                }
                self.log(format!(
                    "GD_SEND cmd={r4} p=[{:X},{:X},{:X},{:X}] -> id {id} state {} (from {:08X})",
                    params[0], params[1], params[2], params[3], req.state, cpu.pr
                ));
                sys.gd.reqs.retain(|r| r.state == 3 || r.state == 1);
                sys.gd.reqs.push(req);
                if sys.gd.reqs.len() > 16 {
                    sys.gd.reqs.remove(0);
                }
                Self::ret(cpu, id);
            }
            1 => {
                // CHECK_COMMAND
                let i = gd.reqs.iter().position(|q| q.id == r4);
                let (ret, st) = match i {
                    Some(i) => {
                        let q = &gd.reqs[i];
                        // While a read is under way the bytes moved so far
                        // grow with the time spent.
                        let done = if q.state == 1 {
                            let total = READ_BASE_CLOCKS + READ_SECTOR_CLOCKS * q.params[1] as u64;
                            let left = q.due.saturating_sub(now).min(total);
                            let part = (total - left) as f64 / total as f64;
                            ((q.size as f64 * part) as u32) & !0x7FF
                        } else {
                            q.size
                        };
                        let st = [q.err, 0, done, 0];
                        let ret = q.state as u32;
                        if q.state != 3 && q.state != 1 {
                            gd.reqs.remove(i);
                        }
                        (ret, st)
                    }
                    None => (0, [0, 0, 0, 0]),
                };
                for (k, v) in st.iter().enumerate() {
                    sys.ram_write32(r5 + k as u32 * 4, *v);
                }
                self.log_poll(DrivePoll::Command(r4, ret));
                Self::ret(cpu, ret);
            }
            2 => Self::ret(cpu, 0), // MAINLOOP
            3 | 9 => {
                self.log(format!("GD_{}", if r7 == 3 { "INIT" } else { "RESET" }));
                gd.changed = false;
                Self::ret(cpu, 0)
            }
            4 => {
                // CHECK_DRIVE
                let st = if gd.lid_open(now) {
                    // The lid is open (a disc is being changed).
                    6
                } else if gd.disc.is_none() {
                    7
                } else if gd.reqs.iter().any(|r| r.state == 1) {
                    // Busy while a read is under way (not while its
                    // result waits to be collected: Skies of Arcadia
                    // takes a busy drive then for an error and quits).
                    0
                } else if gd.cdda.playing {
                    3
                } else {
                    1
                };
                let ty = if st == 6 { 0 } else { gd.disc_type() };
                if st != 6 {
                    // The program has seen the new disc.
                    gd.changed = false;
                }
                sys.ram_write32(r4, st);
                sys.ram_write32(r4 + 4, ty);
                self.log_poll(DrivePoll::Drive(st, ty));
                Self::ret(cpu, 0);
            }
            5 => {
                // G1 DMA end: the program's handler of the GD-DMA
                // interrupt (ISTNRM bit 14) calls this with the request's
                // end function and its argument. The drive side takes the
                // interrupt (clears the bit) and the function runs. The
                // pair is kept for the stream transfers too.
                gd.dma_cb = (r4, r5);
                sys.intc.write(0, nrm::GD_DMA);
                self.log(format!("GD_DMA_END fn {r4:08X} arg {r5:08X} (from {:08X})", cpu.pr));
                if r4 != 0 {
                    self.callback_pr = cpu.pr;
                    self.callback_r0 = 0;
                    cpu.r[4] = r5;
                    cpu.pr = stub_addr(S_CALLBACK_RET);
                    cpu.pc = r4;
                } else {
                    Self::ret(cpu, 0);
                }
            }
            6 | 12 => {
                // Stream transfer: (hnd, {addr, size}).
                let addr = sys.ram_read32(r5);
                let size = sys.ram_read32(r5 + 4);
                let ok = self.stream_transfer(sys, r4, addr, size);
                let cb = if r7 == 6 {
                    sys.gd.dma_cb
                } else {
                    sys.gd.pio_cb
                };
                self.log(format!(
                    "GD_XFER {} hnd {r4} {addr:08X} {size} ok {ok}",
                    if r7 == 6 { "dma" } else { "pio" }
                ));
                if ok && cb.0 != 0 {
                    // The transfer-end callback runs, then the call returns 0.
                    self.callback_pr = cpu.pr;
                    self.callback_r0 = 0;
                    cpu.r[4] = cb.1;
                    cpu.pr = stub_addr(S_CALLBACK_RET);
                    cpu.pc = cb.0;
                } else {
                    Self::ret(cpu, if ok { 0 } else { 0xFFFF_FFFF });
                }
            }
            7 | 13 => {
                self.log(format!("GD_XCHECK r7={r7} hnd {r4} (from {:08X})", cpu.pr));
                // Stream check: bytes left.
                let left = sys.gd
                    .reqs
                    .iter()
                    .find(|q| q.id == r4)
                    .map(|q| q.left * 2048 + q.buf.len() as u32);
                match left {
                    Some(l) => {
                        sys.ram_write32(r5, l);
                        Self::ret(cpu, 0);
                    }
                    None => {
                        sys.ram_write32(r5, 0);
                        Self::ret(cpu, 0xFFFF_FFFF);
                    }
                }
            }
            8 => {
                self.log(format!("GD_ABORT id {r4} (from {:08X})", cpu.pr));
                let gd = &mut sys.gd;
                // ABORT_COMMAND
                let had = gd.reqs.iter().any(|q| q.id == r4);
                gd.reqs.retain(|q| q.id != r4);
                Self::ret(cpu, if had { 0 } else { 0xFFFF_FFFF });
            }
            10 => {
                // SECTOR_MODE
                if sys.ram_read32(r4) == 0 {
                    for k in 1..4 {
                        let v = sys.ram_read32(r4 + k * 4);
                        sys.gd.sector_mode[k as usize] = v;
                    }
                } else {
                    let m = sys.gd.sector_mode;
                    for k in 1..4 {
                        sys.ram_write32(r4 + k * 4, m[k as usize]);
                    }
                }
                Self::ret(cpu, 0);
            }
            11 => {
                self.log(format!("GD_PIO_CB fn {r4:08X} arg {r5:08X}"));
                let gd = &mut sys.gd;
                gd.pio_cb = (r4, r5);
                Self::ret(cpu, 0);
            }
            _ => {
                self.log(format!("GD r7={r7} r4={r4:X} r5={r5:X} unknown (from {:08X})", cpu.pr));
                self.unknown(format!("GDROM function {r7}"));
                Self::ret(cpu, 0xFFFF_FFFF)
            }
        }
    }

    /// Hand `size` bytes of stream `id` to `addr`.
    fn stream_transfer(&mut self, sys: &mut Sys, id: u32, addr: u32, size: u32) -> bool {
        let Some(i) = sys.gd.reqs.iter().position(|q| q.id == id && q.state == 3) else {
            return false;
        };
        let mut out = Vec::with_capacity(size as usize);
        while out.len() < size as usize {
            if sys.gd.reqs[i].buf.is_empty() {
                if sys.gd.reqs[i].left == 0 {
                    break;
                }
                let fad = sys.gd.reqs[i].fad;
                let data = sys.gd.read_sectors(fad, 1).unwrap_or_else(|| vec![0; 2048]);
                let q = &mut sys.gd.reqs[i];
                q.buf = data;
                q.fad += 1;
                q.left -= 1;
            }
            let q = &mut sys.gd.reqs[i];
            let take = (size as usize - out.len()).min(q.buf.len());
            out.extend(q.buf.drain(..take));
        }
        let n = out.len() as u32;
        sys.write_bytes(addr, &out);
        let q = &mut sys.gd.reqs[i];
        q.size += n;
        if q.left == 0 && q.buf.is_empty() {
            q.state = 2;
        }
        true
    }

    /// Run a GD-ROM command at once.
    fn gd_execute(&mut self, sys: &mut Sys, q: &mut Request) {
        let p = q.params;
        match q.cmd {
            16 | 17 if sys.gd.changed => {
                // The disc was changed and the program has not looked at
                // the drive since: the read fails with "disc changed".
                q.state = -1;
                q.err = 2;
            }
            16 | 17 => {
                // PIOREAD / DMAREAD: (fad, count, buffer, -)
                match sys.gd.read_sectors(p[0], p[1]) {
                    Some(data) => {
                        sys.write_bytes(p[2], &data);
                        q.size = data.len() as u32;
                    }
                    None => {
                        q.state = -1;
                        q.err = 5;
                    }
                }
            }
            18 | 19 => {
                // GETTOC / GETTOC2: (area, buffer)
                match sys.gd.toc(p[0]) {
                    Some(t) => {
                        for (k, v) in t.iter().enumerate() {
                            sys.ram_write32(p[1] + k as u32 * 4, *v);
                        }
                    }
                    None => {
                        q.state = -1;
                        q.err = 5;
                    }
                }
            }
            20 | 21 => {
                // PLAY (tracks) / PLAY2 (frame addresses): (start, end, repeat)
                let (start, end) = if q.cmd == 20 {
                    let d = sys.gd.disc.as_ref();
                    let t = |n: u32| {
                        d.and_then(|d| d.tracks.iter().find(|t| t.number as u32 == n).cloned())
                    };
                    match (t(p[0]), t(p[1])) {
                        (Some(a), Some(b)) => (a.lba + FAD_OFFSET, b.end() + FAD_OFFSET),
                        _ => (0, 0),
                    }
                } else {
                    // Frame addresses are 24 bits (three bytes in the
                    // drive's play command). Programs pass table-of-
                    // contents entries as they are, control / address in
                    // the top byte: Guilty Gear X plays its intro music
                    // with 0x0106AA18 (ADR 1) and was silent.
                    (p[0] & 0xFF_FFFF, p[1] & 0xFF_FFFF)
                };
                let c = &mut sys.gd.cdda;
                c.playing = start < end;
                c.paused = false;
                c.start = start;
                c.fad = start;
                c.end = end;
                c.repeat = p[2];
            }
            22 => sys.gd.cdda.paused = true,
            23 => sys.gd.cdda.paused = false,
            33 => {
                sys.gd.cdda.playing = false;
                sys.aica.cdda.clear();
            }
            24 => sys.gd.changed = false,
            25 | 26 | 27 | 29 | 30 | 31 | 32 => {}
            28 | 37 | 38 | 39 => {
                // Streams: (fad, count)
                q.state = 3;
                q.fad = p[0];
                q.left = p[1];
            }
            34 => {
                // GETSCD: (type, size, buffer). Q channel: audio status,
                // length, then control / address, track, index, the
                // position in the track and on the disc (frame addresses).
                let mut b = vec![0u8; (p[1] as usize).clamp(4, 100)];
                let c = sys.gd.cdda;
                b[1] = match (c.playing, c.paused) {
                    (true, false) => 0x11,
                    (true, true) => 0x12,
                    _ => 0x15,
                };
                b[3] = b.len().min(14) as u8;
                if b.len() >= 14 {
                    let fad = if c.playing { c.fad } else { sys.gd.head };
                    let track = sys
                        .gd
                        .disc
                        .as_ref()
                        .and_then(|d| d.track_at(fad.saturating_sub(FAD_OFFSET)).cloned());
                    let (ctl, num, start) = match &track {
                        Some(t) => (
                            if t.audio { 0x01 } else { 0x41 },
                            t.number,
                            t.lba + FAD_OFFSET,
                        ),
                        None => (0x41, 1, FAD_OFFSET),
                    };
                    let rel = fad.saturating_sub(start);
                    b[4] = ctl;
                    b[5] = num;
                    b[6] = 1;
                    b[7] = (rel >> 16) as u8;
                    b[8] = (rel >> 8) as u8;
                    b[9] = rel as u8;
                    b[11] = (fad >> 16) as u8;
                    b[12] = (fad >> 8) as u8;
                    b[13] = fad as u8;
                }
                sys.write_bytes(p[2], &b);
            }
            35 => {
                // GETSES: (session, buffer)
                let lead = sys
                    .gd
                    .disc
                    .as_ref()
                    .map(|d| d.leadout() + FAD_OFFSET)
                    .unwrap_or(0);
                let b = [1u8, 0, 1, (lead >> 16) as u8, (lead >> 8) as u8, lead as u8];
                sys.write_bytes(p[1], &b);
            }
            36 => {
                // REQ_STAT: status words into (buffer)
                let st = if sys.gd.cdda.playing { 3 } else { 1 };
                let fad = sys.gd.head;
                sys.ram_write32(p[0], st);
                sys.ram_write32(p[0] + 4, 0);
                sys.ram_write32(p[0] + 8, fad);
            }
            40 => {
                // GET_VERS: version string into (buffer)
                sys.write_bytes(p[0], b"GDC Version 1.10 1999-03-31\0");
            }
            c => self.unknown(format!("GD-ROM command {c}")),
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32s(&self.superfuncs);
        w.bool(self.font_locked);
        w.u32(self.callback_pr);
        w.u32(self.callback_r0);
        w.bool(self.exited);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let s = r.u32s()?;
        if s.len() != 8 {
            return Err("system-call state".into());
        }
        self.superfuncs.copy_from_slice(&s);
        self.font_locked = r.bool()?;
        self.callback_pr = r.u32()?;
        self.callback_r0 = r.u32()?;
        self.exited = r.bool()?;
        self.last_poll = None;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dc::disc::Disc;

    /// A one-track data disc (16 sectors of 2048 bytes) in a temp folder.
    fn tiny_disc() -> Disc {
        // A folder per call: tests run in parallel and must not rewrite
        // each other's track file mid-read.
        static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("aruangen_gd_hle_{}_{n}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let data: Vec<u8> = (0..16 * 2048).map(|i| (i / 2048) as u8).collect();
        std::fs::write(dir.join("track01.iso"), data).unwrap();
        std::fs::write(dir.join("disc.gdi"), "1\n1 0 4 2048 track01.iso 0\n").unwrap();
        Disc::open(&dir.join("disc.gdi")).unwrap()
    }

    #[test]
    fn repeated_drive_polls_count_without_evicting_useful_history() {
        let mut sys = Sys::new();
        let mut cpu = Sh4::new();
        let mut hle = Hle::default();
        for _ in 0..5000 {
            hle.gdrom_call(&mut cpu, &mut sys, 42, 0x8C01_0100, 1);
            assert_eq!(cpu.r[0], 0);
        }
        assert_eq!(hle.calls, 5000);
        assert_eq!(hle.log.len(), 1);
        hle.gdrom_call(&mut cpu, &mut sys, 43, 0x8C01_0100, 1);
        assert_eq!(hle.log.len(), 2);
        hle.log("intervening call".into());
        hle.gdrom_call(&mut cpu, &mut sys, 43, 0x8C01_0100, 1);
        assert_eq!(hle.log.len(), 4);
    }

    #[test]
    fn a_read_holds_the_drive_until_its_result_is_collected() {
        // Capcom vs. SNK Pro sends a subcode request from its wait loop
        // while a read is under way; the system calls must refuse it
        // (id 0) until the read was collected with CHECK_COMMAND, or the
        // game's file system loses track of the read and waits forever.
        let mut sys = Sys::new();
        sys.gd.disc = Some(tiny_disc());
        let mut cpu = Sh4::new();
        let mut hle = Hle::default();
        let params = 0x8C01_0000;
        let status = 0x8C01_0100;
        let send = |hle: &mut Hle, cpu: &mut Sh4, sys: &mut Sys, cmd: u32, p: [u32; 4]| {
            for (k, v) in p.iter().enumerate() {
                sys.ram_write32(params + k as u32 * 4, *v);
            }
            hle.gdrom_call(cpu, sys, cmd, params, 0);
            cpu.r[0]
        };
        let check = |hle: &mut Hle, cpu: &mut Sh4, sys: &mut Sys, id: u32| {
            hle.gdrom_call(cpu, sys, id, status, 1);
            cpu.r[0] as i32
        };
        // DMAREAD 2 sectors from FAD 151 into 0x8C020000.
        let read = send(&mut hle, &mut cpu, &mut sys, 17, [151, 2, 0x0C02_0000, 0]);
        assert_ne!(read, 0);
        assert_eq!(check(&mut hle, &mut cpu, &mut sys, read), 1, "still reading");
        let scd = [1, 14, 0x8C03_0000, 0];
        assert_eq!(send(&mut hle, &mut cpu, &mut sys, 34, scd), 0, "busy: refused");
        // Time passes: the read completes but stays uncollected.
        cpu.cycles += READ_BASE_CLOCKS + 2 * READ_SECTOR_CLOCKS;
        assert_eq!(send(&mut hle, &mut cpu, &mut sys, 34, scd), 0, "uncollected: refused");
        assert_eq!(check(&mut hle, &mut cpu, &mut sys, read), 2);
        assert_eq!(sys.ram_read32(status + 8), 2 * 2048, "transferred size");
        assert_eq!(sys.ram_read32(0x8C02_0000), 0x0101_0101, "the data");
        assert_eq!(check(&mut hle, &mut cpu, &mut sys, read), 0, "collected once");
        let id = send(&mut hle, &mut cpu, &mut sys, 34, scd);
        assert_ne!(id, 0, "free again");
        assert_eq!(check(&mut hle, &mut cpu, &mut sys, id), 2);
        // A read nobody collects stops blocking after a while.
        let r2 = send(&mut hle, &mut cpu, &mut sys, 17, [151, 1, 0x0C02_0000, 0]);
        assert_ne!(r2, 0);
        cpu.cycles += 200_000_000;
        assert_ne!(send(&mut hle, &mut cpu, &mut sys, 34, scd), 0);
    }
    /// PLAY2 takes 24-bit frame addresses: a table-of-contents entry
    /// passed as it is (control / address in the top byte, as Guilty
    /// Gear X does for its intro music) plays from that address; with
    /// the top byte kept, the drive "played" past the disc: silence.
    #[test]
    fn play_by_frame_address_ignores_the_toc_entrys_top_byte() {
        let mut sys = Sys::new();
        sys.gd.disc = Some(tiny_disc());
        let mut cpu = Sh4::new();
        let mut hle = Hle::default();
        let params = 0x8C01_0000;
        for (k, v) in [0x0100_0097u32, 0x0100_0099, 0, 0].iter().enumerate() {
            sys.ram_write32(params + k as u32 * 4, *v);
        }
        hle.gdrom_call(&mut cpu, &mut sys, 21, params, 0);
        assert_ne!(cpu.r[0], 0);
        let c = sys.gd.cdda;
        assert!(c.playing);
        assert_eq!((c.start, c.fad, c.end), (0x97, 0x97, 0x99));
    }

    #[test]
    fn a_changed_disc_goes_through_an_open_lid() {
        // Multi-disc games wait for the lid to open and close, then look
        // at the new disc. While it is open the drive says so and
        // commands fail with "no disc"; afterwards a read fails once with
        // "disc changed" unless the program checked the drive first.
        let mut sys = Sys::new();
        sys.gd.disc = Some(tiny_disc());
        let mut cpu = Sh4::new();
        let mut hle = Hle::default();
        let (params, status) = (0x8C01_0000u32, 0x8C01_0100u32);
        let drive = |hle: &mut Hle, cpu: &mut Sh4, sys: &mut Sys| {
            hle.gdrom_call(cpu, sys, status, 0, 4);
            (sys.ram_read32(status), sys.ram_read32(status + 4))
        };
        let read = |hle: &mut Hle, cpu: &mut Sh4, sys: &mut Sys| {
            for (k, v) in [151u32, 1, 0x0C02_0000, 0].iter().enumerate() {
                sys.ram_write32(params + k as u32 * 4, *v);
            }
            hle.gdrom_call(cpu, sys, 17, params, 0);
            let id = cpu.r[0];
            cpu.cycles += READ_BASE_CLOCKS + READ_SECTOR_CLOCKS;
            hle.gdrom_call(cpu, sys, id, status, 1);
            (cpu.r[0] as i32, sys.ram_read32(status))
        };
        assert_eq!(drive(&mut hle, &mut cpu, &mut sys), (1, 0x80));
        assert_eq!(read(&mut hle, &mut cpu, &mut sys).0, 2);
        sys.gd.change_disc(Some(tiny_disc()), cpu.cycles);
        assert_eq!(drive(&mut hle, &mut cpu, &mut sys), (6, 0), "lid open");
        assert_eq!(read(&mut hle, &mut cpu, &mut sys), (-1, 1), "no disc");
        cpu.cycles += crate::dc::gdrom::LID_OPEN_CLOCKS;
        assert_eq!(read(&mut hle, &mut cpu, &mut sys), (-1, 2), "disc changed");
        assert_eq!(drive(&mut hle, &mut cpu, &mut sys), (1, 0x80), "the new disc");
        assert_eq!(read(&mut hle, &mut cpu, &mut sys).0, 2, "reads again");
        // An unknown call is listed once.
        hle.gdrom_call(&mut cpu, &mut sys, 0, 0, 99);
        hle.gdrom_call(&mut cpu, &mut sys, 0, 0, 99);
        assert_eq!(hle.unknown, ["GDROM function 99"]);
    }
    #[test]
    fn system_call_2_checks_the_disc_instead_of_exiting() {
        // Alone in the Dark: The New Nightmare calls the system vector
        // with r4 = 2 at its title menu, expects 0 back and then reads the
        // disc number and product number of the bootstrap header at
        // 0x8C008100. Taken as "exit to the menu" it quit to the BIOS.
        let dir = std::env::temp_dir().join(format!("aruangen_gd_ip_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut data = vec![0u8; 16 * 2048];
        data[..16].copy_from_slice(b"SEGA SEGAKATANA ");
        data[0x20..0x30].copy_from_slice(b"D695 GD-ROM1/2  ");
        data[0x40..0x4A].copy_from_slice(b"T15117N   ");
        std::fs::write(dir.join("track01.iso"), data).unwrap();
        std::fs::write(dir.join("disc.gdi"), "1
1 0 4 2048 track01.iso 0
").unwrap();
        let mut sys = Sys::new();
        sys.gd.disc = Some(Disc::open(&dir.join("disc.gdi")).unwrap());
        let mut cpu = Sh4::new();
        let mut hle = Hle::default();
        cpu.r[4] = 2;
        cpu.r[0] = 0xFFFF_FFFF;
        cpu.pr = 0x8C01_2340;
        hle.call(&mut cpu, &mut sys, stub_addr(S_SYSTEM), stub_op(S_SYSTEM));
        assert!(!hle.exited);
        assert_eq!(cpu.r[0], 0);
        assert_eq!(cpu.pc, 0x8C01_2340, "returns to the caller");
        assert_eq!(sys.read_bytes(0x8C00_8100, 16), b"SEGA SEGAKATANA ");
        assert_eq!(sys.read_bytes(0x8C00_8140, 7), b"T15117N");
        // Other codes still leave the program.
        cpu.r[4] = 1;
        hle.call(&mut cpu, &mut sys, stub_addr(S_SYSTEM), stub_op(S_SYSTEM));
        assert!(hle.exited);
    }
    /// Real BIOS, region-free: the drive serves the bootstrap's region
    /// marks as made for every region (area symbols "JUE", the three area
    /// protection texts); nothing else of the disc changes, and with the
    /// option off the disc reads as it is.
    #[test]
    fn region_free_drive_serves_a_bootstrap_for_every_region() {
        let dir = std::env::temp_dir().join(format!("aruangen_gd_region_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut data: Vec<u8> = (0..20 * 2048).map(|i| (i * 7 % 251) as u8).collect();
        data[..16].copy_from_slice(b"SEGA SEGAKATANA ");
        data[0x30..0x38].copy_from_slice(b"  E     ");
        for k in 0..8 {
            let at = 0x3700 + k * 0x20;
            data[at..at + 4].copy_from_slice(&[0x0E, 0xA0, 0x09, 0x00]);
            data[at + 4..at + 32].fill(b' ');
        }
        data[0x3744..0x374F].copy_from_slice(b"For EUROPE.");
        std::fs::write(dir.join("track01.iso"), &data).unwrap();
        std::fs::write(dir.join("disc.gdi"), "1
1 0 4 2048 track01.iso 0
").unwrap();
        let mut sys = Sys::new();
        sys.gd.disc = Some(Disc::open(&dir.join("disc.gdi")).unwrap());
        let read = |sys: &mut Sys| sys.gd.read_sectors(150, 20).unwrap();
        assert!(read(&mut sys) == data, "off: the disc as it is");
        sys.gd.region_free = true;
        let got = read(&mut sys);
        assert_eq!(&got[0x30..0x38], b"JUE     ");
        assert_eq!(&got[0x3704..0x3720], b"For JAPAN,TAIWAN,PHILIPINES.");
        assert_eq!(&got[0x3724..0x3740], b"For USA and CANADA.         ");
        assert_eq!(&got[0x3744..0x3760], b"For EUROPE.                 ");
        assert_eq!(&got[0x3700..0x3704], &[0x0E, 0xA0, 0x09, 0x00], "branches kept");
        let changed: Vec<usize> = (0..data.len()).filter(|&i| got[i] != data[i]).collect();
        assert!(
            changed.iter().all(|&i| (0x30..0x33).contains(&i) || (0x3704..0x3740).contains(&i)),
            "only the region marks change"
        );
        // A read that starts inside the bootstrap is patched the same way.
        let part = sys.gd.read_sectors(150 + 6, 1).unwrap();
        assert_eq!(&part[0x704..0x720], b"For JAPAN,TAIWAN,PHILIPINES.");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn factory_flash_holds_region_language_then_broadcast() {
        // Dino Crisis (USA) reads the broadcast byte at 0x1A004 itself:
        // '0' NTSC, '1' PAL. It used to hold the language and the game
        // ran in PAL (625 lines, 50 Hz).
        let f = build_flash(Region::Usa, false);
        assert_eq!(&f[0x1A000..0x1A005], b"00110");
        let f = build_flash(Region::Europe, true);
        assert_eq!(&f[0x1A000..0x1A005], b"00211");
        // Japanese discs: a Japanese console, English by default.
        let f = build_flash(Region::Japan, false);
        assert_eq!(&f[0x1A000..0x1A005], b"00010");
    }

    /// The built-in flash says English for every region; a chosen
    /// language reaches both places games read (the factory byte, which
    /// SYSINFO hands out too, and the settings block, CRC intact).
    #[test]
    fn system_language_is_english_and_can_be_chosen() {
        let settings_lang = |f: &[u8]| {
            let b = &f[0x1C040..0x1C080];
            assert_eq!(u16::from_le_bytes([b[0], b[1]]), 5);
            assert_eq!(flash_crc(&b[..62]), u16::from_le_bytes([b[62], b[63]]), "CRC");
            b[7]
        };
        for r in [Region::Japan, Region::Usa, Region::Europe] {
            let mut f = build_flash(r, false);
            assert_eq!(f[0x1A003], b'1');
            assert_eq!(settings_lang(&f), LANG_ENGLISH);
            assert!(set_flash_language(&mut f, 2, true));
            assert_eq!(f[0x1A003], b'2');
            assert_eq!(settings_lang(&f), 2);
            assert_eq!(f[0x1A002], build_flash(r, false)[0x1A002], "region kept");
        }
        let mut f = build_flash(Region::Usa, false);
        assert!(set_flash_language(&mut f, LANG_JAPANESE, false));
        assert_eq!(f[0x1A003], b'1', "factory byte left alone");
        assert_eq!(settings_lang(&f), 0);
        assert!(!set_flash_language(&mut f, 6, true));
    }
}
