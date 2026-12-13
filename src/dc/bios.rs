//! The optional real-BIOS start-up: the console's own boot ROM (2 MiB)
//! and its flash (128 KiB), supplied by the user. The boot ROM runs as a
//! black box: it drives the GD-ROM through the drive's registers (ATA /
//! packet interface), not through the system calls the built-in start-up
//! answers. The flash is a copy: writes change it in memory and the
//! caller persists it (`Dreamcast::flash`, `take_flash_dirty`), never
//! the user's original file.

use std::path::Path;

pub use super::bus::{FLASH_SIZE, ROM_SIZE};

/// File names in the BIOS folder (any case).
pub const BOOT_FILE: &str = "dc_boot.bin";
pub const FLASH_FILE: &str = "dc_flash.bin";

#[derive(Clone)]
pub struct Bios {
    pub boot: Vec<u8>,
    pub flash: Vec<u8>,
}

impl Bios {
    pub fn new(boot: Vec<u8>, flash: Vec<u8>) -> Result<Bios, String> {
        if boot.len() != ROM_SIZE {
            return Err(format!(
                "{BOOT_FILE} must be {} bytes (this one has {})",
                ROM_SIZE,
                boot.len()
            ));
        }
        if flash.len() != FLASH_SIZE {
            return Err(format!(
                "{FLASH_FILE} must be {} bytes (this one has {})",
                FLASH_SIZE,
                flash.len()
            ));
        }
        Ok(Bios { boot, flash })
    }

    /// `dir`'s file named `name`, matched without regard to case.
    pub fn find(dir: &Path, name: &str) -> Option<std::path::PathBuf> {
        std::fs::read_dir(dir)
            .ok()?
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .find(|p| {
                p.is_file()
                    && p.file_name()
                        .is_some_and(|n| n.to_string_lossy().eq_ignore_ascii_case(name))
            })
    }

    /// Both files from a folder. `flash_override` replaces the folder's
    /// flash (the user's saved copy, when there is one).
    pub fn from_dir(dir: &Path, flash_override: Option<Vec<u8>>) -> Result<Bios, String> {
        let boot = Self::find(dir, BOOT_FILE)
            .ok_or_else(|| format!("{BOOT_FILE} not found in {}", dir.display()))?;
        let boot = std::fs::read(&boot).map_err(|e| format!("{}: {e}", boot.display()))?;
        let flash = match flash_override {
            Some(f) => f,
            None => {
                let p = Self::find(dir, FLASH_FILE)
                    .ok_or_else(|| format!("{FLASH_FILE} not found in {}", dir.display()))?;
                std::fs::read(&p).map_err(|e| format!("{}: {e}", p.display()))?
            }
        };
        Self::new(boot, flash)
    }

    /// Both files are present in `dir` with the right sizes.
    pub fn present(dir: &Path) -> bool {
        let ok = |name: &str, size: usize| {
            Self::find(dir, name)
                .and_then(|p| std::fs::metadata(p).ok())
                .is_some_and(|m| m.len() == size as u64)
        };
        ok(BOOT_FILE, ROM_SIZE) && ok(FLASH_FILE, FLASH_SIZE)
    }
}

/// The flash chip's command interface (JEDEC-style unlock cycles at
/// 0x5555 / 0x2AAA): program a byte (bits can only go from 1 to 0),
/// erase a sector or the chip. Sectors: 64 + 32 + 8 + 8 + 16 KiB (the
/// partition boundaries of the console's flash).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum FlashCmd {
    #[default]
    Idle,
    Unlock1,
    Unlock2,
    Program,
    Erase1,
    Erase2,
    Erase3,
}

fn sector_of(a: usize) -> (usize, usize) {
    match a {
        0x00000..=0x0FFFF => (0x00000, 0x10000),
        0x10000..=0x17FFF => (0x10000, 0x8000),
        0x18000..=0x19FFF => (0x18000, 0x2000),
        0x1A000..=0x1BFFF => (0x1A000, 0x2000),
        _ => (0x1C000, 0x4000),
    }
}

/// One byte written to the flash at offset `a`; returns true when the
/// contents changed.
pub fn flash_write(state: &mut FlashCmd, flash: &mut [u8], a: usize, v: u8) -> bool {
    let a = a & (FLASH_SIZE - 1);
    let k = a & 0x7FFF;
    use FlashCmd::*;
    let (next, changed) = match (*state, k, v) {
        (Program, _, _) => {
            let old = flash[a];
            flash[a] &= v;
            (Idle, flash[a] != old)
        }
        (_, _, 0xF0) => (Idle, false),
        (Idle, 0x5555, 0xAA) => (Unlock1, false),
        (Unlock1, 0x2AAA, 0x55) => (Unlock2, false),
        (Unlock2, 0x5555, 0xA0) => (Program, false),
        (Unlock2, 0x5555, 0x80) => (Erase1, false),
        (Erase1, 0x5555, 0xAA) => (Erase2, false),
        (Erase2, 0x2AAA, 0x55) => (Erase3, false),
        (Erase3, 0x5555, 0x10) => {
            flash.fill(0xFF);
            (Idle, true)
        }
        (Erase3, _, 0x30) => {
            let (s, n) = sector_of(a);
            flash[s..s + n].fill(0xFF);
            (Idle, true)
        }
        _ => (Idle, false),
    };
    *state = next;
    changed
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dc::Dreamcast;
    use crate::dc::bus::Sys;
    use crate::dc::disc::Disc;
    use aruangen_sh4::Bus;

    fn temp_dir(tag: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("aruangen_bios_{tag}_{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    /// A one-track disc in the high-density area whose first sector is
    /// a bootstrap header (IP.BIN), 32 sectors.
    fn stub_disc(tag: &str) -> Disc {
        stub_disc_with_peripherals(tag, b"0000000")
    }

    fn stub_disc_with_peripherals(tag: &str, peripherals: &[u8; 7]) -> Disc {
        let dir = temp_dir(tag);
        let mut data = vec![0u8; 32 * 2048];
        data[..16].copy_from_slice(b"SEGA SEGAKATANA ");
        data[0x38..0x3F].copy_from_slice(peripherals);
        data[0x80..0x84].copy_from_slice(b"STUB");
        for (i, b) in data.iter_mut().enumerate().skip(2048) {
            *b = (i / 2048) as u8;
        }
        std::fs::write(dir.join("track03.iso"), data).unwrap();
        std::fs::write(dir.join("disc.gdi"), "1\n3 45000 4 2048 track03.iso 0\n").unwrap();
        Disc::open(&dir.join("disc.gdi")).unwrap()
    }

    /// Real BIOS: the flash is the console's own; `set_language` (an
    /// override chosen by the user) changes only the settings block in
    /// memory, keeps the factory data and does not mark the flash as
    /// written (the user's saved copy keeps the BIOS's own setting).
    /// Without an override nothing is touched.
    #[test]
    fn bios_mode_keeps_its_language_unless_overridden() {
        let mut flash = crate::dc::hle::build_flash(crate::dc::hle::Region::Usa, false);
        crate::dc::hle::set_flash_language(&mut flash, 4, true); // Spanish console
        let boot = vec![0x09u8; ROM_SIZE];
        let bios = Bios::new(boot.clone(), flash.clone()).unwrap();
        let dc = Dreamcast::with_disc_and_bios(stub_disc("lang0"), bios).unwrap();
        assert_eq!(dc.flash(), &flash[..], "no override: the BIOS's flash as it is");
        let bios = Bios::new(boot, flash.clone()).unwrap();
        let mut dc = Dreamcast::with_disc_and_bios(stub_disc("lang1"), bios).unwrap();
        assert!(dc.set_language(crate::dc::hle::LANG_ENGLISH));
        assert_eq!(dc.flash()[0x1A003], b'4', "factory byte kept");
        assert_eq!(dc.flash()[0x1C040 + 7], 1, "settings block overridden");
        assert!(!dc.take_flash_dirty(), "not written to the saved copy");
    }

    #[test]
    fn bios_files_are_found_in_any_case_and_size_checked() {
        let dir = temp_dir("files");
        assert!(!Bios::present(&dir));
        std::fs::write(dir.join("DC_BOOT.BIN"), vec![0u8; ROM_SIZE]).unwrap();
        std::fs::write(dir.join("Dc_Flash.bin"), vec![0xFFu8; FLASH_SIZE]).unwrap();
        assert!(Bios::present(&dir));
        let b = Bios::from_dir(&dir, None).unwrap();
        assert_eq!((b.boot.len(), b.flash.len()), (ROM_SIZE, FLASH_SIZE));
        // The user's saved flash replaces the folder's.
        let b = Bios::from_dir(&dir, Some(vec![0x12; FLASH_SIZE])).unwrap();
        assert_eq!(b.flash[0], 0x12);
        std::fs::write(dir.join("DC_BOOT.BIN"), vec![0u8; 1000]).unwrap();
        assert!(!Bios::present(&dir));
        assert!(Bios::from_dir(&dir, None).is_err());
    }

    #[test]
    fn flash_takes_program_and_erase_commands() {
        let mut f = vec![0xFFu8; FLASH_SIZE];
        let mut st = FlashCmd::Idle;
        let cmd = |st: &mut FlashCmd, f: &mut Vec<u8>, seq: &[(usize, u8)]| {
            let mut changed = false;
            for &(a, v) in seq {
                changed |= flash_write(st, f, a, v);
            }
            changed
        };
        // A plain write changes nothing.
        assert!(!cmd(&mut st, &mut f, &[(0x1C000, 0x00)]));
        assert_eq!(f[0x1C000], 0xFF);
        // Program: bits only go from 1 to 0.
        let prog = |a: usize, v: u8| [(0x5555, 0xAA), (0x2AAA, 0x55), (0x5555, 0xA0), (a, v)];
        assert!(cmd(&mut st, &mut f, &prog(0x1C000, 0x5A)));
        assert_eq!(f[0x1C000], 0x5A);
        cmd(&mut st, &mut f, &prog(0x1C000, 0xF0));
        assert_eq!(f[0x1C000], 0x50);
        cmd(&mut st, &mut f, &prog(0x1A000, 0x00));
        // Sector erase of 0x1C000-0x1FFFF leaves the 0x1A000 sector alone.
        let erase = [
            (0x5555, 0xAA),
            (0x2AAA, 0x55),
            (0x5555, 0x80),
            (0x5555, 0xAA),
            (0x2AAA, 0x55),
            (0x1C000, 0x30),
        ];
        assert!(cmd(&mut st, &mut f, &erase));
        assert_eq!(f[0x1C000], 0xFF);
        assert_eq!(f[0x1A000], 0x00);
    }

    #[test]
    fn boot_rom_runs_from_the_reset_vector_and_writes_the_flash() {
        // A tiny hand-written boot program (no real BIOS):
        //   mov.l @(lit0),r1 ; r1 = 0xA0200000 + 0x5555 (flash)
        //   ... program 0x77 at flash 0x1C010 through the unlock cycles,
        //   then store 0x1234 to RAM 0x8C001000 and sleep.
        let mut boot = vec![0x09u8, 0x00].repeat(ROM_SIZE / 2); // nop
        let code: &[u16] = &[
            0xD107, // mov.l @(7*4+4,pc),r1  -> 0xA0205555
            0xD208, // mov.l ...,r2 -> 0xA0202AAA
            0xD308, // mov.l ...,r3 -> 0xA021C010
            0xE0AA, // mov #0xAA,r0
            0x2100, // mov.b r0,@r1
            0xE055, // mov #0x55,r0
            0x2200, // mov.b r0,@r2
            0xE0A0, // mov #0xA0,r0
            0x2100, // mov.b r0,@r1
            0xE077, // mov #0x77,r0
            0x2300, // mov.b r0,@r3
            0xD405, // mov.l ...,r4 -> 0x8C001000
            0x950A, // mov.w @(0x30),r5 -> 0x1234
            0x2452, // mov.l r5,@r4
            0x001B, // sleep
            0x0009, // nop
        ];
        for (i, op) in code.iter().enumerate() {
            boot[i * 2..i * 2 + 2].copy_from_slice(&op.to_le_bytes());
        }
        // Literal pool at 0x20-0x2F ((pc & !3) + 4 + disp * 4).
        let lits: [(usize, u32); 4] = [
            (0x20, 0xA020_5555),
            (0x24, 0xA020_2AAA),
            (0x28, 0xA021_C010),
            (0x2C, 0x8C00_1000),
        ];
        for (a, v) in lits {
            boot[a..a + 4].copy_from_slice(&v.to_le_bytes());
        }
        // The mov.w at 0x18 reads 0x18 + 4 + 10 * 2 = 0x30.
        boot[0x30..0x32].copy_from_slice(&0x1234u16.to_le_bytes());
        let bios = Bios::new(boot, vec![0xFF; FLASH_SIZE]).unwrap();
        let mut dc = Dreamcast::with_disc_and_bios(stub_disc("boot"), bios).unwrap();
        assert!(dc.bios_mode());
        dc.run_frame();
        assert_eq!(
            dc.flash()[0x1C010],
            0x77,
            "flash programmed by the boot ROM"
        );
        assert!(dc.take_flash_dirty());
        assert!(!dc.take_flash_dirty());
        assert_eq!(dc.sys.ram_read32(0x8C00_1000), 0x1234, "ran to the end");
    }

    #[test]
    fn real_bios_hands_the_disc_program_a_working_drive() {
        let bios = Bios::new(vec![0; ROM_SIZE], vec![0xFF; FLASH_SIZE]).unwrap();
        let mut dc = Dreamcast::with_disc_and_bios(stub_disc("drive"), bios).unwrap();
        dc.sys.write_bytes(0x8C00_8000, b"SEGA SEGAKATANA ");
        dc.sys.ram_write32(0x8C00_00BC, 0x8C00_1234);
        dc.sys.ram_write32(0x8C00_00B8, 0x8C00_5678);
        // A synthetic disc program looping in RAM (bra . / nop).
        dc.sys.ram_write32(0x8C01_0000, 0x0009_AFFE);
        dc.cpu.pc = 0x8C01_0000;
        dc.sys.gd.reads = 17;
        dc.set_region_free(false);
        dc.run_clocks(1000);
        assert_eq!(dc.sys.ram_read32(0x8C00_00BC), 0x8C00_1234);
        dc.set_region_free(true);
        dc.run_clocks(1000);
        assert_eq!(dc.sys.ram_read32(0x8C00_00B8), 0x8C00_5678);
        let state = dc.save_state();
        dc.reset();
        dc.load_state(&state).unwrap();
        for vec in [0x8C00_00BC, 0x8C00_00C0] {
            let addr = dc.sys.ram_read32(vec);
            let op = dc.sys.fetch16(addr & 0x1FFF_FFFF);
            assert!(dc.sys.undefined(addr, op), "game drive vector {vec:X}");
        }
    }

    #[test]
    fn real_bios_cd_uses_vga_only_when_advertised() {
        use crate::dc::bus::{CABLE_RGB, CABLE_VGA};
        for (tag, flags, expected) in [
            ("vga", b"07BBA10", CABLE_VGA),
            ("rgb", b"07BBA00", CABLE_RGB),
        ] {
            let mut disc = stub_disc_with_peripherals(tag, flags);
            disc.gd = false;
            let bios = Bios::new(vec![0; ROM_SIZE], vec![0xFF; FLASH_SIZE]).unwrap();
            let dc = Dreamcast::with_disc_and_bios(disc, bios).unwrap();
            assert_eq!(dc.sys.cable, expected);
        }
    }

    fn multisession_cd(tag: &str) -> Disc {
        let mut d = stub_disc(tag);
        d.gd = false;
        d.gd_like = true;
        let data = &mut d.tracks[0];
        data.number = 2;
        data.lba = 11702;
        let mut audio = data.clone();
        audio.number = 1;
        audio.session = 1;
        audio.audio = true;
        audio.lba = 0;
        d.tracks.insert(0, audio);
        d
    }

    #[test]
    fn real_bios_cd_session_locates_the_bootstrap() {
        let mut sys = Sys::new();
        sys.bios_mode = true;
        sys.gd.disc = Some(multisession_cd("sessions"));
        assert_eq!(sys.gd.disc_type(), 0x80, "game expects GD-ROM");
        assert_eq!(sys.read8(0x005F_708C) & 0xF0, 0x20, "physical CD-ROM XA");
        let mut session = |id: u8| {
            sys.write8(0x005F_709C, 0xA0);
            for word in [0x15, id as u16, 6, 0, 0, 0] {
                sys.write16(0x005F_7080, word);
            }
            let mut r = [0; 6];
            for pair in r.chunks_exact_mut(2) {
                pair.copy_from_slice(&sys.read16(0x005F_7080).to_le_bytes());
            }
            (r[2], u32::from_be_bytes([0, r[3], r[4], r[5]]))
        };
        assert_eq!(session(0), (2, 11702 + 32 + 150));
        assert_eq!(session(1), (1, 150));
        let (track, fad) = session(2);
        assert_eq!((track, fad), (2, 11702 + 150));
        assert_eq!(&sys.gd.read_sectors(fad, 1).unwrap()[..16], b"SEGA SEGAKATANA ");
    }

    #[test]
    fn real_bios_cd_keeps_the_drive_during_loading() {
        let bios = Bios::new(vec![0; ROM_SIZE], vec![0xFF; FLASH_SIZE]).unwrap();
        let mut dc = Dreamcast::with_disc_and_bios(multisession_cd("loader"), bios).unwrap();
        dc.sys.write_bytes(0x8C00_8000, b"SEGA SEGAKATANA ");
        dc.sys.gd.reads = 100;
        dc.sys.ram_write32(0x8C00_00BC, 0x8C00_1234);
        for pc in [0x8CF0_0000, 0x8C01_0000] {
            dc.sys.ram_write32(pc, 0x0009_AFFE); // bra . / nop
            dc.cpu.pc = pc;
            dc.run_clocks(1000);
            assert_eq!(dc.sys.ram_read32(0x8C00_00BC) == 0x8C00_1234, pc == 0x8CF0_0000);
        }
    }

    #[test]
    fn real_bios_reads_the_drive_through_its_registers() {
        // Register-level reads the boot ROM uses (built-in mode never
        // touched them): the data register returns PIO data (it read 0:
        // the soft-reset register was decoded at its offset), the status
        // register carries the disc format, SET_MODE takes its bytes, and
        // a DMA read ends with the drive's interrupt.
        let mut sys = Sys::new();
        sys.gd.disc = Some(stub_disc("regs"));
        sys.bios_mode = true;
        let packet = |sys: &mut Sys, p: [u8; 12], features: u8| {
            sys.write8(0x005F_7084, features);
            sys.write8(0x005F_709C, 0xA0);
            for k in 0..6 {
                sys.write16(0x005F_7080, u16::from_le_bytes([p[2 * k], p[2 * k + 1]]));
            }
        };
        // GD-ROM, standby/pause in the low nibble.
        assert_eq!(sys.read8(0x005F_708C) & 0xF0, 0x80);
        // REQ_MODE, 8 bytes from 0x12: the firmware revision. The page
        // used to hold the maker's name there ("SE      "); the boot ROM
        // polled it (TEST_UNIT / REQ_MODE) and never went on to check
        // the disc (security, table of contents): "Please insert game
        // disc", and games loaded by it fell back to the menu.
        let req = |sys: &mut Sys, off: u8, n: u8| -> Vec<u8> {
            packet(sys, [0x11, 0, off, 0, n, 0, 0, 0, 0, 0, 0, 0], 0);
            (0..n / 2).flat_map(|_| sys.read16(0x005F_7080).to_le_bytes()).collect()
        };
        assert_eq!(req(&mut sys, 0x12, 8), b"Rev 6.43");
        assert_eq!(&req(&mut sys, 0x0A, 8)[..2], b"SE");
        // SET_MODE: 10 bytes out (settings 0-9), then the command is
        // done; REQ_MODE reads them back.
        packet(&mut sys, [0x12, 0, 0, 0, 10, 0, 0, 0, 0, 0, 0, 0], 0);
        assert_eq!(sys.read8(0x005F_709C) & 0x08, 0x08, "wants data");
        for k in 0..5u16 {
            sys.write16(0x005F_7080, 0x0101 * (k + 1));
        }
        assert_eq!(sys.read8(0x005F_709C) & 0x08, 0, "done");
        assert_eq!(req(&mut sys, 0, 10), [1, 1, 2, 2, 3, 3, 4, 4, 5, 5]);
        assert_eq!(req(&mut sys, 0x12, 8), b"Rev 6.43", "strings stay");
        // CD_READ by DMA, one sector at FAD 45151, into RAM 0x0C008000.
        packet(
            &mut sys,
            [0x30, 0x24, 0x00, 0xB0, 0x5F, 0, 0, 0, 0, 0, 1, 0],
            1,
        );
        sys.read8(0x005F_709C); // clear the command interrupt
        assert_eq!(sys.intc.ext & 1, 0);
        sys.write32(0x005F_7404, 0x0C00_8000);
        sys.write32(0x005F_7408, 2048);
        sys.write32(0x005F_740C, 1);
        sys.write32(0x005F_7414, 1);
        sys.write32(0x005F_7418, 1);
        assert_eq!(sys.read8(0x0C00_8000), 1, "sector 1 of the track");
        assert_eq!(sys.intc.ext & 1, 1, "drive interrupt at the end");
    }

    #[test]
    fn port_a_pins_change_under_the_real_bios_only() {
        let mut sys = Sys::new();
        sys.cable = crate::dc::bus::CABLE_RGB;
        let a: Vec<u16> = (0..4)
            .map(|_| sys.port_a_inputs(0x000A_03F8, 0x203) & 3)
            .collect();
        assert!(a.iter().all(|&v| v == a[0]), "built-in mode: fixed {a:?}");
        sys.bios_mode = true;
        let b: Vec<u16> = (0..4)
            .map(|_| sys.port_a_inputs(0x000A_03F8, 0x203) & 3)
            .collect();
        assert_ne!(b[0], b[1], "the boot ROM needs a change: {b:?}");
        assert_eq!(
            sys.port_a_inputs(0x000A_03F8, 0x203) & 0x300,
            0x200,
            "cable bits kept"
        );
    }
}
