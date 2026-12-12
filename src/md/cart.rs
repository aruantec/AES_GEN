//! Cartridges: image loading (raw, SMD-interleaved, zipped), the header
//! at $100, battery SRAM, the serial EEPROM, and the bank-switching
//! boards.
//!
//! Board selection follows what the image itself says:
//! - SRAM / EEPROM from the header's "RA" extra-memory field ($1B0).
//! - The 512 KiB page mapper ($A130F3-$A130FF, Super Street Fighter II's
//!   board) for images larger than the 4 MiB the 68000 can see, or a
//!   system field reading "SEGA SSF".

use std::path::Path;

use aruan_snap::{Reader, Writer};

use super::eeprom::Eeprom;

/// Parsed header fields ($100-$1FF).
#[derive(Clone, Debug, Default)]
pub struct Header {
    pub system: String,
    pub copyright: String,
    pub domestic: String,
    pub overseas: String,
    pub serial: String,
    pub checksum: u16,
    pub io: String,
    pub rom_start: u32,
    pub rom_end: u32,
    pub region: String,
}

/// Region a game was made for, from the header's region field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    /// Japan: NTSC, domestic.
    Japan,
    /// Americas: NTSC, overseas.
    Usa,
    /// Europe: PAL, overseas.
    Europe,
}

impl Header {
    fn parse(rom: &[u8]) -> Header {
        let text = |a: usize, n: usize| -> String {
            rom.get(a..a + n)
                .map(|b| {
                    let s: String = b
                        .iter()
                        .map(|&c| {
                            if (0x20..0x7F).contains(&c) {
                                c as char
                            } else {
                                ' '
                            }
                        })
                        .collect();
                    s.split_whitespace().collect::<Vec<_>>().join(" ")
                })
                .unwrap_or_default()
        };
        let be32 = |a: usize| {
            rom.get(a..a + 4)
                .map(|b| u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
                .unwrap_or(0)
        };
        Header {
            system: text(0x100, 16),
            copyright: text(0x110, 16),
            domestic: text(0x120, 48),
            overseas: text(0x150, 48),
            serial: text(0x180, 14),
            checksum: rom
                .get(0x18E..0x190)
                .map(|b| u16::from_be_bytes([b[0], b[1]]))
                .unwrap_or(0),
            io: text(0x190, 16),
            rom_start: be32(0x1A0),
            rom_end: be32(0x1A4),
            region: rom
                .get(0x1F0..0x1F3)
                .map(|b| {
                    b.iter()
                        .filter(|c| c.is_ascii_alphanumeric())
                        .map(|&c| c as char)
                        .collect()
                })
                .unwrap_or_default(),
        }
    }

    /// The regions the header lists, preferred first: the old letter
    /// codes (J, U, E) or the newer hex digit (bit 0 Japan, bit 2
    /// Americas, bit 3 Europe).
    pub fn regions(&self) -> Vec<Region> {
        let r = self.region.to_ascii_uppercase();
        let mut out = Vec::new();
        let hex = r.len() == 1 && !matches!(r.as_str(), "J" | "U" | "E");
        if hex {
            if let Some(v) = r.chars().next().and_then(|c| c.to_digit(16)) {
                if v & 4 != 0 {
                    out.push(Region::Usa);
                }
                if v & 1 != 0 {
                    out.push(Region::Japan);
                }
                if v & 8 != 0 {
                    out.push(Region::Europe);
                }
            }
        } else {
            for c in r.chars() {
                let reg = match c {
                    'U' | '4' => Region::Usa,
                    'J' => Region::Japan,
                    'E' => Region::Europe,
                    _ => continue,
                };
                if !out.contains(&reg) {
                    out.push(reg);
                }
            }
        }
        out
    }

    /// The game's name: the overseas title, else the domestic one.
    pub fn title(&self) -> &str {
        if self.overseas.is_empty() {
            &self.domestic
        } else {
            &self.overseas
        }
    }
}

/// Which byte lanes battery RAM sits on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lanes {
    /// Both bytes of each word.
    Word,
    /// Even addresses only (upper byte of the word).
    Even,
    /// Odd addresses only (lower byte of the word).
    Odd,
}

/// Battery-backed static RAM.
#[derive(Clone, Debug)]
pub struct Sram {
    pub start: u32,
    pub end: u32,
    pub lanes: Lanes,
    pub mem: Vec<u8>,
}

impl Sram {
    fn new(start: u32, end: u32, lanes: Lanes) -> Sram {
        let span = end.saturating_sub(start) as usize + 1;
        let size = match lanes {
            Lanes::Word => span,
            _ => span.div_ceil(2),
        };
        Sram {
            start,
            end,
            lanes,
            mem: vec![0xFF; size.clamp(1, 0x10_0000)],
        }
    }

    #[inline]
    fn index(&self, addr: u32) -> Option<usize> {
        if addr < self.start || addr > self.end {
            return None;
        }
        let off = (addr - self.start) as usize;
        let i = match self.lanes {
            Lanes::Word => off,
            Lanes::Even if addr & 1 == 0 => off / 2,
            Lanes::Odd if addr & 1 == 1 => off / 2,
            _ => return None,
        };
        (i < self.mem.len()).then_some(i)
    }
}

/// What sits on the cartridge besides the ROM.
pub struct Cart {
    /// The image, padded to a power of two by repeating it (address
    /// lines the board leaves undecoded mirror the chips).
    pub rom: Vec<u8>,
    pub(crate) rom_mask: usize,
    /// The image's real size.
    pub rom_len: usize,
    pub header: Header,
    pub sram: Option<Sram>,
    pub eeprom: Option<Eeprom>,
    /// $A130F1 bit 0: battery RAM visible instead of ROM in its range
    /// (only consulted when the ROM overlaps the RAM window).
    pub sram_enabled: bool,
    /// $A130F1 bit 1: battery RAM write-protected.
    pub sram_protect: bool,
    /// 512 KiB page mapper ($A130F3-$A130FF): `banks[i]` is the page
    /// visible at `i * 512 KiB`. None = plain linear board.
    pub banks: Option<[u8; 8]>,
    /// Battery data changed since the last `nvram()` read.
    pub dirty: bool,
}

pub const ROM_WINDOW: usize = 0x40_0000;

impl Cart {
    /// Load an image file (.md / .gen / .bin / .smd / .32x) or a zip
    /// holding one.
    pub fn load(path: &Path) -> Result<Cart, String> {
        let raw = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let is_zip = crate::archive::is_zip(&raw);
        let data = if is_zip {
            crate::archive::first_image(&raw, &[".md", ".gen", ".bin", ".smd", ".sg", ".32x"])?
        } else {
            raw
        };
        Cart::from_image(data)
    }

    /// Build from image bytes (raw or interleaved; a header-less image is
    /// accepted as raw).
    pub fn from_image(data: Vec<u8>) -> Result<Cart, String> {
        let rom = normalize(data);
        if rom.len() < 0x200 {
            return Err("file too small for a Mega Drive image".into());
        }
        Cart::new(rom)
    }

    pub fn new(rom: Vec<u8>) -> Result<Cart, String> {
        let header = Header::parse(&rom);
        let rom_len = rom.len();
        let size = rom_len.next_power_of_two().max(0x200);
        let mut padded = rom;
        let n = padded.len();
        padded.resize(size, 0);
        for i in n..size {
            padded[i] = padded[i % n];
        }
        let (sram, eeprom) = memory_from_header(&padded, rom_len);
        let mapper = rom_len > ROM_WINDOW || header.system.starts_with("SEGA SSF");
        Ok(Cart {
            rom_mask: size - 1,
            rom: padded,
            rom_len,
            header,
            sram,
            eeprom,
            sram_enabled: false,
            sram_protect: false,
            banks: mapper.then_some([0, 1, 2, 3, 4, 5, 6, 7]),
            dirty: false,
        })
    }

    /// Battery RAM answers at `addr` right now.
    #[inline]
    fn sram_live(&self, addr: u32) -> bool {
        match &self.sram {
            Some(s) if addr | 1 >= s.start && addr & !1 <= s.end => {
                // Boards whose ROM ends below the RAM window show the RAM
                // all the time; larger ones need the $A130F1 switch.
                (self.rom_len as u32) <= s.start || self.sram_enabled
            }
            _ => false,
        }
    }

    #[inline]
    fn rom_addr(&self, addr: u32) -> usize {
        match &self.banks {
            Some(b) => (b[(addr as usize >> 19) & 7] as usize) << 19 | (addr as usize & 0x7FFFF),
            None => addr as usize,
        }
    }

    /// A ROM word as mapped now (no battery RAM / EEPROM involved).
    #[inline]
    pub fn peek16(&self, addr: u32) -> u16 {
        let a = self.rom_addr(addr) & self.rom_mask & !1;
        u16::from_be_bytes([self.rom[a], self.rom[a + 1]])
    }

    /// Word read from the cartridge area ($000000-$3FFFFF).
    #[inline]
    pub fn read16(&mut self, addr: u32) -> u16 {
        if let Some(e) = &self.eeprom {
            if e.covers(addr) {
                let b = e.read(addr | 1) as u16;
                return b | b << 8;
            }
        }
        if self.sram.is_some() && self.sram_live(addr) {
            let hi = self.read_sram(addr & !1);
            let lo = self.read_sram(addr | 1);
            return (hi as u16) << 8 | lo as u16;
        }
        let a = self.rom_addr(addr) & self.rom_mask & !1;
        u16::from_be_bytes([self.rom[a], self.rom[a + 1]])
    }

    #[inline]
    pub fn read8(&mut self, addr: u32) -> u8 {
        if let Some(e) = &self.eeprom {
            if e.covers(addr) {
                return e.read(addr);
            }
        }
        if self.sram.is_some() && self.sram_live(addr) {
            return self.read_sram(addr);
        }
        self.rom[self.rom_addr(addr) & self.rom_mask]
    }

    fn read_sram(&self, addr: u32) -> u8 {
        let s = self.sram.as_ref().unwrap();
        match s.index(addr) {
            Some(i) => s.mem[i],
            // The lane the chip is not wired to floats.
            None => 0xFF,
        }
    }

    pub fn write8(&mut self, addr: u32, v: u8) {
        if let Some(e) = &mut self.eeprom {
            if e.covers(addr) {
                if e.write(addr, v) {
                    self.dirty = true;
                }
                return;
            }
        }
        if self.sram.is_some() && self.sram_live(addr) && !self.sram_protect {
            let s = self.sram.as_mut().unwrap();
            if let Some(i) = s.index(addr) {
                if s.mem[i] != v {
                    s.mem[i] = v;
                    self.dirty = true;
                }
            }
        }
    }

    pub fn write16(&mut self, addr: u32, v: u16) {
        if let Some(e) = &self.eeprom {
            if e.covers(addr) || e.covers(addr | 1) {
                self.write8(addr | 1, v as u8);
                return;
            }
        }
        self.write8(addr, (v >> 8) as u8);
        self.write8(addr | 1, v as u8);
    }

    /// $A130xx board registers (byte writes to odd addresses).
    pub fn write_reg(&mut self, addr: u32, v: u8) {
        match addr & 0xFF {
            0xF1 => {
                self.sram_enabled = v & 1 != 0;
                self.sram_protect = v & 2 != 0;
            }
            r @ 0xF3..=0xFF if r & 1 == 1 => {
                if let Some(b) = &mut self.banks {
                    let i = ((r - 0xF1) / 2) as usize;
                    let pages = (self.rom.len() >> 19).max(1);
                    b[i] = (v as usize % pages.next_power_of_two()) as u8;
                    // Page 0 is fixed: the vectors must stay put.
                    b[0] = 0;
                }
            }
            _ => {}
        }
    }

    /// The battery data, None without battery memory.
    pub fn nvram(&self) -> Option<Vec<u8>> {
        if let Some(e) = &self.eeprom {
            return Some(e.mem.clone());
        }
        self.sram.as_ref().map(|s| s.mem.clone())
    }

    pub fn set_nvram(&mut self, data: &[u8]) {
        if let Some(e) = &mut self.eeprom {
            let n = data.len().min(e.mem.len());
            e.mem[..n].copy_from_slice(&data[..n]);
        } else if let Some(s) = &mut self.sram {
            let n = data.len().min(s.mem.len());
            s.mem[..n].copy_from_slice(&data[..n]);
        }
        self.dirty = false;
    }

    pub fn reset(&mut self) {
        self.sram_enabled = false;
        self.sram_protect = false;
        if let Some(b) = &mut self.banks {
            *b = [0, 1, 2, 3, 4, 5, 6, 7];
        }
        if let Some(e) = &mut self.eeprom {
            e.reset_lines();
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.bool(self.sram_enabled);
        w.bool(self.sram_protect);
        w.bool(self.banks.is_some());
        w.bytes(&self.banks.unwrap_or_default());
        w.bytes(self.sram.as_ref().map(|s| &s.mem[..]).unwrap_or(&[]));
        w.bool(self.eeprom.is_some());
        if let Some(e) = &self.eeprom {
            e.save(w);
        }
    }

    pub fn load_state(&mut self, r: &mut Reader) -> Result<(), String> {
        self.sram_enabled = r.bool()?;
        self.sram_protect = r.bool()?;
        let has_banks = r.bool()?;
        let banks = r.bytes()?;
        if has_banks != self.banks.is_some() || banks.len() != 8 {
            return Err("savestate is for another cartridge board".into());
        }
        if let Some(b) = &mut self.banks {
            b.copy_from_slice(&banks);
        }
        let sram = r.bytes()?;
        match &mut self.sram {
            Some(s) if s.mem.len() == sram.len() => s.mem.copy_from_slice(&sram),
            None if sram.is_empty() => {}
            _ => return Err("savestate battery RAM size mismatch".into()),
        }
        let has_e = r.bool()?;
        match (&mut self.eeprom, has_e) {
            (Some(e), true) => e.load(r)?,
            (None, false) => {}
            _ => return Err("savestate is for another cartridge board".into()),
        }
        Ok(())
    }
}

/// Battery memory from the header's "RA" field: type byte $1B2, start
/// $1B4, end $1B8. Bit 6 of the type = battery-backed; bits 4-3 = byte
/// lanes (00 word, 10 even, 11 odd, 01 = serial EEPROM).
fn memory_from_header(rom: &[u8], rom_len: usize) -> (Option<Sram>, Option<Eeprom>) {
    if rom.len() < 0x1BC || &rom[0x1B0..0x1B2] != b"RA" {
        return (None, None);
    }
    let kind = rom[0x1B2];
    let be32 = |a: usize| u32::from_be_bytes([rom[a], rom[a + 1], rom[a + 2], rom[a + 3]]);
    let (start, end) = (be32(0x1B4) & 0xFF_FFFF, be32(0x1B8) & 0xFF_FFFF);
    // Lane bits 01 (type $E8; the following byte is $40 or $20) mark a
    // serial EEPROM, as does a window of a single byte.
    if kind & 0x18 == 0x08 || (kind & 0x40 != 0 && start == end) {
        return (None, Some(Eeprom::sega(start.min(end))));
    }
    if kind & 0x40 == 0 && kind & 0xA0 != 0xA0 {
        return (None, None);
    }
    // Implausible windows (inside the 68000's RAM or I/O space) are
    // header garbage, not a chip.
    if !(0x20_0000..0x40_0000).contains(&start) || end < start || end >= 0x40_0000 {
        // Some boards leave the window empty but still declare RAM;
        // the standard place is $200001-$203FFF on odd bytes.
        if kind & 0x40 != 0 && rom_len <= 0x20_0000 {
            return (Some(Sram::new(0x20_0001, 0x20_3FFF, Lanes::Odd)), None);
        }
        return (None, None);
    }
    let lanes = match (kind >> 3) & 3 {
        2 => Lanes::Even,
        3 => Lanes::Odd,
        _ => {
            // A word-wide declaration with an odd start is the usual
            // odd-lane board written loosely.
            if start & 1 == 1 && end & 1 == 1 {
                Lanes::Odd
            } else {
                Lanes::Word
            }
        }
    };
    (Some(Sram::new(start, end, lanes)), None)
}

/// Undo SMD (16 KiB blocks of odd bytes then even bytes, after a 512
/// byte header) or whole-file interleaving when the plain image does not
/// carry the console signature.
fn normalize(data: Vec<u8>) -> Vec<u8> {
    let signed =
        |d: &[u8]| d.len() > 0x104 && (&d[0x100..0x104] == b"SEGA" || &d[0x101..0x105] == b"SEGA");
    if signed(&data) {
        return data;
    }
    if data.len() > 512 && (data.len() - 512) % 0x4000 == 0 {
        let body = &data[512..];
        let mut out = vec![0u8; body.len()];
        for (b, blk) in body.chunks(0x4000).enumerate() {
            let base = b * 0x4000;
            for i in 0..0x2000 {
                out[base + 2 * i + 1] = blk[i];
                out[base + 2 * i] = blk[0x2000 + i];
            }
        }
        if signed(&out) {
            return out;
        }
    }
    if data.len() % 2 == 0 {
        let half = data.len() / 2;
        let mut out = vec![0u8; data.len()];
        for i in 0..half {
            out[2 * i + 1] = data[i];
            out[2 * i] = data[half + i];
        }
        if signed(&out) {
            return out;
        }
    }
    data
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(size: usize) -> Vec<u8> {
        let mut r = vec![0u8; size];
        r[0x100..0x110].copy_from_slice(b"SEGA MEGA DRIVE ");
        for (i, b) in r.iter_mut().enumerate().skip(0x200) {
            *b = (i >> 9) as u8;
        }
        r
    }

    #[test]
    fn smd_images_are_deinterleaved() {
        let plain = image(0x8000);
        let mut smd = vec![0u8; 512];
        for blk in plain.chunks(0x4000) {
            let odd: Vec<u8> = blk.iter().skip(1).step_by(2).copied().collect();
            let even: Vec<u8> = blk.iter().step_by(2).copied().collect();
            smd.extend_from_slice(&odd);
            smd.extend_from_slice(&even);
        }
        assert_eq!(normalize(smd), plain);
    }

    #[test]
    fn odd_lane_sram_from_header() {
        let mut r = image(0x10_0000);
        r[0x1B0..0x1BC].copy_from_slice(&[
            b'R', b'A', 0xF8, 0x20, 0x00, 0x20, 0x00, 0x01, 0x00, 0x20, 0x3F, 0xFF,
        ]);
        let mut c = Cart::new(r).unwrap();
        let s = c.sram.as_ref().unwrap();
        assert_eq!((s.lanes, s.mem.len()), (Lanes::Odd, 0x2000));
        // 1 MiB ROM: the RAM window is always visible.
        c.write8(0x20_0001, 0x5A);
        c.write8(0x20_0000, 0x11); // the unwired even lane
        assert_eq!(c.read8(0x20_0001), 0x5A);
        assert_eq!(c.read16(0x20_0000), 0xFF5A);
        assert!(c.dirty);
        c.write_reg(0xA1_30F1, 3); // write-protect
        c.write8(0x20_0001, 0x00);
        assert_eq!(c.read8(0x20_0001), 0x5A);
    }

    #[test]
    fn large_rom_needs_the_sram_switch() {
        let mut r = image(0x40_0000);
        r[0x1B0..0x1BC].copy_from_slice(&[
            b'R', b'A', 0xF8, 0x20, 0x00, 0x20, 0x00, 0x01, 0x00, 0x20, 0x3F, 0xFF,
        ]);
        let mut c = Cart::new(r).unwrap();
        let rom_byte = c.rom[0x20_0001];
        assert_eq!(c.read8(0x20_0001), rom_byte);
        c.write_reg(0xA1_30F1, 1);
        c.write8(0x20_0001, 0x77);
        assert_eq!(c.read8(0x20_0001), 0x77);
        c.write_reg(0xA1_30F1, 0);
        assert_eq!(c.read8(0x20_0001), rom_byte);
    }

    #[test]
    fn page_mapper_switches_512k_pages() {
        let r = image(0x50_0000);
        let mut c = Cart::new(r).unwrap();
        assert!(c.banks.is_some());
        let page = |n: usize| ((n * 0x80000 + 0x200) >> 9) as u8;
        assert_eq!(c.read8(0x08_0200), page(1));
        c.write_reg(0xA1_30F3, 9); // page 9 into slot 1
        assert_eq!(c.read8(0x08_0200), page(9));
        c.write_reg(0xA1_30FF, 8); // slot 7
        assert_eq!(c.read8(0x38_0200), page(8));
        c.reset();
        assert_eq!(c.read8(0x08_0200), page(1));
    }

    #[test]
    fn eeprom_from_header_lane_bits() {
        for (b3, start, end) in [
            (0x40u8, 0x20_0001u32, 0x20_0001u32),
            (0x20, 0x20_0001, 0x20_0001),
        ] {
            let mut r = image(0x10_0000);
            r[0x1B0..0x1B4].copy_from_slice(&[b'R', b'A', 0xE8, b3]);
            r[0x1B4..0x1B8].copy_from_slice(&start.to_be_bytes());
            r[0x1B8..0x1BC].copy_from_slice(&end.to_be_bytes());
            let c = Cart::new(r).unwrap();
            assert!(c.eeprom.is_some() && c.sram.is_none(), "type E8 {b3:02X}");
        }
    }

    #[test]
    fn header_regions() {
        let mut h = Header::default();
        h.region = "JUE".into();
        assert_eq!(
            h.regions(),
            vec![Region::Japan, Region::Usa, Region::Europe]
        );
        h.region = "E".into();
        assert_eq!(h.regions(), vec![Region::Europe]);
        h.region = "4".into();
        assert_eq!(h.regions(), vec![Region::Usa]);
        h.region = "8".into();
        assert_eq!(h.regions(), vec![Region::Europe]);
        h.region = "5".into();
        assert_eq!(h.regions(), vec![Region::Usa, Region::Japan]);
    }
}
