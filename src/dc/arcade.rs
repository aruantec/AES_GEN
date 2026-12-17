//! G1 cartridge boards. The archive container stays with the host. Only
//! game sockets are requested, even in sets containing system firmware.
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Board {
    Atomiswave,
    Naomi,
}

#[derive(Clone)]
pub struct Cart {
    pub board: Board,
    pub(super) rom: Arc<Vec<u8>>,
    pub(super) id: u64,
}

const M: usize = 1 << 20;

fn word(data: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(data[at..at + 4].try_into().unwrap())
}

// Word-address wiring and four independent substitution groups for
// 0001a1e8. Derived from repeated padding, numeric tables and header
// fields observed in the program ROM. Each socket begins on a period.
fn decode(data: &mut [u8]) {
    let mut keys = Vec::with_capacity(65536);
    let mut table = Vec::with_capacity(65536);
    for n in 0..=u16::MAX {
        let mut key = 0u16;
        for (i, bit) in [8, 4, 13, 10, 15, 9, 11, 1, 3, 6, 0, 2, 7, 14, 12, 5]
            .iter()
            .enumerate()
        {
            key |= ((n >> i) & 1) << bit;
        }
        keys.push(key);
        let gather = |mut mask: u16| {
            let mut index = 0usize;
            let mut bit = 1;
            while mask != 0 {
                if n & (mask & mask.wrapping_neg()) != 0 {
                    index |= bit;
                }
                mask &= mask - 1;
                bit <<= 1;
            }
            index
        };
        let a = [
            11, 2, 5, 1, 14, 15, 31, 0, 8, 7, 10, 26, 27, 4, 3, 18, 6, 23, 21, 17, 22, 9, 16, 29,
            25, 28, 20, 19, 30, 24, 12, 13,
        ];
        let b = [13, 4, 5, 2, 12, 3, 0, 14, 9, 11, 6, 10, 8, 15, 1, 7];
        let c = [1, 8, 11, 9, 12, 0, 4, 6, 13, 7, 3, 10, 15, 5, 14, 2];
        let d = [3u16, 5, 0, 6, 2, 1, 4, 7];
        table.push(
            a[gather(0x058a)]
                | b[gather(0x0834)] << 5
                | c[gather(0x9041)] << 9
                | d[gather(0x6200)] << 13,
        );
    }
    for (i, bytes) in data.chunks_exact_mut(2).enumerate() {
        let code = u16::from_le_bytes([bytes[0], bytes[1]]) ^ keys[i & 65535];
        bytes.copy_from_slice(&table[code as usize].to_le_bytes());
    }
}

/// Identify a library entry without inflating the large data sockets.
pub fn header_title(header: &mut [u8]) -> Option<String> {
    if header.len() < 80 {
        return None;
    }
    if !header.starts_with(b"NAOMI   ") && !header.starts_with(b"SYSTEM_X_APP") {
        decode(&mut header[..80]);
        if !header.starts_with(b"SYSTEM_X_APP") {
            return None;
        }
    }
    let title = String::from_utf8_lossy(&header[48..80])
        .trim_matches(char::from(0))
        .trim()
        .to_owned();
    (!title.is_empty()).then_some(title)
}

impl Cart {
    pub(super) fn m2_key(&self) -> Option<u32> {
        // IC42 is separate from the ROM. Match the exact program fingerprint.
        // Board inventory: https://citylan.it/index.php/Naomi_-_Chihiro_-_Triforce
        match (self.board, self.id) {
            (Board::Naomi, 0x5ad1_71e3_cf97_5725) => Some(0x0007_c010), // EPR-23689, 317-5073-COM
            (Board::Naomi, 0x16dc_4284_f26f_3c2b) => Some(0x000b_8dc0), // EPR-23127, 317-5054-COM
            _ => None,
        }
    }

    pub fn open(
        names: &[String],
        mut read: impl FnMut(usize) -> Result<Vec<u8>, String>,
    ) -> Result<Self, String> {
        let socket = |s: usize, directory: &str| {
            let suffix = format!(".ic{s}");
            names
                .iter()
                .enumerate()
                .filter(|(_, name)| name.to_ascii_lowercase().ends_with(&suffix))
                .min_by_key(|(_, name)| {
                    let folder = name.rsplit_once(['/', '\\']).map_or("", |(dir, _)| dir);
                    (folder != directory, !folder.is_empty())
                })
                .map(|(index, _)| index)
        };
        let (board, program, first, base) = if let Some(i) = socket(22, "") {
            (Board::Naomi, i, 1, 8 * M)
        } else if let Some(i) = socket(18, "") {
            (Board::Atomiswave, i, 11, 16 * M)
        } else {
            return Err("Missing NAOMI IC22 or Atomiswave IC18 game program".into());
        };
        // Merged sets can include a clone's IC1 before the parent's IC1.
        let directory = names[program].rsplit_once(['/', '\\']).map_or("", |(dir, _)| dir);
        let socket = |s| socket(s, directory);
        let mut rom = read(program)?;
        if !(0x500..=8 * M).contains(&rom.len()) {
            return Err("Invalid game program size".into());
        }
        let encrypted = board == Board::Atomiswave && !rom.starts_with(b"SYSTEM_X_APP");
        if encrypted {
            decode(&mut rom);
        }
        let valid = match board {
            Board::Naomi => rom.starts_with(b"NAOMI   "),
            Board::Atomiswave => rom.starts_with(b"SYSTEM_X_APP"),
        };
        if !valid {
            return Err(format!(
                "Unrecognized {board:?} header or unsupported cartridge key"
            ));
        }
        let id = rom.iter().fold(0xcbf29ce484222325u64, |v, &b| {
            (v ^ b as u64).wrapping_mul(0x100000001b3)
        });
        rom.resize(base, 0xff);
        let end = if board == Board::Naomi { 17 } else { 18 };
        let mut chip_size = 16 * M;
        for i in first..end {
            let Some(index) = socket(i) else {
                if i == first || (i + 1..end).any(|s| socket(s).is_some()) {
                    return Err(format!("Missing game data IC{i}"));
                }
                break;
            };
            let mut data = read(index)?;
            if board == Board::Naomi && i == first && data.len() == 8 * M {
                chip_size = 8 * M;
            }
            if data.len() != chip_size {
                return Err(format!("Unsupported IC{i} size"));
            }
            if encrypted {
                decode(&mut data);
            }
            rom.extend(data);
        }
        Ok(Self {
            board,
            rom: Arc::new(rom),
            id,
        })
    }

    pub(super) fn boot(&self, sys: &mut super::bus::Sys) -> Result<(String, u32), String> {
        let r = &self.rom;
        let mut segments = Vec::new();
        let (title, pc) = match self.board {
            Board::Atomiswave => {
                segments.push((word(r, 96), word(r, 100), word(r, 104)));
                (&r[48..80], word(r, 108))
            }
            Board::Naomi => {
                for i in (0x360..0x3c0).step_by(12) {
                    if word(r, i) == u32::MAX {
                        break;
                    }
                    segments.push((word(r, i), word(r, i + 4), word(r, i + 8)));
                }
                (&r[48..80], word(r, 0x420))
            }
        };
        let mut executable = false;
        for (src, dst, size) in segments {
            let addr = dst & 0x1fff_ffff;
            let end = 0x0c00_0000 + sys.ram.len() as u32;
            if !(0x0c00_0000..end).contains(&addr) || size > end - addr {
                return Err("Invalid cartridge RAM destination".into());
            }
            executable |= (addr..addr + size).contains(&(pc & 0x1fff_ffff));
            let src = src as usize;
            sys.write_bytes(
                dst,
                r.get(src..src + size as usize)
                    .ok_or("Missing program segment")?,
            );
        }
        if !executable || pc & 1 != 0 {
            return Err("Invalid cartridge entry point".into());
        }
        Ok((
            String::from_utf8_lossy(title)
                .trim_matches(char::from(0))
                .trim()
                .to_owned(),
            pc,
        ))
    }

    pub(super) fn transfer(&self, regs: &[u32], len: usize) -> Vec<u8> {
        let addr = match self.board {
            Board::Naomi => ((regs[3] & 0xfff) << 16 | regs[4] & 65535) as usize,
            Board::Atomiswave => {
                let base = 16 * M;
                match regs[2] {
                    0 => ((regs[1] << 16 | regs[0]) as usize) * 2,
                    1 => base + regs[3] as usize * 64,
                    _ => {
                        let record = base + regs[4] as usize * 64;
                        if record + 12 > self.rom.len() {
                            return Vec::new();
                        }
                        base + word(&self.rom, record + 8) as usize
                            + ((regs[6] << 16 | regs[5]) as usize) * 2
                    }
                }
            }
        };
        self.rom
            .get(addr..)
            .map_or_else(Vec::new, |r| r[..len.min(r.len())].to_vec())
    }

    pub(super) fn pio(&self, addr: usize) -> u32 {
        self.rom
            .get(addr..addr + 2)
            .map_or(65535, |b| u16::from_le_bytes([b[0], b[1]]) as u32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use super::super::{Dreamcast, bus::Sys};
    use aruangen_sh4::Bus;

    #[test]
    fn arcade_socket_selection_and_startup() {
        let names = ["folder/game.IC22", "data.ic1", "extra.ic27"].map(String::from);
        let mut program = vec![0; 0x800];
        program[..8].copy_from_slice(b"NAOMI   ");
        program[48..52].copy_from_slice(b"TEST");
        for (off, value) in [
            (0x360, 0x500u32),
            (0x364, 0xc020000),
            (0x368, 4),
            (0x36c, u32::MAX),
            (0x420, 0xc020000),
            (0x500, 0x0009affe),
        ] {
            program[off..off + 4].copy_from_slice(&value.to_le_bytes());
        }
        let cart = Cart::open(&names, |i| {
            Ok(match i {
                0 => program.clone(),
                1 => vec![7; 16 * M],
                _ => panic!("read unrelated archive member"),
            })
        })
        .unwrap();
        let mut dc = Dreamcast::from_cart(cart).unwrap();
        assert_eq!(dc.title(), "TEST");
        assert_eq!(dc.cpu.pc, 0xc020000);
        dc.run_clocks(10000);
        assert!(dc.cartridge_error().is_none());
        dc.sys.ram_write32(0xd020000, 18);
        assert_eq!(dc.sys.ram_read32(0xc020000), 0x0009affe);
        dc.sys.write16(0x5f7000, 0x8000);
        assert_eq!(dc.sys.read16(0x5f7008), u16::from_le_bytes(*b"NA"));
        assert_eq!(dc.sys.read16(0x5f7008), u16::from_le_bytes(*b"OM"));
        dc.sys.write16(0x5f7000, 0x4001);
        dc.sys.write16(0x5f7004, 0xfffe);
        dc.sys.read16(0x5f7008);
        assert!(dc.cartridge_error().is_some());
        dc.reset();
        assert!(dc.cartridge_error().is_none());
    }

    #[test]
    fn naomi_staging_port_advances_only_in_increment_mode() {
        let mut sys = Sys::new();
        sys.cart = Some(Cart {
            board: Board::Naomi,
            rom: Arc::new(Vec::new()),
            id: 0x16dc_4284_f26f_3c2b,
        });
        sys.write16(0x5f7000, 0x4202);
        sys.write16(0x5f7004, 0);
        sys.write16(0x5f7008, 0x1234);
        assert_eq!(sys.read16(0x5f7004), 0);
        sys.write16(0x5f7000, 0xc202);
        sys.write16(0x5f7008, 0x5678);
        sys.write16(0x5f7008, 0x9abc);
        assert_eq!(sys.read16(0x5f7004), 4);
    }

    #[test]
    fn m2_identity_is_bound_to_the_program_and_board() {
        let mut cart = Cart {
            board: Board::Naomi,
            rom: Arc::new(Vec::new()),
            id: 0x16dc_4284_f26f_3c2b,
        };
        assert_eq!(cart.m2_key(), Some(0x000b_8dc0));
        cart.board = Board::Atomiswave;
        assert_eq!(cart.m2_key(), None);
        cart.board = Board::Naomi;
        cart.id ^= 1;
        assert_eq!(cart.m2_key(), None);
    }

    #[test]
    fn naomi_small_sockets_are_contiguous_and_prefer_parent() {
        let names = ["clone/00.ic1", "game.ic22", "data.ic1", "data.ic2"].map(String::from);
        let cart = Cart::open(&names, |i| match i {
            1 => {
                let mut header = vec![0; 0x500];
                header[..8].copy_from_slice(b"NAOMI   ");
                Ok(header)
            }
            2 | 3 => Ok(vec![i as u8; 8 * M]),
            _ => panic!("read clone instead of parent"),
        }).unwrap();
        assert_eq!(cart.rom.len(), 24 * M);
        assert_eq!(cart.pio(8 * M), 0x0202);
        assert_eq!(cart.pio(16 * M), 0x0303);
        let mut regs = [0; 7];
        regs[3] = 0xff;
        regs[4] = 0xfffe;
        assert_eq!(cart.transfer(&regs, 4), [2, 2, 3, 3]);
    }

    #[test]
    fn arcade_dma_and_coin_are_independent() {
        let mut sys = Sys::new();
        sys.cart = Some(Cart {
            board: Board::Atomiswave,
            rom: Arc::new(vec![1, 2, 3, 4]),
            id: 1,
        });
        sys.write32(0x5f6c14, 1);
        sys.write32(0x5f7414, 0);
        assert_eq!(sys.read32(0x5f6c14), 1);
        sys.write16(0x5f7000, 1);
        sys.write32(0x5f7404, 0xc000000);
        sys.write32(0x5f7408, 2);
        sys.write32(0x5f7418, 1);
        assert_eq!(&sys.ram[..2], &[3, 4]);
        assert_eq!(sys.read8(0x600280), 15);
        sys.maple.pads[0].lt = 255;
        assert_eq!(sys.read8(0x600280), 14);
    }

    #[test]
    fn encrypted_header() {
        let mut data = [
            0x1e, 0x5d, 0x5f, 0xc4, 0x4d, 0x58, 0x8c, 0x51, 0x9d, 0x78, 0x9d, 0x65, 0xab, 0x7a,
            0xab, 0x7b,
        ];
        decode(&mut data);
        assert_eq!(&data, b"SYSTEM_X_APP    ");
    }
}
