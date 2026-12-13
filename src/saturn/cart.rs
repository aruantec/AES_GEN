//! The cartridge slot (A-bus CS0 / CS1): Sega's extended RAM cartridges
//! and the backup RAM cartridge.
//!
//! Written from Sega's technical bulletin #47, "SEGA Saturn Extended RAM
//! Cartridge Manual" (Ver. 1.02): the cartridge occupies $22400000-
//! $227FFFFF (cache-through; physical $02400000-$027FFFFF in the A-bus
//! CS0 area), split into DRAM0 at $22400000 and DRAM1 at $22600000 —
//! 512 KiB each on the 8 Mbit cartridge (ID $5A), 2 MiB each on the 32
//! Mbit one (ID $5C). The ID is the byte at $24FFFFFF (A-bus CS1, read
//! only), the same address as the backup cartridge's ("Power Memory").
//! A word write of 1 to $257EFFFE initializes the cartridge; reads may be
//! of any size, writes byte / word / long (no burst writes, no SCU DMA
//! writes: what a game does is up to it, we accept them). Access takes
//! about four times as long as work RAM. Contents are not guaranteed
//! across a system clock change (SYS_CHGSYSCK): we keep them. A disc that
//! uses the cartridge lists "W" among its compatible peripherals in the
//! system ID ($50).
//!
//! The backup RAM cartridge (4 Mbit = 512 KiB, battery backed) is
//! reached through the backup library (`bup.rs`, device 1); its bus
//! layout and ID value are not in the documents found, so nothing is
//! mapped for it on the bus and its ID reads as open bus ($FF), like an
//! empty slot.
//!
//! The bus maps the slot (`Bus::cart`) at A-bus CS0 / CS1; the backup
//! library reaches the backup cartridge as device 1.

use aruan_snap::{Reader, Result, Writer};

/// What sits in the cartridge slot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Cartridge {
    #[default]
    None,
    /// Extended RAM, 8 Mbit (1 MiB), ID $5A.
    Ram1M,
    /// Extended RAM, 32 Mbit (4 MiB), ID $5C.
    Ram4M,
    /// Backup RAM cartridge, 4 Mbit (512 KiB), battery backed.
    Backup,
}

/// Physical addresses (A-bus).
pub const DRAM0: u32 = 0x0240_0000;
pub const DRAM1: u32 = 0x0260_0000;
pub const ID_ADDR: u32 = 0x04FF_FFFF;
pub const INIT_ADDR: u32 = 0x057E_FFFE;
/// The backup cartridge's capacity.
pub const BACKUP_SIZE: usize = 0x8_0000;

impl Cartridge {
    /// The ID byte read at $24FFFFFF ($FF = nothing the documents name).
    pub fn id(self) -> u8 {
        match self {
            Cartridge::Ram1M => 0x5A,
            Cartridge::Ram4M => 0x5C,
            Cartridge::None | Cartridge::Backup => 0xFF,
        }
    }

    /// Bytes of each DRAM bank (0 = no RAM on the bus).
    fn bank(self) -> usize {
        match self {
            Cartridge::Ram1M => 0x8_0000,
            Cartridge::Ram4M => 0x20_0000,
            _ => 0,
        }
    }

    fn code(self) -> u8 {
        self as u8
    }

    fn from_code(c: u8) -> Option<Cartridge> {
        Some(match c {
            0 => Cartridge::None,
            1 => Cartridge::Ram1M,
            2 => Cartridge::Ram4M,
            3 => Cartridge::Backup,
            _ => return None,
        })
    }

    pub fn name(self) -> &'static str {
        match self {
            Cartridge::None => "none",
            Cartridge::Ram1M => "1 MiB extended RAM",
            Cartridge::Ram4M => "4 MiB extended RAM",
            Cartridge::Backup => "backup RAM",
        }
    }
}

/// Games that need the 32 Mbit cartridge, by product number (the system
/// ID's, `T-1226G` etc.). From the products' packaging (the "4M RAM"
/// editions ship with the cartridge) and their published requirements.
const NEED_4M: &[(&str, &str)] = &[
    ("T-1226G", "X-Men vs. Street Fighter"),
    ("T-1238G", "Marvel Super Heroes vs. Street Fighter"),
    ("T-1228G", "Vampire Savior"),
    ("T-1229G", "Vampire Savior (4M RAM edition)"),
    ("T-1246G", "Street Fighter Zero 3 (4M RAM edition)"),
    ("T-1247G", "Street Fighter Zero 3"),
];

/// The cartridge a game should get, by product number alone: the 4 MiB
/// cartridge for the games known to need it, none otherwise.
pub fn auto_cartridge(product: &str) -> Cartridge {
    let p = product.trim();
    if NEED_4M.iter().any(|(id, _)| p.eq_ignore_ascii_case(id)) {
        Cartridge::Ram4M
    } else {
        Cartridge::None
    }
}

/// The cartridge for a disc: the table first; else a disc listing "W"
/// (extended RAM cartridge, bulletin #47) among its compatible
/// peripherals gets the 1 MiB cartridge (the 8 Mbit one is what the
/// earlier games check for — ID $5A — and the 32 Mbit one answers $5C);
/// everything else none. With no cartridge a game that does not use one
/// sees the empty slot it was tested with.
pub fn auto_cartridge_for(product: &str, peripherals: &str) -> Cartridge {
    match auto_cartridge(product) {
        Cartridge::None if peripherals.contains('W') => Cartridge::Ram1M,
        c => c,
    }
}

/// The cartridge slot's contents.
#[derive(Clone, Default)]
pub struct Cart {
    kind: Cartridge,
    /// DRAM0 then DRAM1 (RAM cartridges) or the backup data.
    mem: Vec<u8>,
    /// Set by $257EFFFE = 1 (bulletin #47 step 3; informative only).
    pub initialized: bool,
    dirty: bool,
}

impl Cart {
    pub fn new(kind: Cartridge) -> Cart {
        let mem = match kind {
            Cartridge::None => Vec::new(),
            Cartridge::Ram1M | Cartridge::Ram4M => vec![0; kind.bank() * 2],
            Cartridge::Backup => {
                let mut m = vec![0; BACKUP_SIZE];
                crate::saturn::bup::format(&mut m);
                m
            }
        };
        Cart { kind, mem, initialized: false, dirty: false }
    }

    pub fn kind(&self) -> Cartridge {
        self.kind
    }

    /// Offset into `mem` of a DRAM address.
    fn dram(&self, a: u32) -> Option<usize> {
        let bank = self.kind.bank();
        if bank == 0 {
            return None;
        }
        let a = a & 0x07FF_FFFF;
        match a {
            DRAM0..=0x025F_FFFF => Some((a - DRAM0) as usize & (bank - 1)),
            DRAM1..=0x027F_FFFF => Some(bank + ((a - DRAM1) as usize & (bank - 1))),
            _ => None,
        }
    }

    /// Wait states of an access (the bus's A-bus estimate).
    pub fn wait(&self, a: u32) -> u32 {
        // The bus splits longwords into two 16-bit cycles. Extended
        // RAM costs roughly four times high work RAM (2 per long).
        if self.dram(a & 0x07FF_FFFF).is_some() { 4 } else { 16 }
    }

    pub fn read8(&mut self, a: u32) -> u8 {
        let a = a & 0x07FF_FFFF;
        if let Some(o) = self.dram(a) {
            return self.mem[o];
        }
        if a | 1 == ID_ADDR {
            return self.kind.id();
        }
        0xFF
    }

    pub fn read16(&mut self, a: u32) -> u16 {
        let a = a & !1;
        (self.read8(a) as u16) << 8 | self.read8(a + 1) as u16
    }

    pub fn read32(&mut self, a: u32) -> u32 {
        let a = a & !3;
        (self.read16(a) as u32) << 16 | self.read16(a + 2) as u32
    }

    pub fn write8(&mut self, a: u32, v: u8) {
        let a = a & 0x07FF_FFFF;
        if let Some(o) = self.dram(a) {
            self.mem[o] = v;
        }
    }

    pub fn write16(&mut self, a: u32, v: u16) {
        let a = a & 0x07FF_FFFE;
        if a == INIT_ADDR {
            self.initialized = v == 1;
            return;
        }
        self.write8(a, (v >> 8) as u8);
        self.write8(a + 1, v as u8);
    }

    pub fn write32(&mut self, a: u32, v: u32) {
        let a = a & !3;
        self.write16(a, (v >> 16) as u16);
        self.write16(a + 2, v as u16);
    }

    /// The backup cartridge's storage (None for other cartridges).
    pub fn backup(&self) -> Option<&[u8]> {
        (self.kind == Cartridge::Backup).then_some(&self.mem[..])
    }

    /// The backup storage for a change; marks it dirty.
    pub fn backup_mut(&mut self) -> Option<&mut [u8]> {
        if self.kind != Cartridge::Backup {
            return None;
        }
        self.dirty = true;
        Some(&mut self.mem[..])
    }

    /// Loads a saved backup cartridge (shorter data is padded with zeros;
    /// an unformatted image is formatted).
    pub fn set_backup(&mut self, data: &[u8]) {
        if self.kind != Cartridge::Backup {
            return;
        }
        let n = data.len().min(self.mem.len());
        self.mem.fill(0);
        self.mem[..n].copy_from_slice(&data[..n]);
        if !crate::saturn::bup::formatted(&self.mem) {
            crate::saturn::bup::format(&mut self.mem);
        }
        self.dirty = false;
    }

    /// Whether the backup data changed since the last call.
    pub fn take_dirty(&mut self) -> bool {
        std::mem::take(&mut self.dirty)
    }

    pub fn save(&self, w: &mut Writer) {
        w.u8(1);
        w.u8(self.kind.code());
        w.bool(self.initialized);
        w.bool(self.dirty);
        w.bytes(&self.mem);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        if r.u8()? != 1 {
            return Err("cartridge state version".into());
        }
        let kind = Cartridge::from_code(r.u8()?).ok_or("cartridge kind")?;
        let initialized = r.bool()?;
        let dirty = r.bool()?;
        let mem = r.bytes()?;
        let want = Cart::new(kind).mem.len();
        if mem.len() != want {
            return Err("cartridge state size".into());
        }
        *self = Cart { kind, mem, initialized, dirty };
        Ok(())
    }

    pub fn debug_line(&self) -> String {
        format!("cartridge: {} (ID {:02X}){}", self.kind.name(), self.kind.id(), if self.initialized { " initialized" } else { "" })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_byte_names_the_cartridge() {
        for (k, id) in [(Cartridge::None, 0xFF), (Cartridge::Ram1M, 0x5A), (Cartridge::Ram4M, 0x5C), (Cartridge::Backup, 0xFF)] {
            let mut c = Cart::new(k);
            assert_eq!(c.read8(0x24FF_FFFF), id, "{k:?} through the cache-through address");
            assert_eq!(c.read8(ID_ADDR), id);
            assert_eq!(c.read16(0x04FF_FFFE) as u8, id);
        }
    }

    #[test]
    fn ram_banks_sit_at_their_documented_addresses() {
        let mut c = Cart::new(Cartridge::Ram1M);
        c.write32(0x2240_0000, 0x1122_3344);
        c.write16(0x2267_FFFE, 0xBEEF);
        c.write8(0x2260_0001, 0x77);
        assert_eq!(c.read32(DRAM0), 0x1122_3344);
        assert_eq!(c.read16(DRAM1 + 0x7_FFFE), 0xBEEF);
        assert_eq!(c.read8(DRAM1 + 1), 0x77);
        // 512 KiB banks repeat inside their 2 MiB windows.
        assert_eq!(c.read32(DRAM0 + 0x8_0000), 0x1122_3344);
        // 4 MiB: 2 MiB per bank, no repeat.
        let mut c = Cart::new(Cartridge::Ram4M);
        c.write32(DRAM0 + 0x1F_FFFC, 0xCAFE_F00D);
        c.write32(DRAM1 + 0x1F_FFFC, 0x0BAD_BEEF);
        assert_eq!(c.read32(DRAM0 + 0x1F_FFFC), 0xCAFE_F00D);
        assert_eq!(c.read32(DRAM1 + 0x1F_FFFC), 0x0BAD_BEEF);
        assert_eq!(c.read32(DRAM0 + 0xF_FFFC), 0);
        // The initialization write is not memory.
        c.write16(0x257E_FFFE, 1);
        assert!(c.initialized);
        // No cartridge: open bus, writes go nowhere.
        let mut c = Cart::new(Cartridge::None);
        c.write32(DRAM0, 0);
        assert_eq!(c.read32(DRAM0), 0xFFFF_FFFF);
    }

    #[test]
    fn auto_cartridge_follows_the_table_and_the_system_id() {
        assert_eq!(auto_cartridge("T-1226G"), Cartridge::Ram4M);
        assert_eq!(auto_cartridge("T-1238G"), Cartridge::Ram4M);
        assert_eq!(auto_cartridge("MK-81062"), Cartridge::None);
        assert_eq!(auto_cartridge_for("T-1238G", "J"), Cartridge::Ram4M);
        assert_eq!(auto_cartridge_for("T-9999G", "JW"), Cartridge::Ram1M);
        assert_eq!(auto_cartridge_for("GS-9001", "JA"), Cartridge::None);
    }

    #[test]
    fn backup_cartridge_is_formatted_saved_and_dirty_tracked() {
        let mut c = Cart::new(Cartridge::Backup);
        assert!(crate::saturn::bup::formatted(c.backup().unwrap()));
        assert!(!c.take_dirty());
        c.backup_mut().unwrap()[200] = 9;
        assert!(c.take_dirty());
        let mut w = Writer::new();
        c.save(&mut w);
        let mut d = Cart::new(Cartridge::None);
        d.load(&mut Reader::new(&w.buf)).unwrap();
        assert_eq!(d.kind(), Cartridge::Backup);
        assert_eq!(d.backup().unwrap()[200], 9);
        // A blank image gets formatted.
        d.set_backup(&[]);
        assert!(crate::saturn::bup::formatted(d.backup().unwrap()));
        assert!(Cart::new(Cartridge::Ram1M).backup().is_none());
    }
}
