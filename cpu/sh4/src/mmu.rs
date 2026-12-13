//! The unified TLB (64 entries; the instruction TLB is served from it)
//! and its memory-mapped arrays.

use aruan_snap::{Reader, Result, Writer};

#[derive(Clone, Copy, Default, Debug)]
pub struct Entry {
    /// PTEH image: VPN (31-10) and ASID (7-0).
    pub pteh: u32,
    /// PTEL image: PPN (28-10), V (8), SZ (7, 4), PR (6-5), C, D, SH, WT.
    pub ptel: u32,
    /// PTEA image (space attribute; unused here).
    pub ptea: u32,
}

impl Entry {
    pub fn valid(&self) -> bool {
        self.ptel & 0x100 != 0
    }

    /// Page size in bytes from the SZ bits.
    pub fn size(&self) -> u32 {
        match ((self.ptel >> 6) & 2) | ((self.ptel >> 4) & 1) {
            0 => 1 << 10,
            1 => 4 << 10,
            2 => 64 << 10,
            _ => 1 << 20,
        }
    }

    fn mask(&self) -> u32 {
        !(self.size() - 1)
    }

    /// Physical address for virtual `a` (which this entry maps).
    pub fn phys(&self, a: u32) -> u32 {
        let m = self.mask();
        ((self.ptel & 0x1FFF_FC00) & m) | (a & !m)
    }

    fn matches(&self, a: u32, asid: u32, ignore_asid: bool) -> bool {
        if !self.valid() {
            return false;
        }
        let m = self.mask();
        if (self.pteh ^ a) & m & 0xFFFF_FC00 != 0 {
            return false;
        }
        ignore_asid || self.ptel & 2 != 0 || self.pteh & 0xFF == asid
    }
}

#[derive(Clone)]
pub struct Tlb {
    pub utlb: [Entry; 64],
    /// Last entry that hit (checked first).
    last: usize,
}

impl Default for Tlb {
    fn default() -> Self {
        Self::new()
    }
}

impl Tlb {
    pub fn new() -> Tlb {
        Tlb {
            utlb: [Entry::default(); 64],
            last: 0,
        }
    }

    /// The entry mapping `a` for address space `asid` (`sv`: single
    /// virtual memory mode — privileged accesses ignore the ASID; the
    /// distinction is not kept, any match is taken).
    pub fn lookup(&mut self, a: u32, asid: u32, sv: bool) -> Option<Entry> {
        let e = self.utlb[self.last];
        if e.matches(a, asid, sv) {
            return Some(e);
        }
        for i in 0..64 {
            if self.utlb[i].matches(a, asid, sv) {
                self.last = i;
                return Some(self.utlb[i]);
            }
        }
        None
    }

    /// LDTLB into entry `i` (MMUCR.URC).
    pub fn load_entry(&mut self, i: usize, pteh: u32, ptel: u32, ptea: u32) {
        self.utlb[i & 63] = Entry { pteh, ptel, ptea };
    }

    /// Invalidate everything (MMUCR.TI).
    pub fn flush(&mut self) {
        for e in self.utlb.iter_mut() {
            e.ptel &= !0x100;
        }
    }

    /// UTLB address array read (0xF6000000 + entry << 8).
    pub fn addr_read(&self, a: u32) -> u32 {
        let e = &self.utlb[((a >> 8) & 63) as usize];
        (e.pteh & 0xFFFF_FCFF) | ((e.ptel >> 8) & 1) << 8 | ((e.ptel >> 2) & 1) << 9
    }

    /// UTLB address array write; with the associative bit (address bit
    /// 7) the matching entry's V and D bits are updated instead.
    pub fn addr_write(&mut self, a: u32, v: u32) {
        let vbit = (v >> 8) & 1;
        let dbit = (v >> 9) & 1;
        if a & 0x80 != 0 {
            for e in self.utlb.iter_mut() {
                if e.matches(v, v & 0xFF, false) {
                    e.ptel = (e.ptel & !0x104) | vbit << 8 | dbit << 2;
                }
            }
            return;
        }
        let e = &mut self.utlb[((a >> 8) & 63) as usize];
        e.pteh = v & 0xFFFF_FCFF;
        e.ptel = (e.ptel & !0x104) | vbit << 8 | dbit << 2;
    }

    /// UTLB data array 1 (0xF7000000 + entry << 8, bit 23 clear).
    pub fn data_read(&self, a: u32) -> u32 {
        let e = &self.utlb[((a >> 8) & 63) as usize];
        if a & 0x80_0000 != 0 { e.ptea } else { e.ptel }
    }

    pub fn data_write(&mut self, a: u32, v: u32) {
        let e = &mut self.utlb[((a >> 8) & 63) as usize];
        if a & 0x80_0000 != 0 {
            e.ptea = v & 0xF;
        } else {
            e.ptel = v & 0x1FFF_FFFF;
        }
    }

    pub fn save(&self, w: &mut Writer) {
        for e in &self.utlb {
            w.u32(e.pteh);
            w.u32(e.ptel);
            w.u32(e.ptea);
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        for e in self.utlb.iter_mut() {
            e.pteh = r.u32()?;
            e.ptel = r.u32()?;
            e.ptea = r.u32()?;
        }
        self.last = 0;
        Ok(())
    }
}
