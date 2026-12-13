//! The SH7604's 4 KiB cache: four ways of 64 lines of 16 bytes,
//! pseudo-LRU replacement (six bits per entry), write-through, the
//! address and data arrays, associative purge and the two-way mode
//! (ways 0-1 kept as RAM, only ways 2-3 replaced).

use aruan_snap::{Reader, Result, Writer};

pub(crate) const VALID: u32 = 1;
pub(crate) const TAG_MASK: u32 = 0x1FFF_FC00;

/// CCR bits.
pub(crate) const CCR_CE: u8 = 0x01;
pub(crate) const CCR_ID: u8 = 0x02;
pub(crate) const CCR_OD: u8 = 0x04;
pub(crate) const CCR_TW: u8 = 0x08;
pub(crate) const CCR_CP: u8 = 0x10;

/// LRU bits written on an access to each way (mask, value): the
/// manual's figure of the LRU bit updates.
pub(crate) const LRU_SET: [(u8, u8); 4] = [(0x38, 0x00), (0x26, 0x20), (0x15, 0x14), (0x0B, 0x0B)];

#[derive(Clone)]
pub struct Cache {
    /// Tag (address bits 28-10) | valid, per entry and way.
    pub(crate) tag: [[u32; 4]; 64],
    /// Six LRU bits per entry.
    pub(crate) lru: [u8; 64],
    /// The data array as the data-array space shows it: way * 1 KiB +
    /// entry * 16 + byte.
    pub(crate) data: Box<[u8; 4096]>,
    pub ccr: u8,
    /// Statistics: hits, misses.
    pub stats: [u64; 2],
    /// Per entry, for compiled code: the id of the code line contents
    /// last verified there by an instruction fetch, 0 once anything else
    /// touched the entry (every access below clears it).
    pub(crate) owner: [u32; 64],
}

impl Default for Cache {
    fn default() -> Self {
        Self::new()
    }
}

impl Cache {
    pub fn new() -> Cache {
        Cache {
            tag: [[0; 4]; 64],
            lru: [0; 64],
            data: Box::new([0; 4096]),
            ccr: 0,
            stats: [0; 2],
            owner: [0; 64],
        }
    }

    #[inline]
    pub fn enabled(&self) -> bool {
        self.ccr & CCR_CE != 0
    }

    #[inline]
    pub(crate) fn two_way(&self) -> bool {
        self.ccr & CCR_TW != 0
    }

    pub fn purge_all(&mut self) {
        self.tag = [[0; 4]; 64];
        self.lru.fill(0);
        self.owner.fill(0);
    }

    /// The way holding `addr`, if any.
    #[inline]
    pub(crate) fn find(&self, addr: u32) -> Option<usize> {
        let e = &self.tag[(addr as usize >> 4) & 63];
        let t = (addr & TAG_MASK) | VALID;
        if e[0] == t {
            Some(0)
        } else if e[1] == t {
            Some(1)
        } else if e[2] == t {
            Some(2)
        } else if e[3] == t {
            Some(3)
        } else {
            None
        }
    }

    #[inline]
    pub(crate) fn touch(&mut self, e: usize, way: usize) {
        let (m, v) = LRU_SET[way];
        self.lru[e] = (self.lru[e] & !m) | v;
        self.owner[e] = 0;
    }

    /// The way a miss in entry `e` replaces (two-way mode only replaces
    /// ways 2 and 3).
    pub(crate) fn victim(&self, e: usize) -> usize {
        let l = self.lru[e];
        if self.two_way() {
            return if l & 1 != 0 { 2 } else { 3 };
        }
        if l & 0x38 == 0x38 {
            0
        } else if l & 0x26 == 0x06 {
            1
        } else if l & 0x15 == 0x01 {
            2
        } else {
            // 0x0B clear = way 3; values the hardware never produces
            // (written through the address array) also land here.
            3
        }
    }

    /// Byte offset of `addr` in the data array of `way`.
    #[inline]
    pub(crate) fn off(way: usize, addr: u32) -> usize {
        way * 1024 + (addr as usize & 0x3FF)
    }

    /// `n` big-endian bytes at data-array offset `o` (wrapping inside the
    /// array: a misaligned access never leaves it).
    #[inline]
    pub(crate) fn get(&self, o: usize, n: usize) -> u32 {
        if o + n <= 4096 {
            return match n {
                1 => self.data[o] as u32,
                2 => u16::from_be_bytes([self.data[o], self.data[o + 1]]) as u32,
                _ => u32::from_be_bytes([
                    self.data[o],
                    self.data[o + 1],
                    self.data[o + 2],
                    self.data[o + 3],
                ]),
            };
        }
        let mut v = 0u32;
        for i in 0..n {
            v = v << 8 | self.data[(o + i) & 0xFFF] as u32;
        }
        v
    }

    #[inline]
    pub(crate) fn put(&mut self, o: usize, n: usize, v: u32) {
        for i in 0..n {
            let at = (o + i) & 0xFFF;
            self.data[at] = (v >> (8 * (n - 1 - i))) as u8;
            self.owner[(at >> 4) & 63] = 0;
        }
    }

    /// Write-through: a hit updates the line too.
    #[inline]
    pub(crate) fn write(&mut self, addr: u32, n: usize, v: u32) {
        if let Some(w) = self.find(addr) {
            self.put(Self::off(w, addr), n, v);
            self.touch((addr as usize >> 4) & 63, w);
        }
    }

    /// Associative purge of the line holding `addr`.
    pub fn purge(&mut self, addr: u32) {
        let e = (addr as usize >> 4) & 63;
        let t = (addr & TAG_MASK) | VALID;
        for w in self.tag[e].iter_mut() {
            if *w == t {
                *w = 0;
            }
        }
        self.owner[e] = 0;
    }

    /// Address array read (way from CCR W1-W0).
    pub(crate) fn addr_read(&self, addr: u32) -> u32 {
        let e = (addr as usize >> 4) & 63;
        let w = (self.ccr >> 6) as usize & 3;
        let t = self.tag[e][w];
        (t & TAG_MASK) | (self.lru[e] as u32 & 0x3F) << 4 | (t & VALID) << 2
    }

    /// Address array write: tag and valid bit from the address, LRU from
    /// the data.
    pub(crate) fn addr_write(&mut self, addr: u32, val: u32) {
        let e = (addr as usize >> 4) & 63;
        let w = (self.ccr >> 6) as usize & 3;
        self.tag[e][w] = (addr & TAG_MASK) | (addr >> 2 & 1);
        self.lru[e] = (val >> 4) as u8 & 0x3F;
        self.owner[e] = 0;
    }

    pub fn write_ccr(&mut self, v: u8) {
        if v & CCR_CP != 0 {
            self.purge_all();
        }
        self.ccr = v & !(CCR_CP | 0x20);
    }

    pub(crate) fn save(&self, w: &mut Writer) {
        for e in &self.tag {
            w.u32s(e);
        }
        w.bytes(&self.lru);
        w.bytes(&self.data[..]);
        w.u8(self.ccr);
    }

    pub(crate) fn load(&mut self, r: &mut Reader) -> Result<()> {
        for e in &mut self.tag {
            let v = r.u32s()?;
            if v.len() != 4 {
                return Err("savestate cache size mismatch".into());
            }
            e.copy_from_slice(&v);
        }
        r.bytes_into(&mut self.lru)?;
        r.bytes_into(&mut self.data[..])?;
        self.ccr = r.u8()?;
        self.owner.fill(0);
        Ok(())
    }
}
