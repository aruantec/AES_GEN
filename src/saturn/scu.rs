//! SCU: the system control unit between the SH-2 bus, the A-bus
//! (cartridge, CD block) and the B-bus (VDP1, VDP2, SCSP). Written from
//! Sega's SCU user's manual: the interrupt controller (status IST, mask
//! IMS, the fixed vector / level table, the A-bus acknowledge), timers 0
//! and 1, the three DMA levels (direct and indirect mode, start factors,
//! address add values) and the DSP's ports (the DSP itself is
//! `super::scudsp`). The transfers themselves run on the bus
//! (`super::bus`), which owns the memories.

use aruan_snap::{Reader, Result, Writer};

/// Interrupt sources: (IST bit, vector, level). The A-bus external
/// interrupts 0-15 are bits 16-31, vectors $50-$5F.
pub const VBLANK_IN: u32 = 0;
pub const VBLANK_OUT: u32 = 1;
pub const HBLANK_IN: u32 = 2;
pub const TIMER0: u32 = 3;
pub const TIMER1: u32 = 4;
pub const DSP_END: u32 = 5;
pub const SOUND_REQ: u32 = 6;
pub const SYSTEM_MANAGER: u32 = 7;
pub const PAD: u32 = 8;
pub const DMA2_END: u32 = 9;
pub const DMA1_END: u32 = 10;
pub const DMA0_END: u32 = 11;
pub const DMA_ILLEGAL: u32 = 12;
pub const SPRITE_END: u32 = 13;
pub const EXTERNAL0: u32 = 16;

/// Level of each internal source (bits 0-13).
const LEVELS: [u8; 14] = [15, 14, 13, 12, 11, 10, 9, 8, 8, 6, 6, 5, 3, 2];
/// Levels of the external interrupts 0-15.
const EXT_LEVELS: [u8; 16] = [7, 7, 7, 7, 4, 4, 4, 4, 1, 1, 1, 1, 1, 1, 1, 1];

pub fn level_of(bit: u32) -> u8 {
    if bit < 14 { LEVELS[bit as usize] } else { EXT_LEVELS[(bit - 16) as usize & 15] }
}

pub fn vector_of(bit: u32) -> u8 {
    if bit < 16 { 0x40 + bit as u8 } else { 0x50 + (bit - 16) as u8 }
}

/// One DMA level's registers.
#[derive(Clone, Copy, Default)]
pub struct DmaRegs {
    pub read: u32,
    pub write: u32,
    pub count: u32,
    pub add: u32,
    pub enable: u32,
    pub mode: u32,
}

impl DmaRegs {
    /// Start factor (0-6) or 7 = the enable register's start bit.
    pub fn factor(&self) -> u32 {
        self.mode & 7
    }
    pub fn enabled(&self) -> bool {
        self.enable & 0x100 != 0
    }
    pub fn indirect(&self) -> bool {
        self.mode & 0x0100_0000 != 0
    }
    /// Read address add: 0 or 4 bytes per transfer.
    pub fn read_add(&self) -> u32 {
        if self.add & 0x100 != 0 { 4 } else { 0 }
    }
    /// Write address add: 0, 2, 4, 8, ... 128.
    pub fn write_add(&self) -> u32 {
        match self.add & 7 {
            0 => 0,
            n => 1 << n,
        }
    }
}

pub struct Scu {
    pub ims: u32,
    pub ist: u32,
    pub dma: [DmaRegs; 3],
    /// DMA requests waiting for the bus (level bits).
    pub dma_request: u8,
    pub dsta: u32,
    pub t0c: u32,
    pub t1s: u32,
    pub t1md: u32,
    /// Timer 0's line counter.
    pub t0_count: u32,
    pub asr: [u32; 2],
    pub aref: u32,
    pub rsel: u32,
    pub aiack: u32,
    /// Remaining clocks of each DMA level's transfer time (busy flags).
    pub dma_busy: [u32; 3],
    /// DMA end interrupts due when the transfer time has passed.
    pub dma_end_due: u8,
}

impl Default for Scu {
    fn default() -> Self {
        Self::new()
    }
}

impl Scu {
    pub fn new() -> Scu {
        Scu {
            ims: 0xBFFF,
            ist: 0,
            dma: [DmaRegs::default(); 3],
            dma_request: 0,
            dsta: 0,
            t0c: 0,
            t1s: 0,
            t1md: 0,
            t0_count: 0,
            asr: [0; 2],
            aref: 0,
            rsel: 0,
            aiack: 0,
            dma_busy: [0; 3],
            dma_end_due: 0,
        }
    }

    /// An interrupt factor happened. IST latches it whether masked or not:
    /// programs poll IST for masked sources (Sonic R waits for DSP end,
    /// bit 5, with the interrupt masked).
    pub fn raise(&mut self, bit: u32) {
        self.ist |= 1 << bit;
    }

    /// The interrupt the SCU presents to the master SH-2: (IST bit,
    /// level, vector) of the highest-level unmasked pending source.
    pub fn pending(&self) -> Option<(u32, u8, u8)> {
        let mut p = self.ist & !(self.ims & 0xFFFF) & 0x3FFF;
        if self.ims & 0x8000 == 0 {
            p |= self.ist & 0xFFFF_0000;
        }
        if p == 0 {
            return None;
        }
        let mut best: Option<(u32, u8)> = None;
        let mut bits = p;
        while bits != 0 {
            let b = bits.trailing_zeros();
            bits &= bits - 1;
            let l = level_of(b);
            if best.is_none_or(|(_, bl)| l > bl) {
                best = Some((b, l));
            }
        }
        best.map(|(b, l)| (b, l, vector_of(b)))
    }

    /// The master accepted source `bit`.
    pub fn acknowledge(&mut self, bit: u32) {
        self.ist &= !(1 << bit);
    }

    /// A start factor happened: DMA levels waiting for it are requested.
    pub fn factor(&mut self, f: u32) {
        for (i, d) in self.dma.iter().enumerate() {
            if d.enabled() && d.factor() == f && f != 7 {
                self.dma_request |= 1 << i;
            }
        }
    }

    /// Advance `cycles` clocks: DMA end interrupts after the transfer time.
    pub fn run(&mut self, cycles: u32) {
        for i in 0..3 {
            if self.dma_busy[i] > 0 {
                self.dma_busy[i] = self.dma_busy[i].saturating_sub(cycles);
                if self.dma_busy[i] == 0 && self.dma_end_due & 1 << i != 0 {
                    self.dma_end_due &= !(1 << i);
                    self.raise([DMA0_END, DMA1_END, DMA2_END][i]);
                }
            }
        }
    }

    pub fn until_event(&self) -> u32 {
        self.dma_busy.iter().copied().filter(|&b| b > 0).min().unwrap_or(u32::MAX)
    }

    /// DSTA: DMA status (busy / waiting bits per level).
    pub fn dsta(&self) -> u32 {
        let mut v = 0;
        for i in 0..3 {
            if self.dma_busy[i] > 0 {
                v |= 0x10 << (i * 4);
            }
            if self.dma_request & 1 << i != 0 {
                v |= 0x20 << (i * 4);
            }
        }
        v
    }

    /// Register read (offset within $05FE0000). DSP ports are the bus's.
    pub fn read(&self, off: u32) -> u32 {
        match off & 0xFC {
            0x00..=0x5F => {
                let l = (off as usize >> 5) & 3;
                if l > 2 {
                    return 0;
                }
                let d = &self.dma[l];
                match off & 0x1C {
                    0x00 => d.read,
                    0x04 => d.write,
                    0x08 => d.count,
                    _ => 0,
                }
            }
            0x7C => self.dsta(),
            0xA0 => self.ims,
            0xA4 => self.ist,
            0xA8 => self.aiack,
            0xB0 => self.asr[0],
            0xB4 => self.asr[1],
            0xB8 => self.aref,
            0xC4 => self.rsel,
            // Version register.
            0xC8 => 4,
            _ => 0,
        }
    }

    /// Register write. Returns the DMA level to start now (its enable
    /// register got the start bit with factor 7).
    pub fn write(&mut self, off: u32, v: u32) -> Option<usize> {
        match off & 0xFC {
            0x00..=0x5F => {
                let l = (off as usize >> 5) & 3;
                if l > 2 {
                    return None;
                }
                let d = &mut self.dma[l];
                match off & 0x1C {
                    0x00 => d.read = v & 0x07FF_FFFF,
                    0x04 => d.write = v & 0x07FF_FFFF,
                    0x08 => d.count = v & if l == 0 { 0xF_FFFF } else { 0xFFF },
                    0x0C => d.add = v & 0x107,
                    0x10 => {
                        d.enable = v & 0x101;
                        if v & 0x101 == 0x101 && d.factor() == 7 {
                            return Some(l);
                        }
                    }
                    0x14 => d.mode = v & 0x0101_0107,
                    _ => {}
                }
            }
            0x60 => {
                // DSTP: force stop of every level.
                if v & 1 != 0 {
                    self.dma_request = 0;
                }
            }
            0x90 => self.t0c = v & 0x3FF,
            0x94 => self.t1s = v & 0x1FF,
            0x98 => self.t1md = v & 0x101,
            0xA0 => self.ims = v & 0xBFFF,
            // Writing 0 clears a status bit; 1 keeps it.
            0xA4 => self.ist &= v,
            0xA8 => self.aiack = v & 1,
            0xB0 => self.asr[0] = v,
            0xB4 => self.asr[1] = v,
            0xB8 => self.aref = v & 0x1F,
            0xC4 => self.rsel = v & 1,
            _ => {}
        }
        None
    }

    /// Timer 0 counts H-blank-ins (reset at V-blank-out); returns true
    /// when it matches the compare value.
    pub fn hblank_in(&mut self) -> bool {
        let hit = self.t1md & 1 != 0 && self.t0_count == self.t0c;
        self.t0_count = (self.t0_count + 1) & 0x3FF;
        hit
    }

    pub fn vblank_out(&mut self) {
        self.t0_count = 0;
    }

    pub fn save(&self, w: &mut Writer) {
        w.u8(1);
        for v in [self.ims, self.ist, self.dsta, self.t0c, self.t1s, self.t1md, self.t0_count] {
            w.u32(v);
        }
        for d in &self.dma {
            for v in [d.read, d.write, d.count, d.add, d.enable, d.mode] {
                w.u32(v);
            }
        }
        w.u8(self.dma_request);
        w.u32s(&self.asr);
        for v in [self.aref, self.rsel, self.aiack] {
            w.u32(v);
        }
        w.u32s(&self.dma_busy);
        w.u8(self.dma_end_due);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        if r.u8()? != 1 {
            return Err("SCU state version".into());
        }
        for v in [
            &mut self.ims,
            &mut self.ist,
            &mut self.dsta,
            &mut self.t0c,
            &mut self.t1s,
            &mut self.t1md,
            &mut self.t0_count,
        ] {
            *v = r.u32()?;
        }
        for d in &mut self.dma {
            for v in [&mut d.read, &mut d.write, &mut d.count, &mut d.add, &mut d.enable, &mut d.mode] {
                *v = r.u32()?;
            }
        }
        self.dma_request = r.u8()?;
        let a = r.u32s()?;
        if a.len() == 2 {
            self.asr.copy_from_slice(&a);
        }
        self.aref = r.u32()?;
        self.rsel = r.u32()?;
        self.aiack = r.u32()?;
        let b = r.u32s()?;
        if b.len() == 3 {
            self.dma_busy.copy_from_slice(&b);
        }
        self.dma_end_due = r.u8()?;
        Ok(())
    }

    pub fn debug_line(&self) -> String {
        format!(
            "SCU: IMS {:04X} IST {:08X} T0C {} T1S {} T1MD {:03X} DMA en {:03X}/{:03X}/{:03X} modes {:08X}/{:08X}/{:08X}",
            self.ims,
            self.ist,
            self.t0c,
            self.t1s,
            self.t1md,
            self.dma[0].enable,
            self.dma[1].enable,
            self.dma[2].enable,
            self.dma[0].mode,
            self.dma[1].mode,
            self.dma[2].mode
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn highest_level_unmasked_source_wins() {
        let mut s = Scu::new();
        s.ims = 0;
        s.raise(SPRITE_END);
        s.raise(TIMER0);
        assert_eq!(s.pending(), Some((TIMER0, 12, 0x43)));
        s.acknowledge(TIMER0);
        assert_eq!(s.pending(), Some((SPRITE_END, 2, 0x4D)));
        s.ims = 1 << SPRITE_END;
        assert_eq!(s.pending(), None);
    }

    #[test]
    fn external_interrupts_follow_the_a_bus_mask() {
        let mut s = Scu::new();
        s.ims = 0x8000;
        s.raise(EXTERNAL0);
        assert_eq!(s.pending(), None);
        s.ims = 0;
        s.raise(EXTERNAL0);
        assert_eq!(s.pending(), Some((EXTERNAL0, 7, 0x50)));
    }

    /// IST latches masked factors (programs poll it); unmasking then
    /// presents them.
    #[test]
    fn masked_factors_are_latched_for_polling() {
        let mut s = Scu::new();
        s.raise(DSP_END);
        assert_eq!(s.ist, 1 << DSP_END);
        assert_eq!(s.pending(), None);
        s.ims = 0;
        assert_eq!(s.pending(), Some((DSP_END, 10, 0x45)));
    }

    #[test]
    fn writing_zero_clears_status_bits() {
        let mut s = Scu::new();
        s.ims = 0;
        s.raise(VBLANK_IN);
        s.raise(VBLANK_OUT);
        s.write(0xA4, !1);
        assert_eq!(s.ist, 2);
    }

    #[test]
    fn timer0_matches_its_line() {
        let mut s = Scu::new();
        s.write(0x98, 1);
        s.write(0x90, 3);
        let hits: Vec<bool> = (0..6).map(|_| s.hblank_in()).collect();
        assert_eq!(hits, [false, false, false, true, false, false]);
    }
}
