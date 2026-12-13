//! The SH7750's on-chip modules in P4 (and their area 7 images): cache
//! and MMU control (CCN), the bus state controller's port A, the
//! interrupt controller, the three-channel timer unit, the four-channel
//! DMA controller, the FIFO serial port (output only) and the store
//! queues / operand cache RAM storage. Registers without a model read
//! back what was written.

use std::collections::HashMap;

use aruan_snap::{Reader, Result, Writer};

use crate::Bus;
use crate::mmu::Tlb;

pub const CCR_ORA: u32 = 1 << 5;
pub const CCR_OIX: u32 = 1 << 7;

/// The peripheral clock runs at a quarter of the CPU clock.
const PCLK_DIV: u64 = 4;

#[derive(Clone, Default)]
pub struct Timer {
    pub tcor: u32,
    /// Count at `base` (a tick boundary).
    cnt: u32,
    base: u64,
    pub tcr: u16,
    pub running: bool,
}

impl Timer {
    /// CPU clocks per count.
    fn div(&self) -> u64 {
        PCLK_DIV
            * match self.tcr & 7 {
                0 => 4,
                1 => 16,
                2 => 64,
                3 => 256,
                _ => 1024,
            }
    }

    fn count(&self, now: u64) -> u32 {
        if !self.running {
            return self.cnt;
        }
        let ticks = (now.saturating_sub(self.base) / self.div()) as u32;
        self.cnt.wrapping_sub(ticks)
    }

    /// Time of the next underflow.
    fn next_underflow(&self) -> u64 {
        if !self.running {
            return u64::MAX;
        }
        self.base + (self.cnt as u64 + 1) * self.div()
    }

    /// Catch up to `now`: returns true when it underflowed.
    fn advance(&mut self, now: u64) -> bool {
        let t0 = self.next_underflow();
        if t0 > now {
            return false;
        }
        let div = self.div();
        let period = (self.tcor as u64 + 1) * div;
        let k = (now - t0) / period;
        self.base = t0 + k * period;
        self.cnt = self.tcor;
        self.tcr |= 0x100;
        true
    }
}

#[derive(Clone, Copy, Default)]
pub struct DmaChannel {
    pub sar: u32,
    pub dar: u32,
    pub dmatcr: u32,
    pub chcr: u32,
}

impl DmaChannel {
    /// Bytes per transfer unit from CHCR.TS.
    pub fn unit(&self) -> u32 {
        match (self.chcr >> 4) & 7 {
            0 => 8,
            1 => 1,
            2 => 2,
            3 => 4,
            _ => 32,
        }
    }
}

#[derive(Clone)]
pub struct OnChip {
    // CCN
    pub pteh: u32,
    pub ptel: u32,
    pub ptea: u32,
    pub ttb: u32,
    pub tea: u32,
    pub mmucr: u32,
    pub ccr: u32,
    pub tra: u32,
    pub expevt: u32,
    pub intevt: u32,
    pub qacr0: u32,
    pub qacr1: u32,
    pub sq: [[u32; 8]; 2],
    pub ocram: Vec<u8>,
    // BSC port A
    pub pctra: u32,
    pub pdtra: u16,
    rfcr: u16,
    // INTC
    pub icr: u16,
    pub ipra: u16,
    pub iprb: u16,
    pub iprc: u16,
    /// External IRL value (15 = no request).
    pub irl: u8,
    /// Highest pending priority (0 = none) and its INTEVT code.
    pub irq_prio: u32,
    pub irq_evt: u32,
    // TMU
    pub tocr: u8,
    pub tstr: u8,
    pub tmu: [Timer; 3],
    pub tcpr2: u32,
    // DMAC
    pub dma: [DmaChannel; 4],
    pub dmaor: u32,
    // SCIF
    pub scif_out: Vec<u8>,
    /// Everything else, by address.
    other: HashMap<u32, u32>,
    /// Clock of the next timer event (`u64::MAX` = none).
    pub next_event: u64,
}

impl Default for OnChip {
    fn default() -> Self {
        Self::new()
    }
}

impl OnChip {
    pub fn new() -> OnChip {
        let mut s = OnChip {
            pteh: 0,
            ptel: 0,
            ptea: 0,
            ttb: 0,
            tea: 0,
            mmucr: 0,
            ccr: 0,
            tra: 0,
            expevt: 0,
            intevt: 0,
            qacr0: 0,
            qacr1: 0,
            sq: [[0; 8]; 2],
            ocram: vec![0; 0x2000],
            pctra: 0,
            pdtra: 0,
            rfcr: 0,
            icr: 0,
            ipra: 0,
            iprb: 0,
            iprc: 0,
            irl: 15,
            irq_prio: 0,
            irq_evt: 0,
            tocr: 0,
            tstr: 0,
            tmu: Default::default(),
            tcpr2: 0,
            dma: [DmaChannel::default(); 4],
            dmaor: 0,
            scif_out: Vec::new(),
            other: HashMap::new(),
            next_event: u64::MAX,
        };
        for t in s.tmu.iter_mut() {
            t.tcor = 0xFFFF_FFFF;
            t.cnt = 0xFFFF_FFFF;
        }
        s
    }

    /// Recompute the highest pending interrupt.
    pub fn update_irq(&mut self) {
        let mut best = (0u32, 0u32);
        let mut offer = |prio: u32, evt: u32| {
            if prio > best.0 {
                best = (prio, evt);
            }
        };
        if self.irl < 15 {
            offer(15 - self.irl as u32, 0x200 + self.irl as u32 * 0x20);
        }
        for (i, t) in self.tmu.iter().enumerate() {
            if t.tcr & 0x120 == 0x120 {
                let prio = (self.ipra >> (12 - 4 * i)) & 0xF;
                offer(prio as u32, 0x400 + 0x20 * i as u32);
            }
        }
        let dprio = ((self.iprc >> 8) & 0xF) as u32;
        for (i, d) in self.dma.iter().enumerate() {
            if d.chcr & 6 == 6 {
                offer(dprio, 0x640 + 0x20 * i as u32);
            }
        }
        self.irq_prio = best.0;
        self.irq_evt = best.1;
    }

    fn schedule(&mut self) {
        self.next_event = self
            .tmu
            .iter()
            .map(|t| t.next_underflow())
            .min()
            .unwrap_or(u64::MAX);
    }

    /// Bring the timers to `now`.
    pub fn advance(&mut self, now: u64) {
        let mut any = false;
        for t in self.tmu.iter_mut() {
            any |= t.advance(now);
        }
        if any {
            self.update_irq();
        }
        self.schedule();
    }

    fn set_tstr(&mut self, v: u8, now: u64) {
        for (i, t) in self.tmu.iter_mut().enumerate() {
            let on = v & (1 << i) != 0;
            if on != t.running {
                t.cnt = t.count(now);
                t.base = now;
                t.running = on;
            }
        }
        self.tstr = v & 7;
        self.schedule();
    }

    /// DMA end on channel `ch` (the board ran the transfer): TE set,
    /// interrupt if enabled.
    pub fn dma_done(&mut self, ch: usize, src_end: u32, dst_end: u32) {
        let d = &mut self.dma[ch];
        d.sar = src_end;
        d.dar = dst_end;
        d.dmatcr = 0;
        d.chcr |= 2;
        self.update_irq();
    }

    /// Run an auto-request transfer that was just armed.
    fn dma_auto<B: Bus>(&mut self, b: &mut B, ch: usize) {
        let d = self.dma[ch];
        if d.chcr & 3 != 1 || self.dmaor & 7 != 1 || (d.chcr >> 8) & 0xF != 4 {
            return;
        }
        let unit = d.unit();
        let count = if d.dmatcr == 0 {
            0x100_0000
        } else {
            d.dmatcr & 0xFF_FFFF
        };
        let step = |mode: u32| -> i64 {
            match mode {
                1 => unit as i64,
                2 => -(unit as i64),
                _ => 0,
            }
        };
        let ss = step((d.chcr >> 12) & 3);
        let ds = step((d.chcr >> 14) & 3);
        let (mut s, mut t) = (d.sar & 0x1FFF_FFFF, d.dar & 0x1FFF_FFFF);
        for _ in 0..count {
            match unit {
                1 => {
                    let v = b.read8(s);
                    b.write8(t, v);
                }
                2 => {
                    let v = b.read16(s);
                    b.write16(t, v);
                }
                4 => {
                    let v = b.read32(s);
                    b.write32(t, v);
                }
                _ => {
                    let mut blk = [0u32; 8];
                    for k in 0..unit / 4 {
                        blk[k as usize] = b.read32(s + k * 4);
                    }
                    if unit == 32 {
                        b.write_burst(t, &blk);
                    } else {
                        for k in 0..unit / 4 {
                            b.write32(t + k * 4, blk[k as usize]);
                        }
                    }
                }
            }
            s = (s as i64 + ss) as u32;
            t = (t as i64 + ds) as u32;
        }
        let top = |old: u32, new: u32| (old & 0xE000_0000) | (new & 0x1FFF_FFFF);
        self.dma_done(ch, top(d.sar, s), top(d.dar, t));
    }

    /// Normalize an area 7 address to its P4 image.
    fn p4(a: u32) -> u32 {
        if a < 0x2000_0000 { a | 0xE000_0000 } else { a }
    }

    pub fn read<B: Bus>(&mut self, b: &mut B, a: u32, size: u32, now: u64, tlb: &mut Tlb) -> u32 {
        let a = Self::p4(a);
        let v = match a >> 24 {
            0xF6 => return tlb.addr_read(a),
            0xF7 => return tlb.data_read(a),
            0xF0..=0xF5 => return 0,
            _ => match a {
                0xFF00_0000 => self.pteh,
                0xFF00_0004 => self.ptel,
                0xFF00_0008 => self.ttb,
                0xFF00_000C => self.tea,
                0xFF00_0010 => self.mmucr,
                0xFF00_001C => self.ccr,
                0xFF00_0020 => self.tra,
                0xFF00_0024 => self.expevt,
                0xFF00_0028 => self.intevt,
                0xFF00_0030 => 0x040205C1, // product register (SH7091)
                0xFF00_0034 => self.ptea,
                0xFF00_0038 => self.qacr0,
                0xFF00_003C => self.qacr1,
                0xFF80_0028 => {
                    // RFCR: the refresh counter moves on.
                    self.rfcr = self.rfcr.wrapping_add(1) & 0x3FF;
                    self.rfcr as u32
                }
                0xFF80_002C => self.pctra,
                0xFF80_0030 => b.port_a_inputs(self.pctra, self.pdtra) as u32,
                0xFFD0_0000 => self.icr as u32,
                0xFFD0_0004 => self.ipra as u32,
                0xFFD0_0008 => self.iprb as u32,
                0xFFD0_000C => self.iprc as u32,
                0xFFD8_0000 => self.tocr as u32,
                0xFFD8_0004 => self.tstr as u32,
                0xFFD8_0008 | 0xFFD8_0014 | 0xFFD8_0020 => {
                    self.tmu[((a - 0xFFD8_0008) / 12) as usize].tcor
                }
                0xFFD8_000C | 0xFFD8_0018 | 0xFFD8_0024 => {
                    self.tmu[((a - 0xFFD8_000C) / 12) as usize].count(now)
                }
                0xFFD8_0010 | 0xFFD8_001C | 0xFFD8_0028 => {
                    let i = ((a - 0xFFD8_0010) / 12) as usize;
                    // A pending underflow becomes visible when read.
                    if self.tmu[i].next_underflow() <= now {
                        self.tmu[i].advance(now);
                        self.update_irq();
                        self.schedule();
                    }
                    self.tmu[i].tcr as u32
                }
                0xFFD8_002C => self.tcpr2,
                0xFFA0_0000..=0xFFA0_003F => {
                    let d = &self.dma[((a >> 4) & 3) as usize];
                    match a & 0xF {
                        0x0 => d.sar,
                        0x4 => d.dar,
                        0x8 => d.dmatcr,
                        _ => d.chcr,
                    }
                }
                0xFFA0_0040 => self.dmaor,
                0xFFE8_0010 => 0x0060, // SCFSR2: transmit FIFO empty
                0xFFE8_001C => 0,      // SCFDR2
                _ => *self.other.get(&a).unwrap_or(&0),
            },
        };
        match size {
            1 => v & 0xFF,
            2 => v & 0xFFFF,
            _ => v,
        }
    }

    pub fn write<B: Bus>(&mut self, b: &mut B, a: u32, v: u32, size: u32, now: u64, tlb: &mut Tlb) {
        let a = Self::p4(a);
        match a >> 24 {
            0xF6 => return tlb.addr_write(a, v),
            0xF7 => return tlb.data_write(a, v),
            0xF0..=0xF5 => return,
            _ => {}
        }
        match a {
            0xFF00_0000 => self.pteh = v & 0xFFFF_FCFF,
            0xFF00_0004 => self.ptel = v & 0x1FFF_FFFF,
            0xFF00_0008 => self.ttb = v,
            0xFF00_000C => self.tea = v,
            0xFF00_0010 => {
                if v & 4 != 0 {
                    tlb.flush();
                }
                self.mmucr = v & !4;
            }
            0xFF00_001C => self.ccr = v & !0x0000_0808, // ICI / OCI read as 0
            0xFF00_0020 => self.tra = v,
            0xFF00_0024 => self.expevt = v,
            0xFF00_0028 => self.intevt = v,
            0xFF00_0034 => self.ptea = v & 0xF,
            0xFF00_0038 => self.qacr0 = v & 0x1C,
            0xFF00_003C => self.qacr1 = v & 0x1C,
            0xFF80_0028 => self.rfcr = v as u16 & 0x3FF,
            0xFF80_002C => self.pctra = v,
            0xFF80_0030 => self.pdtra = v as u16,
            0xFFD0_0000 => self.icr = v as u16,
            0xFFD0_0004 => {
                self.ipra = v as u16;
                self.update_irq();
            }
            0xFFD0_0008 => {
                self.iprb = v as u16;
                self.update_irq();
            }
            0xFFD0_000C => {
                self.iprc = v as u16;
                self.update_irq();
            }
            0xFFD8_0000 => self.tocr = v as u8,
            0xFFD8_0004 => self.set_tstr(v as u8, now),
            0xFFD8_0008 | 0xFFD8_0014 | 0xFFD8_0020 => {
                self.tmu[((a - 0xFFD8_0008) / 12) as usize].tcor = v
            }
            0xFFD8_000C | 0xFFD8_0018 | 0xFFD8_0024 => {
                let t = &mut self.tmu[((a - 0xFFD8_000C) / 12) as usize];
                t.cnt = v;
                t.base = now;
                self.schedule();
            }
            0xFFD8_0010 | 0xFFD8_001C | 0xFFD8_0028 => {
                let i = ((a - 0xFFD8_0010) / 12) as usize;
                let t = &mut self.tmu[i];
                let c = t.count(now);
                // Writing 0 to UNF clears it; writing 1 leaves it.
                let unf = t.tcr & 0x100 & v as u16;
                t.tcr = (v as u16 & 0x3F) | unf;
                t.cnt = c;
                t.base = now;
                self.update_irq();
                self.schedule();
            }
            0xFFD8_002C => self.tcpr2 = v,
            0xFFA0_0000..=0xFFA0_003F => {
                let ch = ((a >> 4) & 3) as usize;
                let d = &mut self.dma[ch];
                match a & 0xF {
                    0x0 => d.sar = v,
                    0x4 => d.dar = v,
                    0x8 => d.dmatcr = v & 0xFF_FFFF,
                    _ => {
                        // TE only clears by writing 0 after reading 1.
                        let te = d.chcr & 2 & v;
                        d.chcr = (v & !2) | te;
                        self.update_irq();
                        self.dma_auto(b, ch);
                    }
                }
            }
            0xFFA0_0040 => {
                self.dmaor = (v & !6) | (self.dmaor & v & 6);
                for ch in 0..4 {
                    self.dma_auto(b, ch);
                }
            }
            0xFFE8_000C => b.serial_out(v as u8),
            _ => {
                let old = self.other.get(&a).copied().unwrap_or(0);
                let v = match size {
                    1 => (old & !0xFF) | (v & 0xFF),
                    2 => (old & !0xFFFF) | (v & 0xFFFF),
                    _ => v,
                };
                self.other.insert(a, v);
            }
        }
    }

    pub fn save(&self, w: &mut Writer) {
        for v in [
            self.pteh,
            self.ptel,
            self.ptea,
            self.ttb,
            self.tea,
            self.mmucr,
            self.ccr,
            self.tra,
            self.expevt,
            self.intevt,
            self.qacr0,
            self.qacr1,
            self.pctra,
            self.dmaor,
            self.tcpr2,
        ] {
            w.u32(v);
        }
        for q in &self.sq {
            w.u32s(q);
        }
        w.bytes(&self.ocram);
        w.u16(self.pdtra);
        w.u16(self.rfcr);
        for v in [self.icr, self.ipra, self.iprb, self.iprc] {
            w.u16(v);
        }
        w.u8(self.irl);
        w.u8(self.tocr);
        w.u8(self.tstr);
        for t in &self.tmu {
            w.u32(t.tcor);
            w.u32(t.cnt);
            w.u64(t.base);
            w.u16(t.tcr);
            w.bool(t.running);
        }
        for d in &self.dma {
            for v in [d.sar, d.dar, d.dmatcr, d.chcr] {
                w.u32(v);
            }
        }
        let mut other: Vec<_> = self.other.iter().map(|(&k, &v)| (k, v)).collect();
        other.sort();
        w.u32(other.len() as u32);
        for (k, v) in other {
            w.u32(k);
            w.u32(v);
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        for f in [
            &mut self.pteh,
            &mut self.ptel,
            &mut self.ptea,
            &mut self.ttb,
            &mut self.tea,
            &mut self.mmucr,
            &mut self.ccr,
            &mut self.tra,
            &mut self.expevt,
            &mut self.intevt,
            &mut self.qacr0,
            &mut self.qacr1,
            &mut self.pctra,
            &mut self.dmaor,
            &mut self.tcpr2,
        ] {
            *f = r.u32()?;
        }
        for q in self.sq.iter_mut() {
            let v = r.u32s()?;
            if v.len() != 8 {
                return Err("SH-4 state: store queue".into());
            }
            q.copy_from_slice(&v);
        }
        let oc = r.bytes()?;
        if oc.len() != 0x2000 {
            return Err("SH-4 state: operand cache RAM".into());
        }
        self.ocram = oc.to_vec();
        self.pdtra = r.u16()?;
        self.rfcr = r.u16()?;
        self.icr = r.u16()?;
        self.ipra = r.u16()?;
        self.iprb = r.u16()?;
        self.iprc = r.u16()?;
        self.irl = r.u8()?;
        self.tocr = r.u8()?;
        self.tstr = r.u8()?;
        for t in self.tmu.iter_mut() {
            t.tcor = r.u32()?;
            t.cnt = r.u32()?;
            t.base = r.u64()?;
            t.tcr = r.u16()?;
            t.running = r.bool()?;
        }
        for d in self.dma.iter_mut() {
            d.sar = r.u32()?;
            d.dar = r.u32()?;
            d.dmatcr = r.u32()?;
            d.chcr = r.u32()?;
        }
        self.other.clear();
        let n = r.u32()?;
        for _ in 0..n {
            let k = r.u32()?;
            let v = r.u32()?;
            self.other.insert(k, v);
        }
        self.update_irq();
        self.schedule();
        Ok(())
    }
}
