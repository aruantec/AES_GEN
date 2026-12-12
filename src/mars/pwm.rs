//! PWM sound: two pulse-width channels with three-entry FIFOs, a cycle
//! counter on the SH-2 clock, the timer interrupt and the DREQ that lets
//! an SH-2 DMA channel feed the FIFOs.
//!
//! Every cycle (cycle register - 1 SH-2 clocks) each channel takes the
//! next width from its FIFO (holding the last one when empty); every
//! TM cycles (16 when TM = 0) the timer interrupts the SH-2s and, with
//! RTP set, requests a DMA transfer.

use aruan_snap::{Reader, Writer};

#[derive(Clone, Default)]
struct Fifo {
    q: [u16; 3],
    n: usize,
}

impl Fifo {
    fn push(&mut self, v: u16) {
        if self.n == 3 {
            // Full: the oldest entry is dropped.
            self.q.copy_within(1..3, 0);
            self.n = 2;
        }
        self.q[self.n] = v & 0xFFF;
        self.n += 1;
    }
    fn pop(&mut self) -> Option<u16> {
        if self.n == 0 {
            return None;
        }
        let v = self.q[0];
        self.q.copy_within(1..3, 0);
        self.n -= 1;
        Some(v)
    }
    /// FULL (bit 15) / EMPTY (bit 14).
    fn flags(&self) -> u16 {
        ((self.n == 3) as u16) << 15 | ((self.n == 0) as u16) << 14
    }
}

pub struct Pwm {
    /// Control: TM3-0 (11-8), RTP (7), RMD (3-2), LMD (1-0).
    pub ctrl: u16,
    pub cycle: u16,
    fifo: [Fifo; 2],
    /// Width now output by the left and right channel registers.
    pub width: [u16; 2],
    /// Cycles until the next timer event.
    timer: u32,
    /// Output (left, right) last reported.
    pub level: [f32; 2],
}

/// What a PWM cycle produced.
#[derive(Default)]
pub struct Tick {
    pub irq: bool,
    pub dreq: bool,
    pub changed: bool,
}

impl Pwm {
    pub fn new() -> Pwm {
        Pwm {
            ctrl: 0,
            cycle: 0,
            fifo: Default::default(),
            width: [0; 2],
            timer: 16,
            level: [0.0; 2],
        }
    }

    /// Entries waiting in the left / right FIFO.
    pub fn queued(&self) -> [usize; 2] {
        [self.fifo[0].n, self.fifo[1].n]
    }

    /// SH-2 clocks per cycle; None = the counter is stopped (both
    /// channels off, or cycle register 1).
    pub fn period(&self) -> Option<u32> {
        if self.ctrl & 0xF == 0 {
            return None;
        }
        let c = (self.cycle & 0xFFF) as u32;
        match c {
            0 => Some(4095),
            1 => None,
            _ => Some(c - 1),
        }
    }

    fn tm(&self) -> u32 {
        match (self.ctrl >> 8) & 15 {
            0 => 16,
            n => n as u32,
        }
    }

    /// `md`: the access comes from the Mega Drive side (TM and RTP are
    /// read-only there).
    pub fn write(&mut self, off: u32, v: u16, size: u8, md: bool) {
        let (o, val, mask) = if size == 1 {
            if off & 1 == 0 {
                (off & 0xE, v << 8, 0xFF00u16)
            } else {
                (off & 0xE, v & 0xFF, 0x00FF)
            }
        } else {
            (off & 0xE, v, 0xFFFF)
        };
        match o {
            0x0 => {
                let wmask = if md { 0x000F } else { 0x0F8F } & mask;
                let old_tm = self.tm();
                self.ctrl = (self.ctrl & !wmask) | (val & wmask);
                if self.tm() != old_tm {
                    self.timer = self.tm();
                }
            }
            0x2 => self.cycle = ((self.cycle & !mask) | (val & mask)) & 0xFFF,
            // Pulse widths: byte writes land on their half of the 12 bits.
            0x4 | 0x6 | 0x8 => {
                if size == 1 && mask == 0xFF00 {
                    return;
                }
                let w = val & 0xFFF;
                match o {
                    0x4 => self.fifo[0].push(w),
                    0x6 => self.fifo[1].push(w),
                    _ => {
                        self.fifo[0].push(w);
                        self.fifo[1].push(w);
                    }
                }
            }
            _ => {}
        }
    }

    pub fn read(&self, off: u32) -> u16 {
        match off & 0xE {
            0x0 => self.ctrl & 0x0F8F,
            0x2 => self.cycle,
            0x4 => self.fifo[0].flags(),
            0x6 => self.fifo[1].flags(),
            0x8 => {
                let full = self.fifo[0].n == 3 || self.fifo[1].n == 3;
                let empty = self.fifo[0].n == 0 && self.fifo[1].n == 0;
                (full as u16) << 15 | (empty as u16) << 14
            }
            _ => 0,
        }
    }

    /// One cycle of the counter.
    pub fn tick(&mut self) -> Tick {
        let mut t = Tick::default();
        for ch in 0..2 {
            if let Some(w) = self.fifo[ch].pop() {
                if w != self.width[ch] {
                    t.changed = true;
                }
                self.width[ch] = w;
            }
        }
        self.timer = self.timer.saturating_sub(1);
        if self.timer == 0 {
            self.timer = self.tm();
            t.irq = true;
            t.dreq = self.ctrl & 0x80 != 0;
        }
        if t.changed {
            self.update_level();
        }
        t
    }

    /// The output: each channel register routed by LMD / RMD, as a
    /// fraction of full swing (-1..1).
    pub fn update_level(&mut self) {
        let c = match self.cycle & 0xFFF {
            0 => 4095.0,
            n => n as f32,
        };
        let amp = |w: u16| -> f32 {
            if w == 0 {
                0.0
            } else {
                ((w as f32 - 1.0) / c * 2.0 - 1.0).clamp(-1.0, 1.0)
            }
        };
        let (l, r) = (amp(self.width[0]), amp(self.width[1]));
        let mut out = [0.0f32; 2];
        match self.ctrl & 3 {
            1 => out[0] += l,
            2 => out[1] += l,
            _ => {}
        }
        match (self.ctrl >> 2) & 3 {
            1 => out[1] += r,
            2 => out[0] += r,
            _ => {}
        }
        self.level = out;
    }

    pub fn save(&self, w: &mut Writer) {
        w.u16(self.ctrl);
        w.u16(self.cycle);
        for f in &self.fifo {
            w.u16s(&f.q);
            w.u8(f.n as u8);
        }
        w.u16s(&self.width);
        w.u32(self.timer);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        self.ctrl = r.u16()?;
        self.cycle = r.u16()?;
        for f in &mut self.fifo {
            r.u16s_into(&mut f.q)?;
            f.n = (r.u8()? as usize).min(3);
        }
        r.u16s_into(&mut self.width)?;
        self.timer = r.u32()?.max(1);
        self.update_level();
        Ok(())
    }
}

impl Default for Pwm {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fifo_feeds_one_width_per_cycle_and_drops_oldest() {
        let mut p = Pwm::new();
        p.write(0x0, 0x0105, 2, false); // TM = 1, L -> left, R -> right
        p.write(0x2, 1047, 2, false);
        assert_eq!(p.period(), Some(1046));
        for w in [10, 20, 30, 40] {
            p.write(0x4, w, 2, false);
        }
        // FULL after three; the fourth pushed out the first.
        assert_eq!(p.read(0x4) & 0x8000, 0x8000);
        let t = p.tick();
        assert!(t.irq && !t.dreq);
        assert_eq!(p.width[0], 20);
        p.tick();
        p.tick();
        assert_eq!(p.width[0], 40);
        assert_eq!(p.read(0x4) & 0x4000, 0x4000);
        p.tick();
        assert_eq!(p.width[0], 40, "an empty FIFO holds the width");
    }

    #[test]
    fn timer_interval_and_dreq() {
        let mut p = Pwm::new();
        p.write(0x0, 0x0385, 2, false); // TM = 3, RTP
        p.write(0x2, 100, 2, false);
        let irqs: Vec<bool> = (0..6).map(|_| p.tick().irq).collect();
        assert_eq!(irqs, [false, false, true, false, false, true]);
        p.write(0x0, 0x0005, 2, true); // MD side: TM / RTP stay
        assert_eq!(p.ctrl & 0xF80, 0x380);
    }

    #[test]
    fn mono_writes_both_and_routing_swaps() {
        let mut p = Pwm::new();
        p.write(0x0, 0x0006, 2, false); // L -> right, R -> right? (RMD=1 -> R)
        p.write(0x2, 101, 2, false);
        p.write(0x8, 101, 2, false);
        p.tick();
        assert_eq!(p.width, [101, 101]);
        assert_eq!(p.level[0], 0.0);
        assert!(p.level[1] > 1.5);
    }
}
