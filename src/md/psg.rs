//! SN76489-compatible PSG inside the VDP: three square-wave tone
//! channels and one noise channel, 4-bit attenuation in 2 dB steps.
//!
//! Clocked from the Z80 clock divided by 16 (one tick every 240 master
//! clocks). Tone periods of 0 and 1 hold the output high (games play
//! samples through the volume register that way). Noise: a 16-bit
//! shift register, white noise taps bits 0 and 3, periodic noise
//! recirculates bit 0; rates N/512, N/1024, N/2048 or tone 3's period.

use aruan_snap::{Reader, Writer};

/// Master clocks per PSG tick.
pub const TICK_MCLK: u64 = 15 * 16;

pub struct Psg {
    tone: [u16; 3],
    vol: [u8; 4],
    noise: u8,
    counter: [u16; 4],
    out: [bool; 4],
    lfsr: u16,
    latch: u8,
    amp: [i32; 16],
}

impl Psg {
    pub fn new() -> Psg {
        let mut amp = [0i32; 16];
        for (i, a) in amp.iter_mut().enumerate().take(15) {
            *a = (8191.0 * 10f64.powf(-(i as f64) * 2.0 / 20.0)).round() as i32;
        }
        Psg {
            tone: [0; 3],
            vol: [15; 4],
            noise: 0,
            counter: [0; 4],
            out: [false; 4],
            lfsr: 0x8000,
            latch: 0,
            amp,
        }
    }

    pub fn reset(&mut self) {
        let amp = self.amp;
        *self = Psg::new();
        self.amp = amp;
    }

    pub fn write(&mut self, v: u8) {
        if v & 0x80 != 0 {
            self.latch = (v >> 4) & 7;
            let ch = (self.latch >> 1) as usize;
            if self.latch & 1 != 0 {
                self.vol[ch] = v & 15;
            } else if ch < 3 {
                self.tone[ch] = (self.tone[ch] & 0x3F0) | (v as u16 & 15);
            } else {
                self.noise = v & 7;
                self.lfsr = 0x8000;
            }
        } else {
            let ch = (self.latch >> 1) as usize;
            if self.latch & 1 != 0 {
                self.vol[ch] = v & 15;
            } else if ch < 3 {
                self.tone[ch] = (self.tone[ch] & 15) | ((v as u16 & 0x3F) << 4);
            } else {
                self.noise = v & 7;
                self.lfsr = 0x8000;
            }
        }
    }

    /// One tick; returns the mixed output (unipolar, 0..4 x 8191).
    #[inline]
    pub fn tick(&mut self) -> i32 {
        let mut sum = 0;
        for c in 0..3 {
            let p = self.tone[c];
            if p <= 1 {
                self.out[c] = true;
            } else {
                if self.counter[c] == 0 {
                    self.counter[c] = p;
                    self.out[c] = !self.out[c];
                }
                self.counter[c] -= 1;
            }
            if self.out[c] {
                sum += self.amp[self.vol[c] as usize];
            }
        }
        let np = match self.noise & 3 {
            3 => self.tone[2].max(1),
            n => 0x10 << n,
        };
        if self.counter[3] == 0 {
            self.counter[3] = np;
            self.out[3] = !self.out[3];
            if self.out[3] {
                let fb = if self.noise & 4 != 0 {
                    (self.lfsr ^ (self.lfsr >> 3)) & 1
                } else {
                    self.lfsr & 1
                };
                self.lfsr = (self.lfsr >> 1) | (fb << 15);
            }
        }
        self.counter[3] -= 1;
        if self.lfsr & 1 != 0 {
            sum += self.amp[self.vol[3] as usize];
        }
        sum
    }

    pub fn debug_report(&self) -> String {
        format!(
            "PSG tone {:03X} {:03X} {:03X} noise {:X} vol {:X} {:X} {:X} {:X}\n",
            self.tone[0],
            self.tone[1],
            self.tone[2],
            self.noise,
            self.vol[0],
            self.vol[1],
            self.vol[2],
            self.vol[3]
        )
    }

    pub fn save(&self, w: &mut Writer) {
        w.u16s(&self.tone);
        w.bytes(&self.vol);
        w.u8(self.noise);
        w.u16s(&self.counter);
        for o in self.out {
            w.bool(o);
        }
        w.u16(self.lfsr);
        w.u8(self.latch);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        r.u16s_into(&mut self.tone)?;
        r.bytes_into(&mut self.vol)?;
        self.noise = r.u8()?;
        r.u16s_into(&mut self.counter)?;
        for o in &mut self.out {
            *o = r.bool()?;
        }
        self.lfsr = r.u16()?;
        self.latch = r.u8()?;
        Ok(())
    }
}

impl Default for Psg {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tone_period_and_volume() {
        let mut p = Psg::new();
        p.write(0x80 | 0x0E); // tone 0 low nibble E
        p.write(0x01); // high bits: period 0x1E
        p.write(0x90); // volume 0 (loudest)
        let s: Vec<i32> = (0..600).map(|_| p.tick()).collect();
        let edges = s.windows(2).filter(|w| w[0] == 0 && w[1] > 0).count();
        // One period = 2 x 0x1E ticks.
        assert!((9..=10).contains(&edges), "{edges}");
        assert_eq!(*s.iter().max().unwrap(), 8191);
        p.write(0x9F); // off
        assert!((0..100).all(|_| p.tick() == 0));
    }

    #[test]
    fn volume_steps_are_2db() {
        let p = Psg::new();
        let r = p.amp[1] as f64 / p.amp[0] as f64;
        assert!((r - 0.794).abs() < 0.01);
        assert_eq!(p.amp[15], 0);
    }

    #[test]
    fn white_noise_is_not_constant() {
        let mut p = Psg::new();
        p.write(0xE4); // white noise, rate N/512
        p.write(0xF0);
        let s: Vec<i32> = (0..20_000).map(|_| p.tick()).collect();
        let ones = s.iter().filter(|&&v| v > 0).count();
        assert!(ones > 5000 && ones < 15_000, "{ones}");
    }
}
