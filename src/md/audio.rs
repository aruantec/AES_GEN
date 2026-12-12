//! Sound output: the YM2612 and the PSG run on the master clock, are
//! mixed at the YM2612's sample rate (master clock / 1008) with an
//! optional external source (the 32X's PWM), DC-blocked, and resampled
//! to 48 kHz stereo.

use aruan_snap::{Reader, Writer};

use super::psg::{Psg, TICK_MCLK};
use super::ym2612::{SAMPLE_MCLK, Ym2612};

pub const AUDIO_HZ: u32 = 48_000;

/// Output units per YM2612 DAC step (9-bit channel outputs).
const YM_GAIN: f32 = 20.0;
/// Output units per PSG unit (a full-volume PSG channel is 8191).
const PSG_GAIN: f32 = 0.47;
/// Output units per unit of the external source (a PWM channel at full
/// swing is 1.0).
const EXT_GAIN: f32 = 9000.0;

pub struct Audio {
    pub ym: Ym2612,
    pub psg: Psg,
    /// Master clock of the next YM2612 sample.
    next_ym: u64,
    /// Master clock of the next PSG tick.
    next_psg: u64,
    /// Input samples per output sample.
    ratio: f64,
    frac: f64,
    prev: [f32; 2],
    dc_x: [f32; 2],
    dc_y: [f32; 2],
    out: Vec<i16>,
    /// Peak absolute sample since the last `take` (diagnostics).
    pub peak: i32,
    /// External source: level changes (master clock, left, right), in
    /// time order; each is heard from the first sample at or after it.
    pub ext_log: Vec<(u64, [f32; 2])>,
    /// External level now.
    pub ext_level: [f32; 2],
}

impl Audio {
    pub fn new(mclk_hz: f64) -> Audio {
        Audio {
            ym: Ym2612::new(),
            psg: Psg::new(),
            next_ym: SAMPLE_MCLK,
            next_psg: TICK_MCLK,
            ratio: mclk_hz / SAMPLE_MCLK as f64 / AUDIO_HZ as f64,
            frac: 0.0,
            prev: [0.0; 2],
            dc_x: [0.0; 2],
            dc_y: [0.0; 2],
            out: Vec::with_capacity(4096),
            peak: 0,
            ext_log: Vec::new(),
            ext_level: [0.0; 2],
        }
    }

    pub fn set_clock(&mut self, mclk_hz: f64) {
        self.ratio = mclk_hz / SAMPLE_MCLK as f64 / AUDIO_HZ as f64;
    }

    /// Produce every sample due up to master clock `t`.
    pub fn run_until(&mut self, t: u64) {
        while self.next_ym <= t {
            let mut psg = 0i64;
            let mut n = 0;
            while self.next_psg <= self.next_ym {
                psg += self.psg.tick() as i64;
                n += 1;
                self.next_psg += TICK_MCLK;
            }
            let psg = if n > 0 { psg as f32 / n as f32 } else { 0.0 };
            let (l, r) = self.ym.clock();
            if !self.ext_log.is_empty() {
                self.apply_ext(self.next_ym);
            }
            self.next_ym += SAMPLE_MCLK;
            let x = [
                l as f32 * YM_GAIN + psg * PSG_GAIN + self.ext_level[0] * EXT_GAIN,
                r as f32 * YM_GAIN + psg * PSG_GAIN + self.ext_level[1] * EXT_GAIN,
            ];
            self.push(x);
        }
    }

    /// Take the external level changes due by master clock `t`.
    fn apply_ext(&mut self, t: u64) {
        let n = self.ext_log.iter().take_while(|e| e.0 <= t).count();
        if n > 0 {
            self.ext_level = self.ext_log[n - 1].1;
            self.ext_log.drain(..n);
        }
    }

    fn push(&mut self, x: [f32; 2]) {
        // DC blocker (the DAC's offsets and the unipolar PSG).
        let mut y = [0f32; 2];
        for i in 0..2 {
            y[i] = x[i] - self.dc_x[i] + 0.9995 * self.dc_y[i];
            self.dc_x[i] = x[i];
            self.dc_y[i] = y[i];
        }
        while self.frac <= 1.0 {
            let f = self.frac as f32;
            for i in 0..2 {
                let v = (self.prev[i] + (y[i] - self.prev[i]) * f).round() as i32;
                self.peak = self.peak.max(v.abs());
                self.out.push(v.clamp(-32768, 32767) as i16);
            }
            self.frac += self.ratio;
        }
        self.frac -= 1.0;
        self.prev = y;
    }

    pub fn take(&mut self, dst: &mut Vec<i16>) {
        dst.append(&mut self.out);
    }

    pub fn save(&self, w: &mut Writer) {
        self.ym.save(w);
        self.psg.save(w);
        w.u64(self.next_ym);
        w.u64(self.next_psg);
        w.f64(self.frac);
        for v in self.prev.iter().chain(&self.dc_x).chain(&self.dc_y) {
            w.f64(*v as f64);
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        self.ym.load(r)?;
        self.psg.load(r)?;
        self.next_ym = r.u64()?;
        self.next_psg = r.u64()?;
        self.frac = r.f64()?;
        for i in 0..2 {
            self.prev[i] = r.f64()? as f32;
        }
        for i in 0..2 {
            self.dc_x[i] = r.f64()? as f32;
        }
        for i in 0..2 {
            self.dc_y[i] = r.f64()? as f32;
        }
        self.out.clear();
        Ok(())
    }
}
