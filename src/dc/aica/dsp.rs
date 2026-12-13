//! The AICA's effect DSP: 128 steps per sample over TEMP, MEMS, MIXS
//! and the ring buffer in wave memory, results to EFREG.

use aruan_snap::{Reader, Result, Writer};

#[derive(Default)]
pub struct Dsp {
    /// Per-sample inputs from the channels (MIXS 0-15).
    pub mixs: [f32; 16],
}

impl Dsp {
    pub fn mix_in(&mut self, isel: usize, v: f32) {
        self.mixs[isel & 15] += v;
    }

    /// Run one sample; returns EFREG 0-15.
    pub fn run(&mut self, _regs: &[u8], _wave: &mut [u8]) -> [i32; 16] {
        self.mixs = [0.0; 16];
        [0; 16]
    }

    pub fn save(&self, _w: &mut Writer) {}

    pub fn load(&mut self, _r: &mut Reader) -> Result<()> {
        Ok(())
    }
}
