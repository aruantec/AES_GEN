use super::*;

impl Hardware {
    // One RF5C164 sample per 384 sub-CPU clocks. The sample address
    // runs even while the channel's envelope is silent.
    pub(super) fn pcm_tick(&mut self) -> [i16; 2] {
        if self.pcm[9] & 128 == 0 {
            return [0; 2];
        }
        let mut out = [0i32; 2];
        for (n, pos) in self.frac.iter_mut().enumerate() {
            if self.pcm[8] & (1 << n) != 0 {
                continue;
            }
            let ch = &self.pcm[16 + 8 * n..];
            let mut sample = self.wave[(*pos >> 11) as usize & 65535];
            if sample == 255 {
                *pos = (u16::from_le_bytes([ch[4], ch[5]]) as u32) << 11;
                sample = self.wave[(*pos >> 11) as usize];
                if sample == 255 {
                    continue;
                }
            }
            let mag = (sample & 127) as i32 * ch[0] as i32;
            let v = if sample & 128 == 0 { -mag } else { mag };
            out[0] += v * (ch[1] & 15) as i32 / 32;
            out[1] += v * (ch[1] >> 4) as i32 / 32;
            *pos = pos.wrapping_add(u16::from_le_bytes([ch[2], ch[3]]) as u32) & 0x7ffffff;
        }
        out.map(|s| s.clamp(-32768, 32767) as i16)
    }
    pub(super) fn mix(&mut self, a: &mut [i16]) {
        for pair in a.chunks_exact_mut(2) {
            const PERIOD: u32 = 384 * 48000;
            self.pcm_phase += 12_500_000;
            if self.pcm_phase >= PERIOD {
                self.pcm_phase -= PERIOD;
                self.pcm_sample = self.pcm_queue.pop_front().unwrap_or([0; 2]);
            }
            let next = self.pcm_queue.front().copied().unwrap_or(self.pcm_sample);
            for k in 0..2 {
                let last = self.pcm_sample[k] as i32;
                let sample = last
                    + (next[k] as i32 - last) * ((self.pcm_phase >> 10) as i32)
                        / (PERIOD >> 10) as i32;
                pair[k] = pair[k].saturating_add(sample as i16);
            }
            if !self.paused && self.audio < self.limit {
                let i = (self.audio % 588) as usize * 4;
                if i == 0 && !self.drive.media.sector(self.audio / 588, &mut self.sound) {
                    self.limit = 0;
                    continue;
                }
                for (k, v) in pair.iter_mut().enumerate() {
                    let s = i16::from_le_bytes([self.sound[i + 2 * k], self.sound[i + 2 * k + 1]]);
                    *v = v.saturating_add((s as i32 * self.volume as i32 / 1024) as i16)
                }
                self.phase += 44100;
                if self.phase >= 48000 {
                    self.phase -= 48000;
                    self.audio += 1;
                    if self.audio == self.limit && self.repeat != 0 {
                        self.audio = self.repeat
                    }
                }
            }
        }
    }
}
