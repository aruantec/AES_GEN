use super::*;

impl Hardware {
    // Sub-CPU BIOS entry points. Commands return status through carry,
    // registers, and the shared drive status block at $5E80.
    pub(super) fn service(&mut self, c: &mut M68000) {
        let cmd = c.d[0] as u16;
        self.last_call = cmd;
        let a = c.a[0];
        c.sr &= !1;
        if c.pc == 0x5f16 {
            self.backup(cmd, c);
            return;
        }
        match cmd {
            // A seek precedes the first sector. Subsequent sectors are
            // paced by the CDC without re-entering the seek state.
            0x17 | 0x20 | 0x21 => {
                self.pos = 0;
                self.prg[0x5e81] = 8;
                self.sector_ready = self.sector_tick.max(self.ticks + 4096);
                self.paused = false;
                self.limit = 0;
                self.lba = self.get32(a) & 0xffffff;
                let n = self.get32(a.wrapping_add(4));
                self.left = match cmd {
                    0x20 => n,
                    0x21 => n.saturating_sub(self.lba).saturating_add(1),
                    _ => u32::MAX,
                };
                self.reg[4] &= 7;
            }
            0x80 => {}
            0x85 => {
                self.volume = (c.d[1] & 0x7fff).min(1024);
                self.target = self.volume;
            }
            0x86 => {
                self.target = (c.d[1] >> 16 & 0x7fff).min(1024);
                self.fade = c.d[1] & 65535;
                if self.fade == 0 {
                    self.volume = self.target
                }
            }
            0x83 => {
                let num = c.d[1] as u16 as usize;
                if let Some(t) = self.drive.media.tracks.get(num.wrapping_sub(1)) {
                    let mut stamp = msf(t.start);
                    stamp[3] = num as u8;
                    c.d[0] = u32::from_be_bytes(stamp);
                    c.d[1] = if t.audio { 0 } else { 255 };
                } else {
                    c.d[0] = 0
                }
            }
            0x81 => {
                let playing = self.audio < self.limit;
                let info = &mut self.prg[0x5e80..0x5ea0];
                info[0] = if self.reading_toc {
                    0x20
                } else if self.seeking {
                    self.seeking = false;
                    8
                } else if self.paused {
                    5
                } else if playing {
                    1
                } else {
                    0
                };
                self.reading_toc = false;
                info[1] = if info[1] == 8 && self.ticks < self.sector_ready {
                    8
                } else {
                    u8::from(self.left != 0)
                };
                info[4] = if playing { 1 } else { 4 };
                let tracks = &self.drive.media.tracks;
                let pos = if playing { self.audio / 588 } else { self.lba };
                info[7] = tracks.partition_point(|t| t.start <= pos) as u8;
                info[8..12].copy_from_slice(&msf(pos.min(500000)));
                let rel = pos.saturating_sub(
                    tracks
                        .get((info[7] as usize).wrapping_sub(1))
                        .map_or(0, |t| t.start),
                );
                info[12..16].copy_from_slice(&[
                    bcd(rel / 4500),
                    bcd(rel / 75 % 60),
                    bcd(rel % 75),
                    0,
                ]);
                info[11] = if playing { 0 } else { 4 };
                info[19] = info[11];
                info[16] = 1;
                info[17] = tracks.len() as u8;
                if let Some(t) = tracks.last() {
                    info[20..24].copy_from_slice(&msf(t.end))
                }
                set(info, 24, 0x04000000 | (self.volume << 4));
                info[28..32].copy_from_slice(&self.buf[12..16]);
                c.a[0] = 0x5e80;
            }
            0x89 => {
                self.irq &= !32;
                self.left = 0;
                self.reg[4] &= 7
            }
            0x8a => {
                if self.left == 0 || self.ticks < self.sector_ready {
                    c.sr |= 1
                }
            }
            0x8b => {
                if self.pos == 0xffff && self.reg[4] & 7 == 3 {
                    self.lba = self.lba.wrapping_add(1);
                    self.left = self.left.saturating_sub(1);
                }
                if self.left == 0 || !self.drive.media.sector(self.lba, &mut self.buf) {
                    c.sr |= 1;
                    return;
                }
                self.buf[12..16].copy_from_slice(&msf(self.lba));
                c.d[0] = long(&self.buf, 12);
                self.pos = 0;
                let dest = self.reg[4] & 7;
                self.reg[4] = dest | 64;
                if matches!(dest, 4 | 5 | 7) {
                    let addr = word(&self.reg, 10) as usize;
                    for i in 0..2048 {
                        let v = self.buf[16 + i];
                        match dest {
                            4 => {
                                self.wave
                                    [((self.pcm[7] as usize & 15) * 4096 + addr * 4 + i) & 65535] =
                                    v
                            }
                            5 => self.prg[(addr * 8 + i) & 0x7ffff] = v,
                            _ => {
                                let j = self.mapped(addr * 8 + i, true);
                                self.ram[j] = v
                            }
                        }
                    }
                    put(
                        &mut self.reg,
                        10,
                        (addr as u16).wrapping_add(if dest == 4 { 512 } else { 256 }),
                    );
                    self.reg[4] = dest | 128;
                }
            }
            0x8c => {
                for (p, n, off) in [(0, 2048, 16), (1, 4, 12)] {
                    for i in 0..n {
                        self.write8(c.a[p].wrapping_add(i as u32), self.buf[off + i])
                    }
                    c.a[p] = c.a[p].wrapping_add(n as u32);
                }
                self.reg[4] = self.reg[4] & 7 | 128;
                self.pos = 0xffff;
            }
            0x8d => {
                self.pos = 0;
                self.sector_ready = self.sector_tick;
                self.left = self.left.saturating_sub(1);
                self.lba = self.lba.wrapping_add(1);
                self.reg[4] &= 0x87;
                if self.left == 0 {
                    self.prg[0x5e81] = 0
                }
            }
            0x10 => {
                self.limit = 0;
                self.left = 0;
                self.reading_toc = true;
                self.paused = false
            }
            0x02 => {
                self.limit = 0;
                self.paused = false
            }
            3 | 8 => self.paused = true,
            0x15 | 0x19 => {
                let num = self.read16(a) as usize;
                if let Some(t) = self.drive.media.tracks.get(num.wrapping_sub(1)) {
                    self.audio = t.start * 588;
                    self.limit = t.end * 588;
                    self.repeat = 0;
                }
                self.paused = true;
                self.seeking = true;
            }
            0x16 | 0x18 => {
                self.prg[0x5e81] = 8;
                self.paused = true;
                self.seeking = true;
                self.left = 0;
                self.sector_ready = self.sector_tick.max(self.ticks + 4096);
            }
            0x14 => {
                let time = self.get32(a).to_be_bytes();
                let decode = |x: u8| (x >> 4) as u32 * 10 + (x & 15) as u32;
                let lba = (decode(time[0]) * 4500 + decode(time[1]) * 75 + decode(time[2]))
                    .saturating_sub(150);
                self.seeking = true;
                self.audio = lba * 588;
                self.repeat = 0;
                self.paused = false;
                self.limit = self.drive.media.tracks.last().map_or(0, |t| t.end * 588);
            }
            4 | 9 => self.paused = false,
            0x11..=0x13 => {
                let track = self.read16(a) as usize;
                if let Some(t) = self
                    .drive
                    .media
                    .tracks
                    .get(track.wrapping_sub(1))
                    .filter(|t| t.audio)
                {
                    self.seeking = true;
                    self.paused = false;
                    self.audio = t.start * 588;
                    self.limit = t.end * 588;
                    self.repeat = if cmd == 0x13 { self.audio } else { 0 };
                }
            }
            _ => {}
        }
    }
    fn backup(&mut self, cmd: u16, c: &mut M68000) {
        // 64-byte blocks grow upward; 16-byte directory records grow
        // downward. Keep two blocks clear for the volume information.
        let mut name = [0u8; 11];
        if matches!(cmd, 2..=5 | 8) {
            for (i, b) in name.iter_mut().enumerate() {
                *b = self.read8(c.a[0].wrapping_add(i as u32))
            }
        }
        let mut end = 0;
        let mut dir = 8064;
        let mut found = None;
        while dir >= end + 16 {
            let rec = dir - 16;
            let blocks = word(&self.bram, rec + 12) as usize;
            if blocks == 0 || end + blocks * 64 > rec {
                break;
            }
            if self.bram[rec..rec + 11] == name {
                found = Some((rec, end, blocks))
            }
            end += blocks * 64;
            dir = rec;
        }
        let ptr = c.a[1];
        match cmd {
            0 | 1 => {
                for (i, &v) in b"INTERNAL RAM".iter().enumerate() {
                    self.write8(ptr.wrapping_add(i as u32), v)
                }
                c.d[0] = ((dir - end).saturating_sub(16) / 64) as u32;
                c.d[1] = ((8064 - dir) / 16) as u32;
            }
            2 | 3 | 8 => {
                let Some((rec, start, count)) = found else {
                    c.sr |= 1;
                    return;
                };
                let mode = self.bram[rec + 11];
                let bytes = count * if mode == 0 { 64 } else { 32 };
                if cmd == 2 {
                    c.a[0] = 0xfe0001 + start as u32 * 2
                } else {
                    for i in 0..bytes {
                        let p = ptr.wrapping_add(i as u32);
                        let data = self.bram[start + i];
                        if cmd == 3 {
                            self.write8(p, data)
                        } else if self.read8(p) != data {
                            c.sr |= 1;
                            return;
                        }
                    }
                }
                c.d[0] = count as u32;
                c.d[1] = mode as u32;
            }
            4 | 5 => {
                let mode = self.read8(c.a[0].wrapping_add(11));
                let count = self.read16(c.a[0].wrapping_add(12)) as usize;
                if cmd == 4
                    && (count == 0
                        || count * 64 + 16 > dir - end + found.map_or(0, |(_, _, n)| n * 64 + 16))
                {
                    c.sr |= 1;
                    return;
                }
                if let Some((rec, start, n)) = found {
                    self.bram.copy_within(start + n * 64..end, start);
                    end -= n * 64;
                    self.bram.copy_within(dir..rec, dir + 16);
                    self.bram[dir..dir + 16].fill(0);
                    dir += 16;
                } else if cmd == 5 {
                    c.sr |= 1;
                    return;
                }
                if cmd == 4 {
                    dir -= 16;
                    self.bram[dir..dir + 11].copy_from_slice(&name);
                    self.bram[dir + 11] = mode;
                    put(&mut self.bram, dir + 12, count as u16);
                    for i in 0..count * if mode == 0 { 64 } else { 32 } {
                        self.bram[end + i] = self.read8(ptr.wrapping_add(i as u32))
                    }
                }
                self.dirty = true;
            }
            6 => {
                self.bram.fill(0);
                self.dirty = true
            }
            _ => c.sr |= 1,
        }
    }
}
