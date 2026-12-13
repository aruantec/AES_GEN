use super::*;

impl Hardware {
    // The trace table supplies a new affine transform on every output line.
    // Source positions are 13.3 fixed point and increments carry 11 fraction bits.
    pub(super) fn draw_stamps(&mut self) {
        let r = &self.reg;
        let flags = r[0x59];
        let size = if flags & 2 == 0 { 16 } else { 32 };
        let side = if flags & 4 == 0 { 256 } else { 4096 };
        let tiles = side / size;
        let map = if tiles == 256 {
            0x20000
        } else {
            (word(r, 0x5a) as usize * 4) & !(tiles * tiles * 2 - 1)
        };
        let stride = (r[0x5d] as usize & 31) + 1;
        let base = word(r, 0x5e) as usize * 4;
        let offset = r[0x61] as usize;
        let width = word(r, 0x62) as usize & 511;
        let height = word(r, 0x64) as usize & 255;
        let table = word(r, 0x66) as usize * 4;
        let priority = r[3] >> 3 & 3;
        let ram = &mut self.ram;
        for row in 0..height {
            let at = table + row * 8;
            let mut x = (word(ram, at & 0x3fffe) as i32) << 8;
            let mut y = (word(ram, (at + 2) & 0x3fffe) as i32) << 8;
            let dx = word(ram, (at + 4) & 0x3fffe) as i16 as i32;
            let dy = word(ram, (at + 6) & 0x3fffe) as i16 as i32;
            let dest = base + ((offset >> 3 & 7) + row) * 4;
            for col in 0..width {
                let u = (x >> 11) as usize;
                let v = (y >> 11) as usize;
                x += dx;
                y += dy;
                let mut color = 0;
                if flags & 1 != 0 || (u < side && v < side) {
                    let cell = (v % side / size) * tiles + u % side / size;
                    let id = word(ram, (map + cell * 2) & 0x3fffe) as usize;
                    let stamp = id & if size == 16 { 0x7ff } else { 0x7fc };
                    if stamp != 0 {
                        let (mut a, mut b) = (u % size, v % size);
                        let edge = size - 1;
                        if id & 0x8000 != 0 {
                            a ^= edge
                        }
                        (a, b) = match id >> 13 & 3 {
                            1 => (b, edge - a),
                            2 => (edge - a, edge - b),
                            3 => (edge - b, a),
                            _ => (a, b),
                        };
                        let index = stamp * 128 + (a / 8) * size * 4 + b * 4 + (a & 7) / 2;
                        color = (ram[index & 0x3ffff] >> ((1 - a % 2) * 4)) & 15;
                    }
                }
                let px = col + (offset & 7);
                let d = &mut ram[(dest + px / 8 * stride * 32 + (px & 7) / 2) & 0x3ffff];
                let shift = (1 - px % 2) * 4;
                if priority == 1 && *d & (15 << shift) != 0 || priority >= 2 && color == 0 {
                    continue;
                }
                *d = (*d & !(15 << shift)) | (color << shift);
            }
        }
        self.reg[0x58] = 0x80;
        self.gfx_until = self.ticks + 64 + (height * (width * 3 + 12)) as u64;
    }
}
