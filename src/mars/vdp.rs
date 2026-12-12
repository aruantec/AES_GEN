//! The 32X video chip: two 1-Mbit frame buffers (one displayed, one
//! mapped for drawing), the 256-colour palette, packed-pixel /
//! direct-colour / run-length lines through the line table, the
//! one-dot screen shift, auto fill, and the overwrite image.
//!
//! Lines are taken from the displayed buffer when they start (offset 0
//! of the line, like the Mega Drive picture) with the registers as they
//! are then; the frame is composited with the Mega Drive picture when it
//! ends (`compose`).

use aruan_snap::{Reader, Writer};

/// Words per frame buffer.
pub const FB_WORDS: usize = 0x1_0000;
pub const WIDTH: usize = 320;
pub const MAX_LINES: usize = 240;

/// Bitmap mode register bits.
pub const PRI: u16 = 0x80;
pub const LINES_240: u16 = 0x40;

pub struct Vdp32 {
    pub dram: [Vec<u16>; 2],
    pub palette: [u16; 256],
    /// Bitmap mode register as written (PRI, 240, M1-M0).
    pub mode: u16,
    pub shift: u16,
    pub fill_len: u16,
    pub fill_addr: u16,
    pub fill_data: u16,
    /// Frame buffer on display.
    pub disp: usize,
    /// FS written during the display: swap at the next vertical blank.
    pub swap_pending: Option<usize>,
    /// Adapter time (ticks) a running auto fill ends at.
    pub fill_busy_until: u64,
    /// The console is a PAL one (bitmap mode register bit 15 reads 0).
    pub pal: bool,
    /// Lines of the frame being drawn: colour words (bit 15 = through
    /// bit), per-line blank flag and PRI.
    line_px: Vec<u16>,
    line_blank: [bool; MAX_LINES],
    line_pri: [bool; MAX_LINES],
    /// Statistics: frames with a non-blank line.
    pub shown_lines: u32,
}

impl Vdp32 {
    pub fn new(pal: bool) -> Vdp32 {
        Vdp32 {
            dram: [vec![0; FB_WORDS], vec![0; FB_WORDS]],
            palette: [0; 256],
            mode: 0,
            shift: 0,
            fill_len: 0,
            fill_addr: 0,
            fill_data: 0,
            disp: 0,
            swap_pending: None,
            fill_busy_until: 0,
            pal,
            line_px: vec![0; WIDTH * MAX_LINES],
            line_blank: [true; MAX_LINES],
            line_pri: [false; MAX_LINES],
            shown_lines: 0,
        }
    }

    #[inline]
    pub fn blank_mode(&self) -> bool {
        self.mode & 3 == 0
    }

    /// The frame buffer the CPUs draw into.
    #[inline]
    fn draw(&self) -> usize {
        self.disp ^ 1
    }

    /// Lines of the 32X picture.
    pub fn lines(&self) -> usize {
        if self.pal && self.mode & LINES_240 != 0 {
            240
        } else {
            224
        }
    }

    // ------------------------------------------------------------------
    // Registers (offsets $00-$0B from $A15180 / $20004100).

    /// `vblank`, `hblank`: the beam now; `now` = adapter ticks.
    pub fn read_reg(&self, off: u32, vblank: bool, hblank: bool, now: u64) -> u16 {
        match off & 0xE {
            0x0 => (!self.pal as u16) << 15 | (self.mode & 0xC3),
            0x2 => self.shift & 1,
            0x4 => self.fill_len & 0xFF,
            0x6 => self.fill_addr,
            0x8 => self.fill_data,
            0xA => {
                let pen = vblank || hblank || self.mode & 3 == 0 || self.mode & 3 == 2;
                let fen = now < self.fill_busy_until || refreshing(now);
                (vblank as u16) << 15
                    | (hblank as u16) << 14
                    | (pen as u16) << 13
                    | (fen as u16) << 1
                    | self.disp as u16
            }
            _ => 0,
        }
    }

    /// `size` 1 = byte (the half by `off & 1`), 2 = word. `now` and
    /// `sh_ticks_per_clock` time the auto fill.
    pub fn write_reg(&mut self, off: u32, v: u16, size: u8, vblank: bool, now: u64) {
        let (o, val, mask) = if size == 1 {
            if off & 1 == 0 {
                (off & 0xE, v << 8, 0xFF00u16)
            } else {
                (off & 0xE, v & 0xFF, 0x00FF)
            }
        } else {
            (off & 0xE, v, 0xFFFF)
        };
        let merge = |old: u16| (old & !mask) | (val & mask);
        match o {
            0x0 => self.mode = merge(self.mode) & 0xC3,
            0x2 => self.shift = merge(self.shift) & 1,
            0x4 => self.fill_len = merge(self.fill_len) & 0xFF,
            0x6 => self.fill_addr = merge(self.fill_addr),
            0x8 => {
                self.fill_data = merge(self.fill_data);
                self.auto_fill(now);
            }
            0xA => {
                if mask & 1 != 0 {
                    let fs = (val & 1) as usize;
                    if vblank || self.blank_mode() {
                        self.disp = fs;
                        self.swap_pending = None;
                    } else if fs != self.disp {
                        self.swap_pending = Some(fs);
                    } else {
                        self.swap_pending = None;
                    }
                }
            }
            _ => {}
        }
    }

    /// Fill `len + 1` words from the start address, incrementing within
    /// the 256-word page; takes 7 + 3 x length clocks.
    fn auto_fill(&mut self, now: u64) {
        let d = self.draw();
        let mut a = self.fill_addr;
        for _ in 0..=self.fill_len {
            self.dram[d][a as usize] = self.fill_data;
            a = (a & 0xFF00) | (a.wrapping_add(1) & 0xFF);
        }
        self.fill_addr = a;
        self.fill_busy_until = now + (7 + 3 * self.fill_len as u64) * super::adapter::TICKS_PER_SH2;
    }

    /// The vertical blank begins: a swap asked for during the display
    /// takes effect.
    pub fn vblank_start(&mut self) {
        if let Some(fs) = self.swap_pending.take() {
            self.disp = fs;
        }
    }

    // ------------------------------------------------------------------
    // Frame buffer and palette.

    pub fn fb_read16(&self, a: u32) -> u16 {
        self.dram[self.draw()][(a as usize >> 1) & (FB_WORDS - 1)]
    }

    /// Frame buffer ($0-$1FFFF) or overwrite image ($20000-$3FFFF)
    /// write. Byte writes of 0 are ignored, and the overwrite image
    /// leaves every 0 byte of a word as it was.
    pub fn fb_write(&mut self, a: u32, v: u16, size: u8) {
        let d = self.draw();
        let i = (a as usize >> 1) & (FB_WORDS - 1);
        let old = self.dram[d][i];
        let over = a & 0x2_0000 != 0;
        let new = if size == 1 {
            let b = v as u8;
            if b == 0 {
                return;
            }
            if a & 1 == 0 {
                (old & 0x00FF) | (b as u16) << 8
            } else {
                (old & 0xFF00) | b as u16
            }
        } else if over {
            let hi = if v & 0xFF00 != 0 {
                v & 0xFF00
            } else {
                old & 0xFF00
            };
            let lo = if v & 0x00FF != 0 {
                v & 0x00FF
            } else {
                old & 0x00FF
            };
            hi | lo
        } else {
            v
        };
        self.dram[d][i] = new;
    }

    pub fn pal_read(&self, a: u32) -> u16 {
        self.palette[(a as usize >> 1) & 0xFF]
    }

    pub fn pal_write(&mut self, a: u32, v: u16) {
        self.palette[(a as usize >> 1) & 0xFF] = v;
    }

    // ------------------------------------------------------------------
    // Display.

    /// Draw line `y` of the picture from the displayed buffer.
    pub fn draw_line(&mut self, y: usize) {
        if y >= MAX_LINES {
            return;
        }
        let m = self.mode & 3;
        self.line_blank[y] = m == 0;
        self.line_pri[y] = self.mode & PRI != 0;
        if m == 0 {
            return;
        }
        self.shown_lines += 1;
        let fb = &self.dram[self.disp];
        let start = fb[y & 0xFF] as usize;
        let row = &mut self.line_px[y * WIDTH..(y + 1) * WIDTH];
        match m {
            1 => {
                // Packed pixel: a byte per dot, the screen shift moves
                // the line one dot to the left.
                let b0 = start * 2 + (self.shift & 1) as usize;
                for (x, px) in row.iter_mut().enumerate() {
                    let b = b0 + x;
                    let w = fb[(b >> 1) & (FB_WORDS - 1)];
                    let idx = if b & 1 == 0 { w >> 8 } else { w & 0xFF };
                    *px = self.palette[idx as usize];
                }
            }
            2 => {
                for (x, px) in row.iter_mut().enumerate() {
                    *px = fb[(start + x) & (FB_WORDS - 1)];
                }
            }
            _ => {
                // Run length: (length - 1) << 8 | palette index.
                let mut a = start;
                let mut x = 0;
                while x < WIDTH {
                    let w = fb[a & (FB_WORDS - 1)];
                    a += 1;
                    let n = ((w >> 8) as usize + 1).min(WIDTH - x);
                    let c = self.palette[(w & 0xFF) as usize];
                    row[x..x + n].fill(c);
                    x += n;
                }
            }
        }
    }

    /// Mark lines `from..` blank (a frame that ended before they were
    /// drawn, e.g. after a reset).
    pub fn blank_lines(&mut self, from: usize) {
        for b in self.line_blank.iter_mut().skip(from) {
            *b = true;
        }
    }

    /// True when some line of the frame showed 32X pixels.
    pub fn any_shown(&self, lines: usize) -> bool {
        self.line_blank[..lines.min(MAX_LINES)].iter().any(|b| !b)
    }

    /// Composite the frame over / under the Mega Drive picture `md`
    /// (`mw` x `mh`, bit 24 set on pixels of colour code 0) into `out`.
    /// Returns the output size.
    pub fn compose(&self, md: &[u32], mw: usize, mh: usize, out: &mut Vec<u32>) -> (usize, usize) {
        let lines = self.lines().min(mh);
        let show = self.any_shown(lines) && mh <= MAX_LINES;
        if !show {
            out.clear();
            out.extend(md.iter().map(|p| p & 0xFF_FFFF));
            return (mw, mh);
        }
        let w = WIDTH;
        out.resize(w * mh, 0);
        for y in 0..mh {
            let src = &md[y * mw..(y + 1) * mw];
            let dst = &mut out[y * w..(y + 1) * w];
            let blank = y >= lines || self.line_blank[y];
            let pri = self.line_pri.get(y).copied().unwrap_or(false);
            let row = &self.line_px[y.min(MAX_LINES - 1) * WIDTH..][..WIDTH];
            for x in 0..w {
                let m = if mw == w { src[x] } else { src[x * mw / w] };
                if blank {
                    dst[x] = m & 0xFF_FFFF;
                    continue;
                }
                let c = row[x];
                let through = c & 0x8000 != 0;
                let md_clear = m & 0x0100_0000 != 0;
                // In front when PRI and the through bit disagree.
                let front = pri != through;
                dst[x] = if front || md_clear {
                    rgb555(c)
                } else {
                    m & 0xFF_FFFF
                };
            }
        }
        (w, mh)
    }

    /// The displayed frame buffer as a picture (debug view).
    pub fn buffer_view(&self, which: usize) -> (usize, usize, Vec<u32>) {
        let fb = &self.dram[which & 1];
        let h = self.lines();
        let mut px = vec![0u32; WIDTH * h];
        for y in 0..h {
            let start = fb[y & 0xFF] as usize;
            for x in 0..WIDTH {
                let c = match self.mode & 3 {
                    2 => fb[(start + x) & (FB_WORDS - 1)],
                    _ => {
                        let b = start * 2 + x;
                        let w = fb[(b >> 1) & (FB_WORDS - 1)];
                        self.palette[(if b & 1 == 0 { w >> 8 } else { w & 0xFF }) as usize]
                    }
                };
                px[y * WIDTH + x] = rgb555(c);
            }
        }
        (WIDTH, h, px)
    }

    pub fn palette_view(&self) -> (usize, usize, Vec<u32>) {
        let mut px = vec![0u32; 256 * 64];
        for i in 0..256 {
            let (cx, cy) = (i % 16, i / 16);
            for y in 0..4 {
                for x in 0..16 {
                    px[(cy * 4 + y) * 256 + cx * 16 + x] = rgb555(self.palette[i]);
                }
            }
        }
        (256, 64, px)
    }

    pub fn save(&self, w: &mut Writer) {
        w.u16s(&self.dram[0]);
        w.u16s(&self.dram[1]);
        w.u16s(&self.palette);
        for v in [
            self.mode,
            self.shift,
            self.fill_len,
            self.fill_addr,
            self.fill_data,
        ] {
            w.u16(v);
        }
        w.u8(self.disp as u8);
        w.u8(self.swap_pending.map_or(0xFF, |v| v as u8));
        w.u64(self.fill_busy_until);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        r.u16s_into(&mut self.dram[0])?;
        r.u16s_into(&mut self.dram[1])?;
        r.u16s_into(&mut self.palette)?;
        for v in [
            &mut self.mode,
            &mut self.shift,
            &mut self.fill_len,
            &mut self.fill_addr,
            &mut self.fill_data,
        ] {
            *v = r.u16()?;
        }
        self.disp = r.u8()? as usize & 1;
        let p = r.u8()?;
        self.swap_pending = (p != 0xFF).then_some(p as usize & 1);
        self.fill_busy_until = r.u64()?;
        Ok(())
    }
}

/// The frame buffer DRAM is refreshed once a line: FEN reads 1 for 40
/// SH-2 clocks starting 3 dots after the horizontal blank begins
/// (manual figure 3.17). Metal Head waits for this pulse.
pub fn refreshing(now: u64) -> bool {
    use super::adapter::{HBLANK_AT, LINE_TICKS, TICKS_PER_MCLK, TICKS_PER_SH2};
    let start = HBLANK_AT + 24 * TICKS_PER_MCLK;
    let off = now % LINE_TICKS;
    off >= start && off < start + 40 * TICKS_PER_SH2
}

/// A palette / direct-colour word (bits 14-10 blue, 9-5 green, 4-0 red)
/// as 0x00RRGGBB.
#[inline]
pub fn rgb555(c: u16) -> u32 {
    let ex = |v: u16| -> u32 {
        let v = (v & 31) as u32;
        v << 3 | v >> 2
    };
    ex(c) << 16 | ex(c >> 5) << 8 | ex(c >> 10)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn vdp() -> Vdp32 {
        Vdp32::new(false)
    }

    #[test]
    fn byte_writes_of_zero_are_ignored() {
        let mut v = vdp();
        v.disp = 1; // draw into buffer 0
        v.fb_write(0x100, 0x1234, 2);
        v.fb_write(0x100, 0x00, 1);
        assert_eq!(v.dram[0][0x80], 0x1234);
        v.fb_write(0x101, 0x56, 1);
        assert_eq!(v.dram[0][0x80], 0x1256);
    }

    #[test]
    fn overwrite_image_keeps_zero_bytes() {
        let mut v = vdp();
        v.disp = 1;
        v.fb_write(0x10, 0xAABB, 2);
        v.fb_write(0x2_0010, 0x00CC, 2);
        assert_eq!(v.dram[0][8], 0xAACC);
        v.fb_write(0x2_0010, 0xDD00, 2);
        assert_eq!(v.dram[0][8], 0xDDCC);
    }

    #[test]
    fn auto_fill_wraps_inside_its_page() {
        let mut v = vdp();
        v.disp = 1;
        v.write_reg(0x4, 3, 2, false, 0);
        v.write_reg(0x6, 0x20FE, 2, false, 0);
        v.write_reg(0x8, 0x1234, 2, false, 0);
        for a in [0x20FE, 0x20FF, 0x2000, 0x2001] {
            assert_eq!(v.dram[0][a], 0x1234, "{a:04X}");
        }
        assert_eq!(v.dram[0][0x2100], 0);
        assert_eq!(v.fill_addr, 0x2002);
        // Busy for 7 + 3 x length clocks.
        assert_ne!(v.read_reg(0xA, false, false, 0) & 2, 0);
    }

    /// FEN pulses once a line for the DRAM refresh.
    #[test]
    fn fen_shows_the_refresh_pulse() {
        use crate::mars::adapter::{HBLANK_AT, LINE_TICKS};
        let v = vdp();
        let t = 5 * LINE_TICKS + HBLANK_AT + 100;
        assert_ne!(v.read_reg(0xA, false, true, t) & 2, 0);
        assert_eq!(v.read_reg(0xA, false, false, 5 * LINE_TICKS + 1000) & 2, 0);
    }

    #[test]
    fn swap_waits_for_vblank_unless_blank() {
        let mut v = vdp();
        v.mode = 1;
        v.write_reg(0xA, 1, 2, false, 0);
        assert_eq!(v.read_reg(0xA, false, false, 0) & 1, 0);
        v.vblank_start();
        assert_eq!(v.read_reg(0xA, true, false, 0) & 1, 1);
        v.mode = 0;
        v.write_reg(0xA, 0, 2, false, 0);
        assert_eq!(v.disp, 0);
    }

    #[test]
    fn packed_line_with_shift_and_run_length() {
        let mut v = vdp();
        v.disp = 0;
        v.palette[1] = 0x001F;
        v.palette[2] = 0x7C00;
        v.dram[0][0] = 0x100;
        v.dram[0][0x100] = 0x0102;
        v.mode = 1;
        v.draw_line(0);
        assert_eq!(v.line_px[0], 0x001F);
        assert_eq!(v.line_px[1], 0x7C00);
        v.shift = 1;
        v.draw_line(0);
        assert_eq!(v.line_px[0], 0x7C00);
        // Run length: 3 dots of colour 2, then colour 1 to the end.
        v.dram[0][1] = 0x200;
        v.dram[0][0x200] = 0x0202;
        v.dram[0][0x201] = 0xFF01;
        v.dram[0][0x202] = 0xFF01;
        v.mode = 3;
        v.draw_line(1);
        assert_eq!(
            &v.line_px[WIDTH..WIDTH + 4],
            &[0x7C00, 0x7C00, 0x7C00, 0x001F]
        );
        assert_eq!(v.line_px[2 * WIDTH - 1], 0x001F);
    }

    #[test]
    fn priority_and_through_bit_composite() {
        let mut v = vdp();
        v.mode = 2;
        v.dram[0][0] = 0x100;
        v.dram[0][0x100] = 0x001F; // red, through bit clear
        v.dram[0][0x101] = 0x801F; // red, through bit set
        v.draw_line(0);
        let w = WIDTH;
        let mut md = vec![0x0000_FF00u32; w * 224];
        md[1] = 0x0100_0000; // colour code 0 at x = 1
        let mut out = Vec::new();
        v.compose(&md, w, 224, &mut out);
        // PRI = 0: the Mega Drive in front; the through bit puts the 32X
        // pixel in front.
        assert_eq!(out[0], 0x00FF00);
        assert_eq!(out[1], 0xFF0000);
        v.mode = 2 | PRI;
        v.draw_line(0);
        md[1] = 0x0000_FF00;
        v.compose(&md, w, 224, &mut out);
        assert_eq!(out[0], 0xFF0000);
        assert_eq!(out[1], 0x00FF00);
    }
}
