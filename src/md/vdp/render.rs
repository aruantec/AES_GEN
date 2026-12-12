//! Drawing one line: planes B and A (or the window), sprites, priority
//! and shadow / highlight, into palette indices with an intensity.
//!
//! Layer pixels are packed as `priority << 7 | palette << 4 | colour`;
//! colour 0 is transparent. The finished line holds `colour index
//! (0-63) | intensity << 6` (0 normal, 1 shadow, 2 highlight).

use super::*;

const SHADOW: u8 = 1 << 6;
const HIGHLIGHT: u8 = 2 << 6;

/// Plane size in cells from a register 16 field (the "invalid" value 2
/// behaves like 32 here).
#[inline]
fn plane_cells(v: u8) -> usize {
    match v & 3 {
        1 => 64,
        3 => 128,
        _ => 32,
    }
}

impl Vdp {
    /// The picture's width in dots for the current mode.
    #[inline]
    pub fn width(&self) -> usize {
        if self.h40() { 320 } else { 256 }
    }

    pub(super) fn draw_line(&mut self) {
        let w = self.width();
        self.line_width = w;
        self.line_cram = self.cram;
        self.cram_log.clear();
        self.line_drawn = true;
        let bg = self.reg[7] & 0x3F;
        if !self.display_on() {
            self.line_px[..w].fill(bg);
            self.prev_dot_overflow = false;
            return;
        }
        let mut a = [0u8; MAX_W];
        let mut b = [0u8; MAX_W];
        let mut s = [0u8; MAX_W];
        self.draw_plane(false, &mut b, w);
        self.draw_plane(true, &mut a, w);
        self.draw_window(&mut a, w);
        self.draw_sprites(&mut s, w);
        let sh = self.reg[12] & 0x08 != 0;
        let blank_left = self.reg[0] & 0x20 != 0;
        for x in 0..w {
            let (pa, pb, ps) = (a[x], b[x], s[x]);
            let (oa, ob, os) = (pa & 15 != 0, pb & 15 != 0, ps & 15 != 0);
            let (ha, hb, hs) = (pa & 0x80 != 0, pb & 0x80 != 0, ps & 0x80 != 0);
            // Front-most opaque pixel of the planes / backdrop.
            let under = if oa && ha {
                pa
            } else if ob && hb {
                pb
            } else if oa {
                pa
            } else if ob {
                pb
            } else {
                bg
            };
            let under_hi = (oa && ha) || (ob && hb);
            let sprite_on_top = os && (hs || !under_hi);
            let px = if !sh {
                if sprite_on_top {
                    ps & 0x3F
                } else {
                    under & 0x3F
                }
            } else {
                // Shadow unless either plane's tile has priority.
                let shadowed = !ha && !hb;
                let base = if shadowed { SHADOW } else { 0 };
                if sprite_on_top {
                    match ps & 0x3F {
                        // Palette 3 colours 14 / 15 are operators, not
                        // drawn: highlight or shadow what lies below.
                        0x3E => (under & 0x3F) | if shadowed { 0 } else { HIGHLIGHT },
                        0x3F => (under & 0x3F) | SHADOW,
                        c => {
                            if hs || c & 15 == 14 {
                                c
                            } else {
                                c | base
                            }
                        }
                    }
                } else {
                    (under & 0x3F) | base
                }
            };
            self.line_px[x] = if blank_left && x < 8 { bg } else { px };
        }
    }

    /// Line within the playfield (doubled + field in interlace mode 2)
    /// and the cell height.
    #[inline]
    fn field_line(&self) -> (usize, usize) {
        if self.im2() {
            (self.line as usize * 2 + self.odd_frame as usize, 16)
        } else {
            (self.line as usize, 8)
        }
    }

    /// One pattern row: 8 dots, 4 bits each, leftmost in the top nibble.
    #[inline]
    fn pattern_row(&self, entry: u16, row: usize, cell_h: usize) -> u32 {
        let tile = (entry & 0x7FF) as usize;
        let r = if entry & 0x1000 != 0 {
            cell_h - 1 - row
        } else {
            row
        };
        let a = (tile * cell_h * 4 + r * 4) & 0xFFFF;
        let v = &self.vram;
        let p = u32::from_be_bytes([
            v[a],
            v[(a + 1) & 0xFFFF],
            v[(a + 2) & 0xFFFF],
            v[(a + 3) & 0xFFFF],
        ]);
        if entry & 0x0800 != 0 {
            // Horizontal flip: reverse the nibbles.
            let p = (p & 0x0F0F_0F0F) << 4 | (p & 0xF0F0_F0F0) >> 4;
            let p = (p & 0x00FF_00FF) << 8 | (p & 0xFF00_FF00) >> 8;
            p.rotate_left(16)
        } else {
            p
        }
    }

    #[inline]
    fn vram_word(&self, a: usize) -> u16 {
        u16::from_be_bytes([self.vram[a & 0xFFFE], self.vram[(a & 0xFFFE) + 1]])
    }

    fn draw_plane(&self, plane_a: bool, buf: &mut [u8; MAX_W], w: usize) {
        let base = if plane_a {
            (self.reg[2] as usize & 0x38) << 10
        } else {
            (self.reg[4] as usize & 0x07) << 13
        };
        let pw = plane_cells(self.reg[16]);
        let ph = plane_cells(self.reg[16] >> 4);
        let (fl, cell_h) = self.field_line();
        let line = self.line as usize;

        // Horizontal scroll for this line.
        let hs_base = (self.reg[13] as usize & 0x3F) << 10;
        let hs_off = match self.reg[11] & 3 {
            0 => 0,
            1 => (line & 7) * 4,
            2 => (line & !7) * 4,
            _ => line * 4,
        };
        let hscroll =
            self.vram_word(hs_base + hs_off + if plane_a { 0 } else { 2 }) as usize & 0x3FF;
        let col_vs = self.reg[11] & 0x04 != 0;
        let vs_index = if plane_a { 0 } else { 1 };
        let pmask_x = pw * 8 - 1;
        let pmask_y = ph * cell_h - 1;
        let fine = hscroll & 15;

        let mut last_key = usize::MAX;
        let mut row_bits = 0u32;
        let mut attr = 0u8;
        for x in 0..w {
            let vs = if col_vs {
                // 2-cell columns follow the fetch grid (shifted by the
                // fine horizontal scroll); the partial column at the left
                // edge uses the first column's value.
                let col = ((x + 16 - fine) >> 4).saturating_sub(1).min(19);
                self.vsram[col * 2 + vs_index]
            } else {
                self.vsram[vs_index]
            } as usize;
            let vs = if cell_h == 16 { vs & 0x7FF } else { vs & 0x3FF };
            let py = (fl + vs) & pmask_y;
            let px = (x.wrapping_sub(hscroll)) & pmask_x;
            let cell = px >> 3;
            let key = cell | py << 8;
            if key != last_key {
                last_key = key;
                let row = py / cell_h;
                let entry = self.vram_word(base + (row * pw + cell) * 2);
                row_bits = self.pattern_row(entry, py % cell_h, cell_h);
                attr = ((entry >> 8) & 0x80) as u8 | ((entry >> 9) & 0x30) as u8;
            }
            let c = (row_bits >> (28 - 4 * (px & 7))) as u8 & 15;
            buf[x] = if c == 0 { attr & 0x80 } else { attr | c };
        }
    }

    /// The window replaces plane A where it is open.
    fn draw_window(&self, buf: &mut [u8; MAX_W], w: usize) {
        let line = self.line as usize;
        let (hreg, vreg) = (self.reg[17], self.reg[18]);
        let vp = (vreg as usize & 0x1F) * 8;
        let whole_line = if vreg & 0x80 != 0 {
            line >= vp
        } else {
            line < vp
        };
        let hp = ((hreg as usize & 0x1F) * 16).min(w);
        let (x0, x1) = if whole_line {
            (0, w)
        } else if hreg & 0x80 != 0 {
            (hp, w)
        } else {
            (0, hp)
        };
        if x0 >= x1 {
            return;
        }
        let h40 = self.h40();
        let base = if h40 {
            (self.reg[3] as usize & 0x3C) << 10
        } else {
            (self.reg[3] as usize & 0x3E) << 10
        };
        let ww = if h40 { 64 } else { 32 };
        let (fl, cell_h) = self.field_line();
        let row = (fl / cell_h) & 31;
        let r = fl % cell_h;
        let mut x = x0;
        while x < x1 {
            let cell = x >> 3;
            let entry = self.vram_word(base + (row * ww + cell) * 2);
            let bits = self.pattern_row(entry, r, cell_h);
            let attr = ((entry >> 8) & 0x80) as u8 | ((entry >> 9) & 0x30) as u8;
            for i in 0..8 {
                if x + i >= x1 {
                    break;
                }
                let c = (bits >> (28 - 4 * i)) as u8 & 15;
                buf[x + i] = if c == 0 { attr & 0x80 } else { attr | c };
            }
            x += 8;
        }
    }

    pub(super) fn draw_sprites(&mut self, buf: &mut [u8; MAX_W], w: usize) {
        let h40 = self.h40();
        let max_entries = if h40 { 80 } else { 64 };
        let max_line = if h40 { 20 } else { 16 };
        let max_dots = w;
        let (fl, cell_h) = self.field_line();
        let im2 = cell_h == 16;
        let sat = self.sat_base() as usize;

        // Pass 1: which sprites cover this line (Y, size and link come
        // from the internal cache).
        let mut found = [0u8; 20];
        let mut n = 0;
        let mut idx = 0usize;
        for _ in 0..max_entries {
            let c = &self.sat_cache[idx * 4..idx * 4 + 4];
            let y = ((c[0] as usize) << 8 | c[1] as usize) & if im2 { 0x3FF } else { 0x1FF };
            let top = y as isize - if im2 { 256 } else { 128 };
            let h = ((c[2] & 3) as isize + 1) * cell_h as isize;
            let ly = fl as isize;
            if ly >= top && ly < top + h {
                if n == max_line {
                    self.sprite_overflow = true;
                    break;
                }
                found[n] = idx as u8;
                n += 1;
            }
            let link = (c[3] & 0x7F) as usize;
            if link == 0 || link >= max_entries {
                break;
            }
            idx = link;
        }

        // Pass 2: fetch and draw, up to one line's worth of dots.
        let mut dots = 0;
        let mut seen_nonzero_x = false;
        let mut masked = false;
        let mut dot_overflow = false;
        'sprites: for &i in &found[..n] {
            let i = i as usize;
            let e = sat + i * 8;
            let size = self.sat_cache[i * 4 + 2];
            let y = ((self.sat_cache[i * 4] as usize) << 8 | self.sat_cache[i * 4 + 1] as usize)
                & if im2 { 0x3FF } else { 0x1FF };
            let top = y as isize - if im2 { 256 } else { 128 };
            let attr = self.vram_word(e + 4);
            let xpos = self.vram_word(e + 6) as usize & 0x1FF;
            let wc = ((size >> 2) & 3) as usize + 1;
            let hc = (size & 3) as usize + 1;
            if xpos == 0 {
                // An X of 0 masks every lower-priority sprite on the line,
                // once a sprite with another X has been seen (or the
                // previous line ran out of dots). Masked sprites are
                // still fetched: they use up the line's dot budget.
                if seen_nonzero_x || self.prev_dot_overflow {
                    masked = true;
                }
            } else {
                seen_nonzero_x = true;
            }
            let mut r = (fl as isize - top) as usize;
            if attr & 0x1000 != 0 {
                r = hc * cell_h - 1 - r;
            }
            let pal_pri = ((attr >> 8) & 0x80) as u8 | ((attr >> 9) & 0x30) as u8;
            let tile0 = (attr & 0x7FF) as usize;
            for cx in 0..wc {
                if dots >= max_dots {
                    dot_overflow = true;
                    break 'sprites;
                }
                dots += 8;
                if masked {
                    continue;
                }
                let col = if attr & 0x0800 != 0 { wc - 1 - cx } else { cx };
                let tile = tile0 + col * hc + r / cell_h;
                // Flip handled for the whole sprite above; only the
                // horizontal flip applies inside the cell.
                let entry = (tile as u16 & 0x7FF) | (attr & 0x0800);
                let bits = self.pattern_row(entry, r % cell_h, cell_h);
                let sx = xpos as isize - 128 + (cx * 8) as isize;
                for k in 0..8 {
                    let x = sx + k as isize;
                    if x < 0 || x >= w as isize {
                        continue;
                    }
                    let c = (bits >> (28 - 4 * k)) as u8 & 15;
                    if c == 0 {
                        continue;
                    }
                    let d = &mut buf[x as usize];
                    if *d & 15 != 0 {
                        self.sprite_collision = true;
                    } else {
                        *d = pal_pri | c;
                    }
                }
            }
        }
        // Filling the line's dot budget exactly counts as running out: a
        // masking sprite in first place on the next line still masks.
        if dots >= max_dots {
            dot_overflow = true;
        }
        if dot_overflow {
            self.sprite_overflow = true;
        }
        self.prev_dot_overflow = dot_overflow;
    }

    // ------------------------------------------------------------------
    // Debug views.

    fn colour(&self, i: usize) -> u32 {
        let c = self.cram[i & 63];
        let c9 = ((c >> 1) & 7) | ((c >> 2) & 0x38) | ((c >> 3) & 0x1C0);
        self.rgb[c9 as usize][0]
    }

    /// A whole plane (`which` 0 = A, 1 = B, 2 = window) as a picture.
    pub fn plane_view(&self, which: u8) -> (usize, usize, Vec<u32>) {
        let cell_h = if self.im2() { 16 } else { 8 };
        let (base, pw, ph) = match which {
            0 => (
                (self.reg[2] as usize & 0x38) << 10,
                plane_cells(self.reg[16]),
                plane_cells(self.reg[16] >> 4),
            ),
            1 => (
                (self.reg[4] as usize & 0x07) << 13,
                plane_cells(self.reg[16]),
                plane_cells(self.reg[16] >> 4),
            ),
            _ => {
                let h40 = self.h40();
                let b = if h40 {
                    (self.reg[3] as usize & 0x3C) << 10
                } else {
                    (self.reg[3] as usize & 0x3E) << 10
                };
                (b, if h40 { 64 } else { 32 }, 32)
            }
        };
        let (w, h) = (pw * 8, ph * cell_h);
        let mut px = vec![0u32; w * h];
        for row in 0..ph {
            for col in 0..pw {
                let entry = self.vram_word(base + (row * pw + col) * 2);
                let pal = ((entry >> 13) & 3) as usize * 16;
                for r in 0..cell_h {
                    let bits = self.pattern_row(entry, r, cell_h);
                    for k in 0..8 {
                        let c = (bits >> (28 - 4 * k)) as usize & 15;
                        px[(row * cell_h + r) * w + col * 8 + k] = if c == 0 {
                            self.colour(self.reg[7] as usize)
                        } else {
                            self.colour(pal + c)
                        };
                    }
                }
            }
        }
        (w, h, px)
    }

    /// Every sprite in the table, drawn where it sits on the 512x512
    /// sprite plane.
    pub fn sprite_view(&self) -> (usize, usize, Vec<u32>) {
        let (w, h) = (512, 512);
        let mut px = vec![0x0020_2020u32; w * h];
        let sat = self.sat_base() as usize;
        let max = if self.h40() { 80 } else { 64 };
        // Draw back to front so the first entry ends on top.
        let mut order = Vec::new();
        let mut idx = 0;
        for _ in 0..max {
            order.push(idx);
            let link = (self.vram[(sat + idx * 8 + 3) & 0xFFFF] & 0x7F) as usize;
            if link == 0 || link >= max {
                break;
            }
            idx = link;
        }
        for &i in order.iter().rev() {
            let e = sat + i * 8;
            let y = self.vram_word(e) as usize & 0x1FF;
            let size = self.vram[(e + 2) & 0xFFFF];
            let attr = self.vram_word(e + 4);
            let x = self.vram_word(e + 6) as usize & 0x1FF;
            let (wc, hc) = (((size >> 2) & 3) as usize + 1, (size & 3) as usize + 1);
            let pal = ((attr >> 13) & 3) as usize * 16;
            for cx in 0..wc {
                for cy in 0..hc {
                    let tile = (attr as usize & 0x7FF) + cx * hc + cy;
                    for r in 0..8 {
                        let bits = self.pattern_row(tile as u16 & 0x7FF, r, 8);
                        for k in 0..8 {
                            let c = (bits >> (28 - 4 * k)) as usize & 15;
                            if c == 0 {
                                continue;
                            }
                            let (dx, dy) = (
                                if attr & 0x800 != 0 {
                                    (wc - 1 - cx) * 8 + 7 - k
                                } else {
                                    cx * 8 + k
                                },
                                if attr & 0x1000 != 0 {
                                    (hc - 1 - cy) * 8 + 7 - r
                                } else {
                                    cy * 8 + r
                                },
                            );
                            let (fx, fy) = (x + dx, y + dy);
                            if fx < w && fy < h {
                                px[fy * w + fx] = self.colour(pal + c);
                            }
                        }
                    }
                }
            }
        }
        (w, h, px)
    }

    /// All 2048 tiles with palette `pal` (16x128 tiles).
    pub fn tiles_view(&self, pal: usize) -> (usize, usize, Vec<u32>) {
        let (w, h) = (128, 1024);
        let mut px = vec![0u32; w * h];
        for t in 0..2048usize {
            let (tx, ty) = (t % 16, t / 16);
            for r in 0..8 {
                let bits = self.pattern_row(t as u16, r, 8);
                for k in 0..8 {
                    let c = (bits >> (28 - 4 * k)) as usize & 15;
                    px[(ty * 8 + r) * w + tx * 8 + k] = self.colour(pal * 16 + c);
                }
            }
        }
        (w, h, px)
    }

    /// The 64 CRAM colours as 8x8 swatches (16 per row).
    pub fn palette_view(&self) -> (usize, usize, Vec<u32>) {
        let (w, h) = (128, 32);
        let mut px = vec![0u32; w * h];
        for i in 0..64 {
            let (x0, y0) = ((i % 16) * 8, (i / 16) * 8);
            for y in 0..8 {
                for x in 0..8 {
                    px[(y0 + y) * w + x0 + x] = self.colour(i);
                }
            }
        }
        (w, h, px)
    }
}
