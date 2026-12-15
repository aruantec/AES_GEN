//! Fetching one line of each screen from a `LineSnap`: pattern names,
//! character and bitmap dots, rotation coordinates and coefficients, and
//! the sprite frame buffer, into per-dot colour / priority / flag records
//! for the compositor.

use super::snap::{Attr, Chars, LineSnap, Nbg, Rbg, RotParam, Spr, WIN_RP, sext};
use super::{MAX_W, SpriteFb, be16, be32, compose, rgb15, rgb24, vram16, vram32};

/// The memories a line is drawn from: VRAM, colour RAM (coefficients) and
/// the colour RAM decoded for the current mode (`PAL_MSB` marks the MSB).
pub struct Mem<'a> {
    pub vram: &'a [u8],
    pub cram: &'a [u8],
    pub pal: &'a [u32],
}

/// Colour RAM MSB in a decoded palette entry.
pub const PAL_MSB: u32 = 1 << 24;

/// One screen's dot: colour, final priority (0 = nothing), flags.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Px {
    pub rgb: u32,
    pub prio: u8,
    pub flags: u8,
}

/// Colour calculation enabled for this dot.
pub const F_CC: u8 = 1;
/// RGB format (not palette).
pub const F_RGB: u8 = 2;

/// One sprite dot.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SprPx {
    pub rgb: u32,
    /// Priority number (0 = nothing to show).
    pub prio: u8,
    pub ratio: u8,
    pub flags: u8,
}

pub const S_CC: u8 = 1;
pub const S_RGB: u8 = 2;
/// Sprite window bit.
pub const S_WIN: u8 = 4;
/// Sprite shadow: shown, at half brightness.
pub const S_SELF_SHADOW: u8 = 8;
/// Normal / transparent shadow: not shown, halves what is under it.
pub const S_SHADOW: u8 = 16;

/// Line buffers.
pub struct Work {
    pub snap: LineSnap,
    pub layers: [Vec<Px>; 6],
    /// RBG0 line colour address from its coefficients (0xFFFF = none).
    pub lcol: Vec<u16>,
    pub spr: Vec<SprPx>,
    pub line: Vec<u32>,
}

impl Default for Work {
    fn default() -> Self {
        Work {
            snap: LineSnap::default(),
            layers: std::array::from_fn(|_| vec![Px::default(); MAX_W]),
            lcol: vec![0xFFFF; MAX_W],
            spr: vec![SprPx::default(); MAX_W],
            line: vec![0; MAX_W],
        }
    }
}

/// A decoded pattern name.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pn {
    pub chr: u32,
    pub pal: u16,
    pub hf: bool,
    pub vf: bool,
    pub pr: bool,
    pub cc: bool,
}

/// Decode pattern name data (`raw` = the word, or both words of a
/// two-word name with the first in the high half).
pub fn decode_pn(c: &Chars, raw: u32, one_word: bool) -> Pn {
    if !one_word {
        let w0 = raw >> 16;
        return Pn {
            chr: raw & 0x7FFF,
            pal: (w0 & 0x7F) as u16,
            hf: w0 & 0x4000 != 0,
            vf: w0 & 0x8000 != 0,
            pr: w0 & 0x2000 != 0,
            cc: w0 & 0x1000 != 0,
        };
    }
    let w = raw & 0xFFFF;
    let s = c.supp as u32;
    let scn = s & 0x1F;
    let pal = if c.depth == 0 {
        (((w >> 12) & 0xF) | (((s >> 5) & 7) << 4)) as u16
    } else {
        (((w >> 12) & 7) << 4) as u16
    };
    let (chr, hf, vf) = if !c.cnsm {
        let chr = if c.char2 {
            ((scn >> 2) << 12) | ((w & 0x3FF) << 2) | (scn & 3)
        } else {
            (scn << 10) | (w & 0x3FF)
        };
        (chr, w & 0x400 != 0, w & 0x800 != 0)
    } else {
        let chr = if c.char2 {
            ((scn >> 4) << 14) | ((w & 0xFFF) << 2) | (scn & 3)
        } else {
            ((scn >> 2) << 12) | (w & 0xFFF)
        };
        (chr, false, false)
    };
    Pn {
        chr,
        pal,
        hf,
        vf,
        pr: s & 0x200 != 0,
        cc: s & 0x100 != 0,
    }
}

#[inline]
fn cell_bytes(depth: u8) -> u32 {
    match depth {
        0 => 32,
        1 => 64,
        2 | 3 => 128,
        _ => 256,
    }
}

/// Dot `i` (0-63, or a bitmap index) of data at `a`.
#[inline]
fn read_dot(vram: &[u8], depth: u8, a: u32, i: u32) -> u32 {
    match depth {
        0 => {
            let b = vram[((a + i / 2) & 0x7FFFF) as usize];
            (if i & 1 == 0 { b >> 4 } else { b & 0xF }) as u32
        }
        1 => vram[((a + i) & 0x7FFFF) as usize] as u32,
        2 | 3 => vram16(vram, a.wrapping_add(i * 2)) as u32,
        _ => vram32(vram, a.wrapping_add(i * 4)),
    }
}

/// Dot (cx, cy) of the character a pattern name points to.
#[inline]
fn char_dot(vram: &[u8], c: &Chars, pn: &Pn, cx: u32, cy: u32) -> u32 {
    let cs = c.char_size();
    let cx = if pn.hf { cs - 1 - cx } else { cx };
    let cy = if pn.vf { cs - 1 - cy } else { cy };
    let cell = if c.char2 {
        (cy >> 3) * 2 + (cx >> 3)
    } else {
        0
    };
    let a = pn
        .chr
        .wrapping_mul(0x20)
        .wrapping_add(cell * cell_bytes(c.depth));
    read_dot(vram, c.depth, a, (cy & 7) * 8 + (cx & 7))
}

/// One row of the character a pattern name points to, in screen order
/// (flips applied): `cs` raw dots.
#[inline]
fn char_row(vram: &[u8], c: &Chars, pn: &Pn, cy: u32, dots: &mut [u32; 16]) {
    let cs = c.char_size();
    let cy = if pn.vf { cs - 1 - cy } else { cy };
    let cb = cell_bytes(c.depth);
    let r = cy & 7;
    let base = pn
        .chr
        .wrapping_mul(0x20)
        .wrapping_add(if c.char2 { (cy >> 3) * 2 * cb } else { 0 });
    for half in 0..(cs / 8) as usize {
        let a = base.wrapping_add(half as u32 * cb);
        let d = &mut dots[half * 8..half * 8 + 8];
        match c.depth {
            0 => {
                let v = vram32(vram, a.wrapping_add(r * 4));
                for (i, o) in d.iter_mut().enumerate() {
                    *o = (v >> (28 - 4 * i)) & 0xF;
                }
            }
            1 => {
                let a = a.wrapping_add(r * 8);
                for (i, o) in d.iter_mut().enumerate() {
                    *o = vram[((a + i as u32) & 0x7FFFF) as usize] as u32;
                }
            }
            2 | 3 => {
                let a = a.wrapping_add(r * 16);
                for (i, o) in d.iter_mut().enumerate() {
                    *o = vram16(vram, a.wrapping_add(2 * i as u32)) as u32;
                }
            }
            _ => {
                let a = a.wrapping_add(r * 32);
                for (i, o) in d.iter_mut().enumerate() {
                    *o = vram32(vram, a.wrapping_add(4 * i as u32));
                }
            }
        }
    }
    if pn.hf {
        dots[..cs as usize].reverse();
    }
}

/// A field of planes: 2 x 2 (normal) or 4 x 4 (rotation).
struct Field<'a> {
    chars: &'a Chars,
    maps: &'a [u32],
    n: u32,
    pw: u32,
    ph: u32,
}

impl Field<'_> {
    fn width(&self) -> u32 {
        self.n * self.pw * 512
    }
    fn height(&self) -> u32 {
        self.n * self.ph * 512
    }

    /// Pattern name at map dot (x, y) (inside the map).
    #[inline]
    fn pn_at(&self, vram: &[u8], x: u32, y: u32) -> Pn {
        // Plane / page / character sizes are powers of two.
        let pws = 9 + (self.pw == 2) as u32;
        let phs = 9 + (self.ph == 2) as u32;
        let nm = self.n - 1;
        let plane = ((y >> phs) & nm) * self.n + ((x >> pws) & nm);
        let (lx, ly) = (x & ((1 << pws) - 1), y & ((1 << phs) - 1));
        let page = (ly >> 9) * self.pw + (lx >> 9);
        let css = 3 + self.chars.char2 as u32;
        let entry = (((ly & 511) >> css) << (9 - css)) + ((lx & 511) >> css);
        let one = self.chars.pn1;
        let a = self.maps[plane as usize]
            .wrapping_add(page * self.chars.page_bytes())
            .wrapping_add(entry << if one { 1 } else { 2 });
        let raw = if one {
            vram16(vram, a) as u32
        } else {
            vram32(vram, a)
        };
        decode_pn(self.chars, raw, one)
    }
}

/// Bitmap dot at (x, y) (wrapped to the bitmap).
#[inline]
fn bmp_dot(vram: &[u8], c: &Chars, base: u32, x: u32, y: u32) -> u32 {
    let i = (y & (c.bmp_h - 1)) * c.bmp_w + (x & (c.bmp_w - 1));
    read_dot(vram, c.depth, base, i)
}

/// Turn a dot into a screen pixel: transparency, colour, special priority
/// and special colour calculation.
#[inline]
fn colorize(dot: u32, pal: u16, pr: bool, cc: bool, c: &Chars, a: &Attr, cpal: &[u32]) -> Px {
    let (rgb, msb, rgbfmt, code) = match c.depth {
        0..=2 => {
            let (code, idx) = match c.depth {
                0 => (dot & 0xF, ((pal as u32) << 4) | (dot & 0xF)),
                1 => (dot & 0xFF, (((pal as u32) & 0x70) << 4) | (dot & 0xFF)),
                _ => (dot & 0x7FF, dot & 0x7FF),
            };
            if code == 0 && a.transparent_code {
                return Px::default();
            }
            let idx = (idx + ((a.cram_ofs as u32) << 8)) & 0x7FF;
            let e = cpal[idx as usize];
            (e & 0xFF_FFFF, e & PAL_MSB != 0, false, code)
        }
        3 => {
            if dot & 0x8000 == 0 && a.transparent_code {
                return Px::default();
            }
            (rgb15(dot), true, true, 0)
        }
        _ => {
            if dot & 0x8000_0000 == 0 && a.transparent_code {
                return Px::default();
            }
            (rgb24(dot), true, true, 0)
        }
    };
    let sf = !rgbfmt && (a.sfcode >> ((code & 0xF) >> 1)) & 1 != 0;
    let prio = match a.spr_mode {
        1 => (a.prio & 6) | pr as u8,
        2 if !rgbfmt => (a.prio & 6) | (pr && sf) as u8,
        _ => a.prio,
    };
    if prio == 0 {
        return Px::default();
    }
    let cc_on = a.cc_en
        && match a.scc_mode {
            1 => cc,
            2 => cc && sf,
            3 => rgbfmt || msb,
            _ => true,
        };
    Px {
        rgb,
        prio,
        flags: (cc_on as u8 * F_CC) | (rgbfmt as u8 * F_RGB),
    }
}

fn draw_nbg(n: &Nbg, w: usize, m: &Mem, out: &mut [Px]) {
    let vram = m.vram;
    let c = &n.chars;
    let a = &n.attr;
    let mz = a.mosaic.max(1) as usize;
    if c.bitmap {
        for h in 0..w {
            let hm = mosaic_src(h, mz);
            let x = ((n.x0 + n.dx * hm as i64) >> 8) as u32;
            let yy = if n.vcs {
                n.y + n.vcs_y[(hm + ((n.x0 >> 8) as usize & 7)) / 8] as i64
            } else {
                n.y
            };
            let y = (yy >> 8) as u32;
            let dot = bmp_dot(vram, c, n.bmp_base, x, y);
            out[h] = colorize(dot, c.bmp_pal, c.bmp_pr, c.bmp_cc, c, a, m.pal);
        }
        return;
    }
    let f = Field {
        chars: c,
        maps: &n.maps,
        n: 2,
        pw: n.plane_w,
        ph: n.plane_h,
    };
    let (fw, fh) = (f.width() - 1, f.height() - 1);
    let cs = c.char_size();
    let css = 3 + c.char2 as u32;
    // One character row is decoded at a time.
    let mut key = u64::MAX;
    let mut row = [Px::default(); 16];
    for h in 0..w {
        let hm = mosaic_src(h, mz);
        let x = ((n.x0 + n.dx * hm as i64) >> 8) as u32 & fw;
        let yy = if n.vcs {
            n.y + n.vcs_y[(hm + ((n.x0 >> 8) as usize & 7)) / 8] as i64
        } else {
            n.y
        };
        let y = (yy >> 8) as u32 & fh;
        let k = ((x >> css) as u64) << 32 | y as u64;
        if k != key {
            key = k;
            let pn = f.pn_at(vram, x, y);
            let mut dots = [0u32; 16];
            char_row(vram, c, &pn, y & (cs - 1), &mut dots);
            for (slot, &dot) in row.iter_mut().zip(dots.iter()).take(cs as usize) {
                *slot = colorize(dot, pn.pal, pn.pr, pn.cc, c, a, m.pal);
            }
        }
        out[h] = row[(x & (cs - 1)) as usize];
    }
}

/// Mosaic: the dot each screen dot takes its colour from.
#[inline]
fn mosaic_src(h: usize, mz: usize) -> usize {
    if mz <= 1 { h } else { h - h % mz }
}

/// Coefficient at dot `h`: (value, MSB, line colour bits).
/// The value is a scale factor (16 fraction bits) or, in mode 3, Xp
/// (10 fraction bits).
pub fn coef(p: &RotParam, m: &Mem, h: i64) -> (i64, bool, u16) {
    let (vram, cram) = (m.vram, m.cram);
    let ka = p.ka + p.dka * h;
    // The integer part is not cut to 16 bits: tables walked with a line
    // increment run past 65535 or below 0 and wrap with the VRAM address
    // (Panzer Dragoon Saga's water mirrors its sky table that way).
    let ki = (ka >> 10) as u32;
    let raw = if p.coef_word1 {
        if p.coef_cram {
            be16(cram, (0x800 + (ki.wrapping_mul(2) & 0x7FE)) as usize) as u32
        } else {
            vram16(vram, p.coef_base.wrapping_add(ki.wrapping_mul(2))) as u32
        }
    } else if p.coef_cram {
        be32(cram, (0x800 + (ki.wrapping_mul(4) & 0x7FC)) as usize)
    } else {
        vram32(vram, p.coef_base.wrapping_add(ki.wrapping_mul(4)))
    };
    if p.coef_word1 {
        let v = sext(raw & 0x7FFF, 15);
        let v = if p.coef_mode == 3 { v << 8 } else { v << 6 };
        (v, raw & 0x8000 != 0, 0)
    } else {
        let v = sext(raw & 0xFF_FFFF, 24);
        let v = if p.coef_mode == 3 { v << 2 } else { v };
        (v, raw & 0x8000_0000 != 0, ((raw >> 24) & 0x7F) as u16)
    }
}

/// Map coordinates (integer dots) of dot `h` through parameter `p`, with
/// an optional coefficient value.
#[inline]
pub fn rot_xy(p: &RotParam, h: i64, k: Option<i64>) -> (i64, i64) {
    let (mut kx, mut ky, mut xp) = (p.kx, p.ky, p.xp);
    if let Some(v) = k {
        match p.coef_mode {
            0 => {
                kx = v;
                ky = v;
            }
            1 => kx = v,
            2 => ky = v,
            _ => xp = v,
        }
    }
    let x = ((kx * (p.xsp + p.dx * h)) >> 16) + xp;
    let y = ((ky * (p.ysp + p.dy * h)) >> 16) + p.yp;
    (x >> 10, y >> 10)
}

/// The rotation screen's dot at map (x, y) through parameter `p`, or
/// `None` where the screen-over process leaves it transparent.
/// Last pattern name fetched by a rotation screen: (parameter, character
/// key) -> name.
struct PnCache {
    key: u64,
    pn: Pn,
}

fn rot_sample(
    rb: &Rbg,
    p: &RotParam,
    pi: usize,
    x: i64,
    y: i64,
    vram: &[u8],
    cache: &mut PnCache,
) -> Option<(u32, u16, bool, bool)> {
    let c = &rb.chars;
    let (aw, ah) = if c.bitmap {
        (c.bmp_w as i64, c.bmp_h as i64)
    } else {
        ((4 * p.plane_w * 512) as i64, (4 * p.plane_h * 512) as i64)
    };
    let inside = x >= 0 && y >= 0 && x < aw && y < ah;
    match p.over {
        1 if !inside && !c.bitmap => {
            let pn = decode_pn(c, p.ovpn as u32, true);
            let cs = c.char_size() as i64;
            let dot = char_dot(
                vram,
                c,
                &pn,
                x.rem_euclid(cs) as u32,
                y.rem_euclid(cs) as u32,
            );
            return Some((dot, pn.pal, pn.pr, pn.cc));
        }
        2 if !inside => return None,
        3 if !(0..512).contains(&x) || !(0..512).contains(&y) => return None,
        _ => {}
    }
    let (x, y) = (x.rem_euclid(aw) as u32, y.rem_euclid(ah) as u32);
    if c.bitmap {
        return Some((
            bmp_dot(vram, c, p.bmp_base, x, y),
            c.bmp_pal,
            c.bmp_pr,
            c.bmp_cc,
        ));
    }
    let cs = c.char_size();
    let key = ((pi as u64) << 63) | (((x / cs) as u64) << 32) | (y / cs) as u64;
    if key != cache.key {
        let f = Field {
            chars: c,
            maps: &p.maps,
            n: 4,
            pw: p.plane_w,
            ph: p.plane_h,
        };
        cache.key = key;
        cache.pn = f.pn_at(vram, x, y);
    }
    let pn = cache.pn;
    Some((
        char_dot(vram, c, &pn, x & (cs - 1), y & (cs - 1)),
        pn.pal,
        pn.pr,
        pn.cc,
    ))
}

fn draw_rbg(s: &LineSnap, idx: usize, m: &Mem, out: &mut [Px], lcol: &mut [u16]) {
    let vram = m.vram;
    let rb = &s.rbg[idx];
    let w = s.width as usize;
    let mz = rb.attr.mosaic.max(1) as usize;
    let lc_hi = s.comp.lc_addr & 0x780;
    let mut cache = PnCache {
        key: u64::MAX,
        pn: Pn::default(),
    };
    for h in 0..w {
        let hm = mosaic_src(h, mz) as i64;
        let use_b = match rb.mode {
            0 => false,
            1 => true,
            2 => {
                let pa = &rb.params[0];
                pa.coef_on && coef(pa, m, hm).1
            }
            _ => compose::window_area(&s.win, s.win.ctl[WIN_RP], h as u16, false),
        };
        let p = &rb.params[use_b as usize];
        let mut k = None;
        let mut lc = 0xFFFF;
        if p.coef_on {
            // In mode 2 parameter B's coefficients are read per line only.
            let hk = if rb.mode == 2 && use_b { 0 } else { hm };
            let (v, msb, l) = coef(p, m, hk);
            if msb {
                out[h] = Px::default();
                lcol[h] = 0xFFFF;
                continue;
            }
            k = Some(v);
            if p.coef_lce {
                lc = lc_hi | l;
            }
        }
        if idx == 0 {
            lcol[h] = lc;
        }
        let (x, y) = rot_xy(p, hm, k);
        out[h] = match rot_sample(rb, p, use_b as usize, x, y, vram, &mut cache) {
            Some((dot, pal, pr, cc)) => colorize(dot, pal, pr, cc, &rb.chars, &rb.attr, m.pal),
            None => Px::default(),
        };
    }
}

/// Draw screen `i` (0-3 NBG, 4 RBG0, 5 RBG1) into `work.layers[i]`;
/// false when the screen is off.
pub fn draw_layer(s: &LineSnap, i: usize, m: &Mem, work: &mut Work) -> bool {
    let w = s.width as usize;
    if i < 4 {
        if !s.nbg[i].on {
            return false;
        }
        draw_nbg(&s.nbg[i], w, m, &mut work.layers[i]);
        true
    } else {
        if !s.rbg[i - 4].on {
            return false;
        }
        let lcol = &mut work.lcol;
        draw_rbg(s, i - 4, m, &mut work.layers[i], lcol);
        true
    }
}

/// Sprite type field layout: (priority shift, bits), (ratio shift, bits),
/// dot colour bits, has the shadow / window MSB.
fn sprite_layout(t: u8) -> ((u32, u32), (u32, u32), u32, bool) {
    match t {
        0 => ((14, 2), (11, 3), 11, false),
        1 => ((13, 3), (11, 2), 11, false),
        2 => ((14, 1), (11, 3), 11, true),
        3 => ((13, 2), (11, 2), 11, true),
        4 => ((13, 2), (10, 3), 10, true),
        5 => ((12, 3), (11, 1), 11, true),
        6 => ((12, 3), (10, 2), 10, true),
        7 => ((12, 3), (9, 3), 9, true),
        8 => ((7, 1), (0, 0), 7, false),
        9 => ((7, 1), (6, 1), 6, false),
        0xA => ((6, 2), (0, 0), 6, false),
        0xB => ((0, 0), (6, 2), 6, false),
        0xC => ((7, 1), (0, 0), 8, false),
        0xD => ((7, 1), (6, 1), 8, false),
        0xE => ((6, 2), (0, 0), 8, false),
        _ => ((0, 0), (6, 2), 8, false),
    }
}

/// Decode one frame buffer value (16-bit word, or byte for types 8-F).
pub fn decode_sprite(sp: &Spr, pal: &[u32], d: u32) -> SprPx {
    let cc_ok = |prio: u8, msb: bool| -> bool {
        sp.cc_en
            && match sp.cc_cond {
                0 => prio <= sp.cc_num,
                1 => prio == sp.cc_num,
                2 => prio >= sp.cc_num,
                _ => msb,
            }
    };
    if sp.stype < 8 && sp.clmd && d & 0x8000 != 0 {
        // RGB data: priority / ratio register 0.
        let prio = sp.prio[0];
        let cc = cc_ok(prio, true);
        return SprPx {
            rgb: rgb15(d),
            prio,
            ratio: sp.ratio[0],
            flags: S_RGB | (cc as u8 * S_CC),
        };
    }
    let ((ps, pb), (cs, cb), dcb, sd) = sprite_layout(sp.stype);
    let field = |s: u32, b: u32| if b == 0 { 0 } else { (d >> s) & ((1 << b) - 1) };
    let pr = field(ps, pb) as usize;
    let rr = field(cs, cb) as usize;
    let dc = d & ((1 << dcb) - 1);
    let mut flags = 0;
    let mut msb = false;
    if sd {
        msb = d & 0x8000 != 0;
        if sp.clmd {
            // Mixed data: palette dots are read with the MSB as 0.
            msb = false;
        } else if sp.win_en {
            if msb {
                flags |= S_WIN;
            }
            msb = false;
        }
    }
    let normal_shadow = dc == (1 << dcb) - 2;
    if msb && !normal_shadow {
        if d & 0x7FFF == 0 {
            // Transparent shadow.
            if !sp.tp_shadow {
                return SprPx {
                    flags,
                    ..SprPx::default()
                };
            }
            return SprPx {
                rgb: 0,
                prio: sp.prio[0],
                ratio: 0,
                flags: flags | S_SHADOW,
            };
        }
        flags |= S_SELF_SHADOW;
    }
    if dc == 0 {
        return SprPx {
            flags: flags & S_WIN,
            ..SprPx::default()
        };
    }
    let prio = sp.prio[pr];
    if normal_shadow {
        return SprPx {
            rgb: 0,
            prio,
            ratio: 0,
            flags: (flags & S_WIN) | S_SHADOW,
        };
    }
    let idx = (dc + ((sp.cram_ofs as u32) << 8)) & 0x7FF;
    let e = pal[idx as usize];
    let (rgb, cmsb) = (e & 0xFF_FFFF, e & PAL_MSB != 0);
    let cc = cc_ok(prio, cmsb);
    SprPx {
        rgb,
        prio,
        ratio: sp.ratio[rr],
        flags: flags | (cc as u8 * S_CC),
    }
}

/// Decode the sprite layer's line into `out`.
fn draw_sprites(s: &LineSnap, pal: &[u32], fb: &SpriteFb, out: &mut [SprPx]) {
    let w = s.width as usize;
    let sp = &s.spr;
    let row_bytes = fb.width * if fb.bits8 { 1 } else { 2 };
    if fb.fb.is_empty() || row_bytes == 0 {
        out[..w].fill(SprPx::default());
        return;
    }
    let rows = fb.fb.len() / row_bytes;
    let byte_px = sp.stype >= 8;
    let cols = if byte_px { row_bytes } else { row_bytes / 2 };
    let half = sp.hires && !fb.bits8;
    for h in 0..w {
        let (x, y) = if sp.rotate {
            let x = (sp.sx + sp.sdx * h as i64) >> 10;
            let y = (sp.sy + sp.sdy * h as i64) >> 10;
            (x, y)
        } else {
            ((if half { h >> 1 } else { h }) as i64, s.y as i64)
        };
        if x < 0 || y < 0 || x as usize >= cols || y as usize >= rows {
            out[h] = SprPx::default();
            continue;
        }
        let (x, y) = (x as usize, y as usize);
        let d = if byte_px {
            fb.fb[y * row_bytes + x] as u32
        } else {
            be16(fb.fb, y * row_bytes + x * 2) as u32
        };
        out[h] = decode_sprite(sp, pal, d);
    }
}

/// Fetch every screen of the line and composite it into `work.line`.
pub fn render_line(s: &LineSnap, m: &Mem, fb: &SpriteFb, work: &mut Work) {
    let w = s.width as usize;
    work.lcol[..w].fill(0xFFFF);
    let mut on = [false; 6];
    for (i, o) in on.iter_mut().enumerate() {
        *o = draw_layer(s, i, m, work);
    }
    draw_sprites(s, m.pal, fb, &mut work.spr);
    compose::compose(s, m.pal, &on, work);
}
