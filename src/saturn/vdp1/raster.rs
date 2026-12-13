//! The VDP1 software rasterizer: the bit-exact reference.
//!
//! The command processor (`super`) decodes every draw command into a flat
//! `Prim` (corners after local coordinates, texture source and format,
//! colour mode, draw-mode word, Gouraud colours, the clip state at that
//! moment). `draw` turns one `Prim` into frame-buffer writes and returns
//! the clocks the drawing costs. Everything a primitive needs is in the
//! `Prim` plus VRAM (character patterns are read while drawing, as the
//! hardware does), so the same list can be replayed elsewhere.
//!
//! Rule set (from the VDP1 User's Manual: parts are drawn with lines,
//! quadrangles "drawn with lines" from edge A-D to edge B-C, holes filled
//! by an anti-aliasing pixel that copies the colour code):
//!
//! * `lerp(a, b, i, n)` = a + floor((2 (b - a) i + n) / 2n): the point
//!   at step `i` of `n` between two integers, halves rounded up.
//! * A line from P to Q takes m = max(|dx|, |dy|) steps and plots m + 1
//!   pixels, pixel j at (lerp(Px, Qx, j, m), lerp(Py, Qy, j, m)). The
//!   major axis moves by exactly one each step, the minor by 0 or 1.
//! * Quadrangles (sprites of all three kinds, polygons): the left edge
//!   is A->D, the right edge B->C. n = the larger of the two edges' step
//!   counts; n + 1 lines are drawn, line i from lerp(A, D, i, n) to
//!   lerp(B, C, i, n) (the shorter edge repeats points). Texture row of
//!   line i = floor(i H / (n + 1)); texture column of pixel j of a line
//!   with m steps = floor(j W / (m + 1)). Normal and scaled sprites are
//!   axis-aligned quadrangles, so this is a plain 1:1 / zoomed copy.
//! * Anti-aliasing (quadrangle lines only, never stand-alone lines /
//!   polylines): when a step changes both x and y, an extra pixel is
//!   plotted first with the previous pixel's colour code (and Gouraud
//!   value, and transparency): at (new x, old y) on an x-major line
//!   (|dx| >= |dy|), at (old x, new y) otherwise. "Previous" follows the
//!   walking order, see pre-clipping. Pixels can therefore be written
//!   twice, which is why half-transparency shows seams.
//! * Pre-clipping (Pclp = 0): a line whose bounding box lies outside the
//!   system clipping rectangle is skipped; a line that starts outside the
//!   rectangle and ends inside it is walked from its end to its start
//!   ("pre-clipping with horizontal inversion"): positions and texture
//!   columns stay, the reading order (end codes) and the anti-aliasing
//!   pixels follow the reversed walk. Pclp = 1 never reverses.
//! * End codes (ECD = 0 and HSS = 0): texels are read along the line in
//!   walking order; without high-speed shrink a reduced line reads every
//!   texel between two samples. The second end code read ends the line
//!   (that pixel and the rest are not drawn); an end-code texel is
//!   transparent. HSS = 1 ignores end codes (manual).
//! * High-speed shrink (HSS = 1) on a line that is reduced (m + 1 < W):
//!   the sampled column is forced even (EOS = 0) or odd (EOS = 1).
//! * Gouraud: the table's 5-bit channels are interpolated with `lerp`
//!   (A->D and B->C per line, then along the line) and added as
//!   value - 16 to the pixel's channels, clamped to 0..31.
//! * Per pixel, in order: system clipping (0..=XC, 0..=YC, inclusive),
//!   user clipping (Clip = 1: Cmod = 0 draws inside the rectangle
//!   including its edges, Cmod = 1 draws everything outside it), mesh
//!   ((x ^ y) & 1 = 0 drawn), double interlace (only lines whose y parity
//!   is DIL, at row y / 2), the frame buffer's own size. Then MSB ON
//!   (sets bit 15, writes nothing else) or the colour calculation.
//! * 8 bits/pixel frame buffers take the low byte of the colour; colour
//!   calculation and MSB ON do not apply there (the manual requires
//!   replace).

/// Clocks: one pixel step. Read-modify-write modes (shadow,
/// half-transparency, Gouraud + half-transparency, MSB ON) cost
/// `RMW_PIXEL` (the manual: "six times longer").
pub const PIXEL: u64 = 1;
pub const RMW_PIXEL: u64 = 6;
/// A pixel step outside the system clipping rectangle: no frame-buffer
/// cycle. The hardware draws 24 million pixels a second (Sega's system
/// overview ST-103, about 0.84 a clock), counted on the pixels it draws;
/// Sega Rally's road quads put 44% of a race frame's steps off screen and
/// the game ends a draw still running at V-blank-in (ENDR), so charging
/// those steps lost the car from frames the hardware completes.
pub const OUTSIDE_CLIP: u64 = 0;
/// Per drawn line: the line set-up, plus the pre-clipping test when
/// Pclp = 0 (the manual: "up to five CPU clock cycles for one line").
pub const LINE_SETUP: u64 = 2;
pub const PRECLIP_TEST: u64 = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    /// Normal, scaled and distorted sprites (a textured quadrangle).
    Sprite,
    Polygon,
    Polyline,
    Line,
}

/// One decoded draw command.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Prim {
    /// VRAM address of the command table.
    pub cmd_addr: u32,
    pub shape: Shape,
    /// Corners A, B, C, D in frame-buffer coordinates (local offset
    /// added). Lines use A and B.
    pub v: [[i32; 2]; 4],
    /// CMDPMOD.
    pub pmod: u16,
    /// CMDCOLR: colour bank, or the non-textured colour.
    pub color: u16,
    /// The colour lookup table (colour mode 1), read with the command.
    pub clut: [u16; 16],
    /// Character pattern address, size in texels, read direction.
    pub tex_addr: u32,
    pub tex_w: u32,
    pub tex_h: u32,
    pub flip_h: bool,
    pub flip_v: bool,
    /// Gouraud table (A, B, C, D), valid when colour calculation bit 2
    /// is set.
    pub gouraud: [u16; 4],
    /// System clipping lower-right corner.
    pub sys_clip: [i32; 2],
    /// User clipping rectangle x0, y0, x1, y1.
    pub user_clip: [i32; 4],
}

impl Prim {
    pub fn mon(&self) -> bool {
        self.pmod & 0x8000 != 0
    }
    pub fn hss(&self) -> bool {
        self.pmod & 0x1000 != 0
    }
    pub fn pclp(&self) -> bool {
        self.pmod & 0x0800 != 0
    }
    pub fn user_clip_on(&self) -> bool {
        self.pmod & 0x0400 != 0
    }
    pub fn clip_outside(&self) -> bool {
        self.pmod & 0x0200 != 0
    }
    pub fn mesh(&self) -> bool {
        self.pmod & 0x0100 != 0
    }
    pub fn ecd(&self) -> bool {
        self.pmod & 0x0080 != 0
    }
    pub fn spd(&self) -> bool {
        self.pmod & 0x0040 != 0
    }
    pub fn color_mode(&self) -> u16 {
        (self.pmod >> 3) & 7
    }
    pub fn calc(&self) -> u16 {
        self.pmod & 7
    }
}

/// The frame buffer being drawn and the latched drawing modes.
pub struct Target<'a> {
    /// 256 KiB, big-endian words.
    pub fb: &'a mut [u8],
    pub bits8: bool,
    /// Pixels per row (512, or 1024 in the 8-bit high-resolution mode).
    pub width: i32,
    /// Rows (256, or 512 in rotation 8).
    pub height: i32,
    pub die: bool,
    pub dil: bool,
    pub eos: bool,
}

#[inline]
pub fn lerp(a: i32, b: i32, i: i32, n: i32) -> i32 {
    if n == 0 {
        return a;
    }
    a + (2 * (b - a) * i + n).div_euclid(2 * n)
}

#[inline]
fn steps(p: [i32; 2], q: [i32; 2]) -> i32 {
    (q[0] - p[0]).abs().max((q[1] - p[1]).abs())
}

#[inline]
fn lerp2(p: [i32; 2], q: [i32; 2], i: i32, n: i32) -> [i32; 2] {
    [lerp(p[0], q[0], i, n), lerp(p[1], q[1], i, n)]
}

/// A Gouraud table entry as its three 5-bit channels (R, G, B).
#[inline]
pub fn channels(c: u16) -> [i32; 3] {
    [
        (c & 31) as i32,
        ((c >> 5) & 31) as i32,
        ((c >> 10) & 31) as i32,
    ]
}

#[inline]
fn lerp3(p: [i32; 3], q: [i32; 3], i: i32, n: i32) -> [i32; 3] {
    [
        lerp(p[0], q[0], i, n),
        lerp(p[1], q[1], i, n),
        lerp(p[2], q[2], i, n),
    ]
}

#[inline]
pub fn gouraud(c: u16, g: [i32; 3]) -> u16 {
    let ch = |v: u16, d: i32| ((v as i32 + d - 16).clamp(0, 31)) as u16;
    ch(c & 31, g[0]) | ch((c >> 5) & 31, g[1]) << 5 | ch((c >> 10) & 31, g[2]) << 10 | (c & 0x8000)
}

#[inline]
pub fn half(c: u16) -> u16 {
    ((c >> 1) & 0x3DEF) | (c & 0x8000)
}

/// Per-channel average (floor), the MSB of `s`.
#[inline]
pub fn average(s: u16, d: u16) -> u16 {
    (((s >> 1) & 0x3DEF) + ((d >> 1) & 0x3DEF) + (s & d & 0x0421)) | (s & 0x8000)
}

#[inline]
fn rd16(vram: &[u8], a: u32) -> u16 {
    let a = (a & 0x7FFFF) as usize;
    u16::from_be_bytes([vram[a], vram[(a + 1) & 0x7FFFF]])
}

/// A pixel about to be plotted: colour code, visibility, Gouraud value.
#[derive(Clone, Copy)]
struct Px {
    color: u16,
    vis: bool,
    g: [i32; 3],
}

struct Ctx<'p> {
    p: &'p Prim,
    clip: [i32; 4],
    user_on: bool,
    user_out: bool,
    mesh: bool,
    mon: bool,
    calc: u16,
    gour: bool,
}

impl Ctx<'_> {
    /// Plot one pixel; returns its clocks.
    #[inline(always)]
    fn plot(&self, t: &mut Target, x: i32, y: i32, px: Px) -> u64 {
        // A step the system clipping rejects costs no drawing cycle (see
        // `OUTSIDE_CLIP`).
        if x < 0 || y < 0 || x > self.p.sys_clip[0] || y > self.p.sys_clip[1] {
            return OUTSIDE_CLIP;
        }
        if !px.vis {
            return PIXEL;
        }
        let rmw = !t.bits8 && (self.mon || matches!(self.calc, 1 | 3 | 7));
        let cost = if rmw { RMW_PIXEL } else { PIXEL };
        if self.user_on {
            let c = &self.clip;
            let inside = x >= c[0] && x <= c[2] && y >= c[1] && y <= c[3];
            if inside == self.user_out {
                return PIXEL;
            }
        }
        if self.mesh && (x ^ y) & 1 != 0 {
            return PIXEL;
        }
        let row = if t.die {
            if (y & 1 != 0) != t.dil {
                return PIXEL;
            }
            y >> 1
        } else {
            y
        };
        if x >= t.width || row >= t.height {
            return PIXEL;
        }
        if t.bits8 {
            t.fb[(row * t.width + x) as usize] = px.color as u8;
            return cost;
        }
        let o = ((row * 512 + x) * 2) as usize;
        let d = u16::from_be_bytes([t.fb[o], t.fb[o + 1]]);
        let s = if self.gour {
            gouraud(px.color, px.g)
        } else {
            px.color
        };
        let out = if self.mon {
            d | 0x8000
        } else {
            match self.calc {
                1 => {
                    if d & 0x8000 == 0 {
                        return cost;
                    }
                    half(d) | 0x8000
                }
                2 | 6 => half(s),
                3 | 7 => {
                    if d & 0x8000 != 0 {
                        average(s, d)
                    } else {
                        s
                    }
                }
                _ => s,
            }
        };
        t.fb[o..o + 2].copy_from_slice(&out.to_be_bytes());
        cost
    }
}

/// Texture sampling state of one primitive.
struct Tex<'p> {
    p: &'p Prim,
    vram: &'p [u8],
    w: i32,
    h: i32,
    mode: u16,
    /// End codes honoured (ECD = 0 and HSS = 0).
    ends: bool,
}

impl Tex<'_> {
    fn raw(&self, col: i32, row: i32) -> u16 {
        let base = self.p.tex_addr;
        let (row, col) = (row as u32, col as u32);
        let w = self.w as u32;
        match self.mode {
            0 | 1 => {
                let b = self.vram[((base + row * (w / 2) + col / 2) & 0x7FFFF) as usize];
                if col & 1 == 0 {
                    (b >> 4) as u16
                } else {
                    (b & 15) as u16
                }
            }
            2..=4 => self.vram[((base + row * w + col) & 0x7FFFF) as usize] as u16,
            _ => rd16(self.vram, base + (row * w + col) * 2),
        }
    }

    fn end_code(&self) -> u16 {
        match self.mode {
            0 | 1 => 0xF,
            2..=4 => 0xFF,
            _ => 0x7FFF,
        }
    }

    /// Colour code and visibility of a raw texel.
    fn resolve(&self, raw: u16) -> (u16, bool) {
        let p = self.p;
        if raw == 0 && !p.spd() {
            return (0, false);
        }
        if self.ends && raw == self.end_code() {
            return (0, false);
        }
        let bank = p.color;
        let c = match self.mode {
            0 => (bank & 0xFFF0) | raw,
            1 => p.clut[raw as usize & 15],
            2 => (bank & 0xFFC0) | (raw & 0x3F),
            3 => (bank & 0xFF80) | (raw & 0x7F),
            4 => (bank & 0xFF00) | raw,
            _ => raw,
        };
        (c, true)
    }

    fn col(&self, u: i32) -> i32 {
        if self.p.flip_h { self.w - 1 - u } else { u }
    }
}

/// Draws one primitive; returns the clocks it costs (pixel and line
/// work; the command fetch is the caller's).
pub fn draw(p: &Prim, vram: &[u8], t: &mut Target) -> u64 {
    let ctx = Ctx {
        p,
        clip: p.user_clip,
        user_on: p.user_clip_on(),
        user_out: p.clip_outside(),
        mesh: p.mesh(),
        mon: p.mon(),
        calc: if t.bits8 { 0 } else { p.calc() },
        gour: !t.bits8 && p.calc() & 4 != 0,
    };
    let g = p.gouraud.map(channels);
    let [a, b, c, d] = p.v;
    match p.shape {
        Shape::Line => span(&ctx, t, None, a, b, -1, g[0], g[1], false),
        Shape::Polyline => {
            span(&ctx, t, None, a, b, -1, g[0], g[1], false)
                + span(&ctx, t, None, b, c, -1, g[1], g[2], false)
                + span(&ctx, t, None, c, d, -1, g[2], g[3], false)
                + span(&ctx, t, None, d, a, -1, g[3], g[0], false)
        }
        Shape::Polygon => quad(&ctx, t, None),
        Shape::Sprite => {
            if p.tex_w == 0 || p.tex_h == 0 {
                return 0;
            }
            let tex = Tex {
                p,
                vram,
                w: p.tex_w as i32,
                h: p.tex_h as i32,
                mode: p.color_mode(),
                ends: !p.ecd() && !p.hss(),
            };
            quad(&ctx, t, Some(&tex))
        }
    }
}

fn quad(ctx: &Ctx, t: &mut Target, tex: Option<&Tex>) -> u64 {
    let p = ctx.p;
    let [a, b, c, d] = p.v;
    let g = p.gouraud.map(channels);
    let n = steps(a, d).max(steps(b, c));
    let mut clocks = 0;
    for i in 0..=n {
        let l = lerp2(a, d, i, n);
        let r = lerp2(b, c, i, n);
        let gl = lerp3(g[0], g[3], i, n);
        let gr = lerp3(g[1], g[2], i, n);
        let row = match tex {
            Some(tx) => {
                let row = (i as i64 * tx.h as i64 / (n as i64 + 1)) as i32;
                if p.flip_v { tx.h - 1 - row } else { row }
            }
            None => -1,
        };
        clocks += span(ctx, t, tex, l, r, row, gl, gr, true);
    }
    clocks
}

/// value(j) = base + floor((p j + q) / den), stepped one j at a time
/// (in `dir`) with no division: identical to evaluating it directly.
pub(super) struct Step {
    pub(super) v: i32,
    r: i64,
    dq: i32,
    dr: i64,
    den: i64,
}

impl Step {
    pub(super) fn new(base: i32, p: i64, q: i64, den: i64, j0: i32, dir: i32) -> Step {
        let num = p * j0 as i64 + q;
        let d = p * dir as i64;
        Step {
            v: base + num.div_euclid(den) as i32,
            r: num.rem_euclid(den),
            dq: d.div_euclid(den) as i32,
            dr: d.rem_euclid(den),
            den,
        }
    }

    /// `lerp(a, b, j, n)`.
    pub(super) fn lerp(a: i32, b: i32, n: i32, j0: i32, dir: i32) -> Step {
        if n == 0 {
            return Step::new(a, 0, 0, 1, 0, 0);
        }
        Step::new(a, 2 * (b - a) as i64, n as i64, 2 * n as i64, j0, dir)
    }

    #[inline]
    pub(super) fn next(&mut self) {
        self.v += self.dq;
        self.r += self.dr;
        if self.r >= self.den {
            self.r -= self.den;
            self.v += 1;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn span(
    ctx: &Ctx,
    t: &mut Target,
    tex: Option<&Tex>,
    l: [i32; 2],
    r: [i32; 2],
    row: i32,
    gl: [i32; 3],
    gr: [i32; 3],
    aa: bool,
) -> u64 {
    let p = ctx.p;
    let m = steps(l, r);
    let mut clocks = LINE_SETUP;
    let mut rev = false;
    if !p.pclp() {
        clocks += PRECLIP_TEST;
        let [cx, cy] = p.sys_clip;
        let (x0, x1) = (l[0].min(r[0]), l[0].max(r[0]));
        let (y0, y1) = (l[1].min(r[1]), l[1].max(r[1]));
        if x1 < 0 || y1 < 0 || x0 > cx || y0 > cy {
            return clocks;
        }
        let inside = |q: [i32; 2]| q[0] >= 0 && q[1] >= 0 && q[0] <= cx && q[1] <= cy;
        rev = !inside(l) && inside(r);
    }
    let x_major = (r[0] - l[0]).abs() >= (r[1] - l[1]).abs();
    let reduce = tex.is_some_and(|tx| m + 1 < tx.w);
    let hss = tex.is_some() && p.hss() && reduce;
    let mut prev: Option<([i32; 2], Px)> = None;
    let mut last_u: Option<i32> = None;
    let mut last_px = Px {
        color: 0,
        vis: false,
        g: [16; 3],
    };
    let mut ends = 0;
    // Exact incremental forms of `lerp` (and of the texture column),
    // walking j = 0..=m, or m..=0 when reversed.
    let (j0, dir) = if rev { (m, -1) } else { (0, 1) };
    let mut sx = Step::lerp(l[0], r[0], m, j0, dir);
    let mut sy = Step::lerp(l[1], r[1], m, j0, dir);
    let mut sg = ctx
        .gour
        .then(|| [0, 1, 2].map(|c| Step::lerp(gl[c], gr[c], m, j0, dir)));
    let mut su = tex.map(|tx| Step::new(0, tx.w as i64, 0, m as i64 + 1, j0, dir));
    for _ in 0..=m {
        let pos = [sx.v, sy.v];
        sx.next();
        sy.next();
        let g = match sg.as_mut() {
            Some(sg) => {
                let g = [sg[0].v, sg[1].v, sg[2].v];
                sg.iter_mut().for_each(Step::next);
                g
            }
            None => [16; 3],
        };
        let px = match tex {
            Some(tx) => {
                let su = su.as_mut().unwrap();
                let mut u = su.v;
                su.next();
                if hss {
                    u = ((u & !1) | t.eos as i32).min(tx.w - 1);
                }
                // Texels read since the previous sample, in walking order
                // (a repeated sample reads nothing new).
                let mut stop = false;
                if last_u != Some(u) {
                    let mut k = match last_u {
                        Some(lu) if !hss => lu + (u - lu).signum(),
                        _ => u,
                    };
                    let dir = (u - k).signum();
                    loop {
                        if k != u {
                            clocks += PIXEL;
                        }
                        if tx.ends && tx.raw(tx.col(k), row) == tx.end_code() {
                            ends += 1;
                            if ends >= 2 {
                                stop = true;
                                break;
                            }
                        }
                        if k == u {
                            break;
                        }
                        k += dir;
                    }
                }
                if stop {
                    break;
                }
                if last_u != Some(u) {
                    let (color, vis) = tx.resolve(tx.raw(tx.col(u), row));
                    last_px = Px { color, vis, g };
                }
                last_u = Some(u);
                Px { g, ..last_px }
            }
            None => Px {
                color: p.color,
                vis: true,
                g,
            },
        };
        if aa {
            if let Some((q, qpx)) = prev {
                if q[0] != pos[0] && q[1] != pos[1] {
                    let e = if x_major {
                        [pos[0], q[1]]
                    } else {
                        [q[0], pos[1]]
                    };
                    clocks += ctx.plot(t, e[0], e[1], qpx);
                }
            }
        }
        clocks += ctx.plot(t, pos[0], pos[1], px);
        prev = Some((pos, px));
    }
    clocks
}
