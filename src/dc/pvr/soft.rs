//! Software renderer: the reference for the PowerVR2's image synthesis.
//!
//! A render (STARTRENDER) draws one list set into the tile area the
//! region array covers, then writes it to the frame buffer in the
//! FB_W_CTRL format:
//!
//! 1. background plane (ISP_BACKGND_T / _D) fills colour and depth;
//! 2. visibility: opaque and punch-through triangles are depth-tested
//!    (ISP compare mode, Z-write bit); punch-through texels below
//!    PT_ALPHA_REF are discarded. Each pixel keeps the triangle that
//!    won it;
//! 3. opaque modifier volumes mark pixels inside (inclusion) or
//!    outside (exclusion) volumes;
//! 4. shading: every visible pixel is shaded once by its winning
//!    triangle — texture (point / bilinear, mip level per triangle),
//!    shading instruction, offset colour, fog, the second parameter set
//!    of two-volume polygons or the shadow intensity inside volumes;
//! 5. translucent list: auto-sorted per pixel (all fragments sorted far
//!    to near, then blended in that order) unless the region / ISP feed
//!    asks for pre-sorting (drawn in submission order with depth test).
//!
//! The same staged structure is what the GPU renderer follows.

use std::sync::Arc;

use super::regs::*;
use super::ta::{Kind, List, Lists, OPAQUE, OPAQUE_MOD, PUNCH, Poly, TRANS, TRANS_MOD, Vertex};
use super::tex::{TexCache, TexKey, Texture};
use super::{Pvr, Vram, VramWrite, area32, rd32_area32};

/// One triangle ready for rasterizing.
#[derive(Clone, Copy)]
pub struct Tri {
    pub v: [Vertex; 3],
    pub poly: usize,
    pub list: usize,
    /// Unique within the render (visibility owner id).
    pub id: u32,
}

/// Render settings read from the registers and the region array.
#[derive(Clone, Copy, Debug)]
pub struct Setup {
    pub w: usize,
    pub h: usize,
    pub pt_ref: u32,
    pub cull_val: f32,
    pub shad_scale: u32,
    pub fog_density: f32,
    pub fog_ram: u32,
    pub fog_vert: u32,
    pub presort: bool,
    pub z_clear: bool,
    pub half_offset: bool,
}

/// The tile area and sort mode from the region array.
pub fn region_setup(pvr: &Pvr, vram: &[u8]) -> Setup {
    let base = pvr.get(REGION_BASE);
    let type2 = pvr.get(FPU_PARAM_CFG) & (1 << 21) != 0;
    let words = if type2 { 6 } else { 5 };
    let (mut tx, mut ty) = (0u32, 0u32);
    let mut presort = pvr.get(ISP_FEED_CFG) & 1 != 0;
    let mut z_clear = false;
    let mut a = base;
    for _ in 0..1200 {
        let ctl = rd32_area32(vram, a);
        // Older NAOMI states can contain texture bytes in place of
        // region headers. Reserved low bits cannot be tile coordinates.
        // Recover only when the TA grid and write clip agree.
        if ctl & 3 != 0 && vram.len() > super::VRAM_SIZE {
            let grid = pvr.get(TA_GLOB_TILE_CLIP);
            let (x, y) = (grid & 63, (grid >> 16) & 63);
            if (x | y) != 0 && x == pvr.get(FB_X_CLIP) >> 21 && y == pvr.get(FB_Y_CLIP) >> 21 {
                tx = x;
                ty = y;
                presort = pvr.get(ISP_FEED_CFG) & 1 != 0;
                z_clear = true;
                break;
            }
        }
        tx = tx.max((ctl >> 2) & 0x3F);
        ty = ty.max((ctl >> 8) & 0x3F);
        if ctl & (1 << 30) == 0 {
            z_clear = true;
        }
        if ctl & (1 << 29) != 0 {
            presort = true;
        }
        a += words * 4;
        if ctl & 0x8000_0000 != 0 {
            break;
        }
    }
    let fd = pvr.get(FOG_DENSITY);
    let mant = ((fd >> 8) & 0xFF) as f32 / 128.0;
    let exp = (fd & 0xFF) as u8 as i8 as i32;
    Setup {
        w: ((tx + 1) * 32).min(1280) as usize,
        h: ((ty + 1) * 32).min(1024) as usize,
        pt_ref: pvr.get(PT_ALPHA_REF) & 0xFF,
        cull_val: f32::from_bits(pvr.get(FPU_CULL_VAL) & 0x7FFF_FFFF),
        shad_scale: pvr.get(FPU_SHAD_SCALE),
        fog_density: mant * 2f32.powi(exp),
        fog_ram: pvr.get(FOG_COL_RAM),
        fog_vert: pvr.get(FOG_COL_VERT),
        presort,
        z_clear,
        half_offset: pvr.get(HALF_OFFSET) & 1 != 0,
    }
}

/// The triangles of a list, culled, in submission order.
pub fn triangles(list: &List, which: usize, cull_val: f32, next_id: &mut u32) -> Vec<Tri> {
    let mut out = Vec::new();
    for (pi, p) in list.polys.iter().enumerate() {
        let vs = &list.verts[p.first as usize..(p.first + p.count) as usize];
        let n = vs.len();
        if n < 3 {
            continue;
        }
        let cull = (p.isp >> 27) & 3;
        for i in 0..n - 2 {
            let (a, b, c) = if p.kind == Kind::Strip && i & 1 == 1 {
                (vs[i + 1], vs[i], vs[i + 2])
            } else {
                (vs[i], vs[i + 1], vs[i + 2])
            };
            if !(a.x.is_finite()
                && a.y.is_finite()
                && b.x.is_finite()
                && b.y.is_finite()
                && c.x.is_finite()
                && c.y.is_finite())
            {
                continue;
            }
            if p.kind != Kind::Volume && cull != 0 {
                let area = tri_area(a.x, a.y, b.x, b.y, c.x, c.y);
                if area.abs() < cull_val {
                    continue;
                }
                // Mode 2 removes one winding, 3 the other (screen y down).
                if (cull == 2 && area < 0.0) || (cull == 3 && area > 0.0) {
                    continue;
                }
            }
            *next_id += 1;
            out.push(Tri {
                v: [a, b, c],
                poly: pi,
                list: which,
                id: *next_id,
            });
        }
    }
    out
}

/// Whether a comes before b in the fixed order of edge endpoints: the
/// one nearer the origin (|x| + |y|) first, ties lexicographic. The
/// edge function is evaluated from that endpoint, so its differences
/// to the sample stay small: shadow volumes extruded to "infinity"
/// (Sonic Adventure 2's, vertices at x -1e8, y 2e9 with 1/w = 1e5)
/// measured from the far endpoint lost the sample's position in the
/// rounding of x - 1e8 (an ulp of 8 px times a 2e9 slope): the walls
/// of the volume went several pixels wide and their parity left dark
/// streaks under the character. Both triangles of a shared edge still
/// pick the same endpoint, so the value cancels exactly as before.
#[inline]
fn edge_low(ax: f32, ay: f32, bx: f32, by: f32) -> bool {
    let (ma, mb) = (ax.abs() + ay.abs(), bx.abs() + by.abs());
    ma < mb || (ma == mb && (ax < bx || (ax == bx && ay <= by)))
}

/// Value of the edge function of the edge between a and b at p, always
/// evaluated from the lower endpoint to the higher one: the two
/// triangles sharing an edge compute the very same number, whatever
/// order each lists the endpoints in. The direction a triangle walks
/// the edge in is applied afterwards as a truth value (`inside_edge`),
/// not as arithmetic on the value. Two separately rounded products and
/// one subtraction: a sample exactly on an endpoint gets exactly 0 from
/// every edge through it. `edge_value` in gpu.wgsl computes the same
/// bits (see there for what went wrong with two forms and with fused
/// multiply-adds).
#[inline]
fn edge_value(ax: f32, ay: f32, bx: f32, by: f32, px: f32, py: f32) -> f32 {
    let ((lx, ly), (hx, hy)) = if edge_low(ax, ay, bx, by) {
        ((ax, ay), (bx, by))
    } else {
        ((bx, by), (ax, ay))
    };
    (hx - lx) * (py - ly) - (hy - ly) * (px - lx)
}

/// Whether a sample with edge value `e` is on the inner side of the edge
/// a -> b of a triangle of orientation `pos` (area > 0). A sample
/// exactly on the edge goes by the edge's direction (with the triangle
/// turned to positive orientation); the neighbour walks the edge the
/// other way and decides the other way, so exactly one of the two
/// triangles takes it.
#[inline]
fn inside_edge(ax: f32, ay: f32, bx: f32, by: f32, e: f32, pos: bool) -> bool {
    // The value counts negated when the triangle walks the edge from its
    // higher endpoint, and once more when its orientation is negative.
    let neg = edge_low(ax, ay, bx, by) != pos;
    if e != 0.0 {
        return (e > 0.0) != neg;
    }
    let (dx, dy) = if pos {
        (bx - ax, by - ay)
    } else {
        (ax - bx, ay - by)
    };
    dy > 0.0 || (dy == 0.0 && dx < 0.0)
}

/// The edge value as the triangle counts it (inside = positive): for the
/// weights only, never for the coverage decision.
#[inline]
fn edge_signed(ax: f32, ay: f32, bx: f32, by: f32, e: f32, pos: bool) -> f32 {
    if edge_low(ax, ay, bx, by) != pos { -e } else { e }
}

/// Twice the signed area of a, b, c (positive = counter-clockwise in
/// x right / y down terms of `coverage`), as the edge function of the
/// SHORTEST edge at the opposite vertex. The textbook form from vertex a
/// loses everything for a wall of a volume extruded to "infinity": Sonic
/// Adventure 2's walls run from a ring point (x 270, y 356) to a far one
/// (x -9.2e7, y 2.1e9), the two products of the a-form are ~2e17 with an
/// ulp of 1.6e10, and the true area (1.05e10) came out as 0 — the wall
/// half was dropped and the volume's parity left thin dark lines along
/// every wall (the character's "outline"). From the short edge the
/// differences are exact or nearly so and the products round by 1e-7 of
/// themselves. The same sequence runs in gpu.wgsl (`tri_area`).
#[inline]
pub fn tri_area(ax: f32, ay: f32, bx: f32, by: f32, cx: f32, cy: f32) -> f32 {
    let lab = (bx - ax).abs() + (by - ay).abs();
    let lbc = (cx - bx).abs() + (cy - by).abs();
    let lca = (ax - cx).abs() + (ay - cy).abs();
    if lab <= lbc && lab <= lca {
        let e = edge_value(ax, ay, bx, by, cx, cy);
        if edge_low(ax, ay, bx, by) { e } else { -e }
    } else if lbc <= lca {
        let e = edge_value(bx, by, cx, cy, ax, ay);
        if edge_low(bx, by, cx, cy) { e } else { -e }
    } else {
        let e = edge_value(cx, cy, ax, ay, bx, by);
        if edge_low(cx, cy, ax, ay) { e } else { -e }
    }
}

/// Coverage of point (px, py): screen barycentrics of a, b, c when the
/// point is inside (edges shared with a neighbour belong to exactly one
/// of the two), `None` outside. The GPU shader (`cover` in gpu.wgsl)
/// evaluates the same expressions.
#[inline]
pub fn coverage(t: &[Vertex; 3], px: f32, py: f32) -> Option<[f32; 3]> {
    let [a, b, c] = t;
    let area = tri_area(a.x, a.y, b.x, b.y, c.x, c.y);
    if area == 0.0 || !area.is_finite() {
        return None;
    }
    let pos = area > 0.0;
    let v_ab = edge_value(a.x, a.y, b.x, b.y, px, py);
    let v_bc = edge_value(b.x, b.y, c.x, c.y, px, py);
    let v_ca = edge_value(c.x, c.y, a.x, a.y, px, py);
    if !(inside_edge(a.x, a.y, b.x, b.y, v_ab, pos)
        && inside_edge(b.x, b.y, c.x, c.y, v_bc, pos)
        && inside_edge(c.x, c.y, a.x, a.y, v_ca, pos))
    {
        return None;
    }
    let e_ab = edge_signed(a.x, a.y, b.x, b.y, v_ab, pos);
    let e_bc = edge_signed(b.x, b.y, c.x, c.y, v_bc, pos);
    let e_ca = edge_signed(c.x, c.y, a.x, a.y, v_ca, pos);
    let sum = e_ab + e_bc + e_ca;
    if !(sum > 0.0) {
        return None;
    }
    let inv = 1.0 / sum;
    Some([e_bc * inv, e_ca * inv, e_ab * inv])
}

/// Edge-function rasterizer: calls `f(x, y, b0, b1, b2)` with screen
/// barycentrics for each covered pixel inside (0,0)-(w,h) and the
/// user clip (sample points at the pixel corner plus `off`).
#[inline]
pub fn raster(
    t: &[Vertex; 3],
    w: usize,
    h: usize,
    clip: [u8; 5],
    off: f32,
    mut f: impl FnMut(usize, usize, f32, f32, f32),
) {
    let [a, b, c] = t;
    if !(a.x.is_finite() && a.y.is_finite() && b.x.is_finite())
        || !(b.y.is_finite() && c.x.is_finite() && c.y.is_finite())
    {
        return;
    }
    let mut x0 = (a.x.min(b.x).min(c.x) - off).floor().max(0.0) as i64;
    let mut y0 = (a.y.min(b.y).min(c.y) - off).floor().max(0.0) as i64;
    let mut x1 = ((a.x.max(b.x).max(c.x) - off).floor() as i64 + 1).min(w as i64);
    let mut y1 = ((a.y.max(b.y).max(c.y) - off).floor() as i64 + 1).min(h as i64);
    if clip[0] == 2 {
        x0 = x0.max(clip[1] as i64 * 32);
        y0 = y0.max(clip[2] as i64 * 32);
        x1 = x1.min((clip[3] as i64 + 1) * 32);
        y1 = y1.min((clip[4] as i64 + 1) * 32);
    }
    if x0 >= x1 || y0 >= y1 {
        return;
    }
    for y in y0..y1 {
        let py = y as f32 + off;
        for x in x0..x1 {
            if clip[0] == 3 {
                let (tx, ty) = ((x / 32) as u8, (y / 32) as u8);
                if tx >= clip[1] && tx <= clip[3] && ty >= clip[2] && ty <= clip[4] {
                    continue;
                }
            }
            if let Some([w0, w1, w2]) = coverage(t, x as f32 + off, py) {
                f(x as usize, y as usize, w0, w1, w2);
            }
        }
    }
}

#[inline]
pub fn depth_pass(mode: u32, new: f32, old: f32) -> bool {
    match mode {
        0 => false,
        1 => new < old,
        2 => new == old,
        3 => new <= old,
        4 => new > old,
        5 => new != old,
        6 => new >= old,
        _ => true,
    }
}

#[inline]
pub fn ch(c: u32, s: u32) -> u32 {
    (c >> s) & 0xFF
}

#[inline]
fn lerp_color(a: u32, b: u32, c: u32, w: [f32; 3]) -> u32 {
    let mut out = 0;
    for s in [0, 8, 16, 24] {
        // Rounded, as the GPU path (gpu.wgsl `lerp_color`).
        let v = ch(a, s) as f32 * w[0] + ch(b, s) as f32 * w[1] + ch(c, s) as f32 * w[2] + 0.5;
        out |= (v.clamp(0.0, 255.0) as u32) << s;
    }
    out
}

/// What shading needs about one triangle and parameter set.
pub struct Shader {
    pub tex: Option<Arc<Texture>>,
    pub level: usize,
    pub tsp: u32,
    pub second: bool,
}

/// Texture sample (ARGB) at normalized (u, v).
pub fn sample(t: &Texture, level: usize, tsp: u32, u: f32, v: f32) -> u32 {
    let (px, w, h) = t.level(level);
    let (w, h) = (w as i32, h as i32);
    let wrap = |c: i32, n: i32, flip: bool, clamp: bool| -> i32 {
        if clamp {
            c.clamp(0, n - 1)
        } else if flip {
            let m = c.rem_euclid(2 * n);
            if m >= n { 2 * n - 1 - m } else { m }
        } else {
            c.rem_euclid(n)
        }
    };
    let (fu, fv) = (tsp & (1 << 18) != 0, tsp & (1 << 17) != 0);
    let (cu, cv) = (tsp & (1 << 16) != 0, tsp & (1 << 15) != 0);
    let filter = (tsp >> 13) & 3;
    let tu = u * w as f32;
    let tv = v * h as f32;
    // Coordinates far outside any texture (or not numbers): the first
    // texel (the GPU path does the same).
    if !(tu.abs() < 1e9) || !(tv.abs() < 1e9) {
        return px[0];
    }
    if filter == 0 {
        let x = wrap(tu.floor() as i32, w, fu, cu);
        let y = wrap(tv.floor() as i32, h, fv, cv);
        return px[(y * w + x) as usize];
    }
    let (su, sv) = (tu - 0.5, tv - 0.5);
    let (x0, y0) = (su.floor(), sv.floor());
    let (ax, ay) = (((su - x0) * 256.0) as u32, ((sv - y0) * 256.0) as u32);
    let (x0, y0) = (x0 as i32, y0 as i32);
    let xa = wrap(x0, w, fu, cu);
    let xb = wrap(x0 + 1, w, fu, cu);
    let ya = wrap(y0, h, fv, cv);
    let yb = wrap(y0 + 1, h, fv, cv);
    let p00 = px[(ya * w + xa) as usize];
    let p10 = px[(ya * w + xb) as usize];
    let p01 = px[(yb * w + xa) as usize];
    let p11 = px[(yb * w + xb) as usize];
    let mut out = 0;
    for s in [0, 8, 16, 24] {
        let top = ch(p00, s) * (256 - ax) + ch(p10, s) * ax;
        let bot = ch(p01, s) * (256 - ax) + ch(p11, s) * ax;
        out |= ((top * (256 - ay) + bot * ay) >> 16) << s;
    }
    out
}

#[inline]
fn mul8(a: u32, b: u32) -> u32 {
    (a * b + 127) / 255
}

/// Fog factor (0-255) from the fog table for 1/w `z`.
pub fn fog_table(pvr: &Pvr, density: f32, z: f32) -> u32 {
    let v = density * z;
    let (idx, frac) = if !(v >= 1.0) {
        (0usize, 0.0f32)
    } else {
        let e = v.log2().floor().clamp(0.0, 7.0);
        let m = (v / e.exp2() - 1.0).clamp(0.0, 0.9999) * 16.0;
        ((e as usize) * 16 + m as usize, m.fract())
    };
    let idx = idx.min(127);
    let entry = pvr.get(FOG_TABLE + idx as u32 * 4);
    let hi = (entry >> 8) & 0xFF;
    let lo = entry & 0xFF;
    (hi as f32 + (lo as f32 - hi as f32) * frac).clamp(0.0, 255.0) as u32
}

#[inline]
fn fog_mix(c: u32, fog: u32, f: u32) -> u32 {
    let mut o = c & 0xFF00_0000;
    for sh in [0, 8, 16] {
        o |= ((ch(c, sh) * (255 - f) + ch(fog, sh) * f) / 255) << sh;
    }
    o
}

/// Shade one pixel from interpolated base / offset colours and the
/// texel: shading instruction, offset colour, fog.
#[inline]
#[allow(clippy::too_many_arguments)]
pub fn combine(
    pvr: &Pvr,
    s: &Setup,
    isp: u32,
    tsp: u32,
    base: u32,
    offset: u32,
    tex: Option<u32>,
    z: f32,
) -> u32 {
    let base = if tsp & (1 << 20) != 0 {
        base
    } else {
        base | 0xFF00_0000
    };
    let mut out = match tex {
        None => base,
        Some(t) => {
            let t = if tsp & (1 << 19) != 0 {
                t | 0xFF00_0000
            } else {
                t
            };
            let (ta, ba) = (ch(t, 24), ch(base, 24));
            match (tsp >> 6) & 3 {
                0 => t,
                1 => {
                    let mut o = ta << 24;
                    for sh in [0, 8, 16] {
                        o |= mul8(ch(t, sh), ch(base, sh)) << sh;
                    }
                    o
                }
                2 => {
                    let mut o = ba << 24;
                    for sh in [0, 8, 16] {
                        o |= ((ch(t, sh) * ta + ch(base, sh) * (255 - ta)) / 255) << sh;
                    }
                    o
                }
                _ => {
                    let mut o = mul8(ta, ba) << 24;
                    for sh in [0, 8, 16] {
                        o |= mul8(ch(t, sh), ch(base, sh)) << sh;
                    }
                    o
                }
            }
        }
    };
    if isp & (1 << 24) != 0 && isp & (1 << 25) != 0 {
        // Offset colour (textured polygons only).
        let mut o = out & 0xFF00_0000;
        for sh in [0, 8, 16] {
            o |= (ch(out, sh) + ch(offset, sh)).min(255) << sh;
        }
        out = o;
    }
    match (tsp >> 22) & 3 {
        0 => out = fog_mix(out, s.fog_ram, fog_table(pvr, s.fog_density, z)),
        1 if isp & (1 << 24) != 0 => out = fog_mix(out, s.fog_vert, ch(offset, 24)),
        3 => out = (fog_table(pvr, s.fog_density, z) << 24) | (s.fog_ram & 0xFF_FFFF),
        _ => {}
    }
    out
}

/// Blend `src` onto `dst` with the TSP's source / destination factors.
#[inline]
pub fn blend(tsp: u32, src: u32, dst: u32) -> u32 {
    let sa = ch(src, 24);
    let da = ch(dst, 24);
    let factor = |k: u32, other: u32| -> [u32; 4] {
        match k {
            0 => [0; 4],
            1 => [255; 4],
            2 => [ch(other, 0), ch(other, 8), ch(other, 16), ch(other, 24)],
            3 => [
                255 - ch(other, 0),
                255 - ch(other, 8),
                255 - ch(other, 16),
                255 - ch(other, 24),
            ],
            4 => [sa; 4],
            5 => [255 - sa; 4],
            6 => [da; 4],
            _ => [255 - da; 4],
        }
    };
    let fs = factor(tsp >> 29, dst);
    let fd = factor((tsp >> 26) & 7, src);
    let mut o = 0;
    for (i, sh) in [0u32, 8, 16, 24].into_iter().enumerate() {
        let v = (ch(src, sh) * fs[i] + ch(dst, sh) * fd[i]) / 255;
        o |= v.min(255) << sh;
    }
    o
}

/// Mip level for a triangle: half the log2 ratio of texel area to
/// pixel area (plus the TSP's D adjust).
pub fn lod(
    v: &[Vertex; 3],
    tex_w: u32,
    tex_h: u32,
    levels: usize,
    tsp: u32,
    second: bool,
) -> usize {
    if levels <= 1 {
        return 0;
    }
    let [a, b, c] = v;
    let sa = ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)).abs();
    let uv = |p: &Vertex| if second { (p.u1, p.v1) } else { (p.u, p.v) };
    let ((au, av), (bu, bv), (cu, cv)) = (uv(a), uv(b), uv(c));
    let ta = ((bu - au) * (cv - av) - (cu - au) * (bv - av)).abs() * (tex_w * tex_h) as f32;
    if sa <= 0.0 || ta <= 0.0 || !ta.is_finite() {
        return 0;
    }
    let d_adj = ((tsp >> 8) & 0xF) as f32 * 0.25 - 1.0;
    let l = 0.5 * (ta / sa).log2() + d_adj;
    (l.max(0.0) as usize).min(levels - 1)
}

/// The frame being rendered.
pub struct Frame {
    pub w: usize,
    pub h: usize,
    pub color: Vec<u32>,
    pub depth: Vec<f32>,
    pub owner: Vec<u32>,
    pub modmask: Vec<bool>,
}

fn poly_of<'a>(lists: &'a Lists, t: &Tri) -> &'a Poly {
    &lists.lists[t.list].polys[t.poly]
}

/// Interpolate a triangle's attributes at barycentrics `w` with
/// perspective correction (z = 1/w). Flat shading takes the last
/// vertex's colours.
#[inline]
fn interp(t: &Tri, w: [f32; 3], second: bool, gouraud: bool) -> (f32, f32, u32, u32) {
    let [a, b, c] = &t.v;
    let pz = [w[0] * a.z, w[1] * b.z, w[2] * c.z];
    let zs = pz[0] + pz[1] + pz[2];
    let k = if zs != 0.0 { 1.0 / zs } else { 0.0 };
    let pw = [pz[0] * k, pz[1] * k, pz[2] * k];
    let (u, v) = if second {
        (
            a.u1 * pw[0] + b.u1 * pw[1] + c.u1 * pw[2],
            a.v1 * pw[0] + b.v1 * pw[1] + c.v1 * pw[2],
        )
    } else {
        (
            a.u * pw[0] + b.u * pw[1] + c.u * pw[2],
            a.v * pw[0] + b.v * pw[1] + c.v * pw[2],
        )
    };
    let (ba, bb, bc, oa, ob, oc) = if second {
        (a.base1, b.base1, c.base1, a.offset1, b.offset1, c.offset1)
    } else {
        (a.base, b.base, c.base, a.offset, b.offset, c.offset)
    };
    if gouraud {
        (u, v, lerp_color(ba, bb, bc, pw), lerp_color(oa, ob, oc, pw))
    } else {
        (u, v, bc, oc)
    }
}

fn shade_px(pvr: &Pvr, s: &Setup, p: &Poly, t: &Tri, sh: &Shader, w: [f32; 3], z: f32) -> u32 {
    let gouraud = p.isp & (1 << 23) != 0;
    let (u, v, base, off) = interp(t, w, sh.second, gouraud);
    let texel = sh
        .tex
        .as_ref()
        .map(|tex| sample(tex, sh.level, sh.tsp, u, v));
    combine(pvr, s, p.isp, sh.tsp, base, off, texel, z)
}

fn shader_for(
    pvr: &Pvr,
    vram: &Vram,
    cache: &mut TexCache,
    p: &Poly,
    t: &Tri,
    second: bool,
) -> Shader {
    let k = second as usize;
    let tsp = p.tsp[k];
    let tex = if p.isp & (1 << 25) != 0 {
        Some(cache.get(TexKey::new(pvr, p.tex[k], tsp), vram, pvr))
    } else {
        None
    };
    let level = tex
        .as_ref()
        .map(|x| lod(&t.v, x.w, x.h, x.levels.len(), tsp, second))
        .unwrap_or(0);
    Shader {
        tex,
        level,
        tsp,
        second,
    }
}

/// The background plane's colour (its first vertex) and depth
/// (ISP_BACKGND_D).
pub fn background(pvr: &Pvr, vram: &[u8]) -> (u32, f32) {
    let tag = pvr.get(ISP_BACKGND_T);
    let base = pvr.get(PARAM_BASE) & 0xF0_0000;
    let addr = base + ((tag >> 1) & 0x3F_FFFC);
    let isp = rd32_area32(vram, addr);
    let textured = isp & (1 << 25) != 0;
    let uv16 = isp & (1 << 22) != 0;
    // Words: ISP, TSP, TEX, then x, y, z, [u, v | uv], base colour.
    let col = 3
        + 3
        + if textured {
            if uv16 { 1 } else { 2 }
        } else {
            0
        };
    let color = rd32_area32(vram, addr + col * 4) | 0xFF00_0000;
    (color, f32::from_bits(pvr.get(ISP_BACKGND_D)))
}

/// Modifier volumes: mark pixels by the volumes' inclusion / exclusion
/// rules against `depth` (one flag per pixel).
pub fn modifier_volumes(
    list: &List,
    w: usize,
    h: usize,
    depth: &[f32],
    off: f32,
    mask: &mut [bool],
) {
    let mut parity = vec![false; w * h];
    let mut touched: Vec<usize> = Vec::new();
    for p in &list.polys {
        let v = &list.verts[p.first as usize..(p.first + 3) as usize];
        let tri = [v[0], v[1], v[2]];
        raster(&tri, w, h, [0; 5], off, |x, y, w0, w1, w2| {
            let z = w0 * tri[0].z + w1 * tri[1].z + w2 * tri[2].z;
            let i = y * w + x;
            if z >= depth[i] {
                parity[i] = !parity[i];
                touched.push(i);
            }
        });
        let instr = p.isp >> 29;
        if instr == 1 || instr == 2 {
            if instr == 1 {
                for &i in &touched {
                    if parity[i] {
                        mask[i] = true;
                    }
                }
            } else {
                // Exclusion: everything outside the volume.
                let mut inside = vec![false; w * h];
                for &i in &touched {
                    inside[i] = parity[i];
                }
                for (m, ins) in mask.iter_mut().zip(inside.iter()) {
                    if !ins {
                        *m = true;
                    }
                }
            }
            for &i in &touched {
                parity[i] = false;
            }
            touched.clear();
        }
    }
}

/// Render `lists` with the current registers into VRAM.
pub fn render(pvr: &mut Pvr, vram: &mut Vram, lists: &Lists) {
    let s = region_setup(pvr, vram);
    let f = render_frame(pvr, vram, lists, &s);
    write_back(pvr, vram, &f.color, f.w, f.h);
    pvr.last_render = Some((pvr.get(FB_W_SOF1), f.w as u32, f.h as u32));
}

/// Draw everything into a frame (no write-back).
pub fn render_frame(pvr: &Pvr, vram: &Vram, lists: &Lists, s: &Setup) -> Frame {
    let (w, h) = (s.w, s.h);
    let (bg, bg_z) = background(pvr, vram);
    let mut f = Frame {
        w,
        h,
        color: vec![bg; w * h],
        depth: vec![bg_z; w * h],
        owner: vec![0; w * h],
        modmask: vec![false; w * h],
    };
    let off = if s.half_offset { 0.5 } else { 0.0 };
    let mut cache = pvr.soft_tex.lock().unwrap_or_else(|e| e.into_inner());
    cache.begin(vram);
    let mut next_id = 0u32;

    // Visibility pass: opaque, then punch-through with its alpha test.
    let mut solid: Vec<Tri> = triangles(&lists.lists[OPAQUE], OPAQUE, s.cull_val, &mut next_id);
    solid.extend(triangles(
        &lists.lists[PUNCH],
        PUNCH,
        s.cull_val,
        &mut next_id,
    ));
    let mut shaders: Vec<Option<Shader>> = Vec::with_capacity(solid.len());
    for t in &solid {
        let p = poly_of(lists, t);
        let zw = p.isp & (1 << 26) == 0;
        let mode = p.isp >> 29;
        let pt = t.list == PUNCH;
        let sh = if pt {
            Some(shader_for(pvr, vram, &mut cache, p, t, false))
        } else {
            None
        };
        raster(&t.v, w, h, p.clip, off, |x, y, w0, w1, w2| {
            let i = y * w + x;
            let z = w0 * t.v[0].z + w1 * t.v[1].z + w2 * t.v[2].z;
            // Punch-through always tests "greater or equal".
            let pass = if pt {
                z >= f.depth[i]
            } else {
                depth_pass(mode, z, f.depth[i])
            };
            if !pass {
                return;
            }
            if let Some(sh) = &sh {
                let c = shade_px(pvr, s, p, t, sh, [w0, w1, w2], z);
                if ch(c, 24) < s.pt_ref {
                    return;
                }
            }
            if zw {
                f.depth[i] = z;
            }
            f.owner[i] = t.id;
        });
        shaders.push(sh);
    }

    // Modifier volumes on the visible surfaces.
    if !lists.lists[OPAQUE_MOD].is_empty() {
        modifier_volumes(
            &lists.lists[OPAQUE_MOD],
            w,
            h,
            &f.depth,
            off,
            &mut f.modmask,
        );
    }

    // Shading pass: each visible pixel once, by its owner.
    let shadow = s.shad_scale & 0x100 != 0;
    let scale = s.shad_scale & 0xFF;
    for (k, t) in solid.iter().enumerate() {
        let p = poly_of(lists, t);
        let sh0 = match shaders[k].take() {
            Some(x) => x,
            None => shader_for(pvr, vram, &mut cache, p, t, false),
        };
        let sh1 = if p.two_volume {
            Some(shader_for(pvr, vram, &mut cache, p, t, true))
        } else {
            None
        };
        let affected = p.pcw & 0x80 != 0;
        raster(&t.v, w, h, p.clip, off, |x, y, w0, w1, w2| {
            let i = y * w + x;
            if f.owner[i] != t.id {
                return;
            }
            let z = w0 * t.v[0].z + w1 * t.v[1].z + w2 * t.v[2].z;
            let inside = f.modmask[i];
            f.color[i] = match (&sh1, inside) {
                (Some(s1), true) => shade_px(pvr, s, p, t, s1, [w0, w1, w2], z),
                _ => {
                    let c = shade_px(pvr, s, p, t, &sh0, [w0, w1, w2], z);
                    if inside && affected && shadow {
                        let mut o = c & 0xFF00_0000;
                        for sh in [0, 8, 16] {
                            o |= (ch(c, sh) * scale / 256) << sh;
                        }
                        o
                    } else {
                        c
                    }
                }
            };
        });
    }

    // Translucent list.
    let trans = triangles(&lists.lists[TRANS], TRANS, s.cull_val, &mut next_id);
    if !trans.is_empty() {
        // Translucent modifier volumes against the opaque depth.
        let mut tmask = vec![
            false;
            if lists.lists[TRANS_MOD].is_empty() {
                0
            } else {
                w * h
            }
        ];
        if !tmask.is_empty() {
            modifier_volumes(&lists.lists[TRANS_MOD], w, h, &f.depth, off, &mut tmask);
        }
        if s.presort {
            for t in &trans {
                let p = poly_of(lists, t);
                let sh = shader_for(pvr, vram, &mut cache, p, t, false);
                let mode = p.isp >> 29;
                let zw = p.isp & (1 << 26) == 0;
                raster(&t.v, w, h, p.clip, off, |x, y, w0, w1, w2| {
                    let i = y * w + x;
                    let z = w0 * t.v[0].z + w1 * t.v[1].z + w2 * t.v[2].z;
                    if !depth_pass(mode, z, f.depth[i]) {
                        return;
                    }
                    let c = shade_px(pvr, s, p, t, &sh, [w0, w1, w2], z);
                    f.color[i] = blend(sh.tsp, c, f.color[i]);
                    if zw {
                        f.depth[i] = z;
                    }
                });
            }
        } else {
            // Auto-sort: gather fragments, then blend far to near.
            let mut frags: Vec<(u32, f32, u32, u32, u32)> = Vec::new();
            for (seq, t) in trans.iter().enumerate() {
                let p = poly_of(lists, t);
                let sh = shader_for(pvr, vram, &mut cache, p, t, false);
                let sh1 = if p.two_volume && !tmask.is_empty() {
                    Some(shader_for(pvr, vram, &mut cache, p, t, true))
                } else {
                    None
                };
                raster(&t.v, w, h, p.clip, off, |x, y, w0, w1, w2| {
                    let i = y * w + x;
                    let z = w0 * t.v[0].z + w1 * t.v[1].z + w2 * t.v[2].z;
                    if z < f.depth[i] {
                        return;
                    }
                    let (c, tsp) = match &sh1 {
                        Some(s1) if tmask[i] => {
                            (shade_px(pvr, s, p, t, s1, [w0, w1, w2], z), s1.tsp)
                        }
                        _ => (shade_px(pvr, s, p, t, &sh, [w0, w1, w2], z), sh.tsp),
                    };
                    frags.push((i as u32, z, seq as u32, c, tsp));
                });
            }
            frags.sort_unstable_by(|a, b| {
                a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.cmp(&b.2))
            });
            for (i, _, _, c, tsp) in frags {
                let d = f.color[i as usize];
                f.color[i as usize] = blend(tsp, c, d);
            }
        }
    }
    f
}

/// The frame-buffer write registers of a render, taken when it starts
/// (the GPU renderer writes the picture back later).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbTarget {
    pub ctrl: u32,
    pub stride: u32,
    pub sof: u32,
    pub x_clip: u32,
    pub y_clip: u32,
    pub half: bool,
}

impl FbTarget {
    pub fn of(pvr: &Pvr) -> FbTarget {
        FbTarget {
            ctrl: pvr.get(FB_W_CTRL),
            stride: (pvr.get(FB_W_LINESTRIDE) & 0x1FF) * 8,
            sof: pvr.get(FB_W_SOF1),
            x_clip: pvr.get(FB_X_CLIP),
            y_clip: pvr.get(FB_Y_CLIP),
            half: pvr.get(SCALER_CTL) & (1 << 16) != 0,
        }
    }
}

/// Store ARGB pixels in VRAM at FB_W_SOF1 in the FB_W_CTRL format,
/// inside the clip window, with the scaler's horizontal halving.
pub fn write_back<V: VramWrite + ?Sized>(
    pvr: &Pvr,
    vram: &mut V,
    color: &[u32],
    w: usize,
    h: usize,
) {
    write_back_to(&FbTarget::of(pvr), vram, color, w, h)
}

/// `write_back` with registers taken earlier.
pub fn write_back_to<V: VramWrite + ?Sized>(
    t: &FbTarget,
    vram: &mut V,
    color: &[u32],
    w: usize,
    h: usize,
) {
    let ctrl = t.ctrl;
    let fmt = ctrl & 7;
    let stride = t.stride;
    let sof = t.sof;
    let xc = t.x_clip;
    let yc = t.y_clip;
    let (cx0, cx1) = ((xc & 0x7FF) as usize, ((xc >> 16) & 0x7FF) as usize);
    let (cy0, cy1) = ((yc & 0x3FF) as usize, ((yc >> 16) & 0x3FF) as usize);
    let half = t.half;
    let kval = (ctrl >> 16) & 0xFF;
    let thresh = (ctrl >> 8) & 0xFF;
    let ow = if half { w / 2 } else { w };
    let bpp = match fmt {
        0..=3 => 2,
        4 => 3,
        _ => 4,
    };
    for y in 0..h {
        if y < cy0 || y > cy1 {
            continue;
        }
        let row = sof.wrapping_add(y as u32 * stride);
        for x in 0..ow {
            if x < cx0 || x > cx1 {
                continue;
            }
            let c = if half {
                let (a, b) = (color[y * w + 2 * x], color[y * w + 2 * x + 1]);
                let mut o = 0;
                for sh in [0, 8, 16, 24] {
                    o |= ((ch(a, sh) + ch(b, sh)) / 2) << sh;
                }
                o
            } else {
                color[y * w + x]
            };
            let (a, r, g, b) = (ch(c, 24), ch(c, 16), ch(c, 8), ch(c, 0));
            let at = row.wrapping_add(x as u32 * bpp);
            let put16 = |vram: &mut V, v: u32| vram.put(area32(at, vram.mask()), &(v as u16).to_le_bytes());
            match fmt {
                0 => put16(
                    vram,
                    ((kval >> 7) << 15) | (r >> 3) << 10 | (g >> 3) << 5 | b >> 3,
                ),
                1 => put16(vram, (r >> 3) << 11 | (g >> 2) << 5 | b >> 3),
                2 => put16(
                    vram,
                    (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | b >> 4,
                ),
                3 => put16(
                    vram,
                    ((a >= thresh) as u32) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | b >> 3,
                ),
                4 => {
                    for (k, v) in [b, g, r].into_iter().enumerate() {
                        vram.put(area32(at + k as u32, vram.mask()), &[v as u8]);
                    }
                }
                5 => vram.put(area32(at, vram.mask()), &(kval << 24 | r << 16 | g << 8 | b).to_le_bytes()),
                _ => vram.put(area32(at, vram.mask()), &c.to_le_bytes()),
            }
        }
    }
}
