// VDP2 on the host GPU: one invocation per output pixel at k x the
// native resolution. The per-line register snapshots (packed by
// vdp2.rs, `LW` words per picture row) and VRAM / colour RAM / the
// decoded palette / the sprite source are the whole input; the stages are
// the software renderer's (saturn/vdp2/layer.rs, compose.rs) one to one:
// screen fetch, sprite decode, priority, colour calculation, colour offset,
// shadow. At k = 1 every coordinate is computed exactly as there.

struct Params {
    w: u32,        // picture width in dots
    h: u32,        // picture rows
    k: u32,        // internal resolution
    spr_src: u32,  // 0 none, 1 native frame buffer, 2 k-res sprite layer
    fb_width: u32, // native: pixels per frame buffer line
    bits8: u32,    // native: 8-bit frame buffer
    fb_bytes: u32, // native: frame buffer size
    pad: u32,
}

@group(0) @binding(0) var<storage, read> P: Params;
@group(0) @binding(1) var<storage, read> vram: array<u32>;
@group(0) @binding(2) var<storage, read> cram: array<u32>;
@group(0) @binding(3) var<storage, read> pal: array<u32>;
@group(0) @binding(4) var<storage, read> lines: array<u32>;
@group(0) @binding(5) var<storage, read> spr: array<u32>;
@group(0) @binding(6) var<storage, read_write> outp: array<u32>;

const LW: u32 = 704u;
const NBG0: u32 = 64u;
const NBGW: u32 = 112u;
const RBG0: u32 = 512u;
const RBGW: u32 = 96u;
const RPW: u32 = 40u;
const PAL_MSB: u32 = 0x1000000u;

const SRC_SPRITE: u32 = 6u;
const SRC_LINE: u32 = 7u;
const SRC_BACK: u32 = 8u;

var<private> LB: u32;      // this row's record
var<private> NB: u32;      // the next row's record (interpolation), or LB
var<private> SUB: i32;     // sub-row 0..k-1
var<private> LCOL: u32;    // RBG0's coefficient line colour (0xFFFF none)
var<private> PV: u32;      // this row's colour RAM version (offset into pal)

fn L(i: u32) -> u32 { return lines[LB + i]; }
fn Li(i: u32) -> i32 { return bitcast<i32>(lines[LB + i]); }
fn Ni(i: u32) -> i32 { return bitcast<i32>(lines[NB + i]); }

fn v8(a: u32) -> u32 {
    let b = a & 0x7FFFFu;
    return (vram[b >> 2u] >> (24u - 8u * (b & 3u))) & 0xFFu;
}
fn v16(a: u32) -> u32 {
    let b = a & 0x7FFFEu;
    return (vram[b >> 2u] >> (16u - 8u * (b & 2u))) & 0xFFFFu;
}
fn v32(a: u32) -> u32 { return (v16(a) << 16u) | v16(a + 2u); }
fn c16(a: u32) -> u32 {
    let b = a & 0xFFEu;
    return (cram[b >> 2u] >> (16u - 8u * (b & 2u))) & 0xFFFFu;
}
fn c32(a: u32) -> u32 { return (c16(a) << 16u) | c16(a + 2u); }
fn sext(v: u32, bits: u32) -> i32 {
    let s = 32u - bits;
    return bitcast<i32>(v << s) >> s;
}
fn rgb15(w: u32) -> u32 {
    return ((w & 0x1Fu) << 19u) | (((w >> 5u) & 0x1Fu) << 11u) | (((w >> 10u) & 0x1Fu) << 3u);
}
fn rgb24(w: u32) -> u32 {
    return ((w & 0xFFu) << 16u) | (w & 0xFF00u) | ((w >> 16u) & 0xFFu);
}
// floor(a / k) for k >= 1
fn fdiv(a: i32, k: i32) -> i32 {
    var q = a / k;
    if (a % k != 0) && (a < 0) { q -= 1; }
    return q;
}

// ---- 64-bit signed arithmetic as (lo, hi) ----

struct I64 { lo: u32, hi: u32, }

fn i64_from(a: i32) -> I64 { return I64(bitcast<u32>(a), select(0u, 0xFFFFFFFFu, a < 0)); }
fn i64_add(a: I64, b: I64) -> I64 {
    let lo = a.lo + b.lo;
    let c = select(0u, 1u, lo < a.lo);
    return I64(lo, a.hi + b.hi + c);
}
fn i64_neg(a: I64) -> I64 { return i64_add(I64(~a.lo, ~a.hi), I64(1u, 0u)); }
fn mulu(a: u32, b: u32) -> I64 {
    let a0 = a & 0xFFFFu; let a1 = a >> 16u;
    let b0 = b & 0xFFFFu; let b1 = b >> 16u;
    let p00 = a0 * b0; let p01 = a0 * b1; let p10 = a1 * b0; let p11 = a1 * b1;
    let mid = (p00 >> 16u) + (p01 & 0xFFFFu) + (p10 & 0xFFFFu);
    let lo = (p00 & 0xFFFFu) | (mid << 16u);
    let hi = p11 + (p01 >> 16u) + (p10 >> 16u) + (mid >> 16u);
    return I64(lo, hi);
}
fn i64_mul(a: i32, b: i32) -> I64 {
    let neg = (a < 0) != (b < 0);
    let r = mulu(u32(abs(a)), u32(abs(b)));
    if neg { return i64_neg(r); }
    return r;
}
// arithmetic shift right by 0 < n < 32
fn i64_asr(a: I64, n: u32) -> I64 {
    return I64((a.lo >> n) | (a.hi << (32u - n)), bitcast<u32>(bitcast<i32>(a.hi) >> n));
}
// the value as i32 when it fits
fn i64_fits(a: I64) -> bool {
    return a.hi == select(0u, 0xFFFFFFFFu, bitcast<i32>(a.lo) < 0);
}

// ---- screen settings ----

struct Px { rgb: u32, prio: u32, flags: u32, }

struct Chars {
    bitmap: bool, depth: u32, char2: bool, pn1: bool, cnsm: bool, supp: u32,
    bmp_pr: bool, bmp_cc: bool, bmp_pal: u32, bmp_w: u32, bmp_h: u32,
}

fn chars_at(o: u32) -> Chars {
    let a = L(o);
    let b = L(o + 1u);
    return Chars((a & 1u) != 0u, (a >> 1u) & 7u, (a & 16u) != 0u, (a & 32u) != 0u, (a & 64u) != 0u,
        (a >> 8u) & 0x3FFu, (a & (1u << 20u)) != 0u, (a & (1u << 21u)) != 0u, (a >> 24u) & 0x7Fu,
        b & 0xFFFFu, b >> 16u);
}

fn char_size(c: Chars) -> u32 { return select(8u, 16u, c.char2); }
fn page_bytes(c: Chars) -> u32 {
    if c.pn1 { return select(0x2000u, 0x800u, c.char2); }
    return select(0x4000u, 0x1000u, c.char2);
}

struct Pn { chr: u32, pal: u32, hf: bool, vf: bool, pr: bool, cc: bool, }

fn decode_pn(c: Chars, raw: u32, one: bool) -> Pn {
    if !one {
        let w0 = raw >> 16u;
        return Pn(raw & 0x7FFFu, w0 & 0x7Fu, (w0 & 0x4000u) != 0u, (w0 & 0x8000u) != 0u,
            (w0 & 0x2000u) != 0u, (w0 & 0x1000u) != 0u);
    }
    let w = raw & 0xFFFFu;
    let s = c.supp;
    let scn = s & 0x1Fu;
    var pl: u32;
    if c.depth == 0u { pl = ((w >> 12u) & 0xFu) | (((s >> 5u) & 7u) << 4u); } else { pl = ((w >> 12u) & 7u) << 4u; }
    var chr: u32;
    var hf = false;
    var vf = false;
    if !c.cnsm {
        if c.char2 { chr = ((scn >> 2u) << 12u) | ((w & 0x3FFu) << 2u) | (scn & 3u); }
        else { chr = (scn << 10u) | (w & 0x3FFu); }
        hf = (w & 0x400u) != 0u;
        vf = (w & 0x800u) != 0u;
    } else {
        if c.char2 { chr = ((scn >> 4u) << 14u) | ((w & 0xFFFu) << 2u) | (scn & 3u); }
        else { chr = ((scn >> 2u) << 12u) | (w & 0xFFFu); }
    }
    return Pn(chr, pl, hf, vf, (s & 0x200u) != 0u, (s & 0x100u) != 0u);
}

fn cell_bytes(d: u32) -> u32 {
    switch d {
        case 0u: { return 32u; }
        case 1u: { return 64u; }
        case 2u, 3u: { return 128u; }
        default: { return 256u; }
    }
}

fn read_dot(depth: u32, a: u32, i: u32) -> u32 {
    switch depth {
        case 0u: {
            let b = v8(a + i / 2u);
            return select(b & 0xFu, b >> 4u, (i & 1u) == 0u);
        }
        case 1u: { return v8(a + i); }
        case 2u, 3u: { return v16(a + i * 2u); }
        default: { return v32(a + i * 4u); }
    }
}

fn char_dot(c: Chars, pn: Pn, cx0: u32, cy0: u32) -> u32 {
    let cs = char_size(c);
    let cx = select(cx0, cs - 1u - cx0, pn.hf);
    let cy = select(cy0, cs - 1u - cy0, pn.vf);
    var cell = 0u;
    if c.char2 { cell = (cy >> 3u) * 2u + (cx >> 3u); }
    let a = pn.chr * 0x20u + cell * cell_bytes(c.depth);
    return read_dot(c.depth, a, (cy & 7u) * 8u + (cx & 7u));
}

// pattern name at map dot (x, y); maps at record offset `mo`
fn pn_at(c: Chars, mo: u32, n: u32, pw: u32, ph: u32, x: u32, y: u32) -> Pn {
    let pws = 9u + select(0u, 1u, pw == 2u);
    let phs = 9u + select(0u, 1u, ph == 2u);
    let nm = n - 1u;
    let plane = ((y >> phs) & nm) * n + ((x >> pws) & nm);
    let lx = x & ((1u << pws) - 1u);
    let ly = y & ((1u << phs) - 1u);
    let page = (ly >> 9u) * pw + (lx >> 9u);
    let css = 3u + select(0u, 1u, c.char2);
    let entry = (((ly & 511u) >> css) << (9u - css)) + ((lx & 511u) >> css);
    let a = L(mo + plane) + page * page_bytes(c) + (entry << select(2u, 1u, c.pn1));
    var raw: u32;
    if c.pn1 { raw = v16(a); } else { raw = v32(a); }
    return decode_pn(c, raw, c.pn1);
}

fn bmp_dot(c: Chars, base: u32, x: u32, y: u32) -> u32 {
    let i = (y & (c.bmp_h - 1u)) * c.bmp_w + (x & (c.bmp_w - 1u));
    return read_dot(c.depth, base, i);
}

// attribute words a0 / a1 (see vdp2.rs `pack_attr`)
fn colorize(dot: u32, pl: u32, pr: bool, cc: bool, c: Chars, a0: u32, a1: u32) -> Px {
    let tcode = (a0 & (1u << 21u)) != 0u;
    var rgb: u32;
    var msb: bool;
    var rgbfmt = false;
    var code = 0u;
    if c.depth <= 2u {
        var idx: u32;
        if c.depth == 0u { code = dot & 0xFu; idx = (pl << 4u) | code; }
        else if c.depth == 1u { code = dot & 0xFFu; idx = ((pl & 0x70u) << 4u) | code; }
        else { code = dot & 0x7FFu; idx = code; }
        if code == 0u && tcode { return Px(0u, 0u, 0u); }
        idx = (idx + ((a1 & 7u) << 8u)) & 0x7FFu;
        let e = pal[PV + idx];
        rgb = e & 0xFFFFFFu;
        msb = (e & PAL_MSB) != 0u;
    } else if c.depth == 3u {
        if (dot & 0x8000u) == 0u && tcode { return Px(0u, 0u, 0u); }
        rgb = rgb15(dot);
        msb = true;
        rgbfmt = true;
    } else {
        if (dot & 0x80000000u) == 0u && tcode { return Px(0u, 0u, 0u); }
        rgb = rgb24(dot);
        msb = true;
        rgbfmt = true;
    }
    let sfcode = (a0 >> 8u) & 0xFFu;
    let sf = !rgbfmt && ((sfcode >> ((code & 0xFu) >> 1u)) & 1u) != 0u;
    let rp = a0 & 7u;
    let sprm = (a0 >> 3u) & 3u;
    var prio = rp;
    if sprm == 1u { prio = (rp & 6u) | select(0u, 1u, pr); }
    else if sprm == 2u && !rgbfmt { prio = (rp & 6u) | select(0u, 1u, pr && sf); }
    if prio == 0u { return Px(0u, 0u, 0u); }
    let sccm = (a0 >> 5u) & 3u;
    var ccon = (a0 & (1u << 16u)) != 0u;
    if sccm == 1u { ccon = ccon && cc; }
    else if sccm == 2u { ccon = ccon && cc && sf; }
    else if sccm == 3u { ccon = ccon && (rgbfmt || msb); }
    return Px(rgb, prio, select(0u, 1u, ccon) | select(0u, 2u, rgbfmt));
}

fn mosaic_src(h: u32, mz: u32) -> u32 {
    if mz <= 1u { return h; }
    return h - h % mz;
}

// ---- normal scroll screens ----

fn nbg(i: u32, X: u32) -> Px {
    let o = NBG0 + i * NBGW;
    if L(o) == 0u { return Px(0u, 0u, 0u); }
    let a0 = L(o + 1u);
    let a1 = L(o + 2u);
    let c = chars_at(o + 3u);
    let k = P.k;
    let mz = (a1 >> 8u) & 0xFFu;
    let h = X / k;
    let hm = mosaic_src(h, mz);
    let x0 = Li(o + 12u);
    let dx = Li(o + 13u);
    var xc: i32;
    if mz > 1u || k == 1u { xc = x0 + dx * i32(hm); } else { xc = x0 + fdiv(dx * i32(X), i32(k)); }
    var yy = Li(o + 14u);
    // Vertical line scroll selects an independent source row for each line.
    if k > 1u && mz <= 1u && (L(o + 15u) & 2u) == 0u {
        // finer rows: toward the next row's coordinate when it continues
        let d = Ni(o + 14u) - yy;
        if d > 0 && d < 0x800 { yy += fdiv(d * SUB, i32(k)); }
    }
    if (L(o + 15u) & 1u) != 0u { yy += Li(o + 16u + (hm + (u32(x0 >> 8u) & 7u)) / 8u); }
    let x = u32(xc >> 8u);
    let y = u32(yy >> 8u);
    if c.bitmap {
        let dot = bmp_dot(c, L(o + 11u), x, y);
        return colorize(dot, c.bmp_pal, c.bmp_pr, c.bmp_cc, c, a0, a1);
    }
    let pw = L(o + 5u);
    let ph = L(o + 6u);
    let fx = x & (2u * pw * 512u - 1u);
    let fy = y & (2u * ph * 512u - 1u);
    let pn = pn_at(c, o + 7u, 2u, pw, ph, fx, fy);
    let cs = char_size(c);
    let dot = char_dot(c, pn, fx & (cs - 1u), fy & (cs - 1u));
    return colorize(dot, pn.pal, pn.pr, pn.cc, c, a0, a1);
}

// ---- rotation screens ----

struct Coef { v: i32, msb: bool, lc: u32, }

fn coef(p: u32, h: i32) -> Coef {
    let ka = Li(p + 8u) + Li(p + 9u) * h;
    let ki = bitcast<u32>(ka >> 10u);
    let f = L(p + 10u);
    let word1 = (f & 2u) != 0u;
    let mode = (f >> 2u) & 3u;
    let incram = (f & 32u) != 0u;
    let base = L(p + 11u);
    var raw: u32;
    if word1 {
        if incram { raw = c16(0x800u + ((ki * 2u) & 0x7FEu)); } else { raw = v16(base + ki * 2u); }
        var v = sext(raw & 0x7FFFu, 15u);
        v = select(v << 6u, v << 8u, mode == 3u);
        return Coef(v, (raw & 0x8000u) != 0u, 0u);
    }
    if incram { raw = c32(0x800u + ((ki * 4u) & 0x7FCu)); } else { raw = v32(base + ki * 4u); }
    var v = sext(raw & 0xFFFFFFu, 24u);
    if mode == 3u { v = v << 2u; }
    return Coef(v, (raw & 0x80000000u) != 0u, (raw >> 24u) & 0x7Fu);
}

// one rotation parameter's value, interpolated toward the next row
fn rp(p: u32, i: u32) -> i32 {
    let a = Li(p + i);
    if P.k > 1u && NB != LB {
        let d = Ni(p + i) - a;
        if abs(d) < 0x10000 { return a + fdiv(d * SUB, i32(P.k)); }
    }
    return a;
}

struct Coord { x: i32, y: i32, inr: bool, }

// map coordinate (integer dots) of fine dot X (h at k = 1)
fn rot_xy(p: u32, h: i32, X: i32, has_k: bool, kv: i32) -> Coord {
    var kx = Li(p + 6u);
    var ky = Li(p + 7u);
    var xp = rp(p, 4u);
    let yp = rp(p, 5u);
    if has_k {
        let mode = (L(p + 10u) >> 2u) & 3u;
        if mode == 0u { kx = kv; ky = kv; }
        else if mode == 1u { kx = kv; }
        else if mode == 2u { ky = kv; }
        else { xp = kv; }
    }
    let k = i32(P.k);
    var sx: i32;
    var sy: i32;
    if k == 1 {
        sx = rp(p, 0u) + Li(p + 2u) * h;
        sy = rp(p, 1u) + Li(p + 3u) * h;
    } else {
        sx = rp(p, 0u) + fdiv(Li(p + 2u) * X, k);
        sy = rp(p, 1u) + fdiv(Li(p + 3u) * X, k);
    }
    let px = i64_asr(i64_add(i64_asr(i64_mul(kx, sx), 16u), i64_from(xp)), 10u);
    let py = i64_asr(i64_add(i64_asr(i64_mul(ky, sy), 16u), i64_from(yp)), 10u);
    return Coord(bitcast<i32>(px.lo), bitcast<i32>(py.lo), i64_fits(px) && i64_fits(py));
}

struct Dot { ok: bool, dot: u32, pal: u32, pr: bool, cc: bool, }

fn rot_sample(c: Chars, p: u32, xy: Coord) -> Dot {
    var aw: i32;
    var ah: i32;
    if c.bitmap { aw = i32(c.bmp_w); ah = i32(c.bmp_h); }
    else { aw = i32(4u * L(p + 12u) * 512u); ah = i32(4u * L(p + 13u) * 512u); }
    let x = xy.x;
    let y = xy.y;
    let inside = xy.inr && x >= 0 && y >= 0 && x < aw && y < ah;
    let over = L(p + 14u);
    if over == 1u && !inside && !c.bitmap {
        let pn = decode_pn(c, L(p + 15u), true);
        let cs = char_size(c);
        let d = char_dot(c, pn, bitcast<u32>(x) & (cs - 1u), bitcast<u32>(y) & (cs - 1u));
        return Dot(true, d, pn.pal, pn.pr, pn.cc);
    }
    if over == 2u && !inside { return Dot(false, 0u, 0u, false, false); }
    if over == 3u && !(xy.inr && x >= 0 && y >= 0 && x < 512 && y < 512) {
        return Dot(false, 0u, 0u, false, false);
    }
    // areas are powers of two: the low bits wrap
    let ux = bitcast<u32>(x) & u32(aw - 1);
    let uy = bitcast<u32>(y) & u32(ah - 1);
    if c.bitmap {
        return Dot(true, bmp_dot(c, L(p + 16u), ux, uy), c.bmp_pal, c.bmp_pr, c.bmp_cc);
    }
    let pn = pn_at(c, p + 17u, 4u, L(p + 12u), L(p + 13u), ux, uy);
    let cs = char_size(c);
    return Dot(true, char_dot(c, pn, ux & (cs - 1u), uy & (cs - 1u)), pn.pal, pn.pr, pn.cc);
}

fn rbg(j: u32, X: u32) -> Px {
    let o = RBG0 + j * RBGW;
    if L(o) == 0u { return Px(0u, 0u, 0u); }
    let a0 = L(o + 1u);
    let a1 = L(o + 2u);
    let c = chars_at(o + 3u);
    let mode = L(o + 5u);
    let mz = (a1 >> 8u) & 0xFFu;
    let h0 = X / P.k;
    let hm = mosaic_src(h0, mz);
    let hi = i32(hm);
    var Xf = i32(X);
    if mz > 1u { Xf = hi * i32(P.k); }
    let pa = o + 8u;
    var use_b = false;
    if mode == 1u { use_b = true; }
    else if mode == 2u {
        use_b = (L(pa + 10u) & 1u) != 0u && coef(pa, hi).msb;
    } else if mode == 3u {
        use_b = window_area((L(30u) & 0xFFu), h0, false);
    }
    let p = select(pa, pa + RPW, use_b);
    var has_k = false;
    var kv = 0;
    var lc = 0xFFFFu;
    if (L(p + 10u) & 1u) != 0u {
        let hk = select(hi, 0, mode == 2u && use_b);
        let cf = coef(p, hk);
        if cf.msb {
            if j == 0u { LCOL = 0xFFFFu; }
            return Px(0u, 0u, 0u);
        }
        has_k = true;
        kv = cf.v;
        if (L(p + 10u) & 16u) != 0u { lc = (L(10u) & 0x780u) | cf.lc; }
    }
    if j == 0u { LCOL = lc; }
    let xy = rot_xy(p, hi, Xf, has_k, kv);
    let d = rot_sample(c, p, xy);
    if !d.ok { return Px(0u, 0u, 0u); }
    return colorize(d.dot, d.pal, d.pr, d.cc, c, a0, a1);
}

fn layer(l: u32, X: u32) -> Px {
    if l < 4u { return nbg(l, X); }
    return rbg(l - 4u, X);
}

// ---- windows ----

fn window_area(ctl: u32, x: u32, swbit: bool) -> bool {
    let and_ = (ctl & 0x80u) != 0u;
    var any = false;
    var acc = and_;
    for (var i = 0u; i < 2u; i++) {
        let sh = 2u * i;
        if (ctl & (2u << sh)) != 0u {
            let b = 17u + 3u * i;
            let inside = L(b) != 0u && x >= L(b + 1u) && x <= L(b + 2u);
            let v = inside != ((ctl & (1u << sh)) != 0u);
            any = true;
            if and_ { acc = acc && v; } else { acc = acc || v; }
        }
    }
    if (ctl & 0x20u) != 0u && L(23u) != 0u {
        let v = swbit != ((ctl & 0x10u) != 0u);
        any = true;
        if and_ { acc = acc && v; } else { acc = acc || v; }
    }
    if !any { return and_; }
    return acc;
}

fn win_ctl(slot: u32) -> u32 {
    let w = L(24u + slot);
    return w;
}

// ---- sprites ----

struct Spx { rgb: u32, prio: u32, ratio: u32, flags: u32, }

const S_CC: u32 = 1u;
const S_RGB: u32 = 2u;
const S_WIN: u32 = 4u;
const S_SELF: u32 = 8u;
const S_SHADOW: u32 = 16u;

// (prio shift, prio bits, ratio shift, ratio bits, dot bits, shadow bit)
fn spr_layout(t: u32) -> array<u32, 6> {
    switch t {
        case 0u: { return array<u32, 6>(14u, 2u, 11u, 3u, 11u, 0u); }
        case 1u: { return array<u32, 6>(13u, 3u, 11u, 2u, 11u, 0u); }
        case 2u: { return array<u32, 6>(14u, 1u, 11u, 3u, 11u, 1u); }
        case 3u: { return array<u32, 6>(13u, 2u, 11u, 2u, 11u, 1u); }
        case 4u: { return array<u32, 6>(13u, 2u, 10u, 3u, 10u, 1u); }
        case 5u: { return array<u32, 6>(12u, 3u, 11u, 1u, 11u, 1u); }
        case 6u: { return array<u32, 6>(12u, 3u, 10u, 2u, 10u, 1u); }
        case 7u: { return array<u32, 6>(12u, 3u, 9u, 3u, 9u, 1u); }
        case 8u: { return array<u32, 6>(7u, 1u, 0u, 0u, 7u, 0u); }
        case 9u: { return array<u32, 6>(7u, 1u, 6u, 1u, 6u, 0u); }
        case 10u: { return array<u32, 6>(6u, 2u, 0u, 0u, 6u, 0u); }
        case 11u: { return array<u32, 6>(0u, 0u, 6u, 2u, 6u, 0u); }
        case 12u: { return array<u32, 6>(7u, 1u, 0u, 0u, 8u, 0u); }
        case 13u: { return array<u32, 6>(7u, 1u, 6u, 1u, 8u, 0u); }
        case 14u: { return array<u32, 6>(6u, 2u, 0u, 0u, 8u, 0u); }
        default: { return array<u32, 6>(0u, 0u, 6u, 2u, 8u, 0u); }
    }
}

fn field(d: u32, s: u32, b: u32) -> u32 {
    if b == 0u { return 0u; }
    return (d >> s) & ((1u << b) - 1u);
}

fn cc_ok(prio: u32, msb: bool) -> bool {
    let f = L(33u);
    if (f & 4u) == 0u { return false; }
    let cond = L(34u);
    let num = L(35u);
    if cond == 0u { return prio <= num; }
    if cond == 1u { return prio == num; }
    if cond == 2u { return prio >= num; }
    return msb;
}

fn decode_sprite(d: u32) -> Spx {
    let t = L(32u);
    let f = L(33u);
    let clmd = (f & 1u) != 0u;
    if t < 8u && clmd && (d & 0x8000u) != 0u {
        let prio = L(36u);
        return Spx(rgb15(d), prio, L(44u), S_RGB | select(0u, S_CC, cc_ok(prio, true)));
    }
    let ly = spr_layout(t);
    let pr = field(d, ly[0], ly[1]);
    let rr = field(d, ly[2], ly[3]);
    let dcb = ly[4];
    let dc = d & ((1u << dcb) - 1u);
    var flags = 0u;
    var msb = false;
    if ly[5] != 0u {
        msb = (d & 0x8000u) != 0u;
        if clmd { msb = false; }
        else if (f & 2u) != 0u {
            if msb { flags |= S_WIN; }
            msb = false;
        }
    }
    let normal_shadow = dc == (1u << dcb) - 2u;
    if msb && !normal_shadow {
        if (d & 0x7FFFu) == 0u {
            if (f & 64u) == 0u { return Spx(0u, 0u, 0u, flags); }
            return Spx(0u, L(36u), 0u, flags | S_SHADOW);
        }
        flags |= S_SELF;
    }
    if dc == 0u { return Spx(0u, 0u, 0u, flags & S_WIN); }
    let prio = L(36u + pr);
    if normal_shadow { return Spx(0u, prio, 0u, (flags & S_WIN) | S_SHADOW); }
    let idx = (dc + (L(52u) << 8u)) & 0x7FFu;
    let e = pal[PV + idx];
    return Spx(e & 0xFFFFFFu, prio, L(44u + rr), flags | select(0u, S_CC, cc_ok(prio, (e & PAL_MSB) != 0u)));
}

fn fb_byte(a: u32) -> u32 { return (spr[a >> 2u] >> (24u - 8u * (a & 3u))) & 0xFFu; }

// The sprite source's value at native frame buffer dot (x, y) and k-res
// dot (fx, fy): native buffer bytes, or the k-res layer (one u32 per
// k-pixel = the word, or the byte in 8-bit frame buffers).
fn sprite(X: u32, Y: u32) -> Spx {
    if P.spr_src == 0u { return Spx(0u, 0u, 0u, 0u); }
    let t = L(32u);
    let bits8 = P.bits8 != 0u;
    let row_bytes = P.fb_width * select(2u, 1u, bits8);
    if row_bytes == 0u { return Spx(0u, 0u, 0u, 0u); }
    let rows = P.fb_bytes / row_bytes;
    let byte_px = t >= 8u;
    let cols = select(row_bytes / 2u, row_bytes, byte_px);
    let k = P.k;
    let h = X / k;
    var x: i32;
    var y: i32;
    var fx: i32;
    var fy: i32;
    if (L(33u) & 128u) != 0u {
        let ki = i32(k);
        var ax: i32;
        var ay: i32;
        if ki == 1 {
            ax = Li(53u) + Li(55u) * i32(h);
            ay = Li(54u) + Li(56u) * i32(h);
        } else {
            ax = Li(53u) + fdiv(Li(55u) * i32(X), ki);
            ay = Li(54u) + fdiv(Li(56u) * i32(X), ki);
        }
        x = ax >> 10u;
        y = ay >> 10u;
        fx = (ax * ki) >> 10u;
        fy = (ay * ki) >> 10u;
    } else {
        let half = (L(33u) & 256u) != 0u && !bits8;
        x = i32(select(h, h >> 1u, half));
        y = i32(L(1u));
        fx = i32(select(X, X >> 1u, half));
        fy = y * i32(k) + SUB;
    }
    if x < 0 || y < 0 || u32(x) >= cols || u32(y) >= rows { return Spx(0u, 0u, 0u, 0u); }
    var d: u32;
    if P.spr_src == 2u {
        // k-res layer: fb_width pixels of u32 per k row.
        let kw = P.fb_width * k;
        var v: u32;
        if byte_px && !bits8 {
            // byte reads of a 16-bit buffer: the byte's word
            v = spr[u32(fy) * kw + u32(fx) / 2u];
            d = select(v & 0xFFu, v >> 8u, (u32(x) & 1u) == 0u) & 0xFFu;
        } else {
            v = spr[u32(fy) * kw + u32(fx)];
            d = select(v & 0xFFFFu, v & 0xFFu, byte_px);
        }
    } else if byte_px {
        d = fb_byte(u32(y) * row_bytes + u32(x));
    } else {
        let a = u32(y) * row_bytes + u32(x) * 2u;
        d = (fb_byte(a) << 8u) | fb_byte(a + 1u);
    }
    return decode_sprite(d);
}

// ---- compositing ----

struct Img { rgb: u32, src: u32, prio: u32, cc: bool, rgbfmt: bool, ratio: u32, }

fn rank(src: u32) -> u32 {
    switch src {
        case 6u: { return 0u; }
        case 4u: { return 1u; }
        case 0u, 5u: { return 2u; }
        case 1u: { return 3u; }
        case 2u: { return 4u; }
        case 3u: { return 5u; }
        default: { return 6u; }
    }
}

fn win_slot(src: u32) -> u32 {
    if src <= 4u { return src; }
    if src == 5u { return 0u; }
    return 5u;
}

// (colour offset on, offset B, shadow on, line colour insertion) bits 0-3
fn attr_bits(src: u32) -> u32 {
    if src <= 3u {
        let a = L(NBG0 + src * NBGW + 1u);
        return ((a >> 17u) & 1u) | (((a >> 18u) & 1u) << 1u) | (((a >> 19u) & 1u) << 2u) | (((a >> 20u) & 1u) << 3u);
    }
    if src <= 5u {
        let a = L(RBG0 + (src - 4u) * RBGW + 1u);
        return ((a >> 17u) & 1u) | (((a >> 18u) & 1u) << 1u) | (((a >> 19u) & 1u) << 2u) | (((a >> 20u) & 1u) << 3u);
    }
    if src == SRC_SPRITE {
        let f = L(33u);
        return ((f >> 3u) & 1u) | (((f >> 4u) & 1u) << 1u) | (((f >> 5u) & 1u) << 3u);
    }
    let f = L(5u);
    return ((f >> 5u) & 1u) | (((f >> 6u) & 1u) << 1u) | (((f >> 7u) & 1u) << 2u);
}

fn ratio_of(src: u32) -> u32 {
    if src <= 3u { return L(NBG0 + src * NBGW + 1u) >> 24u; }
    if src <= 5u { return L(RBG0 + (src - 4u) * RBGW + 1u) >> 24u; }
    if src == SRC_LINE { return L(7u); }
    return L(8u);
}

fn chan(c: u32, s: u32) -> i32 { return i32((c >> s) & 0xFFu); }
fn pack(r: i32, g: i32, b: i32) -> u32 {
    return (u32(clamp(r, 0, 255)) << 16u) | (u32(clamp(g, 0, 255)) << 8u) | u32(clamp(b, 0, 255));
}
fn avg(a: u32, b: u32) -> u32 {
    return ((a >> 1u) & 0x7F7F7Fu) + ((b >> 1u) & 0x7F7F7Fu) + (a & b & 0x010101u);
}
fn blend(top: u32, sec: u32, r: u32) -> u32 {
    let wt = 31 - i32(min(r, 31u));
    let ws = 32 - wt;
    return pack((chan(top, 16u) * wt + chan(sec, 16u) * ws) >> 5u,
        (chan(top, 8u) * wt + chan(sec, 8u) * ws) >> 5u,
        (chan(top, 0u) * wt + chan(sec, 0u) * ws) >> 5u);
}

fn layer_rgb(src: u32, X: u32, Y: u32) -> u32 {
    if src == SRC_SPRITE { return sprite(X, Y).rgb; }
    return layer(src, X).rgb;
}

@compute @workgroup_size(8, 8)
fn main(@builtin(global_invocation_id) g: vec3<u32>) {
    let k = P.k;
    let W = P.w * k;
    if g.x >= W || g.y >= P.h * k { return; }
    let row = g.y / k;
    LB = row * LW;
    NB = LB;
    if row + 1u < P.h && lines[LB + LW + 3u] == 0u { NB = LB + LW; }
    SUB = i32(g.y % k);
    PV = lines[LB + 57u] * 2048u;
    LCOL = 0xFFFFu;
    let X = g.x;
    let o = g.y * W + g.x;
    let lw = L(0u);
    if L(3u) != 0u || X / k >= lw {
        outp[o] = 0u;
        return;
    }
    let x = X / k;
    let sp = sprite(X, g.y);
    let sw = (sp.flags & S_WIN) != 0u;
    var px: array<Px, 6>;
    var on: array<bool, 6>;
    for (var l = 0u; l < 6u; l++) {
        var lo: u32;
        if l < 4u { lo = L(NBG0 + l * NBGW); } else { lo = L(RBG0 + (l - 4u) * RBGW); }
        on[l] = lo != 0u;
        if on[l] { px[l] = layer(l, X); } else { px[l] = Px(0u, 0u, 0u); }
    }
    let lcol = LCOL;
    // the four front-most screens
    var bk = array<u32, 4>(0u, 0u, 0u, 0u);
    var bs = array<u32, 4>(SRC_BACK, SRC_BACK, SRC_BACK, SRC_BACK);
    var n = 0u;
    for (var c = 0u; c < 7u; c++) {
        var src: u32;
        var prio: u32;
        var ok: bool;
        if c == 0u {
            src = SRC_SPRITE;
            prio = sp.prio;
            ok = sp.prio != 0u && (sp.flags & S_SHADOW) == 0u;
        } else {
            src = c - 1u;
            prio = px[src].prio;
            ok = on[src] && prio != 0u;
        }
        if !ok { continue; }
        let ctl = win_ctl(win_slot(src));
        if ctl != 0u && window_area(ctl, x, sw) { continue; }
        let key = (prio << 3u) | (7u - rank(src));
        var i = min(n, 4u);
        while i > 0u && bk[i - 1u] < key {
            if i < 4u { bk[i] = bk[i - 1u]; bs[i] = bs[i - 1u]; }
            i -= 1u;
        }
        if i < 4u { bk[i] = key; bs[i] = src; }
        n += 1u;
    }
    let back = Img(L(9u), SRC_BACK, 0u, false, true, L(8u));
    var imgs = array<Img, 4>(back, back, back, back);
    for (var i = 0u; i < min(n, 4u); i++) {
        let src = bs[i];
        if src == SRC_SPRITE {
            imgs[i] = Img(sp.rgb, src, sp.prio, (sp.flags & S_CC) != 0u, (sp.flags & S_RGB) != 0u, sp.ratio);
        } else {
            let p = px[src];
            imgs[i] = Img(p.rgb, src, p.prio, (p.flags & 1u) != 0u, (p.flags & 2u) != 0u, ratio_of(src));
        }
    }
    let top = imgs[0];
    let flags = L(5u);
    let mode = L(4u);
    if n > 0u && (attr_bits(top.src) & 8u) != 0u {
        var addr = L(10u);
        if top.src == 4u && lcol != 0xFFFFu { addr = lcol; }
        let rgb = pal[PV + (addr & 0x7FFu)] & 0xFFFFFFu;
        imgs[3] = imgs[2];
        imgs[2] = imgs[1];
        imgs[1] = Img(rgb, SRC_LINE, 0u, (flags & 16u) != 0u, false, L(7u));
    }
    let sec = imgs[1];
    let third = imgs[2];
    let fourth = imgs[3];
    var out = top.rgb;
    let ccw = win_ctl(7u);
    let rgb_only = (flags & 256u) != 0u && !sec.rgbfmt;
    if top.cc && top.src != SRC_BACK && !rgb_only && !(ccw != 0u && window_area(ccw, x, sw)) {
        var sc = sec.rgb;
        var grad = 99u;
        if (flags & 8u) != 0u {
            switch L(6u) {
                case 0u: { grad = SRC_SPRITE; }
                case 1u: { grad = 4u; }
                case 2u: { grad = select(0u, 5u, on[5]); }
                case 4u: { grad = 1u; }
                case 5u: { grad = 2u; }
                case 6u: { grad = 3u; }
                default: {}
            }
        }
        if grad != 99u && (top.src == grad || sec.src == grad) {
            let x1 = select(X - k, X % k, X < k);
            let x2 = select(X - 2u * k, X % k, X < 2u * k);
            let c0 = layer_rgb(grad, x2, g.y);
            let c1 = layer_rgb(grad, x1, g.y);
            let c2 = layer_rgb(grad, X, g.y);
            sc = pack((chan(c0, 16u) + chan(c1, 16u) + 2 * chan(c2, 16u)) >> 2u,
                (chan(c0, 8u) + chan(c1, 8u) + 2 * chan(c2, 8u)) >> 2u,
                (chan(c0, 0u) + chan(c1, 0u) + 2 * chan(c2, 0u)) >> 2u);
            // the blur reads RBG0 again: keep this dot's line colour
            LCOL = lcol;
        } else if (flags & 4u) != 0u {
            if sec.src == SRC_LINE {
                if (flags & 16u) != 0u && (mode == 0u || third.rgbfmt) {
                    var t = third.rgb;
                    if third.cc && third.src != SRC_BACK && (mode == 0u || fourth.rgbfmt) {
                        t = avg(third.rgb, fourth.rgb);
                    }
                    sc = avg(sec.rgb, t);
                }
            } else if sec.cc && sec.src != SRC_BACK && (mode == 0u || (sec.rgbfmt && third.rgbfmt)) {
                sc = avg(sec.rgb, third.rgb);
            }
        }
        if (flags & 1u) != 0u {
            out = pack(chan(top.rgb, 16u) + chan(sc, 16u), chan(top.rgb, 8u) + chan(sc, 8u),
                chan(top.rgb, 0u) + chan(sc, 0u));
        } else {
            var r = top.ratio;
            if (flags & 2u) != 0u {
                if sec.src == SRC_SPRITE { r = sec.ratio; } else { r = ratio_of(sec.src); }
            }
            out = blend(top.rgb, sc, r);
        }
    }
    let ab = attr_bits(top.src);
    if (ab & 1u) != 0u {
        let ob = select(11u, 14u, (ab & 2u) != 0u);
        out = pack(chan(out, 16u) + Li(ob), chan(out, 8u) + Li(ob + 1u), chan(out, 0u) + Li(ob + 2u));
    }
    var halve = top.src == SRC_SPRITE && (sp.flags & S_SELF) != 0u;
    if (sp.flags & S_SHADOW) != 0u && sp.prio != 0u && sp.prio >= top.prio && (ab & 4u) != 0u {
        let sctl = win_ctl(5u);
        if sctl == 0u || !window_area(sctl, x, sw) { halve = true; }
    }
    if halve { out = (out >> 1u) & 0x7F7F7Fu; }
    outp[o] = out;
}
