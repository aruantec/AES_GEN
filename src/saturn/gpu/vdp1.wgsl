// The VDP1 rasterizer on the GPU, at k x resolution.
//
// The rules are the software rasterizer's (saturn/vdp1/raster.rs), with
// every coordinate already scaled by k on the CPU (corners, clip
// rectangles). One invocation walks one LINE of one primitive (a quad
// has n + 1 of them, a polyline 4, a line 1) exactly as the software
// walks it: pre-clipping and its reversed walk, texture columns,
// end codes, high-speed shrink, anti-aliasing pixels, Gouraud.
//
// Order. Each plot has a key = primitive << 15 | line: within one line a
// pixel is plotted at most once, so a key names one plot, and keys grow
// in drawing order. Plots whose result does not depend on what is under
// them (replace, half-luminance, Gouraud: "opaque") and those that do
// (shadow, half-transparency, Gouraud + half-transparency, MSB ON:
// "blending") are handled in three passes:
//   mark:    every opaque plot raises its pixel's key to its own;
//   emit:    the opaque plot holding the pixel's key stores its value;
//            every blending plot after it is pushed on the pixel's list;
//   resolve: per pixel, start from that value (or the buffer as the draw
//            found it), sort the list by key and apply it in order.
// That is the software's sequence of writes at every pixel, so at k = 1
// the result is the native buffer word for word. Lists up to MAX_LIST are sorted in
// registers, longer ones applied by repeated minimum search; only a full
// node pool takes the native pixel instead (counted in nodes[1]).

struct Params {
    k: u32,
    width: u32,      // native pixels per row
    height: u32,     // native rows
    flags: u32,      // 1 bits8, 2 die, 4 dil, 8 eos, 16 smooth RGB
    nprims: u32,
    nlines: u32,
    node_cap: u32,
    line_stride: u32, // invocations per dispatch row (lines)
    pix_stride: u32,  // invocations per dispatch row (pixels)
    _p0: u32,
    _p1: u32,
    _p2: u32,
}

@group(0) @binding(0) var<uniform> P: Params;
// 32 words per primitive (see vdp1.rs `PRIM_WORDS`).
@group(0) @binding(1) var<storage, read> prims: array<u32>;
// VRAM bytes, little-endian packed.
@group(0) @binding(2) var<storage, read> vram: array<u32>;
// The buffer as the draw found it (words 0..65535), then the native
// result (65536..131071), bytes packed little-endian.
@group(0) @binding(3) var<storage, read> fbs: array<u32>;
// Per output pixel: [key + 1, list head + 1, opaque value].
@group(0) @binding(4) var<storage, read_write> pix: array<atomic<u32>>;
// [0] nodes used, [1] pixels taken from the native buffer; node i at
// 4 + 3 i: key, value (colour | mode << 16), next + 1.
@group(0) @binding(5) var<storage, read_write> nodes: array<atomic<u32>>;
@group(0) @binding(6) var<storage, read_write> outp: array<u32>;

const PW: u32 = 32u;
const MAX_LIST: u32 = 24u;
const OVF: u32 = 0xFFFFFFFFu;

// ---- helpers ----

fn floordiv(a: i32, b: i32) -> i32 {
    var q = a / b;
    if (a % b != 0 && a < 0) {
        q = q - 1;
    }
    return q;
}

fn lerp(a: i32, b: i32, i: i32, n: i32) -> i32 {
    if (n == 0) {
        return a;
    }
    return a + floordiv(2 * (b - a) * i + n, 2 * n);
}

fn lerp2(a: vec2<i32>, b: vec2<i32>, i: i32, n: i32) -> vec2<i32> {
    return vec2<i32>(lerp(a.x, b.x, i, n), lerp(a.y, b.y, i, n));
}

fn lerp3(a: vec3<i32>, b: vec3<i32>, i: i32, n: i32) -> vec3<i32> {
    return vec3<i32>(lerp(a.x, b.x, i, n), lerp(a.y, b.y, i, n), lerp(a.z, b.z, i, n));
}

fn steps(a: vec2<i32>, b: vec2<i32>) -> i32 {
    return max(abs(b.x - a.x), abs(b.y - a.y));
}

fn vbyte(a: u32) -> u32 {
    let b = a & 0x7FFFFu;
    return (vram[b >> 2u] >> ((b & 3u) * 8u)) & 0xFFu;
}

fn vword(a: u32) -> u32 {
    return (vbyte(a) << 8u) | vbyte(a + 1u);
}

fn fbyte(word0: u32, o: u32) -> u32 {
    return (fbs[word0 + (o >> 2u)] >> ((o & 3u) * 8u)) & 0xFFu;
}

fn half(c: u32) -> u32 {
    return ((c >> 1u) & 0x3DEFu) | (c & 0x8000u);
}

fn average(s: u32, d: u32) -> u32 {
    return (((s >> 1u) & 0x3DEFu) + ((d >> 1u) & 0x3DEFu) + (s & d & 0x0421u)) | (s & 0x8000u);
}

fn channels(c: u32) -> vec3<i32> {
    return vec3<i32>(i32(c & 31u), i32((c >> 5u) & 31u), i32((c >> 10u) & 31u));
}

fn gouraud(c: u32, g: vec3<i32>) -> u32 {
    let r = u32(clamp(i32(c & 31u) + g.x - 16, 0, 31));
    let gg = u32(clamp(i32((c >> 5u) & 31u) + g.y - 16, 0, 31));
    let b = u32(clamp(i32((c >> 10u) & 31u) + g.z - 16, 0, 31));
    return r | (gg << 5u) | (b << 10u) | (c & 0x8000u);
}

// ---- one primitive ----

struct Prim {
    base: u32,
    shape: u32,
    flip_h: bool,
    flip_v: bool,
    pmod: u32,
    color: u32,
    tex_addr: u32,
    tw: i32,
    th: i32,
    mode: u32,
    sysx: i32,
    sysy: i32,
    ux0: i32,
    uy0: i32,
    ux1: i32,
    uy1: i32,
    // derived
    calc: u32,
    gour: bool,
    mon: bool,
    blend: bool,
    ends: bool,
}

fn load_prim(p: u32) -> Prim {
    let b = p * PW;
    var r: Prim;
    r.base = b;
    let w0 = prims[b];
    r.shape = w0 & 15u;
    r.flip_h = (w0 & 16u) != 0u;
    r.flip_v = (w0 & 32u) != 0u;
    r.pmod = prims[b + 1u];
    r.color = prims[b + 2u];
    r.tex_addr = prims[b + 3u];
    r.tw = i32(prims[b + 4u]);
    r.th = i32(prims[b + 5u]);
    r.mode = (r.pmod >> 3u) & 7u;
    r.sysx = bitcast<i32>(prims[b + 24u]);
    r.sysy = bitcast<i32>(prims[b + 25u]);
    r.ux0 = bitcast<i32>(prims[b + 26u]);
    r.uy0 = bitcast<i32>(prims[b + 27u]);
    r.ux1 = bitcast<i32>(prims[b + 28u]);
    r.uy1 = bitcast<i32>(prims[b + 29u]);
    let bits8 = (P.flags & 1u) != 0u;
    r.calc = select(r.pmod & 7u, 0u, bits8);
    r.gour = !bits8 && (r.pmod & 4u) != 0u;
    r.mon = !bits8 && (r.pmod & 0x8000u) != 0u;
    r.blend = r.mon || r.calc == 1u || r.calc == 3u || r.calc == 7u;
    r.ends = r.shape == 0u && (r.pmod & 0x80u) == 0u && (r.pmod & 0x1000u) == 0u;
    return r;
}

fn vertex(pr: Prim, i: u32) -> vec2<i32> {
    return vec2<i32>(bitcast<i32>(prims[pr.base + 6u + 2u * i]), bitcast<i32>(prims[pr.base + 7u + 2u * i]));
}

fn gtable(pr: Prim, i: u32) -> vec3<i32> {
    let w = prims[pr.base + 14u + (i >> 1u)];
    return channels((w >> ((i & 1u) * 16u)) & 0xFFFFu);
}

fn raw(pr: Prim, col: i32, row: i32) -> u32 {
    let c = u32(col);
    let r = u32(row);
    let w = u32(pr.tw);
    switch pr.mode {
        case 0u, 1u: {
            let b = vbyte(pr.tex_addr + r * (w / 2u) + c / 2u);
            return select(b & 15u, b >> 4u, (c & 1u) == 0u);
        }
        case 2u, 3u, 4u: {
            return vbyte(pr.tex_addr + r * w + c);
        }
        default: {
            return vword(pr.tex_addr + (r * w + c) * 2u);
        }
    }
}

fn end_code(pr: Prim) -> u32 {
    switch pr.mode {
        case 0u, 1u: { return 15u; }
        case 2u, 3u, 4u: { return 0xFFu; }
        default: { return 0x7FFFu; }
    }
}

// Colour code (bits 0..15) and visibility (bit 16) of a raw texel.
fn resolve_texel(pr: Prim, rw: u32) -> u32 {
    if (rw == 0u && (pr.pmod & 0x40u) == 0u) {
        return 0u;
    }
    if (pr.ends && rw == end_code(pr)) {
        return 0u;
    }
    let bank = pr.color;
    var c: u32;
    switch pr.mode {
        case 0u: { c = (bank & 0xFFF0u) | rw; }
        case 1u: { c = (prims[pr.base + 16u + (rw >> 1u)] >> ((rw & 1u) * 16u)) & 0xFFFFu; }
        case 2u: { c = (bank & 0xFFC0u) | (rw & 0x3Fu); }
        case 3u: { c = (bank & 0xFF80u) | (rw & 0x7Fu); }
        case 4u: { c = (bank & 0xFF00u) | rw; }
        default: { c = rw; }
    }
    return c | 0x10000u;
}

fn tcol(pr: Prim, u: i32) -> i32 {
    return select(u, pr.tw - 1 - u, pr.flip_h);
}

// ---- plotting ----

var<private> g_pass: u32;
var<private> g_key: u32;

fn plot(pr: Prim, x: i32, y: i32, cv: u32, g: vec3<i32>) {
    if ((cv & 0x10000u) == 0u) {
        return;
    }
    if (x < 0 || y < 0 || x > pr.sysx || y > pr.sysy) {
        return;
    }
    if ((pr.pmod & 0x400u) != 0u) {
        let inside = x >= pr.ux0 && x <= pr.ux1 && y >= pr.uy0 && y <= pr.uy1;
        if (inside == ((pr.pmod & 0x200u) != 0u)) {
            return;
        }
    }
    let k = i32(P.k);
    let xn = x / k;
    let yn = y / k;
    if ((pr.pmod & 0x100u) != 0u && ((xn ^ yn) & 1) != 0) {
        return;
    }
    var row = y;
    if ((P.flags & 2u) != 0u) {
        if (((yn & 1) != 0) != ((P.flags & 4u) != 0u)) {
            return;
        }
        row = (yn >> 1) * k + (y - yn * k);
    }
    let ow = i32(P.width) * k;
    if (x >= ow || row >= i32(P.height) * k) {
        return;
    }
    let idx = u32(row * ow + x);
    let c = cv & 0xFFFFu;
    var val: u32;
    if ((P.flags & 1u) != 0u) {
        val = c & 0xFFu;
    } else {
        val = select(c, gouraud(c, g), pr.gour);
    }
    if (!pr.blend) {
        if (pr.calc == 2u || pr.calc == 6u) {
            val = half(val);
        }
        if (g_pass == 0u) {
            _ = atomicMax(&pix[idx * 3u], g_key + 1u);
        } else if (atomicLoad(&pix[idx * 3u]) == g_key + 1u) {
            atomicStore(&pix[idx * 3u + 2u], val);
        }
        return;
    }
    if (g_pass == 0u || atomicLoad(&pix[idx * 3u]) > g_key + 1u) {
        return;
    }
    var mode = 3u;
    if (pr.mon) {
        mode = 1u;
    } else if (pr.calc == 1u) {
        mode = 2u;
    }
    let n = atomicAdd(&nodes[0], 1u);
    if (n >= P.node_cap) {
        _ = atomicExchange(&pix[idx * 3u + 1u], OVF);
        return;
    }
    let o = 4u + n * 3u;
    atomicStore(&nodes[o], g_key);
    atomicStore(&nodes[o + 1u], val | (mode << 16u));
    let prev = atomicExchange(&pix[idx * 3u + 1u], n + 1u);
    atomicStore(&nodes[o + 2u], prev);
}

// The pixel of step j: colour | visible << 16.
fn sample(pr: Prim, j: i32, m: i32, row: i32, hss: bool) -> u32 {
    var u = (j * pr.tw) / (m + 1);
    if (hss) {
        u = min((u & ~1) | select(0, 1, (P.flags & 8u) != 0u), pr.tw - 1);
    }
    let nearest = resolve_texel(pr, raw(pr, tcol(pr, u), row));
    // Preserve native coverage, transparency and palette indices. Only
    // interpolate actual RGB words, including RGB lookup-table entries.
    if ((P.flags & 17u) != 16u || P.k == 1u || hss || (nearest & 0x18000u) != 0x18000u
        || (pr.mode != 1u && pr.mode != 5u)) {
        return nearest;
    }
    let lines = prims[pr.base + 31u];
    let size = vec2<f32>(f32(pr.tw), f32(pr.th));
    let span_size = vec2<f32>(f32(m + 1), f32(lines));
    let step = vec2<f32>(f32(j), f32(g_key & 32767u));
    let uv = clamp((step + 0.5) * size / span_size - 0.5, vec2<f32>(0.0), size - 1.0);
    let lo = vec2<i32>(uv);
    let hi = min(lo + vec2<i32>(1), vec2<i32>(pr.tw - 1, pr.th - 1));
    let y0 = select(lo.y, pr.th - 1 - lo.y, pr.flip_v);
    let y1 = select(hi.y, pr.th - 1 - hi.y, pr.flip_v);
    let x0 = tcol(pr, lo.x);
    let x1 = tcol(pr, hi.x);
    let a = resolve_texel(pr, raw(pr, x0, y0));
    let b = resolve_texel(pr, raw(pr, x1, y0));
    let c = resolve_texel(pr, raw(pr, x0, y1));
    let d = resolve_texel(pr, raw(pr, x1, y1));
    if ((a & b & c & d & 0x18000u) != 0x18000u) {
        return nearest;
    }
    let f = fract(uv);
    let top = mix(vec3<f32>(channels(a)), vec3<f32>(channels(b)), f.x);
    let bot = mix(vec3<f32>(channels(c)), vec3<f32>(channels(d)), f.x);
    let rgb = vec3<u32>(round(mix(top, bot, f.y)));
    return 0x18000u | rgb.x | (rgb.y << 5u) | (rgb.z << 10u);
}

fn span(pr: Prim, l: vec2<i32>, r: vec2<i32>, row: i32, gl: vec3<i32>, gr: vec3<i32>, aa: bool) {
    let m = steps(l, r);
    var rev = false;
    if ((pr.pmod & 0x800u) == 0u) {
        let x0 = min(l.x, r.x);
        let x1 = max(l.x, r.x);
        let y0 = min(l.y, r.y);
        let y1 = max(l.y, r.y);
        if (x1 < 0 || y1 < 0 || x0 > pr.sysx || y0 > pr.sysy) {
            return;
        }
        let li = l.x >= 0 && l.y >= 0 && l.x <= pr.sysx && l.y <= pr.sysy;
        let ri = r.x >= 0 && r.y >= 0 && r.x <= pr.sysx && r.y <= pr.sysy;
        rev = !li && ri;
    }
    let x_major = abs(r.x - l.x) >= abs(r.y - l.y);
    let textured = pr.shape == 0u;
    let hss = textured && (pr.pmod & 0x1000u) != 0u && m + 1 < pr.tw;
    let solid = pr.color | 0x10000u;

    if (textured && pr.ends) {
        // End codes: read every texel in walking order from the start.
        var has_prev = false;
        var pp = vec2<i32>(0, 0);
        var pc = 0u;
        var pg = vec3<i32>(16, 16, 16);
        var last_u = -1;
        var lc = 0u;
        var ends = 0;
        for (var s = 0; s <= m; s++) {
            let j = select(s, m - s, rev);
            let pos = lerp2(l, r, j, m);
            var g = vec3<i32>(16, 16, 16);
            if (pr.gour) {
                g = lerp3(gl, gr, j, m);
            }
            let u = (j * pr.tw) / (m + 1);
            var stop = false;
            if (u != last_u) {
                var kk = u;
                if (last_u >= 0) {
                    kk = last_u + sign(u - last_u);
                }
                let d = sign(u - kk);
                loop {
                    if (raw(pr, tcol(pr, kk), row) == end_code(pr)) {
                        ends++;
                        if (ends >= 2) {
                            stop = true;
                            break;
                        }
                    }
                    if (kk == u) {
                        break;
                    }
                    kk += d;
                }
                if (stop) {
                    break;
                }
                lc = resolve_texel(pr, raw(pr, tcol(pr, u), row));
                last_u = u;
            }
            if (aa && has_prev && pp.x != pos.x && pp.y != pos.y) {
                let e = select(vec2<i32>(pp.x, pos.y), vec2<i32>(pos.x, pp.y), x_major);
                plot(pr, e.x, e.y, pc, pg);
            }
            plot(pr, pos.x, pos.y, lc, g);
            has_prev = true;
            pp = pos;
            pc = lc;
            pg = g;
        }
        return;
    }

    // No history: walk only the steps whose major coordinate can land in
    // the clipping rectangle (an anti-aliasing pixel shares its step's
    // major coordinate; its colour is the previous step's).
    var jlo = 0;
    var jhi = m;
    if (m > 0) {
        let lm = select(l.y, l.x, x_major);
        let rm = select(r.y, r.x, x_major);
        let top = select(pr.sysy, pr.sysx, x_major);
        if (rm > lm) {
            jlo = max(0, -lm);
            jhi = min(m, top - lm);
        } else {
            jlo = max(0, lm - top);
            jhi = min(m, lm);
        }
    }
    if (jlo > jhi) {
        return;
    }
    let dir = select(1, -1, rev);
    let j0 = select(jlo, jhi, rev);
    let count = jhi - jlo + 1;
    var has_prev = false;
    var pp = vec2<i32>(0, 0);
    var pc = 0u;
    var pg = vec3<i32>(16, 16, 16);
    let jp = j0 - dir;
    if (jp >= 0 && jp <= m) {
        has_prev = true;
        pp = lerp2(l, r, jp, m);
        if (pr.gour) {
            pg = lerp3(gl, gr, jp, m);
        }
        pc = solid;
        if (textured) {
            pc = sample(pr, jp, m, row, hss);
        }
    }
    for (var s = 0; s < count; s++) {
        let j = j0 + s * dir;
        let pos = lerp2(l, r, j, m);
        var g = vec3<i32>(16, 16, 16);
        if (pr.gour) {
            g = lerp3(gl, gr, j, m);
        }
        var c = solid;
        if (textured) {
            c = sample(pr, j, m, row, hss);
        }
        if (aa && has_prev && pp.x != pos.x && pp.y != pos.y) {
            let e = select(vec2<i32>(pp.x, pos.y), vec2<i32>(pos.x, pp.y), x_major);
            plot(pr, e.x, e.y, pc, pg);
        }
        plot(pr, pos.x, pos.y, c, g);
        has_prev = true;
        pp = pos;
        pc = c;
        pg = g;
    }
}

fn find_prim(line: u32) -> u32 {
    var lo = 0u;
    var hi = P.nprims - 1u;
    while (lo < hi) {
        let mid = (lo + hi + 1u) / 2u;
        if (prims[mid * PW + 30u] <= line) {
            lo = mid;
        } else {
            hi = mid - 1u;
        }
    }
    return lo;
}

fn run_line(line: u32) {
    let p = find_prim(line);
    let pr = load_prim(p);
    let li = line - prims[pr.base + 30u];
    g_key = (p << 15u) | li;
    let a = vertex(pr, 0u);
    let b = vertex(pr, 1u);
    let c = vertex(pr, 2u);
    let d = vertex(pr, 3u);
    switch pr.shape {
        case 0u, 1u: {
            let n = i32(prims[pr.base + 31u]) - 1;
            let i = i32(li);
            var row = -1;
            if (pr.shape == 0u) {
                row = (i * pr.th) / (n + 1);
                if (pr.flip_v) {
                    row = pr.th - 1 - row;
                }
            }
            let gl = lerp3(gtable(pr, 0u), gtable(pr, 3u), i, n);
            let gr = lerp3(gtable(pr, 1u), gtable(pr, 2u), i, n);
            span(pr, lerp2(a, d, i, n), lerp2(b, c, i, n), row, gl, gr, true);
        }
        case 2u: {
            var p0 = a;
            var p1 = b;
            var e0 = 0u;
            var e1 = 1u;
            if (li == 1u) {
                p0 = b;
                p1 = c;
                e0 = 1u;
                e1 = 2u;
            } else if (li == 2u) {
                p0 = c;
                p1 = d;
                e0 = 2u;
                e1 = 3u;
            } else if (li == 3u) {
                p0 = d;
                p1 = a;
                e0 = 3u;
                e1 = 0u;
            }
            span(pr, p0, p1, -1, gtable(pr, e0), gtable(pr, e1), false);
        }
        default: {
            span(pr, a, b, -1, gtable(pr, 0u), gtable(pr, 1u), false);
        }
    }
}

@compute @workgroup_size(64)
fn mark(@builtin(global_invocation_id) id: vec3<u32>) {
    let line = id.y * P.line_stride + id.x;
    if (line >= P.nlines) {
        return;
    }
    g_pass = 0u;
    run_line(line);
}

@compute @workgroup_size(64)
fn emit(@builtin(global_invocation_id) id: vec3<u32>) {
    let line = id.y * P.line_stride + id.x;
    if (line >= P.nlines) {
        return;
    }
    g_pass = 1u;
    run_line(line);
}

// The native word / byte under an output pixel (word0 0 = the buffer as
// the draw found it, 65536 = the native result).
fn native_at(word0: u32, x: u32, row: u32) -> u32 {
    let k = P.k;
    let xn = x / k;
    let rn = row / k;
    if ((P.flags & 1u) != 0u) {
        return fbyte(word0, rn * P.width + xn);
    }
    let o = (rn * 512u + xn) * 2u;
    return (fbyte(word0, o) << 8u) | fbyte(word0, o + 1u);
}

fn blend(d: u32, node: u32) -> u32 {
    let s = node & 0xFFFFu;
    let mode = node >> 16u;
    if (mode == 1u) {
        return d | 0x8000u;
    }
    if (mode == 2u) {
        return select(d, half(d) | 0x8000u, (d & 0x8000u) != 0u);
    }
    return select(s, average(s, d), (d & 0x8000u) != 0u);
}

@compute @workgroup_size(64)
fn resolve(@builtin(global_invocation_id) id: vec3<u32>) {
    let i = id.y * P.pix_stride + id.x;
    let ow = P.width * P.k;
    if (i >= ow * P.height * P.k) {
        return;
    }
    let x = i % ow;
    let row = i / ow;
    let key = atomicLoad(&pix[i * 3u]);
    var v = select(native_at(0u, x, row), atomicLoad(&pix[i * 3u + 2u]), key != 0u);
    let head = atomicLoad(&pix[i * 3u + 1u]);
    // Count the list (a full pool marked it OVF somewhere).
    var n = 0u;
    var h = head;
    loop {
        if (h == 0u) {
            break;
        }
        if (h == OVF) {
            _ = atomicAdd(&nodes[1], 1u);
            outp[i] = native_at(65536u, x, row);
            return;
        }
        h = atomicLoad(&nodes[4u + (h - 1u) * 3u + 2u]);
        n++;
    }
    if (n <= MAX_LIST) {
        var keys: array<u32, MAX_LIST>;
        var vals: array<u32, MAX_LIST>;
        h = head;
        for (var a = 0u; a < n; a++) {
            let o = 4u + (h - 1u) * 3u;
            keys[a] = atomicLoad(&nodes[o]);
            vals[a] = atomicLoad(&nodes[o + 1u]);
            h = atomicLoad(&nodes[o + 2u]);
        }
        // Insertion sort by key.
        for (var a = 1u; a < n; a++) {
            let kk = keys[a];
            let vv = vals[a];
            var b = a;
            while (b > 0u && keys[b - 1u] > kk) {
                keys[b] = keys[b - 1u];
                vals[b] = vals[b - 1u];
                b--;
            }
            keys[b] = kk;
            vals[b] = vv;
        }
        for (var a = 0u; a < n; a++) {
            v = blend(v, vals[a]);
        }
    } else {
        // Deep stacks: apply the next key each round (keys are unique).
        var last = 0u;
        for (var done = 0u; done < n; done++) {
            var best = 0xFFFFFFFFu;
            var bv = 0u;
            h = head;
            loop {
                if (h == 0u) {
                    break;
                }
                let o = 4u + (h - 1u) * 3u;
                let kk = atomicLoad(&nodes[o]);
                if ((done == 0u || kk > last) && kk <= best) {
                    best = kk;
                    bv = atomicLoad(&nodes[o + 1u]);
                }
                h = atomicLoad(&nodes[o + 2u]);
            }
            v = blend(v, bv);
            last = best;
        }
    }
    outp[i] = v;
}
