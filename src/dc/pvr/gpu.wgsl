// PowerVR2 image synthesis on the host GPU: one invocation per output
// pixel (internal resolution k x the native one) walks its tile's
// triangles in submission order, exactly as the software renderer
// (soft.rs) does per pixel: visibility (opaque + punch-through, owner
// and depth), modifier volumes, shading by the owner, translucent
// fragments sorted per pixel (or pre-sorted), blending. Every polygon
// state is data, so this one module is the whole pipeline set.

struct Params {
    w: u32,
    h: u32,
    k: u32,
    tiles_x: u32,
    off: f32,
    pt_ref: u32,
    shad_scale: u32,
    fog_density: f32,
    fog_ram: u32,
    fog_vert: u32,
    presort: u32,
    bg_color: u32,
    bg_z: f32,
    // Volume table (first record, count, instruction, 0) in I.
    vt_off: u32,
    // Translucent modifier volumes present.
    has_tmod: u32,
    // Always 0, and known only when the shader runs (see `unfused`).
    zero: u32,
    pad4: u32,
    pad0: u32,
    pad1: u32,
    pad2: u32,
    fog_table: array<u32, 128>,
}

@group(0) @binding(0) var<storage, read> P: Params;
@group(0) @binding(1) var<storage, read> T: array<u32>;
@group(0) @binding(2) var<storage, read> H: array<u32>;
@group(0) @binding(3) var<storage, read> I: array<u32>;
@group(0) @binding(4) var<storage, read> D: array<u32>;
@group(0) @binding(5) var<storage, read> X: array<u32>;
@group(0) @binding(6) var<storage, read_write> O: array<u32>;
@group(0) @binding(7) var<storage, read_write> N: array<u32>;

const TW: u32 = 48u;
const NONE: u32 = 0xFFFFFFFFu;
const MAXF: u32 = 48u;

fn tf(t: u32, i: u32) -> f32 {
    return bitcast<f32>(T[t * TW + i]);
}
fn tu(t: u32, i: u32) -> u32 {
    return T[t * TW + i];
}
fn ch(c: u32, s: u32) -> u32 {
    return (c >> s) & 0xFFu;
}

// A value the compiler can no longer see as a product: the exclusive-or
// with a zero that only exists at run time keeps it from fusing the
// multiplication into the subtraction that follows (a fused
// multiply-add rounds once, the separate operations twice).
fn unfused(x: f32) -> f32 {
    return bitcast<f32>(bitcast<u32>(x) ^ P.zero);
}

// Edge function of the edge between a and b at p, ALWAYS evaluated from
// the lexicographically lower endpoint to the higher one, as two
// separately rounded products and one subtraction — bit for bit what
// soft.rs `edge_value` computes. The two triangles sharing an edge run
// the same operations on the same numbers and get the same bits, and a
// sample exactly on an endpoint gets exactly 0 from every edge through
// it (both products are the same there). The direction a triangle walks
// the edge in is applied afterwards as a truth value (`edge_ok`), never
// as arithmetic on the value.
// What went wrong before: one direction was written "-(x * y - z * w)",
// the other "x * y - z * w", and the driver's compiler fused a
// different product into a multiply-add in each form. The two triangles
// then disagreed in the last bit, and samples within that bit of a
// shared edge belonged to neither (Capcom vs. SNK Pro's white
// full-screen quad: a dotted dark diagonal at every scale). Fusing the
// same product in both is not enough either: at a shared corner the
// fused form leaves each edge its own rounding remainder instead of 0.
fn edge_low(ax: f32, ay: f32, bx: f32, by: f32) -> bool {
    // The endpoint nearer the origin first, ties lexicographic (soft.rs).
    let ma = abs(ax) + abs(ay);
    let mb = abs(bx) + abs(by);
    return ma < mb || (ma == mb && (ax < bx || (ax == bx && ay <= by)));
}

fn edge_value(ax: f32, ay: f32, bx: f32, by: f32, px: f32, py: f32) -> f32 {
    let low = edge_low(ax, ay, bx, by);
    let lx = select(bx, ax, low); let ly = select(by, ay, low);
    let hx = select(ax, bx, low); let hy = select(ay, by, low);
    let m = unfused((hx - lx) * (py - ly));
    let n = unfused((hy - ly) * (px - lx));
    return m - n;
}

// Whether the sample is on the inner side of the edge a -> b of a
// triangle of orientation `pos` (area > 0), ties going to exactly one of
// the two triangles of a shared edge (soft.rs `inside_edge`).
fn edge_ok(ax: f32, ay: f32, bx: f32, by: f32, e: f32, pos: bool) -> bool {
    // The value counts negated when the triangle walks the edge from
    // its higher endpoint, and once more when its orientation is
    // negative.
    let neg = edge_low(ax, ay, bx, by) != pos;
    if (e != 0.0) {
        return (e > 0.0) != neg;
    }
    // The edge's direction with the triangle turned to positive
    // orientation: b - a, reversed when it is negative.
    let dx = select(ax - bx, bx - ax, pos);
    let dy = select(ay - by, by - ay, pos);
    return dy > 0.0 || (dy == 0.0 && dx < 0.0);
}

// The edge value as this triangle counts it (inside = positive); for
// the weights only, never for the coverage decision.
fn edge_signed(ax: f32, ay: f32, bx: f32, by: f32, e: f32, pos: bool) -> f32 {
    return select(e, -e, edge_low(ax, ay, bx, by) != pos);
}

// Twice the signed area, as the edge function of the SHORTEST edge at
// the opposite vertex (soft.rs `tri_area`, same operations): the
// textbook form from vertex a rounds a far-extruded volume wall's area
// to 0 (Sonic Adventure 2's shadow walls: thin dark lines).
fn tri_area(ax: f32, ay: f32, bx: f32, by: f32, cx: f32, cy: f32) -> f32 {
    let lab = abs(bx - ax) + abs(by - ay);
    let lbc = abs(cx - bx) + abs(cy - by);
    let lca = abs(ax - cx) + abs(ay - cy);
    if (lab <= lbc && lab <= lca) {
        let e = edge_value(ax, ay, bx, by, cx, cy);
        return select(-e, e, edge_low(ax, ay, bx, by));
    }
    if (lbc <= lca) {
        let e = edge_value(bx, by, cx, cy, ax, ay);
        return select(-e, e, edge_low(bx, by, cx, cy));
    }
    let e = edge_value(cx, cy, ax, ay, bx, by);
    return select(-e, e, edge_low(cx, cy, ax, ay));
}

// Screen barycentrics of (px, py) when covered (soft.rs `coverage`);
// x < 0 marks "outside". With `test` false the weights come back for
// any point (shading the owner).
fn cover(t: u32, px: f32, py: f32, test: bool) -> vec3<f32> {
    let ax = tf(t, 0u); let ay = tf(t, 1u);
    let bx = tf(t, 3u); let by = tf(t, 4u);
    let cx = tf(t, 6u); let cy = tf(t, 7u);
    let area = tri_area(ax, ay, bx, by, cx, cy);
    if (area == 0.0) {
        return vec3<f32>(-1.0, 0.0, 0.0);
    }
    let pos = area > 0.0;
    let v_ab = edge_value(ax, ay, bx, by, px, py);
    let v_bc = edge_value(bx, by, cx, cy, px, py);
    let v_ca = edge_value(cx, cy, ax, ay, px, py);
    if (test && !(edge_ok(ax, ay, bx, by, v_ab, pos) && edge_ok(bx, by, cx, cy, v_bc, pos) && edge_ok(cx, cy, ax, ay, v_ca, pos))) {
        return vec3<f32>(-1.0, 0.0, 0.0);
    }
    let e_ab = edge_signed(ax, ay, bx, by, v_ab, pos);
    let e_bc = edge_signed(bx, by, cx, cy, v_bc, pos);
    let e_ca = edge_signed(cx, cy, ax, ay, v_ca, pos);
    let sum = e_ab + e_bc + e_ca;
    if (!(sum > 0.0)) {
        return vec3<f32>(-1.0, 0.0, 0.0);
    }
    let inv = 1.0 / sum;
    return vec3<f32>(e_bc * inv, e_ca * inv, e_ab * inv);
}

fn bary(t: u32, px: f32, py: f32) -> vec3<f32> {
    return cover(t, px, py, false);
}

// Coverage including the user clip (tested on the native tile).
fn covers(t: u32, px: f32, py: f32, nx: u32, ny: u32) -> vec3<f32> {
    let flags = tu(t, 40u);
    let mode = flags & 0xFFu;
    if (mode == 2u || mode == 3u) {
        let r = tu(t, 39u);
        let tx = nx / 32u; let ty = ny / 32u;
        let inside = tx >= (r & 0xFFu) && tx <= ((r >> 16u) & 0xFFu) && ty >= ((r >> 8u) & 0xFFu) && ty <= ((r >> 24u) & 0xFFu);
        if ((mode == 2u && !inside) || (mode == 3u && inside)) {
            return vec3<f32>(-1.0, 0.0, 0.0);
        }
    }
    return cover(t, px, py, true);
}

fn depth_at(t: u32, b: vec3<f32>) -> f32 {
    return b.x * tf(t, 2u) + b.y * tf(t, 5u) + b.z * tf(t, 8u);
}

fn depth_pass(mode: u32, n: f32, o: f32) -> bool {
    switch mode {
        case 0u: { return false; }
        case 1u: { return n < o; }
        case 2u: { return n == o; }
        case 3u: { return n <= o; }
        case 4u: { return n > o; }
        case 5u: { return n != o; }
        case 6u: { return n >= o; }
        default: { return true; }
    }
}

fn lerp_color(a: u32, b: u32, c: u32, w: vec3<f32>) -> u32 {
    var out = 0u;
    for (var s = 0u; s < 32u; s = s + 8u) {
        // Rounded: equal corners must give back their value exactly
        // (weights summing to 0.99999 truncated 255 to 254, which then
        // failed a punch-through reference of 255).
        let v = f32(ch(a, s)) * w.x + f32(ch(b, s)) * w.y + f32(ch(c, s)) * w.z + 0.5;
        out = out | (u32(clamp(v, 0.0, 255.0)) << s);
    }
    return out;
}

fn wrap(c: i32, n: i32, flip: bool, clampit: bool) -> i32 {
    if (clampit) {
        return clamp(c, 0, n - 1);
    }
    if (flip) {
        let m = ((c % (2 * n)) + 2 * n) % (2 * n);
        if (m >= n) {
            return 2 * n - 1 - m;
        }
        return m;
    }
    return ((c % n) + n) % n;
}

fn texel(base: u32, w: i32, x: i32, y: i32) -> u32 {
    return X[base + u32(y * w + x)];
}

fn sample(desc: u32, level: u32, tsp: u32, u: f32, v: f32) -> u32 {
    let tw = D[desc * 4u + 1u];
    let th = D[desc * 4u + 2u];
    let nl = D[desc * 4u + 3u];
    let l = min(level, nl - 1u);
    // Levels are packed largest first.
    var base = D[desc * 4u];
    for (var i = 0u; i < l; i = i + 1u) {
        base = base + max(tw >> i, 1u) * max(th >> i, 1u);
    }
    let w = i32(max(tw >> l, 1u));
    let h = i32(max(th >> l, 1u));
    let fu = (tsp & (1u << 18u)) != 0u;
    let fv = (tsp & (1u << 17u)) != 0u;
    let cu = (tsp & (1u << 16u)) != 0u;
    let cv = (tsp & (1u << 15u)) != 0u;
    let filt = (tsp >> 13u) & 3u;
    let su0 = u * f32(w);
    let sv0 = v * f32(h);
    if (!(abs(su0) < 1e9) || !(abs(sv0) < 1e9)) {
        return X[base];
    }
    if (filt == 0u) {
        let x = wrap(i32(floor(su0)), w, fu, cu);
        let y = wrap(i32(floor(sv0)), h, fv, cv);
        return texel(base, w, x, y);
    }
    let su = su0 - 0.5;
    let sv = sv0 - 0.5;
    let fx = floor(su);
    let fy = floor(sv);
    let ax = u32((su - fx) * 256.0);
    let ay = u32((sv - fy) * 256.0);
    let x0 = i32(fx);
    let y0 = i32(fy);
    let xa = wrap(x0, w, fu, cu);
    let xb = wrap(x0 + 1, w, fu, cu);
    let ya = wrap(y0, h, fv, cv);
    let yb = wrap(y0 + 1, h, fv, cv);
    let p00 = texel(base, w, xa, ya);
    let p10 = texel(base, w, xb, ya);
    let p01 = texel(base, w, xa, yb);
    let p11 = texel(base, w, xb, yb);
    var out = 0u;
    for (var s = 0u; s < 32u; s = s + 8u) {
        let top = ch(p00, s) * (256u - ax) + ch(p10, s) * ax;
        let bot = ch(p01, s) * (256u - ax) + ch(p11, s) * ax;
        out = out | (((top * (256u - ay) + bot * ay) >> 16u) << s);
    }
    return out;
}

fn mul8(a: u32, b: u32) -> u32 {
    return (a * b + 127u) / 255u;
}

fn fog_table(z: f32) -> u32 {
    let v = P.fog_density * z;
    var idx = 0u;
    var frac = 0.0;
    if (v >= 1.0) {
        let e = clamp(floor(log2(v)), 0.0, 7.0);
        let m = clamp(v / exp2(e) - 1.0, 0.0, 0.9999) * 16.0;
        idx = u32(e) * 16u + u32(m);
        frac = fract(m);
    }
    idx = min(idx, 127u);
    let entry = P.fog_table[idx];
    let hi = f32((entry >> 8u) & 0xFFu);
    let lo = f32(entry & 0xFFu);
    return u32(clamp(hi + (lo - hi) * frac, 0.0, 255.0));
}

fn fog_mix(c: u32, fog: u32, f: u32) -> u32 {
    var o = c & 0xFF000000u;
    for (var s = 0u; s < 24u; s = s + 8u) {
        o = o | (((ch(c, s) * (255u - f) + ch(fog, s) * f) / 255u) << s);
    }
    return o;
}

fn combine(isp: u32, tsp: u32, base_in: u32, offset: u32, has_tex: bool, t_in: u32, z: f32) -> u32 {
    var base = base_in;
    if ((tsp & (1u << 20u)) == 0u) {
        base = base | 0xFF000000u;
    }
    var out = base;
    if (has_tex) {
        var t = t_in;
        if ((tsp & (1u << 19u)) != 0u) {
            t = t | 0xFF000000u;
        }
        let ta = ch(t, 24u);
        let ba = ch(base, 24u);
        let inst = (tsp >> 6u) & 3u;
        if (inst == 0u) {
            out = t;
        } else if (inst == 1u) {
            out = ta << 24u;
            for (var s = 0u; s < 24u; s = s + 8u) {
                out = out | (mul8(ch(t, s), ch(base, s)) << s);
            }
        } else if (inst == 2u) {
            out = ba << 24u;
            for (var s = 0u; s < 24u; s = s + 8u) {
                out = out | (((ch(t, s) * ta + ch(base, s) * (255u - ta)) / 255u) << s);
            }
        } else {
            out = mul8(ta, ba) << 24u;
            for (var s = 0u; s < 24u; s = s + 8u) {
                out = out | (mul8(ch(t, s), ch(base, s)) << s);
            }
        }
    }
    if ((isp & (1u << 24u)) != 0u && (isp & (1u << 25u)) != 0u) {
        var o = out & 0xFF000000u;
        for (var s = 0u; s < 24u; s = s + 8u) {
            o = o | (min(ch(out, s) + ch(offset, s), 255u) << s);
        }
        out = o;
    }
    let fogc = (tsp >> 22u) & 3u;
    if (fogc == 0u) {
        out = fog_mix(out, P.fog_ram, fog_table(z));
    } else if (fogc == 1u && (isp & (1u << 24u)) != 0u) {
        out = fog_mix(out, P.fog_vert, ch(offset, 24u));
    } else if (fogc == 3u) {
        out = (fog_table(z) << 24u) | (P.fog_ram & 0xFFFFFFu);
    }
    return out;
}

// Shade triangle t with parameter set `second` at barycentrics b.
fn shade(t: u32, second: bool, b: vec3<f32>, z: f32) -> u32 {
    let az = tf(t, 2u); let bz = tf(t, 5u); let cz = tf(t, 8u);
    let pz = vec3<f32>(b.x * az, b.y * bz, b.z * cz);
    let zs = pz.x + pz.y + pz.z;
    var kk = 0.0;
    if (zs != 0.0) {
        kk = 1.0 / zs;
    }
    let pw = vec3<f32>(pz.x * kk, pz.y * kk, pz.z * kk);
    let uvo = select(9u, 15u, second);
    let u = tf(t, uvo) * pw.x + tf(t, uvo + 2u) * pw.y + tf(t, uvo + 4u) * pw.z;
    let v = tf(t, uvo + 1u) * pw.x + tf(t, uvo + 3u) * pw.y + tf(t, uvo + 5u) * pw.z;
    let co = select(21u, 27u, second);
    let isp = tu(t, 33u);
    var base: u32;
    var off: u32;
    if ((isp & (1u << 23u)) != 0u) {
        base = lerp_color(tu(t, co), tu(t, co + 1u), tu(t, co + 2u), pw);
        off = lerp_color(tu(t, co + 3u), tu(t, co + 4u), tu(t, co + 5u), pw);
    } else {
        base = tu(t, co + 2u);
        off = tu(t, co + 5u);
    }
    let tsp = tu(t, select(34u, 35u, second));
    let desc = tu(t, select(36u, 37u, second));
    let level = tu(t, select(41u, 42u, second));
    var tex = 0u;
    let has = (isp & (1u << 25u)) != 0u && desc != NONE;
    if (has) {
        tex = sample(desc, level, tsp, u, v);
    }
    return combine(isp, tsp, base, off, has, tex, z);
}

fn blend(tsp: u32, src: u32, dst: u32) -> u32 {
    let sa = ch(src, 24u);
    let da = ch(dst, 24u);
    var o = 0u;
    for (var s = 0u; s < 32u; s = s + 8u) {
        let fs = factor(tsp >> 29u, dst, s, sa, da);
        let fd = factor((tsp >> 26u) & 7u, src, s, sa, da);
        let v = (ch(src, s) * fs + ch(dst, s) * fd) / 255u;
        o = o | (min(v, 255u) << s);
    }
    return o;
}

fn factor(k: u32, other: u32, s: u32, sa: u32, da: u32) -> u32 {
    switch k {
        case 0u: { return 0u; }
        case 1u: { return 255u; }
        case 2u: { return ch(other, s); }
        case 3u: { return 255u - ch(other, s); }
        case 4u: { return sa; }
        case 5u: { return 255u - sa; }
        case 6u: { return da; }
        default: { return 255u - da; }
    }
}

// Modifier-volume mask for this pixel against `depth`: the tile's
// volumes (I[off..off + n] = volume table indices), each a run of
// triangles whose parity decides inside / outside.
fn volumes(off: u32, n: u32, px: f32, py: f32, nx: u32, ny: u32, depth: f32) -> bool {
    for (var i = 0u; i < n; i = i + 1u) {
        let e = P.vt_off + I[off + i] * 4u;
        let first = I[e];
        let cnt = I[e + 1u];
        let instr = I[e + 2u];
        var parity = false;
        for (var j = 0u; j < cnt; j = j + 1u) {
            let t = first + j;
            let b = covers(t, px, py, nx, ny);
            if (b.x >= 0.0 && depth_at(t, b) >= depth) {
                parity = !parity;
            }
        }
        if ((instr == 1u && parity) || (instr == 2u && !parity)) {
            return true;
        }
    }
    return false;
}

@compute @workgroup_size(8, 8, 1)
fn render(@builtin(global_invocation_id) gid: vec3<u32>) {
    let W = P.w * P.k;
    let Hh = P.h * P.k;
    if (gid.x >= W || gid.y >= Hh) {
        return;
    }
    let nx = gid.x / P.k;
    let ny = gid.y / P.k;
    let kf = f32(P.k);
    var px: f32;
    var py: f32;
    if (P.k == 1u) {
        px = f32(gid.x) + P.off;
        py = f32(gid.y) + P.off;
    } else {
        px = (f32(gid.x) + 0.5) / kf - 0.5 + P.off;
        py = (f32(gid.y) + 0.5) / kf - 0.5 + P.off;
    }
    let tile = (ny / 32u) * P.tiles_x + (nx / 32u);
    let s_off = H[tile * 8u];
    let s_n = H[tile * 8u + 1u];
    let t_off = H[tile * 8u + 2u];
    let t_n = H[tile * 8u + 3u];
    let om_off = H[tile * 8u + 4u];
    let om_n = H[tile * 8u + 5u];
    let tm_off = H[tile * 8u + 6u];
    let tm_n = H[tile * 8u + 7u];

    // 1. Visibility.
    var depth = P.bg_z;
    var owner = NONE;
    for (var i = 0u; i < s_n; i = i + 1u) {
        let t = I[s_off + i];
        let b = covers(t, px, py, nx, ny);
        if (b.x < 0.0) {
            continue;
        }
        let isp = tu(t, 33u);
        let z = depth_at(t, b);
        let pt = (tu(t, 40u) & (1u << 9u)) != 0u;
        var ok: bool;
        if (pt) {
            ok = z >= depth;
        } else {
            ok = depth_pass(isp >> 29u, z, depth);
        }
        if (!ok) {
            continue;
        }
        if (pt) {
            let c = shade(t, false, b, z);
            if (ch(c, 24u) < P.pt_ref) {
                continue;
            }
        }
        if ((isp & (1u << 26u)) == 0u) {
            depth = z;
        }
        owner = t;
    }

    // 2. Modifier volumes.
    let inside = volumes(om_off, om_n, px, py, nx, ny, depth);

    // 3. Shading by the owner.
    var color = P.bg_color;
    if (owner != NONE) {
        let b = bary(owner, px, py);
        let z = depth_at(owner, b);
        let two = (tu(owner, 40u) & (1u << 8u)) != 0u;
        if (two && inside) {
            color = shade(owner, true, b, z);
        } else {
            color = shade(owner, false, b, z);
            let affected = (tu(owner, 38u) & 0x80u) != 0u;
            if (inside && affected && (P.shad_scale & 0x100u) != 0u) {
                let sc = P.shad_scale & 0xFFu;
                var o = color & 0xFF000000u;
                for (var s = 0u; s < 24u; s = s + 8u) {
                    o = o | ((ch(color, s) * sc / 256u) << s);
                }
                color = o;
            }
        }
    }

    // 4. Translucent list.
    if (t_n > 0u) {
        let tinside = volumes(tm_off, tm_n, px, py, nx, ny, depth);
        if (P.presort != 0u) {
            for (var i = 0u; i < t_n; i = i + 1u) {
                let t = I[t_off + i];
                let b = covers(t, px, py, nx, ny);
                if (b.x < 0.0) {
                    continue;
                }
                let isp = tu(t, 33u);
                let z = depth_at(t, b);
                if (!depth_pass(isp >> 29u, z, depth)) {
                    continue;
                }
                let c = shade(t, false, b, z);
                color = blend(tu(t, 34u), c, color);
                if ((isp & (1u << 26u)) == 0u) {
                    depth = z;
                }
            }
        } else {
            var fz: array<f32, MAXF>;
            var fs: array<u32, MAXF>;
            var fc: array<u32, MAXF>;
            var ft: array<u32, MAXF>;
            var n = 0u;
            for (var i = 0u; i < t_n; i = i + 1u) {
                let t = I[t_off + i];
                let b = covers(t, px, py, nx, ny);
                if (b.x < 0.0) {
                    continue;
                }
                let z = depth_at(t, b);
                if (z < depth) {
                    continue;
                }
                let two = (tu(t, 40u) & (1u << 8u)) != 0u && P.has_tmod != 0u && tinside;
                let c = shade(t, two, b, z);
                let tsp = tu(t, select(34u, 35u, two));
                // Insert keeping (z, order) ascending.
                if (n == MAXF) {
                    // Full: drop the farthest (first) entry.
                    for (var j = 0u; j + 1u < n; j = j + 1u) {
                        fz[j] = fz[j + 1u]; fs[j] = fs[j + 1u]; fc[j] = fc[j + 1u]; ft[j] = ft[j + 1u];
                    }
                    n = n - 1u;
                }
                var j = n;
                loop {
                    if (j == 0u) { break; }
                    if (fz[j - 1u] <= z) { break; }
                    fz[j] = fz[j - 1u]; fs[j] = fs[j - 1u]; fc[j] = fc[j - 1u]; ft[j] = ft[j - 1u];
                    j = j - 1u;
                }
                fz[j] = z; fs[j] = i; fc[j] = c; ft[j] = tsp;
                n = n + 1u;
            }
            for (var j = 0u; j < n; j = j + 1u) {
                color = blend(ft[j], fc[j], color);
            }
        }
    }
    O[gid.y * W + gid.x] = color;
}

// Box-filter the internal-resolution picture to the native size (and
// clear its alpha byte for display).
@compute @workgroup_size(8, 8, 1)
fn downsample(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= P.w || gid.y >= P.h) {
        return;
    }
    let k = P.k;
    let W = P.w * k;
    var acc = vec4<u32>(0u, 0u, 0u, 0u);
    for (var y = 0u; y < k; y = y + 1u) {
        for (var x = 0u; x < k; x = x + 1u) {
            let i = (gid.y * k + y) * W + gid.x * k + x;
            let c = O[i];
            acc = acc + vec4<u32>(ch(c, 0u), ch(c, 8u), ch(c, 16u), ch(c, 24u));
            // The internal-resolution picture is shown as 0x00RRGGBB.
            O[i] = c & 0xFFFFFFu;
        }
    }
    let n = k * k;
    let h = n / 2u;
    var o = 0u;
    if (k == 1u) {
        o = acc.x | (acc.y << 8u) | (acc.z << 16u) | (acc.w << 24u);
    } else {
        o = ((acc.x + h) / n) | (((acc.y + h) / n) << 8u) | (((acc.z + h) / n) << 16u) | (((acc.w + h) / n) << 24u);
    }
    N[gid.y * P.w + gid.x] = o;
}
