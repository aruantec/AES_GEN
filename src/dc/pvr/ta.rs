//! Tile accelerator input: the 32 / 64-byte parameters the CPU (store
//! queues, DMA) feeds to 0x10000000 — global polygon / sprite /
//! modifier-volume parameters, vertices, user tile clips, object-list
//! sets and end-of-list markers.
//!
//! Instead of binning into object lists in VRAM, the parameters are
//! kept as display lists (one per list type) for the renderers; a list
//! set is identified by the parameter base it was started at
//! (TA_ISP_BASE), which is what a later render names (PARAM_BASE).

use aruan_snap::{Reader, Result, Writer};

/// List types in PCW order.
pub const OPAQUE: usize = 0;
pub const OPAQUE_MOD: usize = 1;
pub const TRANS: usize = 2;
pub const TRANS_MOD: usize = 3;
pub const PUNCH: usize = 4;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Vertex {
    pub x: f32,
    pub y: f32,
    /// 1/w (larger = nearer).
    pub z: f32,
    pub u: f32,
    pub v: f32,
    /// ARGB.
    pub base: u32,
    pub offset: u32,
    /// Second parameter set (two-volume polygons).
    pub u1: f32,
    pub v1: f32,
    pub base1: u32,
    pub offset1: u32,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Triangle strip.
    #[default]
    Strip,
    /// Sprite quad (stored as a 4-vertex strip).
    Sprite,
    /// Modifier volume triangle.
    Volume,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Poly {
    pub kind: Kind,
    /// PCW object control bits (7-0).
    pub pcw: u32,
    pub isp: u32,
    pub tsp: [u32; 2],
    pub tex: [u32; 2],
    pub two_volume: bool,
    /// First vertex and count in `List::verts`.
    pub first: u32,
    pub count: u32,
    /// User clip (mode, x0, y0, x1, y1 in tiles): mode 2 = inside,
    /// 3 = outside.
    pub clip: [u8; 5],
}

#[derive(Clone, Default)]
pub struct List {
    pub polys: Vec<Poly>,
    pub verts: Vec<Vertex>,
}

impl List {
    pub fn is_empty(&self) -> bool {
        self.polys.is_empty()
    }
}

/// One TA session: the five lists.
#[derive(Clone, Default)]
pub struct Lists {
    pub lists: [List; 5],
}

#[derive(Clone, Copy, Default)]
struct Global {
    pcw: u32,
    isp: u32,
    tsp: [u32; 2],
    tex: [u32; 2],
    two_volume: bool,
    sprite: bool,
    face: [[f32; 4]; 2],
    face_off: [[f32; 4]; 2],
    sprite_base: u32,
    sprite_off: u32,
}

pub struct Ta {
    buf: [u32; 16],
    n: usize,
    /// The list currently open (None = waiting for a global parameter).
    list: Option<usize>,
    g: Global,
    /// Vertex type of the open polygon (None = none).
    vtype: Option<u8>,
    /// The strip being built: index of its Poly in the open list.
    strip: Option<usize>,
    clip: [u8; 5],
    /// Which lists ended since the list set started.
    ended: [bool; 5],
    pub cur: Lists,
    /// The TA took parameters since the list set started: the set is
    /// what it holds, even with no polygon (lists opened and ended
    /// empty leave empty object lists in VRAM, not the old ones).
    written: bool,
    pub base: u32,
    /// Finished list sets by parameter base.
    pub sets: Vec<(u32, Lists)>,
    /// Interrupt bits to raise (taken by the bus).
    pub irq: u32,
    pub params: u64,
    /// Debug: the bases of the last list inits (up to 16; the caller
    /// drains it). Not saved.
    pub init_log: Vec<u32>,
}

impl Default for Ta {
    fn default() -> Self {
        Self::new()
    }
}

fn f(v: u32) -> f32 {
    f32::from_bits(v)
}

fn clamp8(v: f32) -> u32 {
    if v.is_nan() || v <= 0.0 {
        0
    } else if v >= 1.0 {
        255
    } else {
        (v * 255.0 + 0.5) as u32
    }
}

fn argb(c: [f32; 4]) -> u32 {
    clamp8(c[0]) << 24 | clamp8(c[1]) << 16 | clamp8(c[2]) << 8 | clamp8(c[3])
}

/// Face color times an intensity (alpha kept).
fn intensity(face: [f32; 4], i: f32) -> u32 {
    argb([face[0], face[1] * i, face[2] * i, face[3] * i])
}

impl Ta {
    pub fn new() -> Ta {
        Ta {
            buf: [0; 16],
            n: 0,
            list: None,
            g: Global::default(),
            vtype: None,
            strip: None,
            clip: [0; 5],
            ended: [false; 5],
            cur: Lists::default(),
            written: false,
            base: 0,
            sets: Vec::new(),
            irq: 0,
            params: 0,
            init_log: Vec::new(),
        }
    }

    /// TA_LIST_INIT: a new list set at parameter base `base`.
    pub fn list_init(&mut self, base: u32) {
        if self.init_log.len() < 16 {
            self.init_log.push(base);
        }
        self.store();
        self.cur = Lists::default();
        self.written = false;
        self.base = base;
        self.n = 0;
        self.list = None;
        self.vtype = None;
        self.strip = None;
        self.ended = [false; 5];
    }

    /// TA_LIST_CONT: more lists into the same set.
    pub fn list_cont(&mut self) {
        self.n = 0;
        self.list = None;
        self.vtype = None;
        self.strip = None;
        self.ended = [false; 5];
    }

    /// Keep the current set under its base (replacing an older one).
    fn store(&mut self) {
        if !self.written && self.cur.lists.iter().all(|l| l.is_empty()) {
            return;
        }
        let base = self.base;
        let set = std::mem::take(&mut self.cur);
        self.sets.retain(|(b, _)| *b != base);
        self.sets.push((base, set));
        if self.sets.len() > 8 {
            self.sets.remove(0);
        }
    }

    /// The list set a render at PARAM_BASE `base` draws (the newest
    /// when no set was started there).
    pub fn take_for_render(&mut self, base: u32) -> Lists {
        if self.base == base || self.sets.is_empty() {
            // Rendering what is being (or was last) built.
            if self.written || !self.cur.lists.iter().all(|l| l.is_empty()) {
                return self.cur.clone();
            }
        }
        if let Some((_, s)) = self.sets.iter().rev().find(|(b, _)| *b == base) {
            return s.clone();
        }
        if !self.cur.lists.iter().all(|l| l.is_empty()) {
            return self.cur.clone();
        }
        self.sets.last().map(|(_, s)| s.clone()).unwrap_or_default()
    }

    /// 32 bits of FIFO input.
    pub fn write(&mut self, v: u32) {
        self.buf[self.n] = v;
        self.n += 1;
        if self.n == 8 || self.n == 16 {
            let need = self.param_words();
            if self.n >= need {
                self.process();
                self.n = 0;
            }
        }
    }

    /// Words the parameter in the buffer needs (8 or 16).
    fn param_words(&self) -> usize {
        let pcw = self.buf[0];
        match pcw >> 29 {
            7 => {
                if self.list.is_some_and(|l| l == OPAQUE_MOD || l == TRANS_MOD) {
                    return 16;
                }
                match self.vtype {
                    Some(5) | Some(6) | Some(11..=14) | Some(15) | Some(16) => 16,
                    _ => 8,
                }
            }
            4 => {
                // Global polygon: types 2 and 4 are 64 bytes.
                let list = self.list.unwrap_or(((pcw >> 24) & 7) as usize);
                if list == OPAQUE_MOD || list == TRANS_MOD {
                    return 8;
                }
                let col = (pcw >> 4) & 3;
                let offset = pcw & 4 != 0;
                let vol = pcw & 0x40 != 0;
                if col == 2 && (vol || (offset && pcw & 8 != 0)) {
                    16
                } else {
                    8
                }
            }
            _ => 8,
        }
    }

    fn process(&mut self) {
        self.params += 1;
        self.written = true;
        let pcw = self.buf[0];
        match pcw >> 29 {
            0 => self.end_of_list(),
            1 => {
                // User tile clip.
                let w = &self.buf;
                self.clip = [
                    0,
                    (w[4] & 0x3F) as u8,
                    (w[5] & 0xF) as u8,
                    (w[6] & 0x3F) as u8,
                    (w[7] & 0xF) as u8,
                ];
            }
            2 => {} // object list set: list pointers are not kept
            4 | 5 => self.global(pcw),
            7 => self.vertex(pcw),
            _ => {}
        }
    }

    fn end_of_list(&mut self) {
        if let Some(l) = self.list.take() {
            if !self.ended[l] {
                self.ended[l] = true;
                use crate::dc::holly::nrm;
                self.irq |= [
                    nrm::OPAQUE_DONE,
                    nrm::OPAQUE_MOD_DONE,
                    nrm::TRANS_DONE,
                    nrm::TRANS_MOD_DONE,
                    nrm::PUNCH_DONE,
                ][l];
            }
        }
        self.vtype = None;
        self.strip = None;
    }

    fn global(&mut self, pcw: u32) {
        let lt = ((pcw >> 24) & 7) as usize;
        if self.list.is_none() {
            if lt > 4 {
                return;
            }
            self.list = Some(lt);
        }
        let list = self.list.unwrap();
        self.strip = None;
        let w = self.buf;
        let user_clip = ((pcw >> 16) & 3) as u8;
        self.clip[0] = user_clip;
        if list == OPAQUE_MOD || list == TRANS_MOD {
            self.g.pcw = pcw;
            self.g.isp = w[1];
            self.vtype = Some(17);
            return;
        }
        // The ISP word gets the PCW's texture / offset / gouraud / UV bits.
        let isp = (w[1] & !0x03C0_0000) | ((pcw & 0xF) << 22);
        let mut g = Global { pcw, isp, ..self.g };
        let col = (pcw >> 4) & 3;
        let textured = pcw & 8 != 0;
        let offset = pcw & 4 != 0;
        let uv16 = pcw & 1 != 0;
        if pcw >> 29 == 5 {
            g.sprite = true;
            g.two_volume = false;
            g.tsp = [w[2], w[2]];
            g.tex = [w[3], w[3]];
            g.sprite_base = w[4];
            g.sprite_off = w[5];
            self.vtype = Some(if textured { 16 } else { 15 });
        } else {
            g.sprite = false;
            g.two_volume = pcw & 0x40 != 0;
            if g.two_volume {
                g.tsp = [w[2], w[4]];
                g.tex = [w[3], w[5]];
                if col == 2 {
                    g.face[0] = [f(w[8]), f(w[9]), f(w[10]), f(w[11])];
                    g.face[1] = [f(w[12]), f(w[13]), f(w[14]), f(w[15])];
                }
            } else {
                g.tsp = [w[2], w[2]];
                g.tex = [w[3], w[3]];
                if col == 2 {
                    if offset && textured {
                        // The 64-byte header (intensity with offset): four
                        // unused words, then the face colour and the face
                        // offset colour. Read from words 4-7, Virtua
                        // Fighter 3tb's skin and walls came out green.
                        g.face[0] = [f(w[8]), f(w[9]), f(w[10]), f(w[11])];
                        g.face_off[0] = [f(w[12]), f(w[13]), f(w[14]), f(w[15])];
                    } else {
                        g.face[0] = [f(w[4]), f(w[5]), f(w[6]), f(w[7])];
                    }
                }
            }
            let vt = match (textured, g.two_volume, col) {
                (false, false, 0) => 0,
                (false, false, 1) => 1,
                (false, false, _) => 2,
                (true, false, 0) => {
                    if uv16 {
                        4
                    } else {
                        3
                    }
                }
                (true, false, 1) => {
                    if uv16 {
                        6
                    } else {
                        5
                    }
                }
                (true, false, _) => {
                    if uv16 {
                        8
                    } else {
                        7
                    }
                }
                (false, true, 0) | (false, true, 1) => 9,
                (false, true, _) => 10,
                (true, true, 0) | (true, true, 1) => {
                    if uv16 {
                        12
                    } else {
                        11
                    }
                }
                (true, true, _) => {
                    if uv16 {
                        14
                    } else {
                        13
                    }
                }
            };
            self.vtype = Some(vt);
        }
        self.g = g;
    }

    fn vertex(&mut self, pcw: u32) {
        let (Some(list), Some(vt)) = (self.list, self.vtype) else {
            return;
        };
        let w = self.buf;
        let l = &mut self.cur.lists[list];
        if vt == 17 {
            // Modifier volume triangle.
            let first = l.verts.len() as u32;
            for k in 0..3 {
                l.verts.push(Vertex {
                    x: f(w[1 + 3 * k]),
                    y: f(w[2 + 3 * k]),
                    z: f(w[3 + 3 * k]),
                    ..Default::default()
                });
            }
            l.polys.push(Poly {
                kind: Kind::Volume,
                pcw: self.g.pcw,
                isp: self.g.isp,
                first,
                count: 3,
                clip: self.clip,
                ..Default::default()
            });
            return;
        }
        if vt >= 15 {
            let first = l.verts.len() as u32;
            let p = |i: usize| (f(w[i]), f(w[i + 1]), f(w[i + 2]));
            let (a, b, c) = (p(1), p(4), p(7));
            let (dx, dy) = (f(w[10]), f(w[11]));
            // D's depth from the plane through A, B, C.
            let (ux, uy, uz) = (b.0 - a.0, b.1 - a.1, b.2 - a.2);
            let (vx, vy, vz) = (c.0 - a.0, c.1 - a.1, c.2 - a.2);
            let nx = uy * vz - uz * vy;
            let ny = uz * vx - ux * vz;
            let nz = ux * vy - uy * vx;
            let dz = if nz.abs() > 1e-20 {
                a.2 - (nx * (dx - a.0) + ny * (dy - a.1)) / nz
            } else {
                c.2
            };
            let uv = |x: u32| (f(x & 0xFFFF_0000), f(x << 16));
            let (ua, ub, uc) = if vt == 16 {
                (uv(w[13]), uv(w[14]), uv(w[15]))
            } else {
                ((0.0, 0.0), (0.0, 0.0), (0.0, 0.0))
            };
            let ud = (ua.0 + uc.0 - ub.0, ua.1 + uc.1 - ub.1);
            let (base, off) = (self.g.sprite_base, self.g.sprite_off);
            let mk = |x: f32, y: f32, z: f32, t: (f32, f32)| Vertex {
                x,
                y,
                z,
                u: t.0,
                v: t.1,
                base,
                offset: off,
                ..Default::default()
            };
            l.verts.push(mk(a.0, a.1, a.2, ua));
            l.verts.push(mk(b.0, b.1, b.2, ub));
            l.verts.push(mk(dx, dy, dz, ud));
            l.verts.push(mk(c.0, c.1, c.2, uc));
            l.polys.push(Poly {
                kind: Kind::Sprite,
                pcw: self.g.pcw,
                isp: self.g.isp,
                tsp: self.g.tsp,
                tex: self.g.tex,
                two_volume: false,
                first,
                count: 4,
                clip: self.clip,
            });
            return;
        }
        let g = &self.g;
        let uv16 = |x: u32| (f(x & 0xFFFF_0000), f(x << 16));
        let mut v = Vertex {
            x: f(w[1]),
            y: f(w[2]),
            z: f(w[3]),
            ..Default::default()
        };
        match vt {
            0 => v.base = w[6],
            1 => v.base = argb([f(w[4]), f(w[5]), f(w[6]), f(w[7])]),
            2 => v.base = intensity(g.face[0], f(w[6])),
            3 => {
                v.u = f(w[4]);
                v.v = f(w[5]);
                v.base = w[6];
                v.offset = w[7];
            }
            4 => {
                (v.u, v.v) = uv16(w[4]);
                v.base = w[6];
                v.offset = w[7];
            }
            5 => {
                v.u = f(w[4]);
                v.v = f(w[5]);
                v.base = argb([f(w[8]), f(w[9]), f(w[10]), f(w[11])]);
                v.offset = argb([f(w[12]), f(w[13]), f(w[14]), f(w[15])]);
            }
            6 => {
                (v.u, v.v) = uv16(w[4]);
                v.base = argb([f(w[8]), f(w[9]), f(w[10]), f(w[11])]);
                v.offset = argb([f(w[12]), f(w[13]), f(w[14]), f(w[15])]);
            }
            7 => {
                v.u = f(w[4]);
                v.v = f(w[5]);
                v.base = intensity(g.face[0], f(w[6]));
                v.offset = intensity(g.face_off[0], f(w[7]));
            }
            8 => {
                (v.u, v.v) = uv16(w[4]);
                v.base = intensity(g.face[0], f(w[6]));
                v.offset = intensity(g.face_off[0], f(w[7]));
            }
            9 => {
                v.base = w[4];
                v.base1 = w[5];
            }
            10 => {
                v.base = intensity(g.face[0], f(w[4]));
                v.base1 = intensity(g.face[1], f(w[5]));
            }
            11 => {
                v.u = f(w[4]);
                v.v = f(w[5]);
                v.base = w[6];
                v.offset = w[7];
                v.u1 = f(w[8]);
                v.v1 = f(w[9]);
                v.base1 = w[10];
                v.offset1 = w[11];
            }
            12 => {
                (v.u, v.v) = uv16(w[4]);
                v.base = w[6];
                v.offset = w[7];
                (v.u1, v.v1) = uv16(w[8]);
                v.base1 = w[10];
                v.offset1 = w[11];
            }
            13 => {
                v.u = f(w[4]);
                v.v = f(w[5]);
                v.base = intensity(g.face[0], f(w[6]));
                v.offset = intensity(g.face_off[0], f(w[7]));
                v.u1 = f(w[8]);
                v.v1 = f(w[9]);
                v.base1 = intensity(g.face[1], f(w[10]));
                v.offset1 = intensity(g.face_off[1], f(w[11]));
            }
            _ => {
                (v.u, v.v) = uv16(w[4]);
                v.base = intensity(g.face[0], f(w[6]));
                v.offset = intensity(g.face_off[0], f(w[7]));
                (v.u1, v.v1) = uv16(w[8]);
                v.base1 = intensity(g.face[1], f(w[10]));
                v.offset1 = intensity(g.face_off[1], f(w[11]));
            }
        }
        if !g.two_volume {
            v.u1 = v.u;
            v.v1 = v.v;
            v.base1 = v.base;
            v.offset1 = v.offset;
        }
        let idx = match self.strip {
            Some(i) => i,
            None => {
                l.polys.push(Poly {
                    kind: Kind::Strip,
                    pcw: g.pcw,
                    isp: g.isp,
                    tsp: g.tsp,
                    tex: g.tex,
                    two_volume: g.two_volume,
                    first: l.verts.len() as u32,
                    count: 0,
                    clip: self.clip,
                });
                self.strip = Some(l.polys.len() - 1);
                l.polys.len() - 1
            }
        };
        l.verts.push(v);
        l.polys[idx].count += 1;
        if pcw & (1 << 28) != 0 {
            self.strip = None;
        }
    }

    pub fn save(&self, w: &mut Writer) {
        // Display lists are rebuilt by the next frame; only the base is kept.
        w.u32(self.base);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let base = r.u32()?;
        *self = Ta::new();
        self.base = base;
        Ok(())
    }
}
