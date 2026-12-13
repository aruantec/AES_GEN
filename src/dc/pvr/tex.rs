//! Texture formats: 16-bit direct colour (1555, 565, 4444), YUV 4:2:2,
//! bump maps, 4 / 8-bit palette indices, twiddled (Morton-ordered) or
//! scan-order layouts, strided textures, VQ compression and mipmap
//! chains. Textures decode to ARGB8888 and are cached by their VRAM
//! contents.

use std::collections::HashMap;
use std::sync::Arc;

use super::Pvr;
use super::regs::{PAL_RAM_CTRL, PALETTE, TEXT_CONTROL};

/// A decoded texture: mip levels from the largest down.
pub struct Texture {
    pub w: u32,
    pub h: u32,
    pub levels: Vec<Vec<u32>>,
}

impl Texture {
    pub fn level(&self, l: usize) -> (&[u32], u32, u32) {
        let l = l.min(self.levels.len() - 1);
        (&self.levels[l], (self.w >> l).max(1), (self.h >> l).max(1))
    }
}

/// Everything that decides a texture's decoded look.
#[derive(Clone, Copy, Hash, PartialEq, Eq, Debug)]
pub struct TexKey {
    pub tex: u32,
    /// TSP size bits (5-0).
    pub size: u32,
    /// Stride for strided textures (0 otherwise).
    pub stride: u32,
    pub pal_fmt: u32,
}

impl TexKey {
    pub fn new(pvr: &Pvr, tex: u32, tsp: u32) -> TexKey {
        let fmt = (tex >> 27) & 7;
        let strided = fmt < 5 && tex & (1 << 26) != 0 && tex & (1 << 25) != 0;
        TexKey {
            tex,
            size: tsp & 0x3F,
            stride: if strided {
                (pvr.get(TEXT_CONTROL) & 0x1F) * 32
            } else {
                0
            },
            pal_fmt: if fmt >= 5 {
                pvr.get(PAL_RAM_CTRL) & 3
            } else {
                0
            },
        }
    }

    pub fn width(&self) -> u32 {
        8 << ((self.size >> 3) & 7)
    }
    pub fn height(&self) -> u32 {
        8 << (self.size & 7)
    }
    pub fn fmt(&self) -> u32 {
        (self.tex >> 27) & 7
    }
    pub fn vq(&self) -> bool {
        self.tex & (1 << 30) != 0
    }
    pub fn mipmapped(&self) -> bool {
        self.tex & (1 << 31) != 0 && !self.scan_order()
    }
    pub fn scan_order(&self) -> bool {
        self.fmt() < 5 && self.tex & (1 << 26) != 0
    }
    pub fn addr(&self) -> usize {
        ((self.tex & 0x1F_FFFF) << 3) as usize
    }
    /// Bytes of VRAM the texture covers (from its base address).
    pub fn span(&self) -> usize {
        let (w, h) = (self.width() as usize, self.height() as usize);
        if self.vq() {
            let idx = if self.mipmapped() {
                w * w / 3 + 2
            } else {
                w * h / 4
            };
            return 2048 + idx;
        }
        if self.stride != 0 {
            return self.stride as usize * h * 2;
        }
        let texels = if self.mipmapped() {
            w * w * 4 / 3 + 3
        } else {
            w * h
        };
        match self.fmt() {
            5 => texels.div_ceil(2),
            6 => texels,
            _ => texels * 2,
        }
    }
}

/// Morton index of (x, y) in a w x h twiddled texture (v is the low
/// bit of each pair).
#[inline]
pub fn twiddle(x: u32, y: u32, w: u32, h: u32) -> u32 {
    let m = w.min(h);
    let bits = m.trailing_zeros();
    let mut idx = 0;
    for b in 0..bits {
        idx |= ((y >> b) & 1) << (2 * b) | ((x >> b) & 1) << (2 * b + 1);
    }
    if w > h {
        idx + (x >> bits) * m * m
    } else {
        idx + (y >> bits) * m * m
    }
}

#[inline]
pub fn c1555(v: u32) -> u32 {
    let a = if v & 0x8000 != 0 { 0xFF } else { 0 };
    let r = (v >> 10) & 31;
    let g = (v >> 5) & 31;
    let b = v & 31;
    a << 24 | (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2)
}
#[inline]
pub fn c565(v: u32) -> u32 {
    let r = (v >> 11) & 31;
    let g = (v >> 5) & 63;
    let b = v & 31;
    0xFF00_0000 | (r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2)
}
#[inline]
pub fn c4444(v: u32) -> u32 {
    let a = (v >> 12) & 15;
    let r = (v >> 8) & 15;
    let g = (v >> 4) & 15;
    let b = v & 15;
    (a * 17) << 24 | (r * 17) << 16 | (g * 17) << 8 | b * 17
}

pub fn yuv(y: i32, u: i32, v: i32) -> u32 {
    let (u, v) = (u - 128, v - 128);
    let r = (y + (v * 1436 >> 10)).clamp(0, 255) as u32;
    let g = (y - ((u * 352 + v * 731) >> 10)).clamp(0, 255) as u32;
    let b = (y + (u * 1815 >> 10)).clamp(0, 255) as u32;
    0xFF00_0000 | r << 16 | g << 8 | b
}

/// Palette entry `i` as ARGB8888.
pub fn palette(pvr: &Pvr, fmt: u32, i: u32) -> u32 {
    let v = pvr.get(PALETTE + (i & 1023) * 4);
    match fmt {
        0 => c1555(v & 0xFFFF),
        1 => c565(v & 0xFFFF),
        2 => c4444(v & 0xFFFF),
        _ => v,
    }
}

#[inline]
fn rd16(vram: &[u8], a: usize) -> u32 {
    let a = a & (super::VRAM_SIZE - 2);
    u16::from_le_bytes([vram[a], vram[a + 1]]) as u32
}

/// Decode one mip level of size w x h whose data starts at `base`
/// (for VQ: the index array start; `book` = codebook start).
fn decode_level(
    key: &TexKey,
    vram: &[u8],
    pvr: &Pvr,
    base: usize,
    book: usize,
    w: u32,
    h: u32,
) -> Vec<u32> {
    let mut out = vec![0u32; (w * h) as usize];
    let fmt = key.fmt();
    let conv = |v: u32| match fmt {
        0 => c1555(v),
        1 => c565(v),
        2 => c4444(v),
        4 => 0xFF80_8080 | (v & 0xFF),
        _ => c1555(v),
    };
    let vmask = super::VRAM_SIZE - 1;
    if key.vq() {
        let (qw, qh) = ((w / 2).max(1), (h / 2).max(1));
        let texel = |x: u32, y: u32| {
            let ti = twiddle(x / 2, y / 2, qw, qh) as usize;
            let code = vram[(base + ti) & vmask] as usize;
            let k = (((x & 1) << 1) | (y & 1)) as usize;
            rd16(vram, book + code * 8 + k * 2)
        };
        for y in 0..h {
            if fmt == 3 {
                for x in (0..w).step_by(2) {
                    let (a, b) = (texel(x, y), texel(x + 1, y));
                    let (u, y0, v, y1) = (
                        (a & 0xFF) as i32,
                        (a >> 8) as i32,
                        (b & 0xFF) as i32,
                        (b >> 8) as i32,
                    );
                    out[(y * w + x) as usize] = yuv(y0, u, v);
                    if x + 1 < w {
                        out[(y * w + x + 1) as usize] = yuv(y1, u, v);
                    }
                }
            } else {
                for x in 0..w {
                    out[(y * w + x) as usize] = conv(texel(x, y));
                }
            }
        }
        return out;
    }
    match fmt {
        5 | 6 => {
            let pf = key.pal_fmt;
            let bank = if fmt == 5 {
                (key.tex >> 21) & 0x3F
            } else {
                (key.tex >> 25) & 3
            };
            for y in 0..h {
                for x in 0..w {
                    let ti = twiddle(x, y, w, h) as usize;
                    let idx = if fmt == 5 {
                        let b = vram[(base + ti / 2) & vmask];
                        (if ti & 1 == 0 { b & 15 } else { b >> 4 }) as u32 | bank << 4
                    } else {
                        vram[(base + ti) & vmask] as u32 | bank << 8
                    };
                    out[(y * w + x) as usize] = palette(pvr, pf, idx);
                }
            }
        }
        3 => {
            // YUV 4:2:2: two texels share U and V.
            for y in 0..h {
                for x in (0..w).step_by(2) {
                    let (a0, a1) = if key.scan_order() {
                        let stride = if key.stride != 0 { key.stride } else { w } as usize;
                        let p = base + (y as usize * stride + x as usize) * 2;
                        (rd16(vram, p), rd16(vram, p + 2))
                    } else {
                        (
                            rd16(vram, base + twiddle(x, y, w, h) as usize * 2),
                            rd16(vram, base + twiddle(x + 1, y, w, h) as usize * 2),
                        )
                    };
                    let (u, y0, v, y1) = (
                        (a0 & 0xFF) as i32,
                        (a0 >> 8) as i32,
                        (a1 & 0xFF) as i32,
                        (a1 >> 8) as i32,
                    );
                    out[(y * w + x) as usize] = yuv(y0, u, v);
                    if x + 1 < w {
                        out[(y * w + x + 1) as usize] = yuv(y1, u, v);
                    }
                }
            }
        }
        _ => {
            if key.scan_order() {
                let stride = if key.stride != 0 { key.stride } else { w } as usize;
                for y in 0..h {
                    let row = base + y as usize * stride * 2;
                    for x in 0..w {
                        out[(y * w + x) as usize] = conv(rd16(vram, row + x as usize * 2));
                    }
                }
            } else {
                for y in 0..h {
                    for x in 0..w {
                        out[(y * w + x) as usize] =
                            conv(rd16(vram, base + twiddle(x, y, w, h) as usize * 2));
                    }
                }
            }
        }
    }
    out
}

/// Decode a texture with all its mip levels.
pub fn decode(key: &TexKey, vram: &[u8], pvr: &Pvr) -> Texture {
    let (w, h) = (key.width(), key.height());
    let addr = key.addr();
    if !key.mipmapped() {
        let (base, book) = if key.vq() {
            (addr + 2048, addr)
        } else {
            (addr, addr)
        };
        return Texture {
            w,
            h,
            levels: vec![decode_level(key, vram, pvr, base, book, w, h)],
        };
    }
    // Mipmapped (square): levels are stored smallest first after a
    // pad, so a level of size s starts after every smaller one.
    let mut levels = Vec::new();
    let mut size = w;
    while size >= 1 {
        let smaller = (size * size - 1) / 3;
        let lv = if key.vq() {
            if size == 1 {
                // One texel: the first entry of the 1 x 1 level's code.
                let code = vram[(addr + 2048) & (super::VRAM_SIZE - 1)] as usize;
                let raw = rd16(vram, addr + code * 8);
                vec![if key.fmt() == 1 {
                    c565(raw)
                } else if key.fmt() == 2 {
                    c4444(raw)
                } else {
                    c1555(raw)
                }]
            } else {
                let base = addr + 2048 + 1 + ((size * size / 4 - 1) / 3) as usize;
                decode_level(key, vram, pvr, base, addr, size, size)
            }
        } else {
            let base = match key.fmt() {
                5 => addr + ((3 + smaller) / 2) as usize,
                6 => addr + (3 + smaller) as usize,
                _ => addr + (3 + smaller) as usize * 2,
            };
            decode_level(key, vram, pvr, base, addr, size, size)
        };
        levels.push(lv);
        size /= 2;
    }
    Texture { w, h, levels }
}

/// A content hash of a texture's VRAM (and palette for indexed ones).
pub fn content_hash(key: &TexKey, vram: &[u8], pvr: &Pvr) -> u64 {
    let start = key.addr().min(vram.len());
    let end = (start + key.span()).min(vram.len());
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let data = &vram[start..end];
    let mut chunks = data.chunks_exact(8);
    for c in &mut chunks {
        h = (h ^ u64::from_le_bytes(c.try_into().unwrap())).wrapping_mul(0x100_0000_01b3);
        h ^= h >> 29;
    }
    for &b in chunks.remainder() {
        h = (h ^ b as u64).wrapping_mul(0x100_0000_01b3);
    }
    if key.fmt() >= 5 {
        let (lo, n) = if key.fmt() == 5 {
            (((key.tex >> 21) & 0x3F) * 16, 16)
        } else {
            (((key.tex >> 25) & 3) * 256, 256)
        };
        for i in lo..lo + n {
            h = (h ^ pvr.get(PALETTE + (i & 1023) * 4) as u64).wrapping_mul(0x100_0000_01b3);
        }
    }
    h
}

/// Hash of the palette entries an indexed texture uses (0 for others).
fn palette_hash(key: &TexKey, pvr: &Pvr) -> u64 {
    if key.fmt() < 5 {
        return 0;
    }
    let (lo, n) = if key.fmt() == 5 {
        (((key.tex >> 21) & 0x3F) * 16, 16)
    } else {
        (((key.tex >> 25) & 3) * 256, 256)
    };
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for i in lo..lo + n {
        h = (h ^ pvr.get(PALETTE + (i & 1023) * 4) as u64).wrapping_mul(0x100_0000_01b3);
    }
    h
}

/// A cached texture: when it was last checked (render number and VRAM
/// tick), its content and palette hashes, the picture, and a version
/// that changes with every new decode (GPU uploads key on it).
struct Entry {
    seen: u64,
    tick: u32,
    hash: u64,
    pal: u64,
    tex: Arc<Texture>,
    version: u64,
}

/// Decoded textures by key. Once per render each used texture is
/// revalidated: its VRAM pages' write stamps (no hashing while nothing
/// was written there) and its palette entries; a written range is
/// hashed again and decoded only when the bytes really changed.
#[derive(Default)]
pub struct TexCache {
    map: HashMap<TexKey, Entry>,
    pub frame: u64,
    /// VRAM tick of the current render.
    tick: u32,
    pub decodes: u64,
    versions: u64,
    /// Bumped when the map is cleared (GPU copies are dropped too).
    pub generation: u64,
}

impl TexCache {
    /// Start a render: textures are revalidated once from now on.
    pub fn begin(&mut self, vram: &super::Vram) {
        self.frame += 1;
        self.tick = vram.next_tick();
    }

    pub fn get(&mut self, key: TexKey, vram: &super::Vram, pvr: &Pvr) -> Arc<Texture> {
        self.get_versioned(key, vram, pvr).0
    }

    /// The texture and its version number.
    pub fn get_versioned(
        &mut self,
        key: TexKey,
        vram: &super::Vram,
        pvr: &Pvr,
    ) -> (Arc<Texture>, u64) {
        let (frame, tick) = (self.frame, self.tick);
        if let Some(e) = self.map.get_mut(&key) {
            if e.seen == frame {
                return (e.tex.clone(), e.version);
            }
            e.seen = frame;
            let pal = palette_hash(&key, pvr);
            let written = vram.written_since(key.addr(), key.span(), e.tick);
            e.tick = tick;
            if !written && pal == e.pal {
                return (e.tex.clone(), e.version);
            }
            let h = content_hash(&key, vram, pvr);
            if h == e.hash && pal == e.pal {
                return (e.tex.clone(), e.version);
            }
            e.tex = Arc::new(decode(&key, vram, pvr));
            e.hash = h;
            e.pal = pal;
            self.versions += 1;
            e.version = self.versions;
            self.decodes += 1;
            return (e.tex.clone(), e.version);
        }
        let h = content_hash(&key, vram, pvr);
        let tex = Arc::new(decode(&key, vram, pvr));
        self.decodes += 1;
        if self.map.len() > 4096 {
            self.map.clear();
            self.generation += 1;
        }
        self.versions += 1;
        self.map.insert(
            key,
            Entry {
                seen: frame,
                tick,
                hash: h,
                pal: palette_hash(&key, pvr),
                tex: tex.clone(),
                version: self.versions,
            },
        );
        (tex, self.versions)
    }
}
