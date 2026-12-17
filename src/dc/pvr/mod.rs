//! PowerVR2 (CLX2) graphics: registers, video timing (SPG), the
//! picture output from the frame buffer, the tile accelerator (`ta`),
//! texture decoding (`tex`) and the renderers (`soft`, and `gpu` with
//! the `host-gpu` feature).

#[cfg(feature = "host-gpu")]
pub mod gpu;
pub mod regs;
pub mod soft;
pub mod ta;
pub mod tex;
pub mod yuv;

use aruan_snap::{Reader, Result, Writer};

use regs::*;

/// Base VRAM size (NAOMI has twice this), kept in the 64-bit (texture) address layout.
pub const VRAM_SIZE: usize = 8 << 20;
pub const VRAM_MASK: u32 = VRAM_SIZE as u32 - 1;

/// A 32-bit-area VRAM address (frame buffers, parameter buffers) to its
/// place in the 64-bit layout: the two 4 MiB banks interleave by 32-bit
/// word.
#[inline]
pub fn vram32(a: u32) -> usize {
    let a = a & VRAM_MASK;
    ((((a & 0x3F_FFFC) << 1) | ((a >> 20) & 4) | (a & 3)) & VRAM_MASK) as usize
}

/// NAOMI has another pair of banks above the first 8 MiB.
#[inline]
pub(super) fn area32(a: u32, mask: u32) -> usize {
    vram32(a) | (a & mask & 0x0080_0000) as usize
}

/// Log2 of the page size VRAM writes are tracked in.
pub const PAGE_SHIFT: u32 = 10;

/// Something VRAM bytes can be stored into: the tracked `Vram`, or a
/// plain byte slice (tests).
pub trait VramWrite {
    fn mask(&self) -> u32 {
        VRAM_MASK
    }

    fn put(&mut self, i: usize, b: &[u8]);
}

impl VramWrite for [u8] {
    #[inline]
    fn mask(&self) -> u32 {
        self.len() as u32 - 1
    }

    #[inline]
    fn put(&mut self, i: usize, b: &[u8]) {
        self[i..i + b.len()].copy_from_slice(b);
    }
}

/// Video memory (64-bit layout) with a write stamp per 1 KiB page, so
/// the texture caches know which textures may have changed without
/// hashing their contents every render. All writes go through `put`
/// (there is no mutable slice access), so none can be missed.
#[derive(Clone)]
pub struct Vram {
    data: Vec<u8>,
    stamp: Vec<u32>,
    tick: std::cell::Cell<u32>,
}

impl Default for Vram {
    fn default() -> Self {
        Self::new()
    }
}

impl std::ops::Deref for Vram {
    type Target = [u8];
    #[inline]
    fn deref(&self) -> &[u8] {
        &self.data
    }
}

impl VramWrite for Vram {
    #[inline]
    fn mask(&self) -> u32 {
        self.data.len() as u32 - 1
    }

    #[inline]
    fn put(&mut self, i: usize, b: &[u8]) {
        let t = self.tick.get();
        self.stamp[i >> PAGE_SHIFT] = t;
        self.stamp[(i + b.len() - 1) >> PAGE_SHIFT] = t;
        self.data[i..i + b.len()].copy_from_slice(b);
    }
}

impl Vram {
    pub fn new() -> Vram {
        Vram {
            data: vec![0; VRAM_SIZE],
            stamp: vec![0; VRAM_SIZE >> PAGE_SHIFT],
            tick: std::cell::Cell::new(1),
        }
    }

    pub(super) fn expand(&mut self) {
        self.data.resize(2 * VRAM_SIZE, 0);
        self.stamp.resize(self.data.len() >> PAGE_SHIFT, 0);
    }

    /// Replace the whole contents (savestates); every page counts as
    /// written.
    pub fn load(&mut self, data: &[u8]) {
        // Legacy NAOMI states stored a single mirrored 8 MiB window.
        if self.data.len() == 2 * VRAM_SIZE && data.len() == VRAM_SIZE {
            self.data[..VRAM_SIZE].copy_from_slice(data);
            self.data[VRAM_SIZE..].copy_from_slice(data);
        } else {
            self.data.copy_from_slice(data);
        }
        let t = self.tick.get();
        self.stamp.fill(t);
    }

    /// Start a new period: returns the current tick; later writes carry
    /// a larger one.
    pub fn next_tick(&self) -> u32 {
        let t = self.tick.get();
        self.tick.set(t + 1);
        t
    }

    /// True when a byte of `start..start + len` was written after
    /// `tick` was handed out by `next_tick`.
    pub fn written_since(&self, start: usize, len: usize, tick: u32) -> bool {
        if len == 0 {
            return false;
        }
        let a = (start >> PAGE_SHIFT).min(self.stamp.len() - 1);
        let b = ((start + len - 1) >> PAGE_SHIFT).min(self.stamp.len() - 1);
        self.stamp[a..=b].iter().any(|&s| s > tick)
    }
}

#[inline]
pub fn rd32_area32(vram: &[u8], a: u32) -> u32 {
    let i = area32(a, vram.mask());
    u32::from_le_bytes(vram[i..i + 4].try_into().unwrap())
}

#[inline]
pub fn wr32_area32<V: VramWrite + ?Sized>(vram: &mut V, a: u32, v: u32) {
    vram.put(area32(a, vram.mask()), &v.to_le_bytes());
}

#[inline]
pub fn rd16_area32(vram: &[u8], a: u32) -> u16 {
    let i = area32(a, vram.mask());
    u16::from_le_bytes([vram[i], vram[i + 1]])
}

#[inline]
pub fn wr16_area32<V: VramWrite + ?Sized>(vram: &mut V, a: u32, v: u16) {
    vram.put(area32(a, vram.mask()), &v.to_le_bytes());
}

pub struct Pvr {
    /// 0x005F8000-0x005F9FFF by word.
    pub regs: Vec<u32>,
    /// Current line within the field and field number.
    pub line: u32,
    pub field: u32,
    pub ta: ta::Ta,
    pub renders: u64,
    /// The last render's target (FB_W_SOF1) and size, for the GPU path.
    pub last_render: Option<(u32, u32, u32)>,
    /// The software renderer's texture cache. One per machine: its
    /// entries are validated against THIS machine's VRAM write stamps; a
    /// process-wide cache let a machine take another one's texture (a
    /// stamp from a different VRAM says nothing), so a render depended
    /// on what other machines in the process had drawn before.
    pub soft_tex: std::sync::Mutex<tex::TexCache>,
}

impl Default for Pvr {
    fn default() -> Self {
        Self::new()
    }
}

impl Pvr {
    pub fn new() -> Pvr {
        let mut p = Pvr {
            regs: vec![0; 0x800],
            line: 0,
            field: 0,
            ta: ta::Ta::new(),
            renders: 0,
            last_render: None,
            soft_tex: Default::default(),
        };
        p.reset();
        p
    }

    pub fn reset(&mut self) {
        self.regs.fill(0);
        self.set(ID, 0x17FD_11DB);
        self.set(REVISION, 0x11);
        // A 640 x 480 VGA picture until the program sets its own mode.
        self.set(SPG_LOAD, 0x020C_0359);
        self.set(SPG_HBLANK, 0x007E_0345);
        self.set(SPG_VBLANK, 0x0028_0208);
        self.set(SPG_VBLANK_INT, 0x0015_0104);
        self.set(SPG_HBLANK_INT, 0x0345_0000);
        self.set(SPG_WIDTH, 0x03F1_933F);
        self.set(FB_R_CTRL, 0x0080_0005);
        self.set(FB_R_SIZE, 0x1DF2_7D3F);
        self.set(VO_STARTX, 0xA8);
        self.set(VO_STARTY, 0x0028_0028);
        // Punch-through reference at power-on: only fully opaque texels
        // pass until a program sets its own. Soul Calibur never writes
        // it; with 0 every transparent texel of its text (palette entry
        // 0 = alpha 0) was drawn, a black box around every caption.
        self.set(PT_ALPHA_REF, 0xFF);
        self.line = 0;
        self.field = 0;
    }

    #[inline]
    pub fn get(&self, off: u32) -> u32 {
        self.regs[(off as usize >> 2) & 0x7FF]
    }

    #[inline]
    pub fn set(&mut self, off: u32, v: u32) {
        self.regs[(off as usize >> 2) & 0x7FF] = v;
    }

    pub fn interlaced(&self) -> bool {
        self.get(SPG_CONTROL) & 0x10 != 0
    }

    /// Lines in the current field.
    pub fn lines(&self) -> u32 {
        let v = ((self.get(SPG_LOAD) >> 16) & 0x3FF) + 1;
        if self.interlaced() {
            if self.field & 1 == 0 {
                v / 2
            } else {
                v - v / 2
            }
        } else {
            v
        }
        .max(16)
    }

    /// SH-4 clocks per line (200 MHz CPU; 27 MHz or 13.5 MHz dots).
    pub fn line_cycles(&self) -> u64 {
        let h = ((self.get(SPG_LOAD) & 0x3FF) + 1) as u64;
        let fast = self.get(FB_R_CTRL) & (1 << 23) != 0;
        let c = if fast { h * 200 / 27 } else { h * 400 / 27 };
        c.max(1000)
    }

    pub fn refresh_rate(&self) -> f64 {
        let v = ((self.get(SPG_LOAD) >> 16) & 0x3FF) + 1;
        let per_field = if self.interlaced() {
            v as f64 / 2.0
        } else {
            v as f64
        };
        200e6 / (self.line_cycles() as f64 * per_field)
    }

    /// SPG_STATUS: line, field, blank and sync flags.
    pub fn status(&self) -> u32 {
        let vb = self.get(SPG_VBLANK);
        let (start, end) = (vb & 0x3FF, (vb >> 16) & 0x3FF);
        let blank = if start < end {
            self.line >= start && self.line < end
        } else {
            self.line >= start || self.line < end
        };
        let vsync = self.line < 3;
        (self.line & 0x3FF) | (self.field & 1) << 10 | (blank as u32) << 11 | (vsync as u32) << 13
    }

    /// VO_CONTROL bit 3: the video output is blanked (border colour).
    pub fn blanked(&self) -> bool {
        self.get(VO_CONTROL) & 8 != 0
    }

    /// The size of the picture the video output shows (`picture`).
    pub fn picture_size(&self) -> (usize, usize) {
        let ctrl = self.get(FB_R_CTRL);
        if ctrl & 1 == 0 {
            return (640, 480);
        }
        let size = self.get(FB_R_SIZE);
        let bpp = [2u32, 2, 3, 4][((ctrl >> 2) & 3) as usize];
        let words = (size & 0x3FF) + 1;
        let lines = ((size >> 10) & 0x3FF) + 1;
        let w = (words * 4 / bpp).clamp(1, 1280) as usize;
        let h = if self.interlaced() { lines * 2 } else { lines }.clamp(1, 1200) as usize;
        (w, h)
    }

    /// The picture the video output shows: pixels 0x00RRGGBB.
    pub fn picture(&self, vram: &[u8], out: &mut Vec<u32>) -> (usize, usize) {
        let ctrl = self.get(FB_R_CTRL);
        let size = self.get(FB_R_SIZE);
        if ctrl & 1 == 0 {
            out.clear();
            out.resize(640 * 480, 0);
            return (640, 480);
        }
        let depth = (ctrl >> 2) & 3;
        let bpp = [2u32, 2, 3, 4][depth as usize];
        let words = (size & 0x3FF) + 1;
        let lines = ((size >> 10) & 0x3FF) + 1;
        let modulus = ((size >> 20) & 0x3FF) as i32 - 1;
        let w = (words * 4 / bpp).clamp(1, 1280) as usize;
        let interlaced = self.interlaced();
        let h = if interlaced { lines * 2 } else { lines }.clamp(1, 1200) as usize;
        let line_bytes = words * 4;
        let stride = (line_bytes as i32 + modulus * 4) as u32;
        let (sof1, sof2) = (self.get(FB_R_SOF1), self.get(FB_R_SOF2));
        out.clear();
        if self.blanked() {
            // The video output shows the border colour only. Games blank
            // it while the frame buffer holds nothing yet (Giga Wing 2,
            // Ready 2 Rumble and Star Wars Racer showed stale VRAM).
            out.resize(w * h, self.get(VO_BORDER_COL) & 0xFF_FFFF);
            return (w, h);
        }
        out.resize(w * h, 0);
        let concat = (ctrl >> 4) & 7;
        for y in 0..h {
            let (base, row) = if interlaced {
                (if y & 1 == 0 { sof1 } else { sof2 }, y as u32 / 2)
            } else {
                (sof1, y as u32)
            };
            let mut a = base.wrapping_add(row * stride);
            let o = &mut out[y * w..y * w + w];
            match depth {
                0 | 1 => {
                    for px in o.iter_mut() {
                        let v = rd16_area32(vram, a) as u32;
                        *px = if depth == 0 {
                            let (r, g, b) = ((v >> 10) & 31, (v >> 5) & 31, v & 31);
                            (r << 19 | concat << 16) | (g << 11 | concat << 8) | (b << 3 | concat)
                        } else {
                            let (r, g, b) = ((v >> 11) & 31, (v >> 5) & 63, v & 31);
                            (r << 19 | concat << 16)
                                | (g << 10 | (concat & 3) << 8)
                                | (b << 3 | concat)
                        };
                        a = a.wrapping_add(2);
                    }
                }
                2 => {
                    for px in o.iter_mut() {
                        let i = |k: u32| vram[area32(a.wrapping_add(k), vram.mask())] as u32;
                        *px = i(2) << 16 | i(1) << 8 | i(0);
                        a = a.wrapping_add(3);
                    }
                }
                _ => {
                    for px in o.iter_mut() {
                        *px = rd32_area32(vram, a) & 0xFF_FFFF;
                        a = a.wrapping_add(4);
                    }
                }
            }
        }
        (w, h)
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32s(&self.regs);
        w.u32(self.line);
        w.u32(self.field);
        w.u64(self.renders);
        self.ta.save(w);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let regs = r.u32s()?;
        if regs.len() != 0x800 {
            return Err("PVR registers".into());
        }
        self.regs = regs;
        self.line = r.u32()?;
        self.field = r.u32()?;
        self.renders = r.u64()?;
        self.ta.load(r)?;
        self.last_render = None;
        Ok(())
    }
}
