//! VDP2: the Saturn's background processor. Four normal scroll screens
//! (NBG0-3), two rotation screens (RBG0 / RBG1), the line colour and back
//! screens, and the compositor that stacks them with the VDP1 frame buffer
//! (the sprite layer): priorities, colour calculation, colour offset,
//! shadow and windows.
//!
//! A line is drawn in two steps. `snap` decodes the registers and the
//! per-line tables in VRAM (line scroll, vertical cell scroll, rotation
//! parameters, line windows, line / back colour) into a plain `LineSnap`;
//! `layer` and `compose` then build the line from that snapshot plus VRAM /
//! CRAM and the sprite frame buffer alone. The snapshot is the whole state a
//! line needs, so another backend can consume it the same way.
//!
//! Address map seen by the bus (`off` = SH-2 address - 0x05E00000):
//! 0x000000-0x07FFFF VRAM (mirrored to 0x0FFFFF), 0x100000-0x100FFF colour
//! RAM (mirrored to 0x17FFFF), 0x180000-0x18011F registers.

mod compose;
mod layer;
pub mod snap;

#[cfg(test)]
pub(crate) mod tests;

use aruan_snap::{Reader, Writer};

pub use snap::LineSnap;

pub const VRAM_SIZE: usize = 0x80000;
pub const CRAM_SIZE: usize = 0x1000;
/// Register file: 0x180000-0x18011F, in 16-bit words.
const REG_WORDS: usize = 0x90;
/// The widest line (704-dot modes).
pub const MAX_W: usize = 704;

// Register byte offsets (from 0x180000).
pub(crate) mod reg {
    pub const TVMD: usize = 0x00;
    pub const EXTEN: usize = 0x02;
    pub const TVSTAT: usize = 0x04;
    pub const VRSIZE: usize = 0x06;
    pub const HCNT: usize = 0x08;
    pub const VCNT: usize = 0x0A;
    pub const RAMCTL: usize = 0x0E;
    pub const BGON: usize = 0x20;
    pub const MZCTL: usize = 0x22;
    pub const SFSEL: usize = 0x24;
    pub const SFCODE: usize = 0x26;
    pub const CHCTLA: usize = 0x28;
    pub const CHCTLB: usize = 0x2A;
    pub const BMPNA: usize = 0x2C;
    pub const BMPNB: usize = 0x2E;
    pub const PNCN0: usize = 0x30;
    pub const PNCR: usize = 0x38;
    pub const PLSZ: usize = 0x3A;
    pub const MPOFN: usize = 0x3C;
    pub const MPOFR: usize = 0x3E;
    pub const MPABN0: usize = 0x40;
    pub const MPABRA: usize = 0x50;
    pub const MPABRB: usize = 0x60;
    pub const SCXIN0: usize = 0x70;
    pub const SCXIN1: usize = 0x80;
    pub const SCXN2: usize = 0x90;
    pub const ZMCTL: usize = 0x98;
    pub const SCRCTL: usize = 0x9A;
    pub const VCSTAU: usize = 0x9C;
    pub const LSTA0U: usize = 0xA0;
    pub const LCTAU: usize = 0xA8;
    pub const BKTAU: usize = 0xAC;
    pub const RPMD: usize = 0xB0;
    pub const RPRCTL: usize = 0xB2;
    pub const KTCTL: usize = 0xB4;
    pub const KTAOF: usize = 0xB6;
    pub const OVPNRA: usize = 0xB8;
    pub const RPTAU: usize = 0xBC;
    pub const WPSX0: usize = 0xC0;
    pub const WCTLA: usize = 0xD0;
    pub const LWTA0U: usize = 0xD8;
    pub const SPCTL: usize = 0xE0;
    pub const SDCTL: usize = 0xE2;
    pub const CRAOFA: usize = 0xE4;
    pub const CRAOFB: usize = 0xE6;
    pub const LNCLEN: usize = 0xE8;
    pub const SFPRMD: usize = 0xEA;
    pub const CCCTL: usize = 0xEC;
    pub const SFCCMD: usize = 0xEE;
    pub const PRISA: usize = 0xF0;
    pub const PRINA: usize = 0xF8;
    pub const PRINB: usize = 0xFA;
    pub const PRIR: usize = 0xFC;
    pub const CCRSA: usize = 0x100;
    pub const CCRNA: usize = 0x108;
    pub const CCRNB: usize = 0x10A;
    pub const CCRR: usize = 0x10C;
    pub const CCRLB: usize = 0x10E;
    pub const CLOFEN: usize = 0x110;
    pub const CLOFSL: usize = 0x112;
    pub const COAR: usize = 0x114;
}

/// The VDP1 frame buffer being displayed (the sprite layer's source).
pub struct SpriteFb<'a> {
    /// 256 KiB, big-endian 16-bit words.
    pub fb: &'a [u8],
    /// Pixels per line: 512 (16-bit) or 1024 (8-bit).
    pub width: usize,
    pub bits8: bool,
    /// Rotation frame buffer modes: read through rotation parameter A.
    pub rotate: bool,
}

impl SpriteFb<'_> {
    /// No sprites (an empty frame buffer).
    pub fn none() -> SpriteFb<'static> {
        SpriteFb {
            fb: &[],
            width: 512,
            bits8: false,
            rotate: false,
        }
    }
}

/// Rotation start values latched from the parameter table (read when the
/// RPRCTL bits ask for it) and the line they were read on.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct RotLatch {
    pub xst: i64,
    pub yst: i64,
    pub ka: i64,
    pub vx: i64,
    pub vy: i64,
    pub vk: i64,
    /// The next read is the frame's first: every start value is read.
    pub first: bool,
}

pub struct Vdp2 {
    pub vram: Box<[u8; VRAM_SIZE]>,
    pub cram: Box<[u8; CRAM_SIZE]>,
    /// Colour RAM decoded for the current mode (0x00RRGGBB | MSB << 24),
    /// kept up to date by every colour RAM write.
    palette: Box<[u32; 2048]>,
    regs: [u16; REG_WORDS],
    pal: bool,
    line: u32,
    dot: u32,
    vblank: bool,
    hblank: bool,
    odd: bool,
    hcnt: u16,
    vcnt: u16,
    rot: [RotLatch; 2],
    out: Vec<u32>,
    out_w: usize,
    out_h: usize,
    /// Scratch for one line (not state).
    work: Box<layer::Work>,
    /// The snapshot of every picture row as last drawn (for another
    /// renderer); `software` off = `draw_line` only snapshots.
    snaps: Vec<LineSnap>,
    software: bool,
    /// The decoded colour RAM of every version the frame's lines used
    /// (2048 words each; `LineSnap::pal_ver` indexes them): colour RAM
    /// written between lines (raster palette effects) gets a new version.
    pals: Vec<u32>,
    pal_dirty: bool,
    pal_new_frame: bool,
}

impl Default for Vdp2 {
    fn default() -> Self {
        Self::new()
    }
}

fn boxed<const N: usize>() -> Box<[u8; N]> {
    vec![0u8; N].into_boxed_slice().try_into().unwrap()
}

#[inline]
pub(crate) fn be16(m: &[u8], a: usize) -> u16 {
    u16::from_be_bytes([m[a], m[a + 1]])
}

#[inline]
pub(crate) fn be32(m: &[u8], a: usize) -> u32 {
    u32::from_be_bytes([m[a], m[a + 1], m[a + 2], m[a + 3]])
}

/// 16-bit VRAM word at any (wrapped, even) address.
#[inline]
pub(crate) fn vram16(vram: &[u8], a: u32) -> u16 {
    be16(vram, (a & 0x7FFFE) as usize)
}

/// 32-bit VRAM value at any (wrapped, even) address.
#[inline]
pub(crate) fn vram32(vram: &[u8], a: u32) -> u32 {
    ((vram16(vram, a) as u32) << 16) | vram16(vram, a.wrapping_add(2)) as u32
}

/// RGB 5:5:5 (blue high) to 0x00RRGGBB.
#[inline]
pub(crate) fn rgb15(w: u32) -> u32 {
    let r = (w & 0x1F) << 3;
    let g = ((w >> 5) & 0x1F) << 3;
    let b = ((w >> 10) & 0x1F) << 3;
    (r << 16) | (g << 8) | b
}

/// RGB 8:8:8 (blue in bits 23-16) to 0x00RRGGBB.
#[inline]
pub(crate) fn rgb24(w: u32) -> u32 {
    let r = w & 0xFF;
    let g = (w >> 8) & 0xFF;
    let b = (w >> 16) & 0xFF;
    (r << 16) | (g << 8) | b
}

/// Colour RAM lookup: (0x00RRGGBB, MSB) for an 11-bit colour address,
/// in the given colour RAM mode.
#[inline]
pub(crate) fn cram_color(cram: &[u8], mode: u8, idx: u32) -> (u32, bool) {
    match mode {
        0 => {
            let w = be16(cram, ((idx & 0x3FF) * 2) as usize) as u32;
            (rgb15(w), w & 0x8000 != 0)
        }
        2 | 3 => {
            let w = be32(cram, ((idx & 0x3FF) * 4) as usize);
            (rgb24(w), w & 0x8000_0000 != 0)
        }
        _ => {
            let w = be16(cram, ((idx & 0x7FF) * 2) as usize) as u32;
            (rgb15(w), w & 0x8000 != 0)
        }
    }
}

impl Vdp2 {
    pub fn new() -> Vdp2 {
        Vdp2 {
            vram: boxed(),
            cram: boxed(),
            palette: vec![0u32; 2048].into_boxed_slice().try_into().unwrap(),
            regs: [0; REG_WORDS],
            pal: false,
            line: 0,
            dot: 0,
            vblank: false,
            hblank: false,
            odd: true,
            hcnt: 0,
            vcnt: 0,
            rot: [RotLatch {
                first: true,
                ..RotLatch::default()
            }; 2],
            out: vec![0; 320 * 224],
            out_w: 320,
            out_h: 224,
            work: Box::default(),
            snaps: Vec::new(),
            software: true,
            pals: Vec::new(),
            pal_dirty: true,
            pal_new_frame: true,
        }
    }

    /// Register word at a byte offset.
    #[inline]
    pub(crate) fn r(&self, off: usize) -> u16 {
        self.regs[off >> 1]
    }

    pub(crate) fn cram_mode(&self) -> u8 {
        ((self.r(reg::RAMCTL) >> 12) & 3) as u8
    }

    // ---- display mode ----

    pub fn pal(&self) -> bool {
        self.pal
    }

    pub fn set_pal(&mut self, pal: bool) {
        self.pal = pal;
    }

    /// TVMD HRESO (0-7).
    pub(crate) fn hreso(&self) -> u8 {
        (self.r(reg::TVMD) & 7) as u8
    }

    /// Exclusive monitor modes (HRESO bit 2): 480 progressive lines.
    pub(crate) fn exclusive(&self) -> bool {
        self.hreso() & 4 != 0
    }

    pub fn hres(&self) -> u32 {
        match self.hreso() & 3 {
            0 => 320,
            1 => 352,
            2 => 640,
            _ => 704,
        }
    }

    pub fn active_lines(&self) -> u32 {
        if self.exclusive() {
            return 480;
        }
        match (self.r(reg::TVMD) >> 4) & 3 {
            0 => 224,
            2 if self.pal => 256,
            _ => 240,
        }
    }

    pub fn total_lines(&self) -> u32 {
        if self.pal { 313 } else { 263 }
    }

    pub fn interlace(&self) -> u8 {
        match (self.r(reg::TVMD) >> 6) & 3 {
            2 => 2,
            3 => 3,
            _ => 0,
        }
    }

    /// Double-density interlace: each field draws every other line of a
    /// picture twice as tall.
    pub(crate) fn double_density(&self) -> bool {
        self.interlace() == 3 && !self.exclusive()
    }

    pub fn display_on(&self) -> bool {
        self.r(reg::TVMD) & 0x8000 != 0
    }

    pub fn set_counters(&mut self, line: u32, dot: u32, vblank: bool, hblank: bool, odd: bool) {
        self.line = line;
        self.dot = dot;
        self.vblank = vblank;
        self.hblank = hblank;
        self.odd = odd;
    }

    /// The picture row a field line lands on.
    pub(crate) fn frame_row(&self, y: u32) -> u32 {
        if self.double_density() {
            2 * y + (!self.odd) as u32
        } else {
            y
        }
    }

    fn latch_counters(&mut self) {
        let d = self.dot;
        self.hcnt = (match self.hreso() {
            0 | 1 => d << 1,
            2 | 3 => d,
            4 | 5 => d,
            _ => d >> 1,
        } & 0x3FF) as u16;
        self.vcnt = (if self.double_density() {
            (self.line << 1) | (!self.odd) as u32
        } else {
            self.line
        } & 0x3FF) as u16;
    }

    // ---- bus ----

    pub fn read8(&mut self, off: u32) -> u8 {
        match off & 0x1F_FFFF {
            0x00_0000..=0x0F_FFFF => self.vram[(off & 0x7FFFF) as usize],
            0x10_0000..=0x17_FFFF => self.cram[(off & 0xFFF) as usize],
            _ => {
                let w = self.read16(off & !1);
                if off & 1 == 0 {
                    (w >> 8) as u8
                } else {
                    w as u8
                }
            }
        }
    }

    pub fn read16(&mut self, off: u32) -> u16 {
        match off & 0x1F_FFFF {
            0x00_0000..=0x0F_FFFF => be16(&self.vram[..], (off & 0x7FFFE) as usize),
            0x10_0000..=0x17_FFFF => be16(&self.cram[..], (off & 0xFFE) as usize),
            _ => self.reg_read((off & 0x1FE) as usize),
        }
    }

    pub fn write8(&mut self, off: u32, v: u8) {
        match off & 0x1F_FFFF {
            0x00_0000..=0x0F_FFFF => self.vram[(off & 0x7FFFF) as usize] = v,
            0x10_0000..=0x17_FFFF => self.cram_write8((off & 0xFFF) as usize, v),
            _ => {
                let a = (off & 0x1FE) as usize;
                if a >= REG_WORDS * 2 {
                    return;
                }
                let old = self.regs[a >> 1];
                let w = if off & 1 == 0 {
                    (old & 0x00FF) | ((v as u16) << 8)
                } else {
                    (old & 0xFF00) | v as u16
                };
                self.reg_write(a, w);
            }
        }
    }

    pub fn write16(&mut self, off: u32, v: u16) {
        match off & 0x1F_FFFF {
            0x00_0000..=0x0F_FFFF => {
                let a = (off & 0x7FFFE) as usize;
                self.vram[a..a + 2].copy_from_slice(&v.to_be_bytes());
            }
            0x10_0000..=0x17_FFFF => {
                let a = (off & 0xFFE) as usize;
                self.cram_write8(a, (v >> 8) as u8);
                self.cram_write8(a + 1, v as u8);
            }
            _ => self.reg_write((off & 0x1FE) as usize, v),
        }
    }

    /// Colour RAM byte write. In mode 0 the first half is copied into the
    /// second half as it is written.
    fn cram_write8(&mut self, a: usize, v: u8) {
        self.cram[a] = v;
        if self.cram_mode() == 0 && a < 0x800 {
            self.cram[a + 0x800] = v;
        }
        self.pal_update(a);
        self.pal_dirty = true;
    }

    fn pal_entry(&self, i: usize) -> u32 {
        let (c, msb) = cram_color(&self.cram[..], self.cram_mode(), i as u32);
        c | if msb { layer::PAL_MSB } else { 0 }
    }

    /// Refresh the decoded colours that colour RAM byte `a` feeds.
    fn pal_update(&mut self, a: usize) {
        match self.cram_mode() {
            0 => {
                let k = (a / 2) & 0x3FF;
                self.palette[k] = self.pal_entry(k);
                self.palette[k + 0x400] = self.palette[k];
            }
            1 => {
                let k = (a / 2) & 0x7FF;
                self.palette[k] = self.pal_entry(k);
            }
            _ => {
                let k = (a / 4) & 0x3FF;
                self.palette[k] = self.pal_entry(k);
                self.palette[k + 0x400] = self.palette[k];
            }
        }
    }

    /// Decode the whole colour RAM again (after a mode change, a state
    /// load, or direct writes to `cram`).
    pub fn refresh_palette(&mut self) {
        for i in 0..2048 {
            self.palette[i] = self.pal_entry(i);
        }
        self.pal_dirty = true;
    }

    /// The colour RAM version for the line being drawn.
    fn line_palette(&mut self) -> u32 {
        const MAX_VERSIONS: usize = 256;
        if self.pal_new_frame {
            self.pal_new_frame = false;
            self.pals.clear();
            self.pal_dirty = true;
            // Rows kept from the other field use the frame's first colours.
            for s in &mut self.snaps {
                s.pal_ver = 0;
            }
        }
        if self.pal_dirty || self.pals.is_empty() {
            self.pal_dirty = false;
            if self.pals.len() >= MAX_VERSIONS * 2048 {
                let n = self.pals.len();
                self.pals.truncate(n - 2048);
            }
            self.pals.extend_from_slice(&self.palette[..]);
        }
        (self.pals.len() / 2048 - 1) as u32
    }

    /// Every colour RAM version the frame's lines used, decoded (2048
    /// words each, `LineSnap::pal_ver` picks one).
    pub fn frame_palettes(&self) -> &[u32] {
        if self.pals.is_empty() {
            &self.palette[..]
        } else {
            &self.pals
        }
    }

    fn reg_read(&mut self, a: usize) -> u16 {
        match a {
            reg::EXTEN => {
                // EXLTEN = 0: reading this register latches the HV counter.
                if self.r(reg::EXTEN) & 0x200 == 0 {
                    self.latch_counters();
                }
                self.r(reg::EXTEN)
            }
            reg::TVSTAT => {
                let odd = self.interlace() == 0 || self.odd;
                ((self.vblank as u16) << 3)
                    | ((self.hblank as u16) << 2)
                    | ((odd as u16) << 1)
                    | self.pal as u16
            }
            // 4 Mbit VRAM, version 0.
            reg::VRSIZE => 0,
            reg::HCNT => self.hcnt,
            reg::VCNT => self.vcnt,
            // The manual calls most registers write-only, but games read
            // them back to change a few bits (Panzer Dragoon reads TVMD and
            // writes it back with its resolution bits changed: a read of 0
            // cleared DISP and the screen stayed black). Reads return what
            // was written.
            _ => self.r(a),
        }
    }

    fn reg_write(&mut self, a: usize, v: u16) {
        if a >= REG_WORDS * 2 {
            return;
        }
        match a {
            reg::TVSTAT | reg::VRSIZE | reg::HCNT | reg::VCNT => {}
            reg::RAMCTL => {
                let old = self.cram_mode();
                self.regs[a >> 1] = v;
                if self.cram_mode() != old {
                    self.refresh_palette();
                }
            }
            _ => self.regs[a >> 1] = v,
        }
    }

    // ---- drawing ----

    /// Draw visible field line `y` with the registers as they are now.
    pub fn draw_line(&mut self, y: u32, sprite: &SpriteFb) {
        if y >= self.active_lines() {
            return;
        }
        let w = self.hres() as usize;
        let h = (self.active_lines() * if self.double_density() { 2 } else { 1 }) as usize;
        if w != self.out_w || h != self.out_h {
            self.out_w = w;
            self.out_h = h;
            self.out = vec![0; w * h];
        }
        let row = self.frame_row(y) as usize;
        if row >= h {
            return;
        }
        if self.snaps.len() != h {
            self.snaps.resize(
                h,
                LineSnap {
                    blank: true,
                    ..LineSnap::default()
                },
            );
        }
        if !self.display_on() {
            self.out[row * w..row * w + w].fill(0);
            self.snaps[row] = LineSnap {
                width: w as u32,
                y,
                v: row as u32,
                blank: true,
                ..LineSnap::default()
            };
            return;
        }
        let mut work = std::mem::take(&mut self.work);
        let mut sn = work.snap;
        self.build_snap(y, sprite.rotate, &mut sn);
        sn.blank = false;
        sn.pal_ver = self.line_palette();
        work.snap = sn;
        self.snaps[row] = sn;
        if !self.software {
            self.work = work;
            return;
        }
        let m = layer::Mem {
            vram: &self.vram[..],
            cram: &self.cram[..],
            pal: &self.palette[..],
        };
        layer::render_line(&sn, &m, sprite, &mut work);
        self.out[row * w..row * w + w].copy_from_slice(&work.line[..w]);
        self.work = work;
    }

    /// Finish the picture. Fields are woven into the picture as they are
    /// drawn; this restarts the per-frame rotation line count.
    pub fn end_frame(&mut self) {
        self.pal_new_frame = true;
        for l in &mut self.rot {
            l.vx = 0;
            l.vy = 0;
            l.vk = 0;
            l.first = true;
        }
    }

    /// Software rendering on (default) or off; off, `draw_line` only
    /// records the line's snapshot (another renderer draws the picture
    /// from `frame_snaps`) and `framebuffer` is not updated.
    pub fn set_software(&mut self, on: bool) {
        self.software = on;
    }

    pub fn software(&self) -> bool {
        self.software
    }

    /// The snapshot of every picture row (`framebuffer` height rows; rows
    /// not drawn yet are blank). In double-density interlace the rows of
    /// the other field keep their last snapshot, like the picture.
    pub fn frame_snaps(&self) -> &[LineSnap] {
        &self.snaps
    }

    /// A copy of `frame_snaps`, for handing to another thread.
    pub fn take_frame_snaps(&mut self) -> Vec<LineSnap> {
        self.snaps.clone()
    }

    /// The colour RAM decoded for the current mode (0x00RRGGBB, bit 24 =
    /// MSB), 2048 entries.
    pub fn palette(&self) -> &[u32] {
        &self.palette[..]
    }

    /// Picture size in dots (width, rows).
    pub fn picture_size(&self) -> (usize, usize) {
        let w = self.hres() as usize;
        let h = (self.active_lines() * if self.double_density() { 2 } else { 1 }) as usize;
        (w, h)
    }

    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        (&self.out, self.out_w, self.out_h)
    }

    // ---- savestate ----

    pub fn save(&self, w: &mut Writer) {
        w.bytes(&self.vram[..]);
        w.bytes(&self.cram[..]);
        w.u16s(&self.regs);
        w.bool(self.pal);
        w.u32(self.line);
        w.u32(self.dot);
        w.bool(self.vblank);
        w.bool(self.hblank);
        w.bool(self.odd);
        w.u16(self.hcnt);
        w.u16(self.vcnt);
        for l in &self.rot {
            for v in [l.xst, l.yst, l.ka, l.vx, l.vy, l.vk] {
                w.u64(v as u64);
            }
            w.bool(l.first);
        }
        w.u32(self.out_w as u32);
        w.u32(self.out_h as u32);
        w.u32s(&self.out);
    }

    pub fn load(&mut self, r: &mut Reader) -> aruan_snap::Result<()> {
        r.bytes_into(&mut self.vram[..])?;
        r.bytes_into(&mut self.cram[..])?;
        let regs = r.u16s()?;
        if regs.len() != REG_WORDS {
            return Err("vdp2: register file size mismatch".into());
        }
        self.regs.copy_from_slice(&regs);
        self.pal = r.bool()?;
        self.line = r.u32()?;
        self.dot = r.u32()?;
        self.vblank = r.bool()?;
        self.hblank = r.bool()?;
        self.odd = r.bool()?;
        self.hcnt = r.u16()?;
        self.vcnt = r.u16()?;
        for l in &mut self.rot {
            l.xst = r.u64()? as i64;
            l.yst = r.u64()? as i64;
            l.ka = r.u64()? as i64;
            l.vx = r.u64()? as i64;
            l.vy = r.u64()? as i64;
            l.vk = r.u64()? as i64;
            l.first = r.bool()?;
        }
        let w = r.u32()? as usize;
        let h = r.u32()? as usize;
        let out = r.u32s()?;
        if out.len() != w * h || w > MAX_W || h > 1024 {
            return Err("vdp2: picture size mismatch".into());
        }
        self.out_w = w;
        self.out_h = h;
        self.out = out;
        self.refresh_palette();
        Ok(())
    }

    // ---- debugging ----

    pub fn debug_report(&self) -> String {
        use std::fmt::Write as _;
        let mut s = String::new();
        let names = ["NBG0", "NBG1", "NBG2", "NBG3", "RBG0", "RBG1"];
        let _ = writeln!(
            s,
            "VDP2: {}x{} {} interlace={} display={} cram mode={}",
            self.hres(),
            self.active_lines(),
            if self.pal { "PAL" } else { "NTSC" },
            self.interlace(),
            self.display_on(),
            self.cram_mode()
        );
        let mut snapv = self.clone_for_debug();
        let mut sn = LineSnap::default();
        snapv.build_snap(0, false, &mut sn);
        for (i, n) in sn.nbg.iter().enumerate() {
            if n.on {
                let _ = writeln!(
                    s,
                    "  {}: {} depth={} prio={} ofs={} x0={:#x} dx={:#x} y={:#x}",
                    names[i],
                    if n.chars.bitmap { "bitmap" } else { "cells" },
                    n.chars.depth,
                    n.attr.prio,
                    n.attr.cram_ofs,
                    n.x0,
                    n.dx,
                    n.y
                );
            }
        }
        for (i, rb) in sn.rbg.iter().enumerate() {
            if rb.on {
                let _ = writeln!(
                    s,
                    "  {}: {} depth={} prio={} mode={}",
                    names[4 + i],
                    if rb.chars.bitmap { "bitmap" } else { "cells" },
                    rb.chars.depth,
                    rb.attr.prio,
                    rb.mode
                );
            }
        }
        let _ = writeln!(
            s,
            "  sprite type={} prios={:?} ccctl={:#06x} sdctl={:#06x} lnclen={:#06x} clofen={:#06x}",
            sn.spr.stype,
            sn.spr.prio,
            self.r(reg::CCCTL),
            self.r(reg::SDCTL),
            self.r(reg::LNCLEN),
            self.r(reg::CLOFEN)
        );
        let _ = write!(s, "  regs:");
        for (i, v) in self.regs.iter().enumerate() {
            if i % 16 == 0 {
                let _ = write!(s, "\n   {:03X}:", i * 2);
            }
            let _ = write!(s, " {v:04X}");
        }
        s.push('\n');
        s
    }

    fn clone_for_debug(&self) -> Vdp2 {
        Vdp2 {
            vram: self.vram.clone(),
            cram: self.cram.clone(),
            palette: self.palette.clone(),
            regs: self.regs,
            pal: self.pal,
            line: self.line,
            dot: self.dot,
            vblank: self.vblank,
            hblank: self.hblank,
            odd: self.odd,
            hcnt: self.hcnt,
            vcnt: self.vcnt,
            rot: self.rot,
            out: Vec::new(),
            out_w: self.out_w,
            out_h: self.out_h,
            work: Box::default(),
            snaps: Vec::new(),
            software: true,
            pals: Vec::new(),
            pal_dirty: true,
            pal_new_frame: true,
        }
    }

    /// Each scroll screen drawn alone over the whole field with the current
    /// registers (transparent = black), and the colour RAM as a grid.
    pub fn debug_views(&self) -> Vec<(&'static str, usize, usize, Vec<u32>)> {
        let names = ["nbg0", "nbg1", "nbg2", "nbg3", "rbg0", "rbg1"];
        let w = self.hres() as usize;
        let h = self.active_lines() as usize;
        let mut v = self.clone_for_debug();
        let mut views: Vec<Vec<u32>> = vec![vec![0; w * h]; 6];
        let mut work: Box<layer::Work> = Box::default();
        for y in 0..h {
            v.build_snap(y as u32, false, &mut work.snap);
            let sn = work.snap.clone();
            for (i, view) in views.iter_mut().enumerate() {
                let m = layer::Mem {
                    vram: &v.vram[..],
                    cram: &v.cram[..],
                    pal: &v.palette[..],
                };
                if layer::draw_layer(&sn, i, &m, &mut work) {
                    for x in 0..w {
                        let p = work.layers[i][x];
                        view[y * w + x] = if p.prio != 0 { p.rgb } else { 0 };
                    }
                }
            }
        }
        let mut out: Vec<(&'static str, usize, usize, Vec<u32>)> = views
            .into_iter()
            .enumerate()
            .map(|(i, p)| (names[i], w, h, p))
            .collect();
        // Colour RAM: 32 colours per row, 8x8 blocks.
        let mode = self.cram_mode();
        let n = if mode == 1 { 2048 } else { 1024 };
        let (cw, ch) = (32 * 8, n / 32 * 8);
        let mut pic = vec![0u32; cw * ch];
        for i in 0..n {
            let (c, _) = cram_color(&self.cram[..], mode, i as u32);
            let (bx, by) = ((i % 32) * 8, (i / 32) * 8);
            for yy in 0..8 {
                for xx in 0..8 {
                    pic[(by + yy) * cw + bx + xx] = c;
                }
            }
        }
        out.push(("cram", cw, ch, pic));
        out
    }
}
