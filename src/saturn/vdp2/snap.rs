//! Register decoding for one line: everything the layer fetch and the
//! compositor need, as plain data (`LineSnap`). Per-line tables in VRAM
//! (line scroll, vertical cell scroll, rotation parameters, line windows,
//! line colour, back colour) are read here, so the snapshot holds the
//! line's whole state except the character / bitmap / coefficient data and
//! the colour RAM.
//!
//! Fixed point: normal scroll coordinates carry 8 fraction bits, rotation
//! coordinates 10, rotation scale factors 16.

use super::{MAX_W, RotLatch, Vdp2, reg, rgb15, vram16, vram32};

/// Vertical cell scroll entries per line (one per 8 dots, plus a spare).
pub const MAX_CELLS: usize = MAX_W / 8 + 2;

/// Per-screen settings shared by normal and rotation screens.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Attr {
    /// Priority number register (0 = hidden).
    pub prio: u8,
    /// Special priority mode (SFPRMD).
    pub spr_mode: u8,
    /// Special colour calculation mode (SFCCMD).
    pub scc_mode: u8,
    /// Special function code selected by SFSEL.
    pub sfcode: u8,
    pub cc_en: bool,
    pub ratio: u8,
    pub co_en: bool,
    pub co_sel: bool,
    pub sd_en: bool,
    pub lc_en: bool,
    /// Colour RAM address offset (3 bits, adds to colour address bits 10-8).
    pub cram_ofs: u16,
    /// Dot code 0 (palette) / MSB 0 (RGB) is transparent.
    pub transparent_code: bool,
    /// Horizontal mosaic size (1 = off).
    pub mosaic: u8,
    /// Window control slot (`Windows::ctl` index).
    pub win: u8,
}

/// How a screen's dots are stored.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Chars {
    pub bitmap: bool,
    /// 0 = 16, 1 = 256, 2 = 2048 colours, 3 = 32K RGB, 4 = 16M RGB.
    pub depth: u8,
    /// 2 x 2 cell characters.
    pub char2: bool,
    /// One-word pattern names.
    pub pn1: bool,
    /// Character number supplement mode.
    pub cnsm: bool,
    /// Pattern name supplement data (PNCN bits 9-0).
    pub supp: u16,
    pub bmp_w: u32,
    pub bmp_h: u32,
    /// Bitmap palette number (palette bits 6-4).
    pub bmp_pal: u16,
    pub bmp_pr: bool,
    pub bmp_cc: bool,
}

impl Chars {
    /// Bytes of one page of pattern names.
    pub fn page_bytes(&self) -> u32 {
        match (self.pn1, self.char2) {
            (true, false) => 0x2000,
            (true, true) => 0x800,
            (false, false) => 0x4000,
            (false, true) => 0x1000,
        }
    }

    /// Dots per side of a character.
    pub fn char_size(&self) -> u32 {
        if self.char2 { 16 } else { 8 }
    }
}

/// A normal scroll screen on this line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nbg {
    pub on: bool,
    pub attr: Attr,
    pub chars: Chars,
    /// Plane size in pages.
    pub plane_w: u32,
    pub plane_h: u32,
    /// Pattern name table address of planes A-D.
    pub maps: [u32; 4],
    pub bmp_base: u32,
    /// Map X of dot 0 and the step per dot (8 fraction bits).
    pub x0: i64,
    pub dx: i64,
    /// Map Y of this line (8 fraction bits).
    pub y: i64,
    /// Vertical cell scroll starts in the cell containing the first source dot.
    pub vcs: bool,
    pub line_y: bool,
    pub vcs_y: [i32; MAX_CELLS],
}

impl Default for Nbg {
    fn default() -> Self {
        Nbg {
            on: false,
            attr: Attr::default(),
            chars: Chars::default(),
            plane_w: 1,
            plane_h: 1,
            maps: [0; 4],
            bmp_base: 0,
            x0: 0,
            dx: 0x100,
            y: 0,
            vcs: false,
            line_y: false,
            vcs_y: [0; MAX_CELLS],
        }
    }
}

/// One rotation parameter set as it applies to this line.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RotParam {
    /// Screen coordinate terms (10 fraction bits):
    /// X = kx * (xsp + dx * h) + xp, Y = ky * (ysp + dy * h) + yp.
    pub xsp: i64,
    pub ysp: i64,
    pub dx: i64,
    pub dy: i64,
    pub xp: i64,
    pub yp: i64,
    /// Scale factors (16 fraction bits).
    pub kx: i64,
    pub ky: i64,
    /// Coefficient table address of dot 0 and per dot (10 fraction bits).
    pub ka: i64,
    pub dka: i64,
    pub coef_on: bool,
    pub coef_word1: bool,
    /// 0 = kx and ky, 1 = kx, 2 = ky, 3 = Xp.
    pub coef_mode: u8,
    /// Line colour from the coefficient data.
    pub coef_lce: bool,
    pub coef_cram: bool,
    pub coef_base: u32,
    pub plane_w: u32,
    pub plane_h: u32,
    pub maps: [u32; 16],
    /// Screen-over process (0-3) and its pattern name.
    pub over: u8,
    pub ovpn: u16,
    pub bmp_base: u32,
    /// Unrotated screen start and steps (sprite frame buffer rotation).
    pub sx: i64,
    pub sy: i64,
    pub sdx: i64,
    pub sdy: i64,
}

/// A rotation screen on this line.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rbg {
    pub on: bool,
    pub attr: Attr,
    pub chars: Chars,
    /// Rotation parameter mode (RPMD); RBG1 always uses parameter B.
    pub mode: u8,
    pub params: [RotParam; 2],
}

/// A normal window on this line: inside = `sx..=ex` when `on_line`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Win {
    pub on_line: bool,
    pub sx: u16,
    pub ex: u16,
}

/// Window slots: NBG0..NBG3, RBG0, sprite, rotation parameter, colour
/// calculation.
pub const WIN_SPRITE: usize = 5;
pub const WIN_RP: usize = 6;
pub const WIN_CC: usize = 7;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Windows {
    pub w: [Win; 2],
    /// Sprite window in use (SPWINEN).
    pub sw_on: bool,
    pub ctl: [u8; 8],
}

/// The sprite layer's settings.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spr {
    pub stype: u8,
    /// Palette and RGB data mixed (MSB = RGB).
    pub clmd: bool,
    pub win_en: bool,
    pub cc_cond: u8,
    pub cc_num: u8,
    pub prio: [u8; 8],
    pub ratio: [u8; 8],
    pub cc_en: bool,
    pub co_en: bool,
    pub co_sel: bool,
    pub lc_en: bool,
    pub cram_ofs: u16,
    /// Transparent shadow sprites enabled (TPSDSL).
    pub tp_shadow: bool,
    /// Read the frame buffer through rotation parameter A.
    pub rotate: bool,
    /// Hi-res modes: two dots per 16-bit frame buffer pixel.
    pub hires: bool,
    /// Frame buffer rotation: parameter A's unrotated start and steps
    /// (10 fraction bits).
    pub sx: i64,
    pub sy: i64,
    pub sdx: i64,
    pub sdy: i64,
}

/// Compositor settings.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Comp {
    pub cram_mode: u8,
    /// Add as is (CCMD) instead of by ratio.
    pub add: bool,
    /// Ratio from the second image (CCRTMD).
    pub ratio_second: bool,
    pub ext: bool,
    /// Hi-res / exclusive modes with colour RAM mode 1 or 2: no colour
    /// calculation over a palette-format second image (manual table 12.1).
    pub cc_rgb_only: bool,
    pub gradation: bool,
    /// Gradation screen (BOKN).
    pub grad_screen: u8,
    pub lc_cc_en: bool,
    pub lc_ratio: u8,
    pub bk_ratio: u8,
    /// Back screen colour of this line.
    pub back: u32,
    pub bk_co_en: bool,
    pub bk_co_sel: bool,
    pub bk_sd_en: bool,
    /// Line colour screen colour address of this line.
    pub lc_addr: u16,
    pub coa: [i32; 3],
    pub cob: [i32; 3],
}

/// Everything one line needs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineSnap {
    pub width: u32,
    /// Field line and V counter (frame line in double-density interlace).
    pub y: u32,
    pub v: u32,
    /// Display off: the row is black.
    pub blank: bool,
    /// Colour RAM version of the line (`Vdp2::frame_palettes`).
    pub pal_ver: u32,
    pub nbg: [Nbg; 4],
    pub rbg: [Rbg; 2],
    pub spr: Spr,
    pub win: Windows,
    pub comp: Comp,
}

impl Default for LineSnap {
    fn default() -> Self {
        LineSnap {
            width: 320,
            y: 0,
            v: 0,
            blank: false,
            pal_ver: 0,
            nbg: [Nbg::default(); 4],
            rbg: [Rbg::default(); 2],
            spr: Spr::default(),
            win: Windows::default(),
            comp: Comp::default(),
        }
    }
}

/// Sign-extend the low `bits` bits.
#[inline]
pub(crate) fn sext(v: u32, bits: u32) -> i64 {
    let s = 32 - bits;
    (((v << s) as i32) >> s) as i64
}

/// A table address register pair: ((U & 7) << 16 | L) * 2, wrapped to
/// VRAM. `lsb` keeps bit 0 of the low word (19-bit forms).
fn table_addr(u: u16, l: u16, lsb: bool) -> u32 {
    let l = if lsb { l } else { l & 0xFFFE };
    ((((u as u32) & 7) << 16 | l as u32) << 1) & 0x7FFFF
}

impl Vdp2 {
    #[inline]
    fn bit(&self, r: usize, b: usize) -> bool {
        self.r(r) >> b & 1 != 0
    }

    /// Settings of register slot `slot` (0-3 = NBG0-3, 4 = RBG0).
    fn attr(&self, slot: usize) -> Attr {
        let lo_hi = |r: usize, hi: bool, mask: u16| -> u8 {
            ((if hi { self.r(r) >> 8 } else { self.r(r) }) & mask) as u8
        };
        let (prio, ratio) = match slot {
            0 => (lo_hi(reg::PRINA, false, 7), lo_hi(reg::CCRNA, false, 0x1F)),
            1 => (lo_hi(reg::PRINA, true, 7), lo_hi(reg::CCRNA, true, 0x1F)),
            2 => (lo_hi(reg::PRINB, false, 7), lo_hi(reg::CCRNB, false, 0x1F)),
            3 => (lo_hi(reg::PRINB, true, 7), lo_hi(reg::CCRNB, true, 0x1F)),
            _ => (lo_hi(reg::PRIR, false, 7), lo_hi(reg::CCRR, false, 0x1F)),
        };
        let cram_ofs = if slot < 4 {
            (self.r(reg::CRAOFA) >> (4 * slot)) & 7
        } else {
            self.r(reg::CRAOFB) & 7
        };
        let sfcode = if self.bit(reg::SFSEL, slot) {
            (self.r(reg::SFCODE) >> 8) as u8
        } else {
            self.r(reg::SFCODE) as u8
        };
        let mosaic = if self.bit(reg::MZCTL, slot) {
            ((self.r(reg::MZCTL) >> 8) & 0xF) as u8 + 1
        } else {
            1
        };
        Attr {
            prio,
            spr_mode: ((self.r(reg::SFPRMD) >> (2 * slot)) & 3) as u8,
            scc_mode: ((self.r(reg::SFCCMD) >> (2 * slot)) & 3) as u8,
            sfcode,
            cc_en: self.bit(reg::CCCTL, slot),
            ratio,
            co_en: self.bit(reg::CLOFEN, slot),
            co_sel: self.bit(reg::CLOFSL, slot),
            sd_en: self.bit(reg::SDCTL, slot),
            lc_en: self.bit(reg::LNCLEN, slot),
            cram_ofs,
            transparent_code: !self.bit(reg::BGON, 8 + slot),
            mosaic,
            win: slot as u8,
        }
    }

    /// Character / bitmap settings of register slot `slot`.
    fn chars(&self, slot: usize) -> Chars {
        let cha = self.r(reg::CHCTLA);
        let chb = self.r(reg::CHCTLB);
        let (depth, bitmap, char2, bmsz, bmp) = match slot {
            0 => (
                (cha >> 4) & 7,
                cha & 2 != 0,
                cha & 1 != 0,
                (cha >> 2) & 3,
                self.r(reg::BMPNA),
            ),
            1 => (
                (cha >> 12) & 3,
                cha & 0x200 != 0,
                cha & 0x100 != 0,
                (cha >> 10) & 3,
                self.r(reg::BMPNA) >> 8,
            ),
            2 => ((chb >> 1) & 1, false, chb & 1 != 0, 0, 0),
            3 => ((chb >> 5) & 1, false, chb & 0x10 != 0, 0, 0),
            _ => (
                (chb >> 12) & 7,
                chb & 0x200 != 0,
                chb & 0x100 != 0,
                (chb >> 10) & 1,
                self.r(reg::BMPNB),
            ),
        };
        let pncn = if slot < 4 {
            self.r(reg::PNCN0 + 2 * slot)
        } else {
            self.r(reg::PNCR)
        };
        let (bmp_w, bmp_h) = if slot == 4 {
            (512, if bmsz & 1 != 0 { 512 } else { 256 })
        } else {
            (
                if bmsz & 2 != 0 { 1024 } else { 512 },
                if bmsz & 1 != 0 { 512 } else { 256 },
            )
        };
        Chars {
            bitmap,
            depth: depth.min(4) as u8,
            char2,
            pn1: pncn & 0x8000 != 0,
            cnsm: pncn & 0x4000 != 0,
            supp: pncn & 0x3FF,
            bmp_w,
            bmp_h,
            bmp_pal: (bmp & 7) << 4,
            bmp_pr: bmp & 0x20 != 0,
            bmp_cc: bmp & 0x10 != 0,
        }
    }

    /// Plane size field (2 bits) to pages across / down.
    fn plane_pages(code: u16) -> (u32, u32) {
        (1 + (code & 1) as u32, 1 + ((code >> 1) & 1) as u32)
    }

    fn plane_lead(mpof: u16, mp: u16, chars: &Chars, pw: u32, ph: u32) -> u32 {
        let mask = (pw - 1) | ((ph - 1) << 1);
        let v = (((mpof as u32) << 6) | (mp as u32 & 0x3F)) & !mask;
        v.wrapping_mul(chars.page_bytes()) & 0x7FFFF
    }

    fn snap_nbg(&self, slot: usize, on: bool, v: u32, dd: bool, w: u32, n: &mut Nbg) {
        n.on = on;
        if !on {
            return;
        }
        n.attr = self.attr(slot);
        n.chars = self.chars(slot);
        let (pw, ph) = Self::plane_pages((self.r(reg::PLSZ) >> (2 * slot)) & 3);
        n.plane_w = pw;
        n.plane_h = ph;
        let mpof = (self.r(reg::MPOFN) >> (4 * slot)) & 7;
        for i in 0..4 {
            let r = self.r(reg::MPABN0 + slot * 4 + (i / 2) * 2);
            let mp = if i % 2 == 0 {
                r & 0x3F
            } else {
                (r >> 8) & 0x3F
            };
            n.maps[i] = Self::plane_lead(mpof, mp, &n.chars, pw, ph);
        }
        n.bmp_base = (mpof as u32 * 0x20000) & 0x7FFFF;
        // Vertical mosaic: sizes count field lines (frame lines x2 in
        // double density).
        let mosaic_on = self.bit(reg::MZCTL, slot);
        let mzv = if mosaic_on {
            (((self.r(reg::MZCTL) >> 12) & 0xF) as u32 + 1) * if dd { 2 } else { 1 }
        } else {
            1
        };
        let vm = v - v % mzv;
        n.vcs = false;
        n.line_y = false;
        if slot >= 2 {
            let b = reg::SCXN2 + 4 * (slot - 2);
            n.x0 = ((self.r(b) & 0x7FF) as i64) << 8;
            n.dx = 0x100;
            n.y = (((self.r(b + 2) & 0x7FF) as i64) << 8) + ((vm as i64) << 8);
            return;
        }
        let b = if slot == 0 { reg::SCXIN0 } else { reg::SCXIN1 };
        let fix = |i: usize, imask: u16| -> i64 {
            (((self.r(b + i) & imask) as i64) << 8) | (self.r(b + i + 2) >> 8) as i64
        };
        let scx = fix(0, 0x7FF);
        let scy = fix(4, 0x7FF);
        let zx = fix(8, 7);
        let zy = fix(12, 7);
        let scr = self.r(reg::SCRCTL) >> (8 * slot);
        let (lscx, lscy, lzmx) = (scr & 2 != 0, scr & 4 != 0, scr & 8 != 0);
        n.line_y = lscy;
        let lss = ((scr >> 4) & 3) as u32;
        let count = lscx as u32 + lscy as u32 + lzmx as u32;
        if count > 0 {
            let ra = reg::LSTA0U + 4 * slot;
            let base = table_addr(self.r(ra), self.r(ra + 2), false);
            let e = v >> lss;
            let mut a = base.wrapping_add(e * 4 * count);
            let mut next = || {
                let r = vram32(&self.vram[..], a);
                a = a.wrapping_add(4);
                r
            };
            let lsx = if lscx {
                ((next() >> 8) & 0x7FFFF) as i64
            } else {
                0
            };
            let lsy = if lscy {
                ((next() >> 8) & 0x7FFFF) as i64
            } else {
                0
            };
            let lz = if lzmx {
                ((next() >> 8) & 0x7FF) as i64
            } else {
                zx
            };
            n.x0 = scx + lsx;
            n.dx = lz;
            n.y = if lscy {
                scy + lsy + zy * (v - (e << lss)) as i64
            } else {
                scy + zy * vm as i64
            };
        } else {
            n.x0 = scx;
            n.dx = zx;
            n.y = scy + zy * vm as i64;
        }
        // Vertical cell scroll (not with mosaic).
        if scr & 1 != 0 && !mosaic_on {
            n.vcs = true;
            let both = self.r(reg::SCRCTL) & 0x0101 == 0x0101;
            let (stride, first) = if both { (8, 4 * slot as u32) } else { (4, 0) };
            let base = table_addr(self.r(reg::VCSTAU), self.r(reg::VCSTAU + 2), false);
            // A partially visible first cell also exposes a cell on the right.
            let phase = (n.x0 >> 8) as usize & 7;
            let cells = (w as usize + phase).div_ceil(8).min(MAX_CELLS);
            for c in 0..cells {
                let r = vram32(&self.vram[..], base + first + c as u32 * stride);
                n.vcs_y[c] = ((r >> 8) & 0x7FFFF) as i32;
            }
        }
    }

    /// Read rotation parameter table `which` (0 = A, 1 = B) for line `v`,
    /// latching the start values the read control register asks for.
    fn rot_param(&mut self, which: usize, v: u32, chars: &Chars, p: &mut RotParam) {
        let rpta = table_addr(self.r(reg::RPTAU), self.r(reg::RPTAU + 2), false);
        let base = ((rpta & !0x83) | ((which as u32) << 7)) & 0x7FFFF;
        let vram = &self.vram[..];
        let d32 = |o: u32| vram32(vram, base + o);
        let d16 = |o: u32| vram16(vram, base + o) as u32;
        let xst = sext(d32(0x00) >> 6, 23);
        let yst = sext(d32(0x04) >> 6, 23);
        let zst = sext(d32(0x08) >> 6, 23);
        let dxst = sext(d32(0x0C) >> 6, 13);
        let dyst = sext(d32(0x10) >> 6, 13);
        let dx = sext(d32(0x14) >> 6, 13);
        let dy = sext(d32(0x18) >> 6, 13);
        let m: [i64; 6] = std::array::from_fn(|k| sext(d32(0x1C + 4 * k as u32) >> 6, 14));
        let px = sext(d16(0x34), 14);
        let py = sext(d16(0x36), 14);
        let pz = sext(d16(0x38), 14);
        let cx = sext(d16(0x3C), 14);
        let cy = sext(d16(0x3E), 14);
        let cz = sext(d16(0x40), 14);
        let mx = sext(d32(0x44) >> 6, 24);
        let my = sext(d32(0x48) >> 6, 24);
        let kx = sext(d32(0x4C), 24);
        let ky = sext(d32(0x50), 24);
        let kast = (d32(0x54) >> 6) as i64;
        let dkast = sext(d32(0x58) >> 6, 20);
        let dkax = sext(d32(0x5C) >> 6, 20);

        // RPRCTL: a set bit reads the start value on this line and clears.
        // The frame's first line reads every start value; later lines
        // read the ones the RPRCTL bits ask for (Panzer Dragoon writes
        // RPRCTL = 0 every frame: its start values came from nowhere).
        let asked = (self.r(reg::RPRCTL) >> (8 * which)) & 7;
        let ctl = if self.rot[which].first { 7 } else { asked };
        self.rot[which].first = false;
        let vi = v as i64;
        let l: &mut RotLatch = &mut self.rot[which];
        if ctl & 1 != 0 {
            l.xst = xst;
            l.vx = vi;
        }
        if ctl & 2 != 0 {
            l.yst = yst;
            l.vy = vi;
        }
        if ctl & 4 != 0 {
            l.ka = kast;
            l.vk = vi;
        }
        let l = *l;
        if asked != 0 {
            self.regs[reg::RPRCTL >> 1] &= !(7u16 << (8 * which));
        }
        let xs = l.xst + dxst * (vi - l.vx);
        let ys = l.yst + dyst * (vi - l.vy);
        let [a, b, c, d, e, f] = m;
        p.xsp = (a * (xs - (px << 10)) + b * (ys - (py << 10)) + c * (zst - (pz << 10))) >> 10;
        p.ysp = (d * (xs - (px << 10)) + e * (ys - (py << 10)) + f * (zst - (pz << 10))) >> 10;
        p.xp = (a * (px - cx) + b * (py - cy) + c * (pz - cz)) + ((cx << 10) + mx);
        p.yp = (d * (px - cx) + e * (py - cy) + f * (pz - cz)) + ((cy << 10) + my);
        p.dx = (a * dx + b * dy) >> 10;
        p.dy = (d * dx + e * dy) >> 10;
        p.kx = kx;
        p.ky = ky;
        p.ka = l.ka + dkast * (vi - l.vk);
        p.dka = dkax;
        p.sx = xs;
        p.sy = ys;
        p.sdx = dx;
        p.sdy = dy;

        let kt = self.r(reg::KTCTL) >> (8 * which);
        p.coef_on = kt & 1 != 0;
        p.coef_word1 = kt & 2 != 0;
        p.coef_mode = ((kt >> 2) & 3) as u8;
        p.coef_lce = kt & 0x10 != 0 && !p.coef_word1;
        p.coef_cram = self.r(reg::RAMCTL) & 0x8000 != 0;
        let aos = ((self.r(reg::KTAOF) >> (8 * which)) & 7) as u32;
        p.coef_base = if p.coef_word1 {
            aos * 0x20000
        } else {
            (aos & 3) * 0x40000
        } & 0x7FFFF;

        let plsz = self.r(reg::PLSZ) >> (8 + 4 * which);
        let (pw, ph) = Self::plane_pages(plsz & 3);
        p.plane_w = pw;
        p.plane_h = ph;
        p.over = ((plsz >> 2) & 3) as u8;
        p.ovpn = self.r(reg::OVPNRA + 2 * which);
        let mpof = (self.r(reg::MPOFR) >> (4 * which)) & 7;
        let mr = if which == 0 { reg::MPABRA } else { reg::MPABRB };
        for i in 0..16 {
            let r = self.r(mr + (i / 2) * 2);
            let mp = if i % 2 == 0 {
                r & 0x3F
            } else {
                (r >> 8) & 0x3F
            };
            p.maps[i] = Self::plane_lead(mpof, mp, chars, pw, ph);
        }
        p.bmp_base = (mpof as u32 * 0x20000) & 0x7FFFF;
    }

    /// Window coordinate register value to dots of the current mode.
    fn win_x(&self, r: u16, end: bool) -> u16 {
        match self.hreso() {
            0 | 1 => (r >> 1) & 0x1FF,
            2 | 3 => r & 0x3FF,
            4 | 5 => r & 0x1FF,
            _ => ((r & 0x1FF) << 1) | end as u16,
        }
    }

    fn snap_windows(&self, y: u32, v: u32, s: &mut Windows) {
        let dd = self.double_density();
        for i in 0..2 {
            let b = reg::WPSX0 + 8 * i;
            let wy = |r: u16| -> u32 {
                if dd {
                    ((r >> 1) & 0xFF) as u32
                } else {
                    (r & 0x1FF) as u32
                }
            };
            let sy = wy(self.r(b + 2));
            let ey = wy(self.r(b + 6));
            let (mut sx, mut ex) = (
                self.win_x(self.r(b), false),
                self.win_x(self.r(b + 4), true),
            );
            let lw = reg::LWTA0U + 4 * i;
            let mut empty = false;
            if self.r(lw) & 0x8000 != 0 {
                let a = table_addr(self.r(lw), self.r(lw + 2), false) + v * 4;
                let rs = vram16(&self.vram[..], a);
                let re = vram16(&self.vram[..], a + 2);
                // A negative end (Panzer Dragoon Saga writes 0xFFFE) leaves
                // the line outside the window; the 10 coordinate bits alone
                // read it as the right edge and the line came out inside.
                empty = (re as i16) < 0 || (re as i16) < (rs as i16);
                sx = if (rs as i16) < 0 {
                    0
                } else {
                    self.win_x(rs & 0x3FF, false)
                };
                ex = self.win_x(re & 0x3FF, true);
            }
            s.w[i] = Win {
                on_line: !empty && sy <= ey && y >= sy && y <= ey && sx <= ex,
                sx,
                ex,
            };
        }
        s.sw_on = self.r(reg::SPCTL) & 0x10 != 0;
        let a = self.r(reg::WCTLA);
        let b = self.r(reg::WCTLA + 2);
        let c = self.r(reg::WCTLA + 4);
        let d = self.r(reg::WCTLA + 6);
        s.ctl = [
            a as u8,
            (a >> 8) as u8,
            b as u8,
            (b >> 8) as u8,
            c as u8,
            (c >> 8) as u8,
            d as u8,
            (d >> 8) as u8,
        ];
    }

    /// Decode the registers for field line `y` into `s`.
    pub(crate) fn build_snap(&mut self, y: u32, spr_rotate: bool, s: &mut LineSnap) {
        let w = self.hres();
        let dd = self.double_density();
        let v = self.frame_row(y);
        s.width = w;
        s.y = y;
        s.v = v;
        let bgon = self.r(reg::BGON);
        let r0 = bgon & 0x10 != 0;
        let r1 = r0 && bgon & 0x20 != 0;
        let cha = self.r(reg::CHCTLA);
        let d0 = (cha >> 4) & 7;
        let d1 = (cha >> 12) & 3;
        let mut non = [bgon & 1 != 0, bgon & 2 != 0, bgon & 4 != 0, bgon & 8 != 0];
        if r1 {
            non = [false; 4];
        }
        // Screens that lose their VRAM access to a wider one.
        if d0 == 2 || d0 == 3 {
            non[2] = false;
        }
        if d0 >= 4 {
            non[1] = false;
            non[2] = false;
            non[3] = false;
        }
        if d1 >= 2 {
            non[3] = false;
        }
        let zm = self.r(reg::ZMCTL);
        for (i, dn) in [(0usize, d0), (1, d1)] {
            let z = (zm >> (8 * i)) & 3;
            if (z & 2 != 0 && dn == 0) || (z != 0 && dn == 1) {
                non[2 + i] = false;
            }
        }
        for i in 0..4 {
            let mut n = s.nbg[i];
            self.snap_nbg(i, non[i], v, dd, w, &mut n);
            s.nbg[i] = n;
        }

        // Rotation screens.
        let need_rot = r0 || spr_rotate;
        let rpmd = (self.r(reg::RPMD) & 3) as u8;
        s.rbg[0].on = r0;
        s.rbg[1].on = r1;
        if need_rot {
            let c0 = self.chars(4);
            let mut c1 = self.chars(0);
            c1.bitmap = false;
            let mut pa = RotParam::default();
            let mut pb = RotParam::default();
            self.rot_param(0, v, &c0, &mut pa);
            self.rot_param(1, v, &c0, &mut pb);
            if r0 {
                s.rbg[0].attr = self.attr(4);
                s.rbg[0].chars = c0;
                s.rbg[0].mode = if r1 { 0 } else { rpmd };
                s.rbg[0].params = [pa, pb];
            }
            if r1 {
                // RBG1: parameter B, with NBG0's character settings.
                let mut pb1 = RotParam::default();
                self.rot_param_b_reuse(&pb, &c1, &mut pb1);
                s.rbg[1].attr = self.attr(0);
                s.rbg[1].chars = c1;
                s.rbg[1].mode = 1;
                s.rbg[1].params = [pa, pb1];
            }
            s.spr.sx = pa.sx;
            s.spr.sy = pa.sy;
            s.spr.sdx = pa.sdx;
            s.spr.sdy = pa.sdy;
        }

        // Sprite layer.
        let spctl = self.r(reg::SPCTL);
        let sp = &mut s.spr;
        sp.stype = (spctl & 0xF) as u8;
        sp.clmd = spctl & 0x20 != 0;
        sp.win_en = spctl & 0x10 != 0;
        sp.cc_cond = ((spctl >> 12) & 3) as u8;
        sp.cc_num = ((spctl >> 8) & 7) as u8;
        for i in 0..8 {
            let sh = 8 * (i & 1);
            sp.prio[i] = ((self.r(reg::PRISA + (i / 2) * 2) >> sh) & 7) as u8;
            sp.ratio[i] = ((self.r(reg::CCRSA + (i / 2) * 2) >> sh) & 0x1F) as u8;
        }
        sp.cc_en = self.bit(reg::CCCTL, 6);
        sp.co_en = self.bit(reg::CLOFEN, 6);
        sp.co_sel = self.bit(reg::CLOFSL, 6);
        sp.lc_en = self.bit(reg::LNCLEN, 5);
        sp.cram_ofs = (self.r(reg::CRAOFB) >> 4) & 7;
        sp.tp_shadow = self.bit(reg::SDCTL, 8);
        sp.rotate = spr_rotate;
        sp.hires = self.hreso() & 2 != 0;

        let mut win = s.win;
        self.snap_windows(y, v, &mut win);
        s.win = win;

        // Compositor.
        let cc = self.r(reg::CCCTL);
        let c = &mut s.comp;
        c.cram_mode = self.cram_mode();
        let normal = self.hreso() < 2;
        c.add = cc & 0x100 != 0;
        c.ratio_second = cc & 0x200 != 0;
        c.gradation = cc & 0x8000 != 0 && normal;
        c.grad_screen = ((cc >> 12) & 7) as u8;
        c.ext = cc & 0x400 != 0 && !c.gradation && normal;
        c.cc_rgb_only = !normal && c.cram_mode != 0;
        c.lc_cc_en = cc & 0x20 != 0;
        let ccrlb = self.r(reg::CCRLB);
        c.lc_ratio = (ccrlb & 0x1F) as u8;
        c.bk_ratio = ((ccrlb >> 8) & 0x1F) as u8;
        let bu = self.r(reg::BKTAU);
        let ba = table_addr(bu, self.r(reg::BKTAU + 2), true);
        let bi = if bu & 0x8000 != 0 { v } else { 0 };
        c.back = rgb15(vram16(&self.vram[..], ba + 2 * bi) as u32);
        c.bk_co_en = self.bit(reg::CLOFEN, 5);
        c.bk_co_sel = self.bit(reg::CLOFSL, 5);
        c.bk_sd_en = self.bit(reg::SDCTL, 5);
        let lu = self.r(reg::LCTAU);
        let la = table_addr(lu, self.r(reg::LCTAU + 2), true);
        let li = if lu & 0x8000 != 0 { v } else { 0 };
        c.lc_addr = vram16(&self.vram[..], la + 2 * li) & 0x7FF;
        for i in 0..3 {
            c.coa[i] = sext((self.r(reg::COAR + 2 * i) & 0x1FF) as u32, 9) as i32;
            c.cob[i] = sext((self.r(reg::COAR + 6 + 2 * i) & 0x1FF) as u32, 9) as i32;
        }
    }

    /// Parameter B's line values with plane addresses recomputed for a
    /// screen with other character settings (RBG1 uses NBG0's).
    fn rot_param_b_reuse(&self, pb: &RotParam, chars: &Chars, out: &mut RotParam) {
        *out = *pb;
        let mpof = (self.r(reg::MPOFR) >> 4) & 7;
        for i in 0..16 {
            let r = self.r(reg::MPABRB + (i / 2) * 2);
            let mp = if i % 2 == 0 {
                r & 0x3F
            } else {
                (r >> 8) & 0x3F
            };
            out.maps[i] = Self::plane_lead(mpof, mp, chars, pb.plane_w, pb.plane_h);
        }
    }
}
