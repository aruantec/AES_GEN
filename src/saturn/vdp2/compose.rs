//! The priority / colour calculation / colour offset / shadow stage: per
//! dot, the visible screens are ordered by priority number (sprite, RBG0,
//! NBG0 / RBG1, NBG1, NBG2, NBG3 on ties) above the back screen, the line
//! colour screen may be inserted as the second image, the top two (three /
//! four with extended calculation) are mixed, the colour offset of the top
//! screen is added, and shadows halve the result.

use super::layer::{F_CC, F_RGB, PAL_MSB, S_CC, S_RGB, S_SELF_SHADOW, S_SHADOW, S_WIN, Work};
use super::snap::{LineSnap, WIN_CC, WIN_SPRITE, Windows};

const SRC_SPRITE: u8 = 6;
const SRC_LINE: u8 = 7;
const SRC_BACK: u8 = 8;

/// Whether dot `x` is in the window-enabled area of window control byte
/// `ctl` (W0 / W1 / sprite window, combined by OR or AND).
#[inline]
pub fn window_area(w: &Windows, ctl: u8, x: u16, sw_bit: bool) -> bool {
    let and = ctl & 0x80 != 0;
    let mut any = false;
    let mut acc = and;
    let mut add = |inside: bool, outside_sel: bool| {
        let v = inside ^ outside_sel;
        any = true;
        acc = if and { acc && v } else { acc || v };
    };
    for (i, win) in w.w.iter().enumerate() {
        let sh = 2 * i as u8;
        if ctl & (2 << sh) != 0 {
            let inside = win.on_line && x >= win.sx && x <= win.ex;
            add(inside, ctl & (1 << sh) != 0);
        }
    }
    if ctl & 0x20 != 0 && w.sw_on {
        add(sw_bit, ctl & 0x10 != 0);
    }
    if !any {
        return and;
    }
    acc
}

#[derive(Clone, Copy, Debug, Default)]
struct Img {
    rgb: u32,
    src: u8,
    prio: u8,
    cc: bool,
    rgbfmt: bool,
    ratio: u8,
}

/// Rank among equal priority numbers (lower = in front).
#[inline]
fn rank(src: u8) -> u8 {
    match src {
        SRC_SPRITE => 0,
        4 => 1,
        0 | 5 => 2,
        1 => 3,
        2 => 4,
        3 => 5,
        _ => 6,
    }
}

#[inline]
fn avg(a: u32, b: u32) -> u32 {
    ((a >> 1) & 0x7F7F7F) + ((b >> 1) & 0x7F7F7F) + (a & b & 0x010101)
}

#[inline]
fn chan(c: u32, s: u32) -> i32 {
    ((c >> s) & 0xFF) as i32
}

#[inline]
fn pack(r: i32, g: i32, b: i32) -> u32 {
    ((r.clamp(0, 255) as u32) << 16) | ((g.clamp(0, 255) as u32) << 8) | b.clamp(0, 255) as u32
}

/// Mix by ratio `r` (0-31): top : second = 31 - r : 1 + r.
#[inline]
fn blend(top: u32, sec: u32, r: u8) -> u32 {
    let wt = 31 - r.min(31) as i32;
    let ws = 32 - wt;
    let m = |s| (chan(top, s) * wt + chan(sec, s) * ws) >> 5;
    pack(m(16), m(8), m(0))
}

#[inline]
fn add_sat(a: u32, b: u32) -> u32 {
    pack(
        chan(a, 16) + chan(b, 16),
        chan(a, 8) + chan(b, 8),
        chan(a, 0) + chan(b, 0),
    )
}

#[inline]
fn offset(c: u32, o: &[i32; 3]) -> u32 {
    pack(chan(c, 16) + o[0], chan(c, 8) + o[1], chan(c, 0) + o[2])
}

pub fn compose(s: &LineSnap, pal: &[u32], on: &[bool; 6], work: &mut Work) {
    let w = s.width as usize;
    let comp = &s.comp;
    let mode = comp.cram_mode;
    // Per-screen settings by source id: (colour offset on, offset B,
    // shadow on, line colour insertion) and colour calculation ratio.
    let attrs: [(bool, bool, bool, bool); 9] = std::array::from_fn(|src| match src {
        0..=3 => {
            let a = &s.nbg[src].attr;
            (a.co_en, a.co_sel, a.sd_en, a.lc_en)
        }
        4 | 5 => {
            let a = &s.rbg[src - 4].attr;
            (a.co_en, a.co_sel, a.sd_en, a.lc_en)
        }
        6 => (s.spr.co_en, s.spr.co_sel, false, s.spr.lc_en),
        _ => (comp.bk_co_en, comp.bk_co_sel, comp.bk_sd_en, false),
    });
    let ratios: [u8; 9] = std::array::from_fn(|src| match src {
        0..=3 => s.nbg[src].attr.ratio,
        4 | 5 => s.rbg[src - 4].attr.ratio,
        7 => comp.lc_ratio,
        _ => comp.bk_ratio,
    });
    let attr = |src: u8| attrs[src as usize];
    let ratio_of = |src: u8| ratios[src as usize];
    let win_slot = |src: u8| -> usize {
        match src {
            0..=4 => src as usize,
            5 => 0,
            _ => WIN_SPRITE,
        }
    };
    let back = Img {
        rgb: comp.back,
        src: SRC_BACK,
        prio: 0,
        cc: false,
        rgbfmt: true,
        ratio: comp.bk_ratio,
    };
    let grad_src = match comp.grad_screen {
        0 => Some(SRC_SPRITE),
        1 => Some(4),
        2 => Some(if on[5] { 5 } else { 0 }),
        4 => Some(1),
        5 => Some(2),
        6 => Some(3),
        _ => None,
    };
    // Window control slots that can cut anything on this line.
    let win_live: [bool; 8] = std::array::from_fn(|i| s.win.ctl[i] != 0);
    let layers_on: Vec<u8> = (0..6u8).filter(|&l| on[l as usize]).collect();
    for x in 0..w {
        let sp = work.spr[x];
        let sw = sp.flags & S_WIN != 0;
        let win_ok = |src: u8| {
            let slot = win_slot(src);
            !win_live[slot] || !window_area(&s.win, s.win.ctl[slot], x as u16, sw)
        };
        // The four front-most screens: sort key = priority, then rank.
        let mut best = [(0u8, SRC_BACK); 4];
        let mut n = 0usize;
        let mut push = |prio: u8, src: u8| {
            let key = (prio << 3) | (7 - rank(src));
            let mut i = n.min(4);
            while i > 0 && best[i - 1].0 < key {
                if i < 4 {
                    best[i] = best[i - 1];
                }
                i -= 1;
            }
            if i < 4 {
                best[i] = (key, src);
            }
            n += 1;
        };
        if sp.prio != 0 && sp.flags & S_SHADOW == 0 && win_ok(SRC_SPRITE) {
            push(sp.prio, SRC_SPRITE);
        }
        for &l in &layers_on {
            let p = work.layers[l as usize][x];
            if p.prio != 0 && win_ok(l) {
                push(p.prio, l);
            }
        }
        let n = n.min(4);
        let mut imgs = [back; 4];
        for i in 0..n {
            let src = best[i].1;
            imgs[i] = if src == SRC_SPRITE {
                Img {
                    rgb: sp.rgb,
                    src,
                    prio: sp.prio,
                    cc: sp.flags & S_CC != 0,
                    rgbfmt: sp.flags & S_RGB != 0,
                    ratio: sp.ratio,
                }
            } else {
                let p = work.layers[src as usize][x];
                Img {
                    rgb: p.rgb,
                    src,
                    prio: p.prio,
                    cc: p.flags & F_CC != 0,
                    rgbfmt: p.flags & F_RGB != 0,
                    ratio: ratio_of(src),
                }
            };
        }
        let top = imgs[0];
        // Line colour screen inserted under a top screen that asks for it.
        if n > 0 && attr(top.src).3 {
            let addr = if top.src == 4 && work.lcol[x] != 0xFFFF {
                work.lcol[x]
            } else {
                comp.lc_addr
            };
            let rgb = pal[(addr & 0x7FF) as usize] & !PAL_MSB;
            imgs.copy_within(1..3, 2);
            imgs[1] = Img {
                rgb,
                src: SRC_LINE,
                prio: 0,
                cc: comp.lc_cc_en,
                rgbfmt: false,
                ratio: comp.lc_ratio,
            };
        }
        let (sec, third, fourth) = (imgs[1], imgs[2], imgs[3]);
        let mut out = top.rgb;
        if top.cc
            && top.src != SRC_BACK
            && !(comp.cc_rgb_only && !sec.rgbfmt)
            && !(win_live[WIN_CC] && window_area(&s.win, s.win.ctl[WIN_CC], x as u16, sw))
        {
            let mut sc = sec.rgb;
            let grad = grad_src.filter(|&g| comp.gradation && (top.src == g || sec.src == g));
            if let Some(g) = grad {
                let col = |xx: usize| -> u32 {
                    if g == SRC_SPRITE {
                        work.spr[xx].rgb
                    } else {
                        work.layers[g as usize][xx].rgb
                    }
                };
                let (c0, c1, c2) = (col(x.saturating_sub(2)), col(x.saturating_sub(1)), col(x));
                let m = |s| (chan(c0, s) + chan(c1, s) + 2 * chan(c2, s)) >> 2;
                sc = pack(m(16), m(8), m(0));
            } else if comp.ext {
                if sec.src == SRC_LINE {
                    if comp.lc_cc_en && (mode == 0 || third.rgbfmt) {
                        let t = if third.cc && third.src != SRC_BACK && (mode == 0 || fourth.rgbfmt)
                        {
                            avg(third.rgb, fourth.rgb)
                        } else {
                            third.rgb
                        };
                        sc = avg(sec.rgb, t);
                    }
                } else if sec.cc
                    && sec.src != SRC_BACK
                    && (mode == 0 || (sec.rgbfmt && third.rgbfmt))
                {
                    sc = avg(sec.rgb, third.rgb);
                }
            }
            out = if comp.add {
                add_sat(top.rgb, sc)
            } else {
                let r = if comp.ratio_second {
                    ratio_of_img(&sec, &ratio_of)
                } else {
                    top.ratio
                };
                blend(top.rgb, sc, r)
            };
        }
        let (co_en, co_sel, _, _) = attr(top.src);
        if co_en {
            out = offset(out, if co_sel { &comp.cob } else { &comp.coa });
        }
        // Shadows.
        let mut halve = top.src == SRC_SPRITE && sp.flags & S_SELF_SHADOW != 0;
        if sp.flags & S_SHADOW != 0
            && sp.prio != 0
            && win_ok(SRC_SPRITE)
            && sp.prio >= top.prio
            && attr(top.src).2
        {
            halve = true;
        }
        if halve {
            out = (out >> 1) & 0x7F7F7F;
        }
        work.line[x] = out;
    }
}

#[inline]
fn ratio_of_img(img: &Img, ratio_of: &impl Fn(u8) -> u8) -> u8 {
    if img.src == SRC_SPRITE {
        img.ratio
    } else {
        ratio_of(img.src)
    }
}
