//! Scenes built by hand in VRAM / CRAM / registers.

use super::*;

pub(crate) const R: u32 = 0x180000;
pub(crate) const C: u32 = 0x100000;

pub(crate) fn w(v: &mut Vdp2, off: usize, val: u16) {
    v.write16(R + off as u32, val);
}

pub(crate) fn or(v: &mut Vdp2, off: usize, val: u16) {
    let old = v.r(off);
    w(v, off, old | val);
}

pub(crate) fn wv16(v: &mut Vdp2, a: u32, val: u16) {
    v.write16(a, val);
}

pub(crate) fn wv32(v: &mut Vdp2, a: u32, val: u32) {
    v.write16(a, (val >> 16) as u16);
    v.write16(a + 2, val as u16);
}

/// RGB 5:5:5 colour word.
pub(crate) fn c15(r: u16, g: u16, b: u16) -> u16 {
    r | (g << 5) | (b << 10)
}

/// The output of a 5:5:5 colour.
pub(crate) fn rgb(r: u32, g: u32, b: u32) -> u32 {
    ((r << 3) << 16) | ((g << 3) << 8) | (b << 3)
}

pub(crate) fn cram(v: &mut Vdp2, idx: u32, val: u16) {
    v.write16(C + idx * 2, val);
}

/// 320 x 224, display on, NBG0 / NBG1 coordinate increments 1.0.
pub(crate) fn base() -> Vdp2 {
    let mut v = Vdp2::new();
    w(&mut v, reg::TVMD, 0x8000);
    w(&mut v, 0x78, 1);
    w(&mut v, 0x7C, 1);
    w(&mut v, 0x88, 1);
    w(&mut v, 0x8C, 1);
    // Back screen colour from the (empty) top of VRAM.
    w(&mut v, reg::BKTAU, 7);
    w(&mut v, reg::BKTAU + 2, 0xFFFF);
    v
}

pub(crate) fn lines(v: &mut Vdp2, n: u32, spr: &SpriteFb) {
    for y in 0..n {
        v.draw_line(y, spr);
    }
}

pub(crate) fn px(v: &Vdp2, x: usize, y: usize) -> u32 {
    let (f, w, _) = v.framebuffer();
    f[y * w + x]
}

/// NBG0: 16 colours, one-word pattern names, 1x1 characters; plane A-D at
/// 0x2000; character 1 = every row dots 1..8; palette 2 = red ramp,
/// palette 3 = green ramp.
pub(crate) fn cell_scene() -> Vdp2 {
    let mut v = base();
    w(&mut v, reg::BGON, 1);
    w(&mut v, reg::PNCN0, 0x8000);
    w(&mut v, reg::MPABN0, 0x0101);
    w(&mut v, reg::MPABN0 + 2, 0x0101);
    w(&mut v, reg::PRINA, 1);
    for row in 0..8 {
        wv32(&mut v, 0x20 + row * 4, 0x1234_5678);
    }
    for k in 0..16 {
        cram(&mut v, 32 + k, c15(k as u16, 0, 0));
        cram(&mut v, 48 + k, c15(0, k as u16, 0));
    }
    // Pattern names: (0,0) plain, (1,0) H flip, (0,1) V flip; the rest of
    // the first row plain, the second with palette 3.
    for tx in 0..64u32 {
        wv16(&mut v, 0x2000 + tx * 2, 0x2001);
        wv16(&mut v, 0x2000 + 128 + tx * 2, 0x3001);
    }
    wv16(&mut v, 0x2002, 0x2401);
    wv16(&mut v, 0x2000 + 128, 0x2801);
    v
}

#[test]
fn one_word_cells_with_flips() {
    let mut v = cell_scene();
    lines(&mut v, 16, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(1, 0, 0));
    assert_eq!(px(&v, 7, 0), rgb(8, 0, 0));
    // Horizontal flip.
    assert_eq!(px(&v, 8, 0), rgb(8, 0, 0));
    assert_eq!(px(&v, 15, 0), rgb(1, 0, 0));
    // Vertical flip keeps the columns (every row is the same).
    assert_eq!(px(&v, 0, 8), rgb(1, 0, 0));
    // Palette 3 on the second row of patterns.
    assert_eq!(px(&v, 9, 9), rgb(0, 2, 0));
}

#[test]
fn flips_of_an_asymmetric_character() {
    let mut v = cell_scene();
    // Character 2: only dot (0,0) set.
    wv32(&mut v, 0x40, 0xF000_0000);
    wv16(&mut v, 0x2000, 0x2002);
    wv16(&mut v, 0x2002, 0x2402);
    wv16(&mut v, 0x2000 + 128, 0x2802);
    lines(&mut v, 16, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(15, 0, 0));
    assert_eq!(px(&v, 1, 0), 0);
    assert_eq!(px(&v, 15, 0), rgb(15, 0, 0));
    assert_eq!(px(&v, 8, 0), 0);
    assert_eq!(px(&v, 0, 15), rgb(15, 0, 0));
    assert_eq!(px(&v, 0, 8), 0);
}

#[test]
fn two_word_names_256_colours() {
    let mut v = base();
    w(&mut v, reg::BGON, 1);
    w(&mut v, reg::CHCTLA, 0x10);
    w(&mut v, reg::PNCN0, 0);
    w(&mut v, reg::MPABN0, 0x0101);
    w(&mut v, reg::MPABN0 + 2, 0x0101);
    w(&mut v, reg::PRINA, 1);
    // Character 0x400 at 0x8000, 256 colours: row 0 = 1..8.
    for row in 0..8 {
        for i in 0..8 {
            v.write8(0x8000 + row * 8 + i, (i + 1) as u8);
        }
    }
    // Name at 0x4000: horizontal flip, palette 0x10 (colours 0x100..).
    wv32(&mut v, 0x4000, 0x4010_0400);
    wv32(&mut v, 0x4004, 0x0010_0400);
    for k in 0..16 {
        cram(&mut v, 0x100 + k, c15(0, k as u16, 0));
    }
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(0, 8, 0));
    assert_eq!(px(&v, 7, 0), rgb(0, 1, 0));
    assert_eq!(px(&v, 8, 0), rgb(0, 1, 0));
}

#[test]
fn colour_counts_2048_32k_16m() {
    // 2048 colours (colour RAM mode 1), cells.
    let mut v = base();
    w(&mut v, reg::RAMCTL, 0x1000);
    w(&mut v, reg::BGON, 1);
    w(&mut v, reg::CHCTLA, 0x20);
    w(&mut v, reg::PNCN0, 0x8000);
    w(&mut v, reg::MPABN0, 0x0101);
    w(&mut v, reg::MPABN0 + 2, 0x0101);
    w(&mut v, reg::PRINA, 1);
    // Character 4 (0x80), dot 0 = colour 0x7F0.
    wv16(&mut v, 0x80, 0x07F0);
    wv16(&mut v, 0x2000, 0x0004);
    cram(&mut v, 0x7F0, c15(3, 4, 5));
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(3, 4, 5));
    assert_eq!(px(&v, 1, 0), 0);

    // 32K RGB bitmap: MSB 0 is transparent.
    let mut v = base();
    w(&mut v, reg::BGON, 1);
    w(&mut v, reg::CHCTLA, 0x32);
    w(&mut v, reg::MPOFN, 1);
    w(&mut v, reg::PRINA, 1);
    wv16(&mut v, 0x20000 + 10, 0x8000 | c15(31, 0, 7));
    wv16(&mut v, 0x20000 + 12, c15(31, 31, 31));
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 5, 0), rgb(31, 0, 7));
    assert_eq!(px(&v, 6, 0), 0);
    // Transparency code off: the MSB-0 dot shows.
    or(&mut v, reg::BGON, 0x100);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 6, 0), rgb(31, 31, 31));

    // 16M RGB bitmap.
    let mut v = base();
    w(&mut v, reg::BGON, 1);
    w(&mut v, reg::CHCTLA, 0x42);
    w(&mut v, reg::MPOFN, 1);
    w(&mut v, reg::PRINA, 1);
    wv32(&mut v, 0x20000 + 4 * 3, 0x8012_3456);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 3, 0), 0x56_34_12);
}

#[test]
fn bitmap_16_colours_with_palette_and_offset() {
    let mut v = base();
    w(&mut v, reg::BGON, 2);
    // NBG1: 16 colours, bitmap 512x256.
    w(&mut v, reg::CHCTLA, 0x0200);
    w(&mut v, reg::MPOFN, 0x10);
    w(&mut v, reg::BMPNA, 0x0300);
    w(&mut v, reg::CRAOFA, 0x10);
    w(&mut v, reg::PRINA, 0x100);
    v.write8(0x20000 + 512 / 2 * 2, 0x5A);
    // Bitmap palette 3 = colour address bits 10-8, plus offset 1 << 8:
    // 0x400 + dot, wrapped to 1024 colours in mode 0.
    cram(&mut v, 0x005, c15(5, 0, 0));
    cram(&mut v, 0x00A, c15(10, 0, 0));
    lines(&mut v, 3, &SpriteFb::none());
    assert_eq!(px(&v, 0, 2), rgb(5, 0, 0));
    assert_eq!(px(&v, 1, 2), rgb(10, 0, 0));
}

#[test]
fn scroll_and_zoom() {
    let mut v = cell_scene();
    w(&mut v, 0x70, 4);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(5, 0, 0));
    // Half step: dots repeat.
    w(&mut v, 0x78, 0);
    w(&mut v, 0x7A, 0x8000);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(5, 0, 0));
    assert_eq!(px(&v, 1, 0), rgb(5, 0, 0));
    assert_eq!(px(&v, 2, 0), rgb(6, 0, 0));
    // Fractional scroll.
    w(&mut v, 0x72, 0x8000);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(5, 0, 0));
    assert_eq!(px(&v, 1, 0), rgb(6, 0, 0));
    // Vertical scroll by 8 reaches the palette-3 row.
    let mut v = cell_scene();
    w(&mut v, 0x74, 8);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 9, 0), rgb(0, 2, 0));
}

#[test]
fn line_scroll_per_line() {
    let mut v = cell_scene();
    w(&mut v, reg::SCRCTL, 0x02);
    // Table at 0x30000: line y scrolls by y.
    w(&mut v, reg::LSTA0U, 1);
    w(&mut v, reg::LSTA0U + 2, 0x8000);
    for y in 0..8u32 {
        wv32(&mut v, 0x30000 + y * 4, y << 16);
    }
    lines(&mut v, 8, &SpriteFb::none());
    for y in 0..8 {
        assert_eq!(px(&v, 0, y), rgb(1 + y as u32, 0, 0), "line {y}");
    }
    // Every 2 lines, with a per-line zoom too.
    w(&mut v, reg::SCRCTL, 0x1A);
    for e in 0..4u32 {
        wv32(&mut v, 0x30000 + e * 8, e << 16);
        wv32(&mut v, 0x30000 + e * 8 + 4, 1 << 16);
    }
    lines(&mut v, 8, &SpriteFb::none());
    assert_eq!(px(&v, 0, 2), rgb(2, 0, 0));
    assert_eq!(px(&v, 0, 3), rgb(2, 0, 0));
    assert_eq!(px(&v, 0, 4), rgb(3, 0, 0));
}

#[test]
fn vertical_scroll_advances_at_the_wrapped_bitmap_cell() {
    let mut v = base();
    w(&mut v, reg::BGON, 1);
    w(&mut v, reg::CHCTLA, 0x42);
    w(&mut v, reg::PRINA, 1);
    w(&mut v, reg::SCRCTL, 7);
    w(&mut v, reg::VCSTAU, 1);
    w(&mut v, reg::VCSTAU + 2, 0x8000);
    w(&mut v, reg::LSTA0U, 1);
    w(&mut v, reg::LSTA0U + 2, 0x9000);
    wv32(&mut v, 0x32000, 508 << 16);
    wv32(&mut v, 0x32004, 0);
    wv32(&mut v, 0x30004, 1 << 16);
    wv32(&mut v, 511 * 4, 0x8000_00ff);
    wv32(&mut v, 512 * 4, 0x8000_ff00);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 3, 0), 0xff0000);
    assert_eq!(px(&v, 4, 0), 0x00ff00);
}

#[test]
fn vertical_cell_scroll() {
    let mut v = cell_scene();
    w(&mut v, reg::SCRCTL, 0x01);
    w(&mut v, reg::VCSTAU, 1);
    w(&mut v, reg::VCSTAU + 2, 0x8000);
    // Cell column 1 moves down 8 lines.
    wv32(&mut v, 0x30004, 8 << 16);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(1, 0, 0));
    assert_eq!(px(&v, 9, 0), rgb(0, 2, 0));
    assert_eq!(px(&v, 17, 0), rgb(2, 0, 0));
}

/// RBG0: 256-colour bitmap whose dot is its X; an identity parameter A.
pub(crate) fn rot_scene() -> Vdp2 {
    let mut v = base();
    w(&mut v, reg::BGON, 0x10);
    w(&mut v, reg::CHCTLB, 0x1200);
    w(&mut v, reg::MPOFR, 1);
    w(&mut v, reg::PRIR, 1);
    for y in 0..16u32 {
        for x in 0..512u32 {
            v.write8(0x20000 + y * 512 + x, x as u8);
        }
    }
    for i in 0..256 {
        cram(&mut v, i, i as u16);
    }
    w(&mut v, reg::RPTAU + 2, 0x8000);
    let t = 0x10000;
    wv32(&mut v, t + 0x10, 0x10000); // dYst = 1
    wv32(&mut v, t + 0x14, 0x10000); // dX = 1
    wv32(&mut v, t + 0x1C, 0x10000); // A = 1
    wv32(&mut v, t + 0x2C, 0x10000); // E = 1
    wv32(&mut v, t + 0x4C, 0x10000); // kx = 1
    wv32(&mut v, t + 0x50, 0x10000); // ky = 1
    w(&mut v, reg::RPRCTL, 7);
    v
}

#[test]
fn rotation_identity_and_quarter_turn() {
    let mut v = rot_scene();
    lines(&mut v, 8, &SpriteFb::none());
    assert_eq!(px(&v, 10, 0), rgb15(10));
    assert_eq!(px(&v, 77, 5), rgb15(77));
    // B = 1 (map X = screen Y), D = 1 (map Y = screen X): rows constant.
    let t = 0x10000;
    wv32(&mut v, t + 0x1C, 0);
    wv32(&mut v, t + 0x20, 0x10000);
    wv32(&mut v, t + 0x28, 0x10000);
    wv32(&mut v, t + 0x2C, 0);
    w(&mut v, reg::RPRCTL, 7);
    v.end_frame();
    lines(&mut v, 8, &SpriteFb::none());
    assert_eq!(px(&v, 3, 5), rgb15(5));
    assert_eq!(px(&v, 10, 6), rgb15(6));
}

#[test]
fn rotation_coefficient_table() {
    let mut v = rot_scene();
    let t = 0x10000;
    wv32(&mut v, t + 0x58, 0x10000); // dKAst = 1 per line
    w(&mut v, reg::KTCTL, 1);
    w(&mut v, reg::KTAOF, 1);
    for y in 0..8u32 {
        // k = 0.5, line 3 transparent.
        let k = if y == 3 { 0x8000_8000 } else { 0x8000 };
        wv32(&mut v, 0x40000 + y * 4, k);
    }
    lines(&mut v, 8, &SpriteFb::none());
    assert_eq!(px(&v, 10, 0), rgb15(5));
    assert_eq!(px(&v, 11, 2), rgb15(5));
    assert_eq!(px(&v, 10, 3), 0);
    // One-word coefficients, mode 1 (kx only): 2.0.
    w(&mut v, reg::KTCTL, 1 | 2 | 4);
    w(&mut v, reg::KTAOF, 2);
    for y in 0..8u32 {
        wv16(&mut v, 0x40000 + y * 2, 2 << 10);
    }
    w(&mut v, reg::RPRCTL, 7);
    v.end_frame();
    lines(&mut v, 8, &SpriteFb::none());
    assert_eq!(px(&v, 10, 1), rgb15(20));
}

#[test]
fn rotation_parameter_switch_by_coefficient_msb() {
    let mut v = rot_scene();
    // Parameter B: X shifted by 100.
    let tb = 0x10080;
    wv32(&mut v, tb, 100 << 16);
    wv32(&mut v, tb + 0x10, 0x10000);
    wv32(&mut v, tb + 0x14, 0x10000);
    wv32(&mut v, tb + 0x1C, 0x10000);
    wv32(&mut v, tb + 0x2C, 0x10000);
    wv32(&mut v, tb + 0x4C, 0x10000);
    wv32(&mut v, tb + 0x50, 0x10000);
    // A's coefficients: 1.0, line 1 has the MSB (switch to B).
    let t = 0x10000;
    wv32(&mut v, t + 0x58, 0x10000);
    w(&mut v, reg::KTCTL, 1);
    w(&mut v, reg::KTAOF, 1);
    for y in 0..4u32 {
        wv32(
            &mut v,
            0x40000 + y * 4,
            if y == 1 { 0x8001_0000 } else { 0x1_0000 },
        );
    }
    w(&mut v, reg::RPMD, 2);
    // Parameter B's bitmap is at RBMP x 0x20000 too.
    w(&mut v, reg::MPOFR, 0x11);
    w(&mut v, reg::RPRCTL, 0x0707);
    lines(&mut v, 3, &SpriteFb::none());
    assert_eq!(px(&v, 5, 0), rgb15(5));
    assert_eq!(px(&v, 5, 1), rgb15(105));
    assert_eq!(px(&v, 5, 2), rgb15(5));
}

#[test]
fn rotation_screen_over_transparent() {
    let mut v = rot_scene();
    // The bitmap is 512 wide: X from 400 on runs past it.
    wv32(&mut v, 0x10000, 400 << 16);
    w(&mut v, reg::PLSZ, 2 << 10);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb15(400 & 0xFF));
    assert_eq!(px(&v, 200, 0), 0);
    // Repeat instead.
    w(&mut v, reg::PLSZ, 0);
    w(&mut v, reg::RPRCTL, 7);
    v.end_frame();
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 200, 0), rgb15(600 & 0xFF));
}

/// NBG `slot` (0 / 1) as a solid 32K bitmap at `mp` x 0x20000, 8 rows.
pub(crate) fn solid(v: &mut Vdp2, slot: usize, mp: u16, col: u16, prio: u16) {
    or(v, reg::BGON, 1 << slot);
    or(v, reg::CHCTLA, if slot == 0 { 0x32 } else { 0x3200 });
    or(v, reg::MPOFN, mp << (4 * slot));
    or(v, reg::PRINA, prio << (8 * slot));
    for i in 0..512 * 8 {
        wv16(v, mp as u32 * 0x20000 + i * 2, 0x8000 | col);
    }
}

pub(crate) const RED: u16 = 31;
pub(crate) const BLUE: u16 = 31 << 10;

#[test]
fn priority_ordering() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 3);
    solid(&mut v, 1, 2, BLUE, 5);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(0, 0, 31));
    // Equal numbers: NBG0 is in front of NBG1.
    w(&mut v, reg::PRINA, 0x0505);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 0));
    // Priority 0 hides the screen.
    w(&mut v, reg::PRINA, 0x0500);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(0, 0, 31));
}

#[test]
fn special_priority_per_character_and_dot() {
    let mut v = cell_scene();
    w(&mut v, reg::PRINA, 2);
    solid(&mut v, 1, 2, BLUE, 3);
    w(&mut v, reg::SFPRMD, 1);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(0, 0, 31));
    // One-word names take the PR bit from PNCN0: 2 | 1 = 3 ties, NBG0 wins.
    w(&mut v, reg::PNCN0, 0x8200);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(1, 0, 0));
    // Per dot: only dot codes enabled in the special function code.
    w(&mut v, reg::SFPRMD, 2);
    w(&mut v, reg::SFCODE, 0x01); // codes 0, 1
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(1, 0, 0));
    assert_eq!(px(&v, 1, 0), rgb(0, 0, 31));
}

pub(crate) fn mix(top: u32, sec: u32, r: u32) -> u32 {
    let wt = 31 - r;
    let ws = 1 + r;
    let m = |s: u32| (((top >> s) & 0xFF) * wt + ((sec >> s) & 0xFF) * ws) >> 5;
    (m(16) << 16) | (m(8) << 8) | m(0)
}

#[test]
fn colour_calculation_ratio_add_and_second_side() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 3);
    solid(&mut v, 1, 2, BLUE, 2);
    w(&mut v, reg::CCCTL, 1);
    w(&mut v, reg::CCRNA, 16 | (4 << 8));
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), mix(rgb(31, 0, 0), rgb(0, 0, 31), 16));
    // Ratio of the second screen.
    w(&mut v, reg::CCCTL, 0x201);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), mix(rgb(31, 0, 0), rgb(0, 0, 31), 4));
    // Add as is.
    w(&mut v, reg::CCCTL, 0x101);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 31));
    // Colour calculation window: no mixing inside W0 (dots 0-9).
    w(&mut v, reg::CCCTL, 1);
    w(&mut v, reg::WPSX0, 0);
    w(&mut v, reg::WPSX0 + 4, 9 << 1);
    w(&mut v, reg::WPSX0 + 6, 223);
    w(&mut v, reg::WCTLA + 6, 0x0200);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 0));
    assert_eq!(px(&v, 10, 0), mix(rgb(31, 0, 0), rgb(0, 0, 31), 16));
}

#[test]
fn special_colour_calculation_by_colour_msb() {
    let mut v = cell_scene();
    solid(&mut v, 1, 2, BLUE, 0);
    w(&mut v, reg::PRINA, 0x0102);
    w(&mut v, reg::CCCTL, 1);
    w(&mut v, reg::CCRNA, 16);
    w(&mut v, reg::SFCCMD, 3);
    cram(&mut v, 33, 0x8000 | c15(1, 0, 0));
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), mix(rgb(1, 0, 0), rgb(0, 0, 31), 16));
    assert_eq!(px(&v, 1, 0), rgb(2, 0, 0));
}

/// A 16-bit sprite frame buffer filled with `d` on the first 8 lines.
pub(crate) fn fb16(d: u16) -> Vec<u8> {
    let mut fb = vec![0u8; 0x40000];
    for i in 0..512 * 8 {
        fb[i * 2..i * 2 + 2].copy_from_slice(&d.to_be_bytes());
    }
    fb
}

pub(crate) fn spr16(fb: &[u8]) -> SpriteFb<'_> {
    SpriteFb {
        fb,
        width: 512,
        bits8: false,
        rotate: false,
    }
}

#[test]
fn extended_colour_calculation() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 3);
    solid(&mut v, 1, 2, BLUE, 2);
    // Sprite at priority 1 underneath, palette colour 0x10 = green.
    cram(&mut v, 0x10, c15(0, 31, 0));
    w(&mut v, reg::PRISA, 1);
    let fb = fb16(0x0010);
    w(&mut v, reg::CCCTL, 0x400 | 3);
    w(&mut v, reg::CCRNA, 16);
    lines(&mut v, 1, &spr16(&fb));
    let avg = |a: u32, b: u32| {
        let m = |s: u32| ((((a >> s) & 0xFF) + ((b >> s) & 0xFF)) >> 1) << s;
        m(16) | m(8) | m(0)
    };
    let second = avg(rgb(0, 0, 31), rgb(0, 31, 0));
    assert_eq!(px(&v, 0, 0), mix(rgb(31, 0, 0), second, 16));
    // Second screen without colour calculation: plain two-screen mix.
    w(&mut v, reg::CCCTL, 0x400 | 1);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), mix(rgb(31, 0, 0), rgb(0, 0, 31), 16));
}

#[test]
fn sprite_types_select_priority_and_ratio() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 3);
    cram(&mut v, 0x10, c15(0, 31, 0));
    // Type 0: PR 15-14, CC 13-11. PR=2 -> PRISB low; CC=5 -> CCRSC high.
    w(&mut v, reg::PRISA + 2, 4);
    w(&mut v, reg::CCRSA + 4, 9 << 8);
    w(&mut v, reg::SPCTL, 0x0700);
    w(&mut v, reg::CCCTL, 0x40);
    let fb = fb16((2 << 14) | (5 << 11) | 0x10);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), mix(rgb(0, 31, 0), rgb(31, 0, 0), 9));
    // Condition "priority <= 3" fails at priority 4: no mixing.
    w(&mut v, reg::SPCTL, 0x0300);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), rgb(0, 31, 0));
    // Priority register 0 (= 0) hides the sprite.
    let fb = fb16(0x10);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 0));
    // Mixed palette / RGB: MSB = RGB, priority register 0.
    w(&mut v, reg::SPCTL, 0x20);
    w(&mut v, reg::PRISA, 5);
    w(&mut v, reg::CCCTL, 0);
    let fb = fb16(0x8000 | c15(1, 2, 3));
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), rgb(1, 2, 3));
    // Type 8 (8-bit frame buffer): PR0 = bit 7.
    w(&mut v, reg::SPCTL, 0x8);
    w(&mut v, reg::PRISA, 0x0500);
    cram(&mut v, 0x22, c15(0, 0, 9));
    let mut fb = vec![0u8; 0x40000];
    fb[..1024].fill(0x80 | 0x22);
    let spr = SpriteFb {
        fb: &fb,
        width: 1024,
        bits8: true,
        rotate: false,
    };
    lines(&mut v, 1, &spr);
    assert_eq!(px(&v, 0, 0), rgb(0, 0, 9));
    fb[..1024].fill(0x22);
    let spr = SpriteFb {
        fb: &fb,
        width: 1024,
        bits8: true,
        rotate: false,
    };
    lines(&mut v, 1, &spr);
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 0));
}

#[test]
fn sprite_colour_ram_address_offset() {
    let mut v = base();
    w(&mut v, reg::PRISA, 1);
    w(&mut v, reg::CRAOFB, 0x20);
    cram(&mut v, 0x210, c15(7, 7, 7));
    let fb = fb16(0x10);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), rgb(7, 7, 7));
}

#[test]
fn shadows() {
    let half = |c: u32| (c >> 1) & 0x7F7F7F;
    let mut v = base();
    solid(&mut v, 0, 0, RED, 2);
    w(&mut v, reg::SDCTL, 1);
    w(&mut v, reg::PRISA, 3);
    // Normal shadow: dot code all ones but the LSB.
    let fb = fb16(0x7FE);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), half(rgb(31, 0, 0)));
    // Shadow off for NBG0.
    w(&mut v, reg::SDCTL, 0);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 0));
    // MSB (sprite) shadow, type 2: the sprite itself at half brightness.
    w(&mut v, reg::SPCTL, 2);
    cram(&mut v, 0x10, c15(0, 30, 0));
    let fb = fb16(0x8010);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), half(rgb(0, 30, 0)));
    // Transparent shadow (MSB only) needs TPSDSL and the screen's SDEN.
    let fb = fb16(0x8000);
    w(&mut v, reg::SDCTL, 0x101);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), half(rgb(31, 0, 0)));
    w(&mut v, reg::SDCTL, 0x001);
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), rgb(31, 0, 0));
}

#[test]
fn windows_rectangle_line_and_logic() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 2);
    // W0: dots 10-19, all lines; NBG0 transparent inside.
    w(&mut v, reg::WPSX0, 10 << 1);
    w(&mut v, reg::WPSX0 + 4, 19 << 1);
    w(&mut v, reg::WPSX0 + 6, 223);
    w(&mut v, reg::WCTLA, 0x02);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 9, 0), rgb(31, 0, 0));
    assert_eq!(px(&v, 10, 0), 0);
    assert_eq!(px(&v, 19, 0), 0);
    assert_eq!(px(&v, 20, 0), rgb(31, 0, 0));
    // Outside instead.
    w(&mut v, reg::WCTLA, 0x03);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 9, 0), 0);
    assert_eq!(px(&v, 10, 0), rgb(31, 0, 0));
    // AND with W1 (dots 15-30): only 15-19 hidden.
    w(&mut v, reg::WPSX0 + 8, 15 << 1);
    w(&mut v, reg::WPSX0 + 12, 30 << 1);
    w(&mut v, reg::WPSX0 + 14, 223);
    w(&mut v, reg::WCTLA, 0x8A);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 12, 0), rgb(31, 0, 0));
    assert_eq!(px(&v, 16, 0), 0);
    assert_eq!(px(&v, 25, 0), rgb(31, 0, 0));
    // OR.
    w(&mut v, reg::WCTLA, 0x0A);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 12, 0), 0);
    assert_eq!(px(&v, 25, 0), 0);
    assert_eq!(px(&v, 31, 0), rgb(31, 0, 0));
    // Line window for W0: line 0 covers dot 0, line 1 dots 0-3.
    w(&mut v, reg::WCTLA, 0x02);
    w(&mut v, reg::LWTA0U, 0x8001);
    w(&mut v, reg::LWTA0U + 2, 0x8000);
    wv32(&mut v, 0x30004, 3 << 1);
    lines(&mut v, 2, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), 0);
    assert_eq!(px(&v, 1, 0), rgb(31, 0, 0));
    assert_eq!(px(&v, 3, 1), 0);
    assert_eq!(px(&v, 4, 1), rgb(31, 0, 0));
}

#[test]
fn sprite_window_hides_a_screen() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 2);
    // Type 2, sprite window on: the MSB marks the window.
    w(&mut v, reg::SPCTL, 0x12);
    w(&mut v, reg::WCTLA, 0x20);
    let mut fb = fb16(0);
    fb[0] = 0x80;
    lines(&mut v, 1, &spr16(&fb));
    assert_eq!(px(&v, 0, 0), 0);
    assert_eq!(px(&v, 1, 0), rgb(31, 0, 0));
}

#[test]
fn line_colour_screen_insertion() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 2);
    cram(&mut v, 0x40, c15(0, 31, 0));
    w(&mut v, reg::LCTAU + 2, 0x8000);
    wv16(&mut v, 0x10000, 0x40);
    w(&mut v, reg::LNCLEN, 1);
    w(&mut v, reg::CCCTL, 1);
    w(&mut v, reg::CCRNA, 16);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), mix(rgb(31, 0, 0), rgb(0, 31, 0), 16));
    // Per line.
    w(&mut v, reg::LCTAU, 0x8000);
    cram(&mut v, 0x41, c15(0, 0, 31));
    wv16(&mut v, 0x10002, 0x41);
    lines(&mut v, 2, &SpriteFb::none());
    assert_eq!(px(&v, 0, 1), mix(rgb(31, 0, 0), rgb(0, 0, 31), 16));
}

#[test]
fn back_screen_single_and_per_line() {
    let mut v = base();
    w(&mut v, reg::BKTAU, 0);
    w(&mut v, reg::BKTAU + 2, 0x8000);
    wv16(&mut v, 0x10000, c15(3, 6, 9));
    wv16(&mut v, 0x10002, c15(9, 6, 3));
    lines(&mut v, 2, &SpriteFb::none());
    assert_eq!(px(&v, 5, 0), rgb(3, 6, 9));
    assert_eq!(px(&v, 5, 1), rgb(3, 6, 9));
    w(&mut v, reg::BKTAU, 0x8000);
    lines(&mut v, 2, &SpriteFb::none());
    assert_eq!(px(&v, 5, 1), rgb(9, 6, 3));
    // Display off: black.
    w(&mut v, reg::TVMD, 0);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 5, 0), 0);
}

#[test]
fn colour_offset_a_and_b() {
    let mut v = base();
    solid(&mut v, 0, 0, c15(10, 10, 10), 2);
    w(&mut v, reg::CLOFEN, 1);
    w(&mut v, reg::COAR, 0x10);
    w(&mut v, reg::COAR + 2, 0x1F0);
    w(&mut v, reg::COAR + 4, 0x0FF);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), (96 << 16) | (64 << 8) | 255);
    w(&mut v, reg::CLOFSL, 1);
    w(&mut v, reg::COAR + 6, 0x100);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), (80 << 8) | 80);
}

#[test]
fn mosaic_horizontal_and_vertical() {
    let mut v = cell_scene();
    w(&mut v, reg::MZCTL, 0x0101);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(1, 0, 0));
    assert_eq!(px(&v, 1, 0), rgb(1, 0, 0));
    assert_eq!(px(&v, 2, 0), rgb(3, 0, 0));
    // Vertical: 16-line blocks keep line 9 on map row 0 (the flipped
    // pattern), not the palette-3 row.
    w(&mut v, reg::MZCTL, 0xF001);
    lines(&mut v, 10, &SpriteFb::none());
    assert_eq!(px(&v, 9, 9), rgb(7, 0, 0));
}

#[test]
fn double_density_interlace_weaves_fields() {
    let mut v = cell_scene();
    // Character 1 row r: every dot = r + 1.
    for row in 0..8u32 {
        wv32(&mut v, 0x20 + row * 4, (row + 1) * 0x1111_1111);
    }
    w(&mut v, reg::TVMD, 0x80C0);
    assert_eq!(v.interlace(), 3);
    v.set_counters(0, 0, false, false, true);
    lines(&mut v, 2, &SpriteFb::none());
    v.set_counters(0, 0, false, false, false);
    lines(&mut v, 2, &SpriteFb::none());
    v.end_frame();
    let (_, fw, fh) = v.framebuffer();
    assert_eq!((fw, fh), (320, 448));
    for row in 0..4 {
        assert_eq!(px(&v, 0, row), rgb(row as u32 + 1, 0, 0), "row {row}");
    }
}

#[test]
fn colour_ram_modes() {
    let mut v = base();
    // Mode 0 copies the first half into the second.
    cram(&mut v, 5, 0x1234);
    assert_eq!(v.read16(C + 0x800 + 10), 0x1234);
    // Mode 2: 32-bit colours.
    w(&mut v, reg::RAMCTL, 0x2000);
    v.write16(C + 8, 0x0011);
    v.write16(C + 10, 0x2233);
    let (c, msb) = cram_color(&v.cram[..], 2, 2);
    assert_eq!(c, 0x33_22_11);
    assert!(!msb);
    assert_eq!(v.read16(R + reg::RAMCTL as u32), 0x2000);
}

#[test]
fn status_and_counters() {
    let mut v = base();
    v.set_pal(true);
    v.set_counters(100, 50, true, false, true);
    let st = v.read16(R + reg::TVSTAT as u32);
    assert_eq!(st & 0xF, 0b1011);
    v.read16(R + reg::EXTEN as u32);
    assert_eq!(v.read16(R + reg::HCNT as u32), 100);
    assert_eq!(v.read16(R + reg::VCNT as u32), 100);
    w(&mut v, reg::TVMD, 0x8012);
    assert_eq!(
        (v.hres(), v.active_lines(), v.total_lines()),
        (640, 240, 313)
    );
    w(&mut v, reg::TVMD, 0x8020);
    assert_eq!(v.active_lines(), 256);
    v.set_pal(false);
    assert_eq!((v.active_lines(), v.total_lines()), (240, 263));
}

/// A busy scene: four cell NBGs, a rotated RBG0 and sprites.
pub(crate) fn busy_scene() -> (Vdp2, Vec<u8>) {
    let mut v = cell_scene();
    w(&mut v, reg::BGON, 0x1F);
    for slot in 1..4 {
        w(&mut v, reg::PNCN0 + 2 * slot, 0x8000);
        w(&mut v, reg::MPABN0 + 4 * slot, 0x0101);
        w(&mut v, reg::MPABN0 + 4 * slot + 2, 0x0101);
    }
    w(&mut v, reg::PRINA, 0x0201);
    w(&mut v, reg::PRINB, 0x0403);
    w(&mut v, reg::SCXN2, 3);
    w(&mut v, reg::SCXN2 + 4, 5);
    w(&mut v, reg::CCCTL, 0x0F);
    w(&mut v, reg::CCRNA, 0x0808);
    // RBG0: cells, maps at 0x4000, a rotated parameter A.
    w(&mut v, reg::PNCR, 0x8000);
    for i in 0..8 {
        w(&mut v, reg::MPABRA + 2 * i, 0x0202);
    }
    for i in 0..4096u32 {
        wv16(&mut v, 0x4000 + i * 2, 0x2001 | ((i as u16 & 1) << 12));
    }
    w(&mut v, reg::PRIR, 5);
    w(&mut v, reg::RPTAU + 2, 0x8000);
    let t = 0x10000;
    let f = |x: f64| ((x * 1024.0) as i64 as u32) << 6;
    wv32(&mut v, t + 0x10, 1 << 16);
    wv32(&mut v, t + 0x14, 1 << 16);
    wv32(&mut v, t + 0x1C, f(0.8));
    wv32(&mut v, t + 0x20, f(-0.6));
    wv32(&mut v, t + 0x28, f(0.6));
    wv32(&mut v, t + 0x2C, f(0.8));
    wv32(&mut v, t + 0x4C, 0x10000);
    wv32(&mut v, t + 0x50, 0x10000);
    w(&mut v, reg::PRISA, 0x0606);
    w(&mut v, reg::PRISA + 2, 0x0606);
    let mut fb = vec![0u8; 0x40000];
    for y in 0..224 {
        for x in 0..320 {
            if (x / 16 + y / 16) % 3 == 0 {
                let d: u16 = (1 << 14) | 0x10 | (x as u16 & 0xF);
                fb[(y * 512 + x) * 2..(y * 512 + x) * 2 + 2].copy_from_slice(&d.to_be_bytes());
            }
        }
    }
    (v, fb)
}

pub(crate) fn frame(v: &mut Vdp2, spr: &SpriteFb) -> Vec<u32> {
    w(v, reg::RPRCTL, 7);
    for y in 0..v.active_lines() {
        v.draw_line(y, spr);
    }
    v.end_frame();
    v.framebuffer().0.to_vec()
}

#[test]
fn savestate_round_trip() {
    let (mut v, fb) = busy_scene();
    let a = frame(&mut v, &spr16(&fb));
    let mut wr = aruan_snap::Writer::new();
    v.save(&mut wr);
    let mut v2 = Vdp2::new();
    v2.load(&mut aruan_snap::Reader::new(&wr.buf)).unwrap();
    assert_eq!(v2.framebuffer().0, &a[..]);
    let b1 = frame(&mut v, &spr16(&fb));
    let b2 = frame(&mut v2, &spr16(&fb));
    assert_eq!(b1, b2);
}

#[test]
fn rendering_is_deterministic() {
    let (mut a, fb) = busy_scene();
    let (mut b, _) = busy_scene();
    let fa = frame(&mut a, &spr16(&fb));
    let fb_ = frame(&mut b, &spr16(&fb));
    assert_eq!(fa, fb_);
    assert!(fa.iter().filter(|&&c| c != 0).count() > 1000);
    let views = a.debug_views();
    assert_eq!(views.len(), 7);
    assert!(views[4].3.iter().any(|&c| c != 0));
    assert!(a.debug_report().contains("NBG0"));
}

#[test]
#[ignore]
fn busy_scene_speed() {
    let (mut v, fb) = busy_scene();
    frame(&mut v, &spr16(&fb));
    let t = std::time::Instant::now();
    let n = 200;
    for _ in 0..n {
        frame(&mut v, &spr16(&fb));
    }
    let ms = t.elapsed().as_secs_f64() * 1000.0 / n as f64;
    eprintln!("software: {ms:.3} ms per 320x224 frame (4 NBG + RBG0 + sprites)");
}

#[test]
#[ignore]
fn stage_times() {
    let (mut v, fb) = busy_scene();
    let spr = spr16(&fb);
    frame(&mut v, &spr);
    let mut work: Box<layer::Work> = Box::default();
    let mut sn = LineSnap::default();
    let n = 100;
    let mut tt = [0f64; 9];
    for _ in 0..n {
        w(&mut v, reg::RPRCTL, 7);
        for y in 0..224 {
            let t = std::time::Instant::now();
            v.build_snap(y, false, &mut sn);
            tt[0] += t.elapsed().as_secs_f64();
            let mut on = [false; 6];
            for i in 0..6 {
                let t = std::time::Instant::now();
                let m = layer::Mem {
                    vram: &v.vram[..],
                    cram: &v.cram[..],
                    pal: &v.palette[..],
                };
                on[i] = layer::draw_layer(&sn, i, &m, &mut work);
                tt[1 + i] += t.elapsed().as_secs_f64();
            }
            let t = std::time::Instant::now();
            compose::compose(&sn, &v.palette[..], &on, &mut work);
            tt[7] += t.elapsed().as_secs_f64();
        }
        v.end_frame();
    }
    for (i, t) in tt.iter().enumerate() {
        eprintln!("{i}: {:.3} ms", t * 1000.0 / n as f64);
    }
}

pub(crate) fn hires_cc_scene() -> Vdp2 {
    let mut v = cell_scene();
    for i in 0..4096u32 {
        wv16(&mut v, 0x2000 + i * 2, 0x2001);
    }
    solid(&mut v, 1, 2, BLUE, 3);
    w(&mut v, reg::CCCTL, 2);
    w(&mut v, reg::CCRNA, 16 << 8);
    w(&mut v, reg::RAMCTL, 0x1000);
    v
}

#[test]
fn hires_colour_calculation_needs_an_rgb_second_image() {
    // Normal mode: NBG1 (RGB) mixes with NBG0 (palette) under it.
    let mut v = hires_cc_scene();
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), mix(rgb(0, 0, 31), rgb(1, 0, 0), 16));
    // 640 dots, colour RAM mode 1: not over a palette-format second image.
    w(&mut v, reg::TVMD, 0x8002);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), rgb(0, 0, 31));
    // Mode 0 keeps it.
    w(&mut v, reg::RAMCTL, 0);
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 0, 0), mix(rgb(0, 0, 31), rgb(1, 0, 0), 16));
}

#[test]
fn registers_read_back_what_was_written() {
    let mut v = base();
    w(&mut v, reg::TVMD, 0x8001);
    w(&mut v, reg::BGON, 0x0013);
    w(&mut v, reg::PRINA, 0x0705);
    assert_eq!(v.read16(R + reg::TVMD as u32), 0x8001);
    assert_eq!(v.read16(R + reg::BGON as u32), 0x0013);
    assert_eq!(v.read8(R + reg::PRINA as u32 + 1), 0x05);
    // A read-modify-write of the resolution bits keeps the display on.
    let t = v.read16(R + reg::TVMD as u32);
    w(&mut v, reg::TVMD, (t & 0xFFF0) | 1);
    assert!(v.display_on());
}

#[test]
fn rotation_start_values_are_read_every_frame() {
    // RPRCTL stays 0 (Panzer Dragoon): the frame's first line still reads
    // Xst / Yst / KAst; later lines only on request.
    let mut v = rot_scene();
    w(&mut v, reg::RPRCTL, 0);
    wv32(&mut v, 0x10000, 100 << 16);
    lines(&mut v, 4, &SpriteFb::none());
    assert_eq!(px(&v, 5, 0), rgb15(105));
    assert_eq!(px(&v, 5, 3), rgb15(105));
    // Changed mid-frame without a request: not read.
    wv32(&mut v, 0x10000, 50 << 16);
    v.draw_line(4, &SpriteFb::none());
    assert_eq!(px(&v, 5, 4), rgb15(105));
    // The next frame starts from the new value.
    v.end_frame();
    lines(&mut v, 1, &SpriteFb::none());
    assert_eq!(px(&v, 5, 0), rgb15(55));
}

#[test]
fn coefficient_addresses_run_past_16_bits_and_below_zero() {
    // KAst = 6656 with -176 per line (Panzer Dragoon Saga's water): at
    // line 40 the integer part is -384 and the address wraps with VRAM.
    let mut v = rot_scene();
    for y in 0..64u32 {
        for x in 0..512u32 {
            v.write8(0x20000 + y * 512 + x, x as u8);
        }
    }
    let t = 0x10000;
    wv32(&mut v, t + 0x54, 6656 << 16);
    wv32(&mut v, t + 0x58, ((-176i32 << 16) as u32) & 0x03FF_FFC0);
    w(&mut v, reg::KTCTL, 1);
    w(&mut v, reg::KTAOF, 1);
    // Table base 0x40000: entry -384 lies at 0x40000 - 0x600 = 0x3FA00.
    wv32(&mut v, 0x3FA00, 0x8000); // 0.5
    for y in 0..40u32 {
        wv32(&mut v, 0x40000 + 4 * (6656 - 176 * y), 0x10000);
    }
    lines(&mut v, 41, &SpriteFb::none());
    assert_eq!(px(&v, 10, 39), rgb15(10));
    assert_eq!(px(&v, 10, 40), rgb15(5));
}

#[test]
fn line_window_with_a_negative_end_is_empty() {
    let mut v = base();
    solid(&mut v, 0, 0, RED, 2);
    w(&mut v, reg::WPSX0 + 6, 223);
    w(&mut v, reg::WCTLA, 0x02);
    w(&mut v, reg::LWTA0U, 0x8001);
    w(&mut v, reg::LWTA0U + 2, 0x8000);
    // Line 0: dots 0-351 (inside); line 1: 0 .. 0xFFFE (empty).
    wv32(&mut v, 0x30000, 0x0000_02BE);
    wv32(&mut v, 0x30004, 0x0000_FFFE);
    lines(&mut v, 2, &SpriteFb::none());
    assert_eq!(px(&v, 100, 0), 0);
    assert_eq!(px(&v, 100, 1), rgb(31, 0, 0));
}
