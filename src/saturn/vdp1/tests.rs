use super::raster::{average, gouraud, half};
use super::*;

const REG: u32 = 0x100000;

/// One command table, as written by a program.
#[derive(Clone, Copy, Default)]
struct C {
    ctrl: u16,
    link: u16,
    pmod: u16,
    colr: u16,
    srca: u16,
    size: u16,
    xy: [i16; 8],
    grda: u16,
}

fn put_cmd(v: &mut Vdp1, addr: u32, c: C) {
    let mut w = [0u16; 16];
    w[0] = c.ctrl;
    w[1] = c.link;
    w[2] = c.pmod;
    w[3] = c.colr;
    w[4] = c.srca;
    w[5] = c.size;
    for i in 0..8 {
        w[6 + i] = c.xy[i] as u16;
    }
    w[14] = c.grda;
    put_words(v, addr, &w);
}

fn put_end(v: &mut Vdp1, addr: u32) {
    v.write16(addr, 0x8000);
}

fn put_words(v: &mut Vdp1, addr: u32, w: &[u16]) {
    for (i, x) in w.iter().enumerate() {
        v.write16(addr + i as u32 * 2, *x);
    }
}

fn put_bytes(v: &mut Vdp1, addr: u32, b: &[u8]) {
    for (i, x) in b.iter().enumerate() {
        v.write8(addr + i as u32, *x);
    }
}

/// Non-textured parts: ECD = SPD = 1, colour mode 0.
const NT: u16 = 0x00C0;
const RGB: u16 = 5 << 3;

fn polygon(xy: [i16; 8], colr: u16) -> C {
    C {
        ctrl: 4,
        pmod: NT,
        colr,
        xy,
        ..C::default()
    }
}

fn rect(x0: i16, y0: i16, x1: i16, y1: i16, colr: u16) -> C {
    polygon([x0, y0, x1, y0, x1, y1, x0, y1], colr)
}

/// Start a draw (PTMR = 01b) and run it to its end.
fn draw(v: &mut Vdp1) {
    v.write16(REG + 4, 1);
    let mut n = 0;
    while !v.run(1000) {
        n += 1;
        assert!(n < 100_000, "draw never ended");
    }
}

fn px(v: &Vdp1, buf: usize, x: usize, y: usize) -> u16 {
    let o = (y * 512 + x) * 2;
    u16::from_be_bytes([v.fb[buf][o], v.fb[buf][o + 1]])
}

fn cur(v: &Vdp1, x: usize, y: usize) -> u16 {
    px(v, v.draw_fb, x, y)
}

fn fill(v: &mut Vdp1, buf: usize, c: u16) {
    for p in v.fb[buf].chunks_mut(2) {
        p.copy_from_slice(&c.to_be_bytes());
    }
}

fn written(v: &Vdp1, bg: u16) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    for y in 0..256 {
        for x in 0..512 {
            if cur(v, x, y) != bg {
                out.push((x, y));
            }
        }
    }
    out
}

fn bbox(p: &[(usize, usize)]) -> (usize, usize, usize, usize) {
    let x0 = p.iter().map(|q| q.0).min().unwrap();
    let x1 = p.iter().map(|q| q.0).max().unwrap();
    let y0 = p.iter().map(|q| q.1).min().unwrap();
    let y1 = p.iter().map(|q| q.1).max().unwrap();
    (x0, y0, x1, y1)
}

/// An 8 x 2 RGB texture at 0x1000: texel (x, y) = 0x8000 | y << 5 | x + 1.
fn rgb_tex(v: &mut Vdp1) {
    for y in 0..2u16 {
        for x in 0..8u16 {
            v.write16(
                0x1000 + (y as u32 * 8 + x as u32) * 2,
                0x8000 | y << 5 | (x + 1),
            );
        }
    }
}

fn tex8x2(v: &Vdp1, x: usize, y: usize) -> u16 {
    let o = 0x1000 + (y * 8 + x) * 2;
    u16::from_be_bytes([v.vram[o], v.vram[o + 1]])
}

#[test]
fn normal_sprite_copies_rgb_texels() {
    let mut v = Vdp1::new();
    rgb_tex(&mut v);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0,
            pmod: RGB | 0xC0,
            srca: 0x1000 / 8,
            size: 1 << 8 | 2,
            xy: [10, 20, 0, 0, 0, 0, 0, 0],
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    for y in 0..2 {
        for x in 0..8 {
            assert_eq!(cur(&v, 10 + x, 20 + y), tex8x2(&v, x, y), "({x},{y})");
        }
    }
    assert_eq!(written(&v, 0).len(), 16);
}

#[test]
fn read_direction_inverts_the_character() {
    let mut v = Vdp1::new();
    rgb_tex(&mut v);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0x30,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    for y in 0..2 {
        for x in 0..8 {
            assert_eq!(cur(&v, x, y), tex8x2(&v, 7 - x, 1 - y));
        }
    }
}

#[test]
fn transparent_pixels_and_the_second_end_code() {
    let mut v = Vdp1::new();
    fill(&mut v, 0, 0x7777);
    // 16 x 1, 4 bpp: 1 0 2 F 3 4 F 5 | 6 7 8 9 A B C D
    put_bytes(
        &mut v,
        0x2000,
        &[0x10, 0x2F, 0x34, 0xF5, 0x67, 0x89, 0xAB, 0xCD],
    );
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0,
            pmod: 0x0800,
            colr: 0x0120,
            srca: 0x400,
            size: 0x201,
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    let row: Vec<u16> = (0..16).map(|x| cur(&v, x, 0)).collect();
    assert_eq!(&row[..6], &[0x121, 0x7777, 0x122, 0x7777, 0x123, 0x124]);
    assert!(
        row[6..].iter().all(|&c| c == 0x7777),
        "line ends at the second end code: {row:04X?}"
    );
    // ECD = 1 draws the end codes as colours.
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0,
            pmod: 0x0880,
            colr: 0x0120,
            srca: 0x400,
            size: 0x201,
            ..C::default()
        },
    );
    draw(&mut v);
    assert_eq!(cur(&v, 3, 0), 0x12F);
    assert_eq!(cur(&v, 15, 0), 0x12D);
    // SPD = 1 draws code 0 too.
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0,
            pmod: 0x08C0,
            colr: 0x0120,
            srca: 0x400,
            size: 0x201,
            ..C::default()
        },
    );
    draw(&mut v);
    assert_eq!(cur(&v, 1, 0), 0x120);
}

#[test]
fn lookup_table_and_colour_bank_modes() {
    let mut v = Vdp1::new();
    let clut: Vec<u16> = (0..16).map(|i| 0x8000 | i * 0x111).collect();
    put_words(&mut v, 0x3000, &clut);
    put_bytes(&mut v, 0x2000, &[0x12, 0x3F, 0xE0, 0x45]);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0,
            pmod: 1 << 3 | 0x80,
            colr: 0x3000 / 8,
            srca: 0x400,
            size: 0x101,
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    let row: Vec<u16> = (0..8).map(|x| cur(&v, x, 0)).collect();
    assert_eq!(
        row,
        vec![
            clut[1], clut[2], clut[3], clut[15], clut[14], 0, clut[4], clut[5]
        ]
    );

    // 8-bit codes: 64 / 128 / 256 colour banks.
    let raw = [0xC5u16, 0x00, 0xFF, 0x81, 0x7E, 0x40, 0x3F, 0x01];
    put_bytes(&mut v, 0x2000, &raw.map(|b| b as u8));
    for (mode, mask) in [(2u16, 0x3Fu16), (3, 0x7F), (4, 0xFF)] {
        fill_cur(&mut v, 0);
        put_cmd(
            &mut v,
            0,
            C {
                ctrl: 0,
                pmod: mode << 3 | 0x80,
                colr: 0x5A00,
                srca: 0x400,
                size: 0x101,
                ..C::default()
            },
        );
        draw(&mut v);
        for x in 0..8 {
            let want = if raw[x] == 0 {
                0
            } else {
                (0x5A00 & !mask) | (raw[x] & mask)
            };
            assert_eq!(cur(&v, x, 0), want, "mode {mode} x {x}");
        }
    }
}

#[test]
fn scaled_sprite_by_two_points_and_inversion_by_coordinates() {
    let mut v = Vdp1::new();
    rgb_tex(&mut v);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 1,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [0, 0, 0, 0, 15, 3, 0, 0],
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    for y in 0..4 {
        for x in 0..16 {
            assert_eq!(cur(&v, x, y), tex8x2(&v, x / 2, y / 2));
        }
    }
    // C left of A: horizontally inverted.
    fill_cur(&mut v, 0);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 1,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [15, 0, 0, 0, 0, 3, 0, 0],
            ..C::default()
        },
    );
    draw(&mut v);
    for x in 0..16 {
        assert_eq!(cur(&v, x, 0), tex8x2(&v, 7 - x / 2, 0));
    }
    // A = C: one pixel.
    fill_cur(&mut v, 0);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 1,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [5, 5, 0, 0, 5, 5, 0, 0],
            ..C::default()
        },
    );
    draw(&mut v);
    assert_eq!(written(&v, 0), vec![(5, 5)]);
}

#[test]
fn zoom_point_area_follows_the_manual() {
    let mut v = Vdp1::new();
    rgb_tex(&mut v);
    put_end(&mut v, 0x20);
    // Figure 6.2 / 6.3: zoom point (100, 50), widths (40, 30).
    for (zp, want) in [
        (0x5u16, (100, 50, 140, 80)),
        (0xA, (80, 35, 120, 65)),
        (0xF, (60, 20, 100, 50)),
        (0x7, (60, 50, 100, 80)),
    ] {
        fill_cur(&mut v, 0);
        put_cmd(
            &mut v,
            0,
            C {
                ctrl: zp << 8 | 1,
                pmod: RGB | 0xC0,
                srca: 0x200,
                size: 0x102,
                xy: [100, 50, 40, 30, 0, 0, 0, 0],
                ..C::default()
            },
        );
        draw(&mut v);
        assert_eq!(bbox(&written(&v, 0)), want, "zoom point {zp:X}");
    }
    // Inverted horizontally, the upper-left point anchors the right side.
    fill_cur(&mut v, 0);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0x510 | 1,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [100, 50, 40, 30, 0, 0, 0, 0],
            ..C::default()
        },
    );
    draw(&mut v);
    assert_eq!(bbox(&written(&v, 0)), (60, 50, 100, 80));
    assert_eq!(cur(&v, 100, 50), tex8x2(&v, 0, 0));
}

#[test]
fn distorted_rectangle_draws_like_a_normal_sprite() {
    let mut a = Vdp1::new();
    rgb_tex(&mut a);
    put_cmd(
        &mut a,
        0,
        C {
            ctrl: 0,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [30, 40, 0, 0, 0, 0, 0, 0],
            ..C::default()
        },
    );
    put_end(&mut a, 0x20);
    draw(&mut a);
    let mut b = Vdp1::new();
    rgb_tex(&mut b);
    put_cmd(
        &mut b,
        0,
        C {
            ctrl: 2,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [30, 40, 37, 40, 37, 41, 30, 41],
            ..C::default()
        },
    );
    put_end(&mut b, 0x20);
    draw(&mut b);
    assert!(a.fb[0][..] == b.fb[0][..]);
    // Rotated by 90 degrees: A at the top right, D at the top left.
    let mut c = Vdp1::new();
    rgb_tex(&mut c);
    put_cmd(
        &mut c,
        0,
        C {
            ctrl: 2,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [1, 0, 1, 7, 0, 7, 0, 0],
            ..C::default()
        },
    );
    put_end(&mut c, 0x20);
    draw(&mut c);
    for i in 0..8 {
        assert_eq!(cur(&c, 1, i), tex8x2(&c, i, 0));
        assert_eq!(cur(&c, 0, i), tex8x2(&c, i, 1));
    }
}

#[test]
fn polygons_fill_rectangles_triangles_and_points() {
    let mut v = Vdp1::new();
    put_cmd(&mut v, 0, rect(2, 3, 9, 7, 0x8123));
    put_end(&mut v, 0x20);
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(w.len(), 8 * 5);
    assert_eq!(bbox(&w), (2, 3, 9, 7));
    assert!(w.iter().all(|&(x, y)| cur(&v, x, y) == 0x8123));

    fill_cur(&mut v, 0);
    put_cmd(&mut v, 0, polygon([20, 20, 20, 20, 20, 20, 20, 20], 0x8001));
    draw(&mut v);
    assert_eq!(written(&v, 0), vec![(20, 20)]);

    // A triangle (B = C): every pixel of the right triangle is filled.
    fill_cur(&mut v, 0);
    put_cmd(&mut v, 0, polygon([0, 0, 10, 0, 10, 0, 0, 10], 0x8001));
    draw(&mut v);
    for y in 0..=10 {
        for x in 0..=10 - y {
            assert_eq!(cur(&v, x, y), 0x8001, "({x},{y})");
        }
    }
}

#[test]
fn rotated_quads_have_no_holes_but_pixels_drawn_twice() {
    let mut v = Vdp1::new();
    put_cmd(&mut v, 0, polygon([50, 30, 70, 50, 50, 70, 30, 50], 0x8001));
    put_end(&mut v, 0x20);
    draw(&mut v);
    for y in 30..=70i32 {
        for x in 30..=70i32 {
            if (x - 50).abs() + (y - 50).abs() <= 19 {
                assert_eq!(cur(&v, x as usize, y as usize), 0x8001, "hole at ({x},{y})");
            }
        }
    }
    // A skewed quadrangle: no holes either, and with half-transparency
    // over an RGB background some pixels are blended twice (the
    // documented seams).
    let q = [[40, 30], [70, 40], [60, 70], [30, 60]];
    let xy = [40, 30, 70, 40, 60, 70, 30, 60];
    fill_cur(&mut v, 0);
    put_cmd(&mut v, 0, polygon(xy, 0x8001));
    draw(&mut v);
    for y in 25..=75i32 {
        for x in 25..=75i32 {
            let inside = (0..4).all(|i| {
                let (a, b): ([i32; 2], [i32; 2]) = (q[i], q[(i + 1) % 4]);
                let (ex, ey) = ((b[0] - a[0]) as f64, (b[1] - a[1]) as f64);
                let cross = ex * (y - a[1]) as f64 - ey * (x - a[0]) as f64;
                cross / (ex * ex + ey * ey).sqrt() > 1.0
            });
            if inside {
                assert_eq!(cur(&v, x as usize, y as usize), 0x8001, "hole at ({x},{y})");
            }
        }
    }
    fill_cur(&mut v, 0x801F);
    put_cmd(
        &mut v,
        0,
        C {
            pmod: NT | 3,
            ..polygon(xy, 0xFC00)
        },
    );
    draw(&mut v);
    let once = average(0xFC00, 0x801F);
    let twice = average(0xFC00, once);
    let w = written(&v, 0x801F);
    assert!(w.iter().any(|&(x, y)| cur(&v, x, y) == once));
    assert!(w.iter().any(|&(x, y)| cur(&v, x, y) == twice));
}

#[test]
fn lines_and_polylines() {
    let mut v = Vdp1::new();
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 6,
            pmod: NT,
            colr: 0x8001,
            xy: [0, 0, 10, 5, 0, 0, 0, 0],
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(
        w.len(),
        11,
        "x-major: one pixel per column, no anti-aliasing"
    );
    assert!(w.contains(&(0, 0)) && w.contains(&(10, 5)));

    fill_cur(&mut v, 0);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 5,
            pmod: NT,
            colr: 0x8001,
            xy: [10, 10, 19, 10, 19, 15, 10, 15],
            ..C::default()
        },
    );
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(w.len(), 2 * 10 + 2 * 4, "the rectangle's outline");
    assert_eq!(cur(&v, 14, 12), 0);
}

#[test]
fn mesh_draws_even_pixels_only() {
    let mut v = Vdp1::new();
    put_cmd(
        &mut v,
        0,
        C {
            pmod: NT | 0x100,
            ..rect(0, 0, 7, 7, 0x8001)
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    for y in 0..8 {
        for x in 0..8 {
            assert_eq!(cur(&v, x, y) != 0, (x ^ y) & 1 == 0);
        }
    }
    // A 45-degree line starting on an odd pixel draws nothing.
    fill_cur(&mut v, 0);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 6,
            pmod: NT | 0x100,
            colr: 0x8001,
            xy: [1, 0, 9, 8, 0, 0, 0, 0],
            ..C::default()
        },
    );
    draw(&mut v);
    assert!(written(&v, 0).is_empty());
}

#[test]
fn system_and_user_clipping() {
    let mut v = Vdp1::new();
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 9,
            xy: [0, 0, 0, 0, 9, 9, 0, 0],
            ..C::default()
        },
    );
    put_cmd(&mut v, 0x20, rect(-5, -5, 19, 19, 0x8001));
    put_end(&mut v, 0x40);
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(w.len(), 100);
    assert_eq!(bbox(&w), (0, 0, 9, 9));

    put_cmd(
        &mut v,
        0x20,
        C {
            ctrl: 8,
            xy: [2, 2, 0, 0, 5, 5, 0, 0],
            ..C::default()
        },
    );
    put_cmd(
        &mut v,
        0x40,
        C {
            pmod: NT | 0x400,
            ..rect(0, 0, 19, 19, 0x8001)
        },
    );
    put_end(&mut v, 0x60);
    fill_cur(&mut v, 0);
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(
        (w.len(), bbox(&w)),
        (16, (2, 2, 5, 5)),
        "inside mode keeps the edges"
    );

    put_cmd(
        &mut v,
        0x40,
        C {
            pmod: NT | 0x600,
            ..rect(0, 0, 19, 19, 0x8001)
        },
    );
    fill_cur(&mut v, 0);
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(
        w.len(),
        100 - 16,
        "outside mode drops the rectangle with its edges"
    );
    assert_eq!(cur(&v, 2, 2), 0);
    assert_eq!(cur(&v, 1, 2), 0x8001);
}

#[test]
fn local_coordinates_offset_parts() {
    let mut v = Vdp1::new();
    rgb_tex(&mut v);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0xA,
            xy: [100, 50, 0, 0, 0, 0, 0, 0],
            ..C::default()
        },
    );
    put_cmd(
        &mut v,
        0x20,
        C {
            ctrl: 0,
            pmod: RGB | 0xC0,
            srca: 0x200,
            size: 0x102,
            xy: [-10, -5, 0, 0, 0, 0, 0, 0],
            ..C::default()
        },
    );
    put_end(&mut v, 0x40);
    draw(&mut v);
    assert_eq!(bbox(&written(&v, 0)), (90, 45, 97, 46));
}

#[test]
fn gouraud_interpolates_and_clamps() {
    let mut v = Vdp1::new();
    // Table at 0x4000: A red -16, B red +15.
    put_words(&mut v, 0x4000, &[0x4200, 0x421F, 0x4210, 0x4210]);
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 6,
            pmod: NT | 4,
            colr: 0x8010,
            xy: [0, 0, 4, 0, 0, 0, 0, 0],
            grda: 0x4000 / 8,
            ..C::default()
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    let reds: Vec<u16> = (0..5).map(|x| cur(&v, x, 0) & 31).collect();
    assert_eq!(reds, vec![0, 8, 16, 23, 31]);
    assert!((0..5).all(|x| cur(&v, x, 0) & 0xFFE0 == 0x8000));
    // A neutral table leaves the colour.
    put_words(&mut v, 0x4000, &[0x4210; 4]);
    put_cmd(
        &mut v,
        0,
        C {
            pmod: NT | 4,
            grda: 0x4000 / 8,
            ..polygon([0, 2, 3, 2, 3, 4, 0, 4], 0x9234)
        },
    );
    draw(&mut v);
    assert_eq!(cur(&v, 1, 3), 0x9234);
    assert_eq!(gouraud(0x8000 | 20, [31, 0, 16]), 0x8000 | 31);
}

#[test]
fn colour_calculation_modes() {
    let fg = 0x8000 | 10 | 20 << 5 | 30 << 10;
    let bg = 0x8000 | 31 | 4 << 5 | 7 << 10;
    let run = |cc: u16, bgc: u16| {
        let mut v = Vdp1::new();
        fill(&mut v, 0, bgc);
        put_words(&mut v, 0x4000, &[0x4210; 4]);
        put_cmd(
            &mut v,
            0,
            C {
                pmod: NT | cc,
                grda: 0x4000 / 8,
                ..rect(0, 0, 0, 0, fg)
            },
        );
        put_end(&mut v, 0x20);
        draw(&mut v);
        cur(&v, 0, 0)
    };
    assert_eq!(run(0, bg), fg);
    assert_eq!(run(1, bg), half(bg), "shadow halves an RGB background");
    assert_eq!(run(1, 0x1234), 0x1234, "shadow leaves a palette background");
    assert_eq!(run(2, bg), half(fg));
    assert_eq!(run(3, bg), average(fg, bg));
    assert_eq!(run(3, 0x1234), fg, "half-transparency over MSB 0 replaces");
    assert_eq!(run(6, bg), half(fg), "Gouraud (neutral) + half-luminance");
    assert_eq!(run(7, 0x1234), fg);
    // MSB ON sets bit 15 and keeps the rest.
    let mut v = Vdp1::new();
    fill(&mut v, 0, 0x1234);
    put_cmd(
        &mut v,
        0,
        C {
            pmod: NT | 0x8000,
            ..rect(0, 0, 1, 0, 0x8001)
        },
    );
    put_end(&mut v, 0x20);
    draw(&mut v);
    assert_eq!(cur(&v, 0, 0), 0x9234);
    assert_eq!(cur(&v, 2, 0), 0x1234);
}

#[test]
fn jump_assign_call_return_and_skips() {
    let mut v = Vdp1::new();
    put_cmd(
        &mut v,
        0x000,
        C {
            ctrl: 0x2004,
            link: 0x200 / 8,
            ..rect(0, 0, 0, 0, 0x8001)
        },
    ); // call
    put_cmd(
        &mut v,
        0x020,
        C {
            ctrl: 0x4004,
            ..rect(1, 0, 1, 0, 0x8002)
        },
    ); // skip next
    put_cmd(
        &mut v,
        0x040,
        C {
            ctrl: 0x1004,
            link: 0x080 / 8,
            ..rect(2, 0, 2, 0, 0x8003)
        },
    ); // assign
    put_cmd(&mut v, 0x060, rect(3, 0, 3, 0, 0x8004)); // jumped over
    put_cmd(
        &mut v,
        0x080,
        C {
            ctrl: 0x5004,
            link: 0x0C0 / 8,
            ..rect(4, 0, 4, 0, 0x8005)
        },
    ); // skip assign
    put_cmd(&mut v, 0x0A0, rect(5, 0, 5, 0, 0x8006)); // jumped over
    put_end(&mut v, 0x0C0);
    put_cmd(&mut v, 0x200, rect(6, 0, 6, 0, 0x8007));
    put_cmd(
        &mut v,
        0x220,
        C {
            ctrl: 0x3004,
            ..rect(7, 0, 7, 0, 0x8008)
        },
    ); // return
    draw(&mut v);
    let row: Vec<u16> = (0..8).map(|x| cur(&v, x, 0)).collect();
    assert_eq!(row, vec![0x8001, 0, 0x8003, 0, 0, 0, 0x8007, 0x8008]);
    assert_eq!(v.read16(REG + 0x14), 0x0C0 >> 3, "COPR = the end command");
    // A list that loops forever stays bounded by the clocks.
    put_cmd(
        &mut v,
        0,
        C {
            ctrl: 0x1004,
            link: 0,
            ..rect(0, 0, 0, 0, 0x8001)
        },
    );
    v.write16(REG + 4, 1);
    assert!(!v.run(1_000_000));
    assert!(v.drawing());
}

#[test]
fn draw_end_timing_status_and_interrupt() {
    let mut v = Vdp1::new();
    v.write16(REG + 2, 3); // manual change
    put_cmd(&mut v, 0, rect(0, 0, 9, 9, 0x8001));
    put_end(&mut v, 0x20);
    v.write16(REG + 4, 1);
    // polygon: fetch 16 + 10 lines x (2 + 5) + 100 pixels; end fetch 16.
    let total = (16 + 70 + 100 + 16) as u32;
    assert!(!v.run(total - 1));
    assert_eq!(v.read16(REG + 0x10) & 3, 0);
    assert_eq!(v.read16(REG + 0x14), 4);
    assert!(
        v.run(1),
        "the end interrupt fires when the end command is paid for"
    );
    assert_eq!(v.read16(REG + 0x10), 2, "CEF");
    assert!(!v.run(1000));
    v.vblank_in();
    vbout(&mut v);
    assert_eq!(v.read16(REG + 0x10), 1, "BEF after the change");
    assert_eq!(v.read16(REG + 0x12), 4, "LOPR");
    // A draw cut by the change (transfer-over) leaves BEF clear.
    put_cmd(&mut v, 0, rect(0, 0, 200, 200, 0x8001));
    v.write16(REG + 2, 3);
    v.write16(REG + 4, 1);
    v.run(50);
    vbout(&mut v);
    assert_eq!(v.read16(REG + 0x10), 0);
}

#[test]
fn forced_termination_stops_the_draw() {
    let mut v = Vdp1::new();
    put_cmd(&mut v, 0, rect(0, 0, 99, 99, 0x8001));
    put_cmd(&mut v, 0x20, rect(0, 0, 99, 99, 0x8002));
    put_end(&mut v, 0x40);
    v.write16(REG + 4, 1);
    v.run(100);
    v.write16(REG + 0x0C, 0);
    assert!(!v.drawing());
    assert!(!v.run(1_000_000));
    assert_eq!(v.read16(REG + 0x10) & 2, 0);
    assert_eq!(cur(&v, 0, 0), 0x8001);
}

#[test]
fn one_cycle_mode_changes_and_erases_every_field() {
    let mut v = Vdp1::new();
    v.write16(REG + 6, 0x1234); // EWDR
    v.write16(REG + 8, 0); // EWLR
    v.write16(REG + 0x0A, 64 << 9 | 255); // EWRR: the whole 512 x 256
    v.write16(REG + 2, 0); // one-cycle
    v.write16(REG + 4, 2); // draw at every change
    put_cmd(&mut v, 0, rect(10, 10, 10, 10, 0x8001));
    put_end(&mut v, 0x20);
    vbout(&mut v);
    assert_eq!(v.draw_fb, 1);
    assert!(v.drawing());
    while !v.run(1000) {}
    assert_eq!(px(&v, 1, 10, 10), 0x8001);
    v.vblank_in();
    vbout(&mut v);
    // fb1 is shown, fb0 (erased while it was shown) is drawn.
    let d = v.display();
    assert_eq!(
        u16::from_be_bytes([d.fb[(10 * 512 + 10) * 2], d.fb[(10 * 512 + 10) * 2 + 1]]),
        0x8001
    );
    assert!(v.fb[0].chunks(2).all(|p| p == [0x12, 0x34]));
    // The CPU sees the draw buffer.
    assert_eq!(v.read16(0x80000), 0x1234);
}

#[test]
fn manual_change_and_erase_act_once_per_write() {
    let mut v = Vdp1::new();
    v.write16(REG + 6, 0x5555);
    v.write16(REG + 8, 0);
    v.write16(REG + 0x0A, 1 << 9); // 8 x 1
    v.write16(REG + 2, 3); // change
    vbout(&mut v);
    assert_eq!(v.draw_fb, 1);
    vbout(&mut v);
    assert_eq!(v.draw_fb, 1, "no write, no change");
    fill(&mut v, 0, 0x0F0F);
    v.write16(REG + 2, 2); // erase in the next field
    vbout(&mut v);
    assert_eq!(px(&v, 0, 0, 0), 0x0F0F);
    vbout(&mut v);
    assert_eq!(v.draw_fb, 1);
    assert_eq!(px(&v, 0, 7, 0), 0x5555);
    assert_eq!(px(&v, 0, 8, 0), 0x0F0F);
    assert_eq!(px(&v, 0, 0, 1), 0x0F0F);
}

#[test]
fn vblank_erase_is_limited_by_the_blank() {
    let mut v = Vdp1::new();
    v.write16(REG + 6, 0x7FFF);
    v.write16(REG + 8, 0);
    v.write16(REG + 0x0A, 64 << 9 | 255);
    v.write16(REG + 2, 3);
    vbout(&mut v); // latch the erase registers with a change
    v.write16(REG, 8); // VBE
    v.write16(REG + 2, 3);
    let disp = v.draw_fb ^ 1;
    v.vblank_in();
    for _ in 0..11 {
        v.run(1708);
    }
    vbout(&mut v);
    // 11 lines + the line to the change: 12 x 1508 = 18096 pixels = 35
    // rows + 176.
    assert_eq!(px(&v, disp, 511, 34), 0x7FFF);
    assert_eq!(px(&v, disp, 175, 35), 0x7FFF);
    assert_eq!(px(&v, disp, 176, 35), 0);
    assert_eq!(v.draw_fb, disp, "erased buffer becomes the draw buffer");
}

#[test]
fn eight_bit_frame_buffer() {
    let mut v = Vdp1::new();
    v.write16(REG, 1); // high resolution, 8 bits/pixel
    v.write16(REG + 6, 0xABCD);
    v.write16(REG + 8, 0);
    v.write16(REG + 0x0A, 1 << 9); // 16 pixels
    v.write16(REG + 2, 3);
    vbout(&mut v);
    v.write16(REG + 2, 2);
    vbout(&mut v);
    vbout(&mut v);
    let disp = v.draw_fb ^ 1;
    assert_eq!(&v.fb[disp][..4], &[0xAB, 0xCD, 0xAB, 0xCD]);
    assert_eq!(v.fb[disp][16], 0);
    put_cmd(&mut v, 0, rect(600, 0, 601, 0, 0x1234));
    put_end(&mut v, 0x20);
    draw(&mut v);
    let f = &v.fb[v.draw_fb];
    assert_eq!((f[599], f[600], f[601], f[602]), (0, 0x34, 0x34, 0));
    let d = v.display();
    assert!(d.bits8 && d.width == 1024 && !d.rotate);
    let views = v.debug_views();
    assert_eq!((views[0].1, views[0].2), (1024, 256));
}

#[test]
fn double_interlace_draws_one_field_parity() {
    let mut v = Vdp1::new();
    v.write16(REG + 2, 0x0C); // DIE, DIL = odd lines
    vbout(&mut v);
    put_cmd(&mut v, 0, rect(0, 0, 3, 3, 0x8001));
    put_end(&mut v, 0x20);
    draw(&mut v);
    let w = written(&v, 0);
    assert_eq!(bbox(&w), (0, 0, 3, 1), "lines 1 and 3 land in rows 0 and 1");
    assert_eq!(w.len(), 8);
}

#[test]
fn high_speed_shrink_samples_even_or_odd_texels() {
    let sample = |pmod: u16, fbcr: u16| {
        let mut v = Vdp1::new();
        for x in 0..16u16 {
            v.write16(0x1000 + x as u32 * 2, 0x8000 | x);
        }
        v.write16(REG + 2, fbcr);
        vbout(&mut v);
        put_cmd(
            &mut v,
            0,
            C {
                ctrl: 1,
                pmod: RGB | 0xC0 | pmod,
                srca: 0x200,
                size: 0x201,
                xy: [0, 0, 0, 0, 5, 0, 0, 0],
                ..C::default()
            },
        );
        put_end(&mut v, 0x20);
        draw(&mut v);
        (0..6).map(|x| cur(&v, x, 0) & 15).collect::<Vec<u16>>()
    };
    assert_eq!(sample(0, 0), vec![0, 2, 5, 8, 10, 13]);
    assert_eq!(sample(0x1000, 0), vec![0, 2, 4, 8, 10, 12]);
    assert_eq!(sample(0x1000, 0x10), vec![1, 3, 5, 9, 11, 13]);
}

#[test]
fn pre_clipping_reverses_lines_entering_the_area() {
    // 16 x 1, 4 bpp: 1 F 2 3 4 5 6 7 | 8 9 A B C F D E, sprite at x = -2.
    let run = |pclp: u16| {
        let mut v = Vdp1::new();
        put_bytes(
            &mut v,
            0x2000,
            &[0x1F, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCF, 0xDE],
        );
        put_cmd(
            &mut v,
            0,
            C {
                ctrl: 0,
                pmod: pclp,
                colr: 0x100,
                srca: 0x400,
                size: 0x201,
                xy: [-2, 0, 0, 0, 0, 0, 0, 0],
                ..C::default()
            },
        );
        put_end(&mut v, 0x20);
        draw(&mut v);
        (0..14).map(|x| cur(&v, x, 0)).collect::<Vec<u16>>()
    };
    let fwd = run(0x800);
    assert_eq!(fwd[0], 0x102);
    assert_eq!(fwd[10], 0x10C);
    assert_eq!(
        &fwd[11..],
        &[0, 0, 0],
        "forward: stops at the second end code"
    );
    let rev = run(0);
    assert_eq!(
        &rev[12..],
        &[0x10D, 0x10E],
        "reversed: read from the right end"
    );
    assert_eq!(rev[11], 0);
    assert_eq!(rev[0], 0x102);
}

#[test]
fn mode_register_reports_the_settings() {
    let mut v = Vdp1::new();
    v.write16(REG, 0x0B);
    v.write16(REG + 2, 0x1E);
    v.write16(REG + 4, 2);
    assert_eq!(
        v.read16(REG + 0x16),
        0x1000 | 0x100 | 0x80 | 0x40 | 0x20 | 0x10 | 0x8 | 3
    );
    assert_eq!(v.read8(REG + 0x16), 0x11);
}

fn busy_scene(v: &mut Vdp1) {
    rgb_tex(v);
    put_words(v, 0x4000, &[0x4200, 0x421F, 0x7FFF, 0x0000]);
    put_cmd(
        v,
        0,
        C {
            ctrl: 2,
            pmod: RGB | 0xC4,
            srca: 0x200,
            size: 0x102,
            xy: [10, 10, 60, 20, 50, 70, 5, 40],
            grda: 0x800,
            ..C::default()
        },
    );
    put_cmd(
        v,
        0x20,
        C {
            pmod: NT | 3,
            ..polygon([0, 0, 90, 10, 80, 90, 20, 60], 0xA0A0)
        },
    );
    put_cmd(
        v,
        0x40,
        C {
            ctrl: 5,
            pmod: NT | 7,
            colr: 0x8F0F,
            xy: [3, 3, 70, 9, 33, 80, 1, 50],
            grda: 0x800,
            ..C::default()
        },
    );
    put_end(v, 0x60);
    v.write16(REG + 2, 0);
    v.write16(REG + 4, 2);
}

#[test]
fn savestate_round_trip_mid_draw() {
    let mut a = Vdp1::new();
    busy_scene(&mut a);
    vbout(&mut a);
    a.run(500);
    let mut w = aruan_snap::Writer::new();
    a.save(&mut w);
    let mut b = Vdp1::new();
    b.load(&mut aruan_snap::Reader::new(&w.buf)).unwrap();
    for _ in 0..3 {
        let ea = a.run(5000);
        let eb = b.run(5000);
        assert_eq!(ea, eb);
        a.vblank_in();
        b.vblank_in();
        vbout(&mut a);
        vbout(&mut b);
    }
    assert!(a.fb[0][..] == b.fb[0][..] && a.fb[1][..] == b.fb[1][..]);
    assert_eq!(a.regs(), b.regs());
    assert!(
        Vdp1::new()
            .load(&mut aruan_snap::Reader::new(&[1, 2, 3]))
            .is_err()
    );
}

#[test]
fn drawing_is_deterministic() {
    let go = || {
        let mut v = Vdp1::new();
        busy_scene(&mut v);
        for _ in 0..4 {
            vbout(&mut v);
            v.run(30000);
            v.vblank_in();
            v.run(4000);
        }
        (
            v.fb[0].to_vec(),
            v.fb[1].to_vec(),
            v.regs(),
            v.debug_report(),
        )
    };
    let a = go();
    assert!(a == go());
    assert!(a.0.iter().any(|&b| b != 0) || a.1.iter().any(|&b| b != 0));
}

fn fill_cur(v: &mut Vdp1, c: u16) {
    let b = v.draw_fb;
    fill(v, b, c);
}

#[test]
fn steppers_match_direct_evaluation() {
    use super::raster::{Step, lerp};
    let mut s: u32 = 7;
    let mut rnd = |n: i32| {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        (s % n as u32) as i32
    };
    for _ in 0..2000 {
        let (a, b, n) = (rnd(4096) - 2048, rnd(4096) - 2048, rnd(600));
        for (j0, dir) in [(0, 1), (n, -1)] {
            let mut st = Step::lerp(a, b, n, j0, dir);
            for k in 0..=n {
                assert_eq!(st.v, lerp(a, b, j0 + dir * k, n), "a={a} b={b} n={n}");
                st.next();
            }
        }
        let (w, m) = (8 * (1 + rnd(63)), rnd(1000));
        let mut st = Step::new(0, w as i64, 0, m as i64 + 1, m, -1);
        for j in (0..=m).rev() {
            assert_eq!(st.v as i64, j as i64 * w as i64 / (m as i64 + 1));
            st.next();
        }
    }
}

/// Batsugun's mode change copies its command list 4 tables short of the
/// list's END, so the walk runs on into VRAM the game never wrote. With
/// all-zero power-on VRAM (0x0000 = "normal sprite, jump next") that walk
/// wrapped through VRAM forever and the game hung polling CEF.
#[test]
fn a_list_running_into_unwritten_vram_ends() {
    let mut v = Vdp1::new();
    // Skip-assign chain into the table area, then skipped tables, then
    // memory nobody wrote.
    put_cmd(&mut v, 0, rect(0, 0, 3, 3, 0x8001));
    put_cmd(
        &mut v,
        0x20,
        C {
            ctrl: 0x5002,
            link: 0x3E80 / 8,
            ..C::default()
        },
    );
    for a in (0x3E80..0x3F20).step_by(0x20) {
        put_cmd(
            &mut v,
            a,
            C {
                ctrl: 0x4001,
                pmod: 0x0880,
                ..C::default()
            },
        );
    }
    v.write16(REG + 4, 1);
    let mut ended = false;
    for _ in 0..100 {
        if v.run(1000) {
            ended = true;
            break;
        }
    }
    assert!(ended, "the draw never ended");
    assert_eq!(v.read16(REG + 0x10) & 2, 2, "CEF");
    assert_eq!(
        v.read16(REG + 0x14),
        0x3F20 >> 3,
        "the END met is the first unwritten table"
    );
    assert_eq!(cur(&v, 3, 3), 0x8001);
    assert_eq!(v.vram[0x7FFFF], POWER_ON_VRAM);
}

/// Sega Rally's road quads reach far past the screen: 44% of the pixel
/// steps of a race frame fell outside the system clipping area. Charged a
/// clock each, the draws overran the display period; the game stops a
/// late draw at V-blank-in (ENDR) and a frame without the car was shown.
/// The hardware draws 24 million pixels a second (Sega's system
/// overview, ST-103), so the steps the clipping rejects cannot cost a
/// drawing cycle each.
#[test]
fn steps_outside_the_system_clip_cost_no_drawing_time() {
    let p = |x0: i32, x1: i32| raster::Prim {
        cmd_addr: 0,
        shape: Shape::Line,
        v: [[x0, 5], [x1, 5], [0, 0], [0, 0]],
        pmod: NT,
        color: 0x8001,
        clut: [0; 16],
        tex_addr: 0,
        tex_w: 0,
        tex_h: 0,
        flip_h: false,
        flip_v: false,
        gouraud: [0x4210; 4],
        sys_clip: [99, 99],
        user_clip: [0, 0, 99, 99],
    };
    let mut fb = vec![0u8; FB_SIZE];
    let vram = vec![0u8; VRAM_SIZE];
    let mut t = raster::Target {
        fb: &mut fb,
        bits8: false,
        width: 512,
        height: 256,
        die: false,
        dil: false,
        eos: false,
    };
    let line = raster::LINE_SETUP + raster::PRECLIP_TEST;
    // 200 steps, 100 of them on screen.
    assert_eq!(raster::draw(&p(-100, 99), &vram, &mut t), line + 100);
    assert_eq!(raster::draw(&p(0, 199), &vram, &mut t), line + 100);
    assert_eq!(raster::draw(&p(0, 99), &vram, &mut t), line + 100);
}

/// The renderer asks for the sprite job every field. A job handed out
/// only once made every field after a frame change fall back to the
/// native buffer stretched: every second field of a 30 fps game (Sega
/// Rally: 1217 of 2400 fields), almost every field of games that keep a
/// picture up (Burning Rangers: 2248 of 2400) — the "1x-looking" picture
/// at 4x. The job now stays valid while its buffer is shown.
#[test]
fn the_sprite_job_lasts_while_its_buffer_is_shown() {
    let mut v = Vdp1::new();
    v.set_gpu_jobs(true);
    put_cmd(&mut v, 0, rect(0, 0, 3, 3, 0x8001));
    put_end(&mut v, 0x20);
    v.write16(REG + 6, 0);
    v.write16(REG + 8, 0);
    v.write16(REG + 0x0A, 64 << 9 | 255);
    v.write16(REG + 4, 2);
    v.write16(REG + 2, 3); // manual change
    vbout(&mut v);
    while !v.run(1000) {}
    v.write16(REG + 2, 3);
    vbout(&mut v); // the drawn buffer goes on display
    let first = v.take_sprite_job().expect("job");
    assert_eq!(first.prims.len(), 1);
    // Later fields without a change: the same picture.
    for _ in 0..3 {
        v.vblank_in();
        vbout(&mut v);
        let again = v.take_sprite_job().expect("job while the buffer is shown");
        assert_eq!((again.serial, again.prims.len()), (first.serial, 1));
        assert!(again.native == first.native);
    }
    // An erase of the shown buffer ends it.
    v.write16(REG + 2, 2);
    vbout(&mut v);
    vbout(&mut v);
    assert!(v.take_sprite_job().is_none());
    assert!(v.display_serial() > first.serial);
    assert!(v.sprite_job_stats().iter().any(|e| e.0 == "job"));
}

/// Panzer Dragoon flips the buffers without drawing into the one coming
/// up, so it shows a picture drawn before (480 of 2400 fields of the
/// intro had no job and were shown at 1x). A buffer nothing touched since
/// its job was made keeps that job.
#[test]
fn a_buffer_shown_again_untouched_keeps_its_job() {
    let mut v = Vdp1::new();
    v.set_gpu_jobs(true);
    put_cmd(&mut v, 0, rect(0, 0, 3, 3, 0x8001));
    put_end(&mut v, 0x20);
    v.write16(REG + 2, 3);
    v.write16(REG + 4, 1); // draw now, on buffer 0
    while !v.run(1000) {}
    vbout(&mut v); // buffer 0 shown: a job
    let a = v.take_sprite_job().expect("job");
    assert_eq!(a.prims.len(), 1);
    v.write16(REG + 2, 3);
    vbout(&mut v); // buffer 1 shown: nothing drawn on it
    assert!(v.take_sprite_job().is_none());
    v.write16(REG + 2, 3);
    vbout(&mut v); // buffer 0 again, untouched
    let b = v.take_sprite_job().expect("the earlier job again");
    assert!(b.native == a.native && b.prims.len() == 1);
    assert!(b.serial > a.serial);
    // Touched by the CPU while it was the draw buffer: no job.
    v.write16(REG + 2, 3);
    vbout(&mut v); // buffer 1 shown, 0 is drawn on
    v.write16(0x80000, 0x1234);
    v.write16(REG + 2, 3);
    vbout(&mut v);
    assert!(v.take_sprite_job().is_none());
}

/// V-blank-out plus the line to the field latch.
fn vbout(v: &mut Vdp1) {
    v.vblank_out();
    v.run(LATCH_DELAY);
}

/// A trigger immediately followed by automatic drawing at V-blank-out
/// must not leave the first few sprites of the next field on this one.
#[test]
fn automatic_field_does_not_overlay_the_next_shadow() {
    let mut v = Vdp1::new();
    v.write16(REG + 4, 2);
    put_cmd(&mut v, 0, rect(0, 0, 63, 31, 0x801f));
    put_end(&mut v, 0x20);
    vbout(&mut v);
    assert!(v.run(10000));
    v.vblank_in();
    v.write16(REG + 4, 0);
    put_cmd(&mut v, 0, rect(0, 0, 63, 31, 0x1400));
    v.vblank_out();
    v.run(96);
    v.write16(REG + 4, 1);
    v.write16(REG + 4, 2);
    v.run(LATCH_DELAY - 96);
    assert_eq!(&v.display().fb[..2], &0x801fu16.to_be_bytes());
    assert!(v.run(10000));
    assert_eq!(&v.draw_fb()[..2], &0x1400u16.to_be_bytes());
}

/// Panzer Dragoon's intro: VBE set at V-blank-in, FBCR = 3 written right
/// after V-blank-out. The VDP1 latches FBCR one line after V-blank-out,
/// so that vertical blank's erase and the change belong together: the
/// shown page is erased as it becomes the draw buffer. Changing at
/// V-blank-out itself erased the page still on screen and changed a field
/// later — one field in three showed the text half erased.
#[test]
fn vblank_erase_and_a_change_written_after_vblank_out_go_together() {
    let mut v = Vdp1::new();
    v.write16(REG + 6, 0); // erase colour
    v.write16(REG + 8, 0);
    v.write16(REG + 0x0A, 8 << 9 | 7); // 64 x 8
    v.write16(REG + 2, 3);
    put_cmd(&mut v, 0, rect(0, 0, 63, 7, 0x8001));
    put_end(&mut v, 0x20);
    v.write16(REG + 4, 1); // page 1 on buffer 0
    while !v.run(1000) {}
    vbout(&mut v); // page 1 shown
    put_cmd(&mut v, 0, rect(0, 0, 63, 7, 0x8002));
    v.write16(REG + 4, 1); // page 2 on buffer 1
    while !v.run(1000) {}
    let shown = |v: &Vdp1| {
        let d = v.display();
        u16::from_be_bytes([d.fb[0], d.fb[1]])
    };
    assert_eq!(shown(&v), 0x8001);
    // The game's vertical blank.
    v.vblank_in();
    v.write16(REG, 8); // VBE
    for _ in 0..20 {
        v.run(1708);
    }
    v.vblank_out();
    v.run(300);
    v.write16(REG, 0);
    v.write16(REG + 2, 3);
    assert_eq!(
        shown(&v),
        0x8001,
        "the shown page is not erased before the latch"
    );
    v.run(LATCH_DELAY);
    assert_eq!(
        shown(&v),
        0x8002,
        "the change happens at this field's latch"
    );
    assert_eq!(cur(&v, 0, 0), 0, "the page taken off screen was erased");
    // Later fields keep page 2 intact.
    for _ in 0..3 {
        v.vblank_in();
        v.run(30_000);
        vbout(&mut v);
        assert_eq!(shown(&v), 0x8002);
    }
}

/// Batsugun splits its clear: a V-blank erase of rows 0-109 (EWRR 506D)
/// and a polygon over rows 110-239. The erase runs from V-blank-in to the
/// frame change one line after V-blank-out: 24 lines x 1508 = 36192 pixels
/// in NTSC 320 x 240. The budget it had (33176, then Table 4.5's 34684)
/// left rows 104-109 / 108-109 unerased and sprite trails piled up there.
#[test]
fn vblank_erase_clears_batsugun_rows_and_stays_finite() {
    let run = |ewrr: u16| {
        let mut v = Vdp1::new();
        v.write16(REG + 6, 0x7FFF);
        v.write16(REG + 8, 0);
        v.write16(REG + 0x0A, ewrr);
        v.write16(REG + 2, 3);
        vbout(&mut v);
        // NTSC, 240 display lines: 23 blank lines of 1708 clocks.
        v.vblank_in();
        v.write16(REG, 8);
        v.write16(REG + 2, 3);
        for _ in 0..23 {
            v.run(1708);
        }
        let disp = v.draw_fb ^ 1;
        vbout(&mut v);
        (v, disp)
    };
    let (v, disp) = run(0x506D);
    for y in 0..110 {
        assert_eq!(px(&v, disp, 0, y), 0x7FFF, "row {y}");
        assert_eq!(px(&v, disp, 319, y), 0x7FFF, "row {y}");
    }
    assert_eq!(px(&v, disp, 0, 110), 0, "only the rectangle");
    assert_eq!(px(&v, disp, 320, 0), 0);
    // The whole screen does not fit: 36192 = 113 rows of 320 + 32.
    let (v, disp) = run(40 << 9 | 239);
    assert_eq!(px(&v, disp, 31, 113), 0x7FFF);
    assert_eq!(px(&v, disp, 32, 113), 0);
    assert_eq!(px(&v, disp, 0, 239), 0);
}

#[test]
fn manual_repeat_keeps_the_picture_until_the_requested_swap() {
    let mut v = Vdp1::new();
    v.write16(REG + 6, 0x8123);
    v.write16(REG + 10, 8 << 9 | 7);
    v.write16(REG + 2, 3);
    vbout(&mut v);
    let shown = v.draw_fb ^ 1;
    v.vblank_in();
    v.write16(REG, 8);
    v.run(1708 * 4);
    v.write16(REG, 0);
    vbout(&mut v);
    assert_eq!(px(&v, shown, 0, 0), 0);
    v.vblank_in();
    v.run(1708 * 4);
    v.write16(REG + 2, 3);
    vbout(&mut v);
    assert_eq!(v.draw_fb, shown);
    assert_eq!(px(&v, shown, 0, 0), 0x8123);
}

#[test]
fn wide_clock_erase_covers_the_last_visible_strip() {
    let mut v = Vdp1::new();
    v.set_display_area(352, 224);
    v.write16(REG + 6, 0x8123);
    v.write16(REG + 10, 44 << 9 | 224);
    v.write16(REG + 2, 3);
    v.vblank_out();
    v.run(1820);
    v.vblank_in();
    v.write16(REG, 8);
    v.write16(REG + 2, 3);
    v.run(39 * 1820);
    v.vblank_out();
    v.run(1820);
    assert_eq!(px(&v, v.draw_fb, 351, 182), 0x8123);
    assert_eq!(px(&v, v.draw_fb, 351, 184), 0x8123);
    assert_eq!(px(&v, v.draw_fb, 0, 185), 0);
}

#[test]
fn last_pass_replays_over_the_first_pass_pixels() {
    let mut v = Vdp1::new();
    v.set_gpu_jobs(true);
    for (x, color) in [(0, 0x801f), (8, 0x83e0)] {
        put_cmd(&mut v, 0, rect(x, 0, x + 3, 3, color));
        put_end(&mut v, 0x20);
        v.write16(REG + 4, 1);
        while !v.run(1000) {}
    }
    v.write16(REG + 2, 3);
    vbout(&mut v);
    let job = v.take_sprite_job().expect("replay the last draw");
    assert_eq!(job.prims.len(), 1);
    assert_eq!(&job.base[..2], &0x801fu16.to_be_bytes());
    assert_eq!(&job.native[16..18], &0x83e0u16.to_be_bytes());
}
