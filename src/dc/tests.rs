//! Dreamcast unit tests: no disc, no BIOS — small inputs built here.

use super::aica::{AUDIO_HZ, Aica, SH4_PER_SAMPLE};
use super::disc::descramble;
use super::maple::{Maple, formatted_vmu};
use super::pvr::regs::*;
use super::pvr::soft;
use super::pvr::ta::{self, Ta};
use super::pvr::tex::twiddle;
use super::pvr::{Pvr, Vram, VramWrite, wr32_area32};

/// The boot loader's scrambled order, applied (the inverse of
/// `descramble`), for the round trip.
fn scramble(src: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(src.len());
    let mut seed = src.len() as u32 & 0xFFFF;
    let mut next = || {
        seed = (seed.wrapping_mul(2109).wrapping_add(9273)) & 0x7FFF;
        (seed + 0xC000) & 0xFFFF
    };
    let mut pos = 0usize;
    let mut left = src.len();
    let mut chunk = 2048 * 1024;
    while chunk >= 32 {
        while left >= chunk {
            let slices = chunk / 32;
            let mut idx: Vec<usize> = (0..slices).collect();
            for i in (0..slices).rev() {
                let x = ((next() as usize) * i) >> 16;
                idx.swap(i, x);
                let o = pos + 32 * idx[i];
                out.extend_from_slice(&src[o..o + 32]);
            }
            left -= chunk;
            pos += chunk;
        }
        chunk >>= 1;
    }
    out.extend_from_slice(&src[pos..]);
    out
}

#[test]
fn descramble_undoes_the_boot_loaders_order() {
    let data: Vec<u8> = (0..70_001u32).map(|i| (i * 7 + i / 300) as u8).collect();
    let s = scramble(&data);
    assert_ne!(s, data);
    assert_eq!(descramble(&s), data);
}

#[test]
fn twiddled_order_interleaves_v_then_u() {
    // 2 x 2: (0,0) (0,1) (1,0) (1,1) — v is the low bit.
    assert_eq!(twiddle(0, 0, 8, 8), 0);
    assert_eq!(twiddle(0, 1, 8, 8), 1);
    assert_eq!(twiddle(1, 0, 8, 8), 2);
    assert_eq!(twiddle(1, 1, 8, 8), 3);
    // Wide textures stack square blocks along u.
    assert_eq!(twiddle(8, 0, 16, 8), 64);
}

fn devinfo(m: &mut Maple, dest: u32) -> Vec<u32> {
    let mut ram = super::bus::Ram::new();
    let put = |ram: &mut super::bus::Ram, a: usize, v: u32| ram.put(a, &v.to_le_bytes());
    put(&mut ram, 0x100, 0x8000_0000); // last, port 0, 1 word
    put(&mut ram, 0x104, 0x0C00_1000); // result at 0x1000
    put(&mut ram, 0x108, 1 | dest << 8); // device info request
    m.dma(&mut ram, 0x0C00_0100);
    (0..40)
        .map(|i| u32::from_le_bytes(ram[0x1000 + i * 4..0x1004 + i * 4].try_into().unwrap()))
        .collect()
}

#[test]
fn maple_transfer_takes_bus_time_for_its_words() {
    // A Visual Memory block read: 3 words out, 131 back. At 2 Mbit/s that
    // is about 2.2 ms of bus time; the DMA end interrupt comes then (a
    // fixed 0.1 ms made Legacy of Kain's card library lose the read).
    let mut m = Maple::new();
    let mut ram = super::bus::Ram::new();
    let put = |ram: &mut super::bus::Ram, a: usize, v: u32| ram.put(a, &v.to_le_bytes());
    put(&mut ram, 0x100, 0x8000_0002); // last, port 0, 3 words
    put(&mut ram, 0x104, 0x0C00_1000);
    put(&mut ram, 0x108, 11 | 0x01 << 8 | 2 << 24); // block read, VMU
    put(&mut ram, 0x10C, super::maple::FUNC_MEMCARD);
    put(&mut ram, 0x110, 255u32.swap_bytes());
    let read = m.dma(&mut ram, 0x0C00_0100);
    assert_eq!(read, (3 + 2 + 131) * super::maple::MAPLE_WORD_CLOCKS);
    // A controller condition request is short.
    put(&mut ram, 0x100, 0x8000_0001);
    put(&mut ram, 0x108, 9 | 0x20 << 8 | 1 << 24);
    put(&mut ram, 0x10C, 0x0100_0000);
    let poll = m.dma(&mut ram, 0x0C00_0100);
    assert!(poll < read / 10, "poll {poll} read {read}");
    assert!(poll >= 6 * super::maple::MAPLE_WORD_CLOCKS, "poll {poll}");
}

#[test]
fn visual_memory_reports_one_read_per_block() {
    // Function data for the memory card in the host's word order: one
    // partition, 512-byte blocks, 4 writes and 1 read per block. With
    // the bytes reversed games read in four phases and gave up on the
    // card ("Memory card not ready" in Sonic Adventure).
    let mut m = Maple::new();
    let r = devinfo(&mut m, 0x01);
    assert_eq!(r[0] & 0xFF, 5);
    assert_eq!(r[1], 0x0E00_0000);
    assert_eq!(r[4], 0x0041_0F00);
    let c = devinfo(&mut m, 0x20);
    assert_eq!(c[1], 0x0100_0000, "controller function");
    assert_eq!(
        (c[0] >> 16) & 0xFF,
        0x21,
        "controller reports the VMU in slot 1"
    );
}

#[test]
fn fresh_visual_memory_is_formatted() {
    let v = formatted_vmu();
    let root = 255 * 512;
    assert!(v[root..root + 16].iter().all(|&b| b == 0x55));
    let fat = 254 * 512;
    let fat_entry = |b: usize| u16::from_le_bytes([v[fat + b * 2], v[fat + b * 2 + 1]]);
    assert_eq!(fat_entry(255), 0xFFFA);
    assert_eq!(fat_entry(253), 252);
    assert_eq!(fat_entry(241), 0xFFFA);
    assert_eq!(fat_entry(0), 0xFFFC);
}

fn feed(t: &mut Ta, words: &[u32]) {
    for &w in words {
        t.write(w);
    }
}

fn f(x: f32) -> u32 {
    x.to_bits()
}

/// An opaque, non-textured, packed-colour triangle strip.
fn opaque_triangle(t: &mut Ta, color: u32, pts: [(f32, f32); 3], z: f32) {
    // Global: polygon, opaque list, gouraud, packed colour.
    let pcw = 4 << 29 | 2;
    // ISP: depth compare "greater or equal", no culling.
    feed(t, &[pcw, 6 << 29, 0x2000_0000 | 1 << 20, 0, 0, 0, 0, 0]);
    for (i, (x, y)) in pts.iter().enumerate() {
        let end = if i == 2 { 1 << 28 } else { 0 };
        feed(t, &[7 << 29 | end, f(*x), f(*y), f(z), 0, 0, color, 0]);
    }
    feed(t, &[0; 8]); // end of list
}

#[test]
fn ta_collects_a_strip_and_flags_the_list_end() {
    let mut t = Ta::new();
    t.list_init(0);
    opaque_triangle(
        &mut t,
        0xFFFF_0000,
        [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)],
        1.0,
    );
    let l = &t.cur.lists[ta::OPAQUE];
    assert_eq!(l.polys.len(), 1);
    assert_eq!(l.polys[0].count, 3);
    assert_eq!(l.verts[1].x, 10.0);
    assert_eq!(t.irq, super::holly::nrm::OPAQUE_DONE);
}

/// A list set that took parameters but no polygon (every list opened by
/// an empty global parameter and closed by an end of list) leaves empty
/// object lists: a render of its base draws the background only. The TA
/// skipped such sets and the render fell back to the OLD set of the same
/// base: Resident Evil Code Veronica's pause (two parameter bases, empty
/// sets while the menu fades in) alternated a stale scene with black.
#[test]
fn an_empty_list_set_replaces_the_old_one_at_its_base() {
    let mut t = Ta::new();
    for base in [0, 0x40_0000] {
        t.list_init(base);
        opaque_triangle(&mut t, 0xFFFF_0000, [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)], 1.0);
    }
    for base in [0, 0x40_0000] {
        t.list_init(base);
        for l in 0..5u32 {
            feed(&mut t, &[4 << 29 | l << 24, 0, 0, 0, 0, 0, 0, 0]);
            feed(&mut t, &[0; 8]);
        }
    }
    // Being built (0x400000) and stored (0): both empty now.
    for base in [0x40_0000, 0] {
        let l = t.take_for_render(base);
        assert!(l.lists.iter().all(|l| l.is_empty()), "base {base:X} drew an old set");
    }
    // A list init with no parameter at all writes nothing: the object
    // lists in VRAM are the old ones.
    t.list_init(0);
    t.list_init(0x40_0000);
    let mut u = Ta::new();
    u.list_init(0);
    opaque_triangle(&mut u, 0xFFFF_0000, [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)], 1.0);
    u.list_init(0x40_0000);
    assert_eq!(u.take_for_render(0).lists[ta::OPAQUE].polys.len(), 1);
}

#[test]
fn intensity_header_with_offset_carries_face_colours_after_four_unused_words() {
    let mut t = Ta::new();
    t.list_init(0);
    let f = |v: f32| v.to_bits();
    // Opaque polygon, intensity mode 1, textured, offset, gouraud: the
    // 64-byte header. Words 4-7 are unused (garbage here).
    let pcw = 4 << 29 | 2 << 4 | 8 | 4 | 2;
    let junk = 0x4321_0000;
    feed(
        &mut t,
        &[pcw, 6 << 29, 0x2000_0000, 0x0800_0000, junk, junk, junk, junk],
    );
    // Face colour (A, R, G, B) then face offset colour.
    feed(
        &mut t,
        &[f(1.0), f(1.0), f(0.5), f(0.25), f(1.0), f(0.0), f(0.0), f(0.5)],
    );
    // Intensity mode 2 polygons keep the previous face colours.
    feed(&mut t, &[pcw | 3 << 4, 6 << 29, 0x2000_0000, 0x0800_0000, 0, 0, 0, 0]);
    for i in 0..3 {
        let end = if i == 2 { 1 << 28 } else { 0 };
        feed(
            &mut t,
            &[7 << 29 | end, f(i as f32), f(0.0), f(1.0), 0, 0, f(1.0), f(1.0)],
        );
    }
    feed(&mut t, &[0; 8]);
    let l = &t.cur.lists[ta::OPAQUE];
    assert_eq!(l.verts[0].base, 0xFFFF_8040);
    assert_eq!(l.verts[0].offset, 0xFF00_0080);
}

#[test]
fn blanked_video_output_shows_the_border_colour() {
    // A 640 x 480 RGB565 frame buffer full of leftovers.
    let mut pvr = Pvr::new();
    let mut vram = Vram::new();
    for a in (0..640 * 480 * 2).step_by(4) {
        wr32_area32(&mut vram, a, 0x1234_5678);
    }
    pvr.set(FB_R_CTRL, 1 | 1 << 2);
    pvr.set(FB_R_SIZE, (640 * 2 / 4 - 1) | 479 << 10 | 1 << 20);
    pvr.set(VO_BORDER_COL, 0x0011_2233);
    pvr.set(VO_CONTROL, 8);
    let mut out = Vec::new();
    let (w, h) = pvr.picture(&vram, &mut out);
    assert_eq!((w, h), (640, 480));
    assert!(out.iter().all(|&p| p == 0x0011_2233));
    // Unblanked, the frame buffer shows.
    pvr.set(VO_CONTROL, 0);
    pvr.picture(&vram, &mut out);
    assert!(out.iter().all(|&p| p != 0x0011_2233));
}

/// A PVR set up for a 64 x 64 render into a 565 frame buffer at 0.
fn small_render(pvr: &mut Pvr, vram: &mut Vram) {
    pvr.set(REGION_BASE, 0x10_0000);
    // One region entry for tile (1, 1): last, all lists present.
    let ctl = 0x8000_0000 | 1 << 8 | 1 << 2;
    for (k, v) in [ctl, 0, 0x8000_0000, 0x8000_0000, 0x8000_0000, 0x8000_0000]
        .iter()
        .enumerate()
    {
        wr32_area32(vram, 0x10_0000 + k as u32 * 4, *v);
    }
    pvr.set(FPU_PARAM_CFG, 1 << 21);
    pvr.set(PARAM_BASE, 0);
    // Background: tag 0 -> ISP word at 0, colour at word 6 (blue).
    wr32_area32(vram, 6 * 4, 0xFF00_00FF);
    pvr.set(ISP_BACKGND_D, 0.0001f32.to_bits());
    pvr.set(FB_W_CTRL, 1); // 565
    pvr.set(FB_W_LINESTRIDE, 64 * 2 / 8);
    pvr.set(FB_W_SOF1, 0x20_0000);
    pvr.set(FB_X_CLIP, 63 << 16);
    pvr.set(FB_Y_CLIP, 63 << 16);
}

fn fb565(vram: &[u8], x: u32, y: u32) -> u16 {
    super::pvr::rd16_area32(vram, 0x20_0000 + (y * 64 + x) * 2)
}

#[test]
fn software_renderer_fills_background_and_triangle() {
    let mut pvr = Pvr::new();
    let mut vram = Vram::new();
    small_render(&mut pvr, &mut vram);
    let mut t = Ta::new();
    t.list_init(0);
    opaque_triangle(
        &mut t,
        0xFFFF_0000,
        [(0.0, 0.0), (40.0, 0.0), (0.0, 40.0)],
        1.0,
    );
    let lists = t.take_for_render(0);
    soft::render(&mut pvr, &mut vram, &lists);
    assert_eq!(fb565(&vram, 2, 2), 0xF800, "red triangle");
    assert_eq!(fb565(&vram, 60, 60), 0x001F, "blue background");
}

#[test]
fn nearer_triangle_wins_regardless_of_order() {
    let mut pvr = Pvr::new();
    let mut vram = Vram::new();
    small_render(&mut pvr, &mut vram);
    let mut t = Ta::new();
    t.list_init(0);
    // Green near (z = 1/w larger), drawn first; red far, drawn second.
    opaque_triangle(
        &mut t,
        0xFF00_FF00,
        [(0.0, 0.0), (40.0, 0.0), (0.0, 40.0)],
        2.0,
    );
    opaque_triangle(
        &mut t,
        0xFFFF_0000,
        [(0.0, 0.0), (40.0, 0.0), (0.0, 40.0)],
        1.0,
    );
    let lists = t.take_for_render(0);
    soft::render(&mut pvr, &mut vram, &lists);
    assert_eq!(fb565(&vram, 2, 2), 0x07E0);
}

fn vtx(x: f32, y: f32) -> ta::Vertex {
    ta::Vertex {
        x,
        y,
        z: 1.0,
        ..Default::default()
    }
}

#[test]
fn shared_edges_cover_each_sample_exactly_once() {
    // A fan of triangles around a centre and a strip with diagonals
    // through integer sample points: every sample strictly inside the
    // outline belongs to exactly one triangle (the old inclusive test
    // with w2 = 1 - w0 - w1 counted edge samples twice or not at all:
    // the parity of modifier volumes flipped along those lines).
    let c = vtx(20.0, 20.0);
    let ring = [
        vtx(4.0, 4.0),
        vtx(20.0, 2.0),
        vtx(36.0, 4.0),
        vtx(37.3, 20.0),
        vtx(36.0, 36.0),
        vtx(20.0, 38.7),
        vtx(4.0, 36.0),
        vtx(2.5, 20.0),
    ];
    let mut tris: Vec<[ta::Vertex; 3]> = (0..ring.len())
        .map(|i| [c, ring[i], ring[(i + 1) % ring.len()]])
        .collect();
    // Odd windings mixed in.
    tris[3].swap(1, 2);
    tris[6].swap(0, 1);
    let inside_hull = |x: f32, y: f32| {
        (0..ring.len()).all(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x) > 0.01
        })
    };
    let mut checked = 0;
    for y in 0..40 {
        for x in 0..40 {
            for off in [0.0f32, 0.5, 0.25] {
                let (px, py) = (x as f32 + off, y as f32 + off);
                let n = tris
                    .iter()
                    .filter(|t| soft::coverage(t, px, py).is_some())
                    .count();
                if inside_hull(px, py) {
                    assert_eq!(n, 1, "sample ({px}, {py}) covered {n} times");
                    checked += 1;
                } else {
                    assert!(n <= 1, "sample ({px}, {py}) covered {n} times");
                }
            }
        }
    }
    assert!(checked > 2000);
}

#[test]
fn a_split_quad_volume_has_no_seam() {
    // One inclusion volume made of a flat quad split along its diagonal
    // (instruction 0 on the first triangle, 1 on the last): the samples
    // on the diagonal were counted by both triangles, parity 2 = outside
    // (a dashed unshadowed line through the shadow).
    let mut t = Ta::new();
    t.list_init(0);
    let mv = |t: &mut Ta, instr: u32, p: [(f32, f32); 3]| {
        feed(
            t,
            &[4 << 29 | 1 << 24 | 0x40, instr << 29, 0, 0, 0, 0, 0, 0],
        );
        let mut w = vec![7 << 29];
        for (x, y) in p {
            w.extend_from_slice(&[f(x), f(y), f(5.0)]);
        }
        w.resize(16, 0);
        feed(t, &w);
    };
    mv(&mut t, 0, [(8.0, 8.0), (40.0, 8.0), (8.0, 40.0)]);
    mv(&mut t, 1, [(40.0, 8.0), (40.0, 40.0), (8.0, 40.0)]);
    feed(&mut t, &[0; 8]);
    let lists = t.take_for_render(0);
    let (w, h) = (64, 64);
    let depth = vec![1.0f32; w * h];
    let mut mask = vec![false; w * h];
    soft::modifier_volumes(&lists.lists[ta::OPAQUE_MOD], w, h, &depth, 0.0, &mut mask);
    for y in 9..40 {
        for x in 9..40 {
            assert!(mask[y * w + x], "({x}, {y}) left out of the volume");
        }
    }
    assert!(!mask[4 * w + 4]);
}

#[test]
fn naomi_upper_textures_do_not_overwrite_regions_or_frame_buffers() {
    use super::pvr::tex::{TexCache, TexKey};
    use aruangen_sh4::Bus;
    let mut s = super::bus::Sys::default();
    s.write32(0x0400_1000, 0xFC00_FC00);
    assert_eq!(s.read32(0x0480_1000), 0xFC00_FC00); // Dreamcast mirror
    s.vram.expand();
    let mut cache = TexCache::default();
    let key = TexKey::new(&s.pvr, 0x80_1000 >> 3, 0);
    cache.begin(&s.vram);
    cache.get(key, &s.vram, &s.pvr);
    s.write_burst(0x1180_1000, &[0x83E0_83E0; 8]);
    assert_eq!(s.read32(0x0500_0800), 0xFC00_FC00);
    assert_eq!(s.read32(0x0580_0800), 0x83E0_83E0);
    cache.begin(&s.vram);
    assert_eq!(cache.get(key, &s.vram, &s.pvr).levels[0][0], 0xFF00_FF00);
    let fb = soft::FbTarget {
        ctrl: 1, stride: 8, sof: 0xC0_0800,
        x_clip: 3 << 16, y_clip: 0, half: false,
    };
    s.fb_hold(fb, vec![0x00FF_FFFF; 4], 4, 1);
    assert_eq!(s.read16(0x0400_1004), 0);
    assert_eq!(s.fb_stash.len(), 1);
    assert_eq!(s.read16(0x0480_1004), 0xFFFF);
    assert!(s.fb_stash.is_empty());
}

#[test]
fn legacy_naomi_state_recovers_grid_when_texture_overwrote_region_table() {
    use super::pvr::VRAM_SIZE;
    let mut vram = Vram::new();
    vram.expand();
    let mut old = vec![0; VRAM_SIZE];
    wr32_area32(&mut old[..], 0, 0x18C2_20E3);
    vram.load(&old);
    assert_eq!(&vram[..VRAM_SIZE], &vram[VRAM_SIZE..]);
    let mut pvr = Pvr::new();
    pvr.set(REGION_BASE, 0);
    pvr.set(TA_GLOB_TILE_CLIP, (14 << 16) | 19);
    pvr.set(FB_X_CLIP, 639 << 16);
    pvr.set(FB_Y_CLIP, 479 << 16);
    let setup = soft::region_setup(&pvr, &vram);
    assert_eq!((setup.w, setup.h), (640, 480));
    // A valid offscreen render keeps its own dimensions.
    wr32_area32(&mut vram, 0, 0x8000_0000 | (7 << 8) | (7 << 2));
    let setup = soft::region_setup(&pvr, &vram);
    assert_eq!((setup.w, setup.h), (256, 256));
}

#[test]
fn texture_cache_follows_vram_writes_without_rehashing() {
    use super::pvr::tex::{TexCache, TexKey};
    let pvr = Pvr::new();
    let mut vram = Vram::new();
    // 8 x 8 ARGB1555 twiddled texture at 0x1000.
    for i in 0..64usize {
        vram.put(0x1000 + i * 2, &0xFC00u16.to_le_bytes());
    }
    let key = TexKey::new(&pvr, 0x1000 >> 3, 0);
    let mut c = TexCache::default();
    c.begin(&vram);
    let (t0, v0) = c.get_versioned(key, &vram, &pvr);
    assert_eq!(t0.levels[0][0], 0xFFFF_0000);
    // Next render, nothing written: same picture, no new decode.
    c.begin(&vram);
    let (_, v1) = c.get_versioned(key, &vram, &pvr);
    assert_eq!((v1, c.decodes), (v0, 1));
    // A write elsewhere doesn't touch it either.
    vram.put(0x40_0000, &[1, 2, 3, 4]);
    c.begin(&vram);
    assert_eq!(c.get_versioned(key, &vram, &pvr).1, v0);
    // A write into the texture is seen at the next render.
    vram.put(0x1000, &0x83E0u16.to_le_bytes());
    c.begin(&vram);
    let (t2, v2) = c.get_versioned(key, &vram, &pvr);
    assert_ne!(v2, v0);
    assert_eq!(t2.levels[0][0], 0xFF00_FF00);
    // Rewriting the same bytes keeps the version (hash unchanged).
    vram.put(0x1000, &0x83E0u16.to_le_bytes());
    c.begin(&vram);
    assert_eq!(c.get_versioned(key, &vram, &pvr).1, v2);
    assert_eq!(c.decodes, 2);
}

#[test]
fn aica_plays_a_keyed_pcm_channel() {
    let mut a = Aica::new();
    // A square wave at 0x1000 in wave memory, 16-bit, looping.
    for i in 0..64 {
        let v: i16 = if i < 32 { 12000 } else { -12000 };
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&v.to_le_bytes());
    }
    let w = |a: &mut Aica, reg: u32, v: u32| a.write_reg(0x0070_0000 + reg, v, 2);
    w(&mut a, 0x04, 0x1000); // SA low
    w(&mut a, 0x08, 0); // LSA
    w(&mut a, 0x0C, 63); // LEA
    w(&mut a, 0x10, 0x1F); // AR fastest
    w(&mut a, 0x14, 0x0F << 10 | 0x1F); // KRS off, RR fastest
    w(&mut a, 0x18, 0); // pitch 1:1
    w(&mut a, 0x28, 0); // TL 0
    w(&mut a, 0x24, 0xF << 8); // DISDL max, centre
    w(&mut a, 0x2800, 0xF); // MVOL
    w(&mut a, 0x00, 0xC000 | 0x200); // KYONEX + KYONB, loop, PCM16
    a.sync(SH4_PER_SAMPLE * 441);
    let peak = a.audio.iter().map(|s| (*s as i32).abs()).max().unwrap();
    assert!(peak > 8000, "peak {peak}");
    assert_eq!(a.audio.len(), 441 * 2);
    // Key off: the release ends the note.
    w(&mut a, 0x00, 0x8000 | 0x200);
    a.audio.clear();
    a.sync(SH4_PER_SAMPLE * (441 + AUDIO_HZ as u64 / 10));
    let tail = a.audio[a.audio.len() - 20..]
        .iter()
        .map(|s| (*s as i32).abs())
        .max()
        .unwrap();
    assert_eq!(tail, 0);
}

/// A held 16-bit DC level on slot 0 with the given slot words 8-10; the
/// steady output level.
fn aica_level(w8: u32, w9: u32, w10: u32) -> i32 {
    let mut a = Aica::new();
    for i in 0..64 {
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&16000i16.to_le_bytes());
    }
    let w = |a: &mut Aica, reg: u32, v: u32| a.write_reg(0x0070_0000 + reg, v, 2);
    w(&mut a, 0x04, 0x1000);
    w(&mut a, 0x0C, 63);
    w(&mut a, 0x10, 0x1F);
    w(&mut a, 0x14, 0x0F << 10 | 0x1F);
    w(&mut a, 0x20, w8);
    w(&mut a, 0x24, w9);
    w(&mut a, 0x28, w10);
    w(&mut a, 0x2800, 0xF);
    w(&mut a, 0x00, 0xC000 | 0x200);
    a.sync(SH4_PER_SAMPLE * 200);
    a.audio[a.audio.len() - 2] as i32
}

#[test]
fn aica_hot_mix_preserves_peak_order_without_hard_clipping() {
    let mut a = Aica::new();
    for i in 0..64 {
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&20000i16.to_le_bytes());
    }
    a.write_reg(0x0070_2800, 15, 2);
    let mut last = 0;
    for ch in 0..3 {
        for (off, value) in [(4, 0x1000), (12, 63), (16, 31), (20, 0x3c1f), (36, 0xf00), (0, 0xc200)] {
            a.write_reg(0x0070_0000 + ch * 128 + off, value, 2);
        }
        a.sync(SH4_PER_SAMPLE * (ch as u64 + 1) * 200);
        let sample = a.audio[a.audio.len() - 2];
        assert!(sample > last && sample < i16::MAX, "{sample}");
        last = sample;
    }
}

#[test]
fn aica_total_level_is_the_high_byte_of_slot_word_10() {
    // Full level: 16000 through DISDL F, centre pan.
    let full = aica_level(0, 0xF << 8, 0x0004);
    assert!((15900..=16000).contains(&full), "{full}");
    // TL 0x10 = -6 dB (bit 4); the low byte (Q = 4, "filter through")
    // changes nothing.
    let tl = aica_level(0, 0xF << 8, 0x1004);
    assert!((7900..=8100).contains(&tl), "{tl}");
    // Word 8 holds ISEL / IMXL (the DSP send), not a level: 0xA0 (ISEL
    // A, IMXL 0) as Soul Calibur writes it leaves the direct sound alone.
    assert_eq!(aica_level(0xA0, 0xF << 8, 0x0004), full);
}

#[test]
fn aica_loop_start_link_ends_the_attack() {
    // A slow attack (rate 2: seconds) with LPSLNK: the envelope jumps to
    // decay 1 (full level) once the loop start is passed.
    let mut a = Aica::new();
    for i in 0..256 {
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&16000i16.to_le_bytes());
    }
    let w = |a: &mut Aica, reg: u32, v: u32| a.write_reg(0x0070_0000 + reg, v, 2);
    w(&mut a, 0x04, 0x1000);
    w(&mut a, 0x08, 100); // LSA
    w(&mut a, 0x0C, 200); // LEA
    w(&mut a, 0x10, 2); // AR slow
    w(&mut a, 0x14, 1 << 14 | 0x0F << 10 | 0x1F); // LPSLNK, KRS off
    w(&mut a, 0x24, 0xF << 8);
    w(&mut a, 0x2800, 0xF);
    w(&mut a, 0x00, 0xC000 | 0x200);
    a.sync(SH4_PER_SAMPLE * 150);
    // The attack stopped where it was (decay 1 and 2 rates are 0 here),
    // it no longer climbs.
    assert_ne!(a.ch[0].eg, super::aica::Eg::Attack);
    let at = a.ch[0].att;
    assert!(at > 900.0, "{at}");
    a.sync(SH4_PER_SAMPLE * 300);
    assert_eq!(a.ch[0].att, at);
}

#[test]
fn aica_timer_interrupts_the_main_cpu() {
    let mut a = Aica::new();
    a.write_reg(0x0070_28B4, 1 << 6, 2); // MCIEB: timer A
    a.write_reg(0x0070_2890, 0xFE, 2); // TIMA = 0xFE, one per sample
    a.sync(SH4_PER_SAMPLE * 3);
    assert!(a.mc_irq);
    a.write_reg(0x0070_28BC, 1 << 6, 2); // MCIRE
    assert!(!a.mc_irq);
}

/// A sound driver that never sets the interrupt routing itself (the
/// KallistiOS-style player of Sonic Adventure 2's self-boot intro) gets
/// timer-A FIQs at level code 2, as the boot ROM leaves the AICA. Without
/// the routing its tick counter never moved and the intro was silent.
#[test]
fn sound_driver_gets_timer_fiqs_with_the_boot_roms_routing() {
    let run = |routing: bool| {
        let mut a = Aica::new();
        if routing {
            a.boot_rom_routing();
        }
        let mut prog = vec![0xEAFF_FFFEu32; 0x21];
        prog[0] = 0xEA00_0006; // b 0x20
        prog[7] = 0xEA00_0007; // FIQ: b 0x40
        // 0x20: mrs r0, cpsr; bic r0, #0x40; msr cpsr_c, r0; b .
        prog[8..12].copy_from_slice(&[0xE10F_0000, 0xE3C0_0040, 0xE121_F000, 0xEAFF_FFFE]);
        // 0x40: count the FIQ at 0x100 when INTL says level 2, reload
        // timer A with 0xF6, clear its bit (SCIRE), end (INTM), return.
        prog.truncate(16);
        prog.extend_from_slice(&[
            0xE59F_8034, 0xE598_9500, 0xE209_9007, 0xE359_0002, 0x059F_A028, 0x059A_B000,
            0x028B_B001, 0x058A_B000, 0xE3A0_90F6, 0xE588_9090, 0xE3A0_9040, 0xE588_90A4,
            0xE3A0_9001, 0xE588_9504, 0xE25E_F004, 0x0080_2800, 0x0000_0100,
        ]);
        for (i, op) in prog.iter().enumerate() {
            a.wave[i * 4..i * 4 + 4].copy_from_slice(&op.to_le_bytes());
        }
        a.write_reg(0x0070_2C00, 0, 4); // ARM out of reset
        a.sync(SH4_PER_SAMPLE * 2000);
        u32::from_le_bytes(a.wave[0x100..0x104].try_into().unwrap())
    };
    assert_eq!(run(false), 0, "no routing, no FIQ");
    let ticks = run(true);
    assert!((150..=200).contains(&ticks), "timer-A FIQs {ticks}");
}

#[test]
fn aica_registers_read_zero_in_the_upper_half_of_their_step() {
    // The sound driver of Soul Calibur polls the monitored slot with
    // 32-bit loads (MON at 0x2810, CA at 0x2814) and shifts LP out of bit
    // 15. A copy of the register in bits 31-16 made LP look set at every
    // poll, so the driver counted a ring-buffer pass each time and the
    // game streamed its music twice as fast as it played: the music cut
    // out, came back garbled and cut out again.
    let mut a = Aica::new();
    for i in 0..256 {
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&8000i16.to_le_bytes());
    }
    let w = |a: &mut Aica, reg: u32, v: u32| a.write_reg(0x0070_0000 + reg, v, 2);
    w(&mut a, 0x04, 0x1000);
    w(&mut a, 0x0C, 200);
    w(&mut a, 0x10, 0x1F);
    w(&mut a, 0x14, 0x0F << 10 | 0x1F);
    w(&mut a, 0x00, 0xC000 | 0x200);
    a.sync(SH4_PER_SAMPLE * 40);
    // ldr r1,=0x802800; ldr r2,=0x100; ldr r0,[r1,#0x14]; str r0,[r2];
    // ldr r3,[r1,#0x10]; str r3,[r2,#4]; b .
    let prog: [u32; 9] = [
        0xE59F_1014,
        0xE59F_2014,
        0xE591_0014,
        0xE582_0000,
        0xE591_3010,
        0xE582_3004,
        0xEAFF_FFFE,
        0x0080_2800,
        0x0000_0100,
    ];
    for (i, op) in prog.iter().enumerate() {
        a.wave[i * 4..i * 4 + 4].copy_from_slice(&op.to_le_bytes());
    }
    w(&mut a, 0x2C00, 0); // ARM out of reset
    a.sync(SH4_PER_SAMPLE * 60);
    let rd = |a: &Aica, o: usize| u32::from_le_bytes(a.wave[o..o + 4].try_into().unwrap());
    let ca = rd(&a, 0x100);
    let mon = rd(&a, 0x104);
    assert!((40..0x100).contains(&ca), "CA {ca:08X}");
    assert_eq!(mon >> 16, 0, "MON {mon:08X}");
    assert!((1..=2).contains(&(mon >> 13 & 3)), "decay: {mon:08X}");
    assert_eq!(a.read_reg(0x0070_2816, 2), 0);
    assert_eq!(a.read_reg(0x0070_2812, 2), 0);
}

#[test]
fn aica_one_shot_that_ended_stays_keyed_until_key_off() {
    // A non-looping slot that reached its end is silent but still keyed:
    // another slot's KYONEX must not start it again (Soul Calibur's
    // voices and hits replayed whenever any later sound was keyed).
    let mut a = Aica::new();
    for i in 0..64 {
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&8000i16.to_le_bytes());
    }
    let w = |a: &mut Aica, reg: u32, v: u32| a.write_reg(0x0070_0000 + reg, v, 2);
    for ch in [0u32, 0x80] {
        w(&mut a, ch + 0x04, 0x1000);
        w(&mut a, ch + 0x0C, 20);
        w(&mut a, ch + 0x10, 0x1F);
        w(&mut a, ch + 0x14, 0x0F << 10 | 0x1F);
    }
    w(&mut a, 0x00, 0xC000); // slot 0: KYONEX + KYONB, no loop
    a.sync(SH4_PER_SAMPLE * 40);
    assert!(!a.ch[0].on, "the one-shot ended");
    w(&mut a, 0x80, 0xC000); // slot 1 keyed; slot 0's KYONB still set
    assert!(a.ch[1].on);
    assert!(!a.ch[0].on, "ended one-shot restarted by another key-on");
    // Key off, then on again: it plays.
    w(&mut a, 0x00, 0x8000);
    w(&mut a, 0x80, 0x8000);
    w(&mut a, 0x00, 0xC000);
    assert!(a.ch[0].on);
}

/// Slot 0 keyed at full level, pitch 1:1, looping from sample 0 to `lea`
/// over the data at 0x1000 in format `pcms`; `n` output samples (left).
fn aica_ring(a: &mut Aica, pcms: u32, lea: u32, n: u64) -> Vec<i32> {
    let w = |a: &mut Aica, reg: u32, v: u32| a.write_reg(0x0070_0000 + reg, v, 2);
    w(a, 0x04, 0x1000);
    w(a, 0x08, 0);
    w(a, 0x0C, lea);
    w(a, 0x10, 0x1F);
    w(a, 0x14, 0x0F << 10 | 0x1F);
    w(a, 0x18, 0);
    w(a, 0x24, 0xF << 8);
    w(a, 0x28, 0);
    w(a, 0x2800, 0xF);
    w(a, 0x00, 0xC000 | 0x200 | pcms << 7);
    a.sync(SH4_PER_SAMPLE * n);
    a.audio.chunks(2).map(|s| s[0] as i32).collect()
}

#[test]
fn aica_loop_pass_ends_before_the_sample_at_lea() {
    // A stream ring of 8 samples with LEA = 8: the word at LEA is outside
    // the ring (never written by the program that fills it) and must not
    // sound. Played once per pass it was a click every 0.19 s in Soul
    // Calibur's stage music (LEA 0x2000 over an 8192-sample ring).
    let mut a = Aica::new();
    for i in 0..8 {
        let v = 1000 * (i as i16 + 1);
        a.wave[0x1000 + i * 2..0x1002 + i * 2].copy_from_slice(&v.to_le_bytes());
    }
    a.wave[0x1010..0x1012].copy_from_slice(&(-30000i16).to_le_bytes());
    let out = aica_ring(&mut a, 0, 8, 64);
    assert!(out.iter().all(|&s| s > 0), "the word at LEA sounded: {out:?}");
    // A pass is LEA - LSA samples long.
    for i in 8..56 {
        assert_eq!(out[i], out[i + 8], "period at {i}: {out:?}");
    }
    assert!(out[8..16].iter().any(|&s| s >= 7900), "{out:?}");
}

#[test]
fn aica_full_stream_ring_includes_the_last_byte() {
    // The highest even end address of a 32 KiB ADPCM ring points at
    // its last byte. Both codes must reach the continuous predictor.
    let mut a = Aica::new();
    a.wave[0x1000..0x9000].fill(0x80);
    a.wave[0x8fff] = 0x77;
    let out = aica_ring(&mut a, 3, 0xfffe, 65540);
    assert!(out[65537] > 400, "{:?}", &out[65532..]);
}

#[test]
fn aica_adpcm_stream_decodes_on_across_the_ring_end() {
    // 16 ADPCM samples that each step up a little (code 0). PCMS 3 is a
    // stream through a ring: every pass continues the decoder where the
    // last one left it, so the level keeps climbing. Restarted from a
    // saved state at each pass (and one code past the ring decoded on
    // top), Soul Calibur's attract music drifted to a constant level of a
    // quarter of full scale on one side and broke up.
    let mut a = Aica::new();
    a.wave[0x1008] = 0xFF; // past the ring: big steps down
    let out = aica_ring(&mut a, 3, 16, 16 * 4);
    assert!(out[16 * 4 - 1] >= 15 * 60, "the stream restarted: {out:?}");
    assert!(out.windows(2).all(|w| w[1] >= w[0]), "{out:?}");
    // PCMS 2 is a looped sample: every pass decodes from the state at the
    // loop start, also when the loop starts at the first sample.
    let mut a = Aica::new();
    a.wave[0x1008] = 0xFF;
    let out = aica_ring(&mut a, 2, 16, 16 * 4);
    assert!(out.iter().all(|&s| (0..=15 * 16).contains(&s)), "{out:?}");
    for i in 16..48 {
        assert_eq!(out[i], out[i + 16], "pass differs at {i}: {out:?}");
    }
}

/// A non-textured or textured polygon strip in list `list` (TA words).
#[allow(clippy::too_many_arguments)]
fn strip(
    t: &mut Ta,
    list: u32,
    isp: u32,
    tsp: u32,
    tex: u32,
    textured: bool,
    verts: &[(f32, f32, f32, f32, f32, u32)],
) {
    // Global: polygon, gouraud, packed colour, texture bit as asked; the
    // shadow bit (7) so modifier volumes apply.
    let pcw = 4 << 29 | list << 24 | 0x80 | 2 | if textured { 8 } else { 0 };
    feed(t, &[pcw, isp, tsp, tex, 0, 0, 0, 0]);
    for (i, &(x, y, z, u, v, c)) in verts.iter().enumerate() {
        let end = if i + 1 == verts.len() { 1 << 28 } else { 0 };
        // Off the pixel grid, so no sample sits exactly on an edge.
        feed(
            t,
            &[
                7 << 29 | end,
                f(x + 0.3),
                f(y + 0.2),
                f(z),
                f(u),
                f(v),
                c,
                0,
            ],
        );
    }
}

/// A scene touching every stage: textured (bilinear) opaque geometry,
/// a punch-through cut-out, overlapping translucent polygons in
/// auto-sort, an inclusion modifier volume over shadowed polygons, and
/// table fog.
fn test_scene(pvr: &mut Pvr, vram: &mut Vram) -> super::pvr::ta::Lists {
    small_render(pvr, vram);
    // A 16 x 16 twiddled ARGB1555 texture at 0x100000 (64-bit area):
    // a checker of opaque red / translucent-free green, with a hole.
    for y in 0..16u32 {
        for x in 0..16u32 {
            let mut c: u16 = if (x / 4 + y / 4) % 2 == 0 {
                0xFC00
            } else {
                0x83E0
            };
            if (4..8).contains(&x) && (4..8).contains(&y) {
                c = 0x001F; // alpha 0: cut out by punch-through
            }
            let i = 0x10_0000 + twiddle(x, y, 16, 16) as usize * 2;
            vram.put(i, &c.to_le_bytes());
        }
    }
    pvr.set(PT_ALPHA_REF, 0x80);
    pvr.set(FPU_SHAD_SCALE, 0x100 | 0x60);
    pvr.set(FOG_COL_RAM, 0x0040_4080);
    pvr.set(FOG_DENSITY, 0x80 << 8 | 3);
    for i in 0..128u32 {
        pvr.set(FOG_TABLE + i * 4, (i * 2) << 8 | (i * 2 + 1).min(255));
    }
    let tex_word = (0x10_0000 >> 3) | 0 << 27; // 1555, twiddled
    // TSP: src one / dst zero, bilinear, modulate, 16 x 16, no fog.
    let tsp_opaque = 1 << 29 | 2 << 22 | 1 << 13 | 1 << 6 | 1 << 3 | 1;
    let isp_ge = 6 << 29;
    let mut t = Ta::new();
    t.list_init(0);
    // Opaque textured quad, then a flat one in front of part of it.
    strip(
        &mut t,
        0,
        isp_ge,
        tsp_opaque,
        tex_word,
        true,
        &[
            (4.0, 4.0, 1.0, 0.0, 0.0, 0xFFFF_FFFF),
            (60.0, 4.0, 1.0, 1.0, 0.0, 0xFFFF_FFFF),
            (4.0, 60.0, 1.0, 0.0, 1.0, 0xFFFF_FFFF),
            (60.0, 60.0, 1.0, 1.0, 1.0, 0xFF80_80FF),
        ],
    );
    strip(
        &mut t,
        0,
        isp_ge,
        1 << 29 | 0 << 22,
        0,
        false,
        &[
            (30.0, 10.0, 2.0, 0.0, 0.0, 0xFF20_C020),
            (50.0, 12.0, 2.0, 0.0, 0.0, 0xFF20_C020),
            (40.0, 30.0, 0.5, 0.0, 0.0, 0xFFC0_2020),
        ],
    );
    feed(&mut t, &[0; 8]);
    // Punch-through textured triangle.
    strip(
        &mut t,
        4,
        isp_ge,
        tsp_opaque & !(3 << 22) | 2 << 22,
        tex_word,
        true,
        &[
            (10.0, 30.0, 3.0, 0.0, 0.0, 0xFFFF_FFFF),
            (40.0, 34.0, 3.0, 1.0, 0.0, 0xFFFF_FFFF),
            (14.0, 62.0, 3.0, 0.0, 1.0, 0xFFFF_FFFF),
        ],
    );
    feed(&mut t, &[0; 8]);
    // Translucent: two overlapping polygons, submitted far-last.
    let tsp_blend = 4 << 29 | 5 << 26 | 1 << 20 | 2 << 22;
    strip(
        &mut t,
        2,
        isp_ge,
        tsp_blend,
        0,
        false,
        &[
            (8.0, 8.0, 4.0, 0.0, 0.0, 0x80FF_0000),
            (40.0, 8.0, 4.0, 0.0, 0.0, 0x80FF_0000),
            (8.0, 40.0, 4.0, 0.0, 0.0, 0x8000_00FF),
        ],
    );
    strip(
        &mut t,
        2,
        isp_ge,
        tsp_blend,
        0,
        false,
        &[
            (20.0, 20.0, 5.0, 0.0, 0.0, 0x6000_FF00),
            (56.0, 24.0, 5.0, 0.0, 0.0, 0x6000_FF00),
            (24.0, 56.0, 3.5, 0.0, 0.0, 0x60FF_FF00),
        ],
    );
    feed(&mut t, &[0; 8]);
    // Opaque modifier volume: a closed tetrahedron-ish pair covering the
    // middle (front face z 6, back face z 0.5), inclusion on the last.
    let mv =
        |t: &mut Ta, instr: u32, a: (f32, f32, f32), b: (f32, f32, f32), c: (f32, f32, f32)| {
            feed(
                t,
                &[4 << 29 | 1 << 24 | 0x40, instr << 29, 0, 0, 0, 0, 0, 0],
            );
            let mut w = vec![
                7 << 29,
                f(a.0),
                f(a.1),
                f(a.2),
                f(b.0),
                f(b.1),
                f(b.2),
                f(c.0),
                f(c.1),
                f(c.2),
            ];
            w.resize(16, 0);
            feed(t, &w);
        };
    mv(
        &mut t,
        0,
        (16.0, 16.0, 6.0),
        (48.0, 16.0, 6.0),
        (16.0, 48.0, 6.0),
    );
    mv(
        &mut t,
        1,
        (16.0, 16.0, 0.5),
        (48.0, 16.0, 0.5),
        (16.0, 48.0, 0.5),
    );
    // A second volume: a flat quad split along a diagonal through sample
    // points (each sample of the seam must count once).
    mv(&mut t, 0, (36.0, 36.0, 6.0), (60.0, 36.0, 6.0), (36.0, 60.0, 6.0));
    mv(&mut t, 1, (60.0, 36.0, 6.0), (60.0, 60.0, 6.0), (36.0, 60.0, 6.0));
    feed(&mut t, &[0; 8]);
    t.take_for_render(0)
}

#[cfg(feature = "host-gpu")]
#[test]
fn gpu_matches_the_software_renderer_at_1x() {
    // Same lists on both paths at the native size. Tolerance: the
    // shader's floating point (edge functions, perspective division)
    // may round the last bit apart from the CPU's (fused multiply-adds),
    // which moves bilinear weights by a step: channels may differ by 2;
    // beyond that at most 1% of the pixels, by at most 16.
    let mut gpu = match super::pvr::gpu::Gpu::open() {
        Ok(g) => g,
        Err(e) => {
            eprintln!("skipping: {e}");
            return;
        }
    };
    let mut pvr = Pvr::new();
    let mut vram = Vram::new();
    let lists = test_scene(&mut pvr, &mut vram);
    let s = soft::region_setup(&pvr, &vram);
    let sw = soft::render_frame(&pvr, &vram, &lists, &s);
    let hw = gpu.render(&pvr, &vram, &lists, &s).expect("GPU render");
    assert_eq!((hw.w, hw.h), (sw.w, sw.h));
    // Differences of up to 2 per channel are the shader's rounding of the
    // bilinear weights (fused multiply-adds); larger ones count.
    let mut differ = 0;
    let mut worst = 0;
    for (a, b) in sw.color.iter().zip(hw.native.iter()) {
        let d = [0, 8, 16, 24]
            .iter()
            .map(|sh| ((a >> sh) & 0xFF).abs_diff((b >> sh) & 0xFF))
            .max()
            .unwrap();
        if d > 2 {
            differ += 1;
            worst = worst.max(d);
        }
    }
    // The scene must exercise the stages: distinct colours appear.
    let distinct: std::collections::HashSet<_> = sw.color.iter().collect();
    assert!(
        distinct.len() > 20,
        "scene too plain: {} colours",
        distinct.len()
    );
    if differ * 100 > sw.color.len() {
        for y in 0..sw.h {
            let row: String = (0..sw.w)
                .map(|x| {
                    let (a, b) = (sw.color[y * sw.w + x], hw.native[y * sw.w + x]);
                    let d = [0, 8, 16, 24]
                        .iter()
                        .map(|sh| ((a >> sh) & 0xFF).abs_diff((b >> sh) & 0xFF))
                        .max()
                        .unwrap();
                    if d > 2 { '#' } else { '.' }
                })
                .collect();
            eprintln!("{row}");
        }
        for (i, (a, b)) in sw
            .color
            .iter()
            .zip(hw.native.iter())
            .enumerate()
            .filter(|(_, (a, b))| a != b)
            .take(8)
        {
            eprintln!("({}, {}) sw {a:08X} gpu {b:08X}", i % sw.w, i / sw.w);
        }
    }
    assert!(
        differ * 100 <= sw.color.len(),
        "{differ} of {} pixels differ",
        sw.color.len()
    );
    assert!(worst <= 16, "largest channel difference {worst}");
    // Upscaled: the native downsample of a 2x render stays close too.
    let uploads = gpu.uploads;
    gpu.set_scale(2);
    let hw2 = gpu.render(&pvr, &vram, &lists, &s).expect("GPU render 2x");
    assert_eq!(hw2.hi.len(), sw.color.len() * 4);
    // The unchanged texture was not uploaded again (it used to be copied
    // into a new buffer every render).
    assert_eq!(gpu.uploads, uploads, "texture uploaded again");
    // The hi-res picture is display-ready (alpha cleared).
    assert!(hw2.hi.iter().all(|p| p >> 24 == 0));
}

#[test]
fn test_scene_uses_every_stage_in_software() {
    let mut pvr = Pvr::new();
    let mut vram = Vram::new();
    let lists = test_scene(&mut pvr, &mut vram);
    let s = soft::region_setup(&pvr, &vram);
    let f = soft::render_frame(&pvr, &vram, &lists, &s);
    let px = |x: usize, y: usize| f.color[y * f.w + x];
    // The punch-through hole shows what is behind (not the cut-out blue).
    assert_ne!(px(15, 38) & 0xFF, 0xFF, "cut-out texel must not be drawn");
    // Inside the volume, shadowed polygons are darker than outside.
    let inside = px(20, 20);
    let outside = px(58, 58);
    assert_ne!(inside, outside);
}

#[test]
fn cd_audio_mixes_through_inputs_16_and_17() {
    let mut a = Aica::new();
    a.write_reg(0x0070_2800, 0xF, 2); // MVOL
    a.write_reg(0x0070_2040, 0x0F1F, 2); // left input: full, left only
    a.write_reg(0x0070_2044, 0x0F0F, 2); // right input: full, right only
    for _ in 0..100 {
        a.cdda.push_back((10_000, -6_000));
    }
    a.sync(SH4_PER_SAMPLE * 50);
    assert_eq!(a.audio[0], 10_000);
    assert_eq!(a.audio[1], -6_000);
    assert_eq!(a.cdda.len(), 50);
}

/// A punch-through quad over the whole 64 x 64 render with an 8 x 8
/// 4-bit palette texture: left half index 0 (ARGB1555 0x0000, alpha 0),
/// right half index 1 (opaque red). PT_ALPHA_REF is left as reset.
fn punch_through_caption(pvr: &mut Pvr, vram: &mut Vram) -> super::pvr::ta::Lists {
    small_render(pvr, vram);
    for y in 0..8u32 {
        for x in 0..8u32 {
            let ti = twiddle(x, y, 8, 8) as usize;
            let a = 0x10_0000 + ti / 2;
            let idx = if x < 4 { 0u8 } else { 1 };
            let mut b = [0u8];
            b[0] = vram[a];
            b[0] = if ti & 1 == 0 { (b[0] & 0xF0) | idx } else { (b[0] & 0x0F) | idx << 4 };
            vram.put(a, &b);
        }
    }
    pvr.set(PALETTE, 0x0000);
    pvr.set(PALETTE + 4, 0xFC00);
    let tex_word = (0x10_0000 >> 3) | 5 << 27; // 4-bit palette, bank 0
    // Soul Calibur's caption words: src alpha / inverse src alpha, use
    // alpha, point sampled, modulate alpha, 8 x 8.
    let tsp = 4 << 29 | 5 << 26 | 1 << 20 | 2 << 22 | 3 << 6;
    let mut t = Ta::new();
    t.list_init(0);
    strip(
        &mut t,
        4,
        6 << 29,
        tsp,
        tex_word,
        true,
        &[
            (0.0, 0.0, 3.0, 0.0, 0.0, 0xFFFF_FFFF),
            (64.0, 0.0, 3.0, 1.0, 0.0, 0xFFFF_FFFF),
            (0.0, 64.0, 3.0, 0.0, 1.0, 0xFFFF_FFFF),
            (64.0, 64.0, 3.0, 1.0, 1.0, 0xFFFF_FFFF),
        ],
    );
    feed(&mut t, &[0; 8]);
    t.take_for_render(0)
}

#[test]
fn punch_through_reference_starts_at_fully_opaque() {
    // Soul Calibur never writes PT_ALPHA_REF: its captions rely on the
    // power-on value, which lets only opaque texels through. At 0 the
    // transparent texels around the letters drew as black boxes.
    let mut pvr = Pvr::new();
    assert_eq!(pvr.get(PT_ALPHA_REF), 0xFF);
    let mut vram = Vram::new();
    let lists = punch_through_caption(&mut pvr, &mut vram);
    let s = soft::region_setup(&pvr, &vram);
    let f = soft::render_frame(&pvr, &vram, &lists, &s);
    let px = |x: usize, y: usize| f.color[y * f.w + x] & 0xFF_FFFF;
    assert_eq!(px(10, 30), 0x00_00FF, "transparent texel shows the background");
    assert_eq!(px(50, 30), 0xFF_0000, "opaque texel drawn");
    #[cfg(feature = "host-gpu")]
    {
        let mut gpu = match super::pvr::gpu::Gpu::open() {
            Ok(g) => g,
            Err(e) => {
                eprintln!("skipping the GPU half: {e}");
                return;
            }
        };
        let hw = gpu.render(&pvr, &vram, &lists, &s).expect("GPU render");
        let gx = |x: usize, y: usize| hw.native[y * hw.w + x] & 0xFF_FFFF;
        assert_eq!(gx(10, 30), 0x00_00FF, "GPU: transparent texel");
        assert_eq!(gx(50, 30), 0xFF_0000, "GPU: opaque texel");
    }
}

/// A render target of (tx + 1) x (ty + 1) tiles with a black background
/// (the region array's last entry names the far corner tile).
fn wide_render(pvr: &mut Pvr, vram: &mut Vram, tx: u32, ty: u32, half_offset: bool) {
    small_render(pvr, vram);
    let ctl = 0x8000_0000 | ty << 8 | tx << 2;
    wr32_area32(vram, 0x10_0000, ctl);
    wr32_area32(vram, 6 * 4, 0xFF00_0000);
    pvr.set(HALF_OFFSET, half_offset as u32);
}

/// Triangle strips of flat colour in one list (opaque 0 / translucent
/// 2), the coordinates exactly as given.
fn flat_strips(list: u32, tsp: u32, color: u32, strips: &[Vec<(f32, f32)>]) -> ta::Lists {
    let mut t = Ta::new();
    t.list_init(0);
    for s in strips {
        feed(&mut t, &[4 << 29 | list << 24 | 2, 6 << 29, tsp, 0, 0, 0, 0, 0]);
        for (i, &(x, y)) in s.iter().enumerate() {
            let end = if i + 1 == s.len() { 1 << 28 } else { 0 };
            feed(&mut t, &[7 << 29 | end, f(x), f(y), f(1.0), 0, 0, color, 0]);
        }
    }
    feed(&mut t, &[0; 8]);
    t.take_for_render(0)
}

/// The full-screen white quad of Capcom vs. SNK Pro's CAPCOM logo screen
/// (the owner's dump, vertex bits as the game sent them): a strip of two
/// triangles whose shared edge runs at 45 degrees within a few millionths
/// of a pixel of the sample points.
fn capcom_logo_backdrop() -> Vec<(f32, f32)> {
    [
        (0xBF05_4B67u32, 0x440C_2153u32),
        (0xBF05_4B90, 0xC2A1_0A97),
        (0x4420_2153, 0x440C_2153),
        (0x4420_2153, 0xC2A1_0A97),
    ]
    .iter()
    .map(|&(x, y)| (f32::from_bits(x), f32::from_bits(y)))
    .collect()
}

#[test]
fn a_full_screen_quad_has_no_seam_on_its_diagonal() {
    // The two triangles used to evaluate their shared edge with two
    // differently written expressions; the GPU's compiler fused a
    // different product in each, the values no longer cancelled, and
    // samples within the last bit of the edge were drawn by neither: a
    // dotted line of background through the white screen, at every
    // internal resolution.
    let quad = capcom_logo_backdrop();
    for half in [false, true] {
        let mut pvr = Pvr::new();
        let mut vram = Vram::new();
        wide_render(&mut pvr, &mut vram, 19, 14, half);
        let lists = flat_strips(0, 1 << 29 | 2 << 22, 0xFFFF_FFFF, std::slice::from_ref(&quad));
        let s = soft::region_setup(&pvr, &vram);
        assert_eq!((s.w, s.h), (640, 480));
        let sw = soft::render_frame(&pvr, &vram, &lists, &s);
        let holes = sw.color.iter().filter(|&&c| c & 0xFF_FFFF != 0xFF_FFFF).count();
        assert_eq!(holes, 0, "software: {holes} samples left undrawn");
        #[cfg(feature = "host-gpu")]
        {
            let mut gpu = match super::pvr::gpu::Gpu::open() {
                Ok(g) => g,
                Err(e) => {
                    eprintln!("skipping the GPU half: {e}");
                    return;
                }
            };
            for k in 1..=4 {
                gpu.set_scale(k);
                let hw = gpu.render(&pvr, &vram, &lists, &s).expect("GPU render");
                assert_eq!(hw.hi.len(), 640 * 480 * (k * k) as usize);
                let holes = hw.hi.iter().filter(|&&c| c & 0xFF_FFFF != 0xFF_FFFF).count();
                assert_eq!(holes, 0, "GPU {k}x: {holes} samples left undrawn");
                if k == 1 {
                    assert!(hw.native.iter().all(|&c| c & 0xFF_FFFF == 0xFF_FFFF));
                }
            }
        }
    }
}

/// A random mesh over more than the 640 x 480 screen: a grid of moved
/// vertices, every cell split along one of its diagonals, some rows as
/// long strips and the rest as single triangles with their vertices in
/// any order (both windings). `mode` picks how the vertices sit on the
/// sample grid.
fn random_mesh(seed: u64, mode: u32) -> Vec<Vec<(f32, f32)>> {
    let mut r = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut next = move || {
        r ^= r << 13;
        r ^= r >> 7;
        r ^= r << 17;
        r
    };
    let (cols, rows) = (12usize, 9usize);
    let cell = if mode == 3 { 64.0f32 } else { 800.0 / cols as f32 };
    let mut v = vec![(0.0f32, 0.0f32); (cols + 1) * (rows + 1)];
    for j in 0..=rows {
        for i in 0..=cols {
            let (bx, by) = (-80.0 + i as f32 * cell, -80.0 + j as f32 * cell);
            let jit = |n: u64| (n % 2001) as f32 / 100.0 - 10.0;
            let (jx, jy) = (jit(next()), jit(next()));
            let edge = i == 0 || j == 0 || i == cols || j == rows;
            v[j * (cols + 1) + i] = match mode {
                // Anywhere.
                0 => (bx + jx * 1.37, by + jy * 1.37),
                // On sample points and half-way between them: exact ties.
                1 => (bx.round() + (jx * 2.0).round() / 2.0, by.round() + (jy * 2.0).round() / 2.0),
                // Eighths of a pixel, some pushed off by the game's offset.
                2 => {
                    let o = if next() & 1 == 0 { -0.520_681_8 } else { 0.0 };
                    ((bx + jx).round() + (jx * 8.0).round() / 8.0 + o, (by + jy).round() + o)
                }
                // Squares: every diagonal at 45 degrees, a hair off the
                // sample points like the game's.
                _ => (bx - 0.520_681_8, by - 0.520_684_24),
            };
            if edge && mode != 3 {
                v[j * (cols + 1) + i] = (bx, by);
            }
        }
    }
    let at = |i: usize, j: usize| v[j * (cols + 1) + i];
    let mut strips = Vec::new();
    for j in 0..rows {
        if next() % 3 == 0 {
            // One strip for the whole row, started from either end.
            let mut s = Vec::new();
            let flip = next() & 1 == 0;
            let top_first = next() & 1 == 0;
            for i in 0..=cols {
                let i = if flip { cols - i } else { i };
                if top_first {
                    s.push(at(i, j));
                    s.push(at(i, j + 1));
                } else {
                    s.push(at(i, j + 1));
                    s.push(at(i, j));
                }
            }
            strips.push(s);
            continue;
        }
        for i in 0..cols {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i, j + 1), at(i + 1, j + 1));
            // The diagonal that keeps both triangles the right way round
            // even when the moved cell is not convex along the other.
            let side = |p: (f32, f32), q: (f32, f32), x: (f32, f32)| {
                (q.0 as f64 - p.0 as f64) * (x.1 as f64 - p.1 as f64)
                    - (q.1 as f64 - p.1 as f64) * (x.0 as f64 - p.0 as f64)
            };
            let bc_ok = side(b, c, a) * side(b, c, d) < 0.0;
            let ad_ok = side(a, d, b) * side(a, d, c) < 0.0;
            let use_bc = if bc_ok && ad_ok { next() & 1 == 0 } else { bc_ok };
            let pair = if use_bc { [[a, b, c], [b, d, c]] } else { [[a, b, d], [a, d, c]] };
            for mut t in pair {
                let n = (next() % 6) as usize;
                t.rotate_left(n % 3);
                if n >= 3 {
                    t.swap(0, 1);
                }
                strips.push(t.to_vec());
            }
        }
    }
    strips
}

#[test]
fn random_meshes_cover_every_sample_exactly_once() {
    // Watertightness: wherever triangles meet (shared edges, shared
    // corners, strips and single triangles of either winding), each
    // sample belongs to exactly one of them. Checked on `soft::coverage`
    // at the sample positions of every internal resolution, then drawn
    // additively by both renderers: a sample drawn twice is too bright,
    // one left out stays black.
    #[cfg(feature = "host-gpu")]
    let mut gpu = match super::pvr::gpu::Gpu::open() {
        Ok(g) => Some(g),
        Err(e) => {
            eprintln!("skipping the GPU half: {e}");
            None
        }
    };
    let (w, h) = (640usize, 480usize);
    for seed in 0..12u64 {
        let mode = (seed % 4) as u32;
        let half = seed & 4 != 0;
        let strips = random_mesh(seed + 1, mode);
        let off = if half { 0.5f32 } else { 0.0 };
        // The triangles as the renderers cut them out of the strips.
        let mut tris: Vec<[ta::Vertex; 3]> = Vec::new();
        for s in &strips {
            for i in 0..s.len() - 2 {
                let p = |n: usize| vtx(s[n].0, s[n].1);
                tris.push(if i & 1 == 1 { [p(i + 1), p(i), p(i + 2)] } else { [p(i), p(i + 1), p(i + 2)] });
            }
        }
        for k in 1..=4usize {
            let kf = k as f32;
            let mut count = vec![0u8; w * k * h * k];
            let pos = |i: usize| (i as f32 + 0.5) / kf - 0.5 + off;
            let index = |c: f32| (((c - off + 0.5) * kf - 0.5).floor() as i64 - 1).max(0) as usize;
            for t in &tris {
                let lo = |f: fn(&ta::Vertex) -> f32| t.iter().map(f).fold(f32::MAX, f32::min);
                let hi = |f: fn(&ta::Vertex) -> f32| t.iter().map(f).fold(f32::MIN, f32::max);
                let (x0, x1) = (index(lo(|v| v.x)), (index(hi(|v| v.x)) + 3).min(w * k));
                let (y0, y1) = (index(lo(|v| v.y)), (index(hi(|v| v.y)) + 3).min(h * k));
                for y in y0..y1 {
                    for x in x0..x1 {
                        if soft::coverage(t, pos(x), pos(y)).is_some() {
                            count[y * w * k + x] += 1;
                        }
                    }
                }
            }
            if let Some(i) = count.iter().position(|&n| n != 1) {
                panic!(
                    "seed {seed} at {k}x: sample ({}, {}) covered {} times",
                    pos(i % (w * k)),
                    pos(i / (w * k)),
                    count[i]
                );
            }
        }
        // Additive (source one, destination one) in the translucent list.
        let mut pvr = Pvr::new();
        let mut vram = Vram::new();
        wide_render(&mut pvr, &mut vram, 19, 14, half);
        let lists = flat_strips(2, 1 << 29 | 1 << 26 | 2 << 22, 0xFF40_4040, &strips);
        let s = soft::region_setup(&pvr, &vram);
        let sw = soft::render_frame(&pvr, &vram, &lists, &s);
        if let Some(i) = sw.color.iter().position(|&c| c & 0xFF_FFFF != 0x40_4040) {
            panic!("seed {seed}, software: ({}, {}) is {:06X}", i % w, i / w, sw.color[i] & 0xFF_FFFF);
        }
        #[cfg(feature = "host-gpu")]
        if let Some(gpu) = gpu.as_mut() {
            for k in 1..=4u32 {
                gpu.set_scale(k);
                let hw = gpu.render(&pvr, &vram, &lists, &s).expect("GPU render");
                let wk = w * k as usize;
                if let Some(i) = hw.hi.iter().position(|&c| c & 0xFF_FFFF != 0x40_4040) {
                    panic!(
                        "seed {seed}, GPU {k}x: sample ({}, {}) is {:06X}",
                        i % wk,
                        i / wk,
                        hw.hi[i] & 0xFF_FFFF
                    );
                }
                if k == 1 {
                    assert!(hw.native.iter().zip(&sw.color).all(|(a, b)| a & 0xFF_FFFF == b & 0xFF_FFFF));
                }
            }
        }
    }
}

/// A GPU render's native picture is kept back from VRAM (`Sys::fb_hold`)
/// until something could see or change those bytes; whatever looks gets
/// what it would have got had the picture been stored at once.
#[test]
fn a_held_frame_buffer_reads_as_if_it_had_been_stored() {
    use super::pvr::soft::FbTarget;
    use aruangen_sh4::Bus;
    let fb = |sof: u32| FbTarget {
        ctrl: 1,
        stride: 1280,
        sof,
        x_clip: 639 << 16,
        y_clip: 479 << 16,
        half: false,
    };
    let at = |sof: u32, x: u32, y: u32| 0x0500_0000 + sof + y * 1280 + x * 2;
    let mut s = super::bus::Sys::default();
    s.fb_hold(fb(0x20_0000), vec![0x00FF_FFFF; 640 * 480], 640, 480);
    // Elsewhere in VRAM: the picture stays held.
    assert_eq!(s.read32(0x0500_0000), 0);
    s.write32(0x0400_0000, 0x1234_5678);
    assert_eq!(s.fb_stash.len(), 1);
    // A CPU read of one of its pixels gets the picture.
    assert_eq!(s.read16(at(0x20_0000, 100, 50)), 0xFFFF);
    assert!(s.fb_stash.is_empty());
    assert_eq!(s.read16(at(0x20_0000, 639, 479)), 0xFFFF);

    // A CPU write lands on top of the picture, not under it, and the
    // frame buffer is noted as holding more than its render (reads do
    // not do that).
    assert!(s.fb_dirty.is_empty());
    s.fb_hold(fb(0x20_0000), vec![0; 640 * 480], 640, 480);
    s.write16(at(0x20_0000, 7, 9), 0x1234);
    assert_eq!(s.read16(at(0x20_0000, 7, 9)), 0x1234);
    assert_eq!(s.read16(at(0x20_0000, 8, 9)), 0);
    assert_eq!(std::mem::take(&mut s.fb_dirty), [0x20_0000]);

    // The next render to the same buffer replaces a picture nothing
    // looked at (double buffering: two are held side by side); reading
    // one buffer stores that one only.
    s.fb_hold(fb(0x20_0000), vec![0x00FF_0000; 640 * 480], 640, 480);
    s.fb_hold(fb(0x60_0000), vec![0x0000_FF00; 640 * 480], 640, 480);
    s.fb_hold(fb(0x20_0000), vec![0x0000_00FF; 640 * 480], 640, 480);
    assert_eq!(s.fb_stash.len(), 2);
    assert_eq!(s.read16(at(0x20_0000, 200, 50)), 0x001F);
    assert_eq!(s.fb_stash.len(), 1);
    assert_eq!(s.read16(at(0x60_0000, 3, 3)), 0x07E0);
    assert!(s.fb_stash.is_empty());
    // A render that overlaps a held one in another layout stores it
    // first.
    s.fb_hold(fb(0x20_0000), vec![0x00FF_FFFF; 640 * 480], 640, 480);
    s.fb_hold(fb(0x20_0500), vec![0; 640 * 480], 640, 480);
    assert_eq!(s.fb_stash.len(), 1);
    assert_eq!(s.read16(at(0x20_0000, 0, 0)), 0xFFFF);

    // A savestate holds the stored picture.
    s.fb_hold(fb(0x20_0000), vec![0x00FF_FFFF; 640 * 480], 640, 480);
    s.fb_flush();
    assert_eq!(s.read16(at(0x20_0000, 0, 0)), 0xFFFF);
}

/// Sonic Adventure 2's shadow volumes are extruded to "infinity": one
/// end of their walls at x -1e8, y 2e9 (1/w = 1e5). The coverage of such
/// slivers near the character must follow the geometry: every sample's
/// in/out decision equals the one computed in double precision from the
/// near vertex. Measured from the far endpoint (the old order), x - 1e8
/// rounded to 8 px and the walls went several pixels wide: dark streaks
/// under the character, on both renderers.
#[test]
fn far_extruded_volume_walls_cover_by_their_geometry() {
    // Walls of one of the game's volumes (a foot's ring + far cap).
    let walls = [
        [(281.54, 333.32), (-9.88676e7, 2.0781e9), (-1.01107e8, 2.0773e9)],
        [(272.44, 331.09), (281.54, 333.32), (-1.01107e8, 2.0773e9)],
        [(290.1, 331.22), (-9.65833e7, 2.07735e9), (-9.88676e7, 2.0781e9)],
        [(267.82, 325.67), (272.44, 331.09), (-1.01991e8, 2.07542e9)],
        [(293.36, 325.85), (289.13, 320.18), (-9.55927e7, 2.07548e9)],
    ];
    let mut wrong = 0;
    for w in &walls {
        let t = w.map(|(x, y)| {
            let mut v = vtx(x, y);
            v.z = 1.0;
            v
        });
        // Reference: f64 edge functions taken from the near vertex.
        let p: Vec<(f64, f64)> = w.iter().map(|&(x, y)| (x as f32 as f64, y as f32 as f64)).collect();
        let area = (p[1].0 - p[0].0) * (p[2].1 - p[0].1) - (p[2].0 - p[0].0) * (p[1].1 - p[0].1);
        for y in 330..480 {
            for x in 240..320 {
                let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
                let e = |a: (f64, f64), b: (f64, f64)| {
                    let (n, f) = if a.0.abs() + a.1.abs() <= b.0.abs() + b.1.abs() { (a, b) } else { (b, a) };
                    let v = (f.0 - n.0) * (py - n.1) - (f.1 - n.1) * (px - n.0);
                    if (n, f) == (a, b) { v } else { -v }
                };
                let s = [e(p[0], p[1]), e(p[1], p[2]), e(p[2], p[0])];
                if s.iter().any(|v| v.abs() < 1e3) {
                    continue; // too close to call: the tie rules decide
                }
                let inside = s.iter().all(|&v| (v > 0.0) == (area > 0.0));
                let got = soft::coverage(&t, px as f32, py as f32).is_some();
                wrong += (inside != got) as u32;
            }
        }
    }
    assert_eq!(wrong, 0, "samples decided against the geometry");
}

/// One closed shadow volume of Sonic Adventure 2 (City Escape, the
/// owner's state: a glove's silhouette extruded to the far cap at x
/// -9e7, y 2.1e9, 1/w 1e5), the game's vertices as it sent them.
fn sa2_glove_volume() -> Vec<[(f32, f32, f32); 3]> {
    let far = |x: f32, y: f32| (x, y, 100000.0f32);
    let (a, b, c, d) = (
        (270.44492f32, 356.45895f32, 0.041066308f32),
        (293.28952, 361.44672, 0.040091336),
        (275.1271, 361.33142, 0.040113878),
        (284.4571, 363.33093, 0.03972302),
    );
    let (e, g, h, i) = (
        (273.4289f32, 351.40204f32, 0.042054795f32),
        (296.7375, 356.62982, 0.041032907),
        (282.67657, 349.28897, 0.042467847),
        (292.47058, 351.52878, 0.04203002),
    );
    let (fa, fb, fc, fd) = (
        far(-91880200.0, 2143356500.0),
        far(-86475520.0, 2145290200.0),
        far(-90999490.0, 2145244400.0),
        far(-88760800.0, 2146045300.0),
    );
    let (fe, fg, fh, fi) = (
        far(-90887020.0, 2141487400.0),
        far(-85482340.0, 2143421200.0),
        far(-88601750.0, 2140732300.0),
        far(-86363060.0, 2141533300.0),
    );
    vec![
        [a, b, c],
        [b, d, c],
        [fd, fc, d],
        [fc, c, d],
        [fb, fd, b],
        [fd, d, b],
        [e, g, a],
        [g, b, a],
        [fc, fa, c],
        [fa, a, c],
        [e, h, g],
        [h, i, g],
        [fi, fg, i],
        [fg, g, i],
        [fa, fe, a],
        [fe, e, a],
        [fg, fb, g],
        [fb, b, g],
        [fh, fi, h],
        [fi, i, h],
        [fe, fh, e],
        [fh, h, e],
        [fe, fg, fh],
        [fg, fi, fh],
        [fa, fb, fe],
        [fb, fg, fe],
        [fc, fd, fa],
        [fd, fb, fa],
    ]
}

#[test]
fn a_far_extruded_volume_in_front_of_the_floor_shades_nothing() {
    // The whole volume lies in front of the floor (1/w 0.0397 and more
    // against 0.0332), so every ray crosses it an even number of times:
    // no pixel is inside. Four of its walls (far vertex, two ring points)
    // have true areas of 6e9-1e10 that the textbook a-form rounded to 0:
    // they were dropped, and the walls next to them left 1-px dark lines
    // from the glove down to the floor (the owner's "dark lines rising
    // from the shadow along both sides of Sonic").
    let tris = sa2_glove_volume();
    let mut t = Ta::new();
    t.list_init(0);
    // A floor affected by modifier volumes.
    feed(&mut t, &[4 << 29 | 0x80 | 2, 6 << 29, 0, 0, 0, 0, 0, 0]);
    for (k, &(x, y)) in [(0.0f32, 0.0f32), (640.0, 0.0), (0.0, 480.0), (640.0, 480.0)]
        .iter()
        .enumerate()
    {
        let end = if k == 3 { 1 << 28 } else { 0 };
        feed(&mut t, &[7 << 29 | end, f(x), f(y), f(0.0332), 0, 0, 0xFF80_8080, 0]);
    }
    feed(&mut t, &[0; 8]);
    for (k, tri) in tris.iter().enumerate() {
        let instr = if k + 1 == tris.len() { 1 } else { 0 };
        feed(&mut t, &[4 << 29 | 1 << 24, instr << 29, 0, 0, 0, 0, 0, 0]);
        let mut w = vec![7 << 29];
        for &(x, y, z) in tri {
            w.extend_from_slice(&[f(x), f(y), f(z)]);
        }
        w.resize(16, 0);
        feed(&mut t, &w);
    }
    feed(&mut t, &[0; 8]);
    let lists = t.take_for_render(0);
    assert_eq!(lists.lists[ta::OPAQUE_MOD].polys.len(), 28);
    let mut pvr = Pvr::new();
    let mut vram = Vram::new();
    wide_render(&mut pvr, &mut vram, 19, 14, true);
    pvr.set(FPU_SHAD_SCALE, 0x100 | 0x40);
    let s = soft::region_setup(&pvr, &vram);
    let sw = soft::render_frame(&pvr, &vram, &lists, &s);
    let inside = sw.modmask.iter().filter(|&&m| m).count();
    let dark = sw.color.iter().filter(|&&c| c & 0xFF_FFFF != 0x80_8080).count();
    assert_eq!((inside, dark), (0, 0), "software: pixels inside / shaded");
    #[cfg(feature = "host-gpu")]
    {
        let mut gpu = match super::pvr::gpu::Gpu::open() {
            Ok(g) => g,
            Err(e) => {
                eprintln!("skipping the GPU half: {e}");
                return;
            }
        };
        for k in 1..=4 {
            gpu.set_scale(k);
            let hw = gpu.render(&pvr, &vram, &lists, &s).expect("GPU render");
            let dark = hw.hi.iter().filter(|&&c| c & 0xFF_FFFF != 0x80_8080).count();
            assert_eq!(dark, 0, "GPU {k}x: {dark} samples shaded");
        }
    }
}

/// The clock takes writes only after write-enable (0x00710008 bit 0) and
/// reports the new setting to the front end once (`Dreamcast::
/// take_clock_set`), which keeps its offset to the host's local time: the
/// real BIOS asks for the date again whenever the clock is behind the
/// time of its last setting (it was started in UTC, an hour behind the
/// owner's local setting).
#[test]
fn clock_takes_writes_only_when_enabled() {
    let mut a = Aica::new();
    a.rtc = 1000;
    a.write_rtc(0x0071_0000, 0x1234);
    a.write_rtc(0x0071_0004, 0x5678);
    assert_eq!(a.rtc, 1000);
    assert!(!a.rtc_set);
    a.write_rtc(0x0071_0008, 1);
    a.write_rtc(0x0071_0000, 0x1234);
    a.write_rtc(0x0071_0004, 0x5678);
    assert_eq!(a.rtc, 0x1234_5678);
    assert!(a.rtc_set);
    // Write-enable is spent by the low half.
    a.write_rtc(0x0071_0004, 0x9999);
    assert_eq!(a.rtc, 0x1234_5678);
}

/// Wait until the host's clock has just crossed a second boundary.
fn cross_a_host_second() {
    let start = super::aica::rtc_now();
    let t = std::time::Instant::now();
    while super::aica::rtc_now() == start && t.elapsed() < std::time::Duration::from_secs(3) {
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

/// A machine never reads the host's clock: two machines created a second
/// apart power on with the same clock and the same flash. (The clock used
/// to start at the host's time: Soul Calibur copies it to RAM, and the
/// interpreter / recompiler trace failed by 1 in that word whenever a
/// second boundary fell between the two `load`s — under heavy load.)
#[test]
fn machines_created_apart_power_on_identically() {
    let a = Aica::new();
    let fa = super::hle::build_flash(super::hle::Region::Usa, false);
    cross_a_host_second();
    let b = Aica::new();
    let fb = super::hle::build_flash(super::hle::Region::Usa, false);
    assert_eq!(a.rtc, b.rtc, "power-on clock");
    assert!(fa == fb, "factory flash");
    assert_eq!(a.rtc, super::aica::POWER_ON_CLOCK);
}

/// The clock runs on emulated time only: one second per AUDIO_HZ output
/// samples, however long the host takes.
#[test]
fn clock_ticks_with_emulated_time_only() {
    let mut a = Aica::new();
    a.sync(SH4_PER_SAMPLE * AUDIO_HZ as u64 / 2);
    cross_a_host_second();
    assert_eq!(a.rtc, super::aica::POWER_ON_CLOCK, "half a second");
    a.sync(SH4_PER_SAMPLE * AUDIO_HZ as u64 * 3);
    assert_eq!(a.rtc, super::aica::POWER_ON_CLOCK + 3);
}

/// Each machine has its own software texture cache. The cache used to be
/// process-wide while its entries were validated against one VRAM's write
/// stamps: a second machine (another test thread, the other engine of the
/// recompiler trace) with its own texture at the same address was handed
/// the first one's picture, so what a machine drew depended on what the
/// others had drawn before.
#[test]
fn machines_never_share_textures() {
    let mut pa = Pvr::new();
    let mut va = Vram::new();
    let la = test_scene(&mut pa, &mut va);
    let sa = soft::region_setup(&pa, &va);
    let fa = soft::render_frame(&pa, &va, &la, &sa);
    // Same scene, other texture contents at the same address.
    let mut pb = Pvr::new();
    let mut vb = Vram::new();
    let lb = test_scene(&mut pb, &mut vb);
    for i in 0..16 * 16usize {
        vb.put(0x10_0000 + i * 2, &0x801Fu16.to_le_bytes());
    }
    let sb = soft::region_setup(&pb, &vb);
    let fb = soft::render_frame(&pb, &vb, &lb, &sb);
    // Machine B drawn alone, in a fresh machine.
    let mut pc = Pvr::new();
    let mut vc = Vram::new();
    let lc = test_scene(&mut pc, &mut vc);
    for i in 0..16 * 16usize {
        vc.put(0x10_0000 + i * 2, &0x801Fu16.to_le_bytes());
    }
    let sc = soft::region_setup(&pc, &vc);
    let fc = soft::render_frame(&pc, &vc, &lc, &sc);
    assert!(fa.color != fb.color, "machine B drew machine A's texture");
    assert!(fb.color == fc.color);
}
