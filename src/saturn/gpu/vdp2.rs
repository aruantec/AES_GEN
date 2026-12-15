//! VDP2 on the GPU: the per-line snapshots packed for `vdp2.wgsl`, its
//! pipeline, and one frame's dispatch.
//!
//! Record layout (u32 words per picture row, `LW`): see `pack_line`; the
//! shader reads the same offsets.

use super::{Core, Slot, ensure};
use crate::saturn::vdp2::snap::{Attr, Chars, LineSnap, RotParam};

/// Words per packed row.
pub const LW: usize = 704;
const NBG0: usize = 64;
const NBGW: usize = 112;
const RBG0: usize = 512;
const RBGW: usize = 96;
const RPW: usize = 40;

#[inline]
fn b(v: bool) -> u32 {
    v as u32
}

#[inline]
fn w(v: i64) -> u32 {
    v as i32 as u32
}

fn pack_attr(a: &Attr) -> [u32; 2] {
    [
        a.prio as u32
            | (a.spr_mode as u32) << 3
            | (a.scc_mode as u32) << 5
            | (a.sfcode as u32) << 8
            | b(a.cc_en) << 16
            | b(a.co_en) << 17
            | b(a.co_sel) << 18
            | b(a.sd_en) << 19
            | b(a.lc_en) << 20
            | b(a.transparent_code) << 21
            | (a.ratio as u32 & 0x1F) << 24,
        (a.cram_ofs as u32 & 7) | (a.mosaic as u32) << 8 | (a.win as u32) << 16,
    ]
}

fn pack_chars(c: &Chars) -> [u32; 2] {
    [
        b(c.bitmap)
            | (c.depth as u32) << 1
            | b(c.char2) << 4
            | b(c.pn1) << 5
            | b(c.cnsm) << 6
            | (c.supp as u32 & 0x3FF) << 8
            | b(c.bmp_pr) << 20
            | b(c.bmp_cc) << 21
            | (c.bmp_pal as u32 & 0x7F) << 24,
        (c.bmp_w & 0xFFFF) | (c.bmp_h & 0xFFFF) << 16,
    ]
}

fn pack_param(p: &RotParam, o: &mut [u32]) {
    let v = [
        p.xsp, p.ysp, p.dx, p.dy, p.xp, p.yp, p.kx, p.ky, p.ka, p.dka,
    ];
    for (i, x) in v.iter().enumerate() {
        o[i] = w(*x);
    }
    o[10] = b(p.coef_on)
        | b(p.coef_word1) << 1
        | (p.coef_mode as u32) << 2
        | b(p.coef_lce) << 4
        | b(p.coef_cram) << 5;
    o[11] = p.coef_base;
    o[12] = p.plane_w;
    o[13] = p.plane_h;
    o[14] = p.over as u32;
    o[15] = p.ovpn as u32;
    o[16] = p.bmp_base;
    o[17..33].copy_from_slice(&p.maps);
}

/// Pack one row's snapshot into `o` (`LW` words).
pub fn pack_line(s: &LineSnap, o: &mut [u32]) {
    o[..LW].fill(0);
    o[0] = s.width;
    o[1] = s.y;
    o[2] = s.v;
    o[3] = b(s.blank);
    let c = &s.comp;
    o[4] = c.cram_mode as u32;
    o[5] = b(c.add)
        | b(c.ratio_second) << 1
        | b(c.ext) << 2
        | b(c.gradation) << 3
        | b(c.lc_cc_en) << 4
        | b(c.bk_co_en) << 5
        | b(c.bk_co_sel) << 6
        | b(c.bk_sd_en) << 7
        | b(c.cc_rgb_only) << 8;
    o[6] = c.grad_screen as u32;
    o[7] = c.lc_ratio as u32;
    o[8] = c.bk_ratio as u32;
    o[9] = c.back;
    o[10] = c.lc_addr as u32;
    for i in 0..3 {
        o[11 + i] = c.coa[i] as u32;
        o[14 + i] = c.cob[i] as u32;
    }
    for (i, wi) in s.win.w.iter().enumerate() {
        o[17 + 3 * i] = b(wi.on_line);
        o[18 + 3 * i] = wi.sx as u32;
        o[19 + 3 * i] = wi.ex as u32;
    }
    o[23] = b(s.win.sw_on);
    for i in 0..8 {
        o[24 + i] = s.win.ctl[i] as u32;
    }
    let sp = &s.spr;
    o[32] = sp.stype as u32;
    o[33] = b(sp.clmd)
        | b(sp.win_en) << 1
        | b(sp.cc_en) << 2
        | b(sp.co_en) << 3
        | b(sp.co_sel) << 4
        | b(sp.lc_en) << 5
        | b(sp.tp_shadow) << 6
        | b(sp.rotate) << 7
        | b(sp.hires) << 8;
    o[34] = sp.cc_cond as u32;
    o[35] = sp.cc_num as u32;
    for i in 0..8 {
        o[36 + i] = sp.prio[i] as u32;
        o[44 + i] = sp.ratio[i] as u32;
    }
    o[52] = sp.cram_ofs as u32;
    o[53] = w(sp.sx);
    o[54] = w(sp.sy);
    o[55] = w(sp.sdx);
    o[56] = w(sp.sdy);
    o[57] = s.pal_ver;
    for (i, n) in s.nbg.iter().enumerate() {
        let b0 = NBG0 + i * NBGW;
        if !n.on {
            continue;
        }
        o[b0] = 1;
        o[b0 + 1..b0 + 3].copy_from_slice(&pack_attr(&n.attr));
        o[b0 + 3..b0 + 5].copy_from_slice(&pack_chars(&n.chars));
        o[b0 + 5] = n.plane_w;
        o[b0 + 6] = n.plane_h;
        o[b0 + 7..b0 + 11].copy_from_slice(&n.maps);
        o[b0 + 11] = n.bmp_base;
        o[b0 + 12] = w(n.x0);
        o[b0 + 13] = w(n.dx);
        o[b0 + 14] = w(n.y);
        o[b0 + 15] = b(n.vcs) | (b(n.line_y) << 1);
        if n.vcs {
            for (j, v) in n.vcs_y.iter().enumerate() {
                o[b0 + 16 + j] = *v as u32;
            }
        }
    }
    for (i, r) in s.rbg.iter().enumerate() {
        let b0 = RBG0 + i * RBGW;
        if !r.on {
            continue;
        }
        o[b0] = 1;
        o[b0 + 1..b0 + 3].copy_from_slice(&pack_attr(&r.attr));
        o[b0 + 3..b0 + 5].copy_from_slice(&pack_chars(&r.chars));
        o[b0 + 5] = r.mode as u32;
        pack_param(&r.params[0], &mut o[b0 + 8..b0 + 8 + RPW]);
        pack_param(&r.params[1], &mut o[b0 + 8 + RPW..b0 + 8 + 2 * RPW]);
    }
}

/// Big-endian bytes as the shader's u32 words.
pub(super) fn be_words(bytes: &[u8], out: &mut Vec<u32>) {
    out.clear();
    out.extend(bytes.chunks(4).map(|c| {
        let mut q = [0u8; 4];
        q[..c.len()].copy_from_slice(c);
        u32::from_be_bytes(q)
    }));
}

/// The VDP2 kernel (one per process).
pub struct Pipes {
    pub(super) bgl: wgpu::BindGroupLayout,
    pub(super) pipe: wgpu::ComputePipeline,
}

pub fn pipelines(device: &wgpu::Device, cache: Option<&wgpu::PipelineCache>) -> Pipes {
    let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("saturn vdp2"),
        source: wgpu::ShaderSource::Wgsl(include_str!("vdp2.wgsl").into()),
    });
    let entry = |b: u32, ro: bool| wgpu::BindGroupLayoutEntry {
        binding: b,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Storage { read_only: ro },
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    };
    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("saturn vdp2"),
        entries: &[
            entry(0, true),
            entry(1, true),
            entry(2, true),
            entry(3, true),
            entry(4, true),
            entry(5, true),
            entry(6, false),
        ],
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("saturn vdp2"),
        bind_group_layouts: &[Some(&bgl)],
        immediate_size: 0,
    });
    let pipe = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("saturn vdp2"),
        layout: Some(&layout),
        module: &module,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache,
    });
    Pipes { bgl, pipe }
}

/// The buffers of one frame in flight (they live across frames and only
/// grow).
#[derive(Default)]
pub struct Bufs {
    params: Option<Slot>,
    vram: Option<Slot>,
    cram: Option<Slot>,
    pal: Option<Slot>,
    lines: Option<Slot>,
    spr: Option<Slot>,
    pub(super) out: Option<Slot>,
    pool: crate::present::Pool,
    pub(super) direct: Option<crate::present::Frame>,
    pub(super) readback: Option<Slot>,
    words: Vec<u32>,
}

/// What a frame's sprite layer comes from, as the shader sees it.
pub enum SpriteIn<'a> {
    None,
    /// The VDP1 frame buffer as displayed (bytes, pixels per line, 8-bit).
    Native(&'a [u8], usize, bool),
    /// The sprite layer drawn on the GPU at k x resolution (`Vdp1Gpu`):
    /// one u32 per k-pixel holding the frame buffer word / byte; frame
    /// buffer pixels per line and rows, 8-bit.
    Gpu(&'a wgpu::Buffer, u32, u32, bool),
}

/// Upload a frame and record its dispatch and read-back copy into `enc`;
/// returns the picture's byte size.
#[allow(clippy::too_many_arguments)]
pub fn encode(
    core: &Core,
    b: &mut Bufs,
    lines: &[LineSnap],
    vram: &[u8],
    cram: &[u8],
    pal: &[u32],
    sprite: SpriteIn,
    width: u32,
    height: u32,
    k: u32,
    enc: &mut wgpu::CommandEncoder,
) -> u64 {
    let dev = &core.device;
    let q = &core.queue;
    let st = wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST;
    let (spr_src, fb_w, bits8, fb_bytes) = match sprite {
        SpriteIn::None => (0u32, 0u32, 0u32, 0u32),
        SpriteIn::Native(fb, wd, b8) => (
            if fb.is_empty() { 0 } else { 1 },
            wd as u32,
            b8 as u32,
            fb.len() as u32,
        ),
        SpriteIn::Gpu(_, fw, fh, b8) => (2, fw, b8 as u32, fw * fh * if b8 { 1 } else { 2 }),
    };
    let params = [width, height, k, spr_src, fb_w, bits8, fb_bytes, 0];
    let pb = ensure(dev, &mut b.params, 32, st, "vdp2 params");
    q.write_buffer(pb, 0, bytemuck_u32(&params));
    let mut words = std::mem::take(&mut b.words);
    be_words(vram, &mut words);
    let vb = ensure(dev, &mut b.vram, (words.len() * 4) as u64, st, "vdp2 vram");
    q.write_buffer(vb, 0, bytemuck_u32(&words));
    be_words(cram, &mut words);
    let cb = ensure(dev, &mut b.cram, (words.len() * 4) as u64, st, "vdp2 cram");
    q.write_buffer(cb, 0, bytemuck_u32(&words));
    let palb = ensure(dev, &mut b.pal, (pal.len() * 4) as u64, st, "vdp2 pal");
    q.write_buffer(palb, 0, bytemuck_u32(pal));
    words.clear();
    words.resize(height as usize * LW, 0);
    for (i, s) in lines.iter().take(height as usize).enumerate() {
        pack_line(s, &mut words[i * LW..(i + 1) * LW]);
    }
    for row in lines.len()..height as usize {
        words[row * LW + 3] = 1;
    }
    let lb = ensure(
        dev,
        &mut b.lines,
        (words.len() * 4) as u64,
        st,
        "vdp2 lines",
    );
    q.write_buffer(lb, 0, bytemuck_u32(&words));
    match sprite {
        SpriteIn::Native(fb, _, _) if !fb.is_empty() => be_words(fb, &mut words),
        _ => {
            words.clear();
            words.push(0);
        }
    }
    let sb = ensure(
        dev,
        &mut b.spr,
        (words.len() * 4) as u64,
        st,
        "vdp2 sprites",
    );
    q.write_buffer(sb, 0, bytemuck_u32(&words));
    b.words = words;
    let bytes = (width * k) as u64 * (height * k) as u64 * 4;
    ensure(
        dev,
        &mut b.out,
        bytes,
        wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
        "vdp2 out",
    );
    fn sl(s: &Option<Slot>) -> wgpu::BindingResource<'_> {
        s.as_ref().unwrap().buf.as_entire_binding()
    }
    let bind = dev.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("saturn vdp2"),
        layout: &core.vdp2.bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: sl(&b.params),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: sl(&b.vram),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: sl(&b.cram),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: sl(&b.pal),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: sl(&b.lines),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: match sprite {
                    SpriteIn::Gpu(buf, ..) => buf.as_entire_binding(),
                    _ => sl(&b.spr),
                },
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: sl(&b.out),
            },
        ],
    });
    {
        let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("saturn vdp2"),
            timestamp_writes: None,
        });
        pass.set_pipeline(&core.vdp2.pipe);
        pass.set_bind_group(0, &bind, &[]);
        pass.dispatch_workgroups((width * k).div_ceil(8), (height * k).div_ceil(8), 1);
    }
    b.direct = b.pool.copy(enc, &b.out.as_ref().unwrap().buf, 0, bytes);
    if b.direct.is_some() {
        return bytes;
    }
    ensure(
        dev,
        &mut b.readback,
        bytes,
        wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        "vdp2 readback",
    );
    enc.copy_buffer_to_buffer(
        &b.out.as_ref().unwrap().buf,
        0,
        &b.readback.as_ref().unwrap().buf,
        0,
        bytes,
    );
    bytes
}

fn bytemuck_u32(v: &[u32]) -> &[u8] {
    // SAFETY: u32 has no padding; the byte view covers the same memory.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, v.len() * 4) }
}

// GPU renderer checks: the same scenes drawn by `saturn::gpu` must equal
// the software picture at k = 1. Skipped without a GPU adapter.
#[cfg(test)]
mod tests {
    use crate::saturn::gpu::{FrameJob, Renderer, SpriteSrc};
    use crate::saturn::vdp2::tests::*;
    use crate::saturn::vdp2::{SpriteFb, Vdp2, reg};
    use std::sync::Arc;

    fn open() -> Option<Renderer> {
        match Renderer::open() {
            Ok(r) => Some(r),
            Err(e)
                if e.starts_with("no GPU adapter")
                    || e.starts_with("only a software")
                    || e.contains("forced") =>
            {
                eprintln!("no GPU renderer, skipped: {e}");
                None
            }
            Err(e) => panic!("GPU renderer failed: {e}"),
        }
    }

    fn src(fb: &Option<(Vec<u8>, usize, bool)>) -> SpriteSrc {
        match fb {
            Some((fb, width, bits8)) => SpriteSrc::Native {
                fb: fb.clone(),
                width: *width,
                bits8: *bits8,
                rotate: false,
            },
            None => SpriteSrc::None,
        }
    }

    fn draw(
        r: &mut Renderer,
        v: &mut Vdp2,
        fb: &Option<(Vec<u8>, usize, bool)>,
        k: u32,
    ) -> (Vec<u32>, Vec<u32>) {
        let spr = match fb {
            Some((f, w_, b8)) => SpriteFb {
                fb: f,
                width: *w_,
                bits8: *b8,
                rotate: false,
            },
            None => SpriteFb::none(),
        };
        let soft = frame(v, &spr);
        r.set_scale(k);
        assert!(r.submit(FrameJob::from_vdp2(v, src(fb))));
        let (pic, pw, ph) = r.finish().expect("gpu frame");
        let (_, w_, h) = v.framebuffer();
        assert_eq!((pw, ph), (w_ * k as usize, h * k as usize));
        (soft, pic.to_vec())
    }

    type Scene = (&'static str, fn() -> (Vdp2, Option<(Vec<u8>, usize, bool)>));

    fn scenes() -> Vec<Scene> {
        vec![
            ("cells", || (cell_scene(), None)),
            ("scroll zoom", || {
                let mut v = cell_scene();
                w(&mut v, 0x70, 4);
                w(&mut v, 0x72, 0x8000);
                w(&mut v, 0x78, 0);
                w(&mut v, 0x7A, 0xC000);
                w(&mut v, 0x74, 3);
                (v, None)
            }),
            ("line scroll", || {
                let mut v = cell_scene();
                w(&mut v, reg::SCRCTL, 0x1E);
                w(&mut v, reg::LSTA0U, 1);
                w(&mut v, reg::LSTA0U + 2, 0x8000);
                for e in 0..128u32 {
                    wv32(&mut v, 0x30000 + e * 12, (e % 9) << 16);
                    wv32(&mut v, 0x30000 + e * 12 + 4, (e / 3) << 16);
                    wv32(&mut v, 0x30000 + e * 12 + 8, 0xC000 + e * 0x100);
                }
                (v, None)
            }),
            ("vertical cell scroll", || {
                let mut v = cell_scene();
                for i in 0..4096u32 {
                    wv16(
                        &mut v,
                        0x2000 + i * 2,
                        0x2001 | (((i >> 6) as u16 & 1) << 12),
                    );
                }
                w(&mut v, 0x70, 4); // First visible cell is only four pixels wide.
                w(&mut v, reg::SCRCTL, 0x01);
                w(&mut v, reg::VCSTAU, 1);
                w(&mut v, reg::VCSTAU + 2, 0x8000);
                for c in 0..42u32 {
                    wv32(&mut v, 0x30000 + c * 4, (c * 3) << 16);
                }
                (v, None)
            }),
            ("hi-res colour calculation", || {
                let mut v = hires_cc_scene();
                w(&mut v, reg::TVMD, 0x8002);
                (v, None)
            }),
            ("mosaic", || {
                let mut v = cell_scene();
                w(&mut v, reg::MZCTL, 0x3201);
                (v, None)
            }),
            ("rotation coefficients", || {
                let mut v = rot_scene();
                let t = 0x10000;
                wv32(&mut v, t + 0x58, 0x10000);
                wv32(&mut v, t + 0x5C, 0x400);
                w(&mut v, reg::KTCTL, 1 | 0x10);
                w(&mut v, reg::KTAOF, 1);
                w(&mut v, reg::LNCLEN, 0x10);
                for y in 0..2048u32 {
                    let k = if y % 37 == 3 {
                        0x8000_8000
                    } else {
                        0x4000 + (y % 50) * 0x400
                    };
                    wv32(&mut v, 0x40000 + y * 4, k | ((y & 0x7F) << 24));
                }
                (v, None)
            }),
            ("rotation turn and screen over", || {
                let mut v = rot_scene();
                for y in 0..256u32 {
                    for x in 0..512u32 {
                        v.write8(0x20000 + y * 512 + x, (x ^ y) as u8);
                    }
                }
                let t = 0x10000;
                let f = |x: f64| ((x * 1024.0) as i64 as u32) << 6;
                wv32(&mut v, t, 100 << 16);
                wv32(&mut v, t + 0x1C, f(0.9));
                wv32(&mut v, t + 0x20, f(-0.43));
                wv32(&mut v, t + 0x28, f(0.43));
                wv32(&mut v, t + 0x2C, f(0.9));
                w(&mut v, reg::PLSZ, 2 << 10);
                (v, None)
            }),
            ("busy", || {
                let (v, fb) = busy_scene();
                (v, Some((fb, 512, false)))
            }),
            ("mixing, shadows, windows", || {
                let mut v = base();
                solid(&mut v, 0, 0, RED, 3);
                solid(&mut v, 1, 2, BLUE, 2);
                cram(&mut v, 0x10, c15(0, 31, 0));
                cram(&mut v, 0x40, c15(5, 9, 31));
                w(&mut v, reg::PRISA, 0x0401);
                w(&mut v, reg::SPCTL, 0x0302);
                w(&mut v, reg::CCCTL, 0x463);
                w(&mut v, reg::CCRNA, 0x0A10);
                w(&mut v, reg::LCTAU + 2, 0x8000);
                wv16(&mut v, 0x10000, 0x40);
                w(&mut v, reg::LNCLEN, 2);
                w(&mut v, reg::SDCTL, 0x103);
                w(&mut v, reg::CLOFEN, 1);
                w(&mut v, reg::COAR, 0x1F0);
                w(&mut v, reg::WPSX0, 40 << 1);
                w(&mut v, reg::WPSX0 + 4, 90 << 1);
                w(&mut v, reg::WPSX0 + 6, 5);
                w(&mut v, reg::WCTLA, 0x0200);
                let mut fb = vec![0u8; 0x40000];
                for y in 0..8usize {
                    for x in 0..320usize {
                        let d: u16 = match x / 20 % 5 {
                            0 => 0x4010,
                            1 => 0x7FE,
                            2 => 0x8010,
                            3 => 0x8000,
                            _ => 0,
                        };
                        fb[(y * 512 + x) * 2..(y * 512 + x) * 2 + 2]
                            .copy_from_slice(&d.to_be_bytes());
                    }
                }
                (v, Some((fb, 512, false)))
            }),
            ("rgb bitmaps and 8-bit sprites", || {
                let mut v = base();
                w(&mut v, reg::BGON, 1);
                w(&mut v, reg::CHCTLA, 0x42);
                w(&mut v, reg::MPOFN, 1);
                w(&mut v, reg::PRINA, 1);
                for i in 0..512 * 8u32 {
                    wv32(&mut v, 0x20000 + i * 4, 0x8000_0000 | (i * 0x01_0305));
                }
                w(&mut v, reg::SPCTL, 0x8);
                w(&mut v, reg::PRISA, 0x0500);
                cram(&mut v, 0x22, c15(0, 0, 9));
                let mut fb = vec![0u8; 0x40000];
                for (i, b_) in fb.iter_mut().enumerate().take(1024 * 8) {
                    *b_ = if i % 7 < 3 { 0xA2 } else { 0 };
                }
                (v, Some((fb, 1024, true)))
            }),
        ]
    }

    #[test]
    fn gpu_matches_software_at_1x() {
        let Some(mut r) = open() else { return };
        for (name, make) in scenes() {
            let (mut v, fb) = make();
            let (soft, gpu) = draw(&mut r, &mut v, &fb, 1);
            assert!(
                soft.iter().filter(|&&c| c != 0).count() > 500,
                "{name}: empty scene"
            );
            let bad = soft.iter().zip(&gpu).position(|(a, b)| a != b);
            if let Some(i) = bad {
                let (_, w_, _) = v.framebuffer();
                panic!(
                    "{name}: first difference at ({}, {}): software {:06X} gpu {:06X}",
                    i % w_,
                    i / w_,
                    soft[i],
                    gpu[i]
                );
            }
        }
    }

    #[test]
    fn gpu_double_density_matches() {
        let Some(mut r) = open() else { return };
        let mut v = cell_scene();
        w(&mut v, reg::TVMD, 0x80C0);
        for odd in [true, false] {
            v.set_counters(0, 0, false, false, odd);
            for y in 0..v.active_lines() {
                v.draw_line(y, &SpriteFb::none());
            }
        }
        assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::None)));
        let (pic, _, h) = r.finish().unwrap();
        assert_eq!(h, 448);
        assert_eq!(&pic[..], v.framebuffer().0);
    }

    #[test]
    fn vertical_line_scroll_preserves_independent_rows() {
        let Some(mut r) = open() else { return };
        let mut v = cell_scene();
        w(&mut v, reg::SCRCTL, 6);
        w(&mut v, reg::LSTA0U, 1);
        w(&mut v, reg::LSTA0U + 2, 0x8000);
        for y in 0..256u32 {
            wv32(&mut v, 0x30000 + y * 8, (y % 5) << 16);
            wv32(&mut v, 0x30004 + y * 8, (3 * y) << 16);
        }
        let (soft, gpu) = draw(&mut r, &mut v, &None, 4);
        let (_, width, _) = v.framebuffer();
        for (i, &pixel) in gpu.iter().enumerate() {
            assert_eq!(pixel, soft[i / (16 * width) * width + (i / 4) % width]);
        }
    }

    #[test]
    fn gpu_upscales_cells_nearest() {
        let Some(mut r) = open() else { return };
        for k in [2u32, 4] {
            let mut v = cell_scene();
            let (soft, gpu) = draw(&mut r, &mut v, &None, k);
            let (_, w_, h) = v.framebuffer();
            let kw = w_ * k as usize;
            for y in 0..h * k as usize {
                for x in 0..kw {
                    let s = soft[(y / k as usize) * w_ + x / k as usize];
                    assert_eq!(gpu[y * kw + x], s, "k={k} at ({x}, {y})");
                }
            }
        }
        // A rotated plane at 4x: as many distinct colours or more.
        let mut v = rot_scene();
        let (soft, gpu) = draw(&mut r, &mut v, &None, 4);
        assert!(
            gpu.iter().filter(|&&c| c != 0).count()
                >= 15 * soft.iter().filter(|&&c| c != 0).count()
        );
    }

    /// The sprite layer drawn by the VDP1 kernels (no primitives: the
    /// buffer as the draw found it) gives the same picture as the native
    /// buffer, at 1x and 2x.
    #[test]
    fn gpu_vdp1_layer_matches_native() {
        let Some(mut r) = open() else { return };
        for (name, make) in scenes() {
            let (mut v, fb) = make();
            let Some((fb, width, bits8)) = fb else {
                continue;
            };
            for k in [1u32, 2] {
                let (_, native) = draw(&mut r, &mut v, &Some((fb.clone(), width, bits8)), k);
                let rows = (fb.len() / (width * if bits8 { 1 } else { 2 })) as u32;
                let job = crate::saturn::vdp1::SpriteJob {
                    smooth_rgb: false,
                    prims: Vec::new(),
                    vram: vec![0; 0x80000],
                    base: fb.clone(),
                    native: fb.clone(),
                    width: width as u32,
                    height: rows,
                    bits8,
                    rotate: false,
                    hdtv: false,
                    die: false,
                    dil: false,
                    eos: false,
                    serial: 0,
                };
                assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::Prims(job))));
                let (pic, _, _) = r.finish().unwrap();
                assert!(&pic[..] == &native[..], "{name} k={k}: VDP1 layer differs");
            }
        }
    }

    /// Renderers opened, used and dropped (some with a frame still in
    /// flight) on several threads at once all share the one device.
    #[test]
    fn renderers_on_many_threads_share_one_device() {
        let Some(r0) = open() else { return };
        drop(r0);
        let first = crate::saturn::gpu::core().unwrap();
        let th: Vec<_> = (0..6)
            .map(|t| {
                std::thread::spawn(move || {
                    for i in 0..4 {
                        let c = crate::saturn::gpu::core().unwrap();
                        let mut r = Renderer::open().unwrap();
                        r.set_scale(1 + (t + i) as u32 % 4);
                        let mut v = cell_scene();
                        lines(&mut v, 224, &SpriteFb::none());
                        assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::None)));
                        if (t + i) % 2 == 0 {
                            assert!(r.finish().is_some());
                        }
                        drop(r);
                        let _g = crate::saturn::gpu::vdp1::Vdp1Gpu::with_pipelines(&c.vdp1);
                        assert!(Arc::ptr_eq(&c, &crate::saturn::gpu::core().unwrap()));
                    }
                })
            })
            .collect();
        for t in th {
            t.join().unwrap();
        }
        assert!(Arc::ptr_eq(&first, &crate::saturn::gpu::core().unwrap()));
        assert!(first.failed().is_none());
    }

    /// Share of the k x k blocks of a picture region that hold more than
    /// one colour (0 = a 1x picture replicated).
    fn split_blocks(
        pic: &[u32],
        pw: usize,
        k: usize,
        x0: usize,
        y0: usize,
        x1: usize,
        y1: usize,
    ) -> usize {
        let mut n = 0;
        for by in y0..y1 {
            for bx in x0..x1 {
                let c = pic[by * k * pw + bx * k];
                let split =
                    (0..k).any(|sy| (0..k).any(|sx| pic[(by * k + sy) * pw + bx * k + sx] != c));
                n += split as usize;
            }
        }
        n
    }

    /// At 4x the edges of a VDP1 polygon (drawn from its primitives) and
    /// of a rotated RBG0's stripes fall inside the 4 x 4 blocks of a native
    /// dot: the picture has 4x detail, not 1x dots made bigger. The same
    /// frame with the native sprite buffer has no split block in the
    /// polygon's area.
    #[test]
    fn polygon_edges_and_rotation_have_4x_detail() {
        let Some(mut r) = open() else { return };
        let mut v1 = crate::saturn::vdp1::Vdp1::new();
        v1.set_gpu_jobs(true);
        // One RGB polygon with slanted edges, then END.
        let cmd: [u16; 15] = [
            4,
            0,
            0x00C0,
            0x8000 | c15(31, 31, 0),
            0,
            0,
            20,
            20,
            150,
            45,
            120,
            130,
            15,
            100,
            0,
        ];
        for (i, x) in cmd.iter().enumerate() {
            v1.write16(i as u32 * 2, *x);
        }
        v1.write16(0x20, 0x8000);
        v1.write16(0x100002, 0);
        v1.write16(0x100004, 2);
        v1.vblank_out();
        while !v1.run(10_000) {}
        v1.vblank_in();
        v1.vblank_out();
        // The frame change latches one line after V-blank-out.
        v1.run(crate::saturn::vdp1::LATCH_DELAY);
        let job = v1.take_sprite_job().expect("a VDP1 job");
        let native_fb = job.native.clone();
        // VDP2: a rotated striped RBG0 under the sprites (RGB sprite data).
        let make = || {
            let mut v = rot_scene();
            for y in 0..256u32 {
                for x in 0..512u32 {
                    v.write8(0x20000 + y * 512 + x, ((x / 6) % 200 + 1) as u8);
                }
            }
            let t = 0x10000;
            let f = |x: f64| ((x * 1024.0) as i64 as u32) << 6;
            wv32(&mut v, t + 0x1C, f(0.94));
            wv32(&mut v, t + 0x20, f(-0.34));
            wv32(&mut v, t + 0x28, f(0.34));
            wv32(&mut v, t + 0x2C, f(0.94));
            w(&mut v, reg::SPCTL, 0x20);
            w(&mut v, reg::PRISA, 7);
            v
        };
        let mut v = make();
        frame(&mut v, &SpriteFb::none());
        r.set_scale(4);
        assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::Prims(job))));
        let (pic, pw, _) = r.finish().unwrap();
        // Polygon area (its edges cross it) and an RBG0-only area.
        let poly = split_blocks(&pic, pw, 4, 15, 20, 151, 131);
        let rot = split_blocks(&pic, pw, 4, 200, 20, 320, 200);
        assert!(poly > 150, "polygon edge blocks at 4x: {poly}");
        assert!(rot > 500, "rotation edge blocks at 4x: {rot}");
        // The native sprite buffer, nearest-upscaled: the polygon's own
        // edges stay whole dots (only the rotated plane behind splits).
        let mut v = make();
        frame(&mut v, &SpriteFb::none());
        let src = SpriteSrc::Native {
            fb: native_fb,
            width: 512,
            bits8: false,
            rotate: false,
        };
        assert!(r.submit(FrameJob::from_vdp2(&mut v, src)));
        let (pic, pw, _) = r.finish().unwrap();
        let inside = split_blocks(&pic, pw, 4, 40, 50, 100, 90);
        assert_eq!(inside, 0, "inside the polygon nothing splits");
    }

    /// A game drawing below 60 frames a second shows one buffer for several
    /// frames; only the frame that changed buffers brings a VDP1 job. The
    /// frames after it must keep the k x layer, not drop to the native one.
    #[test]
    fn repeated_frames_keep_the_vdp1_layer() {
        let Some(mut r) = open() else { return };
        let mut v1 = crate::saturn::vdp1::Vdp1::new();
        v1.set_gpu_jobs(true);
        let cmd: [u16; 15] = [
            4,
            0,
            0x00C0,
            0x8000 | c15(31, 0, 31),
            0,
            0,
            30,
            10,
            90,
            25,
            70,
            80,
            12,
            60,
            0,
        ];
        for (i, x) in cmd.iter().enumerate() {
            v1.write16(i as u32 * 2, *x);
        }
        v1.write16(0x20, 0x8000);
        v1.write16(0x100004, 2);
        v1.vblank_out();
        while !v1.run(10_000) {}
        v1.vblank_in();
        v1.vblank_out();
        // The frame change latches one line after V-blank-out.
        v1.run(crate::saturn::vdp1::LATCH_DELAY);
        let job = v1.take_sprite_job().expect("a VDP1 job");
        let fb = job.native.clone();
        let mut v = base();
        w(&mut v, reg::SPCTL, 0x20);
        w(&mut v, reg::PRISA, 7);
        frame(&mut v, &SpriteFb::none());
        r.set_scale(4);
        assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::Prims(job))));
        let (first, ..) = r.finish().unwrap();
        // Next frame: no job, the same buffer on screen.
        let src = SpriteSrc::Native {
            fb: fb.clone(),
            width: 512,
            bits8: false,
            rotate: false,
        };
        assert!(r.submit(FrameJob::from_vdp2(&mut v, src)));
        let (second, ..) = r.finish().unwrap();
        assert!(
            first[..] == second[..],
            "the repeated frame lost the 4x sprite layer"
        );
        // A held page must be rasterized again if the resolution changed.
        r.set_scale(2);
        let src = SpriteSrc::Native {
            fb: fb.clone(),
            width: 512,
            bits8: false,
            rotate: false,
        };
        assert!(r.submit(FrameJob::from_vdp2(&mut v, src)));
        let (small, ..) = r.finish().unwrap();
        assert_eq!(small.len() * 4, first.len());
        r.set_scale(4);
        // A buffer the CPU changed is shown as it is.
        let mut changed = fb;
        changed[2 * (40 * 512 + 40)] ^= 0x7F;
        let src = SpriteSrc::Native {
            fb: changed,
            width: 512,
            bits8: false,
            rotate: false,
        };
        assert!(r.submit(FrameJob::from_vdp2(&mut v, src)));
        let (third, ..) = r.finish().unwrap();
        assert!(first[..] != third[..]);
        let s = r.sprite_stats();
        assert_eq!((s.prims, s.reused, s.native), (2, 1, 1));
    }

    /// Colour RAM rewritten between lines (a raster palette effect): each
    /// line keeps the colours it was drawn with on the GPU too.
    #[test]
    fn colour_ram_changed_mid_frame() {
        let Some(mut r) = open() else { return };
        let mut v = cell_scene();
        for i in 0..4096u32 {
            wv16(&mut v, 0x2000 + i * 2, 0x2001);
        }
        let spr = SpriteFb::none();
        for y in 0..224 {
            if y == 100 || y == 150 {
                for k in 0..16u32 {
                    cram(
                        &mut v,
                        32 + k,
                        c15((k as u16 + y as u16 / 50) & 31, y as u16 / 10, 3),
                    );
                }
            }
            v.draw_line(y, &spr);
        }
        v.end_frame();
        let soft = v.framebuffer().0.to_vec();
        assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::None)));
        let (pic, ..) = r.finish().unwrap();
        assert!(soft[50 * 320] != soft[120 * 320] && soft[120 * 320] != soft[160 * 320]);
        assert!(
            pic[..] == soft[..],
            "mid-frame colour RAM changes lost on the GPU"
        );
        // The next frame starts over with the colours of its own lines.
        for y in 0..224 {
            v.draw_line(y, &spr);
        }
        v.end_frame();
        let soft = v.framebuffer().0.to_vec();
        assert!(r.submit(FrameJob::from_vdp2(&mut v, SpriteSrc::None)));
        let (pic, ..) = r.finish().unwrap();
        assert!(pic[..] == soft[..]);
    }

    #[test]
    fn software_off_only_snapshots() {
        let mut v = cell_scene();
        lines(&mut v, 4, &SpriteFb::none());
        let before = v.framebuffer().0.to_vec();
        w(&mut v, reg::PRINA, 0);
        v.set_software(false);
        lines(&mut v, 4, &SpriteFb::none());
        assert_eq!(v.framebuffer().0, &before[..]);
        assert_eq!(v.frame_snaps()[0].nbg[0].attr.prio, 0);
        assert_eq!(v.frame_snaps().len(), 224);
    }

    #[test]
    #[ignore]
    fn gpu_busy_scene_speed() {
        let Some(mut r) = open() else { return };
        let (mut v, fb) = busy_scene();
        let spr = SpriteFb {
            fb: &fb,
            width: 512,
            bits8: false,
            rotate: false,
        };
        frame(&mut v, &spr);
        v.set_software(false);
        for k in [1u32, 4] {
            r.set_scale(k);
            let n = 100;
            let mut host = 0f64;
            let t = std::time::Instant::now();
            for _ in 0..n {
                let t0 = std::time::Instant::now();
                frame(&mut v, &spr);
                let job = FrameJob::from_vdp2(
                    &mut v,
                    SpriteSrc::Native {
                        fb: fb.clone(),
                        width: 512,
                        bits8: false,
                        rotate: false,
                    },
                );
                assert!(r.submit(job));
                host += t0.elapsed().as_secs_f64();
                r.finish().unwrap();
            }
            let all = t.elapsed().as_secs_f64() * 1000.0 / n as f64;
            eprintln!(
                "gpu k={k}: {all:.3} ms per frame round trip, {:.3} ms on the emulation thread ({})",
                host * 1000.0 / n as f64,
                r.name()
            );
        }
    }
}
