//! The VDP1 on the host GPU (wgpu): rebuilds the frame buffer the VDP2
//! shows at k x resolution (k = 1..=4) from a `SpriteJob` (the buffer as
//! its draw found it, the draw's primitives, VRAM).
//!
//! The rules are the software rasterizer's (`saturn::vdp1::raster`),
//! line for line; only the coordinates are scaled on the CPU:
//! * quadrangles and polylines: each corner x k, plus k - 1 on the axes
//!   where the corner lies past the quad's centroid (ties: B / C get it
//!   in x, C / D in y), so a native pixel's block is covered exactly — an
//!   8-pixel sprite becomes 8k pixels, not 8k - k + 1;
//! * lines: both ends x k + (k - 1) / 2 (pixel centres);
//! * clipping rectangles: [k x0, k x1 + k - 1]; mesh and double
//!   interlace test the native pixel (x / k, y / k), so they keep their
//!   native pattern.
//! Texture rows / columns come from the same `lerp` / floor formulas over
//! the longer lines, so texels stretch evenly; end codes, high-speed
//! shrink, anti-aliasing pixels, pre-clipping and its reversed walk,
//! Gouraud and the colour calculations are evaluated per k-pixel as the
//! software does per pixel. At k = 1 every coordinate is unchanged and
//! the output equals the native buffer word for word (tested).
//!
//! How the order is kept exact (`vdp1.wgsl`): one invocation per line
//! of a primitive; a plot's key = primitive << 15 | line names it (a line
//! plots a pixel once) and grows in drawing order. Plots that ignore the
//! pixel under them (replace, half-luminance, Gouraud) take the pixel by
//! the largest key (`mark`), the winner stores its value and every
//! plot that blends with the pixel under it (shadow, half-transparency,
//! Gouraud + half-transparency, MSB ON) and comes after the winner is
//! pushed on the pixel's list (`emit`); `resolve` starts from the winner
//! (or the buffer as the draw found it), sorts the list by key and
//! applies it. That is exactly the sequence of writes the software makes
//! at that pixel, for any depth of stacking. Only a full node pool
//! (`NODE_CAP` blending plots after the winners, 48 MiB) makes a pixel
//! take the native word instead — counted in `counters()` word 1 (0 in
//! every test scene).
//!
//! Output: one u32 per k-pixel, `width * k` x `height * k`, holding the
//! frame-buffer word (16-bit modes) or byte (8-bit modes) exactly as the
//! native buffer would hold it at that spot (double interlace: the
//! field's rows, k per native row), so the VDP2's sprite decoding is
//! unchanged.
//!
//! The pipeline set is fixed (three entry points of one module, one bind
//! group layout): every primitive state is data, nothing compiles during
//! a game.

// NEEDS from gpu/mod.rs (its "VDP1 hook" comment matches):
// - `pub mod vdp1;` (this file; the shader is `vdp1.wgsl` next to it).
// - `Core::new` builds `vdp1::Vdp1Gpu::pipelines(&device, cache.as_ref())`
//   next to the VDP2 kernels and keeps the `Vdp1Pipelines` (cheap to
//   clone) in `Core`; the renderer makes its `Vdp1Gpu` once with
//   `Vdp1Gpu::with_pipelines(&core.vdp1)` (it keeps buffers across
//   frames) and per frame calls
//   `encode(&core.device, &core.queue, &job, k, &mut enc)` before the
//   VDP2 dispatch, binding the returned buffer as the sprite source.
// - Device limits: 6 storage buffers + 1 uniform buffer per compute stage;
//   largest binding 48 MiB (the node pool; the per-pixel state is 48 MiB
//   at k = 4 in the 8-bit modes, 24 MiB in 16-bit modes).
// - `vdp1.set_gpu_jobs(true)` on the machine's VDP1 while the GPU path
//   is on, then `take_sprite_job()` after every frame change; when
//   `Vdp1::display_serial()` moves past `job.serial` the picture is out
//   of date (the shown buffer was erased) and the native buffer is shown.

use std::sync::Arc;

use crate::saturn::vdp1::{Prim, Shape, SpriteJob};

/// Words per primitive record (see `vdp1.wgsl`).
pub const PRIM_WORDS: usize = 32;
/// The largest internal resolution.
pub const MAX_SCALE: u32 = 4;

const WG: u32 = 64;
/// Blending plots kept per frame (12 bytes each: 48 MiB). Past it a pixel
/// takes the native buffer's word.
pub const NODE_CAP: u32 = 4 << 20;
const STORAGE: wgpu::BufferUsages = wgpu::BufferUsages::STORAGE.union(wgpu::BufferUsages::COPY_DST);

struct Inner {
    bgl: wgpu::BindGroupLayout,
    mark: wgpu::ComputePipeline,
    emit: wgpu::ComputePipeline,
    resolve: wgpu::ComputePipeline,
}

/// The VDP1's compute pipelines (built once per process).
#[derive(Clone)]
pub struct Vdp1Pipelines(Arc<Inner>);

/// A storage buffer that lives across frames and only grows.
struct Slot {
    buf: wgpu::Buffer,
    cap: u64,
}

fn ensure<'a>(
    dev: &wgpu::Device,
    slot: &'a mut Option<Slot>,
    need: u64,
    usage: wgpu::BufferUsages,
    label: &str,
) -> &'a wgpu::Buffer {
    let need = need.max(16).next_multiple_of(4);
    if slot.as_ref().is_none_or(|s| s.cap < need) {
        let cap = need.next_power_of_two().max(need);
        *slot = Some(Slot {
            buf: dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: cap,
                usage,
                mapped_at_creation: false,
            }),
            cap,
        });
    }
    &slot.as_ref().unwrap().buf
}

fn sb(s: &Option<Slot>) -> &wgpu::Buffer {
    &s.as_ref().expect("buffer").buf
}

fn bytes(v: &[u32]) -> &[u8] {
    // SAFETY: u32 slices are plain bytes.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}

/// The VDP1 renderer of one machine: buffers kept across frames.
pub struct Vdp1Gpu {
    pipes: Vdp1Pipelines,
    params: Option<Slot>,
    prims: Option<Slot>,
    vram: Option<Slot>,
    fbs: Option<Slot>,
    pix: Option<Slot>,
    nodes: Option<Slot>,
    out: Option<Slot>,
    words: Vec<u32>,
    /// Lines (invocations) of the last job.
    pub last_lines: u32,
    /// Output size of the last job (k-pixels).
    pub last_size: (u32, u32),
}

/// Corners at k x (see the module doc).
pub fn scale_corners(p: &Prim, k: i32) -> [[i32; 2]; 4] {
    let mut v = p.v;
    if p.shape == Shape::Line {
        for q in v.iter_mut().take(2) {
            *q = [q[0] * k + (k - 1) / 2, q[1] * k + (k - 1) / 2];
        }
        return v;
    }
    let sum = [
        v.iter().map(|q| q[0]).sum::<i32>(),
        v.iter().map(|q| q[1]).sum::<i32>(),
    ];
    for (i, q) in v.iter_mut().enumerate() {
        for ax in 0..2 {
            let c = 4 * q[ax];
            let far =
                c > sum[ax] || (c == sum[ax] && if ax == 0 { i == 1 || i == 2 } else { i >= 2 });
            q[ax] = q[ax] * k + if far { k - 1 } else { 0 };
        }
    }
    v
}

fn steps(a: [i32; 2], b: [i32; 2]) -> i32 {
    (b[0] - a[0]).abs().max((b[1] - a[1]).abs())
}

/// Lines (shader invocations) of a primitive with corners `v`.
fn line_count(p: &Prim, v: &[[i32; 2]; 4]) -> u32 {
    match p.shape {
        Shape::Line => 1,
        Shape::Polyline => 4,
        Shape::Sprite if p.tex_w == 0 || p.tex_h == 0 => 0,
        _ => (steps(v[0], v[3]).max(steps(v[1], v[2])) + 1).min(1 << 15) as u32,
    }
}

impl Vdp1Gpu {
    /// Build the pipeline set (once per process, from `warm_up`).
    pub fn pipelines(device: &wgpu::Device, cache: Option<&wgpu::PipelineCache>) -> Vdp1Pipelines {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("saturn vdp1"),
            source: wgpu::ShaderSource::Wgsl(include_str!("vdp1.wgsl").into()),
        });
        let entry = |b: u32, ty: wgpu::BufferBindingType| wgpu::BindGroupLayoutEntry {
            binding: b,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let ro = wgpu::BufferBindingType::Storage { read_only: true };
        let rw = wgpu::BufferBindingType::Storage { read_only: false };
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("saturn vdp1"),
            entries: &[
                entry(0, wgpu::BufferBindingType::Uniform),
                entry(1, ro),
                entry(2, ro),
                entry(3, ro),
                entry(4, rw),
                entry(5, rw),
                entry(6, rw),
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("saturn vdp1"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let make = |e: &str| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(e),
                layout: Some(&layout),
                module: &module,
                entry_point: Some(e),
                compilation_options: Default::default(),
                cache,
            })
        };
        Vdp1Pipelines(Arc::new(Inner {
            mark: make("mark"),
            emit: make("emit"),
            resolve: make("resolve"),
            bgl,
        }))
    }

    /// A renderer with its own pipelines (tools / tests; the machine uses
    /// `with_pipelines` and the set `warm_up` built).
    pub fn new(device: &wgpu::Device) -> Vdp1Gpu {
        Self::with_pipelines(&Self::pipelines(device, None))
    }

    pub fn with_pipelines(p: &Vdp1Pipelines) -> Vdp1Gpu {
        Vdp1Gpu {
            pipes: p.clone(),
            params: None,
            prims: None,
            vram: None,
            fbs: None,
            pix: None,
            nodes: None,
            out: None,
            words: Vec::new(),
            last_lines: 0,
            last_size: (0, 0),
        }
    }

    pub(super) fn previous_output(&self) -> &wgpu::Buffer {
        sb(&self.out)
    }

    /// Records the job at `k` (clamped to 1..=4) into `enc`; returns the
    /// output buffer (valid once `enc` is submitted): `width * k` x
    /// `height * k` u32, row-major.
    pub fn encode(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        job: &SpriteJob,
        k: u32,
        enc: &mut wgpu::CommandEncoder,
    ) -> &wgpu::Buffer {
        let k = k.clamp(1, MAX_SCALE);
        let ki = k as i32;
        // Primitive records.
        self.words.clear();
        let mut lines = 0u32;
        for p in job.prims.iter().take(1 << 14) {
            let v = scale_corners(p, ki);
            let n = line_count(p, &v);
            let shape = match p.shape {
                Shape::Sprite => 0,
                Shape::Polygon => 1,
                Shape::Polyline => 2,
                Shape::Line => 3,
            };
            let mut w = [0u32; PRIM_WORDS];
            w[0] = shape | (p.flip_h as u32) << 4 | (p.flip_v as u32) << 5;
            w[1] = p.pmod as u32;
            w[2] = p.color as u32;
            w[3] = p.tex_addr;
            w[4] = p.tex_w;
            w[5] = p.tex_h;
            for (i, q) in v.iter().enumerate() {
                w[6 + 2 * i] = q[0] as u32;
                w[7 + 2 * i] = q[1] as u32;
            }
            w[14] = p.gouraud[0] as u32 | (p.gouraud[1] as u32) << 16;
            w[15] = p.gouraud[2] as u32 | (p.gouraud[3] as u32) << 16;
            for i in 0..8 {
                w[16 + i] = p.clut[2 * i] as u32 | (p.clut[2 * i + 1] as u32) << 16;
            }
            w[24] = (p.sys_clip[0] * ki + ki - 1) as u32;
            w[25] = (p.sys_clip[1] * ki + ki - 1) as u32;
            w[26] = (p.user_clip[0] * ki) as u32;
            w[27] = (p.user_clip[1] * ki) as u32;
            w[28] = (p.user_clip[2] * ki + ki - 1) as u32;
            w[29] = (p.user_clip[3] * ki + ki - 1) as u32;
            w[30] = lines;
            w[31] = n;
            lines += n;
            self.words.extend_from_slice(&w);
        }
        let nprims = (self.words.len() / PRIM_WORDS) as u32;
        let (ow, oh) = (job.width * k, job.height * k);
        let pixels = ow as u64 * oh as u64;
        let line_groups = lines.div_ceil(WG).max(1);
        let lgx = line_groups.min(65535);
        let pix_groups = (pixels as u32).div_ceil(WG);
        let pgx = pix_groups.min(65535);
        let node_cap = NODE_CAP;
        let flags = job.bits8 as u32
            | (job.die as u32) << 1
            | (job.dil as u32) << 2
            | (job.eos as u32) << 3
            | (job.smooth_rgb as u32) << 4;
        let params = [
            k,
            job.width,
            job.height,
            flags,
            nprims,
            lines,
            node_cap,
            lgx * WG,
            pgx * WG,
            0,
            0,
            0,
        ];
        self.last_lines = lines;
        self.last_size = (ow, oh);

        let uniform = wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST;
        queue.write_buffer(
            ensure(device, &mut self.params, 48, uniform, "vdp1 params"),
            0,
            bytes(&params),
        );
        if !self.words.is_empty() {
            queue.write_buffer(
                ensure(
                    device,
                    &mut self.prims,
                    self.words.len() as u64 * 4,
                    STORAGE,
                    "vdp1 prims",
                ),
                0,
                bytes(&self.words),
            );
        } else {
            ensure(device, &mut self.prims, 16, STORAGE, "vdp1 prims");
        }
        let mut vram = job.vram.clone();
        vram.resize(0x80000, 0);
        queue.write_buffer(
            ensure(device, &mut self.vram, 0x80000, STORAGE, "vdp1 vram"),
            0,
            &vram,
        );
        let fbs = ensure(device, &mut self.fbs, 0x80000, STORAGE, "vdp1 fbs");
        let mut base = job.base.clone();
        base.resize(0x40000, 0);
        let mut native = job.native.clone();
        native.resize(0x40000, 0);
        queue.write_buffer(fbs, 0, &base);
        queue.write_buffer(fbs, 0x40000, &native);
        let pix_bytes = pixels * 12;
        let node_bytes = 16 + node_cap as u64 * 12;
        ensure(device, &mut self.pix, pix_bytes, STORAGE, "vdp1 pix");
        ensure(
            device,
            &mut self.nodes,
            node_bytes,
            STORAGE | wgpu::BufferUsages::COPY_SRC,
            "vdp1 nodes",
        );
        ensure(
            device,
            &mut self.out,
            pixels * 4,
            STORAGE | wgpu::BufferUsages::COPY_SRC,
            "vdp1 out",
        );
        enc.clear_buffer(sb(&self.pix), 0, Some(pix_bytes));
        enc.clear_buffer(sb(&self.nodes), 0, Some(16));

        let p = &self.pipes.0;
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("saturn vdp1"),
            layout: &p.bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: sb(&self.params).as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: sb(&self.prims).as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: sb(&self.vram).as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: sb(&self.fbs).as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: sb(&self.pix).as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: sb(&self.nodes).as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: sb(&self.out).as_entire_binding(),
                },
            ],
        });
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("saturn vdp1"),
                timestamp_writes: None,
            });
            pass.set_bind_group(0, &bind, &[]);
            if lines > 0 {
                for pl in [&p.mark, &p.emit] {
                    pass.set_pipeline(pl);
                    pass.dispatch_workgroups(lgx, line_groups.div_ceil(lgx), 1);
                }
            }
            pass.set_pipeline(&p.resolve);
            pass.dispatch_workgroups(pgx, pix_groups.div_ceil(pgx), 1);
        }
        sb(&self.out)
    }

    /// The counters of the last job: u32 0 = blending plots kept, u32 1 =
    /// pixels that fell back to the native buffer.
    pub fn counters(&self) -> Option<&wgpu::Buffer> {
        self.nodes.as_ref().map(|s| &s.buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::saturn::vdp1::Vdp1;

    /// The process's shared Saturn device (`gpu::core`): tests must not
    /// open devices of their own (concurrent device creation / teardown
    /// crashes the process).
    fn device() -> Option<(wgpu::Device, wgpu::Queue)> {
        let c = crate::saturn::gpu::core().ok()?;
        Some((c.device.clone(), c.queue.clone()))
    }

    fn read(
        dev: &wgpu::Device,
        q: &wgpu::Queue,
        src: &wgpu::Buffer,
        words: usize,
        enc: wgpu::CommandEncoder,
    ) -> Vec<u32> {
        let rb = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rb"),
            size: (words * 4) as u64,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut enc = enc;
        enc.copy_buffer_to_buffer(src, 0, &rb, 0, (words * 4) as u64);
        q.submit([enc.finish()]);
        rb.slice(..).map_async(wgpu::MapMode::Read, |_| {});
        let _ = dev.poll(wgpu::PollType::wait_indefinitely());
        let v = rb.slice(..).get_mapped_range().expect("mapped");
        v.chunks(4)
            .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect()
    }

    /// Run a job at k; returns the output and the fallback count.
    fn run(
        dev: &wgpu::Device,
        q: &wgpu::Queue,
        g: &mut Vdp1Gpu,
        job: &SpriteJob,
        k: u32,
    ) -> (Vec<u32>, u32) {
        let mut enc = dev.create_command_encoder(&Default::default());
        let out = g.encode(dev, q, job, k, &mut enc).clone();
        let (w, h) = g.last_size;
        let pix = read(dev, q, &out, (w * h) as usize, enc);
        let enc = dev.create_command_encoder(&Default::default());
        let c = read(dev, q, g.counters().unwrap(), 4, enc);
        (pix, c[1])
    }

    fn native_words(job: &SpriteJob) -> Vec<u32> {
        let (w, h) = (job.width as usize, job.height as usize);
        (0..w * h)
            .map(|i| {
                if job.bits8 {
                    job.native[i] as u32
                } else {
                    let (x, y) = (i % w, i / w);
                    let o = (y * 512 + x) * 2;
                    u16::from_be_bytes([job.native[o], job.native[o + 1]]) as u32
                }
            })
            .collect()
    }

    const REG: u32 = 0x100000;

    /// V-blank-out plus the line to the field latch.
    fn vbout(v: &mut Vdp1) {
        v.vblank_out();
        v.run(crate::saturn::vdp1::LATCH_DELAY);
    }

    struct Rng(u32);
    impl Rng {
        fn next(&mut self) -> u32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 17;
            self.0 ^= self.0 << 5;
            self.0
        }
        fn below(&mut self, n: u32) -> u32 {
            self.next() % n
        }
        fn coord(&mut self, lo: i32, hi: i32) -> u16 {
            (lo + self.below((hi - lo) as u32) as i32) as u16
        }
    }

    /// A random command list (every command kind and drawing mode) drawn
    /// in one-cycle mode; returns the job of the displayed buffer.
    fn random_job(seed: u32, tvmr: u16, fbcr: u16, count: u32) -> SpriteJob {
        let mut r = Rng(seed | 1);
        let mut v = Vdp1::new();
        v.set_gpu_jobs(true);
        // Textures, lookup tables and Gouraud tables: random bytes with
        // plenty of transparent / end codes.
        for a in (0x40000u32..0x80000).step_by(2) {
            let x = r.next();
            let w = match x % 8 {
                0 => 0,
                1 => 0xFFFF,
                2 => 0x7FFF,
                3 => 0xF0F0,
                _ => (x >> 8) as u16,
            };
            v.write16(a, w);
        }
        let bits8 = tvmr & 1 != 0;
        let mut a = 0u32;
        for _ in 0..count {
            let kind = r.below(16);
            let mut w = [0u16; 15];
            let (lo, hi) = (-60, if bits8 { 700 } else { 400 });
            for i in 0..4 {
                w[6 + 2 * i] = r.coord(lo, hi);
                w[7 + 2 * i] = r.coord(lo, 280);
            }
            let mut pmod = r.next() as u16 & 0x9FFF;
            if bits8 {
                pmod &= !0x8007;
            }
            match kind {
                0 => {
                    w[0] = 9;
                    w[10] = r.coord(100, 700);
                    w[11] = r.coord(60, 300);
                }
                1 => {
                    w[0] = 8;
                    w[6] = r.coord(0, 300);
                    w[7] = r.coord(0, 200);
                    w[10] = w[6] + r.coord(0, 200);
                    w[11] = w[7] + r.coord(0, 100);
                }
                2 => {
                    w[0] = 0xA;
                    w[6] = r.coord(-30, 60);
                    w[7] = r.coord(-30, 60);
                }
                _ => {
                    let comm = [0u16, 1, 2, 2, 2, 4, 4, 5, 6, 1, 0, 2, 4][(kind - 3) as usize];
                    w[0] = comm | (r.below(4) as u16) << 4;
                    if comm == 1 && r.below(2) == 0 {
                        let zp = [5u16, 6, 7, 9, 10, 11, 13, 14, 15][r.below(9) as usize];
                        w[0] |= zp << 8;
                        w[8] = r.coord(0, 120);
                        w[9] = r.coord(0, 90);
                    }
                    if comm < 4 {
                        // Small and big sprites; any colour mode.
                        let mode = r.below(6) as u16;
                        pmod = (pmod & !0x38) | mode << 3;
                        if bits8 && mode == 5 {
                            pmod &= !0x38;
                        }
                        w[3] = 0x7800 + r.below(0x400) as u16; // bank or lookup table (0x3C000.. lands in tables below)
                        if mode == 1 {
                            w[3] = (0x70000 / 8 + r.below(0x800) * 4) as u16;
                        }
                        w[4] = (0x40000 / 8 + r.below(0x6000)) as u16;
                        let (bw, bh) = (r.below(3) == 0, r.below(3) == 0);
                        let sx = 1 + r.below(if bw { 62 } else { 6 }) as u16;
                        let sy = 1 + r.below(if bh { 254 } else { 24 }) as u16;
                        w[5] = sx << 8 | sy;
                    } else {
                        pmod = (pmod & !0x38) | 0xC0;
                        w[3] = r.next() as u16;
                    }
                    w[14] = (0x78000 / 8 + r.below(0x1000)) as u16;
                }
            }
            w[2] = pmod;
            for (i, x) in w.iter().enumerate() {
                v.write16(a + i as u32 * 2, *x);
            }
            a += 0x20;
        }
        v.write16(a, 0x8000);
        v.write16(REG, tvmr);
        v.write16(REG + 6, r.next() as u16);
        v.write16(REG + 8, 0);
        v.write16(REG + 0x0A, 40 << 9 | 230);
        v.write16(REG + 2, fbcr);
        v.write16(REG + 4, 2);
        // Prefill both buffers so the base matters.
        for o in (0x80000u32..0xC0000).step_by(2) {
            v.write16(o, r.next() as u16);
        }
        vbout(&mut v);
        for o in (0x80000u32..0xC0000).step_by(2) {
            v.write16(o, r.next() as u16);
        }
        // That change started a draw: redo it on a buffer the CPU left
        // alone after the start.
        v.vblank_in();
        vbout(&mut v);
        let mut n = 0;
        while !v.run(100_000) {
            n += 1;
            assert!(n < 10_000);
        }
        v.vblank_in();
        vbout(&mut v);
        let job = v.take_sprite_job().expect("a job for the shown buffer");
        let d = v.display();
        assert!(job.native[..] == d.fb[..]);
        job
    }

    #[test]
    fn gpu_at_1x_equals_the_software_buffer() {
        let Some((dev, q)) = device() else {
            eprintln!("no GPU adapter: skipped");
            return;
        };
        let mut g = Vdp1Gpu::new(&dev);
        let cases: &[(u32, u16, u16, u32)] = &[
            (1, 0, 0, 200),
            (2, 0, 0, 400),
            (3, 0, 0x10, 300), // EOS
            (4, 1, 0, 200),    // 8 bits/pixel, 1024 wide
            (5, 3, 0, 200),    // rotation 8: 512 x 512
            (6, 0, 0x0C, 200), // double interlace, odd lines
            (7, 0, 0x08, 200), // double interlace, even lines
            (8, 0, 0, 60),
            (9, 0, 0, 800),
            (10, 0, 0x0C, 600),
        ];
        for &(seed, tvmr, fbcr, count) in cases {
            let job = random_job(seed, tvmr, fbcr, count);
            let want = native_words(&job);
            let drawn = job
                .base
                .iter()
                .zip(&job.native)
                .filter(|(a, b)| a != b)
                .count();
            assert!(
                drawn > 5000,
                "seed {seed}: the draw changed only {drawn} bytes"
            );
            let (got, fallback) = run(&dev, &q, &mut g, &job, 1);
            assert_eq!(
                fallback, 0,
                "seed {seed}: pixels fell back to the native buffer"
            );
            let bad: Vec<usize> = (0..want.len()).filter(|&i| got[i] != want[i]).collect();
            assert!(
                bad.is_empty(),
                "seed {seed}: {} pixels differ, first at {:?}: gpu {:04X} sw {:04X}",
                bad.len(),
                bad.first()
                    .map(|&i| (i % job.width as usize, i / job.width as usize)),
                got[bad[0]],
                want[bad[0]]
            );
        }
    }

    #[test]
    fn gpu_upscales_blocks_and_keeps_the_frame_buffer_words() {
        let Some((dev, q)) = device() else {
            eprintln!("no GPU adapter: skipped");
            return;
        };
        let mut v = Vdp1::new();
        v.set_gpu_jobs(true);
        // Normal 8 x 2 RGB sprite at (10, 20) and a half-transparent
        // polygon over it.
        for i in 0..16u16 {
            v.write16(0x1000 + i as u32 * 2, 0x8000 | i);
        }
        let cmds: [[u16; 15]; 2] = [
            [
                0,
                0,
                0x28 | 0xC0,
                0,
                0x200,
                0x102,
                10,
                20,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            ],
            [4, 0, 0xC3, 0xFC00, 0, 0, 12, 20, 13, 20, 13, 21, 12, 21, 0],
        ];
        for (c, w) in cmds.iter().enumerate() {
            for (i, x) in w.iter().enumerate() {
                v.write16((c * 0x20 + i * 2) as u32, *x);
            }
        }
        v.write16(0x40, 0x8000);
        v.write16(REG + 2, 0);
        v.write16(REG + 4, 2);
        vbout(&mut v);
        while !v.run(10_000) {}
        v.vblank_in();
        vbout(&mut v);
        let job = v.take_sprite_job().unwrap();
        let mut g = Vdp1Gpu::new(&dev);
        for k in 2..=4u32 {
            let (out, fallback) = run(&dev, &q, &mut g, &job, k);
            assert_eq!(fallback, 0);
            let ow = 512 * k as usize;
            let nat = native_words(&job);
            for y in 18..24usize {
                for x in 8..20usize {
                    for sy in 0..k as usize {
                        for sx in 0..k as usize {
                            let o = out[(y * k as usize + sy) * ow + x * k as usize + sx];
                            assert_eq!(o, nat[y * 512 + x], "k {k} ({x},{y}) sub ({sx},{sy})");
                        }
                    }
                }
            }
        }
        // A magnified RGB edge gains intermediate samples only on
        // request. The input picture and emulated buffer stay unchanged.
        let mut job = job;
        job.vram[0x1000..0x1004].copy_from_slice(&[0x80, 0, 0x80, 31]);
        job.smooth_rgb = true;
        let (out, _) = run(&dev, &q, &mut g, &job, 4);
        let at = 80 * 2048 + 40;
        assert!(out[at..at + 8].iter().any(|&v| (0x8001..0x801f).contains(&v)));
    }

    /// At k = 4 the polygons are rasterized at 4x: a diagonal edge runs
    /// through the 4 x 4 blocks of the native pixels (blocks that hold
    /// both the polygon and the background), which a 1x picture
    /// replicated 4 times can never show.
    #[test]
    fn gpu_rasterizes_diagonal_edges_at_k() {
        let Some((dev, q)) = device() else {
            eprintln!("no GPU adapter: skipped");
            return;
        };
        let mut v = Vdp1::new();
        v.set_gpu_jobs(true);
        // A rotated square (diamond) and a skewed quad, solid colours.
        let cmds: [[u16; 15]; 2] = [
            [
                4, 0, 0xC0, 0x83E0, 0, 0, 60, 10, 110, 60, 60, 110, 10, 60, 0,
            ],
            [
                4, 0, 0xC0, 0xFC00, 0, 0, 150, 20, 230, 40, 200, 120, 130, 90, 0,
            ],
        ];
        for (c, w) in cmds.iter().enumerate() {
            for (i, x) in w.iter().enumerate() {
                v.write16((c * 0x20 + i * 2) as u32, *x);
            }
        }
        v.write16(0x40, 0x8000);
        v.write16(REG + 6, 0);
        v.write16(REG + 8, 0);
        v.write16(REG + 0x0A, 64 << 9 | 255);
        v.write16(REG + 2, 0);
        v.write16(REG + 4, 2);
        vbout(&mut v);
        vbout(&mut v);
        while !v.run(10_000) {}
        v.vblank_in();
        vbout(&mut v);
        let job = v.take_sprite_job().expect("job");
        let mut g = Vdp1Gpu::new(&dev);
        let k = 4usize;
        let (out, fallback) = run(&dev, &q, &mut g, &job, k as u32);
        assert_eq!(fallback, 0);
        let ow = 512 * k;
        let (mut mixed, mut edge_native) = (0, 0);
        let nat = native_words(&job);
        for y in 0..140usize {
            for x in 0..260usize {
                let b: Vec<u32> = (0..k * k)
                    .map(|i| out[(y * k + i / k) * ow + x * k + i % k])
                    .collect();
                if b.iter().any(|&c| c != b[0]) {
                    mixed += 1;
                }
                // Native pixels on an edge: drawn, with a background
                // neighbour.
                let at = |x: usize, y: usize| nat[y * 512 + x];
                if at(x, y) != 0
                    && x > 0
                    && y > 0
                    && [at(x - 1, y), at(x + 1, y), at(x, y - 1), at(x, y + 1)].contains(&0)
                {
                    edge_native += 1;
                }
            }
        }
        eprintln!("k = 4: {mixed} mixed 4x4 blocks, {edge_native} native edge pixels");
        assert!(edge_native > 200, "{edge_native}");
        assert!(
            mixed * 2 > edge_native,
            "only {mixed} of ~{edge_native} edge blocks hold a 4x edge"
        );
        // Inside a polygon every block is solid.
        let solid = (0..16).all(|i| out[(60 * k + i / 4) * ow + 60 * k + i % 4] == 0x83E0);
        assert!(solid);
    }

    #[test]
    fn jobs_only_for_exact_buffers() {
        let mut v = Vdp1::new();
        v.set_gpu_jobs(true);
        v.write16(0, 0x8000);
        v.write16(REG + 2, 0);
        v.write16(REG + 4, 2);
        vbout(&mut v);
        v.run(1000);
        vbout(&mut v);
        assert!(v.take_sprite_job().is_some());
        assert!(
            v.take_sprite_job().is_some(),
            "again while the buffer is shown"
        );
        // The CPU writes into the buffer after the draw started.
        v.run(1000);
        v.write16(0x80000, 1);
        vbout(&mut v);
        assert!(v.take_sprite_job().is_none());
        // Two draws on one buffer.
        v.write16(REG + 4, 1);
        v.run(1000);
        v.write16(REG + 4, 2);
        vbout(&mut v);
        assert!(v.take_sprite_job().is_none());
        // Texels rewritten after a sprite read them.
        for o in (0..0x20).step_by(2) {
            v.write16(o, 0);
        }
        v.write16(4, 0x28 | 0xC0);
        v.write16(8, 0x1000 / 8);
        v.write16(10, 0x101);
        v.write16(0x20, 0x8000);
        vbout(&mut v);
        v.run(40);
        assert!(v.drawing());
        v.write16(0x1000, 0x8001);
        v.run(1000);
        vbout(&mut v);
        assert!(v.take_sprite_job().is_none());
        // Off: nothing is kept.
        v.set_gpu_jobs(false);
        vbout(&mut v);
        assert!(v.take_sprite_job().is_none());
    }

    /// `cargo test --release -- --ignored --nocapture heavy_frame_timing`
    #[test]
    #[ignore]
    fn heavy_frame_timing() {
        let Some((dev, q)) = device() else {
            eprintln!("no GPU adapter: skipped");
            return;
        };
        let mut v = Vdp1::new();
        v.set_gpu_jobs(true);
        for i in 0..32 * 32u32 {
            v.write16(0x40000 + i * 2, 0x8000 | (i as u16 & 0x7FFF));
        }
        let mut r = Rng(12345);
        let mut a = 0u32;
        let put = |v: &mut Vdp1, a: u32, w: [u16; 15]| {
            for (i, x) in w.iter().enumerate() {
                v.write16(a + i as u32 * 2, *x)
            }
        };
        put(
            &mut v,
            a,
            [4, 0, 0xC0, 0x8421, 0, 0, 0, 0, 351, 0, 351, 223, 0, 223, 0],
        );
        a += 32;
        for _ in 0..300 {
            let (cx, cy) = (r.below(352) as f64, r.below(224) as f64);
            let ang = r.below(360) as f64 * 0.01745;
            let p = |dx: f64, dy: f64| -> (u16, u16) {
                let (c, s) = (ang.cos(), ang.sin());
                (
                    (cx + dx * c - dy * s) as i32 as u16,
                    (cy + dx * s + dy * c) as i32 as u16,
                )
            };
            let (pa, pb, pc, pd) = (p(-16., -16.), p(16., -16.), p(16., 16.), p(-16., 16.));
            put(
                &mut v,
                a,
                [
                    2,
                    0,
                    5 << 3 | 0xC0,
                    0,
                    0x8000,
                    4 << 8 | 32,
                    pa.0,
                    pa.1,
                    pb.0,
                    pb.1,
                    pc.0,
                    pc.1,
                    pd.0,
                    pd.1,
                    0,
                ],
            );
            a += 32;
        }
        for _ in 0..100 {
            let (x, y) = (r.below(320) as u16, r.below(200) as u16);
            put(
                &mut v,
                a,
                [
                    4,
                    0,
                    0xC0 | 3,
                    0xFC00,
                    0,
                    0,
                    x,
                    y,
                    x + 30,
                    y + 5,
                    x + 25,
                    y + 30,
                    x,
                    y + 20,
                    0,
                ],
            );
            a += 32;
        }
        v.write16(a, 0x8000);
        v.write16(REG + 2, 0);
        v.write16(REG + 4, 2);
        vbout(&mut v);
        let t = std::time::Instant::now();
        while !v.run(1_000_000) {}
        let sw = t.elapsed().as_secs_f64() * 1000.0;
        vbout(&mut v);
        let job = v.take_sprite_job().unwrap();
        let mut g = Vdp1Gpu::new(&dev);
        for k in [1u32, 2, 4] {
            let mut best = f64::MAX;
            for _ in 0..10 {
                let t = std::time::Instant::now();
                let mut enc = dev.create_command_encoder(&Default::default());
                g.encode(&dev, &q, &job, k, &mut enc);
                q.submit([enc.finish()]);
                let _ = dev.poll(wgpu::PollType::wait_indefinitely());
                best = best.min(t.elapsed().as_secs_f64() * 1000.0);
            }
            let (out, fallback) = run(&dev, &q, &mut g, &job, k);
            if k == 1 {
                assert!(out == native_words(&job));
            }
            println!(
                "k={k}: {:.3} ms (encode + upload + GPU), {} lines, {} fallback pixels",
                best, g.last_lines, fallback
            );
        }
        println!(
            "software (whole draw incl. command processing): {sw:.3} ms, {} prims",
            job.prims.len()
        );
    }
}
