//! The PowerVR2 renderer on the host GPU (wgpu), at 1x-4x internal
//! resolution.
//!
//! The work is the software renderer's (`soft.rs`), staged the same way,
//! but per output pixel in a compute shader (`gpu.wgsl`): the CPU turns
//! the display lists into triangle records (vertices, attributes, the
//! polygon's ISP / TSP / texture words, mip level), bins the opaque /
//! punch-through and translucent triangles per 32 x 32 tile in
//! submission order, decodes the textures (the shared `tex` cache) into
//! one texel buffer, and the shader walks each pixel's tile lists:
//! visibility, modifier volumes, shading by the owner, per-pixel sorted
//! (or pre-sorted) translucency, blending, fog. Every polygon state is
//! data, so the module's two entry points are the whole pipeline set:
//! built once per process (`warm_up`), never during a game.
//!
//! The picture comes back at the internal resolution (shown when the
//! video output scans the buffer the render wrote) and box-filtered to
//! the native size, which is stored in VRAM like a software render.
//!
//! Cost model (what keeps 4x close to 1x): every buffer lives across
//! renders and only grows; decoded textures sit in one texel pool on the
//! GPU and are uploaded only when the cache decodes them again (VRAM
//! write stamps, `tex::TexCache`); opaque / translucent triangles and
//! modifier volumes are binned per 32 x 32 tile, so a pixel walks only
//! what can touch it. `submit` returns at once; `finish` waits for the
//! picture (the caller does that as late as the emulated machine
//! allows).

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

use super::soft::{self, Setup};
use super::ta::{Kind, Lists, OPAQUE, OPAQUE_MOD, PUNCH, TRANS, TRANS_MOD};
use super::tex::{TexCache, TexKey, Texture};
use super::{Pvr, Vram};

const TW: usize = 48;
const NONE: u32 = u32::MAX;
const PARAM_WORDS: usize = 20 + 128;

fn block_on<F: std::future::Future>(f: F) -> F::Output {
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    let mut f = std::pin::pin!(f);
    loop {
        if let std::task::Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
        std::thread::yield_now();
    }
}

/// Device, queue and the two kernels (one per process).
pub struct Core {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pub name: String,
    error: Arc<Mutex<Option<String>>>,
    bgl: wgpu::BindGroupLayout,
    render: wgpu::ComputePipeline,
    down: wgpu::ComputePipeline,
    pub pipeline_time: std::time::Duration,
}

static CORE: OnceLock<Result<Arc<Core>, String>> = OnceLock::new();
static CACHE_DIR: Mutex<Option<std::path::PathBuf>> = Mutex::new(None);

/// Keep the driver's compiled kernels in `dir` between runs (a
/// `wgpu::PipelineCache` where the backend has one). Call before
/// `warm_up`.
pub fn set_gpu_cache_dir(dir: Option<std::path::PathBuf>) {
    *CACHE_DIR.lock().unwrap_or_else(|p| p.into_inner()) = dir;
}

/// Open the GPU and build the kernels now (a background thread at
/// start-up is the place); returns the adapter name.
pub fn warm_up() -> Result<String, String> {
    WARMING.store(true, std::sync::atomic::Ordering::Release);
    let r = core().map(|c| c.name.clone());
    WARMING.store(false, std::sync::atomic::Ordering::Release);
    r
}

/// A `warm_up` is opening the device right now: opening the renderer
/// would wait for it (`Dreamcast` draws in software meanwhile when it
/// presents lazily).
static WARMING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub fn warming() -> bool {
    CORE.get().is_none() && WARMING.load(std::sync::atomic::Ordering::Acquire)
}

fn core() -> Result<Arc<Core>, String> {
    CORE.get_or_init(|| Core::new().map(Arc::new)).clone()
}

/// The software renderer is forced by `AES_DC_RENDERER=software`.
pub fn forced_software() -> bool {
    std::env::var("AES_DC_RENDERER").is_ok_and(|v| v.eq_ignore_ascii_case("software"))
}

impl Core {
    fn new() -> Result<Core, String> {
        let shared = crate::present::host();
        let adapter = if let Some((a, ..)) = shared {
            a.clone()
        } else {
            let inst =
                wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
            let adapter = block_on(inst.request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..Default::default()
            }))
            .map_err(|e| format!("no GPU adapter: {e}"))?;
            adapter
        };
        let info = adapter.get_info();
        if info.device_type == wgpu::DeviceType::Cpu
            && std::env::var_os("AES_DC_GPU_ALLOW_CPU").is_none()
        {
            return Err(format!("only a software adapter ({})", info.name));
        }
        let limits = shared.map_or_else(|| adapter.limits(), |(_, d, _)| d.limits());
        let mut want = wgpu::Limits::default();
        want.max_storage_buffer_binding_size = limits.max_storage_buffer_binding_size.min(1 << 30);
        want.max_buffer_size = limits.max_buffer_size.min(1 << 30);
        want.max_storage_buffers_per_shader_stage = limits
            .max_storage_buffers_per_shader_stage
            .max(8)
            .min(limits.max_storage_buffers_per_shader_stage);
        if want.max_storage_buffers_per_shader_stage < 8 {
            return Err("the GPU binds fewer than 8 storage buffers".into());
        }
        let cache_dir = CACHE_DIR.lock().unwrap_or_else(|p| p.into_inner()).clone().filter(|_| shared.is_none());
        let feats =
            if cache_dir.is_some() && adapter.features().contains(wgpu::Features::PIPELINE_CACHE) {
                wgpu::Features::PIPELINE_CACHE
            } else {
                wgpu::Features::empty()
            };
        let (device, queue) = if let Some((_, d, q)) = shared {
            (d.clone(), q.clone())
        } else {
            block_on(adapter.request_device(&wgpu::DeviceDescriptor {
                label: Some("dc pvr"),
                required_features: feats,
                required_limits: want,
                ..Default::default()
            }))
            .map_err(|e| format!("GPU device: {e}"))?
        };
        let error: Arc<Mutex<Option<String>>> = Arc::default();
        let e2 = error.clone();
        if shared.is_none() {
            device.on_uncaptured_error(Arc::new(move |e: wgpu::Error| {
                let mut g = e2.lock().unwrap_or_else(|p| p.into_inner());
                if g.is_none() {
                    *g = Some(
                        e.to_string()
                            + &format!(" ({e:?})")
                                .chars()
                                .rev()
                                .take(600)
                                .collect::<Vec<_>>()
                                .into_iter()
                                .rev()
                                .collect::<String>(),
                    );
                }
            }));
        }
        let t0 = std::time::Instant::now();
        let cache_path = cache_dir
            .as_ref()
            .map(|d| d.join(format!("pvr-{:?}-{}.bin", info.backend, info.device)));
        let cache = if feats.contains(wgpu::Features::PIPELINE_CACHE) {
            let data = cache_path.as_ref().and_then(|p| std::fs::read(p).ok());
            // SAFETY: the data was written by `get_data` of a cache for the
            // same adapter; with `fallback` a stale file is ignored.
            Some(unsafe {
                device.create_pipeline_cache(&wgpu::PipelineCacheDescriptor {
                    label: Some("dc pvr"),
                    data: data.as_deref(),
                    fallback: true,
                })
            })
        } else {
            None
        };
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("dc pvr"),
            source: wgpu::ShaderSource::Wgsl(include_str!("gpu.wgsl").into()),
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
            label: Some("dc pvr"),
            entries: &[
                entry(0, true),
                entry(1, true),
                entry(2, true),
                entry(3, true),
                entry(4, true),
                entry(5, true),
                entry(6, false),
                entry(7, false),
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("dc pvr"),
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
                cache: cache.as_ref(),
            })
        };
        let render = make("render");
        let down = make("downsample");
        let _ = device.poll(wgpu::PollType::wait_indefinitely());
        if let (Some(c), Some(p)) = (&cache, &cache_path)
            && let Some(data) = c.get_data()
        {
            if let Some(d) = p.parent() {
                let _ = std::fs::create_dir_all(d);
            }
            let _ = std::fs::write(p, data);
        }
        if let Some(e) = error.lock().unwrap_or_else(|p| p.into_inner()).clone() {
            return Err(format!("GPU kernels: {e}"));
        }
        Ok(Core {
            device,
            queue,
            name: format!("{} ({:?})", info.name, info.backend),
            error,
            bgl,
            render,
            down,
            pipeline_time: t0.elapsed(),
        })
    }

    fn failed(&self) -> Option<String> {
        self.error.lock().unwrap_or_else(|p| p.into_inner()).clone()
    }
}

/// A storage buffer that lives across renders and only grows.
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

/// One machine's GPU renderer.
pub struct Gpu {
    core: Arc<Core>,
    scale: u32,
    cache: TexCache,
    /// Host time of the last `finish` spent waiting for the GPU.
    pub wait_ns: u64,
    /// Textures uploaded to the pool so far.
    pub uploads: u64,
    /// The render's buffers (None while the build thread has them).
    stage: Option<Stage>,
    /// The build thread: renders to it, their buffers back.
    jobs: std::sync::mpsc::Sender<Job>,
    done: std::sync::mpsc::Receiver<Stage>,
    /// Texel pool: textures by key -> (cache version, first texel).
    pool: Option<Slot>,
    pool_used: u64,
    pool_map: HashMap<TexKey, (u64, u32)>,
    pool_gen: u64,
    /// The render in flight: (w, h, k).
    pending: Option<(usize, usize, u32)>,
    /// Read-back buffers of the render in flight mapped so far (2 = its
    /// pictures can be taken without waiting).
    mapped: Arc<std::sync::atomic::AtomicU32>,
    /// Picture buffers handed back for reuse.
    spare: Vec<Vec<u32>>,
}

/// A finished render.
pub struct Output {
    pub(crate) direct: Option<crate::present::Frame>,
    /// Native-size picture (ARGB).
    pub native: Vec<u32>,
    pub w: usize,
    pub h: usize,
    /// The internal-resolution picture (0x00RRGGBB), `w * k` x `h * k`.
    pub hi: Vec<u32>,
    pub k: u32,
}

const STORAGE: wgpu::BufferUsages = wgpu::BufferUsages::STORAGE.union(wgpu::BufferUsages::COPY_DST);

fn sb(s: &Option<Slot>) -> &wgpu::Buffer {
    &s.as_ref().expect("buffer").buf
}

fn bytes(v: &[u32]) -> &[u8] {
    // SAFETY: u32 slices are plain bytes.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}

/// Bounding box of a triangle in tiles, or None when off screen.
fn tile_box(t: &soft::Tri, w: usize, h: usize) -> Option<(usize, usize, usize, usize)> {
    let xs = [t.v[0].x, t.v[1].x, t.v[2].x];
    let ys = [t.v[0].y, t.v[1].y, t.v[2].y];
    let x0 = (xs.iter().cloned().fold(f32::MAX, f32::min) - 1.0).max(0.0);
    let y0 = (ys.iter().cloned().fold(f32::MAX, f32::min) - 1.0).max(0.0);
    let x1 = (xs.iter().cloned().fold(f32::MIN, f32::max) + 1.0).min(w as f32 - 1.0);
    let y1 = (ys.iter().cloned().fold(f32::MIN, f32::max) + 1.0).min(h as f32 - 1.0);
    if !(x0 <= x1 && y0 <= y1) {
        return None;
    }
    Some((
        x0 as usize / 32,
        y0 as usize / 32,
        x1 as usize / 32,
        y1 as usize / 32,
    ))
}

/// Per-tile lists built by counting first: `items` are (tile box, value)
/// in submission order; returns (offset, count) per tile into `out`.
fn bin(
    items: &[((usize, usize, usize, usize), u32)],
    tiles_x: usize,
    ntiles: usize,
    out: &mut Vec<u32>,
) -> Vec<(u32, u32)> {
    let mut count = vec![0u32; ntiles];
    for &((x0, y0, x1, y1), _) in items {
        for ty in y0..=y1 {
            for c in &mut count[ty * tiles_x + x0..=ty * tiles_x + x1] {
                *c += 1;
            }
        }
    }
    let base = out.len() as u32;
    let mut ranges = Vec::with_capacity(ntiles);
    let mut at = base;
    for &c in &count {
        ranges.push((at, c));
        at += c;
    }
    out.resize(at as usize, 0);
    let mut fill: Vec<u32> = ranges.iter().map(|r| r.0).collect();
    for &((x0, y0, x1, y1), v) in items {
        for ty in y0..=y1 {
            for tx in x0..=x1 {
                let f = &mut fill[ty * tiles_x + tx];
                out[*f as usize] = v;
                *f += 1;
            }
        }
    }
    ranges
}

/// The buffers of one render; they live across renders and only grow.
#[derive(Default)]
struct Stage {
    pool: crate::present::Pool,
    direct: Option<crate::present::Frame>,
    params: Option<Slot>,
    tris: Option<Slot>,
    tiles: Option<Slot>,
    index: Option<Slot>,
    descs: Option<Slot>,
    hi: Option<Slot>,
    native: Option<Slot>,
    rb_hi: Option<Slot>,
    rb_native: Option<Slot>,
}

/// One render for the build thread: everything it needs is in here, so
/// the picture does not depend on what the machine does meanwhile.
struct Job {
    stage: Stage,
    core: Arc<Core>,
    lists: Lists,
    s: Setup,
    k: u32,
    /// Per list and polygon: the texture index of each parameter set.
    poly_tex: [Vec<[u32; 2]>; 5],
    /// (width, height, mip levels) per texture index.
    tex_dims: Vec<(u32, u32, usize)>,
    /// The parameter block, but for what the tile lists decide.
    params: Vec<u32>,
    descs: Vec<u32>,
    pool: wgpu::Buffer,
    mapped: Arc<std::sync::atomic::AtomicU32>,
}

/// Triangle records, tile lists, uploads and the dispatch of one render
/// (the build thread); hands the buffers back.
fn build(job: Job) -> Stage {
    let Job {
        stage: mut st,
        core,
        lists,
        s,
        k,
        poly_tex,
        tex_dims,
        mut params,
        mut descs,
        pool,
        mapped,
    } = job;
    let (w, h) = (s.w, s.h);
    let mut next = 0u32;
    let mut solid = soft::triangles(&lists.lists[OPAQUE], OPAQUE, s.cull_val, &mut next);
    solid.extend(soft::triangles(
        &lists.lists[PUNCH],
        PUNCH,
        s.cull_val,
        &mut next,
    ));
    let trans = soft::triangles(&lists.lists[TRANS], TRANS, s.cull_val, &mut next);
    let omod = soft::triangles(&lists.lists[OPAQUE_MOD], OPAQUE_MOD, 0.0, &mut next);
    let tmod = soft::triangles(&lists.lists[TRANS_MOD], TRANS_MOD, 0.0, &mut next);

    let total = solid.len() + trans.len() + omod.len() + tmod.len();
    let mut recs: Vec<u32> = Vec::with_capacity(total.max(1) * TW);
    for t in solid
        .iter()
        .chain(trans.iter())
        .chain(omod.iter())
        .chain(tmod.iter())
    {
        let p = &lists.lists[t.list].polys[t.poly];
        let v = &t.v;
        let mut r = [0u32; TW];
        for (i, x) in v.iter().enumerate() {
            r[i * 3] = x.x.to_bits();
            r[i * 3 + 1] = x.y.to_bits();
            r[i * 3 + 2] = x.z.to_bits();
            r[9 + i * 2] = x.u.to_bits();
            r[10 + i * 2] = x.v.to_bits();
            r[15 + i * 2] = x.u1.to_bits();
            r[16 + i * 2] = x.v1.to_bits();
            r[21 + i] = x.base;
            r[24 + i] = x.offset;
            r[27 + i] = x.base1;
            r[30 + i] = x.offset1;
        }
        r[33] = p.isp;
        r[34] = p.tsp[0];
        r[35] = p.tsp[1];
        r[38] = p.pcw;
        r[39] = p.clip[1] as u32
            | (p.clip[2] as u32) << 8
            | (p.clip[3] as u32) << 16
            | (p.clip[4] as u32) << 24;
        r[40] = if p.kind == Kind::Volume {
            0
        } else {
            p.clip[0] as u32
        } | (p.two_volume as u32) << 8
            | ((t.list == PUNCH) as u32) << 9;
        for set in 0..2 {
            let idx = poly_tex[t.list][t.poly][set];
            r[36 + set] = idx;
            if idx != NONE {
                let (tw, th, levels) = tex_dims[idx as usize];
                r[41 + set] = soft::lod(v, tw, th, levels, p.tsp[set], set == 1) as u32;
            }
        }
        recs.extend_from_slice(&r);
    }
    let ns = solid.len() as u32;
    let nt = trans.len() as u32;
    let nom = omod.len() as u32;

    // Per-tile lists, submission order kept.
    let tiles_x = w.div_ceil(32);
    let tiles_y = h.div_ceil(32);
    let ntiles = tiles_x * tiles_y;
    let all = (0, 0, tiles_x - 1, tiles_y - 1);
    let mut idx: Vec<u32> = Vec::new();
    let boxed = |tris: &[soft::Tri], first: u32| -> Vec<((usize, usize, usize, usize), u32)> {
        tris.iter()
            .enumerate()
            .filter_map(|(i, t)| tile_box(t, w, h).map(|b| (b, first + i as u32)))
            .collect()
    };
    let r_s = bin(&boxed(&solid, 0), tiles_x, ntiles, &mut idx);
    let r_t = bin(&boxed(&trans, ns), tiles_x, ntiles, &mut idx);
    // Modifier volumes: the triangles up to and including the one
    // that closes a volume (ISP instruction 1 = inside, 2 = outside)
    // form one entry (first record, count, instruction), binned by
    // the union of their boxes; an exclusion volume touches every
    // tile (pixels outside it are affected too). Triangles after the
    // last closing one change nothing and are dropped.
    let mut vol_tab: Vec<u32> = Vec::new();
    let mut volumes = |tris: &[soft::Tri], first: u32| {
        let mut items = Vec::new();
        let mut start = 0usize;
        let mut bb: Option<(usize, usize, usize, usize)> = None;
        for (i, t) in tris.iter().enumerate() {
            if let Some(b) = tile_box(t, w, h) {
                bb = Some(match bb {
                    None => b,
                    Some(o) => (o.0.min(b.0), o.1.min(b.1), o.2.max(b.2), o.3.max(b.3)),
                });
            }
            let instr = lists.lists[t.list].polys[t.poly].isp >> 29;
            if instr == 1 || instr == 2 {
                let id = (vol_tab.len() / 4) as u32;
                vol_tab.extend_from_slice(&[
                    first + start as u32,
                    (i + 1 - start) as u32,
                    instr,
                    0,
                ]);
                let b = if instr == 2 { Some(all) } else { bb };
                if let Some(b) = b {
                    items.push((b, id));
                }
                start = i + 1;
                bb = None;
            }
        }
        items
    };
    let om_items = volumes(&omod, ns + nt);
    let tm_items = volumes(&tmod, ns + nt + nom);
    let r_om = bin(&om_items, tiles_x, ntiles, &mut idx);
    let r_tm = bin(&tm_items, tiles_x, ntiles, &mut idx);
    let vt_off = idx.len() as u32;
    idx.extend_from_slice(&vol_tab);
    let mut hdr: Vec<u32> = Vec::with_capacity(ntiles * 8);
    for i in 0..ntiles {
        hdr.extend_from_slice(&[
            r_s[i].0, r_s[i].1, r_t[i].0, r_t[i].1, r_om[i].0, r_om[i].1, r_tm[i].0,
            r_tm[i].1,
        ]);
    }

    params[3] = tiles_x as u32;
    params[13] = vt_off;
    params[14] = (!tm_items.is_empty()) as u32;
    for v in [&mut recs, &mut hdr, &mut idx, &mut descs] {
        if v.len() < 4 {
            v.resize(4, 0);
        }
    }

    let dev = &core.device;
    let q = &core.queue;
    let put = |slot: &mut Option<Slot>, data: &[u32], label: &str| {
        let b = ensure(dev, slot, data.len() as u64 * 4, STORAGE, label);
        q.write_buffer(b, 0, bytes(data));
    };
    put(&mut st.params, &params, "params");
    put(&mut st.tris, &recs, "tris");
    put(&mut st.tiles, &hdr, "tiles");
    put(&mut st.index, &idx, "index");
    put(&mut st.descs, &descs, "descs");
    let hi_bytes = ((w * k as usize) * (h * k as usize) * 4) as u64;
    let nat_bytes = (w * h * 4) as u64;
    let src = wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC;
    let rb = wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST;
    ensure(dev, &mut st.hi, hi_bytes, src, "hi");
    ensure(dev, &mut st.native, nat_bytes, src, "native");
    ensure(dev, &mut st.rb_native, nat_bytes, rb, "native rb");
    let bind = dev.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("dc pvr"),
        layout: &core.bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: sb(&st.params).as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: sb(&st.tris).as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: sb(&st.tiles).as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: sb(&st.index).as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: sb(&st.descs).as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: pool.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: sb(&st.hi).as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 7,
                resource: sb(&st.native).as_entire_binding(),
            },
        ],
    });
    let mut enc = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("dc pvr"),
    });
    {
        let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("render"),
            timestamp_writes: None,
        });
        pass.set_pipeline(&core.render);
        pass.set_bind_group(0, &bind, &[]);
        pass.dispatch_workgroups(
            ((w * k as usize).div_ceil(8)) as u32,
            ((h * k as usize).div_ceil(8)) as u32,
            1,
        );
        pass.set_pipeline(&core.down);
        pass.dispatch_workgroups(w.div_ceil(8) as u32, h.div_ceil(8) as u32, 1);
    }
    st.direct = st.pool.copy(&mut enc, sb(&st.hi), 0, hi_bytes);
    if st.direct.is_none() {
        ensure(dev, &mut st.rb_hi, hi_bytes, rb, "hi rb");
        enc.copy_buffer_to_buffer(sb(&st.hi), 0, sb(&st.rb_hi), 0, hi_bytes);
    }
    enc.copy_buffer_to_buffer(sb(&st.native), 0, sb(&st.rb_native), 0, nat_bytes);
    q.submit([enc.finish()]);
    if st.direct.is_some() {
        mapped.fetch_add(1, std::sync::atomic::Ordering::Release);
    } else {
        let hi_slice = sb(&st.rb_hi).slice(..hi_bytes);
        let done = mapped.clone();
        hi_slice.map_async(wgpu::MapMode::Read, move |_| {
            done.fetch_add(1, std::sync::atomic::Ordering::Release);
        });
    }
    let done = mapped.clone();
    sb(&st.rb_native)
        .slice(..nat_bytes)
        .map_async(wgpu::MapMode::Read, move |_| {
            done.fetch_add(1, std::sync::atomic::Ordering::Release);
        });
    st
}

impl Gpu {
    /// The GPU renderer, or why there is none.
    pub fn open() -> Result<Gpu, String> {
        if forced_software() {
            return Err("software renderer forced (AES_DC_RENDERER=software)".into());
        }
        let core = core()?;
        let (jobs, job_rx) = std::sync::mpsc::channel::<Job>();
        let (done_tx, done) = std::sync::mpsc::channel::<Stage>();
        std::thread::Builder::new()
            .name("dc-pvr-build".into())
            .spawn(move || {
                while let Ok(job) = job_rx.recv() {
                    if done_tx.send(build(job)).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| format!("render build thread: {e}"))?;
        Ok(Gpu {
            core,
            scale: 1,
            cache: TexCache::default(),
            wait_ns: 0,
            uploads: 0,
            stage: Some(Stage::default()),
            jobs,
            done,
            pool: None,
            pool_used: 0,
            pool_map: HashMap::new(),
            pool_gen: 0,
            pending: None,
            mapped: Arc::default(),
            spare: Vec::new(),
        })
    }

    pub fn name(&self) -> &str {
        &self.core.name
    }

    pub fn set_scale(&mut self, k: u32) {
        self.scale = k.clamp(1, 4);
    }

    pub fn scale(&self) -> u32 {
        self.scale
    }

    /// Hand a picture buffer back for reuse.
    pub fn recycle(&mut self, v: Vec<u32>) {
        if self.spare.len() < 4 {
            self.spare.push(v);
        }
    }

    /// Draw a list set and wait for it; `None` when the device failed
    /// (the caller falls back to the software renderer).
    pub fn render(&mut self, pvr: &Pvr, vram: &Vram, lists: &Lists, s: &Setup) -> Option<Output> {
        if !self.submit(pvr, vram, lists.clone(), s) {
            return None;
        }
        self.finish()
    }

    /// True while a submitted render has not been collected.
    pub fn busy(&self) -> bool {
        self.pending.is_some()
    }

    /// Whether `finish` would return without waiting for the GPU (the
    /// render in flight is drawn and its pictures are mapped).
    pub fn ready(&mut self) -> bool {
        if self.pending.is_none() || !self.take_stage(false) {
            return false;
        }
        let _ = self.core.device.poll(wgpu::PollType::Poll);
        self.mapped.load(std::sync::atomic::Ordering::Acquire) >= 2
    }

    /// Place the frame's textures in the texel pool (uploading new or
    /// changed ones); returns the descriptor words (first texel, w, h,
    /// levels) per texture.
    fn place_textures(&mut self, used: &[(TexKey, Arc<Texture>, u64)]) -> Vec<u32> {
        let dev = &self.core.device;
        if self.cache.generation != self.pool_gen {
            self.pool_gen = self.cache.generation;
            self.pool_map.clear();
            self.pool_used = 0;
        }
        let size = |t: &Texture| t.levels.iter().map(|l| l.len() as u64).sum::<u64>();
        let frame_total: u64 = used.iter().map(|u| size(&u.1)).sum();
        let missing: u64 = used
            .iter()
            .filter(|u| self.pool_map.get(&u.0).is_none_or(|e| e.0 != u.2))
            .map(|u| size(&u.1))
            .sum();
        let cap = self.pool.as_ref().map_or(0, |p| p.cap / 4);
        if self.pool.is_none() || self.pool_used + missing > cap {
            // Start the pool over; grow it when one frame needs more.
            self.pool_map.clear();
            self.pool_used = 0;
            let need = (frame_total * 2).max(4 << 20);
            if need > cap {
                let max = self.core.device.limits().max_storage_buffer_binding_size / 4;
                let words = need.min(max).max(frame_total);
                self.pool = None;
                ensure(dev, &mut self.pool, words * 4, STORAGE, "texels");
            }
        }
        let pool = &self.pool.as_ref().expect("pool").buf;
        let mut descs = Vec::with_capacity(used.len() * 4);
        for (key, tex, ver) in used {
            let at = match self.pool_map.get(key) {
                Some(&(v, at)) if v == *ver => at,
                _ => {
                    let at = self.pool_used as u32;
                    let mut off = self.pool_used * 4;
                    for l in &tex.levels {
                        self.core.queue.write_buffer(pool, off, bytes(l));
                        off += l.len() as u64 * 4;
                    }
                    self.pool_used += size(tex);
                    self.uploads += 1;
                    self.pool_map.insert(*key, (*ver, at));
                    at
                }
            };
            descs.extend_from_slice(&[at, tex.w, tex.h, tex.levels.len() as u32]);
        }
        descs
    }

    /// Start drawing a list set on the GPU; false when the device failed.
    /// This thread only looks the textures up (they are decoded from VRAM
    /// as it is now) and takes the registers; turning the lists into
    /// triangle records and tile lists, the uploads and the dispatch run
    /// on the build thread while the machine goes on.
    pub fn submit(&mut self, pvr: &Pvr, vram: &Vram, lists: Lists, s: &Setup) -> bool {
        if self.pending.is_some() {
            let _ = self.finish();
        }
        if !self.take_stage(true) {
            return false;
        }
        let (w, h, k) = (s.w, s.h, self.scale);
        self.cache.begin(vram);
        // Textures, collected once per key; per polygon the index of
        // each parameter set's texture.
        let mut used: Vec<(TexKey, Arc<Texture>, u64)> = Vec::new();
        let mut tex_index: HashMap<TexKey, u32> = HashMap::new();
        let mut poly_tex: [Vec<[u32; 2]>; 5] = Default::default();
        for (li, l) in lists.lists.iter().enumerate() {
            poly_tex[li].reserve(l.polys.len());
            for p in &l.polys {
                let mut idx = [NONE; 2];
                for (set, slot) in idx.iter_mut().enumerate() {
                    if p.kind == Kind::Volume
                        || p.isp & (1 << 25) == 0
                        || (set == 1 && !p.two_volume)
                    {
                        continue;
                    }
                    let key = TexKey::new(pvr, p.tex[set], p.tsp[set]);
                    *slot = match tex_index.get(&key) {
                        Some(&i) => i,
                        None => {
                            let (tex, ver) = self.cache.get_versioned(key, vram, pvr);
                            let i = used.len() as u32;
                            used.push((key, tex, ver));
                            tex_index.insert(key, i);
                            i
                        }
                    };
                }
                poly_tex[li].push(idx);
            }
        }
        let tex_dims: Vec<(u32, u32, usize)> = used
            .iter()
            .map(|u| (u.1.w, u.1.h, u.1.levels.len()))
            .collect();
        let (bg, bg_z) = soft::background(pvr, vram);
        let mut params = vec![0u32; PARAM_WORDS];
        params[0] = w as u32;
        params[1] = h as u32;
        params[2] = k;
        params[4] = (if s.half_offset { 0.5f32 } else { 0.0 }).to_bits();
        params[5] = s.pt_ref;
        params[6] = s.shad_scale;
        params[7] = s.fog_density.to_bits();
        params[8] = s.fog_ram;
        params[9] = s.fog_vert;
        params[10] = s.presort as u32;
        params[11] = bg;
        params[12] = bg_z.to_bits();
        // The shader's run-time zero (`unfused` in gpu.wgsl).
        params[15] = 0;
        for i in 0..128 {
            params[20 + i] = pvr.get(super::regs::FOG_TABLE + i as u32 * 4);
        }
        let descs = self.place_textures(&used);
        self.mapped = Arc::default();
        let job = Job {
            stage: self.stage.take().expect("stage"),
            core: self.core.clone(),
            lists,
            s: *s,
            k,
            poly_tex,
            tex_dims,
            params,
            descs,
            pool: self.pool.as_ref().expect("pool").buf.clone(),
            mapped: self.mapped.clone(),
        };
        if self.jobs.send(job).is_err() {
            return false;
        }
        self.pending = Some((w, h, k));
        self.core.failed().is_none()
    }

    /// Have the render's buffers back from the build thread (`wait`:
    /// until it is done with them); false = not yet, or the thread is
    /// gone.
    fn take_stage(&mut self, wait: bool) -> bool {
        if self.stage.is_none() {
            self.stage = if wait {
                self.done.recv().ok()
            } else {
                self.done.try_recv().ok()
            };
        }
        self.stage.is_some()
    }

    /// Wait for the submitted render and read it back; `None` when the
    /// device failed or nothing was submitted.
    pub fn finish(&mut self) -> Option<Output> {
        let mut output = self.finish_picture()?;
        if let Some(frame) = output.direct.take() {
            output.hi = frame.pixels().to_vec();
        }
        Some(output)
    }

    pub(crate) fn finish_picture(&mut self) -> Option<Output> {
        let (w, h, k) = self.pending.take()?;
        let t = std::time::Instant::now();
        if !self.take_stage(true) {
            return None;
        }
        let core = self.core.clone();
        if self.mapped.load(std::sync::atomic::Ordering::Acquire) < 2 {
            let _ = core.device.poll(wgpu::PollType::wait_indefinitely());
        }
        if core.failed().is_some() {
            return None;
        }
        let hi_words = (w * k as usize) * (h * k as usize);
        let read = |slot: &Option<Slot>, n: usize, spare: &mut Vec<Vec<u32>>| -> Vec<u32> {
            let buf = &slot.as_ref().unwrap().buf;
            let mut out = spare.pop().unwrap_or_default();
            out.clear();
            out.reserve(n);
            {
                let slice = buf.slice(..(n * 4) as u64);
                if let Ok(v) = slice.get_mapped_range() {
                    // SAFETY: the mapped range holds n little-endian u32s
                    // and `out` has room for n of them.
                    unsafe {
                        std::ptr::copy_nonoverlapping(
                            v.as_ptr(),
                            out.as_mut_ptr() as *mut u8,
                            n * 4,
                        );
                        out.set_len(n);
                    }
                } else {
                    out.resize(n, 0);
                }
            }
            buf.unmap();
            out
        };
        let st = self.stage.as_mut().expect("stage");
        let direct = st.direct.take();
        let hi = if direct.is_some() {
            Vec::new()
        } else {
            read(&st.rb_hi, hi_words, &mut self.spare)
        };
        let native = read(&st.rb_native, w * h, &mut self.spare);
        self.wait_ns = t.elapsed().as_nanos() as u64;
        Some(Output {
            direct,
            native,
            w,
            h,
            hi,
            k,
        })
    }

    /// The device error that disabled the renderer, if any.
    pub fn error(&self) -> Option<String> {
        self.core.failed()
    }
}
