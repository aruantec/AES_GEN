//! The Saturn picture on the host GPU (wgpu): one device per process
//! (`Core`, opened by `warm_up` or the first `Renderer::open`) with every
//! Saturn kernel built at once, and the frame-level `Renderer`.
//!
//! A frame is handed over as data (`FrameJob`): the VDP2 snapshot of every
//! picture row as it was drawn, VRAM / colour RAM at the end of the frame,
//! and the sprite source. `submit` returns at once (a build thread packs,
//! uploads and dispatches); `ready` polls; `finish` waits and reads the
//! picture back at k x the native size. Nothing compiles after `warm_up`.

pub mod vdp1;
pub mod vdp2;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use crate::saturn::vdp2::{LineSnap, Vdp2};

pub(crate) fn block_on<F: std::future::Future>(f: F) -> F::Output {
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    let mut f = std::pin::pin!(f);
    loop {
        if let std::task::Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
        std::thread::yield_now();
    }
}

/// Device, queue and every Saturn kernel (one per process).
pub struct Core {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub name: String,
    error: Arc<Mutex<Option<String>>>,
    pub(crate) vdp2: vdp2::Pipes,
    pub(crate) vdp1: vdp1::Vdp1Pipelines,
    pub pipeline_time: std::time::Duration,
}

static CORE: OnceLock<Result<Arc<Core>, String>> = OnceLock::new();
static CACHE_DIR: Mutex<Option<std::path::PathBuf>> = Mutex::new(None);
static WARMING: AtomicBool = AtomicBool::new(false);

/// Keep the driver's compiled kernels in `dir` between runs (a
/// `wgpu::PipelineCache` where the backend has one). Call before
/// `warm_up`.
pub fn set_gpu_cache_dir(dir: Option<std::path::PathBuf>) {
    *CACHE_DIR.lock().unwrap_or_else(|p| p.into_inner()) = dir;
}

/// Open the GPU and build every Saturn kernel now (a background thread at
/// start-up is the place); returns the adapter name.
pub fn warm_up() -> Result<String, String> {
    WARMING.store(true, Ordering::Release);
    let r = core().map(|c| c.name.clone());
    WARMING.store(false, Ordering::Release);
    r
}

/// A `warm_up` is opening the device right now.
pub fn warming() -> bool {
    CORE.get().is_none() && WARMING.load(Ordering::Acquire)
}

/// The software renderer is forced by `AES_SAT_RENDERER=software`.
pub fn forced_software() -> bool {
    std::env::var("AES_SAT_RENDERER").is_ok_and(|v| v.eq_ignore_ascii_case("software"))
}

/// The process's one GPU device and its kernels (opened on first use).
///
/// Every Saturn renderer and test uses this device: creating and
/// destroying several wgpu devices concurrently in one process crashed
/// (access violations) or hung in the driver, measured on the AMD Vulkan
/// driver â€” a second device per test was what made the test process die
/// intermittently.
pub fn core() -> Result<Arc<Core>, String> {
    CORE.get_or_init(|| Core::new().map(Arc::new)).clone()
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
            && std::env::var_os("AES_SAT_GPU_ALLOW_CPU").is_none()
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
        if want.max_storage_buffers_per_shader_stage < 7 {
            return Err("the GPU binds fewer than 7 storage buffers".into());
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
                label: Some("saturn"),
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
                    let mut msg = e.to_string();
                    let mut src = std::error::Error::source(&e);
                    while let Some(s) = src {
                        msg += &format!(": {s}");
                        src = s.source();
                    }
                    *g = Some(msg.chars().take(3000).collect());
                }
            }));
        }
        let t0 = std::time::Instant::now();
        let cache_path = cache_dir
            .as_ref()
            .map(|d| d.join(format!("saturn-{:?}-{}.bin", info.backend, info.device)));
        let cache = if feats.contains(wgpu::Features::PIPELINE_CACHE) {
            let data = cache_path.as_ref().and_then(|p| std::fs::read(p).ok());
            // SAFETY: the data was written by `get_data` of a cache for the
            // same adapter; with `fallback` a stale file is ignored.
            Some(unsafe {
                device.create_pipeline_cache(&wgpu::PipelineCacheDescriptor {
                    label: Some("saturn"),
                    data: data.as_deref(),
                    fallback: true,
                })
            })
        } else {
            None
        };
        let vdp2 = vdp2::pipelines(&device, cache.as_ref());
        let vdp1 = vdp1::Vdp1Gpu::pipelines(&device, cache.as_ref());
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
            vdp2,
            vdp1,
            pipeline_time: t0.elapsed(),
        })
    }

    pub fn failed(&self) -> Option<String> {
        self.error.lock().unwrap_or_else(|p| p.into_inner()).clone()
    }
}

/// A buffer that lives across frames and only grows.
pub struct Slot {
    pub buf: wgpu::Buffer,
    pub cap: u64,
}

pub fn ensure<'a>(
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

/// The sprite layer of a frame.
pub enum SpriteSrc {
    /// No sprites.
    None,
    /// The VDP1 frame buffer as displayed (decoded per sprite type exactly
    /// like the software renderer; sampled nearest at k > 1).
    Native {
        fb: Vec<u8>,
        width: usize,
        bits8: bool,
        rotate: bool,
    },
    /// The sprite layer drawn on the GPU at k x resolution from the VDP1's
    /// primitives (`Vdp1::take_sprite_job`).
    Prims(crate::saturn::vdp1::SpriteJob),
}

/// Everything one picture needs.
pub struct FrameJob {
    /// One snapshot per picture row, as drawn (`Vdp2::take_frame_snaps`).
    pub lines: Vec<LineSnap>,
    pub vram: Arc<[u8]>,
    pub cram: Arc<[u8]>,
    /// Colour RAM decoded for the frame's mode, every version its lines
    /// used (`Vdp2::frame_palettes`, 2048 words each).
    pub pal: Arc<[u32]>,
    pub width: u32,
    pub height: u32,
    pub sprite: SpriteSrc,
}

impl FrameJob {
    /// The frame `v` just finished (call after its last `draw_line`).
    pub fn from_vdp2(v: &mut Vdp2, sprite: SpriteSrc) -> FrameJob {
        let (w, h) = v.picture_size();
        FrameJob {
            lines: v.take_frame_snaps(),
            vram: Arc::from(&v.vram[..]),
            cram: Arc::from(&v.cram[..]),
            pal: Arc::from(v.frame_palettes()),
            width: w as u32,
            height: h as u32,
            sprite,
        }
    }
}

/// A frame on the build thread: the job, its buffers, the scale.
struct Work {
    reuse_layer: bool,
    job: FrameJob,
    /// The VDP1 job drawn for this frame's sprite layer (the frame's own or
    /// the one still on screen), instead of `job.sprite`.
    prims: Option<Arc<crate::saturn::vdp1::SpriteJob>>,
    bufs: Bufs,
    k: u32,
}

/// Where the sprite layers of the submitted frames came from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SpriteStats {
    /// Drawn from the frame's own VDP1 job (k x).
    pub prims: u64,
    /// Reused from the last VDP1 job: the buffer on screen had not
    /// changed since (k x).
    pub reused: u64,
    /// The native frame buffer, nearest-upscaled (no job matched it).
    pub native: u64,
}

/// The buffers of both renderers (they live across frames).
struct Bufs {
    vdp2: vdp2::Bufs,
    vdp1: vdp1::Vdp1Gpu,
}

/// A frame drawn: its buffers back, mapped when `mapped` is set.
struct Done {
    bufs: Bufs,
    bytes: u64,
}

/// The frame-level GPU renderer.
pub struct Renderer {
    core: Arc<Core>,
    scale: u32,
    jobs: std::sync::mpsc::Sender<(Work, Arc<AtomicBool>)>,
    done: std::sync::mpsc::Receiver<Done>,
    /// The buffers while no frame is in flight.
    bufs: Option<Bufs>,
    /// The frame in flight: (w, h, k), its buffers once the thread is done.
    pending: Option<(usize, usize, u32)>,
    back: Option<Done>,
    mapped: Arc<AtomicBool>,
    /// Host time the last `finish` waited.
    pub wait_ns: u64,
    /// Resolution of the resident VDP1 output for last_prims.
    layer_scale: u32,
    last_prims: Option<Arc<crate::saturn::vdp1::SpriteJob>>,
    stats: SpriteStats,
}

fn build(core: &Core, mut w: Work, mapped: Arc<AtomicBool>) -> Done {
    let j = &w.job;
    let mut enc = core
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("saturn"),
        });
    let Bufs { vdp2: b2, vdp1: g1 } = &mut w.bufs;
    let sprite = match (&w.prims, &j.sprite) {
        (Some(sj), _) => {
            // The VDP1 layer at k x first, bound as the VDP2's sprite source.
            // Only VDP2 needs to run again while the same sprite page is held.
            let buf = if w.reuse_layer {
                g1.previous_output()
            } else {
                g1.encode(&core.device, &core.queue, sj, w.k, &mut enc)
            };
            vdp2::SpriteIn::Gpu(buf, sj.width, sj.height, sj.bits8)
        }
        (None, sprite) => match sprite {
            SpriteSrc::None => vdp2::SpriteIn::None,
            SpriteSrc::Native {
                fb, width, bits8, ..
            } => vdp2::SpriteIn::Native(fb, *width, *bits8),
            SpriteSrc::Prims(_) => vdp2::SpriteIn::None,
        },
    };
    let bytes = vdp2::encode(
        core, b2, &j.lines, &j.vram, &j.cram, &j.pal, sprite, j.width, j.height, w.k, &mut enc,
    );
    core.queue.submit([enc.finish()]);
    if w.bufs.vdp2.direct.is_some() {
        mapped.store(true, Ordering::Release);
        return Done { bufs: w.bufs, bytes };
    }
    let rb = &w.bufs.vdp2.readback.as_ref().unwrap().buf;
    rb.slice(..bytes).map_async(wgpu::MapMode::Read, move |_| {
        mapped.store(true, Ordering::Release);
    });
    Done {
        bufs: w.bufs,
        bytes,
    }
}

impl Renderer {
    /// The GPU renderer, or why there is none.
    pub fn open() -> Result<Renderer, String> {
        if forced_software() {
            return Err("software renderer forced (AES_SAT_RENDERER=software)".into());
        }
        let core = core()?;
        let (jobs, job_rx) = std::sync::mpsc::channel::<(Work, Arc<AtomicBool>)>();
        let (done_tx, done) = std::sync::mpsc::channel::<Done>();
        let c2 = core.clone();
        std::thread::Builder::new()
            .name("saturn-gpu-build".into())
            .spawn(move || {
                while let Ok((w, m)) = job_rx.recv() {
                    if done_tx.send(build(&c2, w, m)).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| format!("render build thread: {e}"))?;
        let mapped: Arc<AtomicBool> = Arc::default();
        let bufs = Bufs {
            vdp2: vdp2::Bufs::default(),
            vdp1: vdp1::Vdp1Gpu::with_pipelines(&core.vdp1),
        };
        Ok(Renderer {
            core,
            scale: 1,
            jobs,
            done,
            bufs: Some(bufs),
            pending: None,
            back: None,
            mapped,
            wait_ns: 0,
            layer_scale: 0,
            last_prims: None,
            stats: SpriteStats::default(),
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

    /// Hand a frame to the GPU; returns at once. A frame still in flight
    /// is collected (and dropped) first. False when the device failed.
    pub fn submit(&mut self, job: FrameJob) -> bool {
        if self.pending.is_some() {
            let _ = self.finish();
        }
        if self.core.failed().is_some() {
            return false;
        }
        let Some(bufs) = self.bufs.take() else {
            return false;
        };
        let k = self.scale;
        let mut job = job;
        let held = matches!(job.sprite, SpriteSrc::Native { .. });
        let prims = self.sprite_job(&mut job.sprite);
        let reuse_layer = held && prims.is_some() && self.layer_scale == k;
        if prims.is_some() {
            self.layer_scale = k;
        }
        self.pending = Some((job.width as usize, job.height as usize, k));
        self.mapped.store(false, Ordering::Release);
        self.jobs
            .send((
                Work {
                    reuse_layer,
                    job,
                    prims,
                    bufs,
                    k,
                },
                self.mapped.clone(),
            ))
            .is_ok()
    }

    /// The VDP1 job that draws this frame's sprite layer at k x. A game
    /// running below 60 frames a second shows the same buffer for several
    /// frames: only the frame that changed buffers brings a job, the
    /// others come with the native buffer. While that buffer still holds
    /// exactly what the last job drew, the last job can be reused (the
    /// layer stays at k x instead of dropping to 1x every other frame).
    fn sprite_job(&mut self, src: &mut SpriteSrc) -> Option<Arc<crate::saturn::vdp1::SpriteJob>> {
        match std::mem::replace(src, SpriteSrc::None) {
            SpriteSrc::Prims(j) => {
                let j = Arc::new(j);
                self.last_prims = Some(j.clone());
                self.stats.prims += 1;
                Some(j)
            }
            SpriteSrc::Native {
                fb,
                width,
                bits8,
                rotate,
            } => {
                if let Some(j) = &self.last_prims
                    && j.native == fb
                    && j.width as usize == width
                    && j.bits8 == bits8
                    && j.rotate == rotate
                {
                    if self.layer_scale == self.scale {
                        self.stats.reused += 1;
                    } else {
                        self.stats.prims += 1;
                    }
                    return Some(j.clone());
                }
                self.stats.native += 1;
                *src = SpriteSrc::Native {
                    fb,
                    width,
                    bits8,
                    rotate,
                };
                None
            }
            SpriteSrc::None => None,
        }
    }

    /// Where the sprite layers came from so far.
    pub fn sprite_stats(&self) -> SpriteStats {
        self.stats
    }

    fn take_back(&mut self, wait: bool) -> bool {
        if self.back.is_some() {
            return true;
        }
        let r = if wait {
            self.done.recv().ok()
        } else {
            self.done.try_recv().ok()
        };
        self.back = r;
        self.back.is_some()
    }

    /// Whether `finish` would return without waiting.
    pub fn ready(&mut self) -> bool {
        if self.pending.is_none() || !self.take_back(false) {
            return false;
        }
        let _ = self.core.device.poll(wgpu::PollType::Poll);
        self.mapped.load(Ordering::Acquire)
    }

    /// Wait for the frame in flight and read it back: 0x00RRGGBB at
    /// (k * width) x (k * height). `None` when nothing is in flight or the
    /// device failed.
    pub fn finish(&mut self) -> Option<(Arc<Vec<u32>>, usize, usize)> {
        self.finish_picture().map(|(p, w, h)| (p.clone(), w, h))
    }

    pub(super) fn finish_picture(&mut self) -> Option<(crate::Picture, usize, usize)> {
        let (w, h, k) = self.pending.take()?;
        let t = std::time::Instant::now();
        if !self.take_back(true) {
            return None;
        }
        let mut done = self.back.take().unwrap();
        if let Some(frame) = done.bufs.vdp2.direct.take() {
            self.bufs = Some(done.bufs);
            self.wait_ns = t.elapsed().as_nanos() as u64;
            return Some((crate::Picture::Gpu(frame), w * k as usize, h * k as usize));
        }
        let _ = self.core.device.poll(wgpu::PollType::wait_indefinitely());
        let (ow, oh) = (w * k as usize, h * k as usize);
        let mut out = vec![0u32; ow * oh];
        let failed = self.core.failed().is_some();
        {
            let rb = &done.bufs.vdp2.readback.as_ref().unwrap().buf;
            if !failed && let Ok(v) = rb.slice(..done.bytes).get_mapped_range() {
                let n = (out.len() * 4).min(v.len());
                // SAFETY: `out` holds n bytes of u32s; the range n bytes.
                unsafe {
                    std::ptr::copy_nonoverlapping(v.as_ptr(), out.as_mut_ptr() as *mut u8, n);
                }
            }
            rb.unmap();
        }
        self.bufs = Some(done.bufs);
        self.wait_ns = t.elapsed().as_nanos() as u64;
        if failed {
            return None;
        }
        Some((crate::Picture::Cpu(Arc::new(out)), ow, oh))
    }

    /// The device error that disabled the renderer, if any.
    pub fn error(&self) -> Option<String> {
        self.core.failed()
    }
}
