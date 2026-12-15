//! Sega Saturn: two SH-2s (`aruangen_sh2::Sh7604`, master and slave),
//! the SCU with its DMA and DSP (`scu`, `scudsp`), VDP1 (`vdp1`), VDP2
//! (`vdp2`), the SCSP with its 68000 (`scsp`), the SMPC (`smpc`), the CD
//! block (`cdblock`) reading disc images (`disc`), and the memory map /
//! scheduler glue (`bus`). Written from Sega's hardware manuals and other
//! public documentation only.
//!
//! No BIOS is needed: `hle` boots the disc with our own start-up and
//! service calls (`bup` = the backup library). Sega's boot ROM can be
//! supplied instead (`Saturn::load_with_bios`).
//!
//! Embedding: `Saturn::load(path)`, then per frame `set_inputs`,
//! `run_frame`, `framebuffer`, `take_audio` (44.1 kHz stereo);
//! `save_state` / `load_state`, `nvram` / `set_nvram` (the 32 KiB backup
//! RAM), `reset`.

pub mod bup;
pub mod bus;
pub mod cart;
pub mod cdblock;
pub mod disc;
#[cfg(feature = "host-gpu")]
pub mod gpu;
pub mod hle;
pub mod scsp;
pub mod scu;
pub mod scudsp;
pub mod smpc;
pub mod vdp1;
pub mod vdp2;

use std::path::{Path, PathBuf};

use aruangen_sh2::Sh7604;
use aruan_snap::{Reader, Writer};

use bus::{Bus, View};
use disc::Disc;
use vdp2::SpriteFb;

pub const AUDIO_HZ: u32 = 44_100;
const STATE_MAGIC: &[u8; 8] = b"AGSSST03";
/// SH-2 clocks per CPU turn: the two CPUs alternate in turns this long
/// (what one writes the other sees at most a turn later; the devices run
/// between turns, so their interrupts are raised at turn boundaries and
/// taken by the chips at their next instruction).
/// 96: with the chips taking interrupts themselves, 96 gives the same
/// pictures as 48 on the games tried (Sega Rally, Sonic R, Burning
/// Rangers, Guardian Heroes, Panzer Dragoon, X-Men vs. SF, Radiant
/// Silvergun at frames 600 / 1200 / 1800) at ~20% less SH-2 time; 192
/// already changed Burning Rangers' intro.
pub const SLICE: i64 = 96;

/// Inputs: two pads (`smpc::pad` bits, 1 = pressed).
#[derive(Clone, Copy, Default, Debug)]
pub struct Inputs {
    pub pads: [u16; 2],
}

/// Sega's boot ROM (optional; never needed).
#[derive(Clone)]
pub struct Bios {
    pub rom: Vec<u8>,
}

impl Bios {
    pub fn new(rom: Vec<u8>) -> Result<Bios, String> {
        if rom.len() != 0x80000 {
            return Err("the Saturn boot ROM must be 512 KiB".into());
        }
        Ok(Bios { rom })
    }
    pub fn from_file(p: &Path) -> Result<Bios, String> {
        Bios::new(std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?)
    }
}

/// Where the boot sequence is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Boot {
    /// The AIP runs; the start-up jumps to the 1st read file after it.
    Aip,
    Done,
}

pub struct Saturn {
    pub bus: Bus,
    pub master: Sh7604,
    pub slave: Sh7604,
    pub slave_on: bool,
    /// The SH-2s run recompiled code (`set_jit`; `AES_SAT_CPU=interpreter`
    /// turns it off).
    jit: bool,
    /// Clocks each CPU still owes (negative = ran ahead).
    debt: [i64; 2],
    line: u32,
    odd: bool,
    frame: u64,
    pal: bool,
    clock352: bool,
    boot: Boot,
    first_read: u32,
    master_stack: u32,
    title: String,
    product: String,
    /// The system ID's compatible peripherals.
    peripherals: String,
    area: String,
    path: PathBuf,
    timer1_armed: bool,
    pub stats: Stats,
    /// Instruction trace (tools): the last PCs of both CPUs, (cpu, pc).
    pub trace: Option<std::collections::VecDeque<(u8, u32)>>,
    pub trace_len: usize,
    /// GPU renderer (VDP1 primitives + VDP2 compositing at k x).
    #[cfg(feature = "host-gpu")]
    gpu: Option<gpu::Renderer>,
    gpu_want: bool,
    gpu_tried: bool,
    /// Why the GPU renderer is not used (empty when it is).
    pub gpu_note: String,
    scale: u32,
    smooth_rgb: bool,
    /// Lazy presentation: the GPU picture is taken by `refresh_picture`,
    /// never waited for at the vertical blank.
    lazy: bool,
    submitted: bool,
    /// The picture shown when the GPU draws (or the one a savestate
    /// carried, until the next frame).
    shown: Option<(crate::Picture, usize, usize)>,
    profiling: bool,
    prof: Profile,
}

/// Where the host time went (`take_profile`, enabled by `set_profile`):
/// nanoseconds per part since the last take.
#[derive(Clone, Copy, Default, Debug)]
pub struct Profile {
    pub frames: u64,
    pub master_ns: u64,
    pub slave_ns: u64,
    pub devices_ns: u64,
    pub vdp2_ns: u64,
    pub sound_ns: u64,
    pub gpu_ns: u64,
}

impl Profile {
    pub fn line(&self) -> String {
        let f = self.frames.max(1) as f64 * 1e6;
        format!(
            "master {:.2} slave {:.2} vdp1/scu {:.2} vdp2 {:.2} sound/cd {:.2} gpu {:.2} ms/frame",
            self.master_ns as f64 / f,
            self.slave_ns as f64 / f,
            self.devices_ns as f64 / f,
            self.vdp2_ns as f64 / f,
            self.sound_ns as f64 / f,
            self.gpu_ns as f64 / f
        )
    }
}

/// Counters for reports and tools.
#[derive(Clone, Copy, Default, Debug)]
pub struct Stats {
    pub master_clocks: u64,
    pub slave_clocks: u64,
    pub master_idle: u64,
    pub interrupts: [u64; 2],
}

fn rd32(m: &[u8], o: usize) -> u32 {
    u32::from_be_bytes([m[o], m[o + 1], m[o + 2], m[o + 3]])
}

/// A picture drawn at `k` x boxed down to the native size.
pub fn native_picture(px: &[u32], w: usize, h: usize, k: usize) -> (Vec<u32>, usize, usize) {
    if k <= 1 || w % k != 0 || h % k != 0 {
        return (px.to_vec(), w, h);
    }
    let (ow, oh) = (w / k, h / k);
    let n = (k * k) as u32;
    let mut out = vec![0u32; ow * oh];
    for y in 0..oh {
        for x in 0..ow {
            let (mut r, mut g, mut b) = (0u32, 0u32, 0u32);
            for dy in 0..k {
                for dx in 0..k {
                    let p = px[(y * k + dy) * w + x * k + dx];
                    r += p >> 16 & 0xFF;
                    g += p >> 8 & 0xFF;
                    b += p & 0xFF;
                }
            }
            out[y * ow + x] = (r / n) << 16 | (g / n) << 8 | b / n;
        }
    }
    (out, ow, oh)
}

/// The FRT's interrupt vectors as the console's start-up leaves them:
/// input capture $64 (games put their master <-> slave signal routine at
/// vector $64: Virtua Cop's slave), compare match $65, overflow $66.
fn set_frt_vectors(chip: &mut Sh7604) {
    chip.set_frt_vectors(0x6465, 0x6600);
}

impl Saturn {
    /// A disc image (cue / ccd / iso / mds / 7z / zip ...).
    pub fn load(path: &Path) -> Result<Saturn, String> {
        let disc = Disc::open(path)?;
        Saturn::with_disc(disc, None)
    }

    pub fn load_with_bios(path: &Path, bios: Bios) -> Result<Saturn, String> {
        let disc = Disc::open(path)?;
        Saturn::with_disc(disc, Some(bios))
    }

    pub fn with_disc(mut disc: Disc, bios: Option<Bios>) -> Result<Saturn, String> {
        let header = disc.header().ok_or("not a Saturn disc (no system ID)")?;
        if !header.hardware_id.starts_with("SEGA SEGASATURN") {
            return Err(format!("not a Saturn disc ({})", header.hardware_id));
        }
        let hle = bios.is_none();
        let rom = match &bios {
            Some(b) => b.rom.clone(),
            None => hle::rom_for(header.slave_stack),
        };
        let mut s = Saturn {
            bus: Bus::new(rom, hle),
            master: Sh7604::new(false),
            slave: Sh7604::new(true),
            slave_on: false,
            jit: true,
            debt: [0; 2],
            line: 0,
            odd: false,
            frame: 0,
            pal: false,
            clock352: false,
            boot: Boot::Done,
            first_read: header.first_read_addr,
            master_stack: header.master_stack,
            title: header.title.clone(),
            product: header.product.clone(),
            peripherals: header.peripherals.clone(),
            area: header.area.clone(),
            path: disc.path().to_path_buf(),
            timer1_armed: false,
            stats: Stats::default(),
            trace: None,
            trace_len: 0,
            #[cfg(feature = "host-gpu")]
            gpu: None,
            gpu_want: false,
            gpu_tried: false,
            gpu_note: String::new(),
            scale: 1,
            smooth_rgb: false,
            lazy: false,
            submitted: false,
            shown: None,
            profiling: false,
            prof: Profile::default(),
        };
        s.jit = s.master.jit_enabled();
        s.bus.cart = cart::Cart::new(cart::auto_cartridge_for(&header.product, &header.peripherals));
        let area = hle::area_for(&header.area);
        s.bus.smpc.area = area;
        s.pal = hle::pal_area(area);
        s.bus.vdp2.set_pal(s.pal);
        s.set_clock(false);
        if hle {
            s.hle_boot(&mut disc)?;
            s.bus.cd.insert(Box::new(disc));
            s.bus.cd.hle_boot();
        } else {
            s.bus.cd.insert(Box::new(disc));
            s.master.reset(&mut View { b: &mut s.bus });
        }
        Ok(s)
    }

    fn set_clock(&mut self, c352: bool) {
        self.clock352 = c352;
        let hz = match (self.pal, c352) {
            (false, false) => 26_846_587,
            (false, true) => 28_636_360,
            (true, false) => 26_687_500,
            (true, true) => 28_437_500,
        };
        self.bus.sync_sound();
        self.bus.hz = hz;
        self.bus.smpc.hz = hz;
        self.bus.smpc.clock352 = c352;
    }

    /// SH-2 clocks per line (dots x 4: 427 / 455 dots).
    pub fn line_clocks(&self) -> u32 {
        if self.clock352 { 1820 } else { 1708 }
    }

    pub fn refresh_rate(&self) -> f64 {
        self.bus.hz as f64 / (self.line_clocks() as f64 * self.bus.vdp2.total_lines() as f64)
    }

    fn hle_boot(&mut self, disc: &mut Disc) -> Result<(), String> {
        let ip = disc.system_area().ok_or("cannot read the system area")?;
        let b = &mut self.bus;
        let n = ip.len().min(0x8000);
        b.wram_h[0x2000..0x2000 + n].copy_from_slice(&ip[..n]);
        // The 1st read file: the first file of the root directory.
        let first = disc
            .root_entries()
            .into_iter()
            .find(|e| !e.is_self() && !e.is_parent() && !e.is_dir())
            .ok_or("no 1st read file on the disc")?;
        let addr = self.first_read;
        let (mem, base): (&mut [u8], u32) = if addr & 0x0F00_0000 == 0x0600_0000 {
            (&mut b.wram_h, 0x0600_0000)
        } else {
            (&mut b.wram_l, 0x0020_0000)
        };
        let mut off = (addr & 0x07FF_FFFF).wrapping_sub(base) as usize & 0xFFFFF;
        let mut left = first.size as usize;
        let mut fad = first.fad;
        while left > 0 && off < mem.len() {
            let Some(sec) = disc.read_user(fad) else { break };
            let k = left.min(2048).min(mem.len() - off);
            mem[off..off + k].copy_from_slice(&sec[..k]);
            off += k;
            left -= k;
            fad += 1;
        }
        // Vector tables and service calls.
        let put = |m: &mut [u8], a: u32, v: u32| {
            let o = a as usize & 0xFFFFF;
            m[o..o + 4].copy_from_slice(&v.to_be_bytes());
        };
        for v in 0..128u32 {
            let (m, s) = if v < 0x40 {
                (hle::exception_stub(v), hle::exception_stub(v))
            } else {
                (hle::dispatcher(0, v), hle::dispatcher(1, v))
            };
            put(&mut b.wram_h, hle::MASTER_VBR + v * 4, m);
            put(&mut b.wram_h, hle::SLAVE_VBR + v * 4, s);
        }
        // Slots that are variables, not functions: the slave entry
        // ($250/$254), the clock mode ($324), the SCU mask ($348), the
        // backup library address ($354).
        // $260 points to a work area in RAM (AIPs copy a routine there
        // and hook a service slot with it: Burning Rangers).
        let vars = [0x14u32, 0x15, 0x18, 0x49, 0x52, 0x55];
        for id in 0..128u32 {
            let v = if vars.contains(&id) { 0 } else { hle::service_stub(id) };
            put(&mut b.wram_h, 0x0600_0200 + id * 4, v);
        }
        put(&mut b.wram_h, 0x0600_0260, hle::WORK_AREA);
        put(&mut b.wram_h, bup::LIB_VAR, hle::BUP_TABLE);
        put(&mut b.wram_h, hle::SCU_MASK_VAR, 0xBFFF);
        b.scu.ims = 0xBFFF;
        set_frt_vectors(&mut self.master);
        // The master: entry through the AIP, if the IP has one.
        let m = &mut self.master.cpu;
        m.vbr = hle::MASTER_VBR;
        m.sr = 0xF0;
        m.r[15] = if self.master_stack != 0 { self.master_stack } else { 0x0600_2000 };
        match hle::aip_offset(&ip) {
            Some(o) if std::env::var_os("AES_SAT_NOAIP").is_none() => {
                m.pc = 0x0600_2000 + o as u32;
                m.pr = hle::AIP_RETURN;
                // The AIP runs with interrupts open: AIPs register a
                // V-blank routine and wait for it to count.
                m.sr = 0;
                self.boot = Boot::Aip;
            }
            _ => {
                m.pc = self.first_read;
                self.boot = Boot::Done;
            }
        }
        Ok(())
    }

    /// Puts a cartridge in the slot (before the first frame).
    pub fn set_cartridge(&mut self, kind: cart::Cartridge) {
        self.bus.cart = cart::Cart::new(kind);
    }

    pub fn cartridge(&self) -> cart::Cartridge {
        self.bus.cart.kind()
    }

    /// The backup cartridge's data (None without one).
    pub fn cart_nvram(&self) -> Option<Vec<u8>> {
        self.bus.cart.backup().map(|m| m.to_vec())
    }

    pub fn set_cart_nvram(&mut self, data: &[u8]) {
        self.bus.cart.set_backup(data);
    }

    pub fn take_cart_nvram_dirty(&mut self) -> bool {
        self.bus.cart.take_dirty()
    }

    /// The system ID's compatible peripherals field.
    pub fn peripherals(&self) -> &str {
        &self.peripherals
    }

    pub fn title(&self) -> &str {
        &self.title
    }

    pub fn product(&self) -> &str {
        &self.product
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn frame_count(&self) -> u64 {
        self.frame
    }

    pub fn pal(&self) -> bool {
        self.pal
    }

    pub fn set_inputs(&mut self, i: Inputs) {
        self.bus.smpc.set_pads(i.pads);
    }

    /// The RTC (seconds since 1980-01-01); a front end sets the real date
    /// once per session.
    pub fn set_clock_secs(&mut self, secs_1980: u64) {
        self.bus.smpc.set_rtc(secs_1980);
    }

    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        match &self.shown {
            Some((px, w, h)) => (&px[..w * h], *w, *h),
            None => self.bus.vdp2.framebuffer(),
        }
    }

    /// The picture as a shared buffer when the GPU drew it (no copy).
    pub fn framebuffer_shared(&self) -> Option<(std::sync::Arc<Vec<u32>>, usize, usize)> {
        self.shown.as_ref().map(|(p, w, h)| (std::sync::Arc::clone(p), *w, *h))
    }

    #[cfg(feature = "host-gpu")]
    pub fn display_buffer(&self) -> Option<(std::sync::Arc<wgpu::Buffer>, usize, usize)> {
        let (crate::Picture::Gpu(frame), w, h) = self.shown.as_ref()? else { return None };
        Some((frame.buffer.clone(), *w, *h))
    }

    /// Draw on the host GPU (opened at the next frame; no adapter or a
    /// device error = the software renderer, `gpu_note` says why).
    pub fn set_renderer_gpu(&mut self, on: bool) {
        self.gpu_want = on;
        if !on {
            #[cfg(feature = "host-gpu")]
            {
                self.gpu = None;
            }
            self.gpu_off();
        }
        self.gpu_tried = false;
    }

    fn gpu_off(&mut self) {
        self.bus.vdp2.set_software(true);
        self.bus.vdp1.set_gpu_jobs(false);
        self.submitted = false;
        self.shown = None;
    }

    pub fn gpu_active(&self) -> bool {
        #[cfg(feature = "host-gpu")]
        {
            self.gpu.is_some()
        }
        #[cfg(not(feature = "host-gpu"))]
        {
            false
        }
    }

    /// Smooth RGB sprites and textures on the GPU only.
    pub fn set_texture_smoothing(&mut self, enabled: bool) {
        self.smooth_rgb = enabled;
    }

    /// Internal resolution of the GPU renderer (1..=4).
    pub fn set_scale(&mut self, k: u32) {
        self.scale = k.clamp(1, 4);
        #[cfg(feature = "host-gpu")]
        if let Some(g) = self.gpu.as_mut() {
            g.set_scale(self.scale);
        }
    }

    pub fn active_scale(&self) -> u32 {
        if self.gpu_active() { self.scale } else { 1 }
    }

    pub fn set_lazy_present(&mut self, on: bool) {
        self.lazy = on;
    }

    /// Manual page changes can span several refreshes. Keep a fixed one-field
    /// pipeline so a fast GPU completion cannot move a swap one tick early.
    pub fn buffered_presentation(&self) -> bool {
        self.lazy && self.gpu_active() && self.bus.vdp1.manual_pages()
    }

    /// Automatic pages may be picked up immediately. For manual pages
    /// gpu_frame collects the previous field before submitting the next.
    pub fn refresh_picture(&mut self) {
        #[cfg(feature = "host-gpu")]
        if self.submitted
            && !self.buffered_presentation()
            && let Some(g) = self.gpu.as_mut()
            && g.ready()
        {
            self.collect();
        }
    }

    #[cfg(feature = "host-gpu")]
    fn collect(&mut self) {
        let Some(g) = self.gpu.as_mut() else { return };
        self.submitted = false;
        match g.finish_picture() {
            Some(p) => self.shown = Some(p),
            None => {
                self.gpu_note = g.error().unwrap_or_else(|| "GPU render failed".into());
                self.gpu = None;
                self.gpu_want = false;
                self.gpu_off();
            }
        }
    }

    /// End of a frame on the GPU: hand the frame's line snapshots and the
    /// sprite layer over.
    #[cfg(feature = "host-gpu")]
    fn gpu_frame(&mut self) {
        if !self.gpu_want {
            return;
        }
        if self.gpu.is_none() {
            // While a front end's warm-up thread is still opening the
            // device, frames are drawn in software (no stall at start).
            if self.gpu_tried || gpu::warming() {
                return;
            }
            self.gpu_tried = true;
            match gpu::Renderer::open() {
                Ok(mut g) => {
                    g.set_scale(self.scale);
                    self.gpu = Some(g);
                    self.gpu_note.clear();
                    self.bus.vdp2.set_software(false);
                    self.bus.vdp1.set_gpu_jobs(true);
                }
                Err(e) => {
                    self.gpu_note = e;
                    self.gpu_want = false;
                }
            }
            // This frame was drawn in software: it is shown as it is.
            return;
        }
        if self.submitted {
            self.collect();
        }
        let b = &mut self.bus;
        let src = match b.vdp1.take_sprite_job() {
            Some(mut j) => {
                j.smooth_rgb = self.smooth_rgb;
                gpu::SpriteSrc::Prims(j)
            }
            None => {
                let d = b.vdp1.display();
                gpu::SpriteSrc::Native { fb: d.fb.to_vec(), width: d.width, bits8: d.bits8, rotate: d.rotate }
            }
        };
        let job = gpu::FrameJob::from_vdp2(&mut b.vdp2, src);
        let Some(g) = self.gpu.as_mut() else { return };
        if !g.submit(job) {
            self.gpu_note = g.error().unwrap_or_else(|| "GPU submit failed".into());
            self.gpu = None;
            self.gpu_want = false;
            self.gpu_off();
            return;
        }
        self.submitted = true;
        if !self.lazy {
            self.collect();
        }
    }

    /// Interleaved stereo samples at 44.1 kHz since the last call.
    pub fn take_audio(&mut self) -> Vec<i16> {
        let mut out = Vec::new();
        self.bus.scsp.take_audio(&mut out);
        out
    }

    /// The internal backup RAM (32 KiB).
    pub fn nvram(&self) -> Vec<u8> {
        self.bus.bram.to_vec()
    }

    pub fn set_nvram(&mut self, data: &[u8]) {
        let n = data.len().min(self.bus.bram.len());
        self.bus.bram[..n].copy_from_slice(&data[..n]);
    }

    pub fn take_nvram_dirty(&mut self) -> bool {
        std::mem::take(&mut self.bus.bram_dirty)
    }

    // ---- scheduling ------------------------------------------------------

    /// Run the SH-2s through the recompiler (on) or the interpreter; the
    /// results are the same.
    pub fn set_jit(&mut self, on: bool) {
        self.jit = self.master.set_jit(on);
        self.slave.set_jit(on);
    }

    pub fn set_profile(&mut self, on: bool) {
        self.profiling = on;
    }

    pub fn take_profile(&mut self) -> Profile {
        std::mem::take(&mut self.prof)
    }

    fn timed(&mut self, part: fn(&mut Profile) -> &mut u64, f: impl FnOnce(&mut Self)) {
        if self.profiling {
            let t = std::time::Instant::now();
            f(self);
            *part(&mut self.prof) += t.elapsed().as_nanos() as u64;
        } else {
            f(self);
        }
    }

    /// Run `cpu` for its turn. The chips take their interrupts themselves
    /// before every instruction: the master's from the SCU (IRL with the
    /// SCU's vector, `View::irl` / `int_ack`), the slave's as direct
    /// requests (`Sh7604::request_interrupt`).
    fn turn(&mut self, cpu: usize, clocks: i64) {
        self.debt[cpu] += clocks;
        self.bus.cpu = cpu;
        while self.debt[cpu] > 0 {
            let chip = if cpu == 0 { &mut self.master } else { &mut self.slave };
            let mut view = View { b: &mut self.bus };
            if chip.sleeping() && !chip.interrupt_ready(&mut view) {
                let d = self.debt[cpu] as u32;
                chip.idle(d, &mut view);
                self.debt[cpu] = 0;
                if cpu == 0 {
                    self.stats.master_idle += d as u64;
                }
                break;
            }
            let used = if let Some(t) = self.trace.as_mut() {
                let mut used = 0i64;
                while used < self.debt[cpu] && !chip.sleeping() {
                    if view.b.exceptions.is_empty() {
                        if t.len() >= self.trace_len.max(1) {
                            t.pop_front();
                        }
                        t.push_back((cpu as u8, chip.cpu.pc));
                    }
                    used += chip.step(&mut view) as i64;
                }
                used
            } else {
                chip.run(&mut view, self.debt[cpu] as u32) as i64
            };
            // The HLE library writes through the board, bypassing the
            // calling SH-2's write-through cache. Drop stale lines before
            // the caller validates its directory and save contents.
            for (addr, len) in view.b.bup_writes.drain(..) {
                for offset in (0..len.saturating_add(addr & 15)).step_by(16) {
                    chip.cache.purge((addr & !15).wrapping_add(offset));
                }
            }
            self.debt[cpu] -= used;
            if cpu == 0 {
                self.stats.master_clocks += used as u64;
                self.stats.interrupts[0] += std::mem::take(&mut self.bus.acks);
            } else {
                self.stats.slave_clocks += used as u64;
                if self.slave.take_accepted().is_some() {
                    self.stats.interrupts[1] += 1;
                }
            }
            if cpu == 0 && self.bus.aip_done {
                self.bus.aip_done = false;
                self.boot = Boot::Done;
                self.master.cpu.pc = self.first_read;
                self.master.cpu.r[15] = if self.master_stack != 0 { self.master_stack } else { 0x0600_2000 };
            }
        }
    }

    /// Run both CPUs and the clocked devices for `clocks`.
    fn run_clocks(&mut self, clocks: u32) {
        // GS-9108: during play the master can miss the sound driver's
        // refill deadlines under fire. The two driver levels in high
        // RAM are both 15 in play, zero at startup. Keep boot timing
        // unchanged: advancing the master too soon stalls CD startup.
        let streaming = self.product == "GS-9108"
            && self.bus.wram_h[0x6340..0x6348] == [0, 0, 0, 15, 0, 0, 0, 15];
        // The shooters miss manual swaps under load. Give the master
        // time to submit the next list; the game still decides when to
        // swap (three fields in Panzer Dragoon, two in Zwei).
        let master_half_steps = if streaming {
            8
        } else if self.slave_on && self.bus.vdp1.draws_on_manual_swap() {
            match self.product.as_str() {
                "MK-81009" => 4,
                "MK-81022" => 3,
                _ => 2,
            }
        } else {
            2
        };
        let mut left = clocks as i64;
        while left > 0 {
            let step = left.min(SLICE);
            let master = step * master_half_steps / 2;
            self.timed(|p| &mut p.master_ns, |m| m.turn(0, master));
            if self.slave_on {
                self.timed(|p| &mut p.slave_ns, |m| m.turn(1, step));
            }
            left -= step;
            self.bus.now += step as u64;
            let s = step as u32;
            let t = self.profiling.then(std::time::Instant::now);
            if self.bus.vdp1.run(s) {
                self.bus.scu.raise(scu::SPRITE_END);
                self.bus.scu.factor(6);
            }
            self.bus.scu.run(s);
            self.bus.run_dsp(s);
            if self.bus.scu.dma_request != 0 {
                self.bus.run_dma_requests();
            }
            for i in 0..2 {
                if self.bus.capture[i] {
                    self.bus.capture[i] = false;
                    (if i == 0 { &mut self.master } else { &mut self.slave }).input_capture();
                }
            }
            if let Some(c) = self.bus.clock_request.take() {
                self.change_clock(c);
            }
            if let Some(t) = t {
                self.prof.devices_ns += t.elapsed().as_nanos() as u64;
            }
        }
    }

    fn change_clock(&mut self, c352: bool) {
        self.set_clock(c352);
        // A clock change stops the slave (its program restarts it).
        self.slave_on = false;
    }

    fn smpc_actions(&mut self) {
        for a in self.bus.smpc.take_actions() {
            match a {
                smpc::Action::SlaveOn => {
                    self.slave = Sh7604::new(true);
                    self.slave.set_jit(self.jit);
                    self.slave.reset(&mut View { b: &mut self.bus });
                    if self.bus.hle {
                        set_frt_vectors(&mut self.slave);
                    }
                    self.slave_on = true;
                    self.debt[1] = 0;
                }
                smpc::Action::SlaveOff => self.slave_on = false,
                smpc::Action::SoundOn => {
                    self.bus.sync_sound();
                    self.bus.scsp.set_cpu_running(true);
                }
                smpc::Action::SoundOff => {
                    self.bus.sync_sound();
                    if self.product == "T-1226G" {
                        self.bus.scsp.release_xmen_logo();
                    }
                    self.bus.scsp.set_cpu_running(false);
                }
                smpc::Action::Clock(c) => self.change_clock(c),
                smpc::Action::SystemReset | smpc::Action::MasterReset => {
                    self.bus.reset_request = true;
                }
                _ => {}
            }
        }
    }

    fn line_start(&mut self) {
        let active = self.bus.vdp2.active_lines();
        let hres = self.bus.vdp2.hres();
        self.bus.vdp2.set_counters(self.line, 0, self.line >= active, false, self.odd);
        if self.line == 0 {
            self.bus.scu.raise(scu::VBLANK_OUT);
            self.bus.scu.factor(1);
            self.bus.scu.vblank_out();
            self.bus.vdp1.set_display_area(hres.min(704) as u16, active as u16);
            self.bus.vdp1.set_interlace_field(self.odd);
            self.bus.vdp1.vblank_out();
        }
        if self.line < active {
            let d = self.bus.vdp1.display();
            let fb = SpriteFb { fb: d.fb, width: d.width, bits8: d.bits8, rotate: d.rotate };
            if self.profiling {
                let t = std::time::Instant::now();
                self.bus.vdp2.draw_line(self.line, &fb);
                self.prof.vdp2_ns += t.elapsed().as_nanos() as u64;
            } else {
                self.bus.vdp2.draw_line(self.line, &fb);
            }
        }
    }

    fn hblank_in(&mut self) {
        let active = self.bus.vdp2.active_lines();
        self.bus.vdp2.set_counters(self.line, self.bus.vdp2.hres(), self.line >= active, true, self.odd);
        self.bus.scu.raise(scu::HBLANK_IN);
        self.bus.scu.factor(2);
        if self.slave.requested_interrupt().is_none() {
            self.slave.request_interrupt(2, 0x41);
        }
        let hit = self.bus.scu.hblank_in();
        if hit {
            self.bus.scu.raise(scu::TIMER0);
            self.bus.scu.factor(3);
        }
        self.timer1_armed = self.bus.scu.t1md & 1 != 0 && (self.bus.scu.t1md & 0x100 == 0 || hit);
    }

    fn timer1(&mut self) {
        if self.timer1_armed {
            self.bus.scu.raise(scu::TIMER1);
            self.bus.scu.factor(4);
        }
    }

    fn vblank_in(&mut self) {
        self.bus.scu.raise(scu::VBLANK_IN);
        self.bus.scu.factor(0);
        self.slave.request_interrupt(6, 0x43);
        self.bus.vdp1.vblank_in();
        self.bus.vdp2.end_frame();
        if !self.gpu_active() && !self.gpu_want {
            self.shown = None;
        }
        #[cfg(feature = "host-gpu")]
        self.timed(|p| &mut p.gpu_ns, |m| m.gpu_frame());
        self.prof.frames += 1;
        self.frame += 1;
        if self.bus.vdp2.interlace() >= 2 {
            self.odd = !self.odd;
        } else {
            self.odd = false;
        }
    }

    /// Run one line. Returns true when V-blank-in happened at its end.
    fn run_line(&mut self) -> bool {
        let lc = self.line_clocks();
        let hres = self.bus.vdp2.hres();
        let active_dots = if hres >= 640 { hres / 2 } else { hres };
        let hb = (active_dots * 4).min(lc - 4);
        self.line_start();
        // Timer 1 fires T1S dots into the line (counted from its start).
        let t1 = (self.bus.scu.t1s * 4).min(lc - 1);
        let mut points = [(hb, 0u8), (t1, 1u8)];
        points.sort();
        let mut at = 0;
        for (p, what) in points {
            if p > at {
                self.run_clocks(p - at);
                at = p;
            }
            if what == 0 {
                self.hblank_in();
            } else {
                self.timer1();
            }
        }
        self.run_clocks(lc - at);
        self.timed(|p| &mut p.sound_ns, |m| m.bus.sync_sound());
        self.bus.smpc.run(lc);
        if self.bus.smpc.take_irq() {
            self.bus.scu.raise(scu::SYSTEM_MANAGER);
        }
        self.smpc_actions();
        let active = self.bus.vdp2.active_lines();
        let total = self.bus.vdp2.total_lines();
        self.line += 1;
        let vin = self.line == active;
        if vin {
            self.vblank_in();
        }
        if self.line >= total {
            self.line = 0;
        }
        vin
    }

    /// Run until the next V-blank-in (one frame).
    pub fn run_frame(&mut self) {
        // Also catches older states saved with the driver already parked.
        if self.product == "GS-9108" {
            self.bus.scsp.recover_harrier_driver();
        }
        let total = self.bus.vdp2.total_lines() + 8;
        for _ in 0..total {
            if self.run_line() {
                break;
            }
        }
    }

    /// Power cycle the console with the same disc (backup RAM kept).
    pub fn reset(&mut self) -> Result<(), String> {
        let bram = self.nvram();
        let rtc = self.bus.smpc.rtc();
        let bios = (!self.bus.hle).then(|| Bios { rom: self.bus.rom.clone() });
        let mut n = Saturn::with_disc(Disc::open(&self.path)?, bios)?;
        n.set_nvram(&bram);
        n.bus.smpc.set_rtc(rtc);
        *self = n;
        Ok(())
    }

    // ---- savestates ------------------------------------------------------

    pub fn save_state(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.buf.extend_from_slice(STATE_MAGIC);
        self.bus.save(&mut w);
        self.master.save(&mut w);
        self.slave.save(&mut w);
        w.bool(self.slave_on);
        w.u64(self.debt[0] as u64);
        w.u64(self.debt[1] as u64);
        w.u32(self.line);
        w.bool(self.odd);
        w.u64(self.frame);
        w.bool(self.clock352);
        w.bool(self.boot == Boot::Aip);
        w.bool(self.timer1_armed);
        // The picture on screen (native size), so a load shows it at once.
        let (px, pw, ph) = self.framebuffer();
        let (px, pw, ph) = native_picture(px, pw, ph, self.active_scale() as usize);
        w.u32(pw as u32);
        w.u32(ph as u32);
        w.u32s(&px);
        w.buf
    }

    pub fn load_state(&mut self, data: &[u8]) -> Result<(), String> {
        if data.len() < 8 || &data[..8] != STATE_MAGIC {
            return Err("not a Saturn savestate".into());
        }
        let mut r = Reader::new(&data[8..]);
        let bus_version = self.bus.load(&mut r)?;
        self.master.load(&mut r)?;
        if bus_version < 3 {
            self.bus.resume_dma_entry(self.master.cpu.r[15], self.master.cpu.vbr);
        }
        self.slave.load(&mut r)?;
        self.slave_on = r.bool()?;
        self.debt = [r.u64()? as i64, r.u64()? as i64];
        self.line = r.u32()?;
        self.odd = r.bool()?;
        self.frame = r.u64()?;
        let c = r.bool()?;
        self.clock352 = c;
        self.boot = if r.bool()? { Boot::Aip } else { Boot::Done };
        self.timer1_armed = r.bool()?;
        let (pw, ph) = (r.u32()? as usize, r.u32()? as usize);
        let px = r.u32s()?;
        self.bus.vdp2.refresh_palette();
        self.submitted = false;
        self.shown = (px.len() == pw * ph && pw > 0).then(|| (crate::Picture::Cpu(std::sync::Arc::new(px)), pw, ph));
        Ok(())
    }

    // ---- debugging -------------------------------------------------------

    pub fn debug_report(&self) -> String {
        let mut s = String::new();
        s += &format!(
            "{} ({}) area {} frame {} line {} {} Hz clock{}\n",
            self.title,
            self.product,
            self.area,
            self.frame,
            self.line,
            self.bus.hz,
            if self.clock352 { " 352" } else { " 320" }
        );
        for (n, c) in [("master", &self.master), ("slave", &self.slave)] {
            s += &format!(
                "{n}: PC {:08X} PR {:08X} SR {:03X} R15 {:08X} VBR {:08X}{}\n",
                c.cpu.pc,
                c.cpu.pr,
                c.cpu.sr,
                c.cpu.r[15],
                c.cpu.vbr,
                c.cpu.illegal.map_or(String::new(), |(pc, op)| format!(" illegal {op:04X} at {pc:08X}"))
            );
        }
        s += &format!("master: {}\n", self.master.debug_line());
        s += &format!("slave ({}): {}\n", if self.slave_on { "on" } else { "off" }, self.slave.debug_line());
        s += &format!(
            "clocks: master {} (idle {}), slave {}; interrupts {:?}\n",
            self.stats.master_clocks, self.stats.master_idle, self.stats.slave_clocks, self.stats.interrupts
        );
        s += &self.bus.scu.debug_line();
        s.push('\n');
        s += &self.bus.smpc.debug_line();
        s.push('\n');
        if !self.bus.calls.is_empty() {
            s += "start-up calls:";
            for (id, n) in &self.bus.calls {
                s += &format!(" {id:X}x{n}");
            }
            s.push('\n');
        }
        if !self.bus.unknown.is_empty() {
            s += "service calls without an answer:";
            for (a, n) in &self.bus.unknown {
                s += &format!(" {a:08X}x{n}");
            }
            s.push('\n');
        }
        for e in &self.bus.exceptions {
            s += e;
            s.push('\n');
        }
        s += &self.bus.cd.debug_report();
        s.push('\n');
        s += &self.bus.vdp1.debug_report();
        s.push('\n');
        s += &self.bus.vdp2.debug_report();
        s.push('\n');
        s += &self.bus.scsp.debug_report();
        s.push('\n');
        s += &self.bus.dsp.debug_report();
        s
    }

    pub fn debug_views(&self) -> Vec<(&'static str, usize, usize, Vec<u32>)> {
        let mut v = self.bus.vdp1.debug_views();
        v.extend(self.bus.vdp2.debug_views());
        v
    }

    /// Work RAM high word at `a` (tools).
    pub fn peek32(&self, a: u32) -> u32 {
        rd32(&self.bus.wram_h, a as usize & 0xFFFFC)
    }
}

#[cfg(test)]
mod tests;
