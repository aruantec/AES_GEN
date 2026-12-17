//! Sega Dreamcast: the SH-4 (`aruangen_sh4`, 200 MHz), 16 MiB of main
//! memory, the system ASIC (`bus`, `holly`), PowerVR2 graphics
//! (`pvr`), the AICA sound block (`aica`), the GD-ROM drive
//! (`gdrom`, `disc`) and the Maple bus (`maple`).
//!
//! No BIOS is needed: the start-up and the system calls are our own
//! (`hle`), and a ROM font is drawn here (`font`).
//!
//! Embedding: `Dreamcast::load(path)` (a `.gdi` sheet or folder, or a
//! `.cdi` image), then `set_inputs`, `run_frame`, `framebuffer`,
//! `take_audio`, `save_state` / `load_state`, `nvram` (the Visual
//! Memory in port A).

pub mod aica;
pub mod arcade;
pub mod bios;
pub mod bus;
pub mod disc;
pub mod font;
pub mod gdrom;
pub mod hle;
pub mod holly;
mod jvs;
mod m2;
mod m2_tables;
pub mod maple;
pub mod pvr;

use std::path::Path;

use aruan_snap::{Reader, Writer};
use aruangen_sh4::Sh4;

use bus::{Ev, SB_C2DLEN, SB_C2DST, SB_C2DSTAT, SB_MDEN, SB_MDST, SB_MDSTAR, SB_MDTSEL, Sys};
use holly::nrm;
pub use maple::{Pad, button};
use pvr::regs as pr;

pub use aica::AUDIO_HZ;

const STATE_MAGIC: &[u8; 8] = b"AGDCST01";

/// Where a frame's host time goes (nanoseconds, summed since the last
/// `take_profile`): the SH-4, the sound block (ARM7 + channels), the
/// renderer's CPU side (list conversion, binning, textures), waiting for
/// the GPU (submit to readback), the picture scan-out (incl. the hi-res
/// copy) and everything else in `run_frame`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Profile {
    pub frames: u64,
    pub total: u64,
    pub sh4: u64,
    pub aica: u64,
    pub render_cpu: u64,
    pub render_gpu: u64,
    pub picture: u64,
    pub renders: u64,
}

impl Profile {
    /// One line: milliseconds per frame for each part.
    pub fn line(&self) -> String {
        let f = self.frames.max(1) as f64 * 1e6;
        let other = self
            .total
            .saturating_sub(self.sh4 + self.aica + self.render_cpu + self.render_gpu + self.picture);
        format!(
            "ms/frame: total {:.2} sh4 {:.2} aica {:.2} render-cpu {:.2} render-gpu {:.2} picture {:.2} other {:.2} ({} renders / {} frames)",
            self.total as f64 / f,
            self.sh4 as f64 / f,
            self.aica as f64 / f,
            self.render_cpu as f64 / f,
            self.render_gpu as f64 / f,
            self.picture as f64 / f,
            other as f64 / f,
            self.renders,
            self.frames
        )
    }
}

/// `AES_DC_CPU=interpreter` keeps the SH-4 on the interpreter (the
/// recompiler is the default where the host has one).
pub fn forced_interpreter() -> bool {
    std::env::var("AES_DC_CPU").is_ok_and(|v| v.eq_ignore_ascii_case("interpreter"))
}

fn ns(t: std::time::Instant) -> u64 {
    t.elapsed().as_nanos() as u64
}

/// Controller state for the four ports.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    pub pads: [Pad; 4],
}

/// True for an image this core opens: a `.gdi` sheet (or a folder
/// holding one) or a `.cdi` image.
pub fn is_dreamcast_image(path: &Path) -> bool {
    if path.is_dir() {
        return std::fs::read_dir(path)
            .map(|d| {
                d.filter_map(|e| e.ok()).any(|e| {
                    e.path()
                        .extension()
                        .is_some_and(|x| x.eq_ignore_ascii_case("gdi"))
                })
            })
            .unwrap_or(false);
    }
    path.extension()
        .is_some_and(|x| x.eq_ignore_ascii_case("gdi") || x.eq_ignore_ascii_case("cdi"))
}

pub struct Dreamcast {
    pub cpu: Sh4,
    pub sys: Sys,
    pub hle: hle::Hle,
    /// Clock of the next line event.
    next_line: u64,
    frames: u64,
    out: Vec<u32>,
    out_w: usize,
    out_h: usize,
    title: String,
    pub product: String,
    pub vblanks: u64,
    /// Use the GPU renderer when one can be opened.
    want_gpu: bool,
    /// Why the GPU renderer is not in use (debug).
    pub gpu_note: String,
    /// Internal resolution for the GPU renderer (1-4).
    scale: u32,
    /// Recent GPU renders at internal resolution: (frame buffer address,
    /// native width, height, scale, pixels).
    hires: Vec<bus::HiRes>,
    /// The hi-res render `framebuffer` shows (its frame buffer address
    /// in `hires`, and the size shown), when the scan-out is one.
    shown: Option<(u32, usize, usize)>,
    /// The frame buffer address of the newest collected render.
    newest: Option<u32>,
    /// Replaced internal-resolution pictures someone else still holds
    /// (`recycle`).
    retired: Vec<std::sync::Arc<Vec<u32>>>,
    /// Vertical blanks since the last STARTRENDER.
    render_age: u32,
    /// Never wait for the GPU at the vertical blank (`set_lazy_present`).
    lazy_present: bool,
    /// The native picture's size at the last vertical blank.
    pic: (usize, usize),
    /// Host time per part (`take_profile`).
    pub prof: Profile,
    /// The real boot ROM, when the machine starts through it.
    boot_rom: Option<std::sync::Arc<Vec<u8>>>,
    /// Debug: (SH-4 clock at STARTRENDER, clocks to its end interrupt,
    /// FB_W_SOF1, PARAM_BASE) of the last renders (up to 64; the caller
    /// drains it), and the clock of the last vertical blank.
    pub render_log: Vec<(u64, u64, u32, u32)>,
    pub vblank_at: u64,
}

impl Dreamcast {
    /// Open a disc image and run the built-in start-up.
    pub fn load(path: &Path) -> Result<Dreamcast, String> {
        let disc = disc::Disc::open(path)?;
        Self::with_disc(disc)
    }

    pub fn with_disc(disc: disc::Disc) -> Result<Dreamcast, String> {
        Self::start(disc, None)
    }

    /// Open a disc image and start it through the real BIOS (boot ROM +
    /// flash); the built-in start-up is not used.
    pub fn load_with_bios(path: &Path, bios: bios::Bios) -> Result<Dreamcast, String> {
        let disc = disc::Disc::open(path)?;
        Self::start(disc, Some(bios))
    }

    pub fn with_disc_and_bios(disc: disc::Disc, bios: bios::Bios) -> Result<Dreamcast, String> {
        Self::start(disc, Some(bios))
    }

    fn start(mut disc: disc::Disc, bios: Option<bios::Bios>) -> Result<Dreamcast, String> {
        let ip = disc.ip_bin().ok_or("the disc has no bootstrap (IP.BIN)")?;
        let title = String::from_utf8_lossy(&ip[0x80..0x100]).trim().to_string();
        let product = String::from_utf8_lossy(&ip[0x40..0x4A]).trim().to_string();
        let mut sys = Sys::new();
        let cd = !disc.gd;
        sys.gd.disc = Some(disc);
        let mut cpu = Sh4::new();
        cpu.set_jit(!forced_interpreter());
        let mut hle = hle::Hle::default();
        let boot_rom = match bios {
            Some(b) => {
                // The boot ROM starts at the reset vector (0xA0000000)
                // and does everything itself.
                sys.rom = b.boot.clone();
                sys.flash = b.flash;
                sys.bios_mode = true;
                // Games of every region boot (the console's own region
                // check sees a bootstrap made for all of them).
                sys.gd.region_free = true;
                // Rebuilt CDs can rely on progressive output (Soul
                // Calibur's interlaced picture is vertically clipped).
                sys.cable = if cd && hle::supports_vga(&ip) { bus::CABLE_VGA } else { bus::CABLE_RGB };
                Some(std::sync::Arc::new(b.boot))
            }
            None => {
                hle.boot(&mut cpu, &mut sys)?;
                None
            }
        };
        Self::assemble(cpu, sys, hle, title, product, boot_rom)
    }

    /// A protected data port requires a decryption device absent on
    /// plain ROM boards. Let the host explain an unsupported board.
    pub fn cartridge_error(&self) -> Option<String> {
        self.sys.protected_read.then(|| format!(
            "{} uses an unknown NAOMI cartridge key or unsupported security stream.",
            self.title
        ))
    }

    pub fn from_cart(cart: arcade::Cart) -> Result<Self, String> {
        let mut sys = Sys::new();
        let mut cpu = Sh4::new();
        cpu.set_jit(!forced_interpreter());
        let mut hle = hle::Hle::default();
        sys.cable = bus::CABLE_VGA;
        sys.flash = hle::build_flash(hle::Region::Japan, false);
        hle.setup(&mut cpu, &mut sys, true);
        sys.flash.fill(0xff);
        sys.maple.vmu.fill(None);
        sys.aica.wave.resize(8 << 20, 0);
        if cart.board == arcade::Board::Naomi {
            sys.ram.expand();
            sys.vram.expand();
            sys.maple.bridge = Some(Default::default());
            // Board identity fields read by the application at power-on.
            let maker = b"COPYRIGHT (C)SEGA ENTERPRISES,LTD.\01998 All rights reserved by SEGA ENTERPRISES,LTD.\0";
            sys.rom[0x1ffd00..0x1ffd60].fill(0xff);
            sys.rom[0x1ffd00..0x1ffd00 + maker.len()].copy_from_slice(maker);
            sys.rom[0x1ffd60..0x1ffd6e].copy_from_slice(b"NAOMI BOOT ROM");
            // External IRQ n has a callback at VBR + 0x200 + 4*n.
            // Save PR, MAC and volatile registers, call the handler and RTE.
            let mut ops = vec![0x4f22u16, 0x4f02, 0x4f12];
            for r in 0..8 { ops.push(0x2f06 | r << 4); }
            // INTEVT = 0x200 + n*32. Load the pointer at 0x1c0 + INTEVT/8.
            ops.extend([0xd00c, 0x6002, 0x4009, 0x4001, 0xd10b, 0x001e, 0x400b, 9]);
            for r in (0..8).rev() { ops.push(0x60f6 | r << 8); }
            ops.extend([0x4f16, 0x4f06, 0x4f26, 0x002b, 9]);
            for (i, op) in ops.iter().enumerate() {
                sys.write_bytes(0x0c00_0600 + i as u32*2, &op.to_le_bytes());
            }
            sys.ram_write32(0x0c00_0648, 0xff00_0028);
            sys.ram_write32(0x0c00_064c, 0x0c00_01c0);
            // Game startup copies the arcade service table to AC018000.
            for i in 0..32 {
                let entry = hle::STUB_BASE + 0x100 + i * 4;
                sys.ram_write32(0x0c01_8000 + i * 4, entry);
                sys.ram_write32(entry, 0x0009_0001 | ((0x40 + i) << 4));
            }
        }
        let (title, pc) = cart.boot(&mut sys)?;
        cpu.pc = pc;
        let product = format!("{:?}-{:016x}", cart.board, cart.id);
        sys.cart = Some(cart);
        Self::assemble(cpu, sys, hle, title, product, None)
    }

    fn assemble(cpu: Sh4, sys: Sys, hle: hle::Hle, title: String, product: String,
                boot_rom: Option<std::sync::Arc<Vec<u8>>>) -> Result<Self, String> {
        let mut dc = Dreamcast {
            cpu,
            sys,
            hle,
            next_line: 0,
            frames: 0,
            out: vec![0; 640 * 480],
            out_w: 640,
            out_h: 480,
            title,
            product,
            vblanks: 0,
            want_gpu: true,
            gpu_note: String::new(),
            scale: 1,
            hires: Vec::new(),
            shown: None,
            newest: None,
            retired: Vec::new(),
            render_age: 0,
            lazy_present: false,
            pic: (0, 0),
            prof: Profile::default(),
            boot_rom,
            render_log: Vec::new(),
            vblank_at: 0,
        };
        dc.next_line = dc.sys.pvr.line_cycles();
        Ok(dc)
    }

    /// Started through the real BIOS.
    /// Region-free discs (real BIOS: on by default): the drive serves
    /// the bootstrap's region marks as made for every region, so the boot
    /// ROM starts discs of any region. The built-in start-up never checks
    /// the region (its flash follows the disc).
    pub fn set_region_free(&mut self, on: bool) {
        self.sys.gd.region_free = on;
    }

    pub fn region_free(&self) -> bool {
        self.sys.gd.region_free
    }

    pub fn bios_mode(&self) -> bool {
        self.boot_rom.is_some()
    }

    /// The flash contents (the real BIOS writes its settings there; the
    /// caller keeps them in the user's own copy).
    pub fn flash(&self) -> &[u8] {
        &self.sys.flash
    }

    /// The flash changed since the last call.
    pub fn take_flash_dirty(&mut self) -> bool {
        std::mem::take(&mut self.sys.flash_dirty)
    }

    pub fn title(&self) -> &str {
        &self.title
    }

    pub fn frame_count(&self) -> u64 {
        self.frames
    }

    pub fn refresh_rate(&self) -> f64 {
        self.sys.pvr.refresh_rate()
    }

    pub fn set_inputs(&mut self, i: Inputs) {
        self.sys.maple.pads = i.pads;
    }

    /// The picture: 0x00RRGGBB, usually 640 x 480; present at 4:3.
    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        if let Some((sof, w, h)) = self.shown
            && let Some(x) = self.hires.iter().find(|x| x.0 == sof)
        {
            return (&x.4[..w * h], w, h);
        }
        (&self.out, self.out_w, self.out_h)
    }

    /// The picture as `framebuffer` gives it, without copying it, when
    /// it is an internal-resolution render: the pixels are the first
    /// w * h of the buffer. Give the buffer up (drop it) soon: the
    /// renderer takes it back for a later frame when nobody else holds
    /// it.
    pub fn framebuffer_shared(&self) -> Option<(std::sync::Arc<Vec<u32>>, usize, usize)> {
        let (sof, w, h) = self.shown?;
        let x = self.hires.iter().find(|x| x.0 == sof)?;
        Some((x.4.clone(), w, h))
    }

    #[cfg(feature = "host-gpu")]
    pub fn display_buffer(&self) -> Option<(std::sync::Arc<wgpu::Buffer>, usize, usize)> {
        let (sof, w, h) = self.shown?;
        let x = self.hires.iter().find(|x| x.0 == sof)?;
        let crate::Picture::Gpu(frame) = &x.4 else { return None };
        Some((frame.buffer.clone(), w, h))
    }

    /// How the GPU renderer's picture reaches `framebuffer`. Off (the
    /// default): the vertical blank that scans a render waits for it, so
    /// the picture is always the frame just drawn (tools, tests). On:
    /// the vertical blank never waits; `refresh_picture` shows the
    /// render once the GPU is done with it and the previous picture
    /// stays up until then. A front end that sleeps between frames gives
    /// the GPU that time for free: the machine's own time no longer
    /// grows with the internal resolution. Emulation is the same either
    /// way (the native picture reaches VRAM through `Sys::fb_hold`).
    pub fn set_lazy_present(&mut self, on: bool) {
        self.lazy_present = on;
    }

    /// With lazy presentation: take the render in flight if the GPU has
    /// finished it (never waits) and show it. Call it right before
    /// `framebuffer`.
    pub fn refresh_picture(&mut self) {
        #[cfg(feature = "host-gpu")]
        if self.sys.fb_flight.is_some() && self.sys.gpu.as_mut().is_some_and(|g| g.ready()) {
            self.collect_render();
            let (w, h) = self.pic;
            self.present_hires(w, h);
        }
    }

    /// The system language games read (`hle::LANG_*`: 0 Japanese, 1
    /// English, 2 German, 3 French, 4 Spanish, 5 Italian), patched into
    /// the flash in memory (not marked as written: a front end's saved
    /// copy keeps the user's own setting unless the program stores the
    /// block itself). Built-in start-up: the factory byte and the settings
    /// block (English by default). Real BIOS: the settings block only, the
    /// console's factory data stay. Call it before the first frame.
    pub fn set_language(&mut self, lang: u8) -> bool {
        let factory = self.boot_rom.is_none();
        hle::set_flash_language(&mut self.sys.flash, lang, factory)
    }

    /// Set the console's clock (seconds since 1950-01-01 00:00, local
    /// time as the console keeps it). It runs on in emulated time only.
    /// Power-on default: `aica::POWER_ON_CLOCK` (2000-01-01) — the core
    /// never reads the host's clock, so a machine's run depends on its
    /// inputs only. A front end passes the local time once per session
    /// (plus the user's own offset, if the BIOS set the clock earlier).
    pub fn set_clock(&mut self, secs_1950: u32) {
        self.sys.aica.rtc = secs_1950;
    }

    /// The console's clock (seconds since 1950-01-01).
    pub fn clock(&self) -> u32 {
        self.sys.aica.rtc
    }

    /// The program set the clock since the last call (the BIOS's date
    /// screen): the front end keeps the offset to the host's time.
    pub fn take_clock_set(&mut self) -> bool {
        std::mem::take(&mut self.sys.aica.rtc_set)
    }

    /// Interleaved stereo samples at `AUDIO_HZ`.
    pub fn take_audio(&mut self) -> Vec<i16> {
        std::mem::take(&mut self.sys.aica.audio)
    }

    /// The Visual Memory in port A (128 KiB raw image).
    pub fn nvram(&self) -> Option<Vec<u8>> {
        self.sys.maple.vmu[0].clone()
    }

    pub fn set_nvram(&mut self, data: &[u8]) {
        if data.len() == maple::VMU_SIZE {
            self.sys.maple.vmu[0] = Some(data.to_vec());
        }
    }

    pub fn take_nvram_dirty(&mut self) -> bool {
        std::mem::take(&mut self.sys.maple.vmu_dirty)
    }

    /// Change the disc (multi-disc games): the drive's lid opens, the
    /// new disc is in when it closes 1.5 emulated seconds later, and the
    /// program finds it the way it finds any disc change (drive status
    /// "open", then the new disc's type and table of contents).
    pub fn change_disc(&mut self, path: &Path) -> Result<(), String> {
        let disc = disc::Disc::open(path)?;
        let now = self.cpu.cycles;
        self.sys.gd.change_disc(Some(disc), now);
        Ok(())
    }

    /// The program left through the system "exit" call (a soft reset to
    /// the console's menu): with the built-in start-up there is no menu,
    /// a front end restarts the disc (`reset`).
    pub fn exited(&self) -> bool {
        self.hle.exited
    }

    /// Give the built-in start-up the user's saved flash (128 KiB, as
    /// `flash` returned it in an earlier session): the settings games
    /// keep there carry over. The factory block stays the one made for
    /// this disc's region. Call it before the first frame.
    pub fn set_user_flash(&mut self, data: &[u8]) {
        if self.boot_rom.is_some() || data.len() != self.sys.flash.len() {
            return;
        }
        if self.sys.cart.is_some() {
            self.sys.flash.copy_from_slice(data);
            return;
        }
        let (off, size) = hle::FLASH_PARTS[0];
        let factory = self.sys.flash[off as usize..(off + size) as usize].to_vec();
        self.sys.flash.copy_from_slice(data);
        self.sys.flash[off as usize..(off + size) as usize].copy_from_slice(&factory);
    }

    /// Reset: the program starts over from the disc.
    pub fn reset(&mut self) {
        if let Some(cart) = self.sys.cart.clone() {
            if let Ok(mut fresh) = Self::from_cart(cart) {
                fresh.sys.aica.rtc = self.sys.aica.rtc;
                fresh.sys.flash.clone_from(&self.sys.flash);
                fresh.sys.flash_dirty = self.sys.flash_dirty;
                *self = fresh;
            }
            return;
        }
        let disc = self.sys.gd.disc.take();
        let vmu = self.sys.maple.vmu.clone();
        let bios = self.boot_rom.as_ref().map(|b| bios::Bios {
            boot: b.to_vec(),
            flash: self.sys.flash.clone(),
        });
        let flash = self.sys.flash.clone();
        let clock = self.sys.aica.rtc;
        if let Some(d) = disc
            && let Ok(mut fresh) = Dreamcast::start(d, bios)
        {
            fresh.sys.maple.vmu = vmu;
            fresh.set_user_flash(&flash);
            // The clock is battery-backed: it runs on across a reset
            // (and a reset never reads the host's clock).
            fresh.sys.aica.rtc = clock;
            *self = fresh;
        }
    }

    /// Run one field (to the next vertical blank).
    pub fn run_frame(&mut self) {
        let t_frame = std::time::Instant::now();
        let target = self.vblanks + 1;
        self.run_while(|d| d.vblanks < target);
        self.frames += 1;
        self.prof.frames += 1;
        self.prof.total += ns(t_frame);
    }

    /// Run about `clocks` SH-4 clocks (debugging: comparing engines in
    /// small steps); stops at the first scheduler step past the time.
    pub fn run_clocks(&mut self, clocks: u64) {
        let target = self.cpu.cycles + clocks;
        self.run_while(|d| d.cpu.cycles < target);
    }

    fn run_while(&mut self, more: impl Fn(&Dreamcast) -> bool) {
        let mut guard = 0u32;
        while more(self) && guard < 2_000_000 {
            guard += 1;
            let until = self.next_line.min(self.sys.next_event());
            if self.cpu.cycles < until {
                let t = std::time::Instant::now();
                self.cpu.run(&mut self.sys, until);
                self.prof.sh4 += ns(t);
            }
            if self.sys.bios_mode && self.sys.hle_base == u32::MAX && self.sys.gd.reads > 16 {
                // The CD loader runs in high RAM while its drive request
                // is still active. Wait for the second bootstrap or the
                // first 16 KiB of the loaded program before taking over.
                let cd = self.sys.gd.disc.as_ref().is_some_and(|d| !d.gd);
                let end = if cd { 0x0C01_4000 } else { 0x0D00_0000 };
                if (0x0C00_B800..end).contains(&(self.cpu.pc & 0x1FFF_FFFF)) {
                    hle::handoff_drive(&mut self.sys);
                }
            }
            self.sys.now = self.cpu.cycles;
            if let Some((pc, op)) = self.sys.trap.take() {
                self.hle.call(&mut self.cpu, &mut self.sys, pc, op);
            }
            if self.sys.ch2_pending {
                self.sys.ch2_pending = false;
                self.ch2_dma();
            }
            if self.sys.render_pending {
                self.sys.render_pending = false;
                self.render();
            }
            self.sys.run_events();
            while self.cpu.cycles >= self.next_line {
                self.line_event();
            }
            let t = std::time::Instant::now();
            self.feed_cdda();
            self.sys.aica.sync(self.cpu.cycles);
            self.prof.aica += ns(t);
            let snd = self.sys.aica.mc_irq;
            self.sys.set_ext(holly::ext::AICA, snd);
            let irl = self.sys.intc.irl();
            self.cpu.set_irl(irl);
            self.cpu.sync_onchip();
        }
    }

    /// The host time spent since the last call.
    pub fn take_profile(&mut self) -> Profile {
        std::mem::take(&mut self.prof)
    }

    /// Keep CD audio flowing into the AICA's digital audio input while
    /// the drive plays (75 sectors of 588 stereo samples per second).
    fn feed_cdda(&mut self) {
        let want = ((self.cpu.cycles.saturating_sub(self.sys.aica.synced)) / aica::SH4_PER_SAMPLE)
            as usize
            + 1;
        let gd = &mut self.sys.gd;
        let mut sector = [0u8; 2352];
        while self.sys.aica.cdda.len() < want && gd.cdda.playing && !gd.cdda.paused {
            let c = gd.cdda;
            if c.fad >= c.end {
                if c.repeat > 0 {
                    if c.repeat < 15 {
                        gd.cdda.repeat -= 1;
                    }
                    gd.cdda.fad = c.start;
                    continue;
                }
                gd.cdda.playing = false;
                break;
            }
            let ok = gd
                .disc
                .as_mut()
                .is_some_and(|d| d.read_raw(c.fad.saturating_sub(disc::FAD_OFFSET), &mut sector));
            if !ok {
                sector.fill(0);
            }
            for s in sector.chunks_exact(4) {
                self.sys.aica.cdda.push_back((
                    i16::from_le_bytes([s[0], s[1]]),
                    i16::from_le_bytes([s[2], s[3]]),
                ));
            }
            gd.cdda.fad += 1;
            gd.head = gd.cdda.fad;
        }
    }

    /// CH2 DMA: the SH-4's DMAC channel 2 reads system memory, the
    /// system ASIC writes it to the TA / texture path.
    fn ch2_dma(&mut self) {
        use aruangen_sh4::Bus;
        let d = self.cpu.oc.dma[2];
        let len = self.sys.sb(SB_C2DLEN);
        let dst = self.sys.sb(SB_C2DSTAT);
        let src = d.sar & 0x1FFF_FFFF;
        let fifo = matches!((dst >> 24) & 0x1F, 0x10 | 0x12) && (dst >> 23) & 3 == 0;
        let mut blk = [0u32; 8];
        for off in (0..len).step_by(32) {
            for (k, w) in blk.iter_mut().enumerate() {
                *w = self.sys.read32(src + off + k as u32 * 4);
            }
            let to = if fifo { dst } else { dst + off };
            self.sys.write_burst(to & 0x1FFF_FFFF, &blk);
        }
        if !fifo {
            self.sys.sb_set(SB_C2DSTAT, dst + len);
        }
        self.sys.sb_set(SB_C2DLEN, 0);
        self.sys.sb_set(SB_C2DST, 0);
        self.cpu.oc.dma_done(2, d.sar.wrapping_add(len), d.dar);
        self.sys
            .schedule(len as u64 / 8 + 200, Ev::Irq(nrm::CH2_DMA));
    }

    /// Choose the renderer: the GPU (default; falls back to software
    /// when no adapter / device works or `AES_DC_RENDERER=software`) or
    /// the software reference.
    pub fn set_renderer_gpu(&mut self, on: bool) {
        self.want_gpu = on;
        #[cfg(feature = "host-gpu")]
        if !on {
            self.sys.gpu = None;
        }
        self.hires.clear();
    }

    /// Run the SH-4 through the recompiler (default) or the interpreter;
    /// returns whether the recompiler is in use.
    pub fn set_jit(&mut self, on: bool) -> bool {
        self.cpu.set_jit(on)
    }

    /// True while the SH-4 runs compiled code.
    pub fn jit_active(&self) -> bool {
        self.cpu.jit_on
    }

    /// True while renders run on the GPU.
    pub fn gpu_active(&self) -> bool {
        #[cfg(feature = "host-gpu")]
        {
            self.sys.gpu.is_some()
        }
        #[cfg(not(feature = "host-gpu"))]
        {
            false
        }
    }

    /// Internal resolution of the GPU renderer (1-4, the native size
    /// times this); the software renderer draws at 1x.
    pub fn set_scale(&mut self, k: u32) {
        self.scale = k.clamp(1, 4);
        #[cfg(feature = "host-gpu")]
        if let Some(g) = &mut self.sys.gpu {
            g.set_scale(self.scale);
        }
    }

    /// The scale renders use now.
    pub fn active_scale(&self) -> u32 {
        if self.gpu_active() { self.scale } else { 1 }
    }

    /// Start a render on the GPU (opened on first use); the lists come
    /// back when the software renderer must draw them.
    #[cfg(feature = "host-gpu")]
    fn gpu_render(&mut self, lists: pvr::ta::Lists) -> Option<pvr::ta::Lists> {
        if !self.want_gpu {
            return Some(lists);
        }
        if self.sys.gpu.is_none() && self.gpu_note.is_empty() {
            // The front end's warm-up thread is still opening the device:
            // this frame is drawn in software instead of waiting for it
            // (0.4-0.6 s at the first render of a session).
            if self.lazy_present && pvr::gpu::warming() {
                return Some(lists);
            }
            match pvr::gpu::Gpu::open() {
                Ok(mut g) => {
                    g.set_scale(self.scale);
                    self.sys.gpu = Some(g);
                }
                Err(e) => self.gpu_note = e,
            }
        }
        let Some(g) = &mut self.sys.gpu else {
            return Some(lists);
        };
        let setup = pvr::soft::region_setup(&self.sys.pvr, &self.sys.vram);
        if g.submit(&self.sys.pvr, &self.sys.vram, lists, &setup) {
            let fb = pvr::soft::FbTarget::of(&self.sys.pvr);
            self.sys.pvr.last_render = Some((fb.sof, setup.w as u32, setup.h as u32));
            self.sys.fb_started(fb, setup.w, setup.h);
            return None;
        }
        // (The device failed with the lists already handed over: this
        // frame is not drawn, the next ones are the software renderer's.)
        self.gpu_failed(None);
        None
    }

    #[cfg(feature = "host-gpu")]
    fn gpu_failed(&mut self, g: Option<String>) {
        let e = g
            .or_else(|| self.sys.gpu.as_ref().and_then(|g| g.error()))
            .unwrap_or_else(|| "GPU render failed".into());
        self.gpu_note = e;
        self.sys.gpu = None;
        self.hires.clear();
        self.shown = None;
        self.newest = None;
        self.sys.fb_flight = None;
        self.sys.fb_stash.clear();
        self.sys.fb_done.clear();
        self.sys.fb_dirty.clear();
        self.sys.fb_failed = false;
    }

    /// Wait for the GPU render in flight and take its pictures
    /// (`Sys::fb_collect`); the internal-resolution ones go on the list
    /// the video output shows from.
    fn collect_render(&mut self) {
        self.reclaim();
        if self.sys.fb_flight.is_some() {
            let t = std::time::Instant::now();
            let wait = self.sys.fb_collect();
            self.prof.render_gpu += wait;
            self.prof.render_cpu += ns(t).saturating_sub(wait);
        }
        self.collect_render_lists();
    }

    /// What `Sys::fb_collect` left for the machine: finished pictures to
    /// show, frame buffers that no longer match theirs, a failed GPU.
    fn collect_render_lists(&mut self) {
        self.reclaim();
        #[cfg(feature = "host-gpu")]
        if std::mem::take(&mut self.sys.fb_failed) {
            self.gpu_failed(None);
        }
        for (sof, w, h, k, hi) in std::mem::take(&mut self.sys.fb_done) {
            self.drop_hires(sof);
            self.newest = Some(sof);
            self.hires.push((sof, w, h, k, hi));
            if self.hires.len() > 3 {
                let old = self.hires.remove(0);
                self.recycle(old.4);
                if self.shown.is_some_and(|s| s.0 == old.0) {
                    self.shown = None;
                }
            }
        }
        // A frame buffer the program drew into after rendering to it
        // (2D over 3D, by the CPU): the video output shows what VRAM
        // holds, not the bare render.
        for sof in std::mem::take(&mut self.sys.fb_dirty) {
            self.drop_hires(sof);
        }
    }

    /// Hand a picture buffer back to the renderer — now, or once the
    /// front end's presenter has let go of it (`retired`). A buffer that
    /// is simply dropped is allocated again for the next frame: 20 MB of
    /// fresh pages at 4x, 5-7 ms of page faults per frame (Marvel vs.
    /// Capcom 2 renders to one frame buffer, so the picture it replaces
    /// is always the one still being presented).
    fn recycle(&mut self, pic: crate::Picture) {
        let px = match pic {
            crate::Picture::Cpu(px) => px,
            #[cfg(feature = "host-gpu")]
            crate::Picture::Gpu(_) => return,
        };
        self.retired.push(px);
        self.reclaim();
    }

    /// Give the retired picture buffers nobody holds any more back to
    /// the renderer.
    fn reclaim(&mut self) {
        let mut i = 0;
        while i < self.retired.len() {
            if std::sync::Arc::strong_count(&self.retired[i]) == 1 {
                let px = self.retired.swap_remove(i);
                #[cfg(feature = "host-gpu")]
                if let (Some(g), Ok(v)) = (&mut self.sys.gpu, std::sync::Arc::try_unwrap(px)) {
                    g.recycle(v);
                }
                #[cfg(not(feature = "host-gpu"))]
                drop(px);
            } else {
                i += 1;
            }
        }
        if self.retired.len() > 4 {
            self.retired.remove(0);
        }
    }

    /// Forget the hi-res picture of frame buffer `sof`.
    fn drop_hires(&mut self, sof: u32) {
        if let Some(i) = self.hires.iter().position(|h| h.0 == sof) {
            let old = self.hires.remove(i);
            self.recycle(old.4);
            if self.shown.is_some_and(|s| s.0 == sof) {
                self.shown = None;
            }
            if self.newest == Some(sof) {
                self.newest = None;
            }
        }
    }

    /// Emulated time from STARTRENDER to the end-of-render interrupts:
    /// a fixed part plus one per triangle of the list set (an estimate
    /// of the ISP / TSP work; renders take milliseconds on hardware,
    /// which is also the time the host GPU gets to draw before the
    /// picture is collected).
    fn render_cycles(lists: &pvr::ta::Lists) -> u64 {
        let verts: usize = lists.lists.iter().map(|l| l.verts.len()).sum();
        (200_000 + 40 * verts as u64).min(1_200_000)
    }

    /// Store the held frame buffer pictures the textures of `lists`
    /// read from (a render used as a texture).
    fn flush_fb_for(&mut self, lists: &pvr::ta::Lists) {
        if self.sys.fb_stash.is_empty() {
            return;
        }
        let mut spans = Vec::new();
        let pvr = &self.sys.pvr;
        for l in &lists.lists {
            for p in &l.polys {
                if p.kind == pvr::ta::Kind::Volume || p.isp & (1 << 25) == 0 {
                    continue;
                }
                for set in 0..if p.two_volume { 2 } else { 1 } {
                    let k = pvr::tex::TexKey::new(pvr, p.tex[set], p.tsp[set]);
                    let a = k.addr() & (self.sys.vram.len() - 1);
                    spans.push((a, a + k.span()));
                }
            }
        }
        for (lo, hi) in spans {
            if self.sys.fb_stash.is_empty() {
                break;
            }
            self.sys.fb_flush_range(bus::FbRange::bytes(lo, hi - lo), false);
        }
    }

    /// STARTRENDER: draw the list set named by PARAM_BASE.
    fn render(&mut self) {
        self.collect_render();
        self.render_age = 0;
        let t = std::time::Instant::now();
        let base = self.sys.pvr.get(pr::PARAM_BASE);
        let lists = self.sys.pvr.ta.take_for_render(base);
        self.flush_fb_for(&lists);
        let delay = Self::render_cycles(&lists);
        #[cfg(feature = "host-gpu")]
        let lists = self.gpu_render(lists);
        #[cfg(not(feature = "host-gpu"))]
        let lists = Some(lists);
        if let Some(lists) = lists {
            self.collect_render();
            self.sys.fb_flush();
            pvr::soft::render(&mut self.sys.pvr, &mut self.sys.vram, &lists);
            let sof = self.sys.pvr.get(pr::FB_W_SOF1);
            self.drop_hires(sof);
        }
        self.sys.pvr.renders += 1;
        self.prof.renders += 1;
        if self.render_log.len() < 64 {
            let p = &self.sys.pvr;
            self.render_log
                .push((self.cpu.cycles, delay, p.get(pr::FB_W_SOF1), p.get(pr::PARAM_BASE)));
        }
        self.prof.render_cpu += ns(t);
        self.sys.schedule(
            delay,
            Ev::Irq(nrm::RENDER_ISP | nrm::RENDER_TSP | nrm::RENDER_VIDEO),
        );
    }

    /// The end of a line: counters, blanking interrupts, the picture.
    fn line_event(&mut self) {
        let p = &mut self.sys.pvr;
        self.next_line += p.line_cycles();
        p.line += 1;
        if p.line >= p.lines() {
            p.line = 0;
            p.field = p.field.wrapping_add(1);
        }
        let line = p.line;
        let vi = p.get(pr::SPG_VBLANK_INT);
        let hi = p.get(pr::SPG_HBLANK_INT);
        let mut bits = 0;
        if line == vi & 0x3FF {
            bits |= nrm::VBLANK_IN;
        }
        if line == (vi >> 16) & 0x3FF {
            bits |= nrm::VBLANK_OUT;
        }
        let comp = hi & 0x3FF;
        let hit = match (hi >> 12) & 3 {
            0 => line == comp,
            1 => comp != 0 && line % comp == 0,
            _ => true,
        };
        if hit {
            bits |= nrm::HBLANK;
        }
        if bits != 0 {
            self.sys.raise(bits);
        }
        if bits & nrm::VBLANK_IN != 0 {
            self.vblanks += 1;
            self.vblank_at = self.cpu.cycles;
            // Maple DMA started by the vertical blank.
            if self.sys.sb(SB_MDTSEL) & 1 != 0 && self.sys.sb(SB_MDEN) & 1 != 0 {
                let start = self.sys.sb(SB_MDSTAR);
                self.sys.sb_set(SB_MDST, 1);
                let t = self.sys.maple.dma(&mut self.sys.ram, start & 0x1FFF_FFE0);
                self.sys.schedule(t, Ev::MapleDone);
            }
            let t = std::time::Instant::now();
            // A render two vertical blanks old is taken for good (the
            // GPU finished it long ago).
            self.render_age = self.render_age.saturating_add(1);
            if self.render_age >= 2 {
                self.collect_render();
            }
            let p = &self.sys.pvr;
            let scanned = self.sys.fb_flight.as_ref().is_some_and(|(fb, _)| {
                fb.sof == p.get(pr::FB_R_SOF1) || fb.sof == p.get(pr::FB_R_SOF2)
            });
            if scanned && !self.lazy_present {
                self.collect_render();
            }
            let held = scanned && self.lazy_present;
            if !self.sys.fb_dirty.is_empty() {
                self.collect_render_lists();
            }
            let (w, h) = self.sys.pvr.picture_size();
            self.pic = (w, h);
            if held {
                // The render the video output asks for is still with the
                // GPU: the newest finished one stays up (`refresh_picture`
                // brings this one).
                match self.newest {
                    Some(sof) => self.present_sof(sof, w, h),
                    None => self.shown = None,
                }
            } else {
                self.present_hires(w, h);
            }
            if self.shown.is_none() && !(held && self.out_w * self.out_h != 0) {
                // No internal-resolution picture for this scan-out: the
                // frame buffer itself (the held one stored first).
                if !held {
                    self.collect_render();
                    self.sys.fb_flush();
                }
                let (w, h) = self.sys.pvr.picture(&self.sys.vram, &mut self.out);
                self.out_w = w;
                self.out_h = h;
                // (A render narrower than the scan-out is copied into
                // `out` by `present_hires`: after the native picture.)
                self.present_hires(w, h);
            }
            self.prof.picture += ns(t);
        }
    }

    /// Show the internal-resolution render when the video output scans
    /// the buffer it went to (same size as the native picture): no copy
    /// when its rows line up, `framebuffer` hands out the render itself.
    fn present_hires(&mut self, w: usize, h: usize) {
        let sof = self.sys.pvr.get(pr::FB_R_SOF1);
        self.present_sof(sof, w, h);
    }

    /// Show the internal-resolution render that went to frame buffer
    /// `sof`, if there is one that fits a w x h native picture.
    fn present_sof(&mut self, sof: u32, w: usize, h: usize) {
        self.shown = None;
        let p = &self.sys.pvr;
        if p.get(pr::FB_R_CTRL) & 1 == 0 || p.blanked() {
            return;
        }
        let Some(i) = self.hires.iter().position(|x| x.0 == sof) else {
            return;
        };
        let (_, rw, rh, k, ref px) = self.hires[i];
        let k = k as usize;
        if rw < w || rh < h {
            return;
        }
        let (ow, oh) = (w * k, h * k);
        if rw == w {
            self.shown = Some((sof, ow, oh));
            return;
        }
        self.out.clear();
        self.out.reserve(ow * oh);
        for y in 0..oh {
            self.out.extend_from_slice(&px[y * rw * k..y * rw * k + ow]);
        }
        self.out_w = ow;
        self.out_h = oh;
    }

    /// A savestate; it carries the frame on screen.
    pub fn save_state(&mut self) -> Vec<u8> {
        self.capture_state().finish()
    }

    /// Take a coherent snapshot at a frame boundary. The caller can
    /// encode its picture and finish the file on another thread.
    pub fn capture_state(&mut self) -> StateCapture {
        let flying = self.sys.fb_flight.is_some();
        self.collect_render();
        self.sys.fb_flush();
        if flying {
            // (With lazy presentation: the picture of the state is the
            // frame just drawn.)
            let (pw, ph) = self.pic;
            self.present_hires(pw, ph);
        }
        let mut w = Writer::new();
        // Main RAM, video RAM, wave RAM and room for device state.
        w.buf.reserve(27 * 1024 * 1024);
        w.buf.extend_from_slice(&self.state_tag());
        self.cpu.save(&mut w);
        self.sys.save(&mut w);
        self.hle.save(&mut w);
        w.u64(self.next_line);
        w.u64(self.frames);
        w.u64(self.vblanks);
        let (pixels, width, height) = self.framebuffer_shared().unwrap_or_else(|| {
            let (px, width, height) = self.framebuffer();
            (std::sync::Arc::new(px.to_vec()), width, height)
        });
        StateCapture { writer: w, pixels, width, height }
    }

}

pub struct StateCapture {
    writer: Writer,
    pixels: std::sync::Arc<Vec<u32>>,
    width: usize,
    height: usize,
}

impl StateCapture {
    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        (&self.pixels[..self.width * self.height], self.width, self.height)
    }

    pub fn finish(mut self) -> Vec<u8> {
        self.writer.u32(self.width as u32);
        self.writer.u32(self.height as u32);
        self.writer.u32s(&self.pixels[..self.width * self.height]);
        self.writer.buf
    }
}

impl Dreamcast {
    fn state_tag(&self) -> [u8; 8] {
        let mut tag = *STATE_MAGIC;
        if let Some(cart) = &self.sys.cart {
            tag[0] ^= 0x80;
            if cart.board == arcade::Board::Naomi {
                tag[7] = b'2';
            }
            tag[1..7].copy_from_slice(&cart.id.to_le_bytes()[..6]);
        }
        tag
    }

    /// Load a state; on a malformed one the machine is left as it was.
    pub fn load_state(&mut self, data: &[u8]) -> Result<(), String> {
        if data.len() < 8 || data[..8] != self.state_tag() {
            return Err("not a Dreamcast savestate".into());
        }
        let backup = self.save_state();
        let res = self.load_inner(&data[8..]);
        if res.is_ok() { self.sys.protected_read = false; }
        if res.is_err() {
            let _ = self.load_inner(&backup[8..]);
        }
        res
    }

    fn load_inner(&mut self, data: &[u8]) -> Result<(), String> {
        let mut r = Reader::new(data);
        self.cpu.load(&mut r)?;
        self.sys.load(&mut r)?;
        hle::restore_drive(&mut self.sys);
        self.hle.load(&mut r)?;
        self.next_line = r.u64()?;
        self.frames = r.u64()?;
        self.vblanks = r.u64()?;
        let w = r.u32()? as usize;
        let h = r.u32()? as usize;
        let out = r.u32s()?;
        if out.len() != w * h {
            return Err("savestate picture size mismatch".into());
        }
        self.out = out;
        self.out_w = w;
        self.out_h = h;
        self.shown = None;
        self.newest = None;
        self.render_age = 0;
        Ok(())
    }

    pub fn debug_report(&self) -> String {
        use std::fmt::Write;
        let c = &self.cpu;
        let s = &self.sys;
        let mut o = String::new();
        let _ = writeln!(
            o,
            "Dreamcast: {} [{}]  frame {}  cycles {}",
            self.title, self.product, self.frames, c.cycles
        );
        let _ = writeln!(
            o,
            "SH-4 PC {:08X} PR {:08X} SR {:08X} VBR {:08X} sleeping {}",
            c.pc, c.pr, c.sr, c.vbr, c.sleeping
        );
        for i in 0..4 {
            let _ = writeln!(
                o,
                "  R{:<2} {:08X}  R{:<2} {:08X}  R{:<2} {:08X}  R{:<2} {:08X}",
                i * 4,
                c.r[i * 4],
                i * 4 + 1,
                c.r[i * 4 + 1],
                i * 4 + 2,
                c.r[i * 4 + 2],
                i * 4 + 3,
                c.r[i * 4 + 3]
            );
        }
        if let Some((pc, op)) = c.illegal {
            let _ = writeln!(o, "  last illegal opcode {op:04X} at {pc:08X}");
        }
        let _ = writeln!(
            o,
            "Holly ISTNRM {:08X} ISTEXT {:08X} masks6 {:08X}/{:08X} masks4 {:08X} masks2 {:08X}  IRL {}",
            s.intc.nrm,
            s.intc.ext,
            s.intc.mask[2][0],
            s.intc.mask[2][1],
            s.intc.mask[1][0],
            s.intc.mask[0][0],
            s.intc.irl()
        );
        let p = &s.pvr;
        let _ = writeln!(
            o,
            "PVR FB_R_CTRL {:08X} VO_CONTROL {:08X} SOF1 {:08X} SIZE {:08X} SPG_CONTROL {:08X} LOAD {:08X} VBLANK {:08X} line {} renders {} TA params {}",
            p.get(pr::FB_R_CTRL),
            p.get(pr::VO_CONTROL),
            p.get(pr::FB_R_SOF1),
            p.get(pr::FB_R_SIZE),
            p.get(pr::SPG_CONTROL),
            p.get(pr::SPG_LOAD),
            p.get(pr::SPG_VBLANK),
            p.line,
            p.renders,
            p.ta.params
        );
        let _ = writeln!(
            o,
            "GD-ROM sectors read {}  Maple DMAs {}  system calls {}  unmapped {}",
            s.gd.reads, s.maple.dmas, self.hle.calls, s.unmapped
        );
        let n = std::env::var("HLELOG")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(12);
        if !self.hle.unknown.is_empty() {
            let _ = writeln!(o, "system calls without an answer: {}", self.hle.unknown.join("; "));
        }
        for l in self.hle.log.iter().rev().take(n).rev() {
            let _ = writeln!(o, "  {l}");
        }
        let a = &s.aica;
        let keyed = a.ch.iter().filter(|c| c.on).count();
        let _ = writeln!(
            o,
            "AICA ARM {} PC {:08X} CPSR {:08X}  channels on {}  samples {}  MCIEB {:04X} SCIEB {:04X}",
            if a.arm_running { "running" } else { "held" },
            a.arm.r[15],
            a.arm.cpsr,
            keyed,
            a.samples,
            u16::from_le_bytes([a.regs[0x28B4], a.regs[0x28B5]]),
            u16::from_le_bytes([a.regs[0x289C], a.regs[0x289D]])
        );
        if std::env::var_os("AICALOG").is_some() {
            for (i, ch) in a.ch.iter().enumerate().filter(|(_, c)| c.on) {
                let r = |k: usize| {
                    u16::from_le_bytes([a.regs[i * 0x80 + k * 4], a.regs[i * 0x80 + k * 4 + 1]])
                };
                let _ = writeln!(
                    o,
                    "  ch{i:02} r0 {:04X} sa {:04X} lsa {:04X} lea {:04X} env {:04X}/{:04X} pitch {:04X} lfo {:04X} tl/isel {:04X} send {:04X} q {:04X} flv {:04X} {:04X} {:04X} {:04X} {:04X} eg {:?} att {:.0}",
                    r(0), r(1), r(2), r(3), r(4), r(5), r(6), r(7), r(8), r(9), r(10), r(11), r(12), r(13), r(14), r(15), ch.eg, ch.att
                );
            }
            for k in 0..18 {
                let v = u16::from_le_bytes([a.regs[0x2000 + k * 4], a.regs[0x2001 + k * 4]]);
                if v != 0 {
                    let _ = write!(o, " efx{k}={v:04X}");
                }
            }
            let _ = writeln!(o, " master {:04X}", u16::from_le_bytes([a.regs[0x2800], a.regs[0x2801]]));
        }
        let _ = writeln!(o, "SH-4 idle clocks skipped {}", c.idle_skipped);
        let _ = writeln!(
            o,
            "YUV base {:08X} ctrl {:08X} macroblocks {}",
            p.get(pr::TA_YUV_TEX_BASE),
            p.get(pr::TA_YUV_TEX_CTRL),
            s.yuv.count
        );
        if std::env::var_os("TEXLOG").is_some() {
            let set = p.ta.sets.last().map(|x| &x.1).unwrap_or(&p.ta.cur);
            let mut seen = std::collections::HashSet::new();
            if std::env::var_os("VOLLOG").is_some() {
                let l = &set.lists[1];
                for p in l.polys.iter().take(400) {
                    let v = &l.verts[p.first as usize..(p.first + p.count) as usize];
                    let _ = write!(o, "  vol isp {:08X}:", p.isp);
                    for x in v {
                        let _ = write!(o, " ({:.2},{:.2},{:.4})", x.x, x.y, x.z);
                    }
                    let _ = writeln!(o);
                }
            }
            let _ = writeln!(
                o,
                "  PT_ALPHA_REF {:02X} PAL_RAM_CTRL {}",
                p.get(pr::PT_ALPHA_REF),
                p.get(pr::PAL_RAM_CTRL)
            );
            for (li, l) in set.lists.iter().enumerate() {
                let _ = writeln!(
                    o,
                    "  list {li}: {} polygons, {} vertices",
                    l.polys.len(),
                    l.verts.len()
                );
            }
            for (li, l) in set.lists.iter().enumerate() {
                for poly in &l.polys {
                    let all = std::env::var_os("POLYLOG").is_some();
                    if (all || poly.isp & (1 << 25) != 0)
                        && seen.insert((poly.tex[0], if all { poly.tsp[0] ^ poly.isp } else { poly.tsp[0] & 0x3F }))
                    {
                        let _ = write!(
                            o,
                            "  list {li} tex {:08X} tsp {:08X} isp {:08X} pcw {:08X} v0 base {:08X} offset {:08X}",
                            poly.tex[0],
                            poly.tsp[0],
                            poly.isp,
                            poly.pcw,
                            l.verts.get(poly.first as usize).map_or(0, |v| v.base),
                            l.verts.get(poly.first as usize).map_or(0, |v| v.offset)
                        );
                        if (poly.tex[0] >> 27) & 7 == 5 {
                            // 4-bit palette: the bank's 16 entries.
                            let bank = (poly.tex[0] >> 21) & 0x3F;
                            let _ = write!(o, " pal");
                            for k in 0..16 {
                                let e = p.get(pr::PALETTE + (bank * 16 + k) * 4);
                                let _ = write!(o, " {e:04X}");
                            }
                        }
                        let _ = writeln!(o);
                    }
                }
            }
        }
        for l in s
            .maple
            .log
            .iter()
            .take(if std::env::var_os("MAPLELOG").is_some() {
                40
            } else {
                0
            })
        {
            let _ = writeln!(o, "  maple: {l}");
        }
        if !s.serial.is_empty() {
            let t = String::from_utf8_lossy(&s.serial[s.serial.len().saturating_sub(400)..])
                .into_owned();
            let _ = writeln!(o, "serial: {t}");
        }
        o
    }

    /// Debug pictures: (name, width, height, pixels).
    pub fn debug_views(&self) -> Vec<(&'static str, usize, usize, Vec<u32>)> {
        let pal: Vec<u32> = (0..1024)
            .map(|i| self.sys.pvr.get(pr::PALETTE + i * 4) & 0xFF_FFFF)
            .collect();
        vec![("palette", 32, 32, pal)]
    }
}

#[cfg(test)]
mod tests;
