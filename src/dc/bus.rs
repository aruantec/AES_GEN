//! The Dreamcast's physical address space as the SH-4 sees it, the
//! system bus registers (0x005F6800-0x005F7FFF: DMA engines, Maple,
//! G1 / G2 buses, interrupts) and a small event scheduler for work
//! that completes later (DMA ends, render ends).

use aruan_snap::{Reader, Result, Writer};
use aruangen_sh4::Bus;

use super::aica::Aica;
use super::gdrom::Gdrom;
use super::holly::{Intc, nrm};
use super::maple::Maple;
use super::pvr::{self, Pvr, VramWrite, regs as pr};

pub const RAM_SIZE: usize = 16 << 20;
pub const ROM_SIZE: usize = 2 << 20;
pub const FLASH_SIZE: usize = 128 << 10;

/// Video cable types (port A bits 9-8).
pub const CABLE_VGA: u8 = 0;
pub const CABLE_RGB: u8 = 2;
pub const CABLE_COMPOSITE: u8 = 3;

/// Work that ends later.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ev {
    /// Raise these ISTNRM bits.
    Irq(u32),
    /// Maple DMA done.
    MapleDone,
    /// End of a G2 (AICA) DMA channel.
    G2Done(u8),
    /// The GD-ROM drive's next step.
    Gdrom,
}

// System bus register offsets (from 0x005F6800).
pub const SB_C2DSTAT: u32 = 0x000;
pub const SB_C2DLEN: u32 = 0x004;
pub const SB_C2DST: u32 = 0x008;
pub const SB_SDSTAW: u32 = 0x010;
pub const SB_SDBAAW: u32 = 0x014;
pub const SB_SDWLT: u32 = 0x018;
pub const SB_SDLAS: u32 = 0x01C;
pub const SB_SDST: u32 = 0x020;
pub const SB_LMMODE0: u32 = 0x084;
pub const SB_LMMODE1: u32 = 0x088;
pub const SB_FFST: u32 = 0x08C;
pub const SB_SBREV: u32 = 0x09C;
pub const SB_MDSTAR: u32 = 0x404;
pub const SB_MDTSEL: u32 = 0x410;
pub const SB_MDEN: u32 = 0x414;
pub const SB_MDST: u32 = 0x418;
pub const SB_GDST: u32 = 0xC18;
pub const SB_ADSTAG: u32 = 0x1000;
pub const SB_PDSTAP: u32 = 0x1400;
pub const SB_PDSTAR: u32 = 0x1404;
pub const SB_PDLEN: u32 = 0x1408;
pub const SB_PDDIR: u32 = 0x140C;
pub const SB_PDEN: u32 = 0x1414;
pub const SB_PDST: u32 = 0x1418;

/// `IOLOG=1`: system-bus register accesses on stderr (debugging).
fn io_log() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var_os("IOLOG").is_some())
}

/// The native picture of a GPU render that VRAM does not hold yet (see
/// `Sys::fb_hold`).
pub struct FbStash {
    pub fb: pvr::soft::FbTarget,
    px: Vec<u32>,
    w: usize,
    h: usize,
    /// The VRAM bytes the picture goes to.
    range: FbRange,
}

/// VRAM bytes a frame buffer can occupy: every byte lies in `lo .. hi`
/// and, when `bank` is 0 or 1, in the 32-bit words of that 4 MiB bank
/// only (the banks interleave word by word; 2 = both).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbRange {
    lo: usize,
    hi: usize,
    bank: u8,
}

impl FbRange {
    fn meets(&self, o: &FbRange) -> bool {
        self.lo < o.hi && o.lo < self.hi && (self.bank == o.bank || self.bank == 2 || o.bank == 2)
    }

    /// Bytes `i .. i + n` of VRAM, whichever bank.
    pub fn bytes(i: usize, n: usize) -> FbRange {
        // An access inside one 32-bit word touches one bank.
        let bank = if (i & 3) + n <= 4 {
            ((i >> 2) & 1) as u8
        } else {
            2
        };
        FbRange {
            lo: i,
            hi: i + n,
            bank,
        }
    }
}

/// A finished GPU render's internal-resolution picture, for the video
/// output: (frame buffer address, native width, height, scale, pixels).
pub type HiRes = (u32, usize, usize, u32, crate::Picture);

/// The VRAM bytes a render to `fb` of a w x h picture can store to
/// (the whole of VRAM when it wraps or leaves its bank).
fn fb_range(fb: &pvr::soft::FbTarget, w: usize, h: usize, mask: u32) -> FbRange {
    // The last byte: the last pixel of the last row (a range rounded up
    // to whole rows reached into the texture stored right behind the
    // frame buffer, and every frame using it stored the picture).
    let bpp = match fb.ctrl & 7 {
        0..=3 => 2,
        4 => 3,
        _ => 4,
    };
    let len = h.saturating_sub(1) as u64 * fb.stride as u64 + w as u64 * bpp;
    let a0 = (fb.sof & mask) as u64;
    let a1 = a0 + len;
    if len == 0 || len >= 1 << 22 || a0 >> 22 != (a1 - 1) >> 22 {
        FbRange {
            lo: 0,
            hi: mask as usize + 1,
            bank: 2,
        }
    } else {
        FbRange {
            lo: pvr::area32(a0 as u32, mask) & !7,
            hi: (pvr::area32((a1 - 1) as u32, mask) & !7) + 8,
            bank: (a0 >> 22) as u8 & 1,
        }
    }
}

pub struct Sys {
    pub ram: Ram,
    pub vram: pvr::Vram,
    /// The GPU renderer, when one is open.
    #[cfg(feature = "host-gpu")]
    pub gpu: Option<pvr::gpu::Gpu>,
    /// The GPU render in flight: its frame buffer and the VRAM bytes it
    /// will store to.
    pub fb_flight: Option<(pvr::soft::FbTarget, FbRange)>,
    /// Rendered frame buffers still to be stored in `vram` (`fb_hold`).
    pub fb_stash: Vec<FbStash>,
    /// Collected renders' internal-resolution pictures, for the machine
    /// to show.
    pub fb_done: Vec<HiRes>,
    /// The GPU renderer failed while a render was collected.
    pub fb_failed: bool,
    /// Frame buffers the program wrote into after rendering to them:
    /// their internal-resolution pictures no longer show what VRAM holds.
    pub fb_dirty: Vec<u32>,
    pub rom: Vec<u8>,
    pub flash: Vec<u8>,
    pub flash_dirty: bool,
    /// Running the real boot ROM: the flash takes its program / erase
    /// commands (the built-in start-up writes it through system calls).
    pub bios_mode: bool,
    pub flash_cmd: super::bios::FlashCmd,
    /// Port A input level under the real boot ROM (flips per read).
    port_toggle: bool,
    /// 0x005F6800-0x005F7FFF by word.
    pub sb: Vec<u32>,
    pub intc: Intc,
    pub pvr: Pvr,
    pub aica: Aica,
    pub maple: Maple,
    pub gd: Gdrom,
    pub cart: Option<super::arcade::Cart>,
    pub(super) protected_read: bool,
    security: super::m2::Stream,
    /// SH-4 clock as of the last scheduler step.
    pub now: u64,
    pub events: Vec<(u64, Ev)>,
    attn: bool,
    stop: bool,
    /// A CH2 DMA was started (the SH-4's DMAC channel 2 supplies the
    /// source); the run loop performs it.
    pub ch2_pending: bool,
    /// A render was started (STARTRENDER).
    pub render_pending: bool,
    pub cable: u8,
    pub serial: Vec<u8>,
    /// Undefined opcode that stopped the CPU (HLE entry).
    pub trap: Option<(u32, u16)>,
    /// Address of the first HLE stub (traps are honoured from there on).
    pub hle_base: u32,
    pub unmapped: u64,
    pub yuv: super::pvr::yuv::Yuv,
}

#[inline]
fn rd16(m: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([m[i], m[i + 1]])
}
#[inline]
fn rd32(m: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(m[i..i + 4].try_into().unwrap())
}

impl Sys {
    pub fn new() -> Sys {
        let mut s = Sys {
            ram: Ram::new(),
            vram: pvr::Vram::new(),
            #[cfg(feature = "host-gpu")]
            gpu: None,
            fb_flight: None,
            fb_stash: Vec::new(),
            fb_done: Vec::new(),
            fb_failed: false,
            fb_dirty: Vec::new(),
            rom: vec![0; ROM_SIZE],
            flash: vec![0xFF; FLASH_SIZE],
            flash_dirty: false,
            bios_mode: false,
            flash_cmd: Default::default(),
            port_toggle: false,
            sb: vec![0; 0x600],
            intc: Intc::default(),
            pvr: Pvr::new(),
            aica: Aica::new(),
            maple: Maple::new(),
            gd: Gdrom::new(),
            cart: None,
            protected_read: false,
            security: Default::default(),
            now: 0,
            events: Vec::new(),
            attn: false,
            stop: false,
            ch2_pending: false,
            render_pending: false,
            cable: CABLE_VGA,
            serial: Vec::new(),
            trap: None,
            hle_base: u32::MAX,
            unmapped: 0,
            yuv: Default::default(),
        };
        s.sb_set(SB_SBREV, 0x10);
        s
    }

    #[inline]
    fn sb_index(&self, off: u32) -> usize {
        // G1 cartridge DMA enable (0xc14) and Maple enable (0x414)
        // are independent. Retain the old layout for console snapshots.
        let index = off as usize >> 2;
        if self.cart.is_some() && index < self.sb.len() { index } else { index & 0x5ff }
    }

    #[inline]
    pub fn sb(&self, off: u32) -> u32 {
        self.sb[self.sb_index(off)]
    }
    #[inline]
    pub fn sb_set(&mut self, off: u32, v: u32) {
        let index = self.sb_index(off);
        self.sb[index] = v;
    }

    /// Raise normal interrupt bits now.
    pub fn raise(&mut self, bits: u32) {
        self.intc.raise(bits);
        self.attn = true;
    }

    /// The external interrupt word changed (device lines).
    pub fn set_ext(&mut self, bits: u32, on: bool) {
        let old = self.intc.ext;
        if on {
            self.intc.ext |= bits;
        } else {
            self.intc.ext &= !bits;
        }
        if old != self.intc.ext {
            self.attn = true;
        }
    }

    /// Schedule `ev` `delay` clocks from now; the CPU stops at once so
    /// the run loop sees the new deadline.
    pub fn schedule(&mut self, delay: u64, ev: Ev) {
        self.events.push((self.now + delay, ev));
        self.attn = true;
        self.stop = true;
    }

    pub fn next_event(&self) -> u64 {
        self.events.iter().map(|e| e.0).min().unwrap_or(u64::MAX)
    }

    /// Ask the CPU to stop after the current instruction.
    pub fn request_stop(&mut self) {
        self.attn = true;
        self.stop = true;
    }

    // ---- main memory helpers for DMA and the start-up ----

    /// A physical / virtual address into main RAM (None if elsewhere).
    pub fn ram_index(&self, a: u32) -> Option<usize> {
        let p = a & 0x1FFF_FFFF;
        (p >> 26 == 3).then_some(p as usize & (self.ram.len() - 1))
    }

    pub fn ram_read32(&self, a: u32) -> u32 {
        self.ram_index(a).map_or(0, |i| rd32(&self.ram, i & !3))
    }

    pub fn ram_write32(&mut self, a: u32, v: u32) {
        if let Some(i) = self.ram_index(a) {
            let i = i & !3;
            self.ram.put(i, &v.to_le_bytes());
        }
    }

    /// Copy bytes to any writable address (RAM, VRAM, wave RAM).
    pub fn write_bytes(&mut self, a: u32, data: &[u8]) {
        if let Some(i) = self.ram_index(a)
            && i + data.len() <= self.ram.len()
        {
            if !data.is_empty() {
                self.ram.put(i, data);
            }
            return;
        }
        for (k, &b) in data.iter().enumerate() {
            self.write8(a.wrapping_add(k as u32) & 0x1FFF_FFFF, b);
        }
    }

    pub fn read_bytes(&mut self, a: u32, n: usize) -> Vec<u8> {
        if let Some(i) = self.ram_index(a)
            && i + n <= self.ram.len()
        {
            return self.ram[i..i + n].to_vec();
        }
        (0..n)
            .map(|k| self.read8(a.wrapping_add(k as u32) & 0x1FFF_FFFF))
            .collect()
    }

    pub fn cstr(&mut self, a: u32, max: usize) -> String {
        let b = self.read_bytes(a, max);
        let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
        String::from_utf8_lossy(&b[..end]).into_owned()
    }

    // ---- TA ----

    /// A GPU render to `fb` (a w x h picture) was started.
    pub fn fb_started(&mut self, fb: pvr::soft::FbTarget, w: usize, h: usize) {
        self.fb_flight = Some((fb, fb_range(&fb, w, h, self.vram.mask())));
    }

    /// Wait for the GPU render in flight and take its pictures: the
    /// internal-resolution one for the video output (`fb_done`), the
    /// native one for VRAM (`fb_hold`). Returns the host time spent
    /// waiting for the GPU.
    pub fn fb_collect(&mut self) -> u64 {
        let Some((fb, _)) = self.fb_flight.take() else {
            return 0;
        };
        #[cfg(feature = "host-gpu")]
        {
            let Some(g) = &mut self.gpu else {
                return 0;
            };
            match g.finish_picture() {
                Some(o) => {
                    let wait = g.wait_ns;
                    let pic = match o.direct {
                        Some(frame) => crate::Picture::Gpu(frame),
                        None => crate::Picture::Cpu(std::sync::Arc::new(o.hi)),
                    };
                    self.fb_done.push((fb.sof, o.w, o.h, o.k, pic));
                    self.fb_hold(fb, o.native, o.w, o.h);
                    return wait;
                }
                None => self.fb_failed = true,
            }
        }
        #[cfg(not(feature = "host-gpu"))]
        let _ = fb;
        0
    }

    /// Keep the native picture of a GPU render to frame buffer `fb`
    /// instead of storing it in VRAM now (a third of a megapixel of
    /// format conversion per frame that nothing looks at while the video
    /// output shows the internal-resolution picture). It is stored the
    /// moment anything could see or change those bytes: a CPU access or
    /// a texture upload there (`fb_touch`), a texture or the video
    /// output reading them, a savestate (`fb_flush`) — so VRAM always
    /// reads as if every render had been stored the moment it was
    /// started. A later render to the same frame buffer replaces a
    /// picture nothing looked at.
    pub fn fb_hold(&mut self, fb: pvr::soft::FbTarget, px: Vec<u32>, w: usize, h: usize) {
        let range = fb_range(&fb, w, h, self.vram.mask());
        let mut i = 0;
        while i < self.fb_stash.len() {
            let o = &self.fb_stash[i];
            if o.fb == fb && o.w == w && o.h == h {
                let old = self.fb_stash.remove(i);
                self.fb_recycle(old.px);
            } else if o.range.meets(&range) {
                self.fb_store(i);
            } else {
                i += 1;
            }
        }
        if self.fb_stash.len() >= 4 {
            self.fb_store(0);
        }
        self.fb_stash.push(FbStash {
            fb,
            px,
            w,
            h,
            range,
        });
    }

    fn fb_recycle(&mut self, px: Vec<u32>) {
        #[cfg(feature = "host-gpu")]
        if let Some(g) = &mut self.gpu {
            g.recycle(px);
        }
        #[cfg(not(feature = "host-gpu"))]
        drop(px);
    }

    /// Store held picture `i` in VRAM.
    fn fb_store(&mut self, i: usize) {
        let s = self.fb_stash.remove(i);
        pvr::soft::write_back_to(&s.fb, &mut self.vram, &s.px, s.w, s.h);
        self.fb_recycle(s.px);
    }

    /// Store every held frame buffer picture in VRAM (the render in
    /// flight first).
    pub fn fb_flush(&mut self) {
        self.fb_collect();
        while !self.fb_stash.is_empty() {
            self.fb_store(0);
        }
    }

    /// Store the held pictures that share bytes with `r`; `write` = the
    /// program is about to change those bytes (the frame buffer then
    /// holds more than its render: `fb_dirty`).
    pub fn fb_flush_range(&mut self, r: FbRange, write: bool) {
        if self.fb_flight.as_ref().is_some_and(|f| f.1.meets(&r)) {
            self.fb_collect();
        }
        let mut i = 0;
        while i < self.fb_stash.len() {
            if self.fb_stash[i].range.meets(&r) {
                if write {
                    self.fb_dirty.push(self.fb_stash[i].fb.sof);
                }
                self.fb_store(i);
            } else {
                i += 1;
            }
        }
    }

    /// VRAM bytes `i .. i + n` are about to be read.
    #[inline(always)]
    pub fn fb_touch(&mut self, i: usize, n: usize) {
        if !self.fb_stash.is_empty() || self.fb_flight.is_some() {
            self.fb_flush_range(FbRange::bytes(i, n), false);
        }
    }

    /// VRAM bytes `i .. i + n` are about to be written.
    #[inline(always)]
    pub fn fb_touch_w(&mut self, i: usize, n: usize) {
        if !self.fb_stash.is_empty() || self.fb_flight.is_some() {
            self.fb_flush_range(FbRange::bytes(i, n), true);
        }
    }

    fn ta_write(&mut self, v: u32) {
        self.pvr.ta.write(v);
        if self.pvr.ta.irq != 0 {
            let bits = std::mem::take(&mut self.pvr.ta.irq);
            // List-end interrupts arrive a little after the end marker.
            self.schedule(2000, Ev::Irq(bits));
        }
    }

    fn yuv_write(&mut self, v: u32) {
        // (The converter stores whole macroblocks, anywhere.)
        self.fb_flush();
        if self.yuv.write(&mut self.pvr, &mut self.vram, v) {
            self.schedule(1000, Ev::Irq(nrm::YUV_DONE));
        }
    }

    /// The TA's direct texture path (0x11000000 / 0x13000000).
    fn ta_tex_write32(&mut self, a: u32, v: u32) {
        let lmm = if a & 0x0200_0000 != 0 {
            self.sb(SB_LMMODE1)
        } else {
            self.sb(SB_LMMODE0)
        };
        let o = a & 0x00FF_FFFC;
        if lmm & 1 != 0 {
            self.fb_touch_w(pvr::area32(o, self.vram.mask()), 4);
            pvr::wr32_area32(&mut self.vram, o, v);
        } else {
            let i = (o & self.vram.mask()) as usize;
            self.fb_touch_w(i, 4);
            self.vram.put(i, &v.to_le_bytes());
        }
    }

    /// Area 4 (TA FIFO, YUV converter, direct texture path) writes.
    fn area4_write32(&mut self, a: u32, v: u32) {
        match (a >> 23) & 7 {
            0 | 4 => self.ta_write(v),
            1 | 5 => self.yuv_write(v),
            _ => self.ta_tex_write32(a, v),
        }
    }

    // ---- system bus registers ----

    fn sb_read(&mut self, a: u32) -> u32 {
        let off = a - 0x005F_6800;
        match off {
            0x100..=0x13F => self.intc.read(off - 0x100),
            SB_FFST => 0,
            0x090 => 0, // SB_SFRES (0x005F6890)
            0x400..=0x4FF => self.sb(off),
            0x800..=0x8FF if self.cart.is_some() => {
                let cart = self.cart.as_ref().unwrap();
                let regs = &mut self.sb[0x200..0x240];
                if off == 0x808 && cart.board == super::arcade::Board::Naomi {
                    let addr = (regs[0] << 16) | regs[1];
                    if addr & 0x7fff_ffff == 0x4001_fffe {
                        if cart.m2_key().is_some() && !self.protected_read
                            && let Some(data) = self.security.read(&cart.rom)
                        {
                            return data as u32;
                        }
                        self.protected_read = true;
                        return 0xffff;
                    }
                    let data = cart.pio((addr & 0x0fff_ffff) as usize);
                    if addr & 0x8000_0000 != 0 {
                        let next = addr.wrapping_add(2);
                        regs[0] = next >> 16;
                        regs[1] = next & 65535;
                    }
                    data
                } else {
                    regs[((off - 0x800) >> 2) as usize]
                }
            }
            0x800..=0x8FF => self.gd.read_reg(a, &mut self.intc),
            _ => self.sb(off),
        }
    }

    fn sb_write(&mut self, a: u32, v: u32) {
        let off = a - 0x005F_6800;
        match off {
            0x100..=0x13F => {
                self.intc.write(off - 0x100, v);
                self.attn = true;
            }
            SB_C2DST => {
                if v & 1 != 0 {
                    self.ch2_pending = true;
                    self.request_stop();
                }
            }
            SB_SDST => {
                if v & 1 != 0 {
                    self.sort_dma();
                }
            }
            SB_MDST => {
                if v & 1 != 0 && self.sb(SB_MDEN) & 1 != 0 {
                    self.sb_set(SB_MDST, 1);
                    let start = self.sb(SB_MDSTAR);
                    // The end comes when the bus has moved every frame and
                    // reply (a fixed 0.1 ms before: Legacy of Kain's card
                    // library then lost a block read's completion).
                    let t = self.maple.dma(&mut self.ram, start & 0x1FFF_FFE0);
                    self.schedule(t, Ev::MapleDone);
                }
            }
            0x800..=0x8FF if self.cart.is_some() => {
                if off == 0x808 && let Some(key) = self.cart.as_ref().and_then(|c| c.m2_key()) {
                    let port = ((self.sb[0x200] & 0x7fff) << 16) | self.sb[0x201];
                    self.security.write(port, v as u16, key);
                    if (0x4202_0000..=0x4202_ffff).contains(&port) && self.sb[0x200] & 0x8000 != 0 {
                        self.sb[0x201] = (self.sb[0x201] + 2) & 0xffff;
                    }
                }
                self.sb[(off >> 2) as usize] = v & 65535;
                if self.cart.as_ref().unwrap().board == super::arcade::Board::Atomiswave {
                    self.sb[0x202] = match off {
                        0x800 | 0x804 => 0,
                        0x80c => 1,
                        0x810 | 0x814 | 0x818 => 2,
                        _ => self.sb[0x202],
                    };
                }
            }
            0x800..=0x8FF => {
                self.gd.write_reg(a, v, &mut self.intc);
                self.attn = true;
            }
            SB_GDST => {
                self.sb_set(off, v);
                if v & 1 != 0 {
                    self.gd_dma();
                }
            }
            0x1000..=0x107F if off & 0x1F == 0x18 => {
                // G2 channel start (ADST / E1ST / E2ST / DDST).
                self.sb_set(off, v & 1);
                if v & 1 != 0 {
                    self.g2_dma(((off - 0x1000) / 0x20) as u8);
                }
            }
            SB_PDST => {
                if v & 1 != 0 {
                    self.pvr_dma();
                }
            }
            _ => self.sb_set(off, v),
        }
    }

    /// Sort DMA: link-addressed parameter blocks into the TA. Each link
    /// table entry points to a list of 32-byte parameter units whose
    /// first word's size field says how many follow.
    fn sort_dma(&mut self) {
        let start = self.sb(SB_SDSTAW) & 0x0FFF_FFE0;
        let base = self.sb(SB_SDBAAW) & 0x0FFF_FFE0;
        let wide = self.sb(SB_SDWLT) & 1 != 0;
        let restart = self.sb(SB_SDLAS) & 1 != 0;
        let mut link_addr = start;
        let mut links = 0;
        'outer: while links < 100_000 {
            let link = if wide {
                self.ram_read32(link_addr)
            } else {
                let v = self.ram_read32(link_addr & !3);
                if link_addr & 2 != 0 {
                    v >> 16
                } else {
                    v & 0xFFFF
                }
            };
            link_addr += if wide { 4 } else { 2 };
            links += 1;
            if link == 1 {
                break; // end of the link table
            }
            if link == 2 {
                if restart {
                    continue;
                }
                break;
            }
            let mut p = base.wrapping_add(link << 5);
            let mut guard = 0;
            loop {
                let w0 = self.ram_read32(p);
                let size = (self.ram_read32(p + 0x18) & 0xFF).max(1);
                let next = self.ram_read32(p + 0x1C);
                for i in 0..size * 8 {
                    let v = self.ram_read32(p + i * 4);
                    self.ta_write(v);
                }
                let _ = w0;
                guard += 1;
                if next == 1 || next == 2 || guard > 100_000 {
                    if next == 2 {
                        break 'outer;
                    }
                    break;
                }
                p = base.wrapping_add(next << 5);
            }
        }
        self.sb_set(SB_SDST, 0);
        self.schedule(4000, Ev::Irq(nrm::SORT_DMA));
    }

    /// PVR DMA: system memory <-> VRAM / TA.
    fn pvr_dma(&mut self) {
        let dst = self.sb(SB_PDSTAP);
        let src = self.sb(SB_PDSTAR);
        let len = self.sb(SB_PDLEN);
        let to_sys = self.sb(SB_PDDIR) & 1 != 0;
        for i in (0..len).step_by(4) {
            if to_sys {
                let v = self.read32((dst + i) & 0x1FFF_FFFF);
                self.write32((src + i) & 0x1FFF_FFFF, v);
            } else {
                let v = self.read32((src + i) & 0x1FFF_FFFF);
                self.write32((dst + i) & 0x1FFF_FFFF, v);
            }
        }
        self.sb_set(SB_PDSTAP, dst.wrapping_add(len));
        self.sb_set(SB_PDSTAR, src.wrapping_add(len));
        self.sb_set(SB_PDLEN, 0);
        self.sb_set(SB_PDST, 0);
        self.schedule(len as u64 / 4 + 500, Ev::Irq(nrm::PVR_DMA));
    }

    /// G2 DMA channel `ch` (0 = AICA): system memory <-> G2 device.
    fn g2_dma(&mut self, ch: u8) {
        let base = 0x1000 + ch as u32 * 0x20;
        let g2 = self.sb(base) & 0x1FFF_FFE0;
        let sys = self.sb(base + 4) & 0x1FFF_FFE0;
        let len_reg = self.sb(base + 8);
        let len = len_reg & 0x7FFF_FFE0;
        let to_sys = self.sb(base + 0xC) & 1 != 0;
        for i in (0..len).step_by(4) {
            if to_sys {
                let v = self.read32(g2 + i);
                self.write32(sys + i, v);
            } else {
                let v = self.read32(sys + i);
                self.write32(g2 + i, v);
            }
        }
        self.sb_set(base, g2.wrapping_add(len));
        self.sb_set(base + 4, sys.wrapping_add(len));
        self.sb_set(base + 8, 0);
        if len_reg & 0x8000_0000 != 0 {
            // Transfer end disables the channel.
            self.sb_set(base + 0x14, 0);
        }
        self.schedule(len as u64 / 2 + 1000, Ev::G2Done(ch));
    }

    /// G1 GD-ROM DMA: drive data into system memory.
    fn gd_dma(&mut self) {
        let dst = self.sb(0xC04) & 0x1FFF_FFE0; // GDSTAR
        let len = self.sb(0xC08); // GDLEN
        let data = if let Some(cart) = &self.cart {
            cart.transfer(&self.sb[0x200..0x240], (len as usize).min(RAM_SIZE))
        } else {
            self.gd.take_dma(len as usize, &mut self.intc)
        };
        let n = data.len() as u32;
        self.write_bytes(dst, &data);
        self.sb_set(0xCF8, dst.wrapping_add(n)); // GDSTARD
        self.sb_set(0xCFC, n); // GDLEND
        self.sb_set(SB_GDST, 0);
        self.schedule(n as u64 * 4 + 2000, Ev::Irq(nrm::GD_DMA));
    }

    /// Run a scheduled event.
    pub fn fire(&mut self, ev: Ev) {
        match ev {
            Ev::Irq(bits) => self.raise(bits),
            Ev::MapleDone => {
                self.sb_set(SB_MDST, 0);
                self.raise(nrm::MAPLE_DMA);
            }
            Ev::G2Done(ch) => {
                self.sb_set(0x1018 + ch as u32 * 0x20, 0);
                self.raise(nrm::AICA_DMA << ch);
            }
            Ev::Gdrom => {
                let more = self.gd.step(&mut self.intc);
                self.attn = true;
                if let Some(d) = more {
                    self.schedule(d, Ev::Gdrom);
                }
            }
        }
    }

    /// Fire every event due at `now`.
    pub fn run_events(&mut self) {
        loop {
            let now = self.now;
            let Some(i) = self.events.iter().position(|e| e.0 <= now) else {
                break;
            };
            let (_, ev) = self.events.remove(i);
            self.fire(ev);
        }
    }

    // ---- PVR register access ----

    fn pvr_read(&mut self, a: u32) -> u32 {
        let off = a & 0x1FFF;
        match off {
            pr::SPG_STATUS => self.pvr.status(),
            pr::TA_ITP_CURRENT => self.pvr.get(pr::TA_ISP_BASE),
            _ => self.pvr.get(off),
        }
    }

    fn pvr_write(&mut self, a: u32, v: u32) {
        let off = a & 0x1FFF;
        match off {
            pr::ID | pr::REVISION | pr::SPG_STATUS => {}
            pr::STARTRENDER => {
                self.render_pending = true;
                self.request_stop();
            }
            pr::TA_LIST_INIT => {
                if v & 0x8000_0000 != 0 {
                    let base = self.pvr.get(pr::TA_ISP_BASE);
                    self.pvr.ta.list_init(base);
                    let opb = self.pvr.get(pr::TA_NEXT_OPB_INIT);
                    self.pvr.set(pr::TA_NEXT_OPB, opb);
                }
            }
            pr::TA_LIST_CONT => {
                if v & 0x8000_0000 != 0 {
                    self.pvr.ta.list_cont();
                }
            }
            pr::TA_YUV_TEX_BASE => {
                self.pvr.set(off, v);
                self.yuv.restart();
            }
            pr::SOFTRESET => self.pvr.set(off, v),
            _ => self.pvr.set(off, v),
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.bytes(&self.ram);
        w.bytes(&self.vram);
        w.bytes(&self.flash);
        w.u32s(&self.sb);
        if self.cart.as_ref().and_then(|c| c.m2_key()).is_some() { self.security.save(w); }
        self.intc.save(w);
        self.pvr.save(w);
        self.aica.save(w);
        self.maple.save(w);
        self.gd.save(w);
        w.u64(self.now);
        w.u32(self.events.len() as u32);
        for (t, e) in &self.events {
            w.u64(*t);
            match e {
                Ev::Irq(b) => {
                    w.u8(0);
                    w.u32(*b);
                }
                Ev::MapleDone => w.u8(1),
                Ev::G2Done(c) => {
                    w.u8(2);
                    w.u8(*c);
                }
                Ev::Gdrom => w.u8(3),
            }
        }
        w.u8(self.cable);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let ram = r.bytes()?;
        let vram = r.bytes()?;
        let flash = r.bytes()?;
        let valid_vram = vram.len() == self.vram.len() || vram.len() == pvr::VRAM_SIZE;
        if ram.len() != self.ram.len() || !valid_vram || flash.len() != FLASH_SIZE {
            return Err("memory sizes".into());
        }
        self.ram.load(&ram);
        self.vram.load(&vram);
        self.fb_stash.clear();
        self.fb_flight = None;
        self.fb_done.clear();
        self.fb_dirty.clear();
        self.flash = flash.to_vec();
        let sb = r.u32s()?;
        if sb.len() != 0x600 {
            return Err("system registers".into());
        }
        self.sb = sb;
        if let Some(key) = self.cart.as_ref().and_then(|c| c.m2_key()) {
            self.security.load(r, key)?;
        }
        self.intc.load(r)?;
        self.pvr.load(r)?;
        self.aica.load(r)?;
        self.maple.load(r)?;
        self.gd.load(r)?;
        self.now = r.u64()?;
        let n = r.u32()?;
        self.events.clear();
        for _ in 0..n {
            let t = r.u64()?;
            let e = match r.u8()? {
                0 => Ev::Irq(r.u32()?),
                1 => Ev::MapleDone,
                2 => Ev::G2Done(r.u8()?),
                _ => Ev::Gdrom,
            };
            self.events.push((t, e));
        }
        self.cable = r.u8()?;
        self.attn = true;
        Ok(())
    }
}

/// Main memory with a write counter per 1 KiB page: the SH-4
/// recompiler validates compiled code against it (`Bus::code_version`).
/// Every write goes through `put` (there is no mutable slice access), so
/// none — CPU, DMA, system calls — can be missed.
#[derive(Clone)]
pub struct Ram {
    data: Vec<u8>,
    ver: Vec<u32>,
}

/// Log2 of the code page size.
pub const CODE_PAGE_SHIFT: u32 = 10;

impl Ram {
    pub fn new() -> Ram {
        Ram {
            data: vec![0; RAM_SIZE],
            ver: vec![0; RAM_SIZE >> CODE_PAGE_SHIFT],
        }
    }

    pub(super) fn expand(&mut self) {
        self.data.resize(32 << 20, 0);
        self.ver.resize(self.data.len() >> CODE_PAGE_SHIFT, 0);
    }

    /// Replace the whole contents (savestates); every page changes.
    pub fn load(&mut self, data: &[u8]) {
        self.data.copy_from_slice(data);
        for v in self.ver.iter_mut() {
            *v = v.wrapping_add(1);
        }
    }

    /// The write counter of the page holding byte `i`.
    #[inline(always)]
    pub fn version(&self, i: usize) -> u32 {
        self.ver[(i & (self.data.len() - 1)) >> CODE_PAGE_SHIFT]
    }
}

impl Default for Ram {
    fn default() -> Self {
        Self::new()
    }
}

impl std::ops::Deref for Ram {
    type Target = [u8];
    #[inline(always)]
    fn deref(&self) -> &[u8] {
        &self.data
    }
}

impl VramWrite for Ram {
    #[inline(always)]
    fn put(&mut self, i: usize, b: &[u8]) {
        let a = i >> CODE_PAGE_SHIFT;
        let z = (i + b.len() - 1) >> CODE_PAGE_SHIFT;
        self.ver[a] = self.ver[a].wrapping_add(1);
        if z != a {
            for v in &mut self.ver[a + 1..=z] {
                *v = v.wrapping_add(1);
            }
        }
        self.data[i..i + b.len()].copy_from_slice(b);
    }
}

impl Default for Sys {
    fn default() -> Self {
        Self::new()
    }
}

impl Bus for Sys {
    #[inline]
    fn read8(&mut self, a: u32) -> u8 {
        match a >> 24 {
            0x0C..=0x0F => self.ram[a as usize & (self.ram.len() - 1)],
            0x04..=0x07 => {
                let i = if a >> 24 & 1 == 0 {
                    (a & self.vram.mask()) as usize
                } else {
                    pvr::area32(a, self.vram.mask())
                };
                self.fb_touch(i, 1);
                self.vram[i]
            }
            0x00 | 0x02 => self.area0_read(a & 0x01FF_FFFF, 1) as u8,
            _ => {
                self.unmapped += 1;
                0
            }
        }
    }

    #[inline]
    fn read16(&mut self, a: u32) -> u16 {
        match a >> 24 {
            0x0C..=0x0F => rd16(&self.ram, a as usize & (self.ram.len() - 1)),
            0x04 | 0x06 => {
                self.fb_touch((a & self.vram.mask()) as usize, 2);
                rd16(&self.vram, (a & self.vram.mask()) as usize)
            }
            0x05 | 0x07 => {
                self.fb_touch(pvr::area32(a, self.vram.mask()), 2);
                pvr::rd16_area32(&self.vram, a)
            }
            0x00 | 0x02 => self.area0_read(a & 0x01FF_FFFF, 2) as u16,
            _ => {
                self.unmapped += 1;
                0
            }
        }
    }

    #[inline]
    fn read32(&mut self, a: u32) -> u32 {
        match a >> 24 {
            0x0C..=0x0F => rd32(&self.ram, a as usize & (self.ram.len() - 1)),
            0x04 | 0x06 => {
                self.fb_touch((a & self.vram.mask()) as usize, 4);
                rd32(&self.vram, (a & self.vram.mask()) as usize)
            }
            0x05 | 0x07 => {
                self.fb_touch(pvr::area32(a, self.vram.mask()), 4);
                pvr::rd32_area32(&self.vram, a)
            }
            0x00 | 0x02 => self.area0_read(a & 0x01FF_FFFF, 4),
            _ => {
                self.unmapped += 1;
                0
            }
        }
    }

    #[inline]
    fn write8(&mut self, a: u32, v: u8) {
        match a >> 24 {
            0x0C..=0x0F => self.ram.put(a as usize & (self.ram.len() - 1), &[v]),
            0x04 | 0x06 => {
                self.fb_touch_w((a & self.vram.mask()) as usize, 1);
                self.vram.put((a & self.vram.mask()) as usize, &[v])
            }
            0x05 | 0x07 => {
                self.fb_touch_w(pvr::area32(a, self.vram.mask()), 1);
                self.vram.put(pvr::area32(a, self.vram.mask()), &[v])
            }
            0x00 | 0x02 => self.area0_write(a & 0x01FF_FFFF, v as u32, 1),
            _ => self.unmapped += 1,
        }
    }

    #[inline]
    fn write16(&mut self, a: u32, v: u16) {
        match a >> 24 {
            0x0C..=0x0F => self.ram.put(a as usize & (self.ram.len() - 1), &v.to_le_bytes()),
            0x04 | 0x06 => {
                self.fb_touch_w((a & self.vram.mask()) as usize, 2);
                self.vram.put((a & self.vram.mask()) as usize, &v.to_le_bytes())
            }
            0x05 | 0x07 => {
                self.fb_touch_w(pvr::area32(a, self.vram.mask()), 2);
                pvr::wr16_area32(&mut self.vram, a, v)
            }
            0x00 | 0x02 => self.area0_write(a & 0x01FF_FFFF, v as u32, 2),
            _ => self.unmapped += 1,
        }
    }

    #[inline]
    fn write32(&mut self, a: u32, v: u32) {
        match a >> 24 {
            0x0C..=0x0F => self.ram.put(a as usize & (self.ram.len() - 1), &v.to_le_bytes()),
            0x04 | 0x06 => {
                self.fb_touch_w((a & self.vram.mask()) as usize, 4);
                self.vram.put((a & self.vram.mask()) as usize, &v.to_le_bytes())
            }
            0x05 | 0x07 => {
                self.fb_touch_w(pvr::area32(a, self.vram.mask()), 4);
                pvr::wr32_area32(&mut self.vram, a, v)
            }
            0x10..=0x13 => self.area4_write32(a, v),
            0x00 | 0x02 => self.area0_write(a & 0x01FF_FFFF, v, 4),
            _ => self.unmapped += 1,
        }
    }

    fn write64(&mut self, a: u32, v: u64) {
        self.write32(a, v as u32);
        self.write32(a.wrapping_add(4), (v >> 32) as u32);
    }

    fn write_burst(&mut self, a: u32, data: &[u32; 8]) {
        if (0x10..=0x13).contains(&(a >> 24)) {
            match (a >> 23) & 7 {
                0 | 4 => {
                    for &v in data {
                        self.ta_write(v);
                    }
                }
                1 | 5 => {
                    for &v in data {
                        self.yuv_write(v);
                    }
                }
                _ => {
                    // Direct texture path: consecutive words.
                    for (i, &v) in data.iter().enumerate() {
                        self.ta_tex_write32(a + i as u32 * 4, v);
                    }
                }
            }
            return;
        }
        for (i, &v) in data.iter().enumerate() {
            self.write32(a.wrapping_add(i as u32 * 4), v);
        }
    }

    #[inline]
    fn fetch16(&mut self, a: u32) -> u16 {
        if a >> 24 >= 0x0C && a >> 24 <= 0x0F {
            return rd16(&self.ram, a as usize & (self.ram.len() - 1));
        }
        self.read16(a)
    }

    #[inline(always)]
    fn code_version(&self, a: u32) -> Option<u32> {
        (a >> 26 == 3).then(|| self.ram.version(a as usize & (self.ram.len() - 1)))
    }
    fn jit_ram(&mut self) -> Option<aruangen_sh4::JitRam> {
        Some(aruangen_sh4::JitRam {
            base: self.ram.data.as_mut_ptr(),
            ver: self.ram.ver.as_mut_ptr(),
            area_mask: 0x1C00_0000,
            area_val: 0x0C00_0000,
            off_mask: self.ram.len() as u32 - 1,
        })
    }

    fn undefined(&mut self, pc: u32, op: u16) -> bool {
        let p = pc & 0x1FFF_FFFF;
        if op & 0xF00F == 0x0001
            && p >= (self.hle_base & 0x1FFF_FFFF)
            && p < (self.hle_base & 0x1FFF_FFFF) + 0x400
        {
            self.trap = Some((pc, op));
            return true;
        }
        false
    }

    fn serial_out(&mut self, byte: u8) {
        if self.serial.len() < 1 << 16 {
            self.serial.push(byte);
        }
    }

    #[inline]
    fn attention(&self) -> bool {
        self.attn
    }

    fn acknowledge(&mut self) -> (u8, bool) {
        self.attn = false;
        let stop = std::mem::take(&mut self.stop);
        (self.intc.irl(), stop)
    }

    fn port_a_inputs(&mut self, pctra: u32, pdtra: u16) -> u16 {
        // Pins 9-8 carry the cable type; pins configured as outputs read
        // back what was written. Pins 3-0 are tied together in pairs the
        // way the start-up's port test expects (an output's level shows
        // on its neighbour input).
        let mut v = pdtra & 0xFC00;
        v |= (self.cable as u16 & 3) << 8;
        for pin in 0..8 {
            let mode = (pctra >> (pin * 2)) & 3;
            if mode == 1 {
                v |= pdtra & (1 << pin);
            }
        }
        if pctra & 0xF == 0x8 {
            // Pin 1 output, pin 0 input: pin 0 follows pin 1.
            v = (v & !1) | ((pdtra >> 1) & 1);
        }
        if pctra & 0xF == 0x2 {
            v = (v & !2) | ((pdtra & 1) << 1);
        }
        if self.bios_mode {
            // Under the real boot ROM pins 1-0 read a level that changes
            // from one read to the next whatever their direction, and pins
            // 3-2 read low: the boot ROM waits for such a change and halts
            // the console when the pins stay put. Measured behaviour (the
            // pins' wiring is not documented); the built-in start-up keeps
            // the model above.
            let level = if self.port_toggle { 3 } else { 0 };
            self.port_toggle = !self.port_toggle;
            v = (v & !0xF) | level;
        }
        v
    }
}

impl Sys {
    fn area0_read(&mut self, a: u32, size: u32) -> u32 {
        if io_log() && a >= 0x0020_0000 && !(0x0080_0000..0x00A0_0000).contains(&a) {
            let v = self.area0_read_inner(a, size);
            eprintln!("io rd{} {a:08X} -> {v:08X}", size * 8);
            return v;
        }
        self.area0_read_inner(a, size)
    }

    fn area0_read_inner(&mut self, a: u32, size: u32) -> u32 {
        match a {
            0x0000_0000..=0x001F_FFFF => {
                let i = a as usize;
                match size {
                    1 => self.rom[i] as u32,
                    2 => rd16(&self.rom, i) as u32,
                    _ => rd32(&self.rom, i),
                }
            }
            0x0020_0000..=0x0021_FFFF => {
                let i = (a & 0x1FFFF) as usize;
                match size {
                    1 => self.flash[i] as u32,
                    2 => rd16(&self.flash, i) as u32,
                    _ => rd32(&self.flash, i),
                }
            }
            0x005F_6800..=0x005F_7FFF => self.sb_read(a & !3) >> ((a & 3) * 8),
            0x005F_8000..=0x005F_9FFF => self.pvr_read(a & !3) >> ((a & 3) * 8),
            0x0060_0280 if self.cart.is_some() => 0xf ^ u32::from(self.maple.pads[0].lt >= 128),
            0x0060_0000..=0x0060_07FF => 0, // modem: none
            0x0070_0000..=0x0070_7FFF => self.aica.read_reg(a, size),
            0x0071_0000..=0x0071_000B => self.aica.read_rtc(a),
            0x0080_0000..=0x00FF_FFFF if a < 0x0080_0000 + self.aica.wave.len() as u32 => {
                let i = a as usize & (self.aica.wave.len() - 1);
                match size {
                    1 => self.aica.wave[i] as u32,
                    2 => rd16(&self.aica.wave, i) as u32,
                    _ => rd32(&self.aica.wave, i),
                }
            }
            _ => {
                self.unmapped += 1;
                if a >= 0x0100_0000 { 0xFFFF_FFFF } else { 0 }
            }
        }
    }

    fn area0_write(&mut self, a: u32, v: u32, size: u32) {
        if io_log() && !(0x0080_0000..0x00A0_0000).contains(&a) {
            eprintln!("io wr{} {a:08X} <- {v:08X}", size * 8);
        }
        match a {
            0x0020_0000..=0x0021_FFFF => {
                if self.cart.is_some() {
                    let i = (a & 0x1ffff) as usize;
                    let count = (size as usize).min(self.flash.len() - i);
                    self.flash[i..i+count].copy_from_slice(&v.to_le_bytes()[..count]);
                    self.flash_dirty = true;
                    return;
                }
                // The flash takes program commands; plain writes are ignored
                // here (programs go through the system calls), except under
                // the real boot ROM, which programs the chip itself.
                if self.bios_mode
                    && super::bios::flash_write(
                        &mut self.flash_cmd,
                        &mut self.flash,
                        (a & 0x1FFFF) as usize,
                        v as u8,
                    )
                {
                    self.flash_dirty = true;
                }
            }
            0x005F_6800..=0x005F_7FFF => {
                if size == 4 {
                    self.sb_write(a, v)
                } else {
                    // Byte / word writes to the drive's ATA registers.
                    if self.cart.is_none() && (0x005F_7000..0x005F_7100).contains(&a) {
                        self.gd.write_reg(a, v, &mut self.intc);
                        self.attn = true;
                    } else {
                        self.sb_write(a & !3, v);
                    }
                }
            }
            0x005F_8000..=0x005F_9FFF => self.pvr_write(a & !3, v),
            0x0070_0000..=0x0070_7FFF => self.aica.write_reg(a, v, size),
            0x0071_0000..=0x0071_000B => self.aica.write_rtc(a, v),
            0x0080_0000..=0x00FF_FFFF if a < 0x0080_0000 + self.aica.wave.len() as u32 => {
                let i = a as usize & (self.aica.wave.len() - 1);
                match size {
                    1 => self.aica.wave[i] = v as u8,
                    2 => self.aica.wave[i..i + 2].copy_from_slice(&(v as u16).to_le_bytes()),
                    _ => self.aica.wave[i..i + 4].copy_from_slice(&v.to_le_bytes()),
                }
            }
            _ => self.unmapped += 1,
        }
    }
}
