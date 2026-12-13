//! The 68000's and the Z80's views of the system, and the master clock
//! that keeps the parts in step.
//!
//! Time is counted in master clocks (MCLK): one 68000 cycle = 7, one Z80
//! cycle = 15, one line = 3420. The 68000 runs ahead one instruction at a
//! time; every access that other parts can observe first brings them up
//! to the access's own clock (`now()`: the instruction's start plus the
//! cycles before the access, reported by the CPU through `access_at`,
//! plus any wait the access had to make). The Z80 is caught up lazily the
//! same way: before the 68000 touches its bus, its reset / bus-request
//! lines or the sound chips, and at every video event.
//!
//! With a 32X attached (`mars`), its block is caught up the same way:
//! before every 68000 access to it and at every video event.

use aruan_m68k::Bus as M68kBus;
use aruan_snap::{Reader, Writer};
use aruan_z80::{Bus as Z80Bus, Z80};

use super::audio::Audio;
use super::cart::Cart;
use super::io::Io;
use super::vdp::{LINE_MCLK, Vdp};
use crate::mars::adapter::Adapter;

/// YM2612 busy time after a data write (32 of its internal cycles).
const YM_BUSY_MCLK: u64 = 32 * 6 * 7;
/// Extra master clocks a Z80 access to the 68000 bus waits for the
/// 68000 to hand it over.
const Z80_BANK_WAIT: u64 = 3 * 15;

pub struct Bus {
    pub cart: Cart,
    pub ram: Vec<u8>,
    pub zram: Vec<u8>,
    pub vdp: Vdp,
    pub audio: Audio,
    pub io: Io,
    pub z80: Option<Box<Z80>>,
    pub z80_time: u64,
    /// 68000 holds the Z80's bus ($A11100 bit 8).
    pub z80_busreq: bool,
    /// Z80 (and YM2612) held in reset ($A11200 bit 8 clear).
    pub z80_reset: bool,
    /// Z80 window into 68000 space: address bits 23-15.
    pub z80_bank: u32,
    z80_wait: u64,

    /// Master clock the 68000 has reached (start of its next instruction).
    pub cpu_time: u64,
    /// Master clock the current instruction started at.
    inst_start: u64,
    /// 68000 cycles the instruction had used before the current access.
    acc_cycles: u32,
    /// Master clocks the instruction has waited (FIFO, DMA).
    pub stall: u64,
    /// Last instruction word fetched (what the open data bus holds).
    last_fetch: u16,
    ym_busy_until: u64,
    /// The 32X, when attached.
    pub(crate) cd: Option<Box<crate::scd::Unit>>,
    pub mars: Option<Box<Adapter>>,
}

impl Bus {
    pub fn new(cart: Cart, pal: bool, mclk_hz: f64) -> Bus {
        Bus {
            cart,
            ram: vec![0; 0x10000],
            zram: vec![0; 0x2000],
            vdp: Vdp::new(pal),
            audio: Audio::new(mclk_hz),
            io: Io::new(),
            z80: Some(Box::new(Z80::new())),
            z80_time: 0,
            z80_busreq: false,
            z80_reset: true,
            z80_bank: 0,
            z80_wait: 0,
            cpu_time: 0,
            inst_start: 0,
            acc_cycles: 0,
            stall: 0,
            last_fetch: 0,
            ym_busy_until: 0,
            cd: None,
            mars: None,
        }
    }

    /// Prepare for the next 68000 instruction.
    #[inline]
    pub fn begin_instruction(&mut self) {
        self.inst_start = self.cpu_time;
        self.acc_cycles = 0;
        self.stall = 0;
    }

    /// The master clock of the access being made.
    #[inline]
    fn now(&self) -> u64 {
        self.inst_start + self.acc_cycles as u64 * 7 + self.stall
    }

    // ------------------------------------------------------------------
    // Keeping the other parts in step.

    /// Run the VDP up to `t` (bus DMA reads through the 68000 map).
    pub fn vdp_run(&mut self, t: u64) {
        let Bus { vdp, cart, ram, cd, .. } = self;
        vdp.run_until(t, &mut |a| dma_read(cart, ram, cd, a));
    }

    /// Run the VDP while `busy` holds; returns the time reached.
    fn vdp_wait(&mut self, busy: fn(&Vdp) -> bool) -> u64 {
        let Bus { vdp, cart, ram, cd, .. } = self;
        vdp.run_while(&mut |a| dma_read(cart, ram, cd, a), busy)
    }

    /// Bring the Z80 up to master clock `t`.
    pub fn z80_sync(&mut self, t: u64) {
        if self.z80_time >= t {
            return;
        }
        if self.z80_reset || self.z80_busreq {
            self.z80_time = t;
            return;
        }
        // The VDP's vertical interrupt drives the Z80's INT line.
        self.vdp_run(t);
        let mut z = self.z80.take().expect("Z80 present");
        while self.z80_time < t {
            let vt = self.vdp.vint_time;
            z.irq_line = vt > 0 && self.z80_time >= vt && self.z80_time < vt + LINE_MCLK;
            let c = z.step(&mut ZView(self));
            self.z80_time += c as u64 * 15 + std::mem::take(&mut self.z80_wait);
        }
        self.z80 = Some(z);
    }

    /// Bring the sound chips up to `t`.
    #[inline]
    fn audio_run(&mut self, t: u64) {
        self.audio.run_until(t);
    }

    fn ym_read(&mut self, t: u64) -> u8 {
        self.audio_run(t);
        self.audio.ym.status() | if t < self.ym_busy_until { 0x80 } else { 0 }
    }

    fn ym_write(&mut self, port: u8, v: u8, t: u64) {
        // Games that drive the chip from the 68000 leave the Z80 in reset
        // all along: entering reset clears the chip, holding it there
        // does not block writes.
        self.audio_run(t);
        self.audio.ym.write(port & 3, v);
        if port & 1 != 0 {
            self.ym_busy_until = t + YM_BUSY_MCLK;
        }
    }

    fn psg_write(&mut self, v: u8, t: u64) {
        self.audio_run(t);
        self.audio.psg.write(v);
    }

    // ------------------------------------------------------------------
    // 68000 side.

    fn set_busreq(&mut self, on: bool) {
        let t = self.now();
        self.z80_sync(t);
        // CD startup code can poll both edges of BUSACK. Allow the Z80
        // to complete an instruction before reporting the bus grant.
        if on && let Some(cd) = &mut self.cd
            && (!self.z80_busreq || t > cd.z80_grant + 360)
        {
            cd.z80_grant = t + 24 * 15;
        }
        self.z80_busreq = on;
    }

    fn set_z80_reset(&mut self, held: bool) {
        let t = self.now();
        self.z80_sync(t);
        if held && !self.z80_reset {
            self.audio_run(t);
            self.audio.ym.reset();
        }
        if held {
            if let Some(z) = self.z80.as_mut() {
                z.reset();
            }
        }
        self.z80_reset = held;
    }

    /// $A00000-$A0FFFF from the 68000.
    fn z80_area_read(&mut self, addr: u32) -> u8 {
        let t = self.now();
        self.z80_sync(t);
        let a = addr & 0x7FFF;
        match a {
            0x0000..=0x3FFF => self.zram[a as usize & 0x1FFF],
            0x4000..=0x5FFF => self.ym_read(t),
            _ => 0xFF,
        }
    }

    fn z80_area_write(&mut self, addr: u32, v: u8) {
        let t = self.now();
        self.z80_sync(t);
        let a = addr & 0x7FFF;
        match a {
            0x0000..=0x3FFF => self.zram[a as usize & 0x1FFF] = v,
            0x4000..=0x5FFF => self.ym_write(a as u8, v, t),
            0x6000..=0x60FF => self.bank_write(v),
            0x7F11 | 0x7F13 | 0x7F15 | 0x7F17 => self.psg_write(v, t),
            _ => {}
        }
    }

    /// The bank register takes one bit per write, shifting in from the
    /// top (address bit 23).
    fn bank_write(&mut self, v: u8) {
        self.z80_bank = (self.z80_bank >> 1) | ((v as u32 & 1) << 8);
    }

    fn io_area_read8(&mut self, addr: u32) -> u8 {
        match addr & 0xFFFF {
            0x0000..=0x001F => {
                let t = self.now();
                let v = self.io.read(addr & 0x1F, t);
                if self.cd.is_some() && addr & 0x1e == 0 { v & !0x20 } else { v }
            }
            0x1100 | 0x1101 => {
                // Bus grant: 0 = the 68000 owns the Z80 bus.
                let t = self.now();
                self.z80_sync(t);
                // The CD boot sequence leaves the Z80 in reset. It cannot
                // assert BUSACK until software releases RESET.
                let granted = self.z80_busreq && self.cd.as_ref().is_none_or(|cd| self.now() >= cd.z80_grant);
                let open = (self.last_fetch >> 8) as u8;
                if addr & 1 == 0 {
                    (open & 0xFE) | (!granted as u8)
                } else {
                    self.last_fetch as u8
                }
            }
            _ => {
                if addr & 1 == 0 {
                    (self.last_fetch >> 8) as u8
                } else {
                    self.last_fetch as u8
                }
            }
        }
    }

    fn io_area_write8(&mut self, addr: u32, v: u8) {
        match addr & 0xFFFF {
            0x0000..=0x001F => {
                let t = self.now();
                self.io.write(addr & 0x1F, v, t);
            }
            0x1100 => self.set_busreq(v & 1 != 0),
            0x1200 => self.set_z80_reset(v & 1 == 0),
            0x3000..=0x30FF => self.cart.write_reg(addr, v),
            _ => {}
        }
    }

    fn vdp_read16(&mut self, addr: u32) -> u16 {
        let t = self.now();
        match addr & 0x1F {
            0x00..=0x03 => {
                self.vdp_run(t);
                if !self.vdp.fifo_empty() {
                    let t2 = self.vdp_wait(|v| !v.fifo_empty());
                    self.stall += t2.saturating_sub(t);
                }
                self.vdp.read_data()
            }
            0x04..=0x07 => {
                self.vdp_run(t);
                (self.vdp.status(t) & 0x03FF) | (self.last_fetch & 0xFC00)
            }
            0x08..=0x0F => {
                self.vdp_run(t);
                self.vdp.hv_counter(t)
            }
            _ => self.last_fetch,
        }
    }

    fn vdp_write16(&mut self, addr: u32, v: u16) {
        let t = self.now();
        match addr & 0x1F {
            0x00..=0x03 => {
                self.vdp_run(t);
                if self.vdp.fifo_full() {
                    let t2 = self.vdp_wait(Vdp::fifo_full);
                    self.stall += t2.saturating_sub(t);
                }
                self.vdp.write_data(v);
            }
            0x04..=0x07 => {
                self.vdp_run(t);
                if self.vdp.write_control(v) {
                    // Bus DMA: the 68000 waits until the last word is read.
                    let t2 = self.vdp_wait(Vdp::dma_feeding);
                    self.stall += t2.saturating_sub(t);
                }
            }
            0x10..=0x17 => self.psg_write(v as u8, t),
            _ => {}
        }
    }

    #[inline]
    fn valid_vdp(addr: u32) -> bool {
        // $C00000-$DFFFFF with address bits 15-8 clear mirror the ports.
        addr & 0xE7_00E0 == 0xC0_0000
    }

    /// Debug: bring everything to the 68000's clock.
    pub fn sync_all(&mut self) {
        let t = self.cpu_time;
        self.vdp_run(t);
        self.z80_sync(t);
        self.mars_sync(t);
        self.audio_run(t);
    }

    // ------------------------------------------------------------------
    // 32X.

    /// Bring the 32X up to master clock `t` and hand its sound to the
    /// mixer.
    #[inline]
    pub fn mars_sync(&mut self, t: u64) {
        if let Some(m) = self.mars.as_mut() {
            m.s.active_lines = self.vdp.active_lines();
            m.run_until(&self.cart, t);
            if !m.s.pwm_log.is_empty() {
                self.audio.ext_log.append(&mut m.s.pwm_log);
            }
        }
    }

    /// The adapter is enabled: the 68000 sees its vector ROM at
    /// $000000-$0000FF (the cartridge shows at $000100-$3FFFFF only in
    /// ROM-to-VRAM DMA mode, RV = 1).
    #[inline]
    fn mars_vectors(&self) -> bool {
        self.mars.as_ref().is_some_and(|m| m.s.aden)
    }

    /// $A130EC-$A130EF and $A15100-$A153FF with a 32X attached.
    #[inline]
    fn mars_io(&self, addr: u32) -> bool {
        self.mars.is_some() && matches!(addr & 0xFFFF, 0x30EC..=0x30EF | 0x5100..=0x53FF)
    }

    fn mars_vector16(&self, addr: u32) -> u16 {
        let m = self.mars.as_ref().expect("32X");
        let a = (addr & 0xFE) as usize;
        match a {
            0x70 => (m.s.hint_vector >> 16) as u16,
            0x72 => m.s.hint_vector as u16,
            _ => u16::from_be_bytes([m.s.vec_rom[a], m.s.vec_rom[a + 1]]),
        }
    }

    /// The level-4 vector is RAM.
    fn mars_vector_write(&mut self, addr: u32, v: u16, size: u8) {
        let m = self.mars.as_mut().expect("32X");
        let a = addr & 0xFF;
        if !(0x70..0x74).contains(&a) {
            return;
        }
        let sh = if size == 2 { (2 - (a & 2)) * 8 } else { (3 - (a & 3)) * 8 };
        let mask = if size == 2 { 0xFFFFu32 } else { 0xFF };
        m.s.hint_vector = (m.s.hint_vector & !(mask << sh)) | ((v as u32 & mask) << sh);
    }

    /// Cartridge offset of a 68000 access at $880000-$9FFFFF.
    #[inline]
    fn mars_rom(&self, addr: u32) -> u32 {
        self.mars.as_ref().expect("32X").rom_offset(addr)
    }

    fn mars_read16(&mut self, addr: u32) -> u16 {
        let t = self.now();
        self.mars_sync(t);
        let (v, wait) = self.mars.as_mut().expect("32X").md_read16(addr);
        self.stall += wait as u64 * 7;
        v
    }

    fn mars_write(&mut self, addr: u32, v: u16, size: u8) {
        let t = self.now();
        self.mars_sync(t);
        let Bus { mars, cart, .. } = self;
        let wait = mars.as_mut().expect("32X").md_write(cart, addr, v, size);
        self.stall += wait as u64 * 7;
    }

    pub fn save(&self, w: &mut Writer) {
        if let Some(cd) = &self.cd { cd.save(w); }
        w.bytes(&self.ram);
        w.bytes(&self.zram);
        self.vdp.save(w);
        self.audio.save(w);
        self.io.save(w);
        self.cart.save(w);
        self.z80.as_ref().expect("Z80 present").save(w);
        w.u64(self.z80_time);
        w.bool(self.z80_busreq);
        w.bool(self.z80_reset);
        w.u32(self.z80_bank);
        w.u64(self.cpu_time);
        w.u16(self.last_fetch);
        w.u64(self.ym_busy_until);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        if let Some(cd) = &mut self.cd { cd.load(r)?; }
        r.bytes_into(&mut self.ram)?;
        r.bytes_into(&mut self.zram)?;
        self.vdp.load(r)?;
        self.audio.load(r)?;
        self.io.load(r)?;
        self.cart.load_state(r)?;
        self.z80.as_mut().expect("Z80 present").load(r)?;
        self.z80_time = r.u64()?;
        self.z80_busreq = r.bool()?;
        self.z80_reset = r.bool()?;
        self.z80_bank = r.u32()?;
        self.cpu_time = r.u64()?;
        self.last_fetch = r.u16()?;
        self.ym_busy_until = r.u64()?;
        Ok(())
    }
}

impl Bus {
    /// A word of ROM or work RAM, read without side effects.
    #[inline]
    fn program_word(&self, addr: u32) -> Option<u16> {
        let plain = self.cart.sram.is_none() && self.cart.eeprom.is_none();
        if addr < 0x40_0000 && plain {
            if (addr < 0x100 && self.mars.is_some()) || (self.cd.is_some() && crate::scd::Unit::maps(addr)) {
                return None;
            }
            Some(self.cart.peek16(addr))
        } else if addr >= 0xE0_0000 {
            let i = (addr & 0xFFFF) as usize;
            Some(u16::from_be_bytes([self.ram[i], self.ram[i + 1]]))
        } else if (0x88_0000..0xA0_0000).contains(&addr) && plain && self.mars.is_some() {
            Some(self.cart.peek16(self.mars_rom(addr)))
        } else {
            None
        }
    }
}

/// A word of 68000 memory for bus DMA.
fn dma_read(cart: &mut Cart, ram: &[u8], cd: &mut Option<Box<crate::scd::Unit>>, a: u32) -> u16 {
    let a = a & 0xFF_FFFE;
    if let Some(cd) = cd.as_mut().filter(|_| crate::scd::Unit::maps(a)) {
        // The VDP samples Word RAM one bus cycle late. The DMA
        // counter wraps within its current 128 KiB source window.
        let a = if (0x20_0000..0x24_0000).contains(&a) {
            (a & 0xfe_0000) | (a.wrapping_sub(2) & 0x1_ffff)
        } else { a };
        return u16::from_be_bytes([cd.read(a), cd.read(a+1)]);
    }
    match a {
        0..=0x3F_FFFF => cart.read16(a),
        0xE0_0000..=0xFF_FFFF => {
            let i = (a & 0xFFFF) as usize;
            u16::from_be_bytes([ram[i], ram[i + 1]])
        }
        _ => 0xFFFF,
    }
}

impl M68kBus for Bus {
    #[inline]
    fn read8(&mut self, addr: u32) -> u8 {
        if let Some(cd) = self.cd.as_mut().filter(|_| crate::scd::Unit::maps(addr)) {
            cd.run(self.inst_start + self.acc_cycles as u64 * 7 + self.stall);
            return cd.read(addr);
        }
        match addr >> 16 {
            0x00 if addr < 0x100 && self.mars_vectors() => {
                let w = self.mars_vector16(addr);
                if addr & 1 == 0 { (w >> 8) as u8 } else { w as u8 }
            }
            0x00..=0x3F => self.cart.read8(addr),
            0xE0..=0xFF => self.ram[(addr & 0xFFFF) as usize],
            0xA0 => self.z80_area_read(addr),
            0x84..=0x87 | 0xA1 if self.mars_io(addr) || (addr >> 16 != 0xA1 && self.mars.is_some()) => {
                let w = self.mars_read16(addr & !1);
                if addr & 1 == 0 { (w >> 8) as u8 } else { w as u8 }
            }
            0x88..=0x9F if self.mars.is_some() => {
                let o = self.mars_rom(addr);
                self.cart.read8(o)
            }
            0xA1 => self.io_area_read8(addr),
            0xC0..=0xDF if Self::valid_vdp(addr) => {
                let w = self.vdp_read16(addr & !1);
                if addr & 1 == 0 {
                    (w >> 8) as u8
                } else {
                    w as u8
                }
            }
            _ => {
                if addr & 1 == 0 {
                    (self.last_fetch >> 8) as u8
                } else {
                    self.last_fetch as u8
                }
            }
        }
    }

    #[inline]
    fn read16(&mut self, addr: u32) -> u16 {
        if let Some(cd) = self.cd.as_mut().filter(|_| crate::scd::Unit::maps(addr)) {
            cd.run(self.inst_start + self.acc_cycles as u64 * 7 + self.stall);
            return u16::from_be_bytes([cd.read(addr), cd.read(addr+1)]);
        }
        match addr >> 16 {
            0x00 if addr < 0x100 && self.mars_vectors() => self.mars_vector16(addr),
            0x00..=0x3F => self.cart.read16(addr),
            0x84..=0x87 | 0xA1 if self.mars_io(addr) || (addr >> 16 != 0xA1 && self.mars.is_some()) => {
                self.mars_read16(addr)
            }
            0x88..=0x9F if self.mars.is_some() => {
                let o = self.mars_rom(addr);
                self.cart.read16(o)
            }
            0xE0..=0xFF => {
                let i = (addr & 0xFFFF) as usize;
                u16::from_be_bytes([self.ram[i], self.ram[i + 1]])
            }
            0xA0 => {
                // The Z80 bus is a byte wide: the byte shows on both halves.
                let b = self.z80_area_read(addr) as u16;
                b << 8 | b
            }
            0xA1 => {
                if addr & 0xFFFF == 0x1100 {
                    let hi = self.io_area_read8(addr) as u16;
                    return hi << 8 | (self.last_fetch & 0xFF);
                }
                let b = self.io_area_read8(addr | 1) as u16;
                if addr & 0xFFE0 == 0 {
                    b << 8 | b
                } else {
                    self.last_fetch
                }
            }
            0xC0..=0xDF if Self::valid_vdp(addr) => self.vdp_read16(addr),
            _ => self.last_fetch,
        }
    }

    #[inline]
    fn write8(&mut self, addr: u32, val: u8) {
        if let Some(cd) = self.cd.as_mut().filter(|_| crate::scd::Unit::maps(addr)) {
            cd.run(self.inst_start + self.acc_cycles as u64 * 7 + self.stall);
            cd.write(addr, val); return;
        }
        match addr >> 16 {
            0x00 if addr < 0x100 && self.mars_vectors() => self.mars_vector_write(addr, val as u16, 1),
            0x00..=0x3F => self.cart.write8(addr, val),
            0x84..=0x87 | 0xA1 if self.mars_io(addr) || (addr >> 16 != 0xA1 && self.mars.is_some()) => {
                self.mars_write(addr, val as u16, 1)
            }
            0x88..=0x9F if self.mars.is_some() => {
                let o = self.mars_rom(addr);
                self.cart.write8(o, val)
            }
            0xE0..=0xFF => self.ram[(addr & 0xFFFF) as usize] = val,
            0xA0 => self.z80_area_write(addr, val),
            0xA1 => self.io_area_write8(addr, val),
            0xC0..=0xDF if Self::valid_vdp(addr) => {
                if (0x10..0x18).contains(&(addr & 0x1F)) {
                    if addr & 1 == 1 {
                        let t = self.now();
                        self.psg_write(val, t);
                    }
                } else {
                    // Byte writes reach the ports on both halves.
                    self.vdp_write16(addr & !1, (val as u16) << 8 | val as u16);
                }
            }
            _ => {}
        }
    }

    #[inline]
    fn write16(&mut self, addr: u32, val: u16) {
        if let Some(cd) = self.cd.as_mut().filter(|_| crate::scd::Unit::maps(addr)) {
            cd.run(self.inst_start + self.acc_cycles as u64 * 7 + self.stall);
            cd.write(addr, (val >> 8) as u8); if addr != 0xa1200e { cd.write(addr+1, val as u8); } return;
        }
        match addr >> 16 {
            0x00 if addr < 0x100 && self.mars_vectors() => self.mars_vector_write(addr, val, 2),
            0x00..=0x3F => self.cart.write16(addr, val),
            0x84..=0x87 | 0xA1 if self.mars_io(addr) || (addr >> 16 != 0xA1 && self.mars.is_some()) => {
                self.mars_write(addr, val, 2)
            }
            0x88..=0x9F if self.mars.is_some() => {
                let o = self.mars_rom(addr);
                self.cart.write16(o, val)
            }
            0xE0..=0xFF => {
                let i = (addr & 0xFFFF) as usize;
                self.ram[i] = (val >> 8) as u8;
                self.ram[i + 1] = val as u8;
            }
            // Only the upper byte reaches the Z80 side.
            0xA0 => self.z80_area_write(addr, (val >> 8) as u8),
            0xA1 => match addr & 0xFFFF {
                0x1100 | 0x1200 => self.io_area_write8(addr, (val >> 8) as u8),
                _ => self.io_area_write8(addr | 1, val as u8),
            },
            0xC0..=0xDF if Self::valid_vdp(addr) => self.vdp_write16(addr, val),
            _ => {}
        }
    }

    #[inline]
    fn fetch16(&mut self, addr: u32) -> u16 {
        let w = self.program_word(addr).unwrap_or_else(|| self.read16(addr));
        // The 68000 prefetches one word ahead: what the open data bus
        // holds during the instruction's operand accesses is the word
        // after this one.
        self.last_fetch = self.program_word((addr + 2) & 0xFF_FFFF).unwrap_or(w);
        w
    }

    fn int_ack(&mut self, level: u8) -> Option<u8> {
        let t = self.now();
        self.vdp_run(t);
        self.vdp.int_ack(level);
        None
    }

    #[inline]
    fn access_at(&mut self, cycles: u32) {
        self.acc_cycles = cycles;
    }

    /// The bus arbiter does not complete TAS's write cycle.
    fn tas_writes_back(&mut self) -> bool {
        false
    }
}

/// The Z80's view.
struct ZView<'a>(&'a mut Bus);

impl ZView<'_> {
    fn bank_addr(&self, a: u16) -> u32 {
        self.0.z80_bank << 15 | (a as u32 & 0x7FFF)
    }
}

impl Z80Bus for ZView<'_> {
    #[inline]
    fn read(&mut self, a: u16) -> u8 {
        let b = &mut *self.0;
        match a {
            0x0000..=0x3FFF => b.zram[a as usize & 0x1FFF],
            0x4000..=0x5FFF => {
                let t = b.z80_time;
                b.ym_read(t)
            }
            0x7F00..=0x7F1F => {
                let t = b.z80_time;
                let hv = b.vdp.hv_counter(t);
                match a & 0x1F {
                    0x08..=0x0F => {
                        if a & 1 == 0 {
                            (hv >> 8) as u8
                        } else {
                            hv as u8
                        }
                    }
                    _ => 0xFF,
                }
            }
            0x8000..=0xFFFF => {
                let addr = self.bank_addr(a);
                let b = &mut *self.0;
                b.z80_wait += Z80_BANK_WAIT;
                match addr {
                    0..=0x3F_FFFF => b.cart.read8(addr),
                    0xE0_0000..=0xFF_FFFF => b.ram[(addr & 0xFFFF) as usize],
                    0x88_0000..=0x9F_FFFF if b.mars.is_some() => {
                        let o = b.mars_rom(addr);
                        b.cart.read8(o)
                    }
                    0xA1_5100..=0xA1_53FF if b.mars.is_some() => {
                        let t = b.z80_time;
                        b.mars_sync(t);
                        let (w, _) = b.mars.as_mut().expect("32X").md_read16(addr & !1);
                        if addr & 1 == 0 { (w >> 8) as u8 } else { w as u8 }
                    }
                    _ => 0xFF,
                }
            }
            _ => 0xFF,
        }
    }

    #[inline]
    fn write(&mut self, a: u16, v: u8) {
        match a {
            0x0000..=0x3FFF => self.0.zram[a as usize & 0x1FFF] = v,
            0x4000..=0x5FFF => {
                let t = self.0.z80_time;
                self.0.ym_write(a as u8, v, t);
            }
            0x6000..=0x60FF => self.0.bank_write(v),
            0x7F11 | 0x7F13 | 0x7F15 | 0x7F17 => {
                let t = self.0.z80_time;
                self.0.psg_write(v, t);
            }
            0x8000..=0xFFFF => {
                let addr = self.bank_addr(a);
                let b = &mut *self.0;
                b.z80_wait += Z80_BANK_WAIT;
                match addr {
                    0..=0x3F_FFFF => b.cart.write8(addr, v),
                    0xE0_0000..=0xFF_FFFF => b.ram[(addr & 0xFFFF) as usize] = v,
                    0xC0_0011 | 0xC0_0013 | 0xC0_0015 | 0xC0_0017 => {
                        let t = b.z80_time;
                        b.psg_write(v, t);
                    }
                    0xA1_5100..=0xA1_53FF if b.mars.is_some() => {
                        let t = b.z80_time;
                        b.mars_sync(t);
                        let Bus { mars, cart, .. } = b;
                        mars.as_mut().expect("32X").md_write(cart, addr, v as u16, 1);
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn port_in(&mut self, _port: u16) -> u8 {
        0xFF
    }

    fn port_out(&mut self, _port: u16, _val: u8) {}
}
