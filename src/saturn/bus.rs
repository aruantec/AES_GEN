//! The Saturn's memory map as the two SH-2s see it, the SCU's DMA
//! transfers, the built-in start-up's host calls and the wait states.
//!
//! Physical map (SH-2 addresses with the cache-through bits folded, then
//! the 27 address bits the board decodes):
//! - $0000000-$00FFFFF boot ROM (512 KiB, mirrored)
//! - $0100000-$017FFFF SMPC (odd bytes), $0180000-$01FFFFF backup RAM
//!   (32 KiB on odd bytes)
//! - $0200000-$02FFFFF work RAM low (1 MiB)
//! - $1000000-$17FFFFF SINIT (a write = the slave's FRT input capture),
//!   $1800000-$1FFFFFF MINIT (the master's)
//! - $2000000-$4FFFFFF A-bus CS0 / CS1 (cartridge: none, reads $FF)
//! - $5800000-$58FFFFF A-bus CS2: the CD block
//! - $5A00000-$5BFFFFF SCSP (sound RAM + registers)
//! - $5C00000-$5DFFFFF VDP1 (VRAM, frame buffer, registers)
//! - $5E00000-$5FDFFFF VDP2 (VRAM, colour RAM, registers)
//! - $5FE0000-$5FEFFFF SCU registers
//! - $6000000-$7FFFFFF work RAM high (1 MiB, mirrored)
//!
//! B-bus devices are 16 bits wide: longword accesses are two word
//! accesses, high word first. Wait states (SH-2 clocks beyond the
//! instruction, our estimate of the bus timings in the SCU manual):
//! work RAM high 2 per access (a cache line fill = 4 accesses), work RAM
//! low 4, boot ROM 4, B-bus 12 (reads) / 4 (writes), A-bus 16.

use std::collections::BTreeMap;

use aruangen_sh2::{Board, FastRam};
use aruan_snap::{Reader, Result, Writer};

use super::cdblock::CdBlock;
use super::hle;
use super::scsp::Scsp;
use super::scu::{self, Scu};
use super::scudsp::{DspBus, ScuDsp};
use super::smpc::Smpc;
use super::vdp1::Vdp1;
use super::vdp2::Vdp2;

pub const WRAM_SIZE: usize = 0x10_0000;
pub const BRAM_SIZE: usize = 0x8000;

pub struct Bus {
    pub rom: Vec<u8>,
    /// The built-in start-up answers its port.
    pub hle: bool,
    pub wram_l: Box<[u8]>,
    pub wram_h: Box<[u8]>,
    /// Guest buffers written by built-in backup services during this CPU turn.
    pub bup_writes: Vec<(u32, u32)>,
    pub bram: Box<[u8]>,
    pub bram_dirty: bool,
    pub smpc: Smpc,
    pub cart: super::cart::Cart,
    pub scu: Scu,
    pub dsp: ScuDsp,
    pub cd: CdBlock,
    pub scsp: Scsp,
    pub vdp1: Vdp1,
    pub vdp2: Vdp2,
    /// Wait clocks of the accesses since the CPU last asked.
    wait: u32,
    /// Which CPU is running (0 master, 1 slave).
    pub cpu: usize,
    /// FRT input capture requested for [master, slave].
    pub capture: [bool; 2],
    /// Host port registers (R4-R7, answer).
    port: [u32; 6],
    /// Clock-mode change asked by SYS_CHGSYSCK (true = 352 mode).
    pub clock_request: Option<bool>,
    /// The AIP returned / the program asked for a reset.
    pub aip_done: bool,
    pub reset_request: bool,
    /// Machine time (SH-2 clocks) and the time sound / CD ran up to.
    pub now: u64,
    sound_at: u64,
    sound_acc: u64,
    pub hz: u64,
    cdda: Vec<i16>,
    /// Service calls without an answer (slot -> count) and exceptions.
    pub unknown: BTreeMap<u32, u32>,
    pub exceptions: Vec<String>,
    /// Calls to the built-in start-up (id -> count), for the report.
    pub calls: BTreeMap<u32, u32>,
    sound_irq: bool,
    /// Return address of the last host call (logs).
    caller: u32,
    /// SYS_CHGUIPR's installed table and the SCU masks saved by the
    /// interrupt dispatchers (bit 16 set = saved, 0 = nothing to restore).
    uipr: Option<[u32; 32]>,
    ims_stack: Vec<u32>,
    /// SCU interrupts the master accepted since the scheduler last
    /// counted them (statistics).
    pub acks: u64,
}

#[inline]
fn rd16(m: &[u8], o: usize) -> u16 {
    u16::from_be_bytes([m[o], m[o + 1]])
}

#[inline]
fn rd32(m: &[u8], o: usize) -> u32 {
    u32::from_be_bytes([m[o], m[o + 1], m[o + 2], m[o + 3]])
}

impl Bus {
    pub fn new(rom: Vec<u8>, hle: bool) -> Bus {
        let mut rom = rom;
        rom.resize(hle::ROM_SIZE, 0);
        Bus {
            rom,
            hle,
            wram_l: vec![0; WRAM_SIZE].into_boxed_slice(),
            bup_writes: Vec::new(),
            wram_h: vec![0; WRAM_SIZE].into_boxed_slice(),
            bram: vec![0; BRAM_SIZE].into_boxed_slice(),
            bram_dirty: false,
            smpc: Smpc::new(),
            cart: super::cart::Cart::default(),
            scu: Scu::new(),
            dsp: ScuDsp::new(),
            cd: CdBlock::new(),
            scsp: Scsp::new(),
            vdp1: Vdp1::new(),
            vdp2: Vdp2::new(),
            wait: 0,
            cpu: 0,
            capture: [false; 2],
            port: [0; 6],
            clock_request: None,
            aip_done: false,
            reset_request: false,
            now: 0,
            sound_at: 0,
            sound_acc: 0,
            hz: 26_846_587,
            cdda: Vec::new(),
            unknown: BTreeMap::new(),
            exceptions: Vec::new(),
            calls: BTreeMap::new(),
            sound_irq: false,
            caller: 0,
            uipr: None,
            ims_stack: Vec::new(),
            acks: 0,
        }
    }

    /// Run the CD block and the SCSP up to `now` (44.1 kHz samples).
    pub fn sync_sound(&mut self) {
        let dt = self.now.saturating_sub(self.sound_at);
        if dt == 0 {
            return;
        }
        self.sound_at = self.now;
        self.sound_acc += dt * 44_100;
        let n = (self.sound_acc / self.hz) as u32;
        self.sound_acc %= self.hz;
        if n == 0 {
            return;
        }
        self.cd.run(n);
        self.cdda.clear();
        self.cd.take_cdda(&mut self.cdda);
        self.scsp.run(n, &self.cdda);
        let irq = self.scsp.sh2_irq();
        if irq && !self.sound_irq {
            self.scu.raise(scu::SOUND_REQ);
            self.scu.factor(5);
        }
        self.sound_irq = irq;
    }

    // ---- 8 / 16 / 32-bit access ----------------------------------------

    pub fn read8(&mut self, a: u32) -> u8 {
        let a = a & 0x07FF_FFFF;
        match a >> 20 {
            0x00 => self.rom[a as usize & 0x7FFFF],
            0x01 => {
                if a & 0x80000 == 0 {
                    self.smpc.read8(a)
                } else if a & 1 == 1 {
                    self.bram[(a as usize & 0xFFFF) >> 1]
                } else {
                    0xFF
                }
            }
            0x02 => {
                self.wait += 4;
                self.wram_l[a as usize & 0xFFFFF]
            }
            0x60..=0x7F => self.wram_h[a as usize & 0xFFFFF],
            0x20..=0x4F => {
                self.wait += self.cart.wait(a);
                self.cart.read8(a)
            }
            _ => {
                let v = self.read16(a & !1);
                if a & 1 == 0 { (v >> 8) as u8 } else { v as u8 }
            }
        }
    }

    pub fn read16(&mut self, a: u32) -> u16 {
        let a = a & 0x07FF_FFFF;
        match a >> 20 {
            0x00 => {
                self.wait += 4;
                rd16(&self.rom, a as usize & 0x7FFFE)
            }
            0x01 => 0xFF00 | self.read8(a | 1) as u16,
            0x02 => {
                self.wait += 4;
                rd16(&self.wram_l, a as usize & 0xFFFFE)
            }
            0x58 => {
                self.wait += 16;
                self.sync_sound();
                self.cd.read16(a & 0xFFFFF)
            }
            0x5A | 0x5B => {
                self.wait += 12;
                self.sync_sound();
                self.scsp.read16((a - 0x05A0_0000) & 0x1FFFFF)
            }
            0x5C | 0x5D => {
                self.wait += 12;
                self.vdp1.read16((a - 0x05C0_0000) & 0x1FFFFF)
            }
            0x5E | 0x5F => {
                self.wait += 12;
                if a >= 0x05FE_0000 {
                    let v = self.scu_read(a & 0xFFFC);
                    if a & 2 == 0 { (v >> 16) as u16 } else { v as u16 }
                } else {
                    self.vdp2.read16((a - 0x05E0_0000) & 0x1FFFFF)
                }
            }
            0x60..=0x7F => {
                self.wait += 2;
                rd16(&self.wram_h, a as usize & 0xFFFFE)
            }
            0x20..=0x4F => {
                self.wait += self.cart.wait(a);
                self.cart.read16(a)
            }
            _ => 0,
        }
    }

    pub fn read32(&mut self, a: u32) -> u32 {
        let a = a & 0x07FF_FFFF;
        match a >> 20 {
            // The start-up's answer to its last host call.
            0x00 if self.hle && a & 0x7FFFF == hle::PORT_PHYS + hle::PORT_ANSWER => self.port[5],
            0x00 => {
                self.wait += 4;
                rd32(&self.rom, a as usize & 0x7FFFC)
            }
            0x02 => {
                self.wait += 4;
                rd32(&self.wram_l, a as usize & 0xFFFFC)
            }
            0x60..=0x7F => {
                self.wait += 2;
                rd32(&self.wram_h, a as usize & 0xFFFFC)
            }
            0x58 => {
                self.wait += 16;
                self.sync_sound();
                self.cd.read32(a & 0xFFFFF)
            }
            0x5E | 0x5F if a >= 0x05FE_0000 => {
                self.wait += 12;
                self.scu_read(a & 0xFFFC)
            }
            _ => (self.read16(a) as u32) << 16 | self.read16(a + 2) as u32,
        }
    }

    pub fn write8(&mut self, a: u32, v: u8) {
        let a = a & 0x07FF_FFFF;
        match a >> 20 {
            0x01 => {
                if a & 0x80000 == 0 {
                    self.sync_sound();
                    self.smpc.write8(a, v);
                } else if a & 1 == 1 {
                    let o = (a as usize & 0xFFFF) >> 1;
                    if self.bram[o] != v {
                        self.bram[o] = v;
                        self.bram_dirty = true;
                    }
                }
            }
            0x02 => {
                self.wait += 2;
                self.wram_l[a as usize & 0xFFFFF] = v;
            }
            0x10..=0x1F => self.init_write(a),
            0x5A | 0x5B => {
                self.wait += 4;
                self.sync_sound();
                self.scsp.write8((a - 0x05A0_0000) & 0x1FFFFF, v);
            }
            0x5C | 0x5D => {
                self.wait += 4;
                self.vdp1.write8((a - 0x05C0_0000) & 0x1FFFFF, v);
            }
            0x5E | 0x5F if a < 0x05FE_0000 => {
                self.wait += 4;
                self.vdp2.write8((a - 0x05E0_0000) & 0x1FFFFF, v);
            }
            0x60..=0x7F => self.wram_h[a as usize & 0xFFFFF] = v,
            0x20..=0x4F => {
                self.wait += self.cart.wait(a);
                self.cart.write8(a, v);
            }
            _ => {}
        }
    }

    pub fn write16(&mut self, a: u32, v: u16) {
        let a = a & 0x07FF_FFFF;
        match a >> 20 {
            0x01 => self.write8(a | 1, v as u8),
            0x02 => {
                self.wait += 2;
                let o = a as usize & 0xFFFFE;
                self.wram_l[o..o + 2].copy_from_slice(&v.to_be_bytes());
            }
            0x10..=0x1F => self.init_write(a),
            0x58 => {
                self.wait += 16;
                self.sync_sound();
                self.cd.write16(a & 0xFFFFF, v);
            }
            0x5A | 0x5B => {
                self.wait += 4;
                self.sync_sound();
                self.scsp.write16((a - 0x05A0_0000) & 0x1FFFFF, v);
            }
            0x5C | 0x5D => {
                self.wait += 4;
                self.vdp1.write16((a - 0x05C0_0000) & 0x1FFFFF, v);
            }
            0x5E | 0x5F => {
                self.wait += 4;
                if a >= 0x05FE_0000 {
                    // SCU registers are 32 bits wide; a word write
                    // replaces its half.
                    let r = a & 0xFFFC;
                    let old = self.scu_read(r);
                    let nv = if a & 2 == 0 {
                        (old & 0xFFFF) | (v as u32) << 16
                    } else {
                        (old & 0xFFFF_0000) | v as u32
                    };
                    self.scu_write(r, nv);
                } else {
                    self.vdp2.write16((a - 0x05E0_0000) & 0x1FFFFF, v);
                }
            }
            0x60..=0x7F => {
                let o = a as usize & 0xFFFFE;
                self.wram_h[o..o + 2].copy_from_slice(&v.to_be_bytes());
            }
            0x20..=0x57 => {
                self.wait += self.cart.wait(a);
                self.cart.write16(a, v);
            }
            _ => {}
        }
    }

    pub fn write32(&mut self, a: u32, v: u32) {
        let a = a & 0x07FF_FFFF;
        match a >> 20 {
            0x00 => {
                if self.hle && a & 0x7FFE0 == hle::PORT_PHYS {
                    self.port_write(a & 0x1F, v);
                }
            }
            0x02 => {
                self.wait += 2;
                let o = a as usize & 0xFFFFC;
                self.wram_l[o..o + 4].copy_from_slice(&v.to_be_bytes());
            }
            0x60..=0x7F => {
                let o = a as usize & 0xFFFFC;
                self.wram_h[o..o + 4].copy_from_slice(&v.to_be_bytes());
            }
            0x58 => {
                self.wait += 16;
                self.sync_sound();
                self.cd.write32(a & 0xFFFFF, v);
            }
            0x5E | 0x5F if a >= 0x05FE_0000 => {
                self.wait += 4;
                self.scu_write(a & 0xFFFC, v);
            }
            0x10..=0x1F => self.init_write(a),
            _ => {
                self.write16(a, (v >> 16) as u16);
                self.write16(a + 2, v as u16);
            }
        }
    }

    /// SINIT / MINIT: the other CPU's FRT input capture.
    fn init_write(&mut self, a: u32) {
        if a < 0x0180_0000 {
            self.capture[1] = true;
        } else {
            self.capture[0] = true;
        }
    }

    // ---- SCU registers, DSP, DMA ----------------------------------------

    fn scu_read(&mut self, r: u32) -> u32 {
        match r & 0xFC {
            0x80 => self.dsp.read_ppaf(),
            0x8C => self.dsp.read_pdd(),
            _ => self.scu.read(r & 0xFC),
        }
    }

    fn scu_write(&mut self, r: u32, v: u32) {
        match r & 0xFC {
            0x80 => self.dsp.write_ppaf(v),
            0x84 => self.dsp.write_ppd(v),
            0x88 => self.dsp.write_pda(v),
            0x8C => self.dsp.write_pdd(v),
            _ => {
                if let Some(level) = self.scu.write(r & 0xFC, v) {
                    self.dma(level);
                }
            }
        }
    }

    /// Run the DSP for `cycles` SH-2 clocks (it steps at half the clock).
    pub fn run_dsp(&mut self, cycles: u32) {
        if !self.dsp.running() {
            return;
        }
        let mut dsp = std::mem::take(&mut self.dsp);
        let end = dsp.run(cycles.div_ceil(2), &mut DspView { b: self });
        self.dsp = dsp;
        if end {
            self.scu.raise(scu::DSP_END);
        }
    }

    /// Requested DMA levels run now.
    pub fn run_dma_requests(&mut self) {
        while self.scu.dma_request != 0 {
            let l = self.scu.dma_request.trailing_zeros() as usize;
            self.scu.dma_request &= !(1 << l);
            self.dma(l);
        }
    }

    fn is_bbus(a: u32) -> bool {
        (0x05A0_0000..0x05FE_0000).contains(&(a & 0x07FF_FFFF))
    }

    /// One transfer of `count` bytes: reads by longword (the read address
    /// adds 4 or 0), writes by word to the B-bus (the write add per
    /// word) and by longword elsewhere.
    fn transfer(&mut self, mut src: u32, mut dst: u32, count: u32, radd: u32, wadd: u32) -> (u32, u32) {
        let bdst = Self::is_bbus(dst);
        let mut n = count;
        while n > 0 {
            if n < 4 || src & 3 != 0 {
                let w = self.read16(src & !1);
                let w = if src & 1 != 0 { w << 8 | (w >> 8) } else { w };
                self.write16(dst, w);
                src = src.wrapping_add(if radd != 0 { 2 } else { 0 });
                dst = dst.wrapping_add(wadd.max(if bdst { 0 } else { 2 }));
                n = n.saturating_sub(2);
                continue;
            }
            let v = self.read32(src);
            src = src.wrapping_add(radd);
            if bdst {
                self.write16(dst, (v >> 16) as u16);
                dst = dst.wrapping_add(wadd);
                self.write16(dst, v as u16);
                dst = dst.wrapping_add(wadd);
            } else if wadd == 2 {
                self.write16(dst, (v >> 16) as u16);
                self.write16(dst + 2, v as u16);
                dst = dst.wrapping_add(4);
            } else {
                self.write32(dst, v);
                dst = dst.wrapping_add(wadd);
            }
            n -= 4;
        }
        (src, dst)
    }

    fn dma(&mut self, l: usize) {
        let d = self.scu.dma[l];
        let saved = self.wait;
        let max = if l == 0 { 0x10_0000 } else { 0x1000 };
        let mut moved = 0u32;
        if d.indirect() {
            let mut table = d.write;
            for _ in 0..4096 {
                let count = self.read32(table) & 0xF_FFFF;
                let dst = self.read32(table + 4);
                let srcw = self.read32(table + 8);
                let count = if count == 0 { max } else { count };
                self.transfer(srcw & 0x07FF_FFFF, dst, count, d.read_add(), d.write_add());
                moved += count;
                table += 12;
                if srcw & 0x8000_0000 != 0 {
                    break;
                }
            }
            if d.mode & 0x100 != 0 {
                self.scu.dma[l].write = table;
            }
        } else {
            let count = if d.count == 0 { max } else { d.count };
            let (s, w) = self.transfer(d.read, d.write, count, d.read_add(), d.write_add());
            moved = count;
            if d.mode & 0x10000 != 0 {
                self.scu.dma[l].read = s;
            }
            if d.mode & 0x100 != 0 {
                self.scu.dma[l].write = w;
            }
        }
        self.wait = saved;
        // The bus time of the transfer (a longword every 2 clocks)
        // before the end interrupt.
        self.scu.dma_busy[l] = (moved / 2).max(8);
        self.scu.dma_end_due |= 1 << l;
    }

    // ---- the built-in start-up's port ------------------------------------

    fn port_write(&mut self, r: u32, v: u32) {
        let i = (r / 4) as usize;
        if r == hle::PORT_CALL {
            let ans = self.host_call(v);
            if std::env::var_os("AES_SAT_HLELOG").is_some() {
                eprintln!("  -> {ans:X}");
            }
            self.port[5] = ans;
        } else if i < 4 {
            self.port[i] = v;
        } else if i == 6 {
            self.caller = v;
        }
    }

    fn mem_r32(&mut self, a: u32) -> u32 {
        let w = self.wait;
        let v = self.read32(a);
        self.wait = w;
        v
    }

    fn mem_w32(&mut self, a: u32, v: u32) {
        let w = self.wait;
        self.write32(a, v);
        self.wait = w;
    }

    // SYS_CHGUIPR consumes the table at call time. Games may load
    // unrelated graphics into that same temporary memory afterwards.
    fn install_priorities(&mut self, addr: u32) {
        self.uipr = (addr != 0).then(|| {
            std::array::from_fn(|i| self.mem_r32(addr.wrapping_add(i as u32 * 4)))
        });
    }

    // A legacy state can be suspended in a V-blank callback which
    // interrupted the old, unguarded DMA entry before ID_ENTER. The
    // callback may itself be waiting for that completion. Requeue the
    // acknowledged vector and return through the matching register pops
    // so the preempted entry cannot deliver it a second time.
    pub(super) fn resume_dma_entry(&mut self, sp: u32, vbr: u32) {
        if !self.hle || vbr != hle::MASTER_VBR || self.ims_stack.len() != 1
            || sp & 3 != 0 || !(0x0600_0000..=0x060f_fe00).contains(&sp)
        {
            return;
        }
        // Only recognize our own dispatcher frames. The inner entry
        // saved 11 registers after the SH-2 stacked PC and SR.
        let base = hle::DISPATCH[0];
        let mut callback = false;
        for ret in (sp + 48..sp + 256).step_by(4) {
            callback |= self.mem_r32(ret - 48) == base + 0x3a;
            if !callback {
                continue;
            }
            let vector = self.mem_r32(ret - 4);
            let pc = self.mem_r32(ret);
            let sr = self.mem_r32(ret + 4);
            if !(0x49..=0x4b).contains(&vector) || !(base + 4..=base + 18).contains(&pc)
                || pc & 1 != 0 || sr & !0x303 != (scu::level_of(vector - 0x40) as u32) << 4
                || self.mem_r32(vbr + vector * 4) != hle::dispatcher(0, vector)
                || self.scu.dma_busy[(0x4b - vector) as usize] != 0
                || (self.scu.ims | self.scu.ist) & (1 << (vector - 0x40)) != 0
            {
                continue;
            }
            let saved = (pc - base) / 2;
            // Both prologues must have saved the same live registers.
            if !(0..saved).all(|i| {
                self.mem_r32(ret + 8 + i * 4) == self.mem_r32(ret - 8 - (saved - i) * 4)
            }) {
                continue;
            }
            self.mem_w32(ret, base + 0x40 + (9 - saved) * 2);
            self.scu.raise(vector - 0x40);
            break;
        }
    }

    fn host_call(&mut self, id: u32) -> u32 {
        *self.calls.entry(id).or_insert(0) += 1;
        let [a0, a1, ..] = self.port;
        if std::env::var_os("AES_SAT_HLELOG").is_some() {
            eprintln!(
                "hle call {id:X} cpu {} from {:08X} args {a0:08X} {a1:08X} {:08X} {:08X}",
                self.cpu, self.caller, self.port[2], self.port[3]
            );
        }
        let cpu = self.cpu;
        match id {
            // SYS_SETUINT (num, handler)
            0x40 => {
                self.mem_w32(hle::USER_TABLE[cpu] + (a0 & 0x7F) * 4, a1);
                0
            }
            // SYS_GETUINT
            0x41 => self.mem_r32(hle::USER_TABLE[cpu] + (a0 & 0x7F) * 4),
            // SYS_SETSINT (num, handler): the vector itself (0 = ours).
            0x44 => {
                let vbr = if cpu == 0 { hle::MASTER_VBR } else { hle::SLAVE_VBR };
                let h = if a1 == 0 { hle::dispatcher(cpu, a0 & 0x7F) } else { a1 };
                self.mem_w32(vbr + (a0 & 0xFF) * 4, h);
                0
            }
            // SYS_GETSINT
            0x45 => {
                let vbr = if cpu == 0 { hle::MASTER_VBR } else { hle::SLAVE_VBR };
                self.mem_r32(vbr + (a0 & 0xFF) * 4)
            }
            // SYS_CHGSYSCK (0 = 320 mode, 1 = 352 mode)
            0x48 => {
                self.mem_w32(hle::SYSCK_VAR, a0 & 1);
                self.clock_request = Some(a0 & 1 != 0);
                0
            }
            // SYS_TASSEM: 1 when the semaphore was free (now taken).
            0x4C => {
                let a = hle::SEMAPHORES + (a0 & 0xFF);
                let o = a as usize & 0xFFFFF;
                if self.wram_h[o] & 0x80 == 0 {
                    self.wram_h[o] |= 0x80;
                    1
                } else {
                    0
                }
            }
            // SYS_CLRSEM
            0x4D => {
                let o = (hle::SEMAPHORES + (a0 & 0xFF)) as usize & 0xFFFFF;
                self.wram_h[o] = 0;
                0
            }
            // $06000340: SYS_SETSCUMSK (mask).
            0x50 => {
                self.mem_w32(hle::SCU_MASK_VAR, a0);
                self.scu.ims = a0 & 0xBFFF;
                0
            }
            // $06000344: SYS_CHGSCUMSK (and, or) — mask = mask & and | or.
            // (Games call it with one argument and zero in R5 as well.)
            0x51 => {
                let m = (self.mem_r32(hle::SCU_MASK_VAR) & a0) | a1;
                self.mem_w32(hle::SCU_MASK_VAR, m);
                self.scu.ims = m & 0xBFFF;
                0
            }
            // SYS_CHKMPEG: no MPEG card.
            0x1D => 0xFFFF_FFFF,
            // $06000280: SYS_CHGUIPR (the interrupt priority table: 32
            // SCU masks, one per SCU interrupt). Panzer Dragoon waits in
            // its V-blank routine for a DMA-end interrupt its entry
            // allows.
            0x20 => {
                self.install_priorities(a0);
                0
            }
            hle::ID_ENTER => {
                let v = a0 & 0x7F;
                if cpu == 0 && (0x40..0x60).contains(&v) {
                    // System library guide, SYS_CHGUIPR: each table long
                    // holds the SR value the routine starts with (upper
                    // word) and an SCU mask ORed with the current mask set
                    // value (the SYS_SETSCUMSK / SYS_CHGSCUMSK variable)
                    // and written to IMS at its start. Without a table the
                    // start-up's own masks the routine's level and below.
                    let (sr, m) = if let Some(table) = &self.uipr {
                        let e = table[(v - 0x40) as usize];
                        ((e >> 16) & 0xF0, e & 0xFFFF)
                    } else {
                        let bit = if v < 0x50 { v - 0x40 } else { v - 0x50 + 16 };
                        let own = scu::level_of(bit);
                        let mut m = 0;
                        for j in 0..14 {
                            if scu::level_of(j) <= own {
                                m |= 1 << j;
                            }
                        }
                        if own >= 7 {
                            m |= 0x8000;
                        }
                        (0, m)
                    };
                    self.ims_stack.push(m | 0x1_0000);
                    let var = self.mem_r32(hle::SCU_MASK_VAR);
                    self.scu.ims = (m | var) & 0xBFFF;
                    sr
                } else {
                    self.ims_stack.push(0);
                    0xFFFF_FFFF
                }
            }
            hle::ID_LEAVE => {
                // Back to the mask of the routine interrupted (or the
                // program's), recomputed from the current mask set value:
                // a mask the routine changed with SYS_CHGSCUMSK stays.
                if let Some(m) = self.ims_stack.pop()
                    && m != 0
                {
                    let outer = self.ims_stack.iter().rev().find(|&&e| e != 0).map_or(0, |e| e & 0xFFFF);
                    let var = self.mem_r32(hle::SCU_MASK_VAR);
                    self.scu.ims = (outer | var) & 0xBFFF;
                }
                0
            }
            hle::ID_AIP_DONE => {
                self.aip_done = true;
                0
            }
            hle::ID_MASTER_RESET => {
                self.reset_request = true;
                0
            }
            id if (hle::ID_EXCEPTION..hle::ID_EXCEPTION + 256).contains(&id) => {
                if self.exceptions.len() < 32 {
                    self.exceptions.push(format!(
                        "{} exception vector {} (R4 {:08X} R5 {:08X})",
                        if cpu == 0 { "master" } else { "slave" },
                        id - hle::ID_EXCEPTION,
                        a0,
                        a1
                    ));
                }
                0
            }
            super::bup::ID_INIT => {
                let p = self.port;
                super::bup::init(self, p)
            }
            id => {
                if super::bup::ids().contains(&id) {
                    let p = self.port;
                    return super::bup::call(self, id, p);
                }
                *self.unknown.entry(0x0600_0200 + id * 4).or_insert(0) += 1;
                0
            }
        }
    }

    pub fn take_wait(&mut self) -> u32 {
        std::mem::take(&mut self.wait)
    }

    pub fn save(&self, w: &mut Writer) {
        w.u8(3);
        w.bytes(&self.wram_l);
        w.bytes(&self.wram_h);
        w.bytes(&self.bram);
        self.smpc.save(w);
        self.scu.save(w);
        self.dsp.save(w);
        self.cd.save(w);
        self.scsp.save(w);
        self.vdp1.save(w);
        self.vdp2.save(w);
        w.u32s(&self.port);
        w.bool(self.capture[0]);
        w.bool(self.capture[1]);
        w.u64(self.now);
        w.u64(self.sound_at);
        w.u64(self.sound_acc);
        w.u64(self.hz);
        w.bool(self.sound_irq);
        w.bool(self.aip_done);
        w.bool(self.uipr.is_some());
        if let Some(table) = &self.uipr {
            for &entry in table {
                w.u32(entry);
            }
        }
        w.u32s(&self.ims_stack);
        self.cart.save(w);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<u8> {
        let ver = r.u8()?;
        if !(1..=3).contains(&ver) {
            return Err("bus state version".into());
        }
        r.bytes_into(&mut self.wram_l)?;
        r.bytes_into(&mut self.wram_h)?;
        r.bytes_into(&mut self.bram)?;
        self.smpc.load(r)?;
        self.scu.load(r)?;
        self.dsp.load(r)?;
        self.cd.load(r)?;
        self.scsp.load(r)?;
        self.vdp1.load(r)?;
        self.vdp2.load(r)?;
        let p = r.u32s()?;
        if p.len() == 6 {
            self.port.copy_from_slice(&p);
        }
        self.capture = [r.bool()?, r.bool()?];
        self.now = r.u64()?;
        self.sound_at = r.u64()?;
        self.sound_acc = r.u64()?;
        self.hz = r.u64()?;
        self.sound_irq = r.bool()?;
        self.aip_done = r.bool()?;
        if ver < 3 {
            self.install_priorities(r.u32()?);
        } else if r.bool()? {
            let mut table = [0; 32];
            for entry in &mut table {
                *entry = r.u32()?;
            }
            self.uipr = Some(table);
        } else {
            self.uipr = None;
        }
        self.ims_stack = r.u32s()?;
        if ver >= 2 {
            self.cart.load(r)?;
        } else {
            self.cart = super::cart::Cart::default();
        }
        Ok(ver)
    }
}

/// The DSP's DMA view: the bus without wait accounting.
struct DspView<'a> {
    b: &'a mut Bus,
}

impl DspBus for DspView<'_> {
    fn read32(&mut self, addr: u32) -> u32 {
        self.b.mem_r32(addr)
    }
    fn write32(&mut self, addr: u32, v: u32) {
        self.b.mem_w32(addr, v);
    }
    fn write16(&mut self, addr: u32, v: u16) {
        // B-bus halves go out as word writes (no read-modify-write).
        let w = self.b.wait;
        self.b.write16(addr, v);
        self.b.wait = w;
    }
}

/// One SH-2's view of the board.
pub struct View<'a> {
    pub b: &'a mut Bus,
}

impl Board for View<'_> {
    #[inline]
    fn read8(&mut self, a: u32) -> u8 {
        self.b.read8(a)
    }
    #[inline]
    fn read16(&mut self, a: u32) -> u16 {
        self.b.read16(a)
    }
    #[inline]
    fn read32(&mut self, a: u32) -> u32 {
        self.b.read32(a)
    }
    #[inline]
    fn write8(&mut self, a: u32, v: u8) {
        self.b.write8(a, v)
    }
    #[inline]
    fn write16(&mut self, a: u32, v: u16) {
        self.b.write16(a, v)
    }
    #[inline]
    fn write32(&mut self, a: u32, v: u32) {
        self.b.write32(a, v)
    }
    fn read_line(&mut self, a: u32, out: &mut [u32; 4]) {
        let a = a & 0x07FF_FFF0;
        if a >> 20 >= 0x60 {
            let o = a as usize & 0xFFFF0;
            for (i, w) in out.iter_mut().enumerate() {
                *w = rd32(&self.b.wram_h, o + i * 4);
            }
            self.b.wait += 8;
        } else {
            for (i, w) in out.iter_mut().enumerate() {
                *w = self.b.read32(a + i as u32 * 4);
            }
        }
    }
    #[inline]
    fn take_wait(&mut self) -> u32 {
        self.b.take_wait()
    }
    /// The master's IRL: the level of the SCU's highest unmasked
    /// interrupt (the slave's interrupts are direct requests).
    #[inline]
    fn irl(&mut self) -> u8 {
        if self.b.cpu == 0 { self.b.scu.pending().map_or(0, |(_, l, _)| l) } else { 0 }
    }
    /// The SCU supplies the vector (external vector mode) and the
    /// accepted source leaves IST.
    fn int_ack(&mut self, _level: u8) -> Option<u8> {
        if self.b.cpu != 0 {
            return None;
        }
        let (bit, _, v) = self.b.scu.pending()?;
        self.b.scu.acknowledge(bit);
        self.b.acks += 1;
        Some(v)
    }
    /// Work RAM low and high: no side effects, fixed waits.
    fn is_plain_memory(&mut self, a: u32) -> bool {
        matches!((a & 0x07FF_FFFF) >> 20, 0x02 | 0x60..=0x7F)
    }
    /// Work RAM high (mirrored over $6000000-$7FFFFFF): reads of words and
    /// longs wait 2, bytes and writes 0 (see `read*` / `write*`).
    fn fast_ram(&mut self) -> Option<FastRam> {
        Some(FastRam {
            ptr: self.b.wram_h.as_mut_ptr(),
            area_mask: 0x0600_0000,
            area_val: 0x0600_0000,
            off_mask: WRAM_SIZE as u32 - 1,
            read_wait: [0, 2, 2],
            write_wait: [0, 0, 0],
        })
    }
}
