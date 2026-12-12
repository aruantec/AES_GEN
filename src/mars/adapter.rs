//! The 32X block: both SH-2s and everything on their bus (boot ROMs,
//! system registers, SDRAM, the VDP and PWM), the communication ports,
//! the interrupt lines, the 68000-to-SH-2 DREQ FIFO, and the scheduler
//! that keeps the two SH-2s in step with the Mega Drive.
//!
//! Time: the adapter counts "ticks" of a third of a master clock, so a
//! 68000 cycle is 21 ticks, an SH-2 cycle 7 (the SH-2 runs at three
//! times the 68000's clock) and a line 10260.
//!
//! Scheduling: the Mega Drive side drives. Before the 68000 touches the
//! 32X (and at every video event) the SH-2s are run up to the 68000's
//! clock, so every 68000 access sees the SH-2s exactly where they are at
//! that moment and vice versa (the SH-2s never run ahead of the 68000).
//! Between those points the two SH-2s run in turns of `SLICE` clocks:
//! what one writes, the other sees at most one slice late.

use aruan_sh2::soc::{Board, Sh7604};
use aruan_snap::{Reader, Writer};

use super::boot;
use super::pwm::Pwm;
use super::vdp::Vdp32;
use crate::md::Cart;

/// Ticks per master clock, SH-2 clock, line.
pub const TICKS_PER_MCLK: u64 = 3;
pub const TICKS_PER_SH2: u64 = 7;
pub const LINE_TICKS: u64 = 3420 * TICKS_PER_MCLK;
/// Offset in a line where the horizontal blank starts (end of the
/// 320-dot display), and where the vertical blank flag changes.
pub(crate) const HBLANK_AT: u64 = 2560 * TICKS_PER_MCLK;
const VBLANK_EDGE_AT: u64 = (2560 + 224) * TICKS_PER_MCLK;

/// SH-2 clocks per turn when both CPUs run.
pub const SLICE: u64 = 24;

pub const SDRAM_SIZE: usize = 256 * 1024;

/// Interrupt pending bits.
const P_VRES: u8 = 16;
const P_V: u8 = 8;
const P_H: u8 = 4;
const P_CMD: u8 = 2;
const P_PWM: u8 = 1;

/// Wait cycles of SH-2 accesses (bus cycle beyond the instruction's own
/// state, plus the waits the hardware manual lists).
const W_BOOT: u32 = 2;
const W_SYS: u32 = 2;
const W_VDP: u32 = 6;
const W_FB_READ: u32 = 6;
const W_FB_WRITE: u32 = 2;
const W_ROM: u32 = 7;
const W_SDRAM_READ: u32 = 11;
const W_SDRAM_LINE: u32 = 12;
const W_SDRAM_WRITE: u32 = 1;

/// The 68000-to-SH-2 FIFO: two blocks of four words. The 68000 fills
/// one while the SH-2 side drains the other; DREQ is up while a full
/// block waits.
#[derive(Clone, Default)]
pub struct Fifo {
    data: [[u16; 4]; 2],
    count: [u8; 2],
    wblk: usize,
    rblk: usize,
    rpos: usize,
}

impl Fifo {
    fn full(&self) -> bool {
        self.count[self.wblk] == 4
    }
    fn ready(&self) -> bool {
        self.count[self.rblk] == 4
    }
    fn push(&mut self, v: u16) -> bool {
        if self.full() {
            return false;
        }
        let b = self.wblk;
        self.data[b][self.count[b] as usize] = v;
        self.count[b] += 1;
        if self.count[b] == 4 {
            self.wblk ^= 1;
        }
        true
    }
    fn pop(&mut self) -> u16 {
        if !self.ready() {
            return 0;
        }
        let v = self.data[self.rblk][self.rpos];
        self.rpos += 1;
        if self.rpos == 4 {
            self.count[self.rblk] = 0;
            self.rpos = 0;
            self.rblk ^= 1;
        }
        v
    }
}

/// Everything the SH-2s share (all but the CPUs themselves).
pub struct Shared {
    pub sdram: Vec<u8>,
    pub boot: [Vec<u8>; 2],
    /// The 68000 vector ROM shown at $000000 while the adapter is on.
    pub vec_rom: [u8; 256],
    /// The RAM-backed level-4 vector.
    pub hint_vector: u32,
    /// Real boot ROMs in use (else the built-in start-up).
    pub real_bios: bool,

    pub aden: bool,
    /// The SH-2s are out of reset.
    pub res: bool,
    /// VDP access: false = 68000, true = SH-2.
    pub fm: bool,
    /// ROM to VRAM DMA: the 68000 sees the cartridge at $000000.
    pub rv: bool,
    pub bank: u8,
    pub comm: [u16; 8],
    /// DREQ: 68S, source, destination, length (words to send), FIFO.
    pub dreq_on: bool,
    pub dreq_src: u32,
    pub dreq_dst: u32,
    pub dreq_len: u16,
    /// Words the SH-2 side still has to take.
    dreq_left: u16,
    pub fifo: Fifo,
    pub sega_tv: u16,

    /// Per CPU: interrupt masks (V H CMD PWM in bits 3-0) and pending.
    pub mask: [u8; 2],
    pub pend: [u8; 2],
    /// H interrupts also during the vertical blank.
    pub hen: bool,
    pub hcount: u8,
    hcounter: u8,

    pub vdp: Vdp32,
    pub pwm: Pwm,
    /// PWM DMA requests not yet served.
    pwm_dreq: u32,
    /// PWM output changes (master clock, left, right) for the mixer.
    pub pwm_log: Vec<(u64, [f32; 2])>,

    /// An SH-2 wrote a PWM register (the counter may have to start).
    pwm_dirty: bool,
    /// Bytes on the serial line between the SH-2s (to master, to slave).
    sci_mail: [Vec<u8>; 2],
    /// Wait cycles of the CPU running now.
    wait: u32,
    /// Ticks of the CPU running now (for the VDP status).
    now: u64,
    pub total_lines: u32,
    pub active_lines: u32,
    /// Debug: SDRAM byte range whose SH-2 writes are logged (with the
    /// CPU, its PC and the value) into `watch_log`.
    pub watch: Option<(u32, u32)>,
    pub watch_log: Vec<String>,
    /// PC of the instruction running now (for the watch log).
    pc: u32,
    /// Statistics: FIFO words read by the SH-2s, PWM DMA transfers,
    /// serial characters, CMD interrupts raised.
    pub counts: [u64; 4],
}

/// The 32X adapter.
pub struct Adapter {
    pub cpu: [Sh7604; 2],
    pub s: Shared,
    /// Where each SH-2 has got to (ticks).
    pub time: [u64; 2],
    /// The adapter's own clock (events processed up to here).
    pub now: u64,
    /// Next line event: absolute line and phase (0 line start, 1
    /// horizontal blank, 2 vertical blank edge).
    ev_line: u64,
    ev_phase: u8,
    /// Next PWM cycle (ticks), u64::MAX when the counter is stopped.
    pwm_next: u64,
    /// Lines drawn this frame (the last one finished at the vertical
    /// blank).
    pub frame_lines: usize,
    pub stats: Stats,
    /// Debug: stop points per CPU; the CPU's state is copied into
    /// `break_hit` the first time it is about to run that address.
    pub break_pc: [Option<u32>; 2],
    pub break_hit: [Option<aruan_sh2::Sh2>; 2],
    /// Debug: the last instructions of each CPU (pc, sr, r0, r1), kept
    /// when `trace_len` is non-zero.
    pub trace_len: usize,
    pub trace: [std::collections::VecDeque<(u32, u32, u32, u32)>; 2],
}

#[derive(Default, Clone, Copy, Debug)]
pub struct Stats {
    pub steps: [u64; 2],
    pub slept: [u64; 2],
    pub vints: u64,
}

/// Bytes of a boot ROM image, mirrored.
#[inline]
fn rom_byte(v: &[u8], a: u32) -> u8 {
    v[a as usize & (v.len() - 1)]
}

impl Adapter {
    /// `bios`: (master, slave, 68000 vectors) images, or None for the
    /// built-in start-up.
    pub fn new(pal: bool, bios: Option<(Vec<u8>, Vec<u8>, Vec<u8>)>) -> Adapter {
        let (boot, vec_rom, real) = match bios {
            Some((m, s, g)) => {
                let mut v = [0u8; 256];
                v[..g.len().min(256)].copy_from_slice(&g[..g.len().min(256)]);
                ([m, s], v, true)
            }
            None => ([boot::master(), boot::slave()], boot::vector_rom(), false),
        };
        let hint = u32::from_be_bytes([vec_rom[0x70], vec_rom[0x71], vec_rom[0x72], vec_rom[0x73]]);
        Adapter {
            cpu: [Sh7604::new(false), Sh7604::new(true)],
            s: Shared {
                sdram: vec![0; SDRAM_SIZE],
                boot,
                vec_rom,
                hint_vector: hint,
                real_bios: real,
                aden: false,
                res: false,
                fm: false,
                rv: false,
                bank: 0,
                comm: [0; 8],
                dreq_on: false,
                dreq_src: 0,
                dreq_dst: 0,
                dreq_len: 0,
                dreq_left: 0,
                fifo: Fifo::default(),
                sega_tv: 0,
                mask: [0; 2],
                pend: [0; 2],
                hen: false,
                hcount: 0,
                hcounter: 0,
                vdp: Vdp32::new(pal),
                pwm: Pwm::new(),
                pwm_dreq: 0,
                pwm_log: Vec::new(),
                pwm_dirty: false,
                sci_mail: [Vec::new(), Vec::new()],
                wait: 0,
                now: 0,
                total_lines: if pal { 313 } else { 262 },
                active_lines: 224,
                watch: None,
                watch_log: Vec::new(),
                pc: 0,
                counts: [0; 4],
            },
            time: [0; 2],
            now: 0,
            ev_line: 0,
            ev_phase: 0,
            pwm_next: u64::MAX,
            frame_lines: 0,
            stats: Stats::default(),
            break_pc: [None; 2],
            break_hit: [None, None],
            trace_len: 0,
            trace: Default::default(),
        }
    }

    // ------------------------------------------------------------------
    // Beam position.

    fn line_of(s: &Shared, t: u64) -> (u64, u64) {
        let l = t / LINE_TICKS;
        (l % s.total_lines as u64, t % LINE_TICKS)
    }

    /// (vertical blank, horizontal blank) at `t`.
    fn blanks(s: &Shared, t: u64) -> (bool, bool) {
        let (line, off) = Self::line_of(s, t);
        let act = s.active_lines as u64;
        let last = s.total_lines as u64 - 1;
        let vb = if line == act - 1 {
            off >= VBLANK_EDGE_AT
        } else if line == last {
            off < VBLANK_EDGE_AT
        } else {
            line >= act
        };
        (vb, off >= HBLANK_AT)
    }

    fn ev_time(&self) -> u64 {
        self.ev_line * LINE_TICKS
            + match self.ev_phase {
                0 => 0,
                1 => HBLANK_AT,
                _ => VBLANK_EDGE_AT,
            }
    }

    // ------------------------------------------------------------------
    // Running.

    /// Bring the SH-2s and the adapter up to master clock `t`.
    pub fn run_until(&mut self, cart: &Cart, t_mclk: u64) {
        let target = t_mclk * TICKS_PER_MCLK;
        while self.now < target {
            let ev = self.ev_time().min(self.pwm_next);
            let until = ev.max(self.now).min(target);
            self.run_cpus(cart, until);
            self.now = until;
            if self.pwm_next <= self.now {
                self.pwm_cycle();
            }
            if self.ev_time() <= self.now {
                self.line_event();
            }
        }
    }

    fn run_cpus(&mut self, cart: &Cart, until: u64) {
        if !self.s.res {
            self.time = [until, until];
            return;
        }
        loop {
            let lo = self.time[0].min(self.time[1]);
            if lo >= until {
                break;
            }
            let slice_end = (lo + SLICE * TICKS_PER_SH2).min(until);
            for who in 0..2 {
                self.run_one(cart, who, slice_end);
            }
            if std::mem::take(&mut self.s.pwm_dirty) {
                self.pwm_written(slice_end);
            }
            for who in 0..2 {
                let mail = std::mem::take(&mut self.s.sci_mail[who]);
                for b in mail {
                    self.cpu[who].sci_in(b);
                }
            }
        }
    }

    fn run_one(&mut self, cart: &Cart, who: usize, end: u64) {
        let debug = self.trace_len > 0 || self.break_pc[who].is_some() || self.s.watch.is_some();
        let Adapter {
            cpu,
            s,
            time,
            stats,
            break_pc,
            break_hit,
            trace_len,
            trace,
            ..
        } = self;
        let c = &mut cpu[who];
        while time[who] < end {
            s.now = time[who];
            let mut v = View { s, cart, who };
            if c.sleeping() && v.irl() == 0 && c.onchip_irq_level() == 0 {
                // Asleep: skip to the next timer event or the slice end.
                let left = (end - time[who]).div_ceil(TICKS_PER_SH2);
                let n = c.next_timer_event().map_or(left, |e| e.clamp(1, left));
                c.idle(n as u32, &mut v);
                time[who] += n * TICKS_PER_SH2;
                stats.slept[who] += n;
                continue;
            }
            if !debug {
                // Up to the slice end in one run.
                let budget = (end - time[who]).div_ceil(TICKS_PER_SH2) as u32;
                let cyc = c.run(&mut v, budget);
                stats.steps[who] += 1;
                time[who] += cyc as u64 * TICKS_PER_SH2;
                continue;
            }
            if *trace_len > 0 {
                let t = &mut trace[who];
                if t.len() == *trace_len {
                    t.pop_front();
                }
                t.push_back((c.cpu.pc, c.cpu.sr, c.cpu.r[0], c.clock as u32));
            }
            if break_pc[who].is_some_and(|bp| bp == c.cpu.pc) && break_hit[who].is_none() {
                break_hit[who] = Some(c.cpu.clone());
            }
            v.s.pc = c.cpu.pc;
            let cyc = c.step(&mut v);
            stats.steps[who] += 1;
            time[who] += cyc as u64 * TICKS_PER_SH2;
        }
    }

    fn line_event(&mut self) {
        let s = &mut self.s;
        let line = (self.ev_line % s.total_lines as u64) as u32;
        let act = s.active_lines;
        match self.ev_phase {
            0 => {
                if line < act && (line as usize) < super::vdp::MAX_LINES {
                    s.vdp.draw_line(line as usize);
                    self.frame_lines = line as usize + 1;
                }
                self.ev_phase = 1;
            }
            1 => {
                // H interrupt counter, clocked at each horizontal blank
                // of a display line (or every line with HEN).
                if line < act || s.hen {
                    if s.hcounter == 0 {
                        s.hcounter = s.hcount;
                        for who in 0..2 {
                            if s.mask[who] & 4 != 0 {
                                s.pend[who] |= P_H;
                            }
                        }
                    } else {
                        s.hcounter -= 1;
                    }
                } else {
                    s.hcounter = s.hcount;
                }
                self.ev_phase = 2;
            }
            _ => {
                if line == act - 1 {
                    // Vertical blank starts.
                    s.vdp.vblank_start();
                    self.stats.vints += 1;
                    for who in 0..2 {
                        if s.mask[who] & 8 != 0 {
                            s.pend[who] |= P_V;
                        }
                    }
                }
                self.ev_phase = 0;
                self.ev_line += 1;
            }
        }
    }

    fn pwm_cycle(&mut self) {
        let t = self.pwm_next;
        let r = self.s.pwm.tick();
        if r.irq {
            for who in 0..2 {
                if self.s.mask[who] & 1 != 0 {
                    self.s.pend[who] |= P_PWM;
                }
            }
            if r.dreq {
                self.s.pwm_dreq = (self.s.pwm_dreq + 1).min(16);
            }
        }
        if r.changed {
            self.s.pwm_log.push((t / TICKS_PER_MCLK, self.s.pwm.level));
        }
        self.schedule_pwm(t);
    }

    /// Next PWM cycle from `from`.
    fn schedule_pwm(&mut self, from: u64) {
        self.pwm_next = match self.s.pwm.period() {
            Some(p) => from + p as u64 * TICKS_PER_SH2,
            None => u64::MAX,
        };
    }

    /// After a PWM register write: (re)start the counter if it stopped.
    fn pwm_written(&mut self, now: u64) {
        match self.s.pwm.period() {
            None => self.pwm_next = u64::MAX,
            Some(_) if self.pwm_next == u64::MAX => self.schedule_pwm(now),
            _ => {}
        }
        self.s.pwm.update_level();
    }

    /// SH-2s out of reset: both start from their boot ROM vectors.
    fn release_sh2(&mut self, cart: &Cart) {
        for who in 0..2 {
            let mut v = View {
                s: &mut self.s,
                cart,
                who,
            };
            self.cpu[who].reset(&mut v);
            self.time[who] = self.now;
        }
    }

    /// The Mega Drive reset button: VRES to both SH-2s.
    pub fn vres(&mut self) {
        for who in 0..2 {
            self.s.pend[who] |= P_VRES;
        }
        self.s.fm = false;
        self.s.rv = false;
        self.s.dreq_on = false;
    }

    // ------------------------------------------------------------------
    // 68000 side. Addresses are full 68000 addresses; the caller has
    // synced the adapter to the access. Returns (value, wait cycles).

    pub fn md_read16(&mut self, addr: u32) -> (u16, u32) {
        let s = &mut self.s;
        let a = addr & 0xFF_FFFE;
        match a {
            0xA1_30EC => (u16::from_be_bytes(*b"MA"), 0),
            0xA1_30EE => (u16::from_be_bytes(*b"RS"), 0),
            0xA1_5100..=0xA1_517F => (self.md_sysreg_read(a & 0x7E), 0),
            0xA1_5180..=0xA1_51FF => {
                if self.s.fm {
                    return (0, 2);
                }
                let (vb, hb) = Self::blanks(&self.s, self.now);
                (self.s.vdp.read_reg(a & 0xE, vb, hb, self.now), 2)
            }
            0xA1_5200..=0xA1_53FF => {
                if s.fm {
                    return (0, 2);
                }
                (s.vdp.pal_read(a), 2)
            }
            0x84_0000..=0x87_FFFF => {
                if s.fm {
                    return (0, 3);
                }
                (s.vdp.fb_read16(a & 0x1_FFFF), 3)
            }
            _ => (0, 0),
        }
    }

    pub fn md_write(&mut self, cart: &Cart, addr: u32, v: u16, size: u8) -> u32 {
        let a = if size == 2 {
            addr & 0xFF_FFFE
        } else {
            addr & 0xFF_FFFF
        };
        match a {
            0xA1_5100..=0xA1_517F => {
                self.md_sysreg_write(cart, a & 0x7F, v, size);
                0
            }
            0xA1_5180..=0xA1_51FF => {
                if !self.s.fm {
                    let (vb, _) = Self::blanks(&self.s, self.now);
                    let now = self.now;
                    self.s.vdp.write_reg(a & 0xF, v, size, vb, now);
                }
                0
            }
            0xA1_5200..=0xA1_53FF => {
                // Word accesses only.
                if !self.s.fm && size == 2 {
                    self.s.vdp.pal_write(a, v);
                }
                3
            }
            0x84_0000..=0x87_FFFF => {
                if !self.s.fm {
                    self.s.vdp.fb_write(a & 0x3_FFFF, v, size);
                }
                0
            }
            _ => 0,
        }
    }

    fn md_sysreg_read(&mut self, off: u32) -> u16 {
        let s = &mut self.s;
        match off {
            0x00 => (s.fm as u16) << 15 | 0x80 | (s.res as u16) << 1 | s.aden as u16,
            0x02 => {
                let p = |who: usize| (s.pend[who] & P_CMD != 0) as u16;
                p(0) | p(1) << 1
            }
            0x04 => s.bank as u16,
            0x06 => (s.fifo.full() as u16) << 7 | (s.dreq_on as u16) << 2 | s.rv as u16,
            0x08 => (s.dreq_src >> 16) as u16 & 0xFF,
            0x0A => s.dreq_src as u16 & 0xFFFE,
            0x0C => (s.dreq_dst >> 16) as u16 & 0xFF,
            0x0E => s.dreq_dst as u16,
            0x10 => s.dreq_len,
            0x1A => s.sega_tv,
            0x20..=0x2F => s.comm[(off as usize - 0x20) / 2],
            0x30..=0x3F => s.pwm.read(off - 0x30),
            _ => 0,
        }
    }

    fn md_sysreg_write(&mut self, cart: &Cart, off: u32, v: u16, size: u8) {
        // Byte writes: the half by address bit 0.
        let (o, val, mask) = if size == 1 {
            if off & 1 == 0 {
                (off & 0x7E, v << 8, 0xFF00u16)
            } else {
                (off & 0x7E, v & 0xFF, 0x00FF)
            }
        } else {
            (off, v, 0xFFFF)
        };
        let now = self.now;
        let s = &mut self.s;
        match o {
            0x00 => {
                if mask & 0xFF00 != 0 {
                    s.fm = val & 0x8000 != 0;
                }
                if mask & 0x00FF != 0 {
                    if val & 1 != 0 {
                        s.aden = true;
                    }
                    let res = val & 2 != 0;
                    if res && !s.res {
                        s.res = true;
                        self.release_sh2(cart);
                    } else if !res {
                        s.res = false;
                    }
                }
            }
            0x02 => {
                if mask & 0xFF != 0 {
                    if val & 3 != 0 {
                        s.counts[3] += 1;
                    }
                    if val & 1 != 0 {
                        s.pend[0] |= P_CMD;
                    }
                    if val & 2 != 0 {
                        s.pend[1] |= P_CMD;
                    }
                }
            }
            0x04 => {
                if mask & 0xFF != 0 {
                    s.bank = val as u8 & 3;
                }
            }
            0x06 => {
                if mask & 0xFF != 0 {
                    s.rv = val & 1 != 0;
                    let on = val & 4 != 0;
                    if on && !s.dreq_on {
                        s.fifo = Fifo::default();
                        s.dreq_left = s.dreq_len;
                    }
                    s.dreq_on = on;
                }
            }
            0x08 => s.dreq_src = (s.dreq_src & 0xFFFF) | ((val & mask) as u32 & 0xFF) << 16,
            0x0A => s.dreq_src = (s.dreq_src & 0xFF_0000) | ((val & mask) as u32 & 0xFFFE),
            0x0C => s.dreq_dst = (s.dreq_dst & 0xFFFF) | ((val & mask) as u32 & 0xFF) << 16,
            0x0E => s.dreq_dst = (s.dreq_dst & 0xFF_0000) | (val & mask) as u32,
            0x10 => s.dreq_len = (s.dreq_len & !mask | val & mask) & 0xFFFC,
            0x12 => {
                if s.dreq_on && s.dreq_left > 0 && s.fifo.push(val) {
                    // The 68000 side is done once it has written the length.
                    s.dreq_left -= 1;
                    s.dreq_len = s.dreq_len.saturating_sub(1);
                    if s.dreq_left == 0 {
                        s.dreq_on = false;
                    }
                }
            }
            0x1A => s.sega_tv = (s.sega_tv & !mask | val & mask) & 1,
            0x20..=0x2F => {
                let i = (o as usize - 0x20) / 2;
                s.comm[i] = (s.comm[i] & !mask) | (val & mask);
            }
            0x30..=0x3F => {
                s.pwm.write(off - 0x30, v, size, true);
                self.pwm_written(now);
            }
            _ => {}
        }
    }

    /// ROM offset for a 68000 access at $880000-$9FFFFF.
    #[inline]
    pub fn rom_offset(&self, addr: u32) -> u32 {
        if addr < 0x90_0000 {
            addr & 0x7_FFFF
        } else {
            (self.s.bank as u32) << 20 | (addr & 0xF_FFFF)
        }
    }

    // ------------------------------------------------------------------
    // Savestates.

    pub fn save(&self, w: &mut Writer) {
        for c in &self.cpu {
            c.save(w);
        }
        let s = &self.s;
        w.bytes(&s.sdram);
        w.u32(s.hint_vector);
        for b in [s.aden, s.res, s.fm, s.rv, s.dreq_on, s.hen] {
            w.bool(b);
        }
        w.u8(s.bank);
        w.u16s(&s.comm);
        w.u32(s.dreq_src);
        w.u32(s.dreq_dst);
        w.u16(s.dreq_len);
        w.u16(s.dreq_left);
        let f = &s.fifo;
        w.u16s(&f.data[0]);
        w.u16s(&f.data[1]);
        w.bytes(&f.count);
        for v in [f.wblk, f.rblk, f.rpos] {
            w.u8(v as u8);
        }
        w.u16(s.sega_tv);
        w.bytes(&s.mask);
        w.bytes(&s.pend);
        w.u8(s.hcount);
        w.u8(s.hcounter);
        s.vdp.save(w);
        s.pwm.save(w);
        w.u32(s.pwm_dreq);
        w.u64(self.time[0]);
        w.u64(self.time[1]);
        w.u64(self.now);
        w.u64(self.ev_line);
        w.u8(self.ev_phase);
        w.u64(self.pwm_next);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        for c in &mut self.cpu {
            c.load(r)?;
        }
        let s = &mut self.s;
        r.bytes_into(&mut s.sdram)?;
        s.hint_vector = r.u32()?;
        for b in [
            &mut s.aden,
            &mut s.res,
            &mut s.fm,
            &mut s.rv,
            &mut s.dreq_on,
            &mut s.hen,
        ] {
            *b = r.bool()?;
        }
        s.bank = r.u8()? & 3;
        r.u16s_into(&mut s.comm)?;
        s.dreq_src = r.u32()?;
        s.dreq_dst = r.u32()?;
        s.dreq_len = r.u16()?;
        s.dreq_left = r.u16()?;
        let f = &mut s.fifo;
        r.u16s_into(&mut f.data[0])?;
        r.u16s_into(&mut f.data[1])?;
        r.bytes_into(&mut f.count)?;
        f.wblk = r.u8()? as usize & 1;
        f.rblk = r.u8()? as usize & 1;
        f.rpos = (r.u8()? as usize).min(3);
        s.sega_tv = r.u16()?;
        r.bytes_into(&mut s.mask)?;
        r.bytes_into(&mut s.pend)?;
        s.hcount = r.u8()?;
        s.hcounter = r.u8()?;
        s.vdp.load(r)?;
        s.pwm.load(r)?;
        s.pwm_dreq = r.u32()?;
        self.time[0] = r.u64()?;
        self.time[1] = r.u64()?;
        self.now = r.u64()?;
        self.ev_line = r.u64()?;
        self.ev_phase = r.u8()? % 3;
        self.pwm_next = r.u64()?;
        s.pwm_log.clear();
        s.sci_mail = [Vec::new(), Vec::new()];
        Ok(())
    }

    pub fn debug_report(&self) -> String {
        let s = &self.s;
        let mut out = format!(
            "32X aden {} res {} fm {} rv {} bank {} boot {} | comm {:04X?} | dreq on {} len {} fifo {:?}/{:?} | hen {} hcount {} | vints {} | fifo words {} pwm dma {} sci {} cmd {}\n",
            s.aden,
            s.res,
            s.fm,
            s.rv,
            s.bank,
            if s.real_bios { "bios" } else { "built-in" },
            s.comm,
            s.dreq_on,
            s.dreq_len,
            s.fifo.count,
            (s.fifo.wblk, s.fifo.rblk),
            s.hen,
            s.hcount,
            self.stats.vints,
            s.counts[0],
            s.counts[1],
            s.counts[2],
            s.counts[3]
        );
        for (who, c) in self.cpu.iter().enumerate() {
            let p = &c.cpu;
            out += &format!(
                "SH-2 {} pc {:08X} sr {:03X} vbr {:08X} gbr {:08X} pr {:08X} sleep {} mask {:X} pend {:02X} steps {} slept {} illegal {:?}\n  r {:08X?}\n  {}\n",
                if who == 0 { "master" } else { "slave" },
                p.pc,
                p.sr,
                p.vbr,
                p.gbr,
                p.pr,
                p.sleeping,
                s.mask[who],
                s.pend[who],
                self.stats.steps[who],
                self.stats.slept[who],
                p.illegal,
                p.r,
                c.debug_line()
            );
        }
        let v = &s.vdp;
        out += &format!(
            "32X VDP mode {:04X} shift {} disp {} pending {:?} fill len {:02X} addr {:04X} data {:04X} | palette used {}\n",
            v.mode,
            v.shift,
            v.disp,
            v.swap_pending,
            v.fill_len,
            v.fill_addr,
            v.fill_data,
            v.palette.iter().filter(|&&c| c != 0).count()
        );
        out += &format!(
            "PWM ctrl {:04X} cycle {} width {:?} queued {:?} level {:?} next {} now {} dreq {}\n",
            s.pwm.ctrl,
            s.pwm.cycle,
            s.pwm.width,
            s.pwm.queued(),
            s.pwm.level,
            self.pwm_next,
            self.now,
            s.pwm_dreq
        );
        out
    }
}

/// One SH-2's view of the 32X bus.
struct View<'a> {
    s: &'a mut Shared,
    cart: &'a Cart,
    who: usize,
}

impl View<'_> {
    #[cold]
    fn watched(&mut self, a: u32, v: u32, size: u8) {
        let i = a & (SDRAM_SIZE as u32 - 1);
        if let Some((lo, hi)) = self.s.watch {
            if i + size as u32 > lo && i < hi {
                let line = format!(
                    "{} pc {:08X} [{:05X}] <- {:0w$X} t {}",
                    ["M", "S"][self.who],
                    self.s.pc,
                    i,
                    v,
                    self.s.now,
                    w = size as usize * 2
                );
                self.s.watch_log.push(line);
            }
        }
    }

    #[inline]
    fn rom8(&self, a: u32) -> u8 {
        let c = self.cart;
        c.rom[(a as usize & 0x3F_FFFF) & c.rom_mask]
    }

    fn sys_read(&mut self, off: u32) -> u16 {
        let s = &mut *self.s;
        let who = self.who;
        match off {
            0x00 => {
                (s.fm as u16) << 15
                    | (s.aden as u16) << 9
                    | (s.hen as u16) << 7
                    | s.mask[who] as u16
            }
            0x04 => s.hcount as u16,
            0x06 => {
                (s.fifo.full() as u16) << 15
                    | (!s.fifo.ready() as u16) << 14
                    | (s.dreq_on as u16) << 2
                    | s.rv as u16
            }
            0x08 => (s.dreq_src >> 16) as u16 & 0xFF,
            0x0A => s.dreq_src as u16 & 0xFFFE,
            0x0C => (s.dreq_dst >> 16) as u16 & 0xFF,
            0x0E => s.dreq_dst as u16,
            0x10 => s.dreq_len,
            0x12 => {
                s.counts[0] += 1;
                s.fifo.pop()
            }
            0x20..=0x2F => s.comm[(off as usize - 0x20) / 2],
            0x30..=0x3F => s.pwm.read(off - 0x30),
            _ => 0,
        }
    }

    fn sys_write(&mut self, off: u32, v: u16, size: u8) {
        let (o, val, mask) = if size == 1 {
            if off & 1 == 0 {
                (off & 0xFE, v << 8, 0xFF00u16)
            } else {
                (off & 0xFE, v & 0xFF, 0x00FF)
            }
        } else {
            (off & 0xFE, v, 0xFFFF)
        };
        let s = &mut *self.s;
        let who = self.who;
        match o {
            0x00 => {
                if mask & 0xFF00 != 0 {
                    s.fm = val & 0x8000 != 0;
                }
                if mask & 0xFF != 0 {
                    s.hen = val & 0x80 != 0;
                    s.mask[who] = val as u8 & 0x0F;
                }
            }
            0x04 => {
                if mask & 0xFF != 0 {
                    s.hcount = val as u8;
                }
            }
            0x14 => s.pend[who] &= !P_VRES,
            0x16 => s.pend[who] &= !P_V,
            0x18 => s.pend[who] &= !P_H,
            0x1A => s.pend[who] &= !P_CMD,
            0x1C => s.pend[who] &= !P_PWM,
            0x20..=0x2F => {
                let i = (o as usize - 0x20) / 2;
                s.comm[i] = (s.comm[i] & !mask) | (val & mask);
            }
            0x30..=0x3F => {
                s.pwm.write(off - 0x30, v, size, false);
                s.pwm_dirty = true;
            }
            _ => {}
        }
    }

    fn vdp_read(&mut self, off: u32) -> u16 {
        let s = &*self.s;
        if !s.fm {
            return 0;
        }
        let (vb, hb) = Adapter::blanks(s, s.now);
        s.vdp.read_reg(off, vb, hb, s.now)
    }

    fn read16_at(&mut self, a: u32) -> u16 {
        match a >> 24 {
            0x00 => match a {
                0..=0x3FFF => {
                    self.s.wait += W_BOOT;
                    let b = &self.s.boot[self.who];
                    u16::from_be_bytes([rom_byte(b, a), rom_byte(b, a + 1)])
                }
                0x4000..=0x40FF => {
                    self.s.wait += W_SYS;
                    self.sys_read(a & 0xFE)
                }
                0x4100..=0x41FF => {
                    self.s.wait += W_VDP;
                    self.vdp_read(a & 0xE)
                }
                0x4200..=0x43FF => {
                    self.s.wait += W_VDP;
                    if self.s.fm { self.s.vdp.pal_read(a) } else { 0 }
                }
                _ => 0,
            },
            0x02 | 0x03 => {
                self.s.wait += W_ROM;
                u16::from_be_bytes([self.rom8(a), self.rom8(a + 1)])
            }
            0x04 | 0x05 => {
                self.s.wait += W_FB_READ;
                if self.s.fm {
                    self.s.vdp.fb_read16(a & 0x1_FFFF)
                } else {
                    0
                }
            }
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_READ;
                let i = a as usize & (SDRAM_SIZE - 1);
                u16::from_be_bytes([self.s.sdram[i], self.s.sdram[i + 1]])
            }
            _ => 0,
        }
    }

    fn write16_at(&mut self, a: u32, v: u16, size: u8) {
        match a >> 24 {
            0x00 => match a {
                0x4000..=0x40FF => {
                    self.s.wait += W_SYS;
                    self.sys_write(a & 0xFF, v, size);
                }
                0x4100..=0x41FF => {
                    self.s.wait += W_VDP;
                    if self.s.fm {
                        let s = &mut *self.s;
                        let (vb, _) = Adapter::blanks(s, s.now);
                        let now = s.now;
                        s.vdp.write_reg(a & 0xF, v, size, vb, now);
                    }
                }
                0x4200..=0x43FF => {
                    self.s.wait += W_VDP;
                    if self.s.fm && size == 2 {
                        self.s.vdp.pal_write(a, v);
                    }
                }
                _ => {}
            },
            0x04 | 0x05 => {
                self.s.wait += W_FB_WRITE;
                if self.s.fm {
                    self.s.vdp.fb_write(a & 0x3_FFFF, v, size);
                }
            }
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_WRITE;
                if self.s.watch.is_some() {
                    self.watched(a, v as u32, size);
                }
                let i = a as usize & (SDRAM_SIZE - 1);
                if size == 1 {
                    self.s.sdram[i] = v as u8;
                } else {
                    self.s.sdram[i..i + 2].copy_from_slice(&v.to_be_bytes());
                }
            }
            _ => {}
        }
    }
}

impl Board for View<'_> {
    #[inline]
    fn read8(&mut self, a: u32) -> u8 {
        match a >> 24 {
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_READ;
                self.s.sdram[a as usize & (SDRAM_SIZE - 1)]
            }
            0x02 | 0x03 => {
                self.s.wait += W_ROM;
                self.rom8(a)
            }
            0x00 if a < 0x4000 => {
                self.s.wait += W_BOOT;
                rom_byte(&self.s.boot[self.who], a)
            }
            _ => {
                let w = self.read16_at(a & !1);
                if a & 1 == 0 { (w >> 8) as u8 } else { w as u8 }
            }
        }
    }

    #[inline]
    fn read16(&mut self, a: u32) -> u16 {
        self.read16_at(a & !1)
    }

    #[inline]
    fn read32(&mut self, a: u32) -> u32 {
        let a = a & !3;
        match a >> 24 {
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_READ;
                let i = a as usize & (SDRAM_SIZE - 1);
                u32::from_be_bytes([
                    self.s.sdram[i],
                    self.s.sdram[i + 1],
                    self.s.sdram[i + 2],
                    self.s.sdram[i + 3],
                ])
            }
            0x02 | 0x03 => {
                self.s.wait += W_ROM + 2;
                u32::from_be_bytes([
                    self.rom8(a),
                    self.rom8(a + 1),
                    self.rom8(a + 2),
                    self.rom8(a + 3),
                ])
            }
            _ => {
                let hi = self.read16_at(a) as u32;
                // The FIFO pops a word per access, not per longword.
                if a & 0xFFFF_FFFE == 0x4012 {
                    return hi << 16 | hi;
                }
                hi << 16 | self.read16_at(a + 2) as u32
            }
        }
    }

    #[inline]
    fn write8(&mut self, a: u32, v: u8) {
        match a >> 24 {
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_WRITE;
                if self.s.watch.is_some() {
                    self.watched(a, v as u32, 1);
                }
                self.s.sdram[a as usize & (SDRAM_SIZE - 1)] = v;
            }
            _ => self.write16_at(a, v as u16, 1),
        }
    }

    #[inline]
    fn write16(&mut self, a: u32, v: u16) {
        self.write16_at(a & !1, v, 2);
    }

    #[inline]
    fn write32(&mut self, a: u32, v: u32) {
        let a = a & !3;
        match a >> 24 {
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_WRITE + 1;
                if self.s.watch.is_some() {
                    self.watched(a, v, 4);
                }
                let i = a as usize & (SDRAM_SIZE - 1);
                self.s.sdram[i..i + 4].copy_from_slice(&v.to_be_bytes());
            }
            _ => {
                self.write16_at(a, (v >> 16) as u16, 2);
                self.write16_at(a + 2, v as u16, 2);
            }
        }
    }

    fn read_line(&mut self, a: u32, out: &mut [u32; 4]) {
        match a >> 24 {
            0x06 | 0x07 => {
                self.s.wait += W_SDRAM_LINE;
                let i = a as usize & (SDRAM_SIZE - 1);
                for (k, w) in out.iter_mut().enumerate() {
                    let j = i + k * 4;
                    *w = u32::from_be_bytes([
                        self.s.sdram[j],
                        self.s.sdram[j + 1],
                        self.s.sdram[j + 2],
                        self.s.sdram[j + 3],
                    ]);
                }
            }
            _ => {
                for (k, w) in out.iter_mut().enumerate() {
                    *w = self.read32(a + k as u32 * 4);
                }
            }
        }
    }

    #[inline]
    fn take_wait(&mut self) -> u32 {
        std::mem::take(&mut self.s.wait)
    }

    #[inline]
    fn irl(&mut self) -> u8 {
        let p = self.s.pend[self.who];
        if p == 0 {
            0
        } else if p & P_VRES != 0 {
            14
        } else if p & P_V != 0 {
            12
        } else if p & P_H != 0 {
            10
        } else if p & P_CMD != 0 && self.s.mask[self.who] & 2 != 0 {
            8
        } else if p & P_PWM != 0 {
            6
        } else {
            0
        }
    }

    fn dreq(&mut self, ch: usize) -> bool {
        match ch {
            0 => self.s.fifo.ready(),
            _ => self.s.pwm_dreq > 0,
        }
    }

    fn dack(&mut self, ch: usize) {
        if ch == 1 {
            self.s.counts[1] += 1;
            self.s.pwm_dreq = self.s.pwm_dreq.saturating_sub(1);
        }
    }

    fn sci_out(&mut self, byte: u8) {
        self.s.counts[2] += 1;
        self.s.sci_mail[1 - self.who].push(byte);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fifo_blocks_fill_and_drain() {
        let mut f = Fifo::default();
        for i in 0..4 {
            assert!(f.push(i));
        }
        assert!(f.ready());
        for i in 4..8 {
            assert!(f.push(i));
        }
        // Both blocks full: the 68000 side reads FULL.
        assert!(f.full());
        assert!(!f.push(99));
        assert_eq!(f.pop(), 0);
        assert!(f.full(), "a block frees only when fully read");
        for _ in 0..3 {
            f.pop();
        }
        assert!(!f.full());
        assert_eq!(f.pop(), 4);
    }

    #[test]
    fn blanks_follow_the_beam() {
        let a = Adapter::new(false, None);
        let s = &a.s;
        assert_eq!(Adapter::blanks(s, 0), (false, false));
        assert_eq!(Adapter::blanks(s, HBLANK_AT), (false, true));
        assert_eq!(
            Adapter::blanks(s, 223 * LINE_TICKS + VBLANK_EDGE_AT),
            (true, true)
        );
        assert_eq!(Adapter::blanks(s, 230 * LINE_TICKS), (true, false));
        assert_eq!(
            Adapter::blanks(s, 261 * LINE_TICKS + VBLANK_EDGE_AT),
            (false, true)
        );
    }
}
