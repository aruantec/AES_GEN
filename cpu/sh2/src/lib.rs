//! Hitachi SH-2 in an SH7604: the CPU core, the 4 KiB cache, the
//! on-chip modules (interrupt controller, division unit, free-running
//! timer, watchdog, DMA controller, serial interface, bus state
//! controller registers) and an x86-64 recompiler that gives the
//! interpreter's results instruction for instruction and clock for
//! clock. Written from the SH-1/SH-2 programming manual and the SH7604
//! hardware manual.
//!
//! The board supplies everything outside the chip through [`Board`]:
//! memory and devices (the 29-bit external address, cache-through
//! aliases folded), the IRL interrupt level (auto-vectored, or vectored
//! by the board through [`Board::int_ack`]), the DREQ lines and the
//! serial line. Timing is counted in CPU clocks: an instruction's own
//! states plus the wait cycles the board reports for its accesses.
//!
//! Contract for `run`: during a run the board's state changes only
//! through the chip's own accesses — `irl` is a pure function of that
//! state (it is asked before every instruction) and `take_wait` reports
//! what the accesses cost. Between runs the board may change anything.

use aruan_snap::{Reader, Result, Writer};

mod cache;
mod interp;
mod onchip;

#[cfg(target_arch = "x86_64")]
pub mod jit;

pub use cache::Cache;
pub use onchip::OnChip;

/// Everything outside the chip.
pub trait Board {
    fn read8(&mut self, addr: u32) -> u8;
    fn read16(&mut self, addr: u32) -> u16;
    fn read32(&mut self, addr: u32) -> u32;
    fn write8(&mut self, addr: u32, val: u8);
    fn write16(&mut self, addr: u32, val: u16);
    fn write32(&mut self, addr: u32, val: u32);
    /// A cache line fill: the 16 bytes at `addr` (16-byte aligned).
    fn read_line(&mut self, addr: u32, out: &mut [u32; 4]) {
        for (i, w) in out.iter_mut().enumerate() {
            *w = self.read32(addr + i as u32 * 4);
        }
    }
    /// Wait cycles the external accesses made since the last call cost
    /// beyond the instruction's own states.
    fn take_wait(&mut self) -> u32 {
        0
    }
    /// The level on the IRL pins (0 = none). Asked before every
    /// instruction: it must not change the board.
    fn irl(&mut self) -> u8 {
        0
    }
    /// An IRL interrupt of `level` was accepted: `Some(vector)` in
    /// external vector mode (the board acknowledges its source here),
    /// `None` = the auto-vector 64 + level / 2.
    fn int_ack(&mut self, level: u8) -> Option<u8> {
        let _ = level;
        None
    }
    /// DREQ of DMA channel `ch` is active.
    fn dreq(&mut self, ch: usize) -> bool {
        let _ = ch;
        false
    }
    /// A DREQ-requested transfer unit was made on `ch`.
    fn dack(&mut self, ch: usize) {
        let _ = ch;
    }
    /// The SCI shifted a character out.
    fn sci_out(&mut self, byte: u8) {
        let _ = byte;
    }
    /// True when accesses at the external address `addr` have no side
    /// effects, read back what was last written there and cost waits
    /// that depend only on the address and size (the idle-loop skip only
    /// trusts loops that read such memory).
    fn is_plain_memory(&mut self, addr: u32) -> bool {
        let _ = addr;
        false
    }
    /// The board's main RAM for the recompiler: code is compiled from it
    /// and its accesses go straight to host memory (see [`FastRam`]).
    fn fast_ram(&mut self) -> Option<FastRam> {
        None
    }
}

/// Plain RAM the recompiler may read and write directly.
///
/// For every external address `a` with `a & area_mask == area_val` the
/// board's access functions must do nothing but: read / write the
/// big-endian bytes at `ptr + (a & off_mask)` (naturally aligned
/// accesses) and add `read_wait[size]` / `write_wait[size]` (size index
/// 0 = byte, 1 = word, 2 = long) to the wait `take_wait` reports. The
/// memory must stay where it is while the board lives.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FastRam {
    pub ptr: *mut u8,
    pub area_mask: u32,
    pub area_val: u32,
    pub off_mask: u32,
    pub read_wait: [u32; 3],
    pub write_wait: [u32; 3],
}

impl FastRam {
    #[inline]
    pub fn contains(&self, phys: u32) -> bool {
        phys & self.area_mask == self.area_val
    }

    /// The 16-bit word at `phys` (inside the area), without side effects.
    #[inline]
    pub(crate) fn peek16(&self, phys: u32) -> u16 {
        let o = (phys & self.off_mask & !1) as usize;
        // SAFETY: the board guarantees `off_mask + 1` bytes at `ptr`.
        unsafe { u16::from_be_bytes([*self.ptr.add(o), *self.ptr.add(o + 1)]) }
    }
}

pub(crate) const T: u32 = 0x001;
pub(crate) const S: u32 = 0x002;
pub(crate) const Q: u32 = 0x100;
pub(crate) const M: u32 = 0x200;
pub(crate) const SR_MASK: u32 = 0x3F3;

/// The CPU registers.
#[derive(Clone, Debug)]
#[repr(C)]
pub struct Sh2 {
    pub r: [u32; 16],
    pub sr: u32,
    pub gbr: u32,
    pub vbr: u32,
    pub mach: u32,
    pub macl: u32,
    pub pr: u32,
    pub pc: u32,
    /// The interrupt the chip presented before the last instruction:
    /// level (0 = none) and vector (`None` = IRL).
    pub irq_level: u8,
    pub irq_vector: Option<u8>,
    pub sleeping: bool,
    /// Debug: last illegal opcode seen (pc, opcode).
    pub illegal: Option<(u32, u16)>,
}

impl Default for Sh2 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sh2 {
    pub fn new() -> Self {
        Self {
            r: [0; 16],
            sr: 0xF0,
            gbr: 0,
            vbr: 0,
            mach: 0,
            macl: 0,
            pr: 0,
            pc: 0,
            irq_level: 0,
            irq_vector: None,
            sleeping: false,
            illegal: None,
        }
    }

    #[inline]
    pub(crate) fn t(&self) -> bool {
        self.sr & T != 0
    }

    #[inline]
    pub(crate) fn set_t(&mut self, v: bool) {
        self.sr = (self.sr & !T) | v as u32;
    }

    fn save(&self, w: &mut Writer) {
        w.u32s(&self.r);
        for v in [
            self.sr, self.gbr, self.vbr, self.mach, self.macl, self.pr, self.pc,
        ] {
            w.u32(v);
        }
        w.bool(self.sleeping);
    }

    fn load(&mut self, r: &mut Reader) -> Result<()> {
        let regs = r.u32s()?;
        if regs.len() == 16 {
            self.r.copy_from_slice(&regs);
        }
        self.sr = r.u32()?;
        self.gbr = r.u32()?;
        self.vbr = r.u32()?;
        self.mach = r.u32()?;
        self.macl = r.u32()?;
        self.pr = r.u32()?;
        self.pc = r.u32()?;
        self.sleeping = r.bool()?;
        Ok(())
    }
}

/// Idle-loop test flags (`Rt::flags`): what happened since the loop
/// head was last seen.
pub(crate) const F_STORED: u32 = 1;
pub(crate) const F_MISS: u32 = 2;
pub(crate) const F_NONPLAIN: u32 = 4;
pub(crate) const F_EXC: u32 = 8;
pub(crate) const F_DIRTY: u32 = F_STORED | F_MISS | F_NONPLAIN | F_EXC;

/// Backward branches this short are looked at by the idle-loop test.
pub(crate) const SPIN_SPAN: u32 = 48;

/// Run-time scratch shared by the interpreter and compiled code (not
/// part of the machine state).
#[derive(Clone, Default)]
#[repr(C)]
pub(crate) struct Rt {
    /// Clocks used in this run, at the current instruction's start.
    pub used: u32,
    /// Compiled code: wait clocks a helper hands to the instruction
    /// (generated code keeps them in ebp).
    pub iw: u32,
    /// Division-unit waits of the current instruction.
    pub extra: u32,
    /// Compiled code: leave the block after this instruction.
    pub req: u32,
    pub flags: u32,
    /// Nonzero while a loop head is watched: board reads then ask
    /// `is_plain_memory`.
    pub track: u32,
    /// A fetched word that differed from the compiled one.
    pub fetched: u32,
    /// The code range of the running cache-through block (stores into
    /// it end the block).
    pub blk_lo: u32,
    pub blk_len: u32,
    /// Compiled code: the start of the block that left (exits), a
    /// register branch's target, scratch values, a jump asking to be
    /// patched (address of its rel32).
    pub blk_pc: u32,
    pub jt: u32,
    pub tmp0: u32,
    pub tmp1: u32,
    pub link: u64,
    /// Compiled code: the instruction (its `used`) `extra` belongs to.
    pub extra_at: u32,
    /// Compiled code: the board.
    pub board: u64,
}

/// An interrupt source as the chip resolves it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Src {
    Irl,
    OnChip(u8),
    Ext(u8),
}

/// The idle-loop test's record of the last loop-head visit.
#[derive(Clone, Default)]
struct Idle {
    valid: bool,
    head: u32,
    state: [u32; 22],
    used: u32,
    hits: u64,
    /// Passes in a row at this head that were not idle; past
    /// `BUSY_PASSES` the head is not looked at again in this run.
    busy: u32,
    ignore: Option<u32>,
}

const BUSY_PASSES: u32 = 8;

/// An SH7604: CPU, cache and on-chip modules.
pub struct Sh7604 {
    pub cpu: Sh2,
    pub cache: Cache,
    pub io: OnChip,
    /// Chip clocks since power-on.
    pub clock: u64,
    /// An interrupt the board requested directly (level, vector), taken
    /// like an IRL one when the mask allows.
    ext: Option<(u8, u8)>,
    /// The last directly requested interrupt the CPU accepted.
    accepted: Option<(u8, u8)>,
    pub(crate) rt: Rt,
    idle: Idle,
    /// Skip idle polling loops (on by default; the result is the same).
    pub skip_idle: bool,
    /// Clocks the idle-loop test skipped (statistics).
    pub idle_skipped: u64,
    jit_on: bool,
    #[cfg(target_arch = "x86_64")]
    jit: Option<Box<jit::Jit>>,
}

impl Clone for Sh7604 {
    /// A copy of the machine state (compiled code is not copied).
    fn clone(&self) -> Sh7604 {
        Sh7604 {
            cpu: self.cpu.clone(),
            cache: self.cache.clone(),
            io: self.io.clone(),
            clock: self.clock,
            ext: self.ext,
            accepted: self.accepted,
            rt: Rt::default(),
            idle: Idle::default(),
            skip_idle: self.skip_idle,
            idle_skipped: self.idle_skipped,
            jit_on: self.jit_on,
            #[cfg(target_arch = "x86_64")]
            jit: None,
        }
    }
}

/// `AES_SAT_CPU=interpreter` keeps the interpreter.
fn jit_default() -> bool {
    cfg!(target_arch = "x86_64")
        && std::env::var("AES_SAT_CPU").map_or(true, |v| !v.eq_ignore_ascii_case("interpreter"))
}

impl Sh7604 {
    /// `slave` sets BCR1's MASTER bit as the mode pins would.
    pub fn new(slave: bool) -> Sh7604 {
        Sh7604 {
            cpu: Sh2::new(),
            cache: Cache::new(),
            io: OnChip::new(slave),
            clock: 0,
            ext: None,
            accepted: None,
            rt: Rt::default(),
            idle: Idle::default(),
            skip_idle: true,
            idle_skipped: 0,
            jit_on: jit_default(),
            #[cfg(target_arch = "x86_64")]
            jit: None,
        }
    }

    /// Power-on reset: on-chip modules to their initial values, the
    /// cache disabled, PC / SP from the vector table at 0.
    pub fn reset(&mut self, b: &mut impl Board) {
        let slave = self.io.bsc[0] & 0x8000 != 0;
        // Cache memory is not initialized by a reset.
        self.cache.ccr = 0;
        self.io = OnChip::new(slave);
        self.rt = Rt::default();
        self.cpu.vbr = 0;
        self.cpu.sr = 0xF0;
        self.cpu.pc = self.rd32(b, 0);
        self.cpu.r[15] = self.rd32(b, 4);
        self.cpu.sleeping = false;
        self.cpu.irq_level = 0;
        self.cpu.irq_vector = None;
        self.ext = None;
        self.accepted = None;
        self.rt = Rt::default();
        b.take_wait();
    }

    pub fn sleeping(&self) -> bool {
        self.cpu.sleeping
    }

    /// Level of the highest pending on-chip interrupt (0 = none).
    pub fn onchip_irq_level(&self) -> u8 {
        self.io.irq.0
    }

    /// FRT input capture (the FTI pin: the Saturn's SINIT / MINIT).
    pub fn input_capture(&mut self) {
        self.io.input_capture();
    }

    /// Set VCRC / VCRD (the FRT's vectors) as a program would.
    pub fn set_frt_vectors(&mut self, vcrc: u16, vcrd: u16) {
        self.io.set_frt_vectors(vcrc, vcrd);
    }

    /// Request an interrupt of `level` with `vector` (an externally
    /// vectored source: it competes with the IRL pins and wins a tie),
    /// replacing any earlier request; `level` 0 withdraws it. It stays
    /// pending until accepted ([`take_accepted`](Self::take_accepted)).
    pub fn request_interrupt(&mut self, level: u8, vector: u8) {
        self.ext = (level != 0).then_some((level & 15, vector & 0x7F));
    }

    /// The pending direct request, if any.
    pub fn requested_interrupt(&self) -> Option<(u8, u8)> {
        self.ext
    }

    /// The last direct request the CPU accepted (level, vector), once.
    pub fn take_accepted(&mut self) -> Option<(u8, u8)> {
        self.accepted.take()
    }

    /// Turn the recompiler on or off (on: when executable memory can be
    /// had; returns whether it is on).
    pub fn set_jit(&mut self, on: bool) -> bool {
        self.jit_on = on && cfg!(target_arch = "x86_64");
        self.jit_on
    }

    pub fn jit_enabled(&self) -> bool {
        self.jit_on
    }

    /// Recompiler statistics.
    #[cfg(target_arch = "x86_64")]
    pub fn jit_stats(&self) -> Option<jit::JitStats> {
        self.jit.as_ref().map(|j| j.stats)
    }

    /// The interrupt the chip presents now: level and source.
    #[inline]
    pub(crate) fn pending(&mut self, b: &mut impl Board) -> (u8, Src) {
        let irl = b.irl();
        let (l, v) = self.io.irq;
        let (el, ev) = self.ext.unwrap_or((0, 0));
        // An IRL request wins over an on-chip one of the same level.
        if l > irl && l > el {
            (l, Src::OnChip(v))
        } else if el != 0 && el >= irl {
            (el, Src::Ext(ev))
        } else {
            (irl, Src::Irl)
        }
    }

    /// Present the pending interrupt to the CPU (`irq_level` /
    /// `irq_vector`); true when it would be accepted now.
    #[inline]
    pub(crate) fn present(&mut self, b: &mut impl Board) -> (bool, Src) {
        let (level, src) = self.pending(b);
        self.cpu.irq_level = level;
        self.cpu.irq_vector = match src {
            Src::Irl => None,
            Src::OnChip(v) | Src::Ext(v) => Some(v),
        };
        (level > ((self.cpu.sr >> 4) & 15) as u8, src)
    }

    /// True when the pending interrupt would be accepted now (a sleeping
    /// CPU wakes up for it: the board need not idle it).
    pub fn interrupt_ready(&mut self, b: &mut impl Board) -> bool {
        self.present(b).0
    }

    /// Execute one instruction (or take an interrupt) and run the
    /// on-chip modules for the time it took. Returns chip clocks.
    pub fn step(&mut self, b: &mut impl Board) -> u32 {
        self.rt.used = 0;
        self.rt.track = 0;
        let t = self.step_inner(b);
        self.clock += t as u64;
        self.run_modules(t, b);
        t
    }

    /// One instruction or interrupt at `clock + rt.used`: its clocks
    /// (own states, division waits, board waits).
    #[inline]
    pub(crate) fn step_inner(&mut self, b: &mut impl Board) -> u32 {
        let (take, src) = self.present(b);
        let c = self.cpu_step(b, take, src);
        c + std::mem::take(&mut self.rt.extra) + b.take_wait()
    }

    /// Run instructions for at least `budget` clocks (stopping early if
    /// the CPU goes to sleep); the on-chip timers, DMA and serial port
    /// advance once for the whole run. Interrupts are still checked
    /// before every instruction. Returns the clocks used.
    pub fn run<B: Board>(&mut self, b: &mut B, budget: u32) -> u32 {
        self.rt = Rt::default();
        self.idle.valid = false;
        self.idle.ignore = None;
        #[cfg(target_arch = "x86_64")]
        let done = self.jit_on && self.run_jit(b, budget);
        #[cfg(not(target_arch = "x86_64"))]
        let done = false;
        if !done {
            self.run_interp(b, budget);
        }
        let used = self.rt.used;
        self.rt.track = 0;
        self.clock += used as u64;
        self.run_modules(used, b);
        used
    }

    pub(crate) fn run_interp<B: Board>(&mut self, b: &mut B, budget: u32) {
        while self.rt.used < budget {
            let pc = self.cpu.pc;
            let t = self.step_inner(b);
            self.rt.used += t;
            if self.cpu.sleeping {
                break;
            }
            self.after_branch(pc, budget);
        }
    }

    /// After an instruction at `pc`: a short jump backwards (a loop's
    /// branch; an exception or interrupt there marks the pass) reaches a
    /// loop head for the idle-loop test.
    #[inline]
    pub(crate) fn after_branch(&mut self, pc: u32, budget: u32) {
        let to = self.cpu.pc;
        if to <= pc && pc - to <= SPIN_SPAN && self.skip_idle {
            self.loop_head(budget);
        }
    }

    fn regs_state(&self) -> [u32; 22] {
        let c = &self.cpu;
        let mut s = [0u32; 22];
        s[..16].copy_from_slice(&c.r);
        s[16] = c.sr;
        s[17] = c.gbr;
        s[18] = c.vbr;
        s[19] = c.mach;
        s[20] = c.macl;
        s[21] = c.pr;
        s
    }

    /// The CPU is at a loop head (a short backward jump). If it
    /// was here before with the same registers, and everything since
    /// read only plain memory, hit the cache, stored nothing and took no
    /// exception, every further pass is the same: whole passes up to the
    /// end of the budget are counted without running them (their clocks
    /// and cache hits exactly), the rest runs normally.
    pub(crate) fn loop_head(&mut self, budget: u32) {
        let pc = self.cpu.pc;
        if self.idle.ignore == Some(pc) {
            return;
        }
        let st = self.regs_state();
        let used = self.rt.used;
        let hits = self.cache.stats[0];
        let i = &self.idle;
        let again = i.valid && i.head == pc;
        let mut busy = if again { i.busy + 1 } else { 0 };
        if again && self.rt.flags & F_DIRTY == 0 && i.state == st {
            busy = 0;
            let p = used - i.used;
            if p > 0 && used < budget {
                let k = (budget - used) / p;
                if k > 0 {
                    self.rt.used += k * p;
                    self.cache.stats[0] += k as u64 * (hits - i.hits);
                    self.idle_skipped += (k * p) as u64;
                }
            }
        }
        let ignore = (busy >= BUSY_PASSES).then_some(pc);
        self.idle = Idle {
            valid: true,
            head: pc,
            state: st,
            used: self.rt.used,
            hits: self.cache.stats[0],
            busy,
            ignore,
        };
        self.rt.flags = 0;
        self.rt.track = ignore.is_none() as u32;
    }

    /// Advance the chip `cycles` clocks without the CPU (it sleeps or
    /// the board fast-forwards an idle loop).
    pub fn idle(&mut self, cycles: u32, b: &mut impl Board) {
        self.clock += cycles as u64;
        self.run_modules(cycles, b);
    }

    /// Clocks until a timer can next change the interrupt state (for
    /// skipping ahead while the CPU sleeps); None = no timer running.
    pub fn next_timer_event(&self) -> Option<u64> {
        let mut best: Option<u64> = None;
        let mut take = |v: u64| best = Some(best.map_or(v, |b| b.min(v)));
        let f = &self.io.frt;
        let div = f.divider() as u64;
        if div != 0 {
            let cur = f.frc as u64;
            let dist = |t: u16| -> u64 {
                let t = t as u64;
                if t > cur { t - cur } else { t + 0x10000 - cur }
            };
            let n = dist(f.ocra).min(dist(f.ocrb)).min(0x10000 - cur);
            take((n * div).saturating_sub(f.acc as u64));
        }
        let w = &self.io.wdt;
        if w.wtcsr & 0x20 != 0 {
            let d = onchip::WDT_DIV[(w.wtcsr & 7) as usize] as u64;
            take(((0x100 - w.wtcnt as u64) * d).saturating_sub(w.acc as u64));
        }
        if let Some((_, end)) = self.io.sci.shifting {
            take(end.saturating_sub(self.clock));
        }
        best
    }

    fn run_modules(&mut self, cycles: u32, b: &mut impl Board) {
        let io = &mut self.io;
        let mut changed = false;
        if io.frt.tcr & 3 != 3 {
            changed |= io.frt.run(cycles);
        }
        if io.wdt.wtcsr & 0x20 != 0 {
            changed |= io.wdt.run(cycles);
        }
        if let Some((byte, end)) = io.sci.shifting
            && self.clock >= end
        {
            io.sci.shifting = None;
            b.sci_out(byte);
            if io.sci.ssr & 0x80 == 0 {
                io.sci_start(self.clock);
            } else {
                io.sci.ssr |= 0x04;
            }
            changed = true;
        }
        if io.dma.dmaor & 1 != 0 && (io.dma.chcr[0] | io.dma.chcr[1]) & 1 != 0 {
            io.dma.budget += cycles as i64;
            changed |= self.run_dma(b);
        } else {
            io.dma.budget = 0;
        }
        if changed {
            self.io.update_irq();
        }
    }

    /// A character arrived on the serial line.
    pub fn sci_in(&mut self, byte: u8) {
        let s = &mut self.io.sci;
        if s.scr & 0x10 == 0 {
            return;
        }
        if s.ssr & 0x40 != 0 {
            s.ssr |= 0x20;
        } else {
            s.rdr = byte;
            s.ssr |= 0x40;
        }
        self.io.update_irq();
    }

    fn dma_requested(&self, ch: usize, b: &mut impl Board) -> bool {
        let d = &self.io.dma;
        if d.chcr[ch] & 0x200 != 0 {
            return true;
        }
        match d.drcr[ch] {
            0 => b.dreq(ch),
            1 => self.io.sci.ssr & 0x40 != 0,
            2 => self.io.sci.ssr & 0x80 != 0,
            _ => false,
        }
    }

    /// Run DMA transfers while the budget lasts. True if a channel ended.
    fn run_dma(&mut self, b: &mut impl Board) -> bool {
        let mut ended = false;
        // Drop wait cycles the CPU left behind.
        b.take_wait();
        while self.io.dma.budget > 0 {
            let order = if self.io.dma.dmaor & 8 != 0 {
                [self.io.dma.rr, 1 - self.io.dma.rr]
            } else {
                [0, 1]
            };
            let mut did = false;
            for ch in order {
                if !self.io.dma.enabled(ch) || !self.dma_requested(ch, b) {
                    continue;
                }
                let cost = self.dma_unit(ch, b);
                self.io.dma.budget -= cost as i64;
                self.io.dma.rr = 1 - ch;
                did = true;
                if self.io.dma.chcr[ch] & 2 != 0 {
                    ended = true;
                }
                break;
            }
            if !did {
                break;
            }
        }
        if !self.io.dma.enabled(0) && !self.io.dma.enabled(1) {
            self.io.dma.budget = 0;
        }
        ended
    }

    fn dma_read(&mut self, a: u32, size: u32, b: &mut impl Board) -> u32 {
        if a >= 0xFFFF_FE00 {
            let v = match size {
                1 => self.io.read8(a) as u32,
                2 => self.io.read16(a) as u32,
                _ => self.io.read32(a),
            };
            if a == 0xFFFF_FE05 {
                self.io.sci.ssr &= !0x40;
            }
            return v;
        }
        let a = a & 0x1FFF_FFFF;
        match size {
            1 => b.read8(a) as u32,
            2 => b.read16(a) as u32,
            _ => b.read32(a),
        }
    }

    fn dma_write(&mut self, a: u32, size: u32, v: u32, b: &mut impl Board) {
        if a >= 0xFFFF_FE00 {
            let now = self.clock;
            match size {
                1 => self.io.write8(a, v as u8, now),
                2 => self.io.write16(a, v as u16, now),
                _ => self.io.write32(a, v, now),
            }
            if a == 0xFFFF_FE03 {
                self.io.sci.ssr &= !0x84;
                self.io.sci_start(now);
            }
            return;
        }
        let a = a & 0x1FFF_FFFF;
        match size {
            1 => b.write8(a, v as u8),
            2 => b.write16(a, v as u16),
            _ => b.write32(a, v),
        }
    }

    /// One transfer unit on `ch`; returns the bus cycles it took.
    fn dma_unit(&mut self, ch: usize, b: &mut impl Board) -> u32 {
        let chcr = self.io.dma.chcr[ch];
        let ts = (chcr >> 10) & 3;
        let size = [1u32, 2, 4, 16][ts as usize];
        let step = |mode: u32, sz: u32| -> u32 {
            match mode {
                1 => sz,
                2 => sz.wrapping_neg(),
                _ => 0,
            }
        };
        let (mut src, mut dst) = (self.io.dma.sar[ch], self.io.dma.dar[ch]);
        let mut cycles = 0u32;
        if size == 16 {
            for _ in 0..4 {
                let v = self.dma_read(src, 4, b);
                self.dma_write(dst, 4, v, b);
                src = src.wrapping_add(4);
                dst = dst.wrapping_add(step((chcr >> 14) & 3, 4));
                cycles += 2;
            }
            // 16-byte units always step the source by 16.
            self.io.dma.sar[ch] = self.io.dma.sar[ch].wrapping_add(16);
            self.io.dma.dar[ch] = dst;
        } else {
            let v = self.dma_read(src, size, b);
            self.dma_write(dst, size, v, b);
            self.io.dma.sar[ch] = src.wrapping_add(step((chcr >> 12) & 3, size));
            self.io.dma.dar[ch] = dst.wrapping_add(step((chcr >> 14) & 3, size));
            cycles += 2;
        }
        cycles += b.take_wait();
        if chcr & 0x200 == 0 && self.io.dma.drcr[ch] == 0 {
            b.dack(ch);
        }
        let dec = if size == 16 { 4 } else { 1 };
        let left = self.io.dma.tcr[ch].wrapping_sub(dec) & 0xFF_FFFF;
        self.io.dma.tcr[ch] = left;
        if left == 0 || (size == 16 && left > 0xFF_FFF0) {
            self.io.dma.tcr[ch] = 0;
            self.io.dma.chcr[ch] |= 2;
        }
        cycles
    }

    /// The machine state. The layout up to the on-chip modules is
    /// `aruan_sh2::soc::Sh7604`'s; the direct interrupt request follows.
    pub fn save(&self, w: &mut Writer) {
        self.cpu.save(w);
        w.u32(self.cpu.irq_level as u32);
        self.cache.save(w);
        w.u64(self.clock);
        let io = &self.io;
        for v in [
            io.ipra, io.iprb, io.vcra, io.vcrb, io.vcrc, io.vcrd, io.vcrwdt, io.icr,
        ] {
            w.u16(v);
        }
        let d = &io.divu;
        for v in [d.dvsr, d.dvcr, d.vcrdiv, d.dvdnth, d.dvdntl] {
            w.u32(v);
        }
        w.u64(d.busy_until);
        let f = &io.frt;
        for v in [f.tier, f.ftcsr, f.tcr, f.tocr, f.temp] {
            w.u8(v);
        }
        for v in [f.frc, f.ocra, f.ocrb, f.icr] {
            w.u16(v);
        }
        w.u32(f.acc);
        w.u8(io.wdt.wtcsr);
        w.u8(io.wdt.wtcnt);
        w.u8(io.wdt.rstcsr);
        w.u32(io.wdt.acc);
        let m = &io.dma;
        for ch in 0..2 {
            for v in [m.sar[ch], m.dar[ch], m.tcr[ch], m.chcr[ch], m.vcr[ch]] {
                w.u32(v);
            }
            w.u8(m.drcr[ch]);
        }
        w.u32(m.dmaor);
        w.u64(m.budget as u64);
        w.u8(m.rr as u8);
        let s = &io.sci;
        for v in [s.smr, s.brr, s.scr, s.tdr, s.ssr, s.rdr] {
            w.u8(v);
        }
        w.bool(s.shifting.is_some());
        let (sb, st) = s.shifting.unwrap_or((0, 0));
        w.u8(sb);
        w.u64(st);
        w.u16s(&io.bsc);
        w.u8(io.sbycr);
        w.bytes(&io.ubc);
        let (el, ev) = self.ext.unwrap_or((0, 0));
        w.u8(el);
        w.u8(ev);
        let (al, av) = self.accepted.unwrap_or((0, 0));
        w.u8(al);
        w.u8(av);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        self.cpu.load(r)?;
        self.cpu.irq_level = r.u32()? as u8;
        self.cache.load(r)?;
        self.clock = r.u64()?;
        let io = &mut self.io;
        for v in [
            &mut io.ipra,
            &mut io.iprb,
            &mut io.vcra,
            &mut io.vcrb,
            &mut io.vcrc,
            &mut io.vcrd,
            &mut io.vcrwdt,
            &mut io.icr,
        ] {
            *v = r.u16()?;
        }
        let d = &mut io.divu;
        for v in [
            &mut d.dvsr,
            &mut d.dvcr,
            &mut d.vcrdiv,
            &mut d.dvdnth,
            &mut d.dvdntl,
        ] {
            *v = r.u32()?;
        }
        d.busy_until = r.u64()?;
        let f = &mut io.frt;
        for v in [
            &mut f.tier,
            &mut f.ftcsr,
            &mut f.tcr,
            &mut f.tocr,
            &mut f.temp,
        ] {
            *v = r.u8()?;
        }
        for v in [&mut f.frc, &mut f.ocra, &mut f.ocrb, &mut f.icr] {
            *v = r.u16()?;
        }
        f.acc = r.u32()?;
        f.left = 0;
        io.wdt.wtcsr = r.u8()?;
        io.wdt.wtcnt = r.u8()?;
        io.wdt.rstcsr = r.u8()?;
        io.wdt.acc = r.u32()?;
        let m = &mut io.dma;
        for ch in 0..2 {
            for v in [
                &mut m.sar[ch],
                &mut m.dar[ch],
                &mut m.tcr[ch],
                &mut m.chcr[ch],
                &mut m.vcr[ch],
            ] {
                *v = r.u32()?;
            }
            m.drcr[ch] = r.u8()?;
        }
        m.dmaor = r.u32()?;
        m.budget = r.u64()? as i64;
        m.rr = r.u8()? as usize & 1;
        let s = &mut io.sci;
        for v in [
            &mut s.smr, &mut s.brr, &mut s.scr, &mut s.tdr, &mut s.ssr, &mut s.rdr,
        ] {
            *v = r.u8()?;
        }
        let shifting = r.bool()?;
        let sb = r.u8()?;
        let st = r.u64()?;
        s.shifting = shifting.then_some((sb, st));
        r.u16s_into(&mut io.bsc)?;
        io.sbycr = r.u8()?;
        r.bytes_into(&mut io.ubc)?;
        io.update_irq();
        let (el, ev) = (r.u8()?, r.u8()?);
        self.ext = (el != 0).then_some((el, ev));
        let (al, av) = (r.u8()?, r.u8()?);
        self.accepted = (al != 0).then_some((al, av));
        self.rt = Rt::default();
        self.idle = Idle::default();
        Ok(())
    }

    /// One-line summary of the on-chip state for debug reports.
    pub fn debug_line(&self) -> String {
        let io = &self.io;
        format!(
            "ccr {:02X} cache hit/miss {}/{} | ipra {:04X} iprb {:04X} onchip irq {:?} | frt frc {:04X} ocra {:04X} tcsr {:02X} tier {:02X} | wdt {:02X}/{:02X} | dma or {:X} ch0 {:08X}->{:08X} n {:X} cr {:04X} ch1 {:08X}->{:08X} n {:X} cr {:04X} | divu {:08X}/{:08X} cr {:X} | idle skipped {}",
            self.cache.ccr,
            self.cache.stats[0],
            self.cache.stats[1],
            io.ipra,
            io.iprb,
            io.irq,
            io.frt.frc,
            io.frt.ocra,
            io.frt.ftcsr,
            io.frt.tier,
            io.wdt.wtcsr,
            io.wdt.wtcnt,
            io.dma.dmaor,
            io.dma.sar[0],
            io.dma.dar[0],
            io.dma.tcr[0],
            io.dma.chcr[0],
            io.dma.sar[1],
            io.dma.dar[1],
            io.dma.tcr[1],
            io.dma.chcr[1],
            io.divu.dvdntl,
            io.divu.dvdnth,
            io.divu.dvcr,
            self.idle_skipped
        )
    }
}

#[cfg(test)]
mod tests;
