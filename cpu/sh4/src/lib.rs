//! Hitachi SH-4 (SH7750 family; the Dreamcast's SH7091) interpreter.
//!
//! The core holds the CPU registers (banked general registers, the two
//! FPU banks), the address translation (P0-P4 areas, the UTLB / ITLB,
//! the operand cache used as RAM, the store queues) and the on-chip
//! modules a program reaches through P4 (`onchip`). Everything outside
//! the chip — areas 0-7 of the 29-bit physical space — goes through
//! the board's `Bus`.
//!
//! Little-endian, 16-bit fixed instructions, delayed branches. Each
//! instruction returns an estimate of the clocks it takes (the SH-4
//! issues up to two per clock; the estimate is for pacing only).

use aruan_snap::{Reader, Result, Writer};

mod exec;
mod fpu;
#[cfg(target_arch = "x86_64")]
pub mod jit;
pub mod mmu;
pub mod onchip;

pub use onchip::OnChip;

/// The board as the SH-4 sees it: 29-bit physical addresses, already
/// aligned by the core.
pub trait Bus {
    fn read8(&mut self, a: u32) -> u8;
    fn read16(&mut self, a: u32) -> u16;
    fn read32(&mut self, a: u32) -> u32;
    fn write8(&mut self, a: u32, v: u8);
    fn write16(&mut self, a: u32, v: u16);
    fn write32(&mut self, a: u32, v: u32);
    /// A 64-bit access (FMOV with FPSCR.SZ = 1): the low word is the one
    /// at `a`.
    fn read64(&mut self, a: u32) -> u64 {
        let lo = self.read32(a) as u64;
        let hi = self.read32(a.wrapping_add(4)) as u64;
        lo | hi << 32
    }
    fn write64(&mut self, a: u32, v: u64) {
        self.write32(a, v as u32);
        self.write32(a.wrapping_add(4), (v >> 32) as u32);
    }
    /// A 32-byte burst (store queue flush, DMA block).
    fn write_burst(&mut self, a: u32, data: &[u32; 8]) {
        for (i, &v) in data.iter().enumerate() {
            self.write32(a.wrapping_add(i as u32 * 4), v);
        }
    }
    fn fetch16(&mut self, a: u32) -> u16 {
        self.read16(a)
    }
    /// Code bytes looked at without fetching them (the divide's look
    /// ahead, `fpu::divide_clocks`): no bus cycle of the program's own.
    fn peek16(&mut self, a: u32) -> u16 {
        self.fetch16(a)
    }
    /// An opcode the SH-4 does not define, at `pc`. Return true to stop
    /// the CPU there (the board handles it, e.g. a built-in system call,
    /// and moves the PC on); false raises the illegal-instruction
    /// exception.
    fn undefined(&mut self, pc: u32, op: u16) -> bool {
        let _ = (pc, op);
        false
    }
    /// Debug hook: the serial port sent a byte.
    fn serial_out(&mut self, byte: u8) {
        let _ = byte;
    }
    /// The board has something for the CPU (an interrupt line changed,
    /// or it wants the CPU to stop so it can act): checked after every
    /// instruction, so keep it a plain flag read.
    fn attention(&self) -> bool {
        false
    }
    /// Called when `attention` was true: the new IRL value and whether
    /// to stop the run.
    fn acknowledge(&mut self) -> (u8, bool) {
        (15, false)
    }
    /// A read of port A's data register (PDTRA): `pdtra` holds what
    /// the output pins drive; the board adds its input pins (the
    /// Dreamcast's video cable type sits on bits 9-8).
    fn port_a_inputs(&mut self, pctra: u32, pdtra: u16) -> u16 {
        let _ = pctra;
        pdtra
    }
    /// For the recompiler: a number that changes whenever the memory
    /// page holding physical address `a` is written, by anyone (CPU,
    /// DMA, ...). None = code there is never compiled (the interpreter
    /// runs it).
    fn code_version(&self, a: u32) -> Option<u32> {
        let _ = a;
        None
    }
    /// For the recompiler: the board's main memory, which compiled code
    /// reads and writes directly and the only place code is compiled
    /// from. `code_version` must answer from the same counters for
    /// every address inside it. None = no recompiler on this board.
    fn jit_ram(&mut self) -> Option<JitRam> {
        None
    }
}

/// Log2 of the page size of `JitRam::ver`.
pub const JIT_PAGE_SHIFT: u32 = 10;

/// Main memory as compiled code uses it: a physical address `p` lies in
/// it when `p & area_mask == area_val`, at byte `p & off_mask` of
/// `base`; `ver` holds a write counter per 1 KiB page (the recompiler
/// adds 1 for each of its stores, like every other writer must). Both
/// pointers must stay valid, at the same addresses, while the CPU runs.
#[derive(Clone, Copy, Debug)]
pub struct JitRam {
    pub base: *mut u8,
    pub ver: *mut u32,
    pub area_mask: u32,
    pub area_val: u32,
    pub off_mask: u32,
}

/// The recompiler of a core (not cloned: a copy starts without code).
#[derive(Default)]
pub struct JitSlot {
    #[cfg(target_arch = "x86_64")]
    pub jit: Option<Box<jit::Jit>>,
}

impl Clone for JitSlot {
    fn clone(&self) -> Self {
        JitSlot::default()
    }
}

// Status register bits.
pub const SR_T: u32 = 1;
pub const SR_S: u32 = 1 << 1;
pub const SR_Q: u32 = 1 << 8;
pub const SR_M: u32 = 1 << 9;
pub const SR_FD: u32 = 1 << 15;
pub const SR_BL: u32 = 1 << 28;
pub const SR_RB: u32 = 1 << 29;
pub const SR_MD: u32 = 1 << 30;
const SR_MASK: u32 = 0x7000_83F3;

// FPSCR bits.
pub const FPSCR_RM: u32 = 3;
pub const FPSCR_DN: u32 = 1 << 18;
pub const FPSCR_PR: u32 = 1 << 19;
pub const FPSCR_SZ: u32 = 1 << 20;
pub const FPSCR_FR: u32 = 1 << 21;
const FPSCR_MASK: u32 = 0x003F_FFFF;

/// Exception codes (EXPEVT / INTEVT values).
pub mod evt {
    pub const TLB_MISS_R: u32 = 0x040;
    pub const TLB_MISS_W: u32 = 0x060;
    pub const INITIAL_WRITE: u32 = 0x080;
    pub const TLB_PROT_R: u32 = 0x0A0;
    pub const TLB_PROT_W: u32 = 0x0C0;
    pub const ADDR_ERR_R: u32 = 0x0E0;
    pub const ADDR_ERR_W: u32 = 0x100;
    pub const TRAP: u32 = 0x160;
    pub const ILLEGAL: u32 = 0x180;
    pub const SLOT_ILLEGAL: u32 = 0x1A0;
    pub const FPU_DISABLED: u32 = 0x800;
    pub const SLOT_FPU_DISABLED: u32 = 0x820;
}

#[derive(Clone)]
pub struct Sh4 {
    /// R0-R15 as currently visible (R0-R7 from the active bank).
    pub r: [u32; 16],
    /// The other bank's R0-R7.
    pub rb: [u32; 8],
    pub sr: u32,
    pub gbr: u32,
    pub vbr: u32,
    pub ssr: u32,
    pub spc: u32,
    pub sgr: u32,
    pub dbr: u32,
    pub mach: u32,
    pub macl: u32,
    pub pr: u32,
    pub pc: u32,
    pub fpscr: u32,
    pub fpul: u32,
    /// FR0-FR15 of the active bank (raw bits).
    pub fr: [u32; 16],
    /// XF0-XF15: the other bank.
    pub xf: [u32; 16],
    pub sleeping: bool,
    /// Clocks run so far.
    pub cycles: u64,
    /// No address translation at all: every address goes to the bus
    /// unchanged (instruction test vectors).
    pub flat: bool,
    /// Pending exception from the instruction being executed.
    pub(crate) exc: u32,
    pub(crate) exc_addr: u32,
    /// The board asked the CPU to stop (`Bus::undefined` handled).
    pub stopped: bool,
    pub oc: OnChip,
    pub tlb: mmu::Tlb,
    /// Last undefined opcode raised as an exception (debug).
    pub illegal: Option<(u32, u16)>,
    /// Debug: ring of recent PCs (when `trace_len` > 0).
    pub trace: Vec<u32>,
    pub trace_len: usize,
    trace_pos: usize,
    /// Stores done (idle-loop detection).
    writes: u64,
    /// Idle-loop detection: the loop head, the state seen there, and how
    /// many identical passes in a row.
    spin_pc: u32,
    spin_state: [u32; 40],
    spin_count: u32,
    spin_writes: u64,
    spin_valid: bool,
    /// Skip idle polling loops to the next event (on by default).
    pub skip_idle: bool,
    /// Clocks skipped that way (statistics).
    pub idle_skipped: u64,
    /// Run compiled code where possible (`set_jit`).
    pub jit_on: bool,
    pub jit: JitSlot,
    /// Recompiler bookkeeping: the last instruction a block ran; a jump
    /// asking to be patched to its target (address of its rel32, the
    /// mode it continues in); a 64-bit value passed to / from a helper;
    /// the board's main memory and its page counters during a run.
    pub(crate) jit_last: u32,
    pub(crate) jit_link: u64,
    pub(crate) jit_link_mode: u32,
    pub(crate) jit_tmp: u64,
    pub(crate) jit_ram: u64,
    pub(crate) jit_ver: u64,
}

impl Default for Sh4 {
    fn default() -> Self {
        Self::new()
    }
}

#[inline]
pub(crate) fn sext8(v: u32) -> u32 {
    v as u8 as i8 as i32 as u32
}
#[inline]
pub(crate) fn sext12(v: u32) -> u32 {
    (((v & 0xFFF) << 20) as i32 >> 20) as u32
}
#[inline]
pub(crate) fn sext16(v: u32) -> u32 {
    v as u16 as i16 as i32 as u32
}

/// Where a virtual address lands.
enum Target {
    /// Physical address on the board.
    Ext(u32),
    /// Operand cache RAM offset.
    OcRam(usize),
    /// On-chip register / array space (P4 address).
    P4(u32),
}

impl Sh4 {
    pub fn new() -> Self {
        let mut s = Sh4 {
            r: [0; 16],
            rb: [0; 8],
            sr: 0,
            gbr: 0,
            vbr: 0,
            ssr: 0,
            spc: 0,
            sgr: 0,
            dbr: 0,
            mach: 0,
            macl: 0,
            pr: 0,
            pc: 0,
            fpscr: 0,
            fpul: 0,
            fr: [0; 16],
            xf: [0; 16],
            sleeping: false,
            cycles: 0,
            flat: false,
            exc: 0,
            exc_addr: 0,
            stopped: false,
            oc: OnChip::new(),
            tlb: mmu::Tlb::new(),
            illegal: None,
            trace: Vec::new(),
            trace_len: 0,
            trace_pos: 0,
            writes: 0,
            spin_pc: 0,
            spin_state: [0; 40],
            spin_count: 0,
            spin_writes: 0,
            spin_valid: false,
            skip_idle: true,
            idle_skipped: 0,
            jit_on: false,
            jit: JitSlot::default(),
            jit_last: 0,
            jit_link: 0,
            jit_link_mode: 0,
            jit_tmp: 0,
            jit_ram: 0,
            jit_ver: 0,
        };
        s.reset();
        s
    }

    /// Power-on reset: privileged, bank 1, interrupts blocked, PC at the
    /// reset vector.
    pub fn reset(&mut self) {
        self.r = [0; 16];
        self.rb = [0; 8];
        self.sr = 0x7000_00F0;
        self.vbr = 0;
        self.fpscr = 0x0004_0001;
        self.pc = 0xA000_0000;
        self.sleeping = false;
        self.exc = 0;
        self.stopped = false;
        self.oc = OnChip::new();
        self.tlb = mmu::Tlb::new();
    }

    // ---- status register / banks ----

    #[inline]
    pub fn t(&self) -> bool {
        self.sr & SR_T != 0
    }
    #[inline]
    pub(crate) fn set_t(&mut self, v: bool) {
        self.sr = (self.sr & !SR_T) | v as u32;
    }

    fn bank1(sr: u32) -> bool {
        sr & (SR_MD | SR_RB) == SR_MD | SR_RB
    }

    /// Write SR (switching the register bank when the active one
    /// changes).
    pub fn set_sr(&mut self, v: u32) {
        // RB only exists in privileged mode.
        let v = if v & SR_MD == 0 {
            v & SR_MASK & !SR_RB
        } else {
            v & SR_MASK
        };
        if Self::bank1(self.sr) != Self::bank1(v) {
            for i in 0..8 {
                std::mem::swap(&mut self.r[i], &mut self.rb[i]);
            }
        }
        self.sr = v;
    }

    /// Write FPSCR (switching the FPU register bank when FR changes).
    pub fn set_fpscr(&mut self, v: u32) {
        let v = v & FPSCR_MASK;
        if (self.fpscr ^ v) & FPSCR_FR != 0 {
            std::mem::swap(&mut self.fr, &mut self.xf);
        }
        self.fpscr = v;
    }

    /// Bank 0 / bank 1 register `i` (0-7) regardless of the active bank.
    pub fn bank_reg(&self, bank: usize, i: usize) -> u32 {
        if Self::bank1(self.sr) == (bank == 1) {
            self.r[i]
        } else {
            self.rb[i]
        }
    }

    // ---- address translation ----

    #[inline]
    fn privileged(&self) -> bool {
        self.sr & SR_MD != 0
    }

    /// Translate a data access. `Err` = an exception was raised.
    #[inline(always)]
    fn data_target(&mut self, a: u32, write: bool) -> std::result::Result<Target, ()> {
        if self.flat {
            return Ok(Target::Ext(a));
        }
        if a < 0x8000_0000 {
            if a >= 0x7C00_0000 && self.oc.ccr & onchip::CCR_ORA != 0 {
                let sel = if self.oc.ccr & onchip::CCR_OIX != 0 {
                    (a >> 13) & 0x1000
                } else {
                    (a >> 1) & 0x1000
                };
                return Ok(Target::OcRam((sel | (a & 0xFFF)) as usize));
            }
            if self.oc.mmucr & 1 != 0 {
                return self.utlb_translate(a, write).map(Target::Ext);
            }
            return Ok(Target::Ext(a & 0x1FFF_FFFF));
        }
        if a < 0xC000_0000 {
            return Ok(Target::Ext(a & 0x1FFF_FFFF));
        }
        if a < 0xE000_0000 {
            if self.oc.mmucr & 1 != 0 {
                return self.utlb_translate(a, write).map(Target::Ext);
            }
            return Ok(Target::Ext(a & 0x1FFF_FFFF));
        }
        Ok(Target::P4(a))
    }

    fn utlb_translate(&mut self, a: u32, write: bool) -> std::result::Result<u32, ()> {
        let asid = self.oc.pteh & 0xFF;
        let sv = self.oc.mmucr & (1 << 8) != 0;
        match self.tlb.lookup(a, asid, sv) {
            Some(e) => {
                let pr = (e.ptel >> 5) & 3;
                let user = !self.privileged();
                let ok = match (user, write) {
                    (false, false) => true,
                    (false, true) => pr & 1 != 0,
                    (true, false) => pr & 2 != 0,
                    (true, true) => pr == 3,
                };
                if !ok {
                    self.fault(
                        if write {
                            evt::TLB_PROT_W
                        } else {
                            evt::TLB_PROT_R
                        },
                        a,
                    );
                    return Err(());
                }
                if write && e.ptel & 4 == 0 {
                    self.fault(evt::INITIAL_WRITE, a);
                    return Err(());
                }
                Ok(e.phys(a))
            }
            None => {
                self.fault(
                    if write {
                        evt::TLB_MISS_W
                    } else {
                        evt::TLB_MISS_R
                    },
                    a,
                );
                Err(())
            }
        }
    }

    #[inline]
    pub(crate) fn fault(&mut self, code: u32, a: u32) {
        if self.exc == 0 {
            self.exc = code;
            self.exc_addr = a;
        }
    }

    /// Instruction fetch address.
    #[inline(always)]
    fn fetch_addr(&mut self, a: u32) -> std::result::Result<u32, ()> {
        if self.flat {
            return Ok(a);
        }
        if a & 0x8000_0000 == 0 || (a >= 0xC000_0000 && a < 0xE000_0000) {
            if self.oc.mmucr & 1 != 0 {
                return self.utlb_translate(a, false);
            }
        }
        Ok(a & 0x1FFF_FFFF)
    }

    /// The physical address code at `a` is fetched from (None when it
    /// does not translate; a fault is left in `exc` for the caller).
    pub(crate) fn code_phys(&mut self, a: u32) -> Option<u32> {
        self.fetch_addr(a).ok()
    }

    #[inline(always)]
    pub(crate) fn fetch<B: Bus>(&mut self, b: &mut B, a: u32) -> u16 {
        match self.fetch_addr(a) {
            Ok(p) => b.fetch16(p),
            Err(()) => 0x0009,
        }
    }

    // ---- data accesses (an exception leaves `exc` set) ----

    /// Extra clocks of a data access to external address `p` (`n` = 1, 2
    /// for 64 bits). Main memory (area 3) costs none: it is reached
    /// through the operand cache, and a hit issues in the load / store
    /// pipe without a bus cycle (the model has no cache misses, and no
    /// dual issue either, which leaves it on the slow side). Every other
    /// area (hardware registers, VRAM, sound memory, the TA, ...) keeps
    /// its bus clock. One clock per main-memory access made the SH-4 far
    /// slower than the hardware: Dead or Alive 2's attract story ran its
    /// training scene at 30 renders a second, and the game, which steps
    /// its animation once per rendered frame, played it at half speed
    /// until the story cut to the next shot on time (the owner's
    /// "characters slow down, then move fast again"). The SingleStepTests
    /// board (`flat`) keeps one clock per access.
    #[inline(always)]
    fn bus_clocks(&self, p: u32, n: u64) -> u64 {
        if !self.flat && p & 0x1C00_0000 == 0x0C00_0000 {
            0
        } else {
            n
        }
    }

    #[inline]
    pub fn read8<B: Bus>(&mut self, b: &mut B, a: u32) -> u8 {
        match self.data_target(a, false) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 1);
                b.read8(p)
            }
            Ok(Target::OcRam(o)) => self.oc.ocram[o],
            Ok(Target::P4(p)) => self.p4_read(b, p, 1) as u8,
            Err(()) => 0,
        }
    }

    #[inline]
    pub fn read16<B: Bus>(&mut self, b: &mut B, a: u32) -> u16 {
        if a & 1 != 0 && !self.flat {
            self.fault(evt::ADDR_ERR_R, a);
            return 0;
        }
        match self.data_target(a, false) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 1);
                b.read16(p)
            }
            Ok(Target::OcRam(o)) => u16::from_le_bytes([self.oc.ocram[o], self.oc.ocram[o + 1]]),
            Ok(Target::P4(p)) => self.p4_read(b, p, 2) as u16,
            Err(()) => 0,
        }
    }

    #[inline]
    pub fn read32<B: Bus>(&mut self, b: &mut B, a: u32) -> u32 {
        if a & 3 != 0 && !self.flat {
            self.fault(evt::ADDR_ERR_R, a);
            return 0;
        }
        match self.data_target(a, false) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 1);
                b.read32(p)
            }
            Ok(Target::OcRam(o)) => u32::from_le_bytes(self.oc.ocram[o..o + 4].try_into().unwrap()),
            Ok(Target::P4(p)) => self.p4_read(b, p, 4),
            Err(()) => 0,
        }
    }

    #[inline]
    pub fn read64<B: Bus>(&mut self, b: &mut B, a: u32) -> u64 {
        if a & 7 != 0 && !self.flat {
            self.fault(evt::ADDR_ERR_R, a);
            return 0;
        }
        match self.data_target(a, false) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 2);
                b.read64(p)
            }
            Ok(Target::OcRam(o)) => u64::from_le_bytes(self.oc.ocram[o..o + 8].try_into().unwrap()),
            Ok(Target::P4(p)) => {
                let lo = self.p4_read(b, p, 4) as u64;
                lo | (self.p4_read(b, p + 4, 4) as u64) << 32
            }
            Err(()) => 0,
        }
    }

    #[inline]
    pub fn write8<B: Bus>(&mut self, b: &mut B, a: u32, v: u8) {
        self.writes += 1;
        match self.data_target(a, true) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 1);
                b.write8(p, v)
            }
            Ok(Target::OcRam(o)) => self.oc.ocram[o] = v,
            Ok(Target::P4(p)) => self.p4_write(b, p, v as u32, 1),
            Err(()) => {}
        }
    }

    #[inline]
    pub fn write16<B: Bus>(&mut self, b: &mut B, a: u32, v: u16) {
        self.writes += 1;
        if a & 1 != 0 && !self.flat {
            self.fault(evt::ADDR_ERR_W, a);
            return;
        }
        match self.data_target(a, true) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 1);
                b.write16(p, v)
            }
            Ok(Target::OcRam(o)) => self.oc.ocram[o..o + 2].copy_from_slice(&v.to_le_bytes()),
            Ok(Target::P4(p)) => self.p4_write(b, p, v as u32, 2),
            Err(()) => {}
        }
    }

    #[inline]
    pub fn write32<B: Bus>(&mut self, b: &mut B, a: u32, v: u32) {
        self.writes += 1;
        if a & 3 != 0 && !self.flat {
            self.fault(evt::ADDR_ERR_W, a);
            return;
        }
        match self.data_target(a, true) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 1);
                b.write32(p, v)
            }
            Ok(Target::OcRam(o)) => self.oc.ocram[o..o + 4].copy_from_slice(&v.to_le_bytes()),
            Ok(Target::P4(p)) => self.p4_write(b, p, v, 4),
            Err(()) => {}
        }
    }

    #[inline]
    pub fn write64<B: Bus>(&mut self, b: &mut B, a: u32, v: u64) {
        self.writes += 1;
        if a & 7 != 0 && !self.flat {
            self.fault(evt::ADDR_ERR_W, a);
            return;
        }
        match self.data_target(a, true) {
            Ok(Target::Ext(p)) => {
                self.cycles += self.bus_clocks(p, 2);
                b.write64(p, v)
            }
            Ok(Target::OcRam(o)) => self.oc.ocram[o..o + 8].copy_from_slice(&v.to_le_bytes()),
            Ok(Target::P4(p)) => {
                self.p4_write(b, p, v as u32, 4);
                self.p4_write(b, p + 4, (v >> 32) as u32, 4);
            }
            Err(()) => {}
        }
    }

    fn p4_read<B: Bus>(&mut self, b: &mut B, a: u32, size: u32) -> u32 {
        if a < 0xE400_0000 {
            // Store queues read back their contents.
            let q = ((a >> 5) & 1) as usize;
            return self.oc.sq[q][((a >> 2) & 7) as usize];
        }
        self.oc.read(b, a, size, self.cycles, &mut self.tlb)
    }

    fn p4_write<B: Bus>(&mut self, b: &mut B, a: u32, v: u32, size: u32) {
        if a < 0xE400_0000 {
            let q = ((a >> 5) & 1) as usize;
            let i = ((a >> 2) & 7) as usize;
            match size {
                4 => self.oc.sq[q][i] = v,
                2 => {
                    let sh = (a & 2) * 8;
                    let w = &mut self.oc.sq[q][i];
                    *w = (*w & !(0xFFFF << sh)) | (v & 0xFFFF) << sh;
                }
                _ => {
                    let sh = (a & 3) * 8;
                    let w = &mut self.oc.sq[q][i];
                    *w = (*w & !(0xFF << sh)) | (v & 0xFF) << sh;
                }
            }
            return;
        }
        let now = self.cycles;
        self.oc.write(b, a, v, size, now, &mut self.tlb);
    }

    /// PREF @Rn: a store-queue address flushes that queue to memory.
    pub(crate) fn pref<B: Bus>(&mut self, b: &mut B, a: u32) {
        if self.flat || (a >> 26) != 0x38 {
            return;
        }
        let q = ((a >> 5) & 1) as usize;
        let dest = if self.oc.mmucr & 1 != 0 {
            match self
                .tlb
                .lookup(a, self.oc.pteh & 0xFF, self.oc.mmucr & (1 << 8) != 0)
            {
                Some(e) => e.phys(a) & !31,
                None => {
                    self.fault(evt::TLB_MISS_W, a);
                    return;
                }
            }
        } else {
            let qacr = if q == 0 { self.oc.qacr0 } else { self.oc.qacr1 };
            (a & 0x03FF_FFE0) | ((qacr & 0x1C) << 24)
        };
        let data = self.oc.sq[q];
        b.write_burst(dest, &data);
    }

    // ---- exceptions and interrupts ----

    /// Enter an exception handler: SPC / SSR / SGR saved, privileged,
    /// bank 1, blocked.
    fn enter(&mut self, spc: u32, offset: u32) {
        self.spc = spc;
        self.ssr = self.sr;
        self.sgr = self.r[15];
        let sr = self.sr | SR_MD | SR_RB | SR_BL;
        self.set_sr(sr);
        self.pc = self.vbr.wrapping_add(offset);
    }

    /// A general exception with code `code` for the instruction at `pc`.
    pub fn raise(&mut self, code: u32, pc: u32) {
        self.oc.expevt = code;
        let offset = match code {
            evt::TLB_MISS_R | evt::TLB_MISS_W => {
                self.oc.tea = self.exc_addr;
                self.oc.pteh = (self.oc.pteh & 0x3FF) | (self.exc_addr & !0x3FF);
                0x400
            }
            evt::INITIAL_WRITE
            | evt::TLB_PROT_R
            | evt::TLB_PROT_W
            | evt::ADDR_ERR_R
            | evt::ADDR_ERR_W => {
                self.oc.tea = self.exc_addr;
                self.oc.pteh = (self.oc.pteh & 0x3FF) | (self.exc_addr & !0x3FF);
                0x100
            }
            _ => 0x100,
        };
        self.enter(pc, offset);
    }

    /// Take an interrupt (INTEVT code `evt`).
    fn interrupt(&mut self, code: u32) {
        self.oc.intevt = code;
        self.sleeping = false;
        let pc = self.pc;
        self.enter(pc, 0x600);
    }

    /// External interrupt request lines (IRL3-0 value; 15 = none). The
    /// Dreamcast's system ASIC drives 9, 11 and 13.
    pub fn set_irl(&mut self, irl: u8) {
        if self.oc.irl != irl {
            self.oc.irl = irl;
            self.oc.update_irq();
        }
    }

    #[inline]
    pub(crate) fn irq_ready(&self) -> bool {
        self.oc.irq_prio > ((self.sr >> 4) & 0xF) && self.sr & SR_BL == 0
    }

    /// Execute one instruction (a branch together with its delay slot)
    /// or take an interrupt. Returns the clocks used.
    pub fn step<B: Bus>(&mut self, b: &mut B) -> u32 {
        if self.irq_ready() {
            let code = self.oc.irq_evt;
            self.interrupt(code);
            return 5;
        }
        if self.sleeping {
            return 4;
        }
        let pc = self.pc;
        if self.trace_len > 0 {
            self.trace_pc(pc);
        }
        let op = self.fetch(b, pc);
        if self.exc != 0 {
            let code = self.exc;
            self.exc = 0;
            self.raise(code, pc);
            return 5;
        }
        self.pc = pc.wrapping_add(2);
        let c = self.exec(b, op, pc, false);
        if self.exc != 0 {
            let code = self.exc;
            self.exc = 0;
            if code == u32::MAX {
                // Stopped by the board on an undefined opcode.
                self.pc = pc;
                return c;
            }
            self.raise(code, pc);
        }
        c
    }

    /// At a short backward branch: true when the loop has made two
    /// passes in a row with identical registers and no stores.
    fn spinning(&mut self) -> bool {
        // Cheap checks first: another loop head, or stores since the last
        // pass, mean this is no idle loop (most busy loops end here).
        if self.pc != self.spin_pc || self.writes != self.spin_writes {
            self.spin_pc = self.pc;
            self.spin_writes = self.writes;
            self.spin_count = 0;
            self.spin_valid = false;
            return false;
        }
        let mut st = [0u32; 40];
        st[..16].copy_from_slice(&self.r);
        st[16] = self.sr;
        st[17] = self.macl;
        st[18] = self.mach;
        st[19] = self.pr;
        st[20] = self.fpul;
        st[22] = self.gbr;
        st[24..40].copy_from_slice(&self.fr);
        if self.spin_valid && st == self.spin_state {
            self.spin_count += 1;
        } else {
            self.spin_state = st;
            self.spin_valid = true;
            self.spin_count = 0;
        }
        self.spin_count >= 2
    }

    fn trace_pc(&mut self, pc: u32) {
        if self.trace.len() < self.trace_len {
            self.trace.push(pc);
        } else {
            self.trace[self.trace_pos] = pc;
            self.trace_pos = (self.trace_pos + 1) % self.trace_len;
        }
    }

    /// The traced PCs, oldest first.
    pub fn trace_pcs(&self) -> Vec<u32> {
        let mut v = self.trace[self.trace_pos..].to_vec();
        v.extend_from_slice(&self.trace[..self.trace_pos]);
        v
    }

    /// Run until `self.cycles` reaches `until` (or the board stops the
    /// CPU). On-chip timers and their interrupts advance on the way.
    pub fn run<B: Bus>(&mut self, b: &mut B, until: u64) {
        #[cfg(target_arch = "x86_64")]
        if self.jit_on && self.trace_len == 0 && !self.flat {
            return self.run_jit(b, until);
        }
        self.stopped = false;
        while self.cycles < until && !self.stopped {
            let stop = until.min(self.oc.next_event);
            if self.sleeping && !self.irq_ready() {
                self.cycles = stop;
            } else {
                while self.cycles < stop {
                    if self.irq_ready() {
                        let code = self.oc.irq_evt;
                        self.interrupt(code);
                        self.cycles += 5;
                        continue;
                    }
                    let pc = self.pc;
                    if self.trace_len > 0 {
                        self.trace_pc(pc);
                    }
                    let op = self.fetch(b, pc);
                    if self.exc != 0 {
                        let code = self.exc;
                        self.exc = 0;
                        self.raise(code, pc);
                        self.cycles += 5;
                        continue;
                    }
                    self.pc = pc.wrapping_add(2);
                    let c = self.exec(b, op, pc, false);
                    self.cycles += c as u64;
                    if self.pc < pc && pc - self.pc <= 48 && self.skip_idle && self.spinning() {
                        // A polling loop that changes nothing: only an
                        // event (interrupt, DMA, video) can end it.
                        self.idle_skipped += stop - self.cycles.min(stop);
                        self.cycles = self.cycles.max(stop);
                        break;
                    }
                    if self.exc != 0 {
                        let code = self.exc;
                        self.exc = 0;
                        if code == u32::MAX {
                            self.pc = pc;
                            self.stopped = true;
                            break;
                        }
                        self.raise(code, pc);
                    }
                    if b.attention() {
                        let (irl, stop) = b.acknowledge();
                        self.set_irl(irl);
                        if stop {
                            self.stopped = true;
                            break;
                        }
                    }
                    if self.sleeping {
                        break;
                    }
                }
            }
            if self.cycles >= self.oc.next_event {
                let now = self.cycles;
                self.oc.advance(now);
            }
        }
    }

    /// Turn the recompiler on or off (on: when executable memory can be
    /// had; returns whether it is on).
    pub fn set_jit(&mut self, on: bool) -> bool {
        #[cfg(target_arch = "x86_64")]
        {
            if on && self.jit.jit.is_none() {
                self.jit.jit = jit::Jit::new();
            }
            self.jit_on = on && self.jit.jit.is_some();
        }
        self.jit_on
    }

    /// Recompiler statistics.
    #[cfg(target_arch = "x86_64")]
    pub fn jit_stats(&self) -> Option<jit::JitStats> {
        self.jit.jit.as_ref().map(|j| j.stats)
    }

    /// `run` with compiled blocks: the interpreter's loop, a chain of
    /// blocks at a time instead of one instruction. Where no block can
    /// be had (MMU on, code outside main memory, the board waiting for
    /// attention) and close to the stop time it steps the interpreter.
    #[cfg(target_arch = "x86_64")]
    fn run_jit<B: Bus>(&mut self, b: &mut B, until: u64) {
        self.stopped = false;
        let Some(ram) = b.jit_ram() else {
            self.jit_on = false;
            self.run(b, until);
            self.jit_on = true;
            return;
        };
        self.jit_ram = ram.base as u64;
        self.jit_ver = ram.ver as u64;
        let mut jit = self.jit.jit.take().expect("jit");
        // A jump waiting to be patched to the block at (pc, mode), as
        // long as no code was dropped since.
        let mut link: Option<(u64, u32, u32, u64)> = None;
        while self.cycles < until && !self.stopped {
            let stop = until.min(self.oc.next_event);
            if self.sleeping && !self.irq_ready() {
                self.cycles = stop;
            } else {
                // Set when a block found the stop time too close: the
                // rest of this stretch is interpreted.
                let mut interpret = false;
                while self.cycles < stop {
                    if self.irq_ready() {
                        let code = self.oc.irq_evt;
                        self.interrupt(code);
                        self.cycles += 5;
                        link = None;
                        continue;
                    }
                    let pc = self.pc;
                    // With the board already asking for attention the
                    // interpreter stops after one instruction: step it.
                    let phys = if interpret || self.oc.mmucr & 1 != 0 || b.attention() {
                        None
                    } else {
                        match self.fetch_addr(pc) {
                            Ok(p) => Some(p),
                            Err(()) => None,
                        }
                    };
                    let mode = jit::mode_of(self);
                    let code = phys.and_then(|p| match jit.lookup(b, p, mode) {
                        Some(c) => Some(c),
                        None => jit.compile(b, &ram, pc, p, mode),
                    });
                    if let Some((site, lpc, lmode, flushes)) = link.take() {
                        if let Some(c) = code {
                            if lpc == pc && lmode == mode && flushes == jit.stats.flushes {
                                jit.link(site, c);
                            }
                        }
                    }
                    let last = if let Some(code) = code {
                        let me: *mut Sh4 = self;
                        self.jit_link = 0;
                        // SAFETY: the code was compiled with `B`'s helpers
                        // and memory window (`compile` flushes when they
                        // change), and `jit_ram` / `jit_ver` were just set
                        // from this bus.
                        let r = unsafe { jit.run(me, b as *mut B as *mut u8, stop, code) };
                        if r == jit::RUN_TIME {
                            interpret = true;
                        }
                        if self.jit_link != 0 {
                            link = Some((
                                self.jit_link,
                                self.pc,
                                self.jit_link_mode,
                                jit.stats.flushes,
                            ));
                        }
                        self.jit_last
                    } else {
                        // The interpreter's step for this one instruction.
                        let op = self.fetch(b, pc);
                        if self.exc != 0 {
                            let code = self.exc;
                            self.exc = 0;
                            self.raise(code, pc);
                            self.cycles += 5;
                            continue;
                        }
                        self.pc = pc.wrapping_add(2);
                        let c = self.exec(b, op, pc, false);
                        self.cycles += c as u64;
                        pc
                    };
                    if self.pc < last && last - self.pc <= 48 && self.skip_idle && self.spinning() {
                        self.idle_skipped += stop - self.cycles.min(stop);
                        self.cycles = self.cycles.max(stop);
                        break;
                    }
                    if self.exc != 0 {
                        let code = self.exc;
                        self.exc = 0;
                        if code == u32::MAX {
                            self.pc = last;
                            self.stopped = true;
                            break;
                        }
                        self.raise(code, last);
                    }
                    if b.attention() {
                        let (irl, stop) = b.acknowledge();
                        self.set_irl(irl);
                        if stop {
                            self.stopped = true;
                            break;
                        }
                    }
                    if self.sleeping {
                        break;
                    }
                }
            }
            if self.cycles >= self.oc.next_event {
                let now = self.cycles;
                self.oc.advance(now);
            }
        }
        self.jit.jit = Some(jit);
    }

    /// Advance the on-chip timers to the current clock (after the board
    /// moved `cycles` itself).
    pub fn sync_onchip(&mut self) {
        let now = self.cycles;
        if now >= self.oc.next_event {
            self.oc.advance(now);
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32s(&self.r);
        w.u32s(&self.rb);
        for v in [
            self.sr, self.gbr, self.vbr, self.ssr, self.spc, self.sgr, self.dbr, self.mach,
            self.macl, self.pr, self.pc, self.fpscr, self.fpul,
        ] {
            w.u32(v);
        }
        w.u32s(&self.fr);
        w.u32s(&self.xf);
        w.bool(self.sleeping);
        w.u64(self.cycles);
        self.oc.save(w);
        self.tlb.save(w);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let regs = r.u32s()?;
        let rb = r.u32s()?;
        if regs.len() != 16 || rb.len() != 8 {
            return Err("SH-4 state: register count".into());
        }
        self.r.copy_from_slice(&regs);
        self.rb.copy_from_slice(&rb);
        self.sr = r.u32()?;
        self.gbr = r.u32()?;
        self.vbr = r.u32()?;
        self.ssr = r.u32()?;
        self.spc = r.u32()?;
        self.sgr = r.u32()?;
        self.dbr = r.u32()?;
        self.mach = r.u32()?;
        self.macl = r.u32()?;
        self.pr = r.u32()?;
        self.pc = r.u32()?;
        self.fpscr = r.u32()?;
        self.fpul = r.u32()?;
        let fr = r.u32s()?;
        let xf = r.u32s()?;
        if fr.len() != 16 || xf.len() != 16 {
            return Err("SH-4 state: FPU register count".into());
        }
        self.fr.copy_from_slice(&fr);
        self.xf.copy_from_slice(&xf);
        self.sleeping = r.bool()?;
        self.cycles = r.u64()?;
        self.oc.load(r)?;
        self.tlb.load(r)?;
        self.exc = 0;
        self.stopped = false;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
