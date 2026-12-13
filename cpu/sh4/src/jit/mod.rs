//! Recompiler: runs of SH-4 instructions become x86-64 code.
//!
//! The results are the interpreter's, instruction for instruction and
//! clock for clock (the interpreter stays the reference and the
//! fallback):
//! - a block is the run of instructions from an address up to and
//!   including the first unconditional branch (or 64 instructions); it
//!   is cached by physical address and FPU mode. Code is only compiled
//!   from the board's main memory (`Bus::jit_ram`), whose 1 KiB pages
//!   carry write counters: every block starts with a GUARD comparing the
//!   counters of its (at most two) pages with the values it was compiled
//!   for, so writes from any source — the CPU, store queues, DMA —
//!   retire stale code wherever the block is entered from;
//! - blocks CHAIN: a branch with a fixed target jumps straight to the
//!   target block (the jump is patched in the first time it is taken),
//!   register jumps look the target up in the block table inline
//!   (`ind` stub). Only time-outs, exceptions, board events and idle
//!   loop checks go back to the dispatcher;
//! - the clock lives in r14 and is brought up to date only where
//!   something can look at it (helper calls, exits). Before each run of
//!   inline instructions (a SEGMENT) one comparison makes sure the stop
//!   time is not reached before its last instruction starts; if it
//!   would be, the block leaves and the dispatcher interprets up to the
//!   stop time, so the run stops after exactly the instruction the
//!   interpreter would stop after;
//! - loads and stores check for main memory inline and go straight to
//!   host memory (stores bump the page's write counter and leave the
//!   block when they hit its own code); everything else takes the
//!   interpreter's access functions (`Stub::Mem`), which also raise the
//!   exceptions;
//! - integer and FPU instructions (single and double precision, 64-bit
//!   moves, FIPR, FTRV, FSRRA, FTRC) are emitted inline; the rest calls
//!   the interpreter for that one instruction (`fallback` / `pure`);
//! - after every helper call the block leaves when the board asks for
//!   attention, an interrupt became ready, an exception is pending, the
//!   MMU was turned on or the PC moved: the dispatcher then does exactly
//!   what the interpreter's loop does after that instruction.
//!
//! Registers in generated code: rbx = the core, r12 = the bus, r13 =
//! main memory, rbp = its page counters, r14 = the clock (less the
//! clocks the compiler still holds back), r15 = the stop time.

#![allow(clippy::missing_safety_doc)]

mod exec_mem;
#[allow(dead_code)]
mod x64;

use crate::{Bus, FPSCR_PR, FPSCR_SZ, JitRam, SR_FD, SR_T, Sh4, sext8};
use exec_mem::ExecMem;
use std::mem::offset_of;
use x64::{Alu, Asm, Cc, Label, R, Sh, m};

/// Room for the code (a block with its stubs is ~2 KiB; when it is
/// full everything is dropped and compiled again).
const CODE_SIZE: usize = 128 << 20;
/// Room kept free for one block.
const BLOCK_ROOM: usize = 96 * 1024;
const MAX_INSTS: usize = 64;
/// The block table: 2^BUCKET_BITS buckets of two blocks each.
const BUCKET_BITS: u32 = 18;
/// What spreads an address's high bits over the bucket index (code
/// more than the table's span apart must not land on the same buckets:
/// with a plain index Capcom vs. SNK Pro, 2 MiB of code, had block pairs
/// 1 MiB apart evicting each other at every call — 1.4 million compiles
/// in 30 seconds).
const HASH_MUL: u32 = 0x9E3B;
/// A segment is cut when it holds back more clocks than this.
const SEG_MAX: i32 = 160;
/// The interpreter's idle-loop test looks at backward branches this
/// short.
const SPIN_SPAN: u32 = 48;

#[cfg(windows)]
const ARGS: [R; 4] = [R::Rcx, R::Rdx, R::R8, R::R9];
#[cfg(not(windows))]
const ARGS: [R; 4] = [R::Rdi, R::Rsi, R::Rdx, R::Rcx];
/// Below the saved registers: the Windows home area, three scratch
/// words ([rsp + 32 / 40 / 48]) and 16-byte alignment at every call.
const FRAME: i32 = 56;
const SAVED: [R; 8] = [
    R::Rbx,
    R::Rbp,
    R::Rdi,
    R::Rsi,
    R::R12,
    R::R13,
    R::R14,
    R::R15,
];

const R_OFF: i32 = offset_of!(Sh4, r) as i32;
const SR_OFF: i32 = offset_of!(Sh4, sr) as i32;
const GBR_OFF: i32 = offset_of!(Sh4, gbr) as i32;
const MACH_OFF: i32 = offset_of!(Sh4, mach) as i32;
const MACL_OFF: i32 = offset_of!(Sh4, macl) as i32;
const PR_OFF: i32 = offset_of!(Sh4, pr) as i32;
const PC_OFF: i32 = offset_of!(Sh4, pc) as i32;
const CYC_OFF: i32 = offset_of!(Sh4, cycles) as i32;
const LAST_OFF: i32 = offset_of!(Sh4, jit_last) as i32;
const FR_OFF: i32 = offset_of!(Sh4, fr) as i32;
const XF_OFF: i32 = offset_of!(Sh4, xf) as i32;
const FPUL_OFF: i32 = offset_of!(Sh4, fpul) as i32;
const FPSCR_OFF: i32 = offset_of!(Sh4, fpscr) as i32;
const WRITES_OFF: i32 = offset_of!(Sh4, writes) as i32;
const SPIN_PC_OFF: i32 = offset_of!(Sh4, spin_pc) as i32;
const SPIN_WRITES_OFF: i32 = offset_of!(Sh4, spin_writes) as i32;
const SPIN_COUNT_OFF: i32 = offset_of!(Sh4, spin_count) as i32;
const SPIN_VALID_OFF: i32 = offset_of!(Sh4, spin_valid) as i32;
const LINK_OFF: i32 = offset_of!(Sh4, jit_link) as i32;
const LINK_MODE_OFF: i32 = offset_of!(Sh4, jit_link_mode) as i32;
const TMP_OFF: i32 = offset_of!(Sh4, jit_tmp) as i32;
const RAM_OFF: i32 = offset_of!(Sh4, jit_ram) as i32;
const VER_OFF: i32 = offset_of!(Sh4, jit_ver) as i32;
const SQ_OFF: i32 = (offset_of!(Sh4, oc) + offset_of!(crate::OnChip, sq)) as i32;

fn reg(i: usize) -> x64::Mem {
    m(R::Rbx, R_OFF + 4 * i as i32)
}

fn roff(i: usize) -> i32 {
    R_OFF + 4 * i as i32
}

fn froff(i: usize) -> i32 {
    FR_OFF + 4 * i as i32
}

fn freg(i: usize) -> x64::Mem {
    m(R::Rbx, froff(i))
}

/// The 64-bit register pair `i` of an SZ = 1 move: an odd number is the
/// XD pair (the other bank).
fn pair_off(i: usize) -> i32 {
    if i & 1 != 0 {
        XF_OFF + 4 * (i & 0xE) as i32
    } else {
        FR_OFF + 4 * i as i32
    }
}

/// Helper results (bits of the returned flags).
pub(crate) const F_EXC: u64 = 1;
pub(crate) const F_STOP: u64 = 2;

/// What a run of generated code returns: 0, or this when the stop time
/// would be reached inside the next segment (the dispatcher interprets
/// up to it).
pub(crate) const RUN_TIME: u64 = 1;

/// Statistics (tests, tuning).
#[derive(Clone, Copy, Debug, Default)]
pub struct JitStats {
    pub blocks: u64,
    pub bytes: u64,
    pub flushes: u64,
    pub runs: u64,
    /// Instructions emitted inline / through the interpreter.
    pub native: u64,
    pub fallback: u64,
    /// Blocks kept after a write into their pages (bytes unchanged).
    pub revalidated: u64,
    /// Blocks that replaced another one in a full bucket / changed code.
    pub conflicts: u64,
    pub changed: u64,
    /// Jumps patched to go straight to their target block.
    pub links: u64,
}

/// A block-table slot as the `ind` stub reads it.
#[repr(C)]
#[derive(Clone, Copy)]
struct Slot {
    phys: u32,
    mode: u32,
    code: u64,
}

const EMPTY: Slot = Slot {
    phys: u32::MAX,
    mode: 0,
    code: 0,
};

/// The rest of a slot's block: the last instruction's address, the page
/// counters it is valid for, its opcodes (in `Jit::ops`).
#[derive(Clone, Copy, Default)]
struct Info {
    end: u32,
    v0: u32,
    v1: u32,
    ops_at: u32,
    ops_n: u32,
}

/// The state inline code depends on: SR.FD, FPSCR.PR / SZ.
#[inline(always)]
pub(crate) fn mode_of(cpu: &Sh4) -> u32 {
    (cpu.sr & SR_FD) | (cpu.fpscr & (FPSCR_PR | FPSCR_SZ))
}

/// The mode's part of a bucket index.
#[inline(always)]
fn mode_hash(mode: u32) -> u32 {
    (((mode >> 19) & 3) | ((mode >> 15) & 1) << 2) << 15
}

/// The helpers one bus type's code calls.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Helpers {
    fallback: u64,
    pure: u64,
    pref: u64,
    rd8: u64,
    rd16: u64,
    rd32: u64,
    rd64: u64,
    wr8: u64,
    wr16: u64,
    wr32: u64,
    wr64: u64,
    /// The memory window the code was compiled for.
    area_mask: u32,
    area_val: u32,
    off_mask: u32,
}

pub struct Jit {
    mem: ExecMem,
    top: usize,
    enter: u64,
    epilogue: u64,
    epilogue_time: u64,
    ind: u64,
    /// Two slots per bucket (`ind` reads them).
    table: Box<[Slot]>,
    info: Box<[Info]>,
    /// Per bucket: the way the next block that finds it full replaces.
    turn: Box<[u8]>,
    ops: Vec<u16>,
    helpers: Option<Helpers>,
    asm: Asm,
    pub stats: JitStats,
}

type Enter = unsafe extern "C" fn(*mut Sh4, *mut u8, u64, u64) -> u64;

impl Jit {
    pub fn new() -> Option<Box<Jit>> {
        let mem = ExecMem::new(CODE_SIZE)?;
        let mut j = Box::new(Jit {
            mem,
            top: 0,
            enter: 0,
            epilogue: 0,
            epilogue_time: 0,
            ind: 0,
            table: (0..2 << BUCKET_BITS).map(|_| EMPTY).collect(),
            info: (0..2 << BUCKET_BITS).map(|_| Info::default()).collect(),
            turn: (0..1 << BUCKET_BITS).map(|_| 0).collect(),
            ops: Vec::new(),
            helpers: None,
            asm: Asm::new(),
            stats: JitStats::default(),
        });
        j.write_stubs();
        Some(j)
    }

    fn write_stubs(&mut self) {
        let mut a = Asm::new();
        // enter(cpu, bus, stop, code) -> exit code
        for r in SAVED {
            a.push(r);
        }
        a.alu_ri(Alu::Sub, true, R::Rsp, FRAME);
        a.mov_rr(true, R::Rbx, ARGS[0]);
        a.mov_rr(true, R::R12, ARGS[1]);
        a.mov_rr(true, R::R15, ARGS[2]);
        a.mov_rr(true, R::Rax, ARGS[3]);
        a.mov_rm(true, R::R14, m(R::Rbx, CYC_OFF));
        a.mov_rm(true, R::R13, m(R::Rbx, RAM_OFF));
        a.mov_rm(true, R::Rbp, m(R::Rbx, VER_OFF));
        a.jmp_r(R::Rax);
        // Leave: the clock goes back to the core.
        let epi = a.pos();
        a.alu_rr(Alu::Xor, false, R::Rax, R::Rax);
        let common = a.label();
        a.bind(common);
        a.mov_mr(true, m(R::Rbx, CYC_OFF), R::R14);
        a.alu_ri(Alu::Add, true, R::Rsp, FRAME);
        for r in SAVED.iter().rev() {
            a.pop(*r);
        }
        a.ret();
        let epi_time = a.pos();
        a.mov_ri32(R::Rax, RUN_TIME as u32);
        a.jmp(common);
        // Register jumps: eax = the target PC, ecx = the mode's part of
        // the table index, edx = the mode. A block of that address and
        // mode in the table is entered (its guard checks the rest);
        // otherwise back to the dispatcher.
        let ind = a.pos();
        let (second, miss) = (a.label(), a.label());
        a.mov_rr(false, R::R8, R::Rax);
        a.alu_ri(Alu::And, false, R::R8, 0x1FFF_FFFF);
        // The bucket (`Jit::bucket`).
        a.mov_rr(false, R::R9, R::R8);
        a.shift_ri(Sh::Shr, false, R::R9, 1);
        a.mov_rr(false, R::R10, R::R8);
        a.shift_ri(Sh::Shr, false, R::R10, BUCKET_BITS as u8 + 1);
        a.mov_ri32(R::R11, HASH_MUL);
        a.imul_rr(false, R::R10, R::R11);
        a.alu_rr(Alu::Xor, false, R::R9, R::R10);
        a.alu_rr(Alu::Xor, false, R::R9, R::Rcx);
        a.alu_ri(Alu::And, false, R::R9, (1 << BUCKET_BITS) - 1);
        a.shift_ri(Sh::Shl, false, R::R9, 5);
        a.mov_ri(R::R10, self.table.as_ptr() as u64);
        a.alu_rr(Alu::Add, true, R::R9, R::R10);
        a.alu_rm(Alu::Cmp, false, R::R8, m(R::R9, 0));
        a.jcc(Cc::Ne, second);
        a.alu_rm(Alu::Cmp, false, R::Rdx, m(R::R9, 4));
        a.jcc(Cc::Ne, second);
        a.mov_rm(true, R::Rcx, m(R::R9, 8));
        a.jmp_r(R::Rcx);
        a.bind(second);
        a.alu_rm(Alu::Cmp, false, R::R8, m(R::R9, 16));
        a.jcc(Cc::Ne, miss);
        a.alu_rm(Alu::Cmp, false, R::Rdx, m(R::R9, 20));
        a.jcc(Cc::Ne, miss);
        a.mov_rm(true, R::Rcx, m(R::R9, 24));
        a.jmp_r(R::Rcx);
        a.bind(miss);
        a.mov_mr(false, m(R::Rbx, PC_OFF), R::Rax);
        a.mov_mi(false, m(R::Rbx, LAST_OFF), 0);
        a.alu_rr(Alu::Xor, false, R::Rax, R::Rax);
        a.jmp(common);
        a.finish();
        self.mem.write(0, &a.buf);
        self.enter = self.mem.base();
        self.epilogue = self.mem.base() + epi as u64;
        self.epilogue_time = self.mem.base() + epi_time as u64;
        self.ind = self.mem.base() + ind as u64;
        self.top = a.buf.len().next_multiple_of(16);
        for e in self.table.iter_mut() {
            *e = EMPTY;
        }
        self.ops.clear();
    }

    /// Drop all code.
    pub fn flush(&mut self) {
        self.stats.flushes += 1;
        self.write_stubs();
    }

    /// The bucket of a block (its slots are 2 * bucket and the next).
    #[inline(always)]
    fn bucket(phys: u32, mode: u32) -> usize {
        let high = (phys >> (BUCKET_BITS + 1)).wrapping_mul(HASH_MUL);
        (((phys >> 1) ^ high ^ mode_hash(mode)) & ((1 << BUCKET_BITS) - 1)) as usize
    }

    /// The slot holding the block (`phys`, `mode`), if any.
    #[inline(always)]
    fn find(&self, phys: u32, mode: u32) -> Option<usize> {
        let i = 2 * Self::bucket(phys, mode);
        (i..i + 2).find(|&k| {
            let e = &self.table[k];
            e.code != 0 && e.phys == phys && e.mode == mode
        })
    }

    /// The compiled block at `phys`, still valid, or None.
    #[inline(always)]
    pub(crate) fn lookup<B: Bus>(&mut self, b: &mut B, phys: u32, mode: u32) -> Option<u64> {
        let i = self.find(phys, mode)?;
        let e = self.table[i];
        let inf = self.info[i];
        let (v0, v1) = (b.code_version(phys)?, b.code_version(inf.end)?);
        if v0 != inf.v0 || v1 != inf.v1 {
            // Something in these pages was written: keep the code if
            // its own bytes are unchanged (its guard gets the new
            // counters).
            let ops = &self.ops[inf.ops_at as usize..(inf.ops_at + inf.ops_n) as usize];
            let same = ops
                .iter()
                .enumerate()
                .all(|(k, &op)| b.fetch16(phys.wrapping_add(2 * k as u32)) == op);
            if !same {
                self.stats.changed += 1;
                return None;
            }
            self.info[i].v0 = v0;
            self.info[i].v1 = v1;
            let off = (e.code - self.mem.base()) as usize;
            self.mem.write(off + GUARD_IMM0, &v0.to_le_bytes());
            if (phys ^ inf.end) >> crate::JIT_PAGE_SHIFT != 0 {
                self.mem.write(off + GUARD_IMM1, &v1.to_le_bytes());
            }
            self.stats.revalidated += 1;
        }
        Some(e.code)
    }

    /// Make the jump at `site` (the address of its rel32, as a link stub
    /// reported it) go straight to `code`.
    pub(crate) fn link(&mut self, site: u64, code: u64) {
        let base = self.mem.base();
        if site < base || site + 4 > base + self.top as u64 {
            return;
        }
        let rel = code as i64 - (site as i64 + 4);
        self.mem
            .write((site - base) as usize, &(rel as i32).to_le_bytes());
        self.stats.links += 1;
    }

    /// Run generated code; returns its exit code.
    ///
    /// # Safety
    /// `bus` must be the `B` whose helpers the code was compiled with,
    /// and the core's `jit_ram` / `jit_ver` must point at its memory.
    pub(crate) unsafe fn run(&mut self, cpu: *mut Sh4, bus: *mut u8, stop: u64, code: u64) -> u64 {
        self.stats.runs += 1;
        // SAFETY: `enter` is the stub from `write_stubs`.
        let f: Enter = unsafe { std::mem::transmute(self.enter) };
        unsafe { f(cpu, bus, stop, code) }
    }

    /// Compile the block at `pc` (physical `phys`); None when code there
    /// can't be compiled (outside the board's main memory).
    pub(crate) fn compile<B: Bus>(
        &mut self,
        b: &mut B,
        ram: &JitRam,
        pc: u32,
        phys: u32,
        mode: u32,
    ) -> Option<u64> {
        let h = Helpers {
            fallback: fallback::<B> as *const () as u64,
            pure: pure::<B> as *const () as u64,
            pref: pref::<B> as *const () as u64,
            rd8: rd8::<B> as *const () as u64,
            rd16: rd16::<B> as *const () as u64,
            rd32: rd32::<B> as *const () as u64,
            rd64: rd64::<B> as *const () as u64,
            wr8: wr8::<B> as *const () as u64,
            wr16: wr16::<B> as *const () as u64,
            wr32: wr32::<B> as *const () as u64,
            wr64: wr64::<B> as *const () as u64,
            area_mask: ram.area_mask,
            area_val: ram.area_val,
            off_mask: ram.off_mask,
        };
        if phys & ram.area_mask != ram.area_val {
            return None;
        }
        if self.helpers != Some(h) {
            if self.helpers.is_some() {
                self.flush();
            }
            self.helpers = Some(h);
        }
        if self.top + BLOCK_ROOM > self.mem.size() || self.ops.len() > 1 << 24 {
            self.flush();
        }
        // Fetch the run: up to the first branch, inside main memory.
        let in_ram = |p: u32| p & ram.area_mask == ram.area_val;
        let v0 = b.code_version(phys)?;
        let mut ops = Vec::with_capacity(MAX_INSTS);
        let mut p = phys;
        loop {
            let op = b.fetch16(p);
            ops.push(op);
            p = p.wrapping_add(2);
            if ends_block(op) {
                // A delayed branch takes its slot along.
                if is_delayed_jump(op) && in_ram(p) && b.code_version(p).is_some() {
                    ops.push(b.fetch16(p));
                }
                break;
            }
            if changes_mode(op)
                || ops.len() >= MAX_INSTS
                || !in_ram(p)
                || b.code_version(p).is_none()
            {
                break;
            }
        }
        let end = phys + 2 * (ops.len() as u32 - 1);
        let v1 = b.code_version(end)?;
        let mut a = std::mem::replace(&mut self.asm, Asm::new());
        a.buf.clear();
        let start = self.mem.base() + self.top as u64;
        let off0 = phys & ram.off_mask;
        let mut c = Compiler {
            a: &mut a,
            h,
            start,
            epilogue: self.epilogue,
            epilogue_time: self.epilogue_time,
            ind: self.ind,
            native: 0,
            fallback: 0,
            mode,
            pending: 0,
            stubs: Vec::new(),
            slot: None,
            hit_lo: off0,
            hit_len: 2 * ops.len() as u32,
            look: {
                // The interpreter reads the same halfwords by physical
                // address at run time.
                let n = ops.len() as u32 + LOOK_AHEAD;
                (0..n).map(|k| b.peek16(phys.wrapping_add(2 * k))).collect()
            },
            block_pc: pc,
        };
        c.block(pc, &ops, (off0, v0), (end & ram.off_mask, v1));
        self.stats.native += c.native;
        self.stats.fallback += c.fallback;
        let ext = a.finish();
        for (at, target) in ext {
            let rel = target as i64 - (start as i64 + at as i64 + 4);
            a.buf[at..at + 4].copy_from_slice(&(rel as i32).to_le_bytes());
        }
        debug_assert!(a.buf.len() < BLOCK_ROOM);
        self.mem.write(self.top, &a.buf);
        self.top = (self.top + a.buf.len()).next_multiple_of(16);
        self.stats.bytes += a.buf.len() as u64;
        self.stats.blocks += 1;
        self.asm = a;
        let i = match self.find(phys, mode) {
            Some(i) => {
                // The block this one replaces (its code changed) may
                // still be jumped to: send those jumps on.
                let old = self.table[i];
                let at = (old.code - self.mem.base()) as usize;
                let rel = start as i64 - (old.code as i64 + 5);
                let mut j = [0xE9u8, 0, 0, 0, 0];
                j[1..].copy_from_slice(&(rel as i32).to_le_bytes());
                self.mem.write(at, &j);
                i
            }
            None => {
                // A free way of the bucket, else the ways take turns
                // (the evicted block stays valid for the jumps chained
                // to it; only register jumps lose it).
                let b = Self::bucket(phys, mode);
                match (2 * b..2 * b + 2).find(|&k| self.table[k].code == 0) {
                    Some(k) => k,
                    None => {
                        self.stats.conflicts += 1;
                        let k = 2 * b + self.turn[b] as usize;
                        self.turn[b] ^= 1;
                        k
                    }
                }
            }
        };
        let ops_at = self.ops.len() as u32;
        self.ops.extend_from_slice(&ops);
        self.table[i] = Slot {
            phys,
            mode,
            code: start,
        };
        self.info[i] = Info {
            end,
            v0,
            v1,
            ops_at,
            ops_n: ops.len() as u32,
        };
        Some(start)
    }
}

/// Where the guard's two immediates sit from the block's start (the
/// second only when the block spans two pages).
const GUARD_IMM0: usize = 6;
const GUARD_IMM1: usize = 22;

/// Unconditional delayed jumps: BRA, BSR, BRAF, BSRF, JMP, JSR, RTS.
pub(crate) fn is_delayed_jump(op: u16) -> bool {
    match op >> 12 {
        0xA | 0xB => true,
        0x0 => matches!(op & 0xFF, 0x03 | 0x23) || op == 0x000B,
        0x4 => matches!(op & 0xFF, 0x0B | 0x2B),
        _ => false,
    }
}

/// Where a block's run of instructions stops for good: unconditional
/// jumps, RTE, TRAPA, SLEEP (conditional branches only leave when
/// taken).
pub(crate) fn ends_block(op: u16) -> bool {
    is_branch(op) && !matches!(op >> 8, 0x89 | 0x8B | 0x8D | 0x8F)
}

/// Branches (and everything that ends a run of instructions at once):
/// BT / BF (and /S), BRA, BSR, BRAF, BSRF, JMP, JSR, RTS, RTE, TRAPA,
/// SLEEP.
pub(crate) fn is_branch(op: u16) -> bool {
    match op >> 12 {
        0x8 => matches!((op >> 8) & 0xF, 0x9 | 0xB | 0xD | 0xF),
        0xA | 0xB => true,
        0x0 => matches!(op & 0xFF, 0x03 | 0x23) || matches!(op, 0x000B | 0x002B | 0x001B),
        0x4 => matches!(op & 0xFF, 0x0B | 0x2B),
        0xC => (op >> 8) & 0xF == 0x3,
        _ => false,
    }
}

/// Instructions after which a block ends because SR or FPSCR may have
/// changed (inline FPU code is compiled for one mode): LDC / LDC.L SR,
/// LDS / LDS.L FPSCR, FRCHG, FSCHG.
pub(crate) fn changes_mode(op: u16) -> bool {
    match op >> 12 {
        0x4 => matches!(op & 0xFF, 0x0E | 0x07 | 0x6A | 0x66),
        0xF => matches!(op & 0xFFFF, 0xFBFD | 0xF3FD),
        _ => false,
    }
}

/// Instructions the interpreter runs without touching memory, SR's
/// mode bits, the PC or anything the board sees: the cheap helper
/// (`pure`) is enough.
fn is_pure(op: u16) -> bool {
    match op >> 12 {
        0x0 => matches!(op & 0xF, 0x7) || matches!(op & 0xFF, 0x19 | 0x5A),
        0x2 => matches!(op & 0xF, 0x7 | 0xC | 0xD | 0xE | 0xF),
        0x3 => matches!(op & 0xF, 0x4 | 0x5 | 0xA | 0xB | 0xD | 0xE | 0xF),
        0x4 => matches!(op & 0xF, 0xC | 0xD) || matches!(op & 0xFF, 0x24 | 0x25 | 0x5A),
        0x6 => matches!(op & 0xF, 0x8 | 0xA),
        // FPU register-only instructions (not the memory moves 6-B).
        0xF => matches!(op & 0xF, 0x0..=0x5 | 0xC | 0xE) || (op & 0xF == 0xD && !changes_mode(op)),
        _ => false,
    }
}

/// What finishes a load or store once the access went through: a
/// register stepped (post-increment, pre-decrement) and, for loads,
/// where the value (eax / rax) goes.
#[derive(Clone, Copy)]
struct Done {
    step: Option<(usize, i32)>,
    /// Offset in the core (loads).
    dst: Option<i32>,
}

/// Code placed after the block's straight path.
enum Stub {
    /// The guard failed: back to the dispatcher at the block's start.
    Stale { l: Label, pc: u32 },
    /// A segment would run past the stop time.
    Timeout { l: Label, at: u32 },
    /// A jump not yet patched: tells the dispatcher where it is.
    Link {
        l: Label,
        site: usize,
        target: u32,
        mode: u32,
    },
    /// A short backward branch the idle-loop test has to look at
    /// (target None = in eax).
    Spin {
        l: Label,
        target: Option<u32>,
        last: u32,
    },
    /// The slow path of a load / store.
    Mem(MemStub),
    /// A delayed branch left through the dispatcher (its slot's access
    /// asked for a stop; target None = in [rsp + 32]).
    SlotTail {
        l: Label,
        pending: i32,
        target: Option<u32>,
        last: u32,
    },
}

struct MemStub {
    slow: Label,
    /// Stores: entered when the fast path hit the block's own code.
    stop: Label,
    back: Label,
    load: bool,
    size: u8,
    done: Done,
    /// Clocks held back when the access starts.
    pending: i32,
    at: u32,
    /// Inside a delay slot: where the branch finishes when it must
    /// leave.
    slot: Option<Label>,
}

/// Halfwords read after a block for the divide look ahead (more than the
/// longest divide latency).
const LOOK_AHEAD: u32 = 24;

struct Compiler<'a> {
    a: &'a mut Asm,
    h: Helpers,
    /// Where the block will run.
    start: u64,
    epilogue: u64,
    epilogue_time: u64,
    ind: u64,
    native: u64,
    fallback: u64,
    mode: u32,
    /// Clocks of the instructions emitted since r14 was last exact.
    pending: i32,
    stubs: Vec<Stub>,
    /// Compiling a delay slot: the branch's tail for leaving, made when
    /// first needed.
    slot: Option<SlotCtx>,
    /// The block's own code in main memory (offset, bytes).
    hit_lo: u32,
    hit_len: u32,
    /// The block's instructions and the halfwords after it (divide
    /// look ahead, `fpu::divide_clocks`), from `block_pc`.
    look: Vec<u16>,
    block_pc: u32,
}

struct SlotCtx {
    tail: Option<Label>,
}

/// How a branch instruction was handled.
enum Br {
    /// Inline; the block ends here.
    Ended,
    /// Inline, conditional: the block goes on when it is not taken.
    Cond,
    /// Not inline.
    No,
}

impl Compiler<'_> {
    fn block(&mut self, pc: u32, ops: &[u16], (off0, v0): (u32, u32), (off1, v1): (u32, u32)) {
        // Guard: the pages' write counters as compiled for (fixed
        // forms: `lookup` rewrites the immediates).
        let stale = self.a.label();
        let p0 = off0 >> crate::JIT_PAGE_SHIFT;
        let p1 = off1 >> crate::JIT_PAGE_SHIFT;
        self.a.cmp_m32_imm32_fixed(R::Rbp, (p0 * 4) as i32, v0);
        self.a.jcc(Cc::Ne, stale);
        if p1 != p0 {
            self.a.cmp_m32_imm32_fixed(R::Rbp, (p1 * 4) as i32, v1);
            self.a.jcc(Cc::Ne, stale);
        }
        self.stubs.push(Stub::Stale { l: stale, pc });
        let mut seg = self.seg_begin(pc);
        let mut prev_before = 0;
        let mut i = 0;
        // The mode the code after the block runs in (None = only known
        // at run time).
        let mut next_mode = Some(self.mode);
        while i < ops.len() {
            let op = ops[i];
            let at = pc.wrapping_add(2 * i as u32);
            if self.pending > SEG_MAX {
                self.a.patch32(seg, prev_before as u32);
                self.sync();
                seg = self.seg_begin(at);
            }
            let before = self.pending;
            prev_before = before;
            let slot = ops.get(i + 1).copied();
            if is_branch(op) {
                match self.branch(op, at, slot) {
                    Br::Ended => {
                        self.native += 1;
                        self.a.patch32(seg, before as u32);
                        self.stubs_out();
                        return;
                    }
                    Br::Cond => {
                        self.native += 1;
                        i += 1;
                        continue;
                    }
                    Br::No => {}
                }
                self.fallback += 1;
                self.a.patch32(seg, before as u32);
                self.call_fallback(op, at);
                if ends_block(op) {
                    // Left through the helper (the PC moved); a block
                    // only ends that way.
                    self.exit_now(at.wrapping_add(2), at, 0);
                    self.stubs_out();
                    return;
                }
                i += 1;
                seg = if i < ops.len() {
                    self.seg_begin(at.wrapping_add(2))
                } else {
                    usize::MAX
                };
                continue;
            }
            if op == 0xF3FD && self.mode & SR_FD == 0 {
                // FSCHG: the block ends; what follows runs in the other
                // size mode.
                self.a
                    .alu_mi(Alu::Xor, false, m(R::Rbx, FPSCR_OFF), FPSCR_SZ as i32);
                self.pending += 1;
                self.native += 1;
                next_mode = Some(self.mode ^ FPSCR_SZ);
                i += 1;
                continue;
            }
            if self.native(op, at) {
                self.native += 1;
                i += 1;
                continue;
            }
            self.fallback += 1;
            self.a.patch32(seg, before as u32);
            self.call_fallback(op, at);
            if changes_mode(op) {
                next_mode = None;
            }
            i += 1;
            seg = if i < ops.len() {
                self.seg_begin(at.wrapping_add(2))
            } else {
                usize::MAX
            };
        }
        // Ran off the end (no branch, or one not taken): continue after
        // the last instruction.
        if seg != usize::MAX {
            self.a.patch32(seg, prev_before as u32);
        }
        let last = pc.wrapping_add(2 * (ops.len() as u32 - 1));
        match next_mode {
            Some(md) => self.exit_link(last.wrapping_add(2), last, 0, md),
            None => self.exit_now(last.wrapping_add(2), last, 0),
        }
        self.stubs_out();
    }

    /// Start a segment at `at` (r14 exact): leave when the stop time
    /// would be reached before its last instruction starts. Returns the
    /// position of the clocks-before-the-last-instruction value to fill
    /// in.
    fn seg_begin(&mut self, at: u32) -> usize {
        debug_assert_eq!(self.pending, 0);
        let l = self.a.label();
        let pos = self.a.lea_rax_r14_disp32();
        self.a.alu_rr(Alu::Cmp, true, R::Rax, R::R15);
        self.a.jcc(Cc::Ae, l);
        self.stubs.push(Stub::Timeout { l, at });
        pos
    }

    /// r14 += the clocks held back (now exact).
    fn sync(&mut self) {
        self.add_pending(0);
        self.pending = 0;
    }

    /// Emit r14 += the clocks held back + `extra` (the compiler's count
    /// stays: for paths that leave).
    fn add_pending(&mut self, extra: i32) {
        let n = self.pending + extra;
        if n != 0 {
            self.a.lea(true, R::R14, m(R::R14, n));
        }
    }

    /// Leave for the dispatcher with PC = `next`, the last instruction
    /// run = `last`.
    fn exit_now(&mut self, next: u32, last: u32, extra: i32) {
        self.add_pending(extra);
        self.a.mov_mi(false, m(R::Rbx, PC_OFF), next as i32);
        self.a.mov_mi(false, m(R::Rbx, LAST_OFF), last as i32);
        self.a.jmp_abs(self.epilogue);
    }

    /// Leave with the PC as a helper left it (r14 exact).
    fn exit_keep_pc(&mut self, last: u32) {
        self.a.mov_mi(false, m(R::Rbx, LAST_OFF), last as i32);
        self.a.jmp_abs(self.epilogue);
    }

    /// Go on at the fixed address `target` (in `mode`), after the
    /// instruction at `last`: straight into its block once the jump was
    /// patched. A short backward branch first does what the
    /// interpreter's idle-loop test does in the common case (another
    /// loop head or stores since the last pass: no idle loop) and
    /// leaves the rest to the dispatcher.
    fn exit_link(&mut self, target: u32, last: u32, extra: i32, mode: u32) {
        self.add_pending(extra);
        if target < last && last - target <= SPIN_SPAN {
            let slow = self.a.label();
            self.a
                .alu_mi(Alu::Cmp, false, m(R::Rbx, SPIN_PC_OFF), target as i32);
            self.a.jcc(Cc::Ne, slow);
            self.a.mov_rm(true, R::Rax, m(R::Rbx, WRITES_OFF));
            self.a
                .alu_rm(Alu::Cmp, true, R::Rax, m(R::Rbx, SPIN_WRITES_OFF));
            self.a.jcc(Cc::E, slow);
            self.a.mov_mr(true, m(R::Rbx, SPIN_WRITES_OFF), R::Rax);
            self.a.mov_mi(false, m(R::Rbx, SPIN_COUNT_OFF), 0);
            self.a.mov_mi8(m(R::Rbx, SPIN_VALID_OFF), 0);
            self.stubs.push(Stub::Spin {
                l: slow,
                target: Some(target),
                last,
            });
        }
        let l = self.a.label();
        self.a.jmp(l);
        let site = self.a.pos() - 4;
        self.stubs.push(Stub::Link {
            l,
            site,
            target,
            mode,
        });
    }

    /// Go on at the address in eax (in `mode`), after the instruction at
    /// `last`.
    fn exit_indirect(&mut self, last: u32, extra: i32, mode: u32) {
        self.add_pending(extra);
        let slow = self.a.label();
        self.a.mov_ri32(R::Rcx, last);
        self.a.alu_rr(Alu::Sub, false, R::Rcx, R::Rax);
        self.a.alu_ri(Alu::Sub, false, R::Rcx, 1);
        self.a.alu_ri(Alu::Cmp, false, R::Rcx, SPIN_SPAN as i32);
        self.a.jcc(Cc::B, slow);
        self.stubs.push(Stub::Spin {
            l: slow,
            target: None,
            last,
        });
        self.a.mov_ri32(R::Rcx, mode_hash(mode));
        self.a.mov_ri32(R::Rdx, mode);
        self.a.jmp_abs(self.ind);
    }

    /// The code after the straight path.
    fn stubs_out(&mut self) {
        let stubs = std::mem::take(&mut self.stubs);
        for s in stubs {
            match s {
                Stub::Stale { l, pc } => {
                    self.a.bind(l);
                    self.a.mov_mi(false, m(R::Rbx, PC_OFF), pc as i32);
                    self.a
                        .mov_mi(false, m(R::Rbx, LAST_OFF), pc.wrapping_sub(2) as i32);
                    self.a.jmp_abs(self.epilogue);
                }
                Stub::Timeout { l, at } => {
                    self.a.bind(l);
                    self.a.mov_mi(false, m(R::Rbx, PC_OFF), at as i32);
                    self.a
                        .mov_mi(false, m(R::Rbx, LAST_OFF), at.wrapping_sub(2) as i32);
                    self.a.jmp_abs(self.epilogue_time);
                }
                Stub::Link {
                    l,
                    site,
                    target,
                    mode,
                } => {
                    self.a.bind(l);
                    self.a.mov_ri(R::Rax, self.start + site as u64);
                    self.a.mov_mr(true, m(R::Rbx, LINK_OFF), R::Rax);
                    self.a.mov_mi(false, m(R::Rbx, LINK_MODE_OFF), mode as i32);
                    self.a.mov_mi(false, m(R::Rbx, PC_OFF), target as i32);
                    // (The idle-loop test was done before the jump.)
                    self.a.mov_mi(false, m(R::Rbx, LAST_OFF), 0);
                    self.a.jmp_abs(self.epilogue);
                }
                Stub::Spin { l, target, last } => {
                    self.a.bind(l);
                    match target {
                        Some(t) => self.a.mov_mi(false, m(R::Rbx, PC_OFF), t as i32),
                        None => self.a.mov_mr(false, m(R::Rbx, PC_OFF), R::Rax),
                    }
                    self.a.mov_mi(false, m(R::Rbx, LAST_OFF), last as i32);
                    self.a.jmp_abs(self.epilogue);
                }
                Stub::SlotTail {
                    l,
                    pending,
                    target,
                    last,
                } => {
                    self.a.bind(l);
                    if pending != 0 {
                        self.a.lea(true, R::R14, m(R::R14, pending));
                    }
                    match target {
                        Some(t) => self.a.mov_mi(false, m(R::Rbx, PC_OFF), t as i32),
                        None => {
                            self.a.mov_rm(false, R::Rax, m(R::Rsp, 32));
                            self.a.mov_mr(false, m(R::Rbx, PC_OFF), R::Rax);
                        }
                    }
                    self.a.mov_mi(false, m(R::Rbx, LAST_OFF), last as i32);
                    self.a.jmp_abs(self.epilogue);
                }
                Stub::Mem(s) => self.mem_stub(s),
            }
        }
    }

    /// The slow path of an access: the interpreter's access function
    /// with the exact clock, then what its flags ask for.
    fn mem_stub(&mut self, s: MemStub) {
        // The straight path is main memory, whose accesses cost no extra
        // clock (`Sh4::bus_clocks`); what the helper charges for other
        // areas comes back in its clock, so nothing is taken off here.
        self.a.bind(s.slow);
        if !s.load && s.size >= 4 {
            // The store queues (E0000000-E3FFFFFF, aligned): two rows
            // of eight words in the core, picked by address bits 5-2.
            // No external access, no extra clock.
            let other = self.a.label();
            self.a.mov_rr(false, R::Rcx, R::Rax);
            self.a.shift_ri(Sh::Shr, false, R::Rcx, 26);
            self.a.alu_ri(Alu::Cmp, false, R::Rcx, 0x38);
            self.a.jcc(Cc::Ne, other);
            self.a.test_ri(false, R::Rax, s.size as u32 - 1);
            self.a.jcc(Cc::Ne, other);
            self.a
                .alu_ri(Alu::And, false, R::Rax, 0x40 - s.size as i32);
            self.a.mov_mr(s.size == 8, x64::mi(R::Rbx, R::Rax, SQ_OFF), R::Rdx);
            self.a.alu_mi(Alu::Add, true, m(R::Rbx, WRITES_OFF), 1);
            self.a.jmp(s.back);
            self.a.bind(other);
        }
        self.a.lea(true, R::Rcx, m(R::R14, s.pending));
        self.a.mov_mr(true, m(R::Rbx, CYC_OFF), R::Rcx);
        let helper = match (s.load, s.size) {
            (true, 1) => self.h.rd8,
            (true, 2) => self.h.rd16,
            (true, 4) => self.h.rd32,
            (true, _) => self.h.rd64,
            (false, 1) => self.h.wr8,
            (false, 2) => self.h.wr16,
            (false, 4) => self.h.wr32,
            (false, _) => self.h.wr64,
        };
        if !s.load {
            if s.size == 8 {
                self.a.mov_mr(true, m(R::Rbx, TMP_OFF), R::Rdx);
            } else {
                self.a.mov_rr(false, ARGS[3], R::Rdx);
            }
        }
        self.a.mov_rr(false, ARGS[2], R::Rax);
        self.a.mov_rr(true, ARGS[0], R::Rbx);
        self.a.mov_rr(true, ARGS[1], R::R12);
        self.a.mov_ri(R::Rax, helper);
        self.a.call_r(R::Rax);
        // The block's segments count main-memory accesses (free); an
        // access the helper charged a bus clock for (another area) makes
        // the segment longer than its stop check assumed. Near the stop
        // time the block then leaves after this instruction (r10 = 1) and
        // the dispatcher goes on exactly.
        self.a.mov_rm(true, R::R8, m(R::Rbx, CYC_OFF));
        self.a.alu_rr(Alu::Xor, false, R::R10, R::R10);
        let checked = self.a.label();
        self.a.lea(true, R::R9, m(R::R14, s.pending));
        self.a.alu_rr(Alu::Cmp, true, R::R8, R::R9);
        self.a.jcc(Cc::E, checked);
        self.a.lea(true, R::R9, m(R::R8, SEG_MAX + 64));
        self.a.alu_rr(Alu::Cmp, true, R::R9, R::R15);
        self.a.jcc(Cc::B, checked);
        self.a.mov_ri32(R::R10, 1);
        self.a.bind(checked);
        self.a.mov_rr(true, R::R14, R::R8);
        self.a.lea(true, R::R14, m(R::R14, -s.pending));
        // ecx = the flags, eax / rax = the value.
        if s.load && s.size != 8 {
            self.a.mov_rr(true, R::Rcx, R::Rax);
            self.a.shift_ri(Sh::Shr, true, R::Rcx, 32);
        } else {
            self.a.mov_rr(false, R::Rcx, R::Rax);
            if s.load {
                self.a.mov_rm(true, R::Rax, m(R::Rbx, TMP_OFF));
            }
        }
        let extend = |c: &mut Self| {
            if s.load {
                match s.size {
                    1 => c.a.movsx8_rr32(R::Rax, R::Rax),
                    2 => c.a.movsx16_rr32(R::Rax, R::Rax),
                    _ => {}
                }
            }
        };
        let special = self.a.label();
        self.a.test_rr(false, R::Rcx, R::Rcx);
        self.a.jcc(Cc::Ne, special);
        extend(self);
        self.a.test_rr(false, R::R10, R::R10);
        self.a.jcc(Cc::Ne, s.stop);
        self.a.jmp(s.back);
        self.a.bind(special);
        let exc = self.a.label();
        self.a.test_ri(false, R::Rcx, F_EXC as u32);
        self.a.jcc(Cc::Ne, exc);
        extend(self);
        // Done, but the run has to stop after this instruction. An
        // exception: the instruction did nothing else and cost one
        // clock, which is what the same tail leaves (in a slot: the
        // branch's two, and the PC is the target's — the slot tail's).
        self.a.bind(s.stop);
        self.complete(s.done, s.size);
        match s.slot {
            Some(tail) => {
                self.a.jmp(tail);
                self.a.bind(exc);
                self.a.lea(true, R::R14, m(R::R14, -1));
                self.a.jmp(tail);
            }
            None => {
                self.a.bind(exc);
                self.a.lea(true, R::R14, m(R::R14, s.pending + 1));
                self.a
                    .mov_mi(false, m(R::Rbx, PC_OFF), s.at.wrapping_add(2) as i32);
                self.a.mov_mi(false, m(R::Rbx, LAST_OFF), s.at as i32);
                self.a.jmp_abs(self.epilogue);
            }
        }
    }

    /// The tail label of the delay slot being compiled (None outside
    /// one).
    fn slot_tail(&mut self) -> Option<Label> {
        self.slot.as_ref()?;
        let fresh = self.a.label();
        let c = self.slot.as_mut().unwrap();
        Some(*c.tail.get_or_insert(fresh))
    }

    fn complete(&mut self, d: Done, size: u8) {
        if let Some((r, k)) = d.step {
            self.a.alu_mi(Alu::Add, false, reg(r), k);
        }
        if let Some(off) = d.dst {
            self.a.mov_mr(size == 8, m(R::Rbx, off), R::Rax);
        }
    }

    /// Main memory? ecx is used; `slow` is taken for everything else
    /// (other areas, on-chip space, unaligned addresses).
    fn check_ram(&mut self, size: u8, slow: Label) {
        self.a.mov_rr(false, R::Rcx, R::Rax);
        self.a.alu_ri(
            Alu::And,
            false,
            R::Rcx,
            (self.h.area_mask | (size as u32 - 1)) as i32,
        );
        self.a
            .alu_ri(Alu::Cmp, false, R::Rcx, self.h.area_val as i32);
        self.a.jcc(Cc::Ne, slow);
        self.a
            .alu_ri(Alu::Cmp, false, R::Rax, 0xE000_0000u32 as i32);
        self.a.jcc(Cc::Ae, slow);
    }

    /// A load of `size` bytes from the address in eax (bytes and words
    /// sign-extended), finished by `done`.
    fn load(&mut self, size: u8, done: Done, at: u32) {
        let (slow, back, stop) = (self.a.label(), self.a.label(), self.a.label());
        self.check_ram(size, slow);
        self.a
            .alu_ri(Alu::And, false, R::Rax, self.h.off_mask as i32);
        let src = x64::mi(R::R13, R::Rax, 0);
        match size {
            1 => self.a.movsx8_rm32(R::Rax, src),
            2 => self.a.movsx16_rm32(R::Rax, src),
            4 => self.a.mov_rm(false, R::Rax, src),
            _ => self.a.mov_rm(true, R::Rax, src),
        }
        self.a.bind(back);
        self.complete(done, size);
        let slot = self.slot_tail();
        self.stubs.push(Stub::Mem(MemStub {
            slow,
            stop,
            back,
            load: true,
            size,
            done,
            pending: self.pending,
            at,
            slot,
        }));
        self.pending += 1;
    }

    /// A load from the fixed address `addr` (PC-relative operands).
    fn load_const(&mut self, addr: u32, size: u8, dst: i32, at: u32) {
        let p = addr & 0x1FFF_FFFF;
        let aligned = addr & (size as u32 - 1) == 0;
        if aligned && addr < 0xE000_0000 && p & self.h.area_mask == self.h.area_val {
            let src = m(R::R13, (p & self.h.off_mask) as i32);
            match size {
                2 => self.a.movsx16_rm32(R::Rax, src),
                _ => self.a.mov_rm(false, R::Rax, src),
            }
            self.a.mov_mr(false, m(R::Rbx, dst), R::Rax);
            self.pending += 1;
            return;
        }
        self.a.mov_ri32(R::Rax, addr);
        self.load(
            size,
            Done {
                step: None,
                dst: Some(dst),
            },
            at,
        );
    }

    /// A store of `size` bytes of edx / rdx to the address in eax,
    /// finished by `done`.
    fn store(&mut self, size: u8, done: Done, at: u32) {
        let (slow, back, stop) = (self.a.label(), self.a.label(), self.a.label());
        self.check_ram(size, slow);
        self.a
            .alu_ri(Alu::And, false, R::Rax, self.h.off_mask as i32);
        let dst = x64::mi(R::R13, R::Rax, 0);
        match size {
            1 => self.a.mov8_mr(dst, R::Rdx),
            2 => self.a.mov16_mr(dst, R::Rdx),
            4 => self.a.mov_mr(false, dst, R::Rdx),
            _ => self.a.mov_mr(true, dst, R::Rdx),
        }
        // The page's write counter, the store count of the idle-loop
        // test, and the block's own code.
        self.a.mov_rr(false, R::Rcx, R::Rax);
        self.a
            .shift_ri(Sh::Shr, false, R::Rcx, crate::JIT_PAGE_SHIFT as u8);
        self.a.alu_mi(
            Alu::Add,
            false,
            x64::Mem {
                base: R::Rbp,
                index: Some((R::Rcx, 4)),
                disp: 0,
            },
            1,
        );
        self.a.alu_mi(Alu::Add, true, m(R::Rbx, WRITES_OFF), 1);
        let lo = self.hit_lo.wrapping_sub(size as u32 - 1);
        self.a.alu_ri(Alu::Sub, false, R::Rax, lo as i32);
        self.a.alu_ri(
            Alu::Cmp,
            false,
            R::Rax,
            (self.hit_len + size as u32 - 1) as i32,
        );
        self.a.jcc(Cc::B, stop);
        self.a.bind(back);
        self.complete(done, size);
        let slot = self.slot_tail();
        self.stubs.push(Stub::Mem(MemStub {
            slow,
            stop,
            back,
            load: false,
            size,
            done,
            pending: self.pending,
            at,
            slot,
        }));
        self.pending += 1;
    }

    /// A branch inline: BT / BF, and the delayed ones when their slot
    /// can be emitted inline (anything else goes to the interpreter
    /// whole). Clocks as the interpreter counts them: BT / BF 2 taken,
    /// 1 not; a delayed branch taken = its slot + 2.
    fn branch(&mut self, op: u16, at: u32, slot: Option<u16>) -> Br {
        let o = op as u32;
        let n = ((op >> 8) & 0xF) as usize;
        if op >> 12 == 0x8 {
            let k = (op >> 8) & 0xF;
            let want = k == 0x9 || k == 0xD;
            let target = at.wrapping_add(4).wrapping_add(sext8(o & 0xFF) << 1);
            let delayed = k == 0xD || k == 0xF;
            if delayed && slot.is_none() {
                return Br::No;
            }
            let mark = (self.a.mark(), self.stubs.len(), self.pending);
            // T in the low bit of SR: taken when it equals `want`.
            let not_taken = self.a.label();
            self.a.test8_mi(m(R::Rbx, SR_OFF), SR_T as u8);
            self.a.jcc(if want { Cc::E } else { Cc::Ne }, not_taken);
            let mut md = self.mode;
            if delayed {
                match self.slot_inline(slot.unwrap(), Some(target), at) {
                    Some(m2) => md = m2,
                    None => {
                        self.a.rewind(mark.0);
                        self.stubs.truncate(mark.1);
                        self.pending = mark.2;
                        return Br::No;
                    }
                }
            }
            self.exit_link(target, at, 2, md);
            self.a.bind(not_taken);
            self.pending = mark.2 + 1;
            return Br::Cond;
        }
        if !is_delayed_jump(op) || slot.is_none() {
            return Br::No;
        }
        let mark = (self.a.mark(), self.stubs.len(), self.pending);
        // Target (taken before the slot runs) into [rsp + 32] when it
        // comes from a register; PR first for the subroutine calls.
        let ret = at.wrapping_add(4);
        let target = match op >> 12 {
            0xA | 0xB => {
                let t = ret.wrapping_add(crate::sext12(o) << 1);
                if op >> 12 == 0xB {
                    self.a.mov_mi(false, m(R::Rbx, PR_OFF), ret as i32);
                }
                Some(t)
            }
            0x0 if op == 0x000B => {
                self.a.mov_rm(false, R::Rax, m(R::Rbx, PR_OFF));
                self.a.mov_mr(false, m(R::Rsp, 32), R::Rax);
                None
            }
            0x0 => {
                // BSRF / BRAF
                self.ld(R::Rax, n);
                self.a.alu_ri(Alu::Add, false, R::Rax, ret as i32);
                self.a.mov_mr(false, m(R::Rsp, 32), R::Rax);
                if op & 0xFF == 0x03 {
                    self.a.mov_mi(false, m(R::Rbx, PR_OFF), ret as i32);
                }
                None
            }
            _ => {
                // JSR / JMP
                self.ld(R::Rax, n);
                self.a.mov_mr(false, m(R::Rsp, 32), R::Rax);
                if op & 0xFF == 0x0B {
                    self.a.mov_mi(false, m(R::Rbx, PR_OFF), ret as i32);
                }
                None
            }
        };
        let Some(md) = self.slot_inline(slot.unwrap(), target, at) else {
            self.a.rewind(mark.0);
            self.stubs.truncate(mark.1);
            self.pending = mark.2;
            return Br::No;
        };
        match target {
            Some(t) => self.exit_link(t, at, 2, md),
            None => {
                self.a.mov_rm(false, R::Rax, m(R::Rsp, 32));
                self.exit_indirect(at, 2, md);
            }
        }
        Br::Ended
    }

    /// The delay slot of the branch at `branch` going to `target` (None
    /// = in [rsp + 32]); None = it can't be emitted inline (the caller
    /// takes back what was emitted), else the mode the target runs in.
    fn slot_inline(&mut self, op: u16, target: Option<u32>, branch: u32) -> Option<u32> {
        if op == 0xF3FD && self.mode & SR_FD == 0 {
            // FSCHG (the usual "rts ; fschg"): the target runs in the
            // other size mode.
            self.a
                .alu_mi(Alu::Xor, false, m(R::Rbx, FPSCR_OFF), FPSCR_SZ as i32);
            self.pending += 1;
            return Some(self.mode ^ FPSCR_SZ);
        }
        if is_branch(op) || changes_mode(op) {
            return None;
        }
        // PC-relative operands count from the branch target (as the
        // interpreter has it): only for fixed targets.
        let pc_rel = matches!(op >> 12, 0x9 | 0xD) || op >> 8 == 0xC7;
        if pc_rel && target.is_none() {
            return None;
        }
        self.slot = Some(SlotCtx { tail: None });
        let ok = self.native(op, target.unwrap_or(0));
        let ctx = self.slot.take().unwrap();
        if !ok {
            return None;
        }
        if let Some(l) = ctx.tail {
            self.stubs.push(Stub::SlotTail {
                l,
                pending: self.pending + 2,
                target,
                last: branch,
            });
        }
        Some(self.mode)
    }

    /// One instruction through the interpreter (r14 exact before and
    /// after; a new segment starts behind it).
    fn call_fallback(&mut self, op: u16, at: u32) {
        self.sync();
        self.a.mov_mr(true, m(R::Rbx, CYC_OFF), R::R14);
        self.a.mov_rr(true, ARGS[0], R::Rbx);
        self.a.mov_rr(true, ARGS[1], R::R12);
        self.a.mov_ri(ARGS[2], op as u64);
        self.a.mov_ri(ARGS[3], at as u64);
        let f = if is_pure(op) {
            self.h.pure
        } else {
            self.h.fallback
        };
        self.call(f);
        self.a.mov_rm(true, R::R14, m(R::Rbx, CYC_OFF));
        let go = self.a.label();
        self.a.test_rr(false, R::Rax, R::Rax);
        self.a.jcc(Cc::E, go);
        self.exit_keep_pc(at);
        self.a.bind(go);
    }

    /// Call a host function (far from the code buffer: through rax).
    fn call(&mut self, f: u64) {
        self.a.mov_ri(R::Rax, f);
        self.a.call_r(R::Rax);
    }

    /// T = condition `cc` of the flags just set.
    fn set_t(&mut self, cc: Cc) {
        self.a.setcc(cc, R::Rcx);
        self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF), 0xFE);
        self.a.alu8_mr(Alu::Or, m(R::Rbx, SR_OFF), R::Rcx);
    }

    /// The carry flag = T (ecx is used). Nothing that changes the flags
    /// may come before the instruction that takes it.
    fn t_to_carry(&mut self) {
        self.a.movzx8_rm(R::Rcx, m(R::Rbx, SR_OFF));
        self.a.shift_ri(Sh::Shr, false, R::Rcx, 1);
    }

    fn ld(&mut self, r: R, i: usize) {
        self.a.mov_rm(false, r, reg(i));
    }

    fn st(&mut self, i: usize, r: R) {
        self.a.mov_mr(false, reg(i), r);
    }

    fn ld_to(&self, n: usize) -> Done {
        Done {
            step: None,
            dst: Some(roff(n)),
        }
    }

    const PLAIN: Done = Done {
        step: None,
        dst: None,
    };

    /// Emit `op` inline; false = not handled here (nothing emitted).
    fn native(&mut self, op: u16, at: u32) -> bool {
        let o = op as u32;
        let n = ((op >> 8) & 0xF) as usize;
        let mr = ((op >> 4) & 0xF) as usize;
        let imm = o & 0xFF;
        let d4 = o & 0xF;
        let a = R::Rax;
        match op >> 12 {
            0x0 => match op & 0xF {
                0x2 if mr == 0 => {
                    // STC SR,Rn
                    self.a.mov_rm(false, a, m(R::Rbx, SR_OFF));
                    self.st(n, a);
                    self.pending += 2;
                }
                0x2 if mr == 1 => {
                    // STC GBR,Rn
                    self.a.mov_rm(false, a, m(R::Rbx, GBR_OFF));
                    self.st(n, a);
                    self.pending += 2;
                }
                0x3 if mr == 8 => {
                    // PREF @Rn: only a store-queue address does
                    // anything.
                    let skip = self.a.label();
                    self.ld(a, n);
                    self.a.mov_rr(false, R::Rcx, a);
                    self.a.shift_ri(Sh::Shr, false, R::Rcx, 26);
                    self.a.alu_ri(Alu::Cmp, false, R::Rcx, 0x38);
                    self.a.jcc(Cc::Ne, skip);
                    self.a.lea(true, R::Rcx, m(R::R14, self.pending));
                    self.a.mov_mr(true, m(R::Rbx, CYC_OFF), R::Rcx);
                    self.a.mov_rr(false, ARGS[2], a);
                    self.a.mov_rr(true, ARGS[0], R::Rbx);
                    self.a.mov_rr(true, ARGS[1], R::R12);
                    self.call(self.h.pref);
                    self.a.test_rr(false, R::Rax, R::Rax);
                    match self.slot_tail() {
                        // (In a delay slot: the branch finishes through
                        // the dispatcher.)
                        Some(tail) => self.a.jcc(Cc::Ne, tail),
                        None => {
                            self.a.jcc(Cc::E, skip);
                            self.exit_now(at.wrapping_add(2), at, 1);
                        }
                    }
                    self.a.bind(skip);
                    self.pending += 1;
                }
                0x3 if mr == 0xC => {
                    // MOVCA.L R0,@Rn
                    self.ld(a, n);
                    self.ld(R::Rdx, 0);
                    self.store(4, Self::PLAIN, at);
                }
                0x4..=0x6 => {
                    // MOV.x Rm,@(R0,Rn)
                    self.ld(a, n);
                    self.a.alu_rm(Alu::Add, false, a, reg(0));
                    self.ld(R::Rdx, mr);
                    self.store(1 << ((op & 0xF) - 4), Self::PLAIN, at);
                }
                0xC..=0xE => {
                    // MOV.x @(R0,Rm),Rn
                    self.ld(a, mr);
                    self.a.alu_rm(Alu::Add, false, a, reg(0));
                    let d = self.ld_to(n);
                    self.load(1 << ((op & 0xF) - 0xC), d, at);
                }
                0x9 if op == 0x0009 => self.pending += 1,
                0x9 if op == 0x0019 => {
                    // DIV0U: M = Q = T = 0 (Q and M are bits 0 and 1 of
                    // SR's second byte).
                    self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF), 0xFE);
                    self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF + 1), 0xFC);
                    self.pending += 1;
                }
                0x8 if op == 0x0008 || op == 0x0018 => {
                    if op == 0x0008 {
                        self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF), 0xFE);
                    } else {
                        self.a.alu8_mi(Alu::Or, m(R::Rbx, SR_OFF), 1);
                    }
                    self.pending += 1;
                }
                0x9 if op & 0xFF == 0x29 => {
                    // MOVT
                    self.a.movzx8_rm(a, m(R::Rbx, SR_OFF));
                    self.a.alu_ri(Alu::And, false, a, 1);
                    self.st(n, a);
                    self.pending += 1;
                }
                0xA if mr <= 2 => {
                    // STS MACH / MACL / PR
                    let f = [MACH_OFF, MACL_OFF, PR_OFF][mr];
                    self.a.mov_rm(false, a, m(R::Rbx, f));
                    self.st(n, a);
                    self.pending += 1;
                }
                0xA if (mr == 5 || mr == 6) && self.mode & SR_FD == 0 => {
                    // STS FPUL / FPSCR
                    let f = if mr == 5 { FPUL_OFF } else { FPSCR_OFF };
                    self.a.mov_rm(false, a, m(R::Rbx, f));
                    self.st(n, a);
                    self.pending += 1;
                }
                0x7 => {
                    // MUL.L
                    self.ld(a, n);
                    self.ld(R::Rcx, mr);
                    self.a.imul_rr(false, a, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), a);
                    self.pending += 2;
                }
                _ => return false,
            },
            0x1 => {
                // MOV.L Rm,@(disp,Rn)
                self.ld(a, n);
                if d4 != 0 {
                    self.a.alu_ri(Alu::Add, false, a, (d4 * 4) as i32);
                }
                self.ld(R::Rdx, mr);
                self.store(4, Self::PLAIN, at);
            }
            0x2 => match op & 0xF {
                0x0..=0x2 => {
                    self.ld(a, n);
                    self.ld(R::Rdx, mr);
                    self.store(1 << (op & 0xF), Self::PLAIN, at);
                }
                0x4..=0x6 => {
                    // MOV.x Rm,@-Rn: the register changes only after the
                    // store went through.
                    let sz = 1i32 << ((op & 0xF) - 4);
                    self.ld(a, n);
                    self.a.alu_ri(Alu::Sub, false, a, sz);
                    self.ld(R::Rdx, mr);
                    self.store(
                        sz as u8,
                        Done {
                            step: Some((n, -sz)),
                            dst: None,
                        },
                        at,
                    );
                }
                0x8 => {
                    self.ld(a, n);
                    self.a.alu_rm(Alu::And, false, a, reg(mr));
                    self.set_t(Cc::E);
                    self.pending += 1;
                }
                0x9..=0xB => {
                    let op_ = [Alu::And, Alu::Xor, Alu::Or][(op & 0xF) as usize - 9];
                    self.ld(a, mr);
                    self.a.alu_mr(op_, false, reg(n), a);
                    self.pending += 1;
                }
                0x7 => {
                    // DIV0S: Q = sign of Rn, M = sign of Rm, T = Q ^ M.
                    self.ld(a, n);
                    self.ld(R::Rdx, mr);
                    self.a.shift_ri(Sh::Shr, false, a, 31);
                    self.a.shift_ri(Sh::Shr, false, R::Rdx, 31);
                    self.a.movzx8_rm(R::Rcx, m(R::Rbx, SR_OFF + 1));
                    self.a.alu_ri(Alu::And, false, R::Rcx, 0xFC);
                    self.a.alu_rr(Alu::Or, false, R::Rcx, a);
                    self.a.lea(false, R::R8, x64::mi(R::Rdx, R::Rdx, 0));
                    self.a.alu_rr(Alu::Or, false, R::Rcx, R::R8);
                    self.a.mov8_mr(m(R::Rbx, SR_OFF + 1), R::Rcx);
                    self.a.alu_rr(Alu::Xor, false, a, R::Rdx);
                    self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF), 0xFE);
                    self.a.alu8_mr(Alu::Or, m(R::Rbx, SR_OFF), a);
                    self.pending += 1;
                }
                0xD => {
                    // XTRCT
                    self.ld(a, n);
                    self.ld(R::Rcx, mr);
                    self.a.shift_ri(Sh::Shr, false, a, 16);
                    self.a.shift_ri(Sh::Shl, false, R::Rcx, 16);
                    self.a.alu_rr(Alu::Or, false, a, R::Rcx);
                    self.st(n, a);
                    self.pending += 1;
                }
                0xE | 0xF => {
                    // MULU.W / MULS.W
                    if op & 0xF == 0xE {
                        self.a.movzx16_rm(a, reg(n));
                        self.a.movzx16_rm(R::Rcx, reg(mr));
                    } else {
                        self.a.movsx16_rm32(a, reg(n));
                        self.a.movsx16_rm32(R::Rcx, reg(mr));
                    }
                    self.a.imul_rr(false, a, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), a);
                    self.pending += 2;
                }
                _ => return false,
            },
            0x3 => match op & 0xF {
                0x0 | 0x2 | 0x3 | 0x6 | 0x7 => {
                    let cc = match op & 0xF {
                        0x0 => Cc::E,
                        0x2 => Cc::Ae,
                        0x3 => Cc::Ge,
                        0x6 => Cc::A,
                        _ => Cc::G,
                    };
                    self.ld(a, n);
                    self.a.alu_rm(Alu::Cmp, false, a, reg(mr));
                    self.set_t(cc);
                    self.pending += 1;
                }
                0x4 => {
                    // DIV1: one step of the non-restoring division.
                    // Rn = Rn << 1 | T; then - Rm when Q == M, + Rm
                    // otherwise; Q = the bit shifted out ^ the carry /
                    // borrow ^ M; T = (Q == M).
                    let (add, join) = (self.a.label(), self.a.label());
                    self.a.movzx8_rm(R::Rcx, m(R::Rbx, SR_OFF));
                    self.a.movzx8_rm(R::R8, m(R::Rbx, SR_OFF + 1));
                    self.ld(a, n);
                    self.ld(R::Rdx, mr);
                    self.a.shift_ri(Sh::Shr, false, R::Rcx, 1);
                    self.a.shift_ri(Sh::Rcl, false, a, 1);
                    self.a.setcc(Cc::B, R::R9);
                    self.a.mov_rr(false, R::R10, R::R8);
                    self.a.shift_ri(Sh::Shr, false, R::R10, 1);
                    self.a.mov_rr(false, R::Rcx, R::R10);
                    self.a.alu_rr(Alu::Xor, false, R::R10, R::R8);
                    self.a.alu_ri(Alu::And, false, R::R10, 1);
                    self.a.jcc(Cc::Ne, add);
                    self.a.alu_rr(Alu::Sub, false, a, R::Rdx);
                    self.a.jmp(join);
                    self.a.bind(add);
                    self.a.alu_rr(Alu::Add, false, a, R::Rdx);
                    self.a.bind(join);
                    self.a.setcc(Cc::B, R::R11);
                    self.st(n, a);
                    // r9 = Q, ecx = M, r11 = T.
                    self.a.alu_rr(Alu::Xor, false, R::R9, R::R11);
                    self.a.alu_rr(Alu::Xor, false, R::R9, R::Rcx);
                    self.a.alu_ri(Alu::And, false, R::R9, 1);
                    self.a.mov_rr(false, R::R11, R::R9);
                    self.a.alu_rr(Alu::Xor, false, R::R11, R::Rcx);
                    self.a.alu_ri(Alu::Xor, false, R::R11, 1);
                    self.a.alu_ri(Alu::And, false, R::R11, 1);
                    self.a.alu_ri(Alu::And, false, R::R8, 0xFE);
                    self.a.alu_rr(Alu::Or, false, R::R8, R::R9);
                    self.a.mov8_mr(m(R::Rbx, SR_OFF + 1), R::R8);
                    self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF), 0xFE);
                    self.a.alu8_mr(Alu::Or, m(R::Rbx, SR_OFF), R::R11);
                    self.pending += 1;
                }
                0x5 | 0xD => {
                    // DMULU.L / DMULS.L
                    self.ld(a, n);
                    self.ld(R::Rcx, mr);
                    self.a
                        .f7(if op & 0xF == 0x5 { 4 } else { 5 }, false, R::Rcx);
                    self.a.mov_mr(false, m(R::Rbx, MACL_OFF), a);
                    self.a.mov_mr(false, m(R::Rbx, MACH_OFF), R::Rdx);
                    self.pending += 2;
                }
                0x8 | 0xC => {
                    let op_ = if op & 0xF == 0x8 { Alu::Sub } else { Alu::Add };
                    self.ld(a, mr);
                    self.a.alu_mr(op_, false, reg(n), a);
                    self.pending += 1;
                }
                0xA | 0xE => {
                    // SUBC / ADDC
                    self.ld(a, n);
                    self.ld(R::Rdx, mr);
                    self.t_to_carry();
                    let op_ = if op & 0xF == 0xA { Alu::Sbb } else { Alu::Adc };
                    self.a.alu_rr(op_, false, a, R::Rdx);
                    self.st(n, a);
                    self.set_t(Cc::B);
                    self.pending += 1;
                }
                0xB | 0xF => {
                    // SUBV / ADDV
                    self.ld(a, n);
                    let op_ = if op & 0xF == 0xB { Alu::Sub } else { Alu::Add };
                    self.a.alu_rm(op_, false, a, reg(mr));
                    self.st(n, a);
                    self.set_t(Cc::O);
                    self.pending += 1;
                }
                _ => return false,
            },
            0x4 => match op & 0xFF {
                _ if op & 0xF == 0xC || op & 0xF == 0xD => {
                    // SHAD / SHLD: left by the low five bits when Rm is
                    // not negative, else right by 32 minus them (a
                    // 64-bit shift so that 32 works).
                    let arith = op & 0xF == 0xC;
                    let (neg, done) = (self.a.label(), self.a.label());
                    self.ld(R::Rcx, mr);
                    if arith {
                        self.a.movsxd_rm(a, reg(n));
                    } else {
                        self.ld(a, n);
                    }
                    self.a.test_rr(false, R::Rcx, R::Rcx);
                    self.a.jcc(Cc::S, neg);
                    self.a.shift_rcl(Sh::Shl, false, a);
                    self.a.jmp(done);
                    self.a.bind(neg);
                    self.a.neg(false, R::Rcx);
                    self.a.alu_ri(Alu::Sub, false, R::Rcx, 1);
                    self.a.alu_ri(Alu::And, false, R::Rcx, 31);
                    self.a.alu_ri(Alu::Add, false, R::Rcx, 1);
                    self.a
                        .shift_rcl(if arith { Sh::Sar } else { Sh::Shr }, true, a);
                    self.a.bind(done);
                    self.st(n, a);
                    self.pending += 1;
                }
                0x00 | 0x01 | 0x04 | 0x05 | 0x20 | 0x21 => {
                    let k = match op & 0xFF {
                        0x00 | 0x20 => Sh::Shl,
                        0x01 => Sh::Shr,
                        0x04 => Sh::Rol,
                        0x05 => Sh::Ror,
                        _ => Sh::Sar,
                    };
                    self.ld(a, n);
                    self.a.shift_ri(k, false, a, 1);
                    self.st(n, a);
                    self.set_t(Cc::B);
                    self.pending += 1;
                }
                0x24 | 0x25 => {
                    // ROTCL / ROTCR
                    self.ld(a, n);
                    self.t_to_carry();
                    let k = if op & 0xFF == 0x24 { Sh::Rcl } else { Sh::Rcr };
                    self.a.shift_ri(k, false, a, 1);
                    self.st(n, a);
                    self.set_t(Cc::B);
                    self.pending += 1;
                }
                0x08 | 0x09 | 0x18 | 0x19 | 0x28 | 0x29 => {
                    let by = [2u8, 8, 16][((op & 0xF0) >> 4) as usize];
                    let k = if op & 1 == 0 { Sh::Shl } else { Sh::Shr };
                    self.ld(a, n);
                    self.a.shift_ri(k, false, a, by);
                    self.st(n, a);
                    self.pending += 1;
                }
                0x10 => {
                    // DT
                    self.a.alu_mi(Alu::Sub, false, reg(n), 1);
                    self.set_t(Cc::E);
                    self.pending += 1;
                }
                0x11 | 0x15 => {
                    self.a.alu_mi(Alu::Cmp, false, reg(n), 0);
                    self.set_t(if op & 0xFF == 0x11 { Cc::Ge } else { Cc::G });
                    self.pending += 1;
                }
                0x0A | 0x1A | 0x2A => {
                    // LDS Rm -> MACH / MACL / PR
                    let f = [MACH_OFF, MACL_OFF, PR_OFF][((op >> 4) & 3) as usize];
                    self.ld(a, n);
                    self.a.mov_mr(false, m(R::Rbx, f), a);
                    self.pending += 1;
                }
                0x5A if self.mode & SR_FD == 0 => {
                    // LDS Rm,FPUL
                    self.ld(a, n);
                    self.a.mov_mr(false, m(R::Rbx, FPUL_OFF), a);
                    self.pending += 1;
                }
                0x1E => {
                    // LDC Rm,GBR
                    self.ld(a, n);
                    self.a.mov_mr(false, m(R::Rbx, GBR_OFF), a);
                    self.pending += 2;
                }
                0x02 | 0x12 | 0x22 => {
                    // STS.L MACH / MACL / PR,@-Rn
                    let f = [MACH_OFF, MACL_OFF, PR_OFF][((op >> 4) & 3) as usize];
                    self.ld(a, n);
                    self.a.alu_ri(Alu::Sub, false, a, 4);
                    self.a.mov_rm(false, R::Rdx, m(R::Rbx, f));
                    self.store(
                        4,
                        Done {
                            step: Some((n, -4)),
                            dst: None,
                        },
                        at,
                    );
                }
                0x06 | 0x16 | 0x26 => {
                    // LDS.L @Rn+,MACH / MACL / PR
                    let f = [MACH_OFF, MACL_OFF, PR_OFF][((op >> 4) & 3) as usize];
                    self.ld(a, n);
                    self.load(
                        4,
                        Done {
                            step: Some((n, 4)),
                            dst: Some(f),
                        },
                        at,
                    );
                }
                _ => return false,
            },
            0x5 => {
                // MOV.L @(disp,Rm),Rn
                self.ld(a, mr);
                if d4 != 0 {
                    self.a.alu_ri(Alu::Add, false, a, (d4 * 4) as i32);
                }
                let d = self.ld_to(n);
                self.load(4, d, at);
            }
            0x6 => match op & 0xF {
                0x0..=0x2 => {
                    self.ld(a, mr);
                    let d = self.ld_to(n);
                    self.load(1 << (op & 0xF), d, at);
                }
                0x3 => {
                    self.ld(a, mr);
                    self.st(n, a);
                    self.pending += 1;
                }
                0x4..=0x6 => {
                    // MOV.x @Rm+,Rn: Rm steps first, Rn gets the value
                    // (Rn wins when they are the same register).
                    let sz = 1i32 << ((op & 0xF) - 4);
                    self.ld(a, mr);
                    self.load(
                        sz as u8,
                        Done {
                            step: Some((mr, sz)),
                            dst: Some(roff(n)),
                        },
                        at,
                    );
                }
                0x7 => {
                    self.ld(a, mr);
                    self.a.not(false, a);
                    self.st(n, a);
                    self.pending += 1;
                }
                0x8 => {
                    // SWAP.B
                    self.ld(a, mr);
                    self.a.xchg_al_ah();
                    self.st(n, a);
                    self.pending += 1;
                }
                0x9 => {
                    self.ld(a, mr);
                    self.a.shift_ri(Sh::Rol, false, a, 16);
                    self.st(n, a);
                    self.pending += 1;
                }
                0xA => {
                    // NEGC: 0 - Rm - T, T = borrow.
                    self.ld(R::Rdx, mr);
                    self.a.mov_ri32(a, 0);
                    self.t_to_carry();
                    self.a.alu_rr(Alu::Sbb, false, a, R::Rdx);
                    self.st(n, a);
                    self.set_t(Cc::B);
                    self.pending += 1;
                }
                0xB => {
                    self.ld(a, mr);
                    self.a.neg(false, a);
                    self.st(n, a);
                    self.pending += 1;
                }
                0xC => {
                    self.a.movzx8_rm(a, reg(mr));
                    self.st(n, a);
                    self.pending += 1;
                }
                0xD => {
                    self.a.movzx16_rm(a, reg(mr));
                    self.st(n, a);
                    self.pending += 1;
                }
                0xE => {
                    self.a.movsx8_rm32(a, reg(mr));
                    self.st(n, a);
                    self.pending += 1;
                }
                0xF => {
                    self.a.movsx16_rm32(a, reg(mr));
                    self.st(n, a);
                    self.pending += 1;
                }
                _ => return false,
            },
            0x7 => {
                self.a.alu_mi(Alu::Add, false, reg(n), sext8(imm) as i32);
                self.pending += 1;
            }
            0x8 => match n {
                0x0 | 0x1 => {
                    let sz = 1u32 << n;
                    self.ld(a, mr);
                    if d4 != 0 {
                        self.a.alu_ri(Alu::Add, false, a, (d4 * sz) as i32);
                    }
                    self.ld(R::Rdx, 0);
                    self.store(sz as u8, Self::PLAIN, at);
                }
                0x4 | 0x5 => {
                    let sz = 1u32 << (n - 4);
                    self.ld(a, mr);
                    if d4 != 0 {
                        self.a.alu_ri(Alu::Add, false, a, (d4 * sz) as i32);
                    }
                    let d = self.ld_to(0);
                    self.load(sz as u8, d, at);
                }
                0x8 => {
                    self.a.alu_mi(Alu::Cmp, false, reg(0), sext8(imm) as i32);
                    self.set_t(Cc::E);
                    self.pending += 1;
                }
                _ => return false,
            },
            0x9 => {
                let addr = at.wrapping_add(4).wrapping_add(imm * 2);
                self.load_const(addr, 2, roff(n), at);
            }
            0xC => match (op >> 8) & 0xF {
                0x0..=0x2 => {
                    let sz = 1u32 << ((op >> 8) & 3);
                    self.a.mov_rm(false, a, m(R::Rbx, GBR_OFF));
                    if imm != 0 {
                        self.a.alu_ri(Alu::Add, false, a, (imm * sz) as i32);
                    }
                    self.ld(R::Rdx, 0);
                    self.store(sz as u8, Self::PLAIN, at);
                }
                0x4..=0x6 => {
                    let sz = 1u32 << (((op >> 8) & 0xF) - 4);
                    self.a.mov_rm(false, a, m(R::Rbx, GBR_OFF));
                    if imm != 0 {
                        self.a.alu_ri(Alu::Add, false, a, (imm * sz) as i32);
                    }
                    let d = self.ld_to(0);
                    self.load(sz as u8, d, at);
                }
                0x7 => {
                    let v = (at & !3).wrapping_add(4).wrapping_add(imm * 4);
                    self.a.mov_mi(false, reg(0), v as i32);
                    self.pending += 1;
                }
                0x8 => {
                    self.a.test_mi(reg(0), imm);
                    self.set_t(Cc::E);
                    self.pending += 1;
                }
                0x9..=0xB => {
                    let op_ = [Alu::And, Alu::Xor, Alu::Or][(((op >> 8) & 0xF) - 9) as usize];
                    self.a.alu_mi(op_, false, reg(0), imm as i32);
                    self.pending += 1;
                }
                _ => return false,
            },
            0xD => {
                let addr = (at & !3).wrapping_add(4).wrapping_add(imm * 4);
                self.load_const(addr, 4, roff(n), at);
            }
            0xE => {
                self.a.mov_mi(false, reg(n), sext8(imm) as i32);
                self.pending += 1;
            }
            0xF => return self.fpu(op, at),
            _ => return false,
        }
        true
    }

    /// The clocks of the divide at `at` (`fpu::divide_clocks`, the
    /// interpreter's rule on the same bytes).
    fn divide_clocks(&self, at: u32, lat: u32, dest: usize) -> u32 {
        let pr = self.mode & FPSCR_PR != 0;
        let sz = self.mode & FPSCR_SZ != 0;
        if self.slot.is_some() {
            return crate::fpu::divide_clocks(lat, dest, pr, sz, None);
        }
        let i = (at.wrapping_sub(self.block_pc) / 2) as usize;
        let look = &self.look;
        let mut f = |k: u32| look.get(i + k as usize).copied().unwrap_or(0x0009);
        crate::fpu::divide_clocks(lat, dest, pr, sz, Some(&mut f))
    }

    /// xmm `x` = FRi.
    fn fload(&mut self, x: u8, i: usize) {
        self.a.sse_xm(0xF3, 0x10, x, freg(i));
    }

    /// FRi = xmm `x`, an arithmetic result: a NaN becomes the SH-4's
    /// qNaN (as the interpreter's `set_f`).
    fn fstore_result(&mut self, i: usize, x: u8) {
        let (ok, done) = (self.a.label(), self.a.label());
        self.a.ucomi_xx(false, x, x);
        self.a.jcc(Cc::Np, ok);
        self.a.mov_mi(false, freg(i), crate::fpu::QNAN32 as i32);
        self.a.jmp(done);
        self.a.bind(ok);
        self.a.sse_xm(0xF3, 0x11, x, freg(i));
        self.a.bind(done);
    }

    /// xmm `x` = DRi (the high word is the even register).
    fn dload(&mut self, x: u8, i: usize) {
        self.a.sse_xm(0xF3, 0x7E, x, freg(i & 0xE));
        self.a.sse_xxi(0x66, 0x70, x, x, 0xE1);
    }

    /// DRi = xmm `x` (destroyed), an arithmetic result (NaN = the
    /// SH-4's double qNaN, as `set_d`).
    fn dstore_result(&mut self, i: usize, x: u8) {
        let i = i & 0xE;
        let (ok, done) = (self.a.label(), self.a.label());
        self.a.ucomi_xx(true, x, x);
        self.a.jcc(Cc::Np, ok);
        self.a.mov_mi(false, freg(i), 0x7FF7_FFFF);
        self.a.mov_mi(false, freg(i + 1), -1);
        self.a.jmp(done);
        self.a.bind(ok);
        self.a.sse_xxi(0x66, 0x70, x, x, 0xE1);
        self.a.sse_xm(0x66, 0xD6, x, freg(i));
        self.a.bind(done);
    }

    /// FPU instructions (FPU enabled) for the block's precision and
    /// size modes; anything else stays with the interpreter. The
    /// arithmetic is SSE scalar, round to nearest, which is what the
    /// interpreter's f32 / f64 operations compile to.
    fn fpu(&mut self, op: u16, at: u32) -> bool {
        if self.mode & SR_FD != 0 {
            return false;
        }
        let pr = self.mode & FPSCR_PR != 0;
        let sz = self.mode & FPSCR_SZ != 0;
        let n = ((op >> 8) & 0xF) as usize;
        let mr = ((op >> 4) & 0xF) as usize;
        match op & 0xF {
            0x0..=0x3 => {
                let opc = [0x58u8, 0x5C, 0x59, 0x5E][(op & 3) as usize];
                if pr {
                    self.dload(0, n);
                    self.dload(1, mr);
                    self.a.arith_xx(true, opc, 0, 1);
                    self.dstore_result(n, 0);
                    self.pending += if op & 3 == 3 {
                        self.divide_clocks(at, crate::fpu::FDIV_LAT[1], n) as i32
                    } else {
                        2
                    };
                } else {
                    self.fload(0, n);
                    self.a.sse_xm(0xF3, opc, 0, freg(mr));
                    self.fstore_result(n, 0);
                    self.pending += if op & 3 == 3 {
                        self.divide_clocks(at, crate::fpu::FDIV_LAT[0], n) as i32
                    } else {
                        1
                    };
                }
            }
            0x4 | 0x5 => {
                // FCMP/EQ: equal and ordered; FCMP/GT: greater
                // (unordered = false).
                if pr {
                    self.dload(0, n);
                    self.dload(1, mr);
                } else {
                    self.fload(0, n);
                    self.fload(1, mr);
                }
                self.a.ucomi_xx(pr, 0, 1);
                if op & 0xF == 0x4 {
                    self.a.setcc(Cc::E, R::Rcx);
                    self.a.setcc(Cc::Np, R::Rdx);
                    self.a.alu_rr(Alu::And, false, R::Rcx, R::Rdx);
                    self.a.alu8_mi(Alu::And, m(R::Rbx, SR_OFF), 0xFE);
                    self.a.alu8_mr(Alu::Or, m(R::Rbx, SR_OFF), R::Rcx);
                } else {
                    self.set_t(Cc::A);
                }
                self.pending += 1;
            }
            0x6 | 0x8 | 0x9 => {
                // FMOV @(R0,Rm) / @Rm / @Rm+, FRn (a pair when SZ = 1)
                self.ld(R::Rax, mr);
                if op & 0xF == 0x6 {
                    self.a.alu_rm(Alu::Add, false, R::Rax, reg(0));
                }
                let (size, dst) = if sz {
                    (8, pair_off(n))
                } else {
                    (4, froff(n))
                };
                let step = (op & 0xF == 0x9).then_some((mr, size as i32));
                self.load(
                    size,
                    Done {
                        step,
                        dst: Some(dst),
                    },
                    at,
                );
            }
            0x7 | 0xA | 0xB => {
                // FMOV FRm, @(R0,Rn) / @Rn / @-Rn
                let size: i32 = if sz { 8 } else { 4 };
                self.ld(R::Rax, n);
                match op & 0xF {
                    0x7 => self.a.alu_rm(Alu::Add, false, R::Rax, reg(0)),
                    0xB => self.a.alu_ri(Alu::Sub, false, R::Rax, size),
                    _ => {}
                }
                if sz {
                    self.a.mov_rm(true, R::Rdx, m(R::Rbx, pair_off(mr)));
                } else {
                    self.a.mov_rm(false, R::Rdx, freg(mr));
                }
                let step = (op & 0xF == 0xB).then_some((n, -size));
                self.store(size as u8, Done { step, dst: None }, at);
            }
            0xC => {
                if sz {
                    self.a.mov_rm(true, R::Rax, m(R::Rbx, pair_off(mr)));
                    self.a.mov_mr(true, m(R::Rbx, pair_off(n)), R::Rax);
                } else {
                    self.a.mov_rm(false, R::Rax, freg(mr));
                    self.a.mov_mr(false, freg(n), R::Rax);
                }
                self.pending += 1;
            }
            0xE if !pr => {
                // FMAC: FR0 * FRm + FRn in double, rounded once.
                self.a.sse_xm(0xF3, 0x5A, 0, freg(0));
                self.a.sse_xm(0xF3, 0x5A, 1, freg(mr));
                self.a.arith_xx(true, 0x59, 0, 1);
                self.a.sse_xm(0xF3, 0x5A, 1, freg(n));
                self.a.arith_xx(true, 0x58, 0, 1);
                self.a.arith_xx(true, 0x5A, 0, 0);
                self.fstore_result(n, 0);
                self.pending += 1;
            }
            0xD => match mr {
                0x0 => {
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, FPUL_OFF));
                    self.a.mov_mr(false, freg(n), R::Rax);
                    self.pending += 1;
                }
                0x1 => {
                    self.a.mov_rm(false, R::Rax, freg(n));
                    self.a.mov_mr(false, m(R::Rbx, FPUL_OFF), R::Rax);
                    self.pending += 1;
                }
                0x2 => {
                    // FLOAT FPUL,FRn / DRn
                    self.a.mov_rm(false, R::Rax, m(R::Rbx, FPUL_OFF));
                    self.a.cvt_int_xr(pr, false, 0, R::Rax);
                    if pr {
                        self.a.sse_xxi(0x66, 0x70, 0, 0, 0xE1);
                        self.a.sse_xm(0x66, 0xD6, 0, freg(n & 0xE));
                    } else {
                        self.a.sse_xm(0xF3, 0x11, 0, freg(n));
                    }
                    self.pending += 1;
                }
                0x3 => {
                    // FTRC: toward zero, saturating; NaN and anything
                    // too negative give 0x80000000 (what the host's
                    // conversion answers for everything out of range),
                    // too positive 0x7FFFFFFF.
                    if pr {
                        self.dload(0, n);
                    } else {
                        self.a.sse_xm(0xF3, 0x5A, 0, freg(n));
                    }
                    let done = self.a.label();
                    self.a.cvt_x_int(true, false, true, R::Rax, 0);
                    self.a
                        .alu_ri(Alu::Cmp, false, R::Rax, 0x8000_0000u32 as i32);
                    self.a.jcc(Cc::Ne, done);
                    self.a.mov_ri(R::Rcx, 2147483648.0f64.to_bits());
                    self.a.movd_xr(true, 1, R::Rcx);
                    self.a.ucomi_xx(true, 0, 1);
                    self.a.jcc(Cc::B, done);
                    self.a.mov_ri32(R::Rax, 0x7FFF_FFFF);
                    self.a.bind(done);
                    self.a.mov_mr(false, m(R::Rbx, FPUL_OFF), R::Rax);
                    self.pending += 1;
                }
                0x4 => {
                    let i = if pr { n & 0xE } else { n };
                    self.a
                        .alu_mi(Alu::Xor, false, freg(i), 0x8000_0000u32 as i32);
                    self.pending += 1;
                }
                0x5 => {
                    let i = if pr { n & 0xE } else { n };
                    self.a.alu_mi(Alu::And, false, freg(i), 0x7FFF_FFFF);
                    self.pending += 1;
                }
                0x6 => {
                    if pr {
                        self.dload(0, n);
                        self.a.arith_xx(true, 0x51, 0, 0);
                        self.dstore_result(n, 0);
                        self.pending += self.divide_clocks(at, crate::fpu::FSQRT_LAT[1], n) as i32;
                    } else {
                        self.fload(0, n);
                        self.a.arith_xx(false, 0x51, 0, 0);
                        self.fstore_result(n, 0);
                        self.pending += self.divide_clocks(at, crate::fpu::FSQRT_LAT[0], n) as i32;
                    }
                }
                0x7 if !pr => {
                    // FSRRA: 1 / sqrt in single precision.
                    self.fload(1, n);
                    self.a.arith_xx(false, 0x51, 1, 1);
                    self.a.mov_ri32(R::Rax, 0x3F80_0000);
                    self.a.movd_xr(false, 0, R::Rax);
                    self.a.arith_xx(false, 0x5E, 0, 1);
                    self.fstore_result(n, 0);
                    self.pending += 1;
                }
                0x8 | 0x9 if !pr => {
                    let v = if mr == 0x9 { 0x3F80_0000 } else { 0 };
                    self.a.mov_mi(false, freg(n), v);
                    self.pending += 1;
                }
                0xA if pr => {
                    // FCNVSD FPUL,DRn
                    self.a.sse_xm(0xF3, 0x5A, 0, m(R::Rbx, FPUL_OFF));
                    self.dstore_result(n, 0);
                    self.pending += 1;
                }
                0xB if pr => {
                    // FCNVDS DRn,FPUL
                    self.dload(0, n);
                    self.a.arith_xx(true, 0x5A, 0, 0);
                    self.a.sse_xm(0xF3, 0x11, 0, m(R::Rbx, FPUL_OFF));
                    self.pending += 1;
                }
                0xE if !pr => {
                    // FIPR FVm,FVn: the four products summed in double,
                    // in order, from zero.
                    let vn = n & 0xC;
                    let vm = (n & 3) << 2;
                    self.a.sse_xx(0x66, 0x57, 0, 0);
                    for i in 0..4 {
                        self.a.sse_xm(0xF3, 0x5A, 1, freg(vn + i));
                        self.a.sse_xm(0xF3, 0x5A, 2, freg(vm + i));
                        self.a.arith_xx(true, 0x59, 1, 2);
                        self.a.arith_xx(true, 0x58, 0, 1);
                    }
                    self.a.arith_xx(true, 0x5A, 0, 0);
                    self.fstore_result(vn + 3, 0);
                    self.pending += 1;
                }
                0xF if !pr && n & 3 == 1 => {
                    // FTRV XMTRX,FVn: row i = the sum over j of
                    // XF[i + 4j] * FV[j] in double, in order, from zero
                    // (two rows per register).
                    let vn = n & 0xC;
                    self.a.sse_xx(0x66, 0x57, 0, 0);
                    self.a.sse_xx(0x66, 0x57, 1, 1);
                    for j in 0..4i32 {
                        self.a.sse_xm(0, 0x5A, 2, m(R::Rbx, XF_OFF + 16 * j));
                        self.a.sse_xm(0, 0x5A, 3, m(R::Rbx, XF_OFF + 16 * j + 8));
                        self.a.sse_xm(0xF3, 0x5A, 4, freg(vn + j as usize));
                        self.a.sse_xx(0x66, 0x14, 4, 4);
                        self.a.sse_xx(0x66, 0x59, 2, 4);
                        self.a.sse_xx(0x66, 0x59, 3, 4);
                        self.a.sse_xx(0x66, 0x58, 0, 2);
                        self.a.sse_xx(0x66, 0x58, 1, 3);
                    }
                    self.a.sse_xx(0x66, 0x5A, 0, 0);
                    self.a.sse_xx(0x66, 0x5A, 1, 1);
                    self.a.sse_xx(0, 0x16, 0, 1);
                    // NaN results become the SH-4's qNaN.
                    self.a.sse_xx(0, 0x28, 2, 0);
                    self.a.sse_xxi(0, 0xC2, 2, 2, 3);
                    self.a.sse_xx(0, 0x28, 3, 2);
                    self.a.sse_xx(0, 0x55, 3, 0);
                    self.a.mov_ri32(R::Rax, crate::fpu::QNAN32);
                    self.a.movd_xr(false, 4, R::Rax);
                    self.a.sse_xxi(0x66, 0x70, 4, 4, 0);
                    self.a.sse_xx(0, 0x54, 4, 2);
                    self.a.sse_xx(0, 0x56, 3, 4);
                    self.a.sse_xm(0, 0x11, 3, freg(vn));
                    self.pending += 4;
                }
                _ => return false,
            },
            _ => return false,
        }
        true
    }
}

// ---- helpers called by generated code ----

/// Flags after an instruction: stop the block when the board wants
/// attention, an interrupt became ready, the CPU sleeps or the MMU was
/// turned on.
#[inline(always)]
fn stop_flags<B: Bus>(cpu: &Sh4, b: &B) -> u64 {
    let mut f = 0;
    if cpu.exc != 0 {
        f |= F_EXC;
    }
    if b.attention() || cpu.irq_ready() || cpu.sleeping || cpu.oc.mmucr & 1 != 0 {
        f |= F_STOP;
    }
    f
}

macro_rules! rd_helper {
    ($name:ident, $f:ident) => {
        unsafe extern "C" fn $name<B: Bus>(cpu: *mut Sh4, bus: *mut u8, a: u32) -> u64 {
            // SAFETY: called by generated code with the pointers `run`
            // passed.
            let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
            let v = cpu.$f(b, a) as u64;
            v | stop_flags(cpu, b) << 32
        }
    };
}
rd_helper!(rd8, read8);
rd_helper!(rd16, read16);
rd_helper!(rd32, read32);

/// A 64-bit load: the value goes to `jit_tmp`, the flags are returned.
unsafe extern "C" fn rd64<B: Bus>(cpu: *mut Sh4, bus: *mut u8, a: u32) -> u64 {
    // SAFETY: as for the other reads.
    let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
    cpu.jit_tmp = cpu.read64(b, a);
    stop_flags(cpu, b)
}

// The slow path only sees addresses outside main memory (or unaligned
// ones, which raise an exception), so compiled code is never written
// here.
macro_rules! wr_helper {
    ($name:ident, $f:ident, $t:ty) => {
        unsafe extern "C" fn $name<B: Bus>(cpu: *mut Sh4, bus: *mut u8, a: u32, v: u32) -> u64 {
            // SAFETY: as for the reads.
            let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
            cpu.$f(b, a, v as $t);
            stop_flags(cpu, b)
        }
    };
}
wr_helper!(wr8, write8, u8);
wr_helper!(wr16, write16, u16);
wr_helper!(wr32, write32, u32);

/// A 64-bit store of `jit_tmp`.
unsafe extern "C" fn wr64<B: Bus>(cpu: *mut Sh4, bus: *mut u8, a: u32) -> u64 {
    // SAFETY: as for the reads.
    let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
    let v = cpu.jit_tmp;
    cpu.write64(b, a, v);
    stop_flags(cpu, b)
}

/// PREF with a store-queue address: the flush. It may land in main
/// memory, on code: the block leaves then.
unsafe extern "C" fn pref<B: Bus>(cpu: *mut Sh4, bus: *mut u8, a: u32) -> u64 {
    // SAFETY: as for the reads.
    let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
    cpu.pref(b, a);
    let mut f = stop_flags(cpu, b);
    let q = ((a >> 5) & 1) as usize;
    let qacr = if q == 0 { cpu.oc.qacr0 } else { cpu.oc.qacr1 };
    let dest = (a & 0x03FF_FFE0) | ((qacr & 0x1C) << 24);
    if b.code_version(dest).is_some() {
        f |= F_STOP;
    }
    f
}

/// One register-only instruction through the interpreter (see
/// `is_pure`): only an exception can end the block.
unsafe extern "C" fn pure<B: Bus>(cpu: *mut Sh4, bus: *mut u8, op: u32, pc: u32) -> u64 {
    // SAFETY: as for the reads.
    let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
    cpu.pc = pc.wrapping_add(2);
    let c = cpu.exec(b, op as u16, pc, false);
    cpu.cycles += c as u64;
    (cpu.exc != 0) as u64
}

/// One instruction through the interpreter; nonzero = end the block
/// (the PC moved, an exception, attention, an interrupt, sleep, or a
/// store — it may have been into code).
unsafe extern "C" fn fallback<B: Bus>(cpu: *mut Sh4, bus: *mut u8, op: u32, pc: u32) -> u64 {
    // SAFETY: as for the reads.
    let (cpu, b) = unsafe { (&mut *cpu, &mut *(bus as *mut B)) };
    let next = pc.wrapping_add(2);
    cpu.pc = next;
    let w = cpu.writes;
    let c = cpu.exec(b, op as u16, pc, false);
    cpu.cycles += c as u64;
    let mut f = stop_flags(cpu, b);
    // (PREF flushes a store queue without counting as a store.)
    if cpu.pc != next || cpu.writes != w || op & 0xF0FF == 0x0083 {
        f |= F_STOP;
    }
    f
}
