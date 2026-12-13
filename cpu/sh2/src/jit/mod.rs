//! Recompiler: runs of SH-2 instructions become x86-64 code.
//!
//! The results are the interpreter's, instruction for instruction and
//! clock for clock — registers, memory accesses in the same order, the
//! cache's tags / LRU bits / data / statistics, the clocks the board's
//! waits add — and the interpreter stays the reference and the fallback:
//! - a BLOCK is the run of instructions from an address up to and
//!   including the first unconditional branch (48 instructions at most);
//!   BT / BF and their delayed forms leave only when taken. Blocks are
//!   kept by address (the region bits say cached or cache-through) and
//!   MODE: whether code is fetched through the cache, and CCR.ID;
//! - INSTRUCTION FETCHES keep their effects. Cached code: the first
//!   instruction, the first of each 16-byte line and the first after a
//!   memory access look the line up in the cache like the interpreter
//!   (LRU bits, hit count, a miss fills through the board) and compare
//!   the cached bytes with the words compiled — a difference leaves the
//!   block before that instruction (the dispatcher runs it with the word
//!   really fetched and retires the block). A line found equal to the
//!   contents a block was compiled from becomes its entry's OWNER
//!   (`Cache::owner`, a content id); every other touch of the entry
//!   clears it. While a check point's line still owns its entry nothing
//!   touched the entry since that verified fetch: the lookup would find
//!   the same line and make the same LRU update, so the check only
//!   counts its hit. Between check points nothing else touches the
//!   cache, so those fetches only count their hit too. Cache-through
//!   code is read from the board's fast RAM: the block compares its words
//!   at entry, adds the board's fetch waits, and a store into its own
//!   words ends it after that instruction;
//! - MEMORY accesses call small shared routines: cache hits (and the
//!   write-through cache update) inline, fast RAM straight from host
//!   memory with the board's waits, everything else through the
//!   interpreter's access functions (`rd*` / `wr*` helpers);
//! - INTERRUPTS: the dispatcher presents the pending interrupt before
//!   every block, as the interpreter does before every instruction. In a
//!   run the interrupt inputs change only through the CPU's own accesses
//!   to the board and the on-chip modules (helpers): a helper that sees
//!   the presented interrupt change asks the block to leave after that
//!   instruction, and LDC SR / RTE end their block. So blocks chain into
//!   each other without looking;
//! - THE CLOCK (`used`) lives in r14 and is exact at every instruction
//!   boundary; before each instruction (and every chained jump) it is
//!   compared with the budget, so a run stops after exactly the
//!   instruction the interpreter stops after;
//! - IDLE LOOPS: a block whose branch jumps back to its own start (a
//!   short loop) leaves to the dispatcher at each pass for the
//!   interpreter's idle-loop test (`Sh7604::loop_head`); a loop that is
//!   not idle is chained to itself after a while.
//!
//! Registers in generated code: rbx = the chip, r12 = cache hits not yet
//! counted in `Cache::stats`, r13 = the cache's data array, ebp = the
//! current instruction's wait clocks,
//! r14d = clocks used (at the instruction's start), r15d = the budget. Memory routines take the address in eax and a value in
//! ecx and return a loaded value in eax.

#![allow(clippy::missing_safety_doc)]

mod emit;
mod exec_mem;
#[allow(dead_code)]
mod x64;

use crate::cache::{CCR_CE, CCR_ID, Cache, LRU_SET, TAG_MASK};
use crate::{Board, FastRam, Rt, Sh2, Sh7604, Src};
use exec_mem::ExecMem;
use std::collections::HashMap;
use std::mem::offset_of;
use x64::{Alu, Asm, Cc, R, Sh, m, mi};

const CODE_SIZE: usize = 32 << 20;
/// Room kept free for one block.
const BLOCK_ROOM: usize = 64 * 1024;
const TABLE_BITS: u32 = 16;

#[cfg(windows)]
pub(crate) const ARGS: [R; 4] = [R::Rcx, R::Rdx, R::R8, R::R9];
#[cfg(not(windows))]
pub(crate) const ARGS: [R; 4] = [R::Rdi, R::Rsi, R::Rdx, R::Rcx];
/// Below the saved registers: the Windows home area and 16-byte
/// alignment (block code runs with rsp 16-aligned).
const FRAME: i32 = 40;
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

const CPU: usize = offset_of!(Sh7604, cpu);
const CACHE: usize = offset_of!(Sh7604, cache);
const RT: usize = offset_of!(Sh7604, rt);
pub(crate) const R_OFF: i32 = (CPU + offset_of!(Sh2, r)) as i32;
pub(crate) const SR_OFF: i32 = (CPU + offset_of!(Sh2, sr)) as i32;
pub(crate) const GBR_OFF: i32 = (CPU + offset_of!(Sh2, gbr)) as i32;
pub(crate) const VBR_OFF: i32 = (CPU + offset_of!(Sh2, vbr)) as i32;
pub(crate) const MACH_OFF: i32 = (CPU + offset_of!(Sh2, mach)) as i32;
pub(crate) const MACL_OFF: i32 = (CPU + offset_of!(Sh2, macl)) as i32;
pub(crate) const PR_OFF: i32 = (CPU + offset_of!(Sh2, pr)) as i32;
pub(crate) const PC_OFF: i32 = (CPU + offset_of!(Sh2, pc)) as i32;
pub(crate) const TAG_OFF: i32 = (CACHE + offset_of!(Cache, tag)) as i32;
pub(crate) const LRU_OFF: i32 = (CACHE + offset_of!(Cache, lru)) as i32;
pub(crate) const HITS_OFF: i32 = (CACHE + offset_of!(Cache, stats)) as i32;
pub(crate) const CCR_OFF: i32 = (CACHE + offset_of!(Cache, ccr)) as i32;
pub(crate) const DATA_OFF: i32 = (CACHE + offset_of!(Cache, data)) as i32;
pub(crate) const OWNER_OFF: i32 = (CACHE + offset_of!(Cache, owner)) as i32;

/// `owner[rcx]`.
fn owner_rcx() -> x64::Mem {
    x64::Mem {
        base: R::Rbx,
        index: Some((R::Rcx, 4)),
        disp: OWNER_OFF,
    }
}
pub(crate) const USED_OFF: i32 = (RT + offset_of!(Rt, used)) as i32;
pub(crate) const IW_OFF: i32 = (RT + offset_of!(Rt, iw)) as i32;
pub(crate) const REQ_OFF: i32 = (RT + offset_of!(Rt, req)) as i32;
pub(crate) const FLAGS_OFF: i32 = (RT + offset_of!(Rt, flags)) as i32;
pub(crate) const FETCHED_OFF: i32 = (RT + offset_of!(Rt, fetched)) as i32;
pub(crate) const BLK_LO_OFF: i32 = (RT + offset_of!(Rt, blk_lo)) as i32;
pub(crate) const BLK_LEN_OFF: i32 = (RT + offset_of!(Rt, blk_len)) as i32;
pub(crate) const BLK_PC_OFF: i32 = (RT + offset_of!(Rt, blk_pc)) as i32;
pub(crate) const JT_OFF: i32 = (RT + offset_of!(Rt, jt)) as i32;
pub(crate) const TMP0_OFF: i32 = (RT + offset_of!(Rt, tmp0)) as i32;
pub(crate) const LINK_OFF: i32 = (RT + offset_of!(Rt, link)) as i32;
pub(crate) const BOARD_OFF: i32 = (RT + offset_of!(Rt, board)) as i32;

/// Exit codes of generated code.
pub(crate) const EXIT_PC: u32 = 0;
/// A jump wants to be patched to its target (`Rt::link` = its rel32).
pub(crate) const EXIT_LINK: u32 = 1;
/// The word fetched for the instruction at the PC is not the compiled
/// one (`Rt::fetched`; its fetch waits are in `Rt::iw`).
pub(crate) const EXIT_MISFETCH: u32 = 2;
/// The cache-through block's words changed before it ran.
pub(crate) const EXIT_STALE: u32 = 3;
/// A short loop went back to its head (`Rt::link` = the jump).
pub(crate) const EXIT_LOOP: u32 = 4;
/// The block ran an instruction whose delay slot was not the word
/// compiled: retire the block.
pub(crate) const EXIT_CHANGED: u32 = 5;

/// Statistics (tests, tuning).
#[derive(Clone, Copy, Debug, Default)]
pub struct JitStats {
    pub blocks: u64,
    pub bytes: u64,
    pub flushes: u64,
    /// Entries into generated code from the dispatcher.
    pub runs: u64,
    pub links: u64,
    /// Instructions the dispatcher ran with the interpreter.
    pub interpreted: u64,
    pub misfetches: u64,
    pub stale: u64,
    pub loops: u64,
}

/// A table slot as the `ind` routine reads it.
#[repr(C)]
#[derive(Clone, Copy)]
struct Slot {
    key: u64,
    code: u64,
}

/// The routines one board type's code calls (by address).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Helpers {
    pub rd: [u64; 3],
    pub wr: [u64; 3],
    pub bus_wr: [u64; 3],
    pub fetch: u64,
    pub slot: u64,
    pub mac: u64,
    pub fast: Option<FastRam>,
}

/// Addresses of the shared routines in the code memory.
#[derive(Clone, Copy, Default)]
pub(crate) struct Stubs {
    pub enter: u64,
    pub epilogue: u64,
    pub rd: [u64; 3],
    pub wr: [u64; 3],
    pub fchk: u64,
    pub ind: u64,
}

pub struct Jit {
    mem: ExecMem,
    top: usize,
    pub(crate) stubs: Stubs,
    table: Box<[Slot]>,
    /// Per slot: the block's own exit at its entry (to retire it).
    exits: Box<[u64]>,
    /// Retired blocks of a key, to be pointed at its next block.
    retired: HashMap<u64, Vec<u64>>,
    /// Short loops that were not idle, by their jump.
    busy_loops: HashMap<u64, u32>,
    /// Code line contents (line address, bytes) -> id, for `Cache::owner`
    /// (ids are never reused).
    pub(crate) lines: HashMap<(u32, [u8; 16]), u32>,
    pub(crate) next_line_id: u32,
    pub(crate) helpers: Option<Helpers>,
    pub stats: JitStats,
}

// SAFETY: the code memory belongs to the `Jit` alone, and the fast RAM
// address it keeps is only used during a run with that board.
unsafe impl Send for Jit {}

type Enter = unsafe extern "C" fn(*mut Sh7604, *mut u8, u64, u64) -> u64;

/// The key of a block: address, mode, a valid bit.
#[inline]
pub(crate) fn key(pc: u32, mode: u32) -> u64 {
    pc as u64 | (mode as u64) << 32 | 1 << 40
}

#[inline]
fn slot_of(pc: u32) -> usize {
    (((pc >> 1) ^ (pc >> 17)) & ((1 << TABLE_BITS) - 1)) as usize
}

/// What compiled code depends on: code fetched through the cache
/// (region 0 with the cache on) and CCR.ID.
#[inline]
pub(crate) fn mode_of(ccr: u8, pc: u32) -> u32 {
    if pc >> 29 == 0 && ccr & CCR_CE != 0 {
        1 | (ccr & CCR_ID) as u32
    } else {
        0
    }
}

/// Call a helper from a shared routine (rsp is 8 off 16-byte alignment
/// there): the arguments go to the argument registers through r10 / r11.
fn stub_call(a: &mut Asm, helper: u64, arg2: Option<R>, arg3: Option<R>) {
    a.mov_mr(false, m(R::Rbx, USED_OFF), R::R14);
    if let Some(r) = arg3 {
        a.mov_rr(true, R::R11, r);
    }
    if let Some(r) = arg2 {
        a.mov_rr(true, R::R10, r);
    }
    if arg3.is_some() {
        a.mov_rr(true, ARGS[3], R::R11);
    }
    if arg2.is_some() {
        a.mov_rr(true, ARGS[2], R::R10);
    }
    a.mov_rm(true, ARGS[1], m(R::Rbx, BOARD_OFF));
    a.mov_rr(true, ARGS[0], R::Rbx);
    a.alu_ri(Alu::Sub, true, R::Rsp, 40);
    a.mov_ri(R::Rax, helper);
    a.call_r(R::Rax);
    a.alu_ri(Alu::Add, true, R::Rsp, 40);
    take_iw(a);
}

/// The waits a helper left in `Rt::iw` go to ebp.
pub(crate) fn take_iw(a: &mut Asm) {
    a.alu_rm(Alu::Add, false, R::Rbp, m(R::Rbx, IW_OFF));
    a.mov_mi(false, m(R::Rbx, IW_OFF), 0);
}

/// Look `eax`'s line up in the cache: on a hit, touch its LRU bits and
/// go to `found` with r10 = way * 1024, rcx = entry, r8 = entry * 16;
/// on a miss go to `miss`. Clobbers rcx, rdx, r8-r10.
fn cache_lookup(a: &mut Asm, miss: x64::Label, found: x64::Label) {
    a.mov_rr(false, R::Rcx, R::Rax);
    a.shift_ri(Sh::Shr, false, R::Rcx, 4);
    a.alu_ri(Alu::And, false, R::Rcx, 63);
    a.mov_rr(false, R::Rdx, R::Rax);
    a.alu_ri(Alu::And, false, R::Rdx, TAG_MASK as i32);
    a.alu_ri(Alu::Or, false, R::Rdx, 1);
    a.mov_rr(false, R::R8, R::Rcx);
    a.shift_ri(Sh::Shl, false, R::R8, 4);
    a.lea(true, R::R9, mi(R::Rbx, R::R8, TAG_OFF));
    let ways = [a.label(), a.label(), a.label(), a.label()];
    for (w, &l) in ways.iter().enumerate() {
        a.alu_rm(Alu::Cmp, false, R::Rdx, m(R::R9, 4 * w as i32));
        a.jcc(Cc::E, l);
    }
    a.jmp(miss);
    for (w, &l) in ways.iter().enumerate() {
        a.bind(l);
        let (mask, v) = LRU_SET[w];
        let lru = mi(R::Rbx, R::Rcx, LRU_OFF);
        a.alu8_mi(Alu::And, lru, !mask);
        if v != 0 {
            a.alu8_mi(Alu::Or, lru, v);
        }
        a.mov_ri32(R::R10, w as u32 * 1024);
        a.jmp(found);
    }
}

/// Load `size` bytes big-endian from `mem` into eax (zero-extended).
fn load_be(a: &mut Asm, size: u32, mem: x64::Mem) {
    match size {
        1 => a.movzx8_rm(R::Rax, mem),
        2 => {
            a.movzx16_rm(R::Rax, mem);
            a.bswap(R::Rax);
            a.shift_ri(Sh::Shr, false, R::Rax, 16);
        }
        _ => {
            a.mov_rm(false, R::Rax, mem);
            a.bswap(R::Rax);
        }
    }
}

/// Store the low `size` bytes of `v` big-endian to `mem` (clobbers v).
fn store_be(a: &mut Asm, size: u32, mem: x64::Mem, v: R) {
    match size {
        1 => a.mov8_mr(mem, v),
        2 => {
            a.bswap(v);
            a.shift_ri(Sh::Shr, false, v, 16);
            a.mov16_mr(mem, v);
        }
        _ => {
            a.bswap(v);
            a.mov_mr(false, mem, v);
        }
    }
}

impl Jit {
    pub fn new() -> Option<Box<Jit>> {
        let mem = ExecMem::new(CODE_SIZE)?;
        Some(Box::new(Jit {
            mem,
            top: 0,
            stubs: Stubs::default(),
            table: vec![Slot { key: 0, code: 0 }; 1 << TABLE_BITS].into_boxed_slice(),
            exits: vec![0; 1 << TABLE_BITS].into_boxed_slice(),
            retired: HashMap::new(),
            busy_loops: HashMap::new(),
            lines: HashMap::new(),
            next_line_id: 1,
            helpers: None,
            stats: JitStats::default(),
        }))
    }

    /// Use the routines of board type `B` (and its fast RAM); all code
    /// is dropped when they change.
    fn prepare<B: Board>(&mut self, fast: Option<FastRam>) {
        if let Some(h) = &self.helpers
            && h.fetch == fetch_slow::<B> as *const () as u64
            && h.fast == fast
        {
            return;
        }
        let h = Helpers {
            rd: [
                rd8::<B> as *const () as u64,
                rd16::<B> as *const () as u64,
                rd32::<B> as *const () as u64,
            ],
            wr: [
                wr8::<B> as *const () as u64,
                wr16::<B> as *const () as u64,
                wr32::<B> as *const () as u64,
            ],
            bus_wr: [
                bus_wr8::<B> as *const () as u64,
                bus_wr16::<B> as *const () as u64,
                bus_wr32::<B> as *const () as u64,
            ],
            fetch: fetch_slow::<B> as *const () as u64,
            slot: slot_exec::<B> as *const () as u64,
            mac: mac as *const () as u64,
            fast,
        };
        if self.helpers != Some(h) {
            self.helpers = Some(h);
            self.flush();
        }
    }

    /// Drop all code and write the shared routines.
    pub fn flush(&mut self) {
        self.stats.flushes += 1;
        self.table.fill(Slot { key: 0, code: 0 });
        self.retired.clear();
        self.busy_loops.clear();
        self.lines.clear();
        self.top = 0;
        let Some(h) = self.helpers else { return };
        let base = self.mem.base();
        let mut a = Asm::new();
        // enter(chip, board, budget, code) -> exit code
        let mut st = Stubs {
            enter: base,
            ..Default::default()
        };
        for r in SAVED {
            a.push(r);
        }
        a.alu_ri(Alu::Sub, true, R::Rsp, FRAME);
        a.mov_rr(true, R::Rbx, ARGS[0]);
        a.mov_mr(true, m(R::Rbx, BOARD_OFF), ARGS[1]);
        a.alu_rr(Alu::Xor, false, R::R12, R::R12);
        a.mov_rr(false, R::R15, ARGS[2]);
        a.mov_rr(true, R::Rax, ARGS[3]);
        a.mov_rm(false, R::R14, m(R::Rbx, USED_OFF));
        a.mov_rm(true, R::R13, m(R::Rbx, DATA_OFF));
        a.alu_rr(Alu::Xor, false, R::Rbp, R::Rbp);
        a.jmp_r(R::Rax);
        a.align(16);
        st.epilogue = base + a.pos() as u64;
        a.mov_mr(false, m(R::Rbx, USED_OFF), R::R14);
        a.mov_mr(false, m(R::Rbx, IW_OFF), R::Rbp);
        a.alu_mr(Alu::Add, true, m(R::Rbx, HITS_OFF), R::R12);
        a.alu_ri(Alu::Add, true, R::Rsp, FRAME);
        for r in SAVED.iter().rev() {
            a.pop(*r);
        }
        a.ret();
        // Loads: eax = address -> eax.
        for (k, size) in [1u32, 2, 4].into_iter().enumerate() {
            a.align(16);
            st.rd[k] = base + a.pos() as u64;
            let (slow, through, hit, not0) = (a.label(), a.label(), a.label(), a.label());
            if size > 1 {
                a.test_ri(false, R::Rax, size - 1);
                a.jcc(Cc::Ne, slow);
            }
            a.mov_rr(false, R::Rdx, R::Rax);
            a.shift_ri(Sh::Shr, false, R::Rdx, 29);
            a.jcc(Cc::Ne, not0);
            a.test8_mi(m(R::Rbx, CCR_OFF), CCR_CE);
            a.jcc(Cc::E, through);
            cache_lookup(&mut a, slow, hit);
            a.bind(hit);
            a.alu_ri(Alu::Add, true, R::R12, 1);
            a.mov_mi(false, owner_rcx(), 0);
            a.mov_rr(false, R::R11, R::Rax);
            a.alu_ri(Alu::And, false, R::R11, 0x3FF);
            a.alu_rr(Alu::Add, true, R::R10, R::R11);
            load_be(&mut a, size, mi(R::R13, R::R10, 0));
            a.ret();
            a.bind(not0);
            a.alu_ri(Alu::Cmp, false, R::Rdx, 1);
            a.jcc(Cc::Ne, slow);
            a.bind(through);
            if let Some(f) = h.fast {
                a.mov_rr(false, R::Rdx, R::Rax);
                a.alu_ri(Alu::And, false, R::Rdx, 0x1FFF_FFFF);
                a.mov_rr(false, R::Rcx, R::Rdx);
                a.alu_ri(Alu::And, false, R::Rcx, f.area_mask as i32);
                a.alu_ri(Alu::Cmp, false, R::Rcx, f.area_val as i32);
                a.jcc(Cc::Ne, slow);
                a.alu_ri(Alu::And, false, R::Rdx, f.off_mask as i32);
                a.mov_ri(R::R9, f.ptr as u64);
                load_be(&mut a, size, mi(R::R9, R::Rdx, 0));
                let w = f.read_wait[k];
                if w != 0 {
                    a.alu_ri(Alu::Add, false, R::Rbp, w as i32);
                }
                a.ret();
            }
            a.bind(slow);
            stub_call(&mut a, h.rd[k], Some(R::Rax), None);
            a.ret();
        }
        // Stores: eax = address, ecx = value.
        for (k, size) in [1u32, 2, 4].into_iter().enumerate() {
            a.align(16);
            st.wr[k] = base + a.pos() as u64;
            let (slow, board, hit, back) = (a.label(), a.label(), a.label(), a.label());
            let (bslow, r0) = (a.label(), a.label());
            a.alu8_mi(Alu::Or, m(R::Rbx, FLAGS_OFF), crate::F_STORED as u8);
            if size > 1 {
                a.test_ri(false, R::Rax, size - 1);
                a.jcc(Cc::Ne, slow);
            }
            a.mov_rr(false, R::Rdx, R::Rax);
            a.shift_ri(Sh::Shr, false, R::Rdx, 29);
            a.alu_ri(Alu::Cmp, false, R::Rdx, 1);
            a.jcc(Cc::A, slow);
            a.jcc(Cc::E, board);
            // Region 0: a cache hit takes the value too (whatever CCR.CE).
            a.mov_rr(false, R::R11, R::Rcx);
            cache_lookup(&mut a, r0, hit);
            a.bind(hit);
            a.mov_mi(false, owner_rcx(), 0);
            a.mov_rr(false, R::Rdx, R::Rax);
            a.alu_ri(Alu::And, false, R::Rdx, 0x3FF);
            a.alu_rr(Alu::Add, true, R::R10, R::Rdx);
            a.mov_rr(false, R::Rcx, R::R11);
            store_be(&mut a, size, mi(R::R13, R::R10, 0), R::Rcx);
            a.bind(r0);
            a.mov_rr(false, R::Rcx, R::R11);
            // The external write.
            a.bind(board);
            a.mov_rr(false, R::Rdx, R::Rax);
            a.alu_ri(Alu::And, false, R::Rdx, 0x1FFF_FFFF);
            a.mov_rr(false, R::R8, R::Rdx);
            a.alu_rm(Alu::Sub, false, R::R8, m(R::Rbx, BLK_LO_OFF));
            a.alu_rm(Alu::Cmp, false, R::R8, m(R::Rbx, BLK_LEN_OFF));
            a.jcc(Cc::Ae, back);
            a.mov_mi(false, m(R::Rbx, REQ_OFF), 1);
            a.bind(back);
            if let Some(f) = h.fast {
                a.mov_rr(false, R::R8, R::Rdx);
                a.alu_ri(Alu::And, false, R::R8, f.area_mask as i32);
                a.alu_ri(Alu::Cmp, false, R::R8, f.area_val as i32);
                a.jcc(Cc::Ne, bslow);
                a.alu_ri(Alu::And, false, R::Rdx, f.off_mask as i32);
                a.mov_ri(R::R9, f.ptr as u64);
                store_be(&mut a, size, mi(R::R9, R::Rdx, 0), R::Rcx);
                let w = f.write_wait[k];
                if w != 0 {
                    a.alu_ri(Alu::Add, false, R::Rbp, w as i32);
                }
                a.ret();
            }
            a.bind(bslow);
            stub_call(&mut a, h.bus_wr[k], Some(R::Rdx), Some(R::Rcx));
            a.ret();
            a.bind(slow);
            stub_call(&mut a, h.wr[k], Some(R::Rax), Some(R::Rcx));
            a.ret();
        }
        // Fetch check: eax = PC, rdx = the check's `Pool`; eax = 0 when
        // the compiled words are there. A line equal to the pool's
        // snapshot becomes the entry's owner.
        a.align(16);
        st.fchk = base + a.pos() as u64;
        {
            let (slow, hit, bad, noown) = (a.label(), a.label(), a.label(), a.label());
            a.mov_rr(true, R::R11, R::Rdx);
            cache_lookup(&mut a, slow, hit);
            a.bind(hit);
            a.alu_ri(Alu::Add, true, R::R12, 1);
            a.alu_rr(Alu::Add, true, R::R10, R::R8);
            for half in 0..2 {
                a.mov_rm(true, R::Rdx, mi(R::R13, R::R10, 8 * half));
                a.alu_rm(Alu::Xor, true, R::Rdx, m(R::R11, 8 * half));
                a.alu_rm(Alu::And, true, R::Rdx, m(R::R11, 16 + 8 * half));
                a.jcc(Cc::Ne, bad);
            }
            a.mov_rm(false, R::Rax, m(R::R11, 48));
            a.test_rr(false, R::Rax, R::Rax);
            a.jcc(Cc::E, noown);
            for half in 0..2 {
                a.mov_rm(true, R::Rdx, mi(R::R13, R::R10, 8 * half));
                a.alu_rm(Alu::Cmp, true, R::Rdx, m(R::R11, 32 + 8 * half));
                a.jcc(Cc::Ne, noown);
            }
            a.mov_mr(false, owner_rcx(), R::Rax);
            a.alu_rr(Alu::Xor, false, R::Rax, R::Rax);
            a.ret();
            a.bind(noown);
            a.mov_mi(false, owner_rcx(), 0);
            a.alu_rr(Alu::Xor, false, R::Rax, R::Rax);
            a.ret();
            a.bind(bad);
            a.mov_mi(false, owner_rcx(), 0);
            a.mov_rr(false, R::Rdx, R::Rax);
            a.alu_ri(Alu::And, false, R::Rdx, 0xE);
            a.alu_rr(Alu::Add, true, R::R10, R::Rdx);
            load_be(&mut a, 2, mi(R::R13, R::R10, 0));
            a.mov_mr(false, m(R::Rbx, FETCHED_OFF), R::Rax);
            a.mov_ri32(R::Rax, 1);
            a.ret();
            a.bind(slow);
            stub_call(&mut a, h.fetch, Some(R::Rax), Some(R::R11));
            a.ret();
        }
        // Register jumps: eax = target. The block of that address and
        // mode, if there is one; else back to the dispatcher.
        a.align(16);
        st.ind = base + a.pos() as u64;
        {
            let (miss, uncached, have) = (a.label(), a.label(), a.label());
            a.test_ri(false, R::Rax, 1);
            a.jcc(Cc::Ne, miss);
            a.mov_rr(false, R::Rcx, R::Rax);
            a.shift_ri(Sh::Shr, false, R::Rcx, 29);
            a.jcc(Cc::Ne, uncached);
            a.movzx8_rm(R::Rcx, m(R::Rbx, CCR_OFF));
            a.alu_ri(Alu::And, false, R::Rcx, (CCR_CE | CCR_ID) as i32);
            a.test_ri(false, R::Rcx, CCR_CE as u32);
            a.jcc(Cc::Ne, have);
            a.bind(uncached);
            a.alu_rr(Alu::Xor, false, R::Rcx, R::Rcx);
            a.bind(have);
            // key = pc | mode << 32 | 1 << 40
            a.alu_ri(Alu::Or, false, R::Rcx, 0x100);
            a.shift_ri(Sh::Shl, true, R::Rcx, 32);
            a.mov_rr(false, R::Rdx, R::Rax);
            a.alu_rr(Alu::Or, true, R::Rcx, R::Rdx);
            // slot = ((pc >> 1) ^ (pc >> 17)) & mask
            a.mov_rr(false, R::R8, R::Rax);
            a.shift_ri(Sh::Shr, false, R::R8, 1);
            a.mov_rr(false, R::R9, R::Rax);
            a.shift_ri(Sh::Shr, false, R::R9, 17);
            a.alu_rr(Alu::Xor, false, R::R8, R::R9);
            a.alu_ri(Alu::And, false, R::R8, (1 << TABLE_BITS) - 1);
            a.shift_ri(Sh::Shl, true, R::R8, 4);
            a.mov_ri(R::R9, self.table.as_ptr() as u64);
            a.alu_rr(Alu::Add, true, R::R8, R::R9);
            a.alu_rm(Alu::Cmp, true, R::Rcx, m(R::R8, 0));
            a.jcc(Cc::Ne, miss);
            a.mov_rm(true, R::Rcx, m(R::R8, 8));
            a.jmp_r(R::Rcx);
            a.bind(miss);
            a.mov_mr(false, m(R::Rbx, PC_OFF), R::Rax);
            a.mov_ri32(R::Rax, EXIT_PC);
            a.jmp_abs(st.epilogue);
        }
        a.align(16);
        let ext = a.finish();
        for (at, target) in ext {
            let rel = target as i64 - (base as i64 + at as i64 + 4);
            a.buf[at..at + 4].copy_from_slice(&(rel as i32).to_le_bytes());
        }
        self.mem.write(0, &a.buf);
        self.top = a.buf.len();
        self.stubs = st;
    }

    #[inline]
    fn lookup(&self, k: u64) -> Option<u64> {
        let s = &self.table[slot_of(k as u32)];
        (s.key == k).then_some(s.code)
    }

    /// Make the jump whose rel32 is at `site` go straight to `code`.
    fn link(&mut self, site: u64, code: u64) {
        let base = self.mem.base();
        if site < base || site + 4 > base + self.top as u64 {
            return;
        }
        let rel = code as i64 - (site as i64 + 4);
        self.mem
            .write((site - base) as usize, &(rel as i32).to_le_bytes());
        self.stats.links += 1;
    }

    /// Patch the 5 bytes at `at` (a block entry) into `jmp to`.
    fn patch_entry(&mut self, at: u64, to: u64) {
        let base = self.mem.base();
        let rel = to as i64 - (at as i64 + 5);
        let mut b = [0xE9u8, 0, 0, 0, 0];
        b[1..].copy_from_slice(&(rel as i32).to_le_bytes());
        self.mem.write((at - base) as usize, &b);
    }

    /// Retire the block of key `k`: its entry leaves to the dispatcher
    /// until a new block of that key exists.
    fn retire(&mut self, k: u64) {
        let i = slot_of(k as u32);
        if self.table[i].key != k {
            return;
        }
        let code = self.table[i].code;
        let exit = self.exits[i];
        self.patch_entry(code, exit);
        self.retired.entry(k).or_default().push(code);
        self.table[i] = Slot { key: 0, code: 0 };
    }

    /// Place an assembled block (assembled for `at` = `next_at()`);
    /// returns its address.
    pub(crate) fn place(&mut self, k: u64, a: &mut Asm, at: u64, entry_exit: usize) -> u64 {
        debug_assert_eq!(at, self.mem.base() + self.top as u64);
        let ext = a.finish();
        for (p, target) in ext {
            let rel = target as i64 - (at as i64 + p as i64 + 4);
            a.buf[p..p + 4].copy_from_slice(&(rel as i32).to_le_bytes());
        }
        assert!(a.buf.len() < BLOCK_ROOM, "block too large");
        self.mem.write(self.top, &a.buf);
        self.top = (self.top + a.buf.len()).next_multiple_of(16);
        self.stats.blocks += 1;
        self.stats.bytes += a.buf.len() as u64;
        let i = slot_of(k as u32);
        self.table[i] = Slot { key: k, code: at };
        self.exits[i] = at + entry_exit as u64;
        if let Some(old) = self.retired.remove(&k) {
            for o in old {
                self.patch_entry(o, at);
            }
        }
        at
    }

    /// The id of a code line's contents (0 when the ids ran out).
    pub(crate) fn line_id(&mut self, line: u32, bytes: [u8; 16]) -> u32 {
        if let Some(&id) = self.lines.get(&(line, bytes)) {
            return id;
        }
        if self.next_line_id == u32::MAX {
            return 0;
        }
        let id = self.next_line_id;
        self.next_line_id += 1;
        self.lines.insert((line, bytes), id);
        id
    }

    /// The address the next block is placed at, after making room.
    pub(crate) fn next_at(&mut self) -> u64 {
        if self.top + BLOCK_ROOM > self.mem.size() {
            self.flush();
        }
        self.mem.base() + self.top as u64
    }
}

// ---- the dispatcher --------------------------------------------------------

impl Sh7604 {
    /// After a helper's access: the board's waits go to the instruction;
    /// when the interrupt the chip presents changed, the block leaves
    /// after this instruction (the dispatcher presents it again).
    /// Before a helper's access: the division-unit waits gathered so far
    /// in this instruction (`extra` restarts with each instruction).
    #[inline]
    pub(crate) fn slow_begin(&mut self) -> u32 {
        if self.rt.extra_at != self.rt.used {
            self.rt.extra = 0;
            self.rt.extra_at = self.rt.used;
        }
        self.rt.extra
    }

    #[inline]
    pub(crate) fn after_slow(&mut self, b: &mut impl Board, extra0: u32) {
        self.rt.iw += b.take_wait() + (self.rt.extra - extra0);
        let (level, src) = self.pending(b);
        let v = match src {
            Src::Irl => None,
            Src::OnChip(v) | Src::Ext(v) => Some(v),
        };
        if level != self.cpu.irq_level || v != self.cpu.irq_vector {
            self.rt.req = 1;
        }
    }

    /// `run` with compiled blocks; false = no code memory could be had
    /// (the caller interprets).
    pub(crate) fn run_jit<B: Board>(&mut self, b: &mut B, budget: u32) -> bool {
        let fast = b.fast_ram();
        if self.jit.is_none() {
            self.jit = Jit::new();
            if self.jit.is_none() {
                self.jit_on = false;
                return false;
            }
        }
        let mut jit = self.jit.take().expect("jit");
        jit.prepare::<B>(fast);
        // A jump waiting to be patched to the block of a key.
        let mut link: Option<(u64, u64, u64)> = None;
        while self.rt.used < budget {
            let pc = self.cpu.pc;
            let (take, src) = self.present(b);
            let k = key(pc, mode_of(self.cache.ccr, pc));
            let code = if take || self.cpu.sleeping || pc & 1 != 0 {
                None
            } else {
                match jit.lookup(k) {
                    Some(c) => Some(c),
                    None => emit::compile(&mut jit, self, b, pc, k),
                }
            };
            if let Some((site, lk, fl)) = link.take()
                && let Some(c) = code
                && lk == k
                && fl == jit.stats.flushes
            {
                jit.link(site, c);
            }
            let Some(code) = code else {
                // The interpreter's step.
                jit.stats.interpreted += 1;
                self.rt.extra = 0;
                let c = self.cpu_step(b, take, src);
                self.rt.used += c + std::mem::take(&mut self.rt.extra) + b.take_wait();
                if self.cpu.sleeping {
                    break;
                }
                self.after_branch(pc, budget);
                continue;
            };
            self.rt.req = 0;
            self.rt.iw = 0;
            self.rt.extra = 0;
            self.rt.extra_at = self.rt.used;
            self.rt.link = 0;
            jit.stats.runs += 1;
            let me: *mut Sh7604 = self;
            // SAFETY: `enter` is the routine `flush` wrote.
            let f: Enter = unsafe { std::mem::transmute(jit.stubs.enter) };
            // SAFETY: the code was compiled with `B`'s helpers and fast
            // RAM (`prepare` drops it when they change).
            let r = unsafe { f(me, b as *mut B as *mut u8, budget as u64, code) } as u32;
            let flushes = jit.stats.flushes;
            match r {
                EXIT_LINK => {
                    let to = self.cpu.pc;
                    link = Some((self.rt.link, key(to, mode_of(self.cache.ccr, to)), flushes));
                }
                EXIT_MISFETCH => {
                    // Finish the instruction with the word really fetched.
                    jit.stats.misfetches += 1;
                    let at = self.cpu.pc;
                    let op = self.rt.fetched as u16;
                    let bp = self.rt.blk_pc;
                    jit.retire(key(bp, mode_of(self.cache.ccr, bp)));
                    // (The fetch had no division-unit waits.)
                    self.rt.extra = 0;
                    self.cpu.pc = at.wrapping_add(2);
                    let c = self.exec(b, op, at, false);
                    self.rt.used += c
                        + std::mem::take(&mut self.rt.iw)
                        + std::mem::take(&mut self.rt.extra)
                        + b.take_wait();
                    if self.cpu.sleeping {
                        break;
                    }
                    self.after_branch(at, budget);
                }
                EXIT_STALE | EXIT_CHANGED => {
                    jit.stats.stale += 1;
                    let bp = self.rt.blk_pc;
                    jit.retire(key(bp, mode_of(self.cache.ccr, bp)));
                }
                EXIT_LOOP => {
                    jit.stats.loops += 1;
                    let site = self.rt.link;
                    let skipped = self.idle_skipped;
                    let used = self.rt.used;
                    if self.skip_idle {
                        self.loop_head(budget);
                    }
                    if self.idle_skipped == skipped && used < budget {
                        // Not idle (this time): after a while the loop
                        // jumps to itself directly.
                        let n = jit.busy_loops.entry(site).or_insert(0);
                        *n += 1;
                        if *n >= 64 {
                            let pc = self.cpu.pc;
                            if let Some(c) = jit.lookup(key(pc, mode_of(self.cache.ccr, pc))) {
                                jit.link(site, c);
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        self.jit = Some(jit);
        true
    }
}

// ---- helpers called by generated code ---------------------------------------

macro_rules! rd_helper {
    ($name:ident, $f:ident) => {
        unsafe extern "C" fn $name<B: Board>(chip: *mut Sh7604, b: *mut u8, a: u32) -> u64 {
            // SAFETY: called by generated code with the pointers `run_jit`
            // passed.
            let (c, b) = unsafe { (&mut *chip, &mut *(b as *mut B)) };
            let e0 = c.slow_begin();
            let v = c.$f(b, a) as u64;
            c.after_slow(b, e0);
            v
        }
    };
}
rd_helper!(rd8, rd8);
rd_helper!(rd16, rd16);
rd_helper!(rd32, rd32);

macro_rules! wr_helper {
    ($name:ident, $f:ident, $t:ty) => {
        unsafe extern "C" fn $name<B: Board>(chip: *mut Sh7604, b: *mut u8, a: u32, v: u32) -> u64 {
            // SAFETY: as for the reads.
            let (c, b) = unsafe { (&mut *chip, &mut *(b as *mut B)) };
            let ccr = c.cache.ccr;
            let e0 = c.slow_begin();
            c.$f(b, a, v as $t);
            // A store into the running cache-through block, or a new CCR
            // (the blocks' mode): leave after this instruction.
            if (a >> 29 <= 1 && (a & 0x1FFF_FFFF).wrapping_sub(c.rt.blk_lo) < c.rt.blk_len)
                || c.cache.ccr != ccr
            {
                c.rt.req = 1;
            }
            c.after_slow(b, e0);
            0
        }
    };
}
wr_helper!(wr8, wr8, u8);
wr_helper!(wr16, wr16, u16);
wr_helper!(wr32, wr32, u32);

macro_rules! bus_wr_helper {
    ($name:ident, $f:ident, $t:ty) => {
        /// The external part of a store (the cache part was done inline).
        unsafe extern "C" fn $name<B: Board>(chip: *mut Sh7604, b: *mut u8, p: u32, v: u32) -> u64 {
            // SAFETY: as for the reads.
            let (c, b) = unsafe { (&mut *chip, &mut *(b as *mut B)) };
            let e0 = c.slow_begin();
            b.$f(p, v as $t);
            c.after_slow(b, e0);
            0
        }
    };
}
bus_wr_helper!(bus_wr8, write8, u8);
bus_wr_helper!(bus_wr16, write16, u16);
bus_wr_helper!(bus_wr32, write32, u32);

/// What a fetch check compares (in the block, after its code): the
/// words compiled (16 bytes at their offsets in the line) and their
/// mask, the whole line as compiled and its content id (0 = unknown).
pub(crate) const POOL: usize = 52;

/// An instruction fetch the inline check could not serve (a miss): the
/// interpreter's fetch, then the line (or the word) compared with the
/// pool. 1 = differs.
unsafe extern "C" fn fetch_slow<B: Board>(
    chip: *mut Sh7604,
    b: *mut u8,
    pc: u32,
    exp: *const u8,
) -> u64 {
    // SAFETY: as for the reads; `exp` points at a pool in the block.
    let (c, b, exp) = unsafe {
        (
            &mut *chip,
            &mut *(b as *mut B),
            std::slice::from_raw_parts(exp, POOL),
        )
    };
    let e0 = c.slow_begin();
    let op = c.fetch16(b, pc);
    c.rt.fetched = op as u32;
    c.after_slow(b, e0);
    let same = match c.cache.find(pc) {
        Some(w) => {
            let e = (pc as usize >> 4) & 63;
            let base = w * 1024 + e * 16;
            let line = &c.cache.data[base..base + 16];
            let same = (0..16).all(|i| (line[i] ^ exp[i]) & exp[16 + i] == 0);
            let cid = u32::from_le_bytes([exp[48], exp[49], exp[50], exp[51]]);
            if same && cid != 0 && line == &exp[32..48] {
                c.cache.owner[e] = cid;
            }
            same
        }
        None => {
            let o = pc as usize & 0xE;
            let e = u16::from_be_bytes([exp[o], exp[o + 1]]);
            let mk = u16::from_be_bytes([exp[16 + o], exp[17 + o]]);
            (op ^ e) & mk == 0
        }
    };
    (!same) as u64
}

/// A delay slot whose fetched word (`Rt::fetched`) is not the compiled
/// one: the interpreter runs it; its states go to the instruction.
unsafe extern "C" fn slot_exec<B: Board>(
    chip: *mut Sh7604,
    b: *mut u8,
    slot: u32,
    target: u32,
) -> u64 {
    // SAFETY: as for the reads.
    let (c, b) = unsafe { (&mut *chip, &mut *(b as *mut B)) };
    let op = c.rt.fetched as u16;
    let e0 = c.slow_begin();
    let cy = c.exec_slot(b, op, slot, target);
    c.rt.iw += cy;
    c.after_slow(b, e0);
    0
}

/// MAC.L (`word` = 0, 32-bit operands) / MAC.W (16-bit operands): `a`
/// from @Rm, `b` from @Rn.
unsafe extern "C" fn mac(chip: *mut Sh7604, a: u32, b: u32, word: u32) -> u64 {
    // SAFETY: called by generated code with the chip.
    let c = unsafe { &mut *chip };
    if word != 0 {
        c.mac_w(a as u16 as i16 as i64, b as u16 as i16 as i64);
    } else {
        c.mac_l(a as i32 as i64, b as i32 as i64);
    }
    0
}
