//! The SCU's DSP: the fixed-point geometry co-processor inside the
//! Saturn's System Control Unit.
//!
//! Written from Sega's SCU User's Manual (chapter 3.3 "DSP control
//! port", chapter 4 "DSP control" and its instruction pages) and the
//! SCU DSP assembler manual (its sample programs pin down the
//! timing of the ALU result inside one instruction).
//!
//! Machine model:
//! - program RAM: 256 x 32-bit instructions, 8-bit program counter;
//! - data RAM: 4 banks x 64 words, one 6-bit address counter (CT0-3)
//!   per bank;
//! - RX / RY: the multiplier inputs; the multiplier is a pure
//!   function of them (32 x 32 signed, the low 48 bits kept);
//! - P (PH:PL) and A (ACH:ACL): 48-bit registers; the ALU reads ACL /
//!   PL (or all 48 bits for AD2) and keeps its result in a 48-bit
//!   output latch (ALU, read as ALL / ALH on the D1 bus);
//! - RA0 / WA0: external read / write addresses in longword units;
//! - LOP (12 bits) / TOP (8 bits): loop counter and loop address.
//!
//! One `run` step executes one instruction. Every source of an
//! instruction is read from the state before it, except the ALU
//! result: the manual's sample programs (`AD2 MOV ALU,A`,
//! `AD2 MOV ALL,MC2`) store the sum computed by the same instruction,
//! so the ALU operation happens first and `MOV ALU,A` / ALL / ALH see
//! its result.
//!
//! Choices where the manual is silent are marked "Choice:".

use aruan_snap::{Reader, Result, Writer};
use std::cell::Cell;
use std::fmt::Write as _;

/// The DSP's view of the bus for its DMA (addresses are SCU A/B-bus /
/// work-RAM-high physical addresses as the DSP DMA instructions
/// produce them: RA0/WA0 hold address >> 2).
pub trait DspBus {
    fn read32(&mut self, addr: u32) -> u32;
    fn write32(&mut self, addr: u32, v: u32);
    /// A 16-bit write (B-bus DMA writes go out in halves). The default
    /// merges into the longword, which is right for memory.
    fn write16(&mut self, addr: u32, v: u16) {
        let a = addr & !3;
        let old = self.read32(a);
        let new = if addr & 2 == 0 {
            (old & 0xFFFF) | (v as u32) << 16
        } else {
            (old & 0xFFFF_0000) | v as u32
        };
        self.write32(a, new);
    }
}

/// Whether a D0-bus address is on the B-bus (SCSP, VDP1, VDP2): DSP
/// writes there go out as two 16-bit halves.
fn is_bbus(addr: u32) -> bool {
    (0x05A0_0000..0x05FE_0000).contains(&(addr & 0x07FF_FFFF))
}

const MASK48: u64 = (1 << 48) - 1;
/// The SCU's external address space is 27 bits wide.
const ADDR_MASK: u32 = 0x07FF_FFFC;
const STATE_VERSION: u32 = 1;

/// The DMA instruction's 3-bit addition field: the "address add" numbers
/// of the SCU manual (DMA0-DMA64), counted in 16-bit units ("written at
/// intervals of 16X"): DMA2 steps one longword. Sonic R moves its vertex
/// tables with DMA2 and reads them back packed; stepping DMA2 by two
/// longwords left every other output word at 0 (its streaked 3D).
const DMA_ADD: [u32; 8] = [0, 1, 2, 4, 8, 16, 32, 64];

// Program control port (PPAF) bits.
const PPAF_PR: u32 = 1 << 26;
const PPAF_EP: u32 = 1 << 25;
const PPAF_T0: u32 = 1 << 23;
const PPAF_S: u32 = 1 << 22;
const PPAF_Z: u32 = 1 << 21;
const PPAF_C: u32 = 1 << 20;
const PPAF_V: u32 = 1 << 19;
const PPAF_E: u32 = 1 << 18;
const PPAF_ES: u32 = 1 << 17;
const PPAF_EX: u32 = 1 << 16;
const PPAF_LE: u32 = 1 << 15;

// Condition field (instruction bits 25-19, shifted down): bit 6 =
// conditional, bit 5 = "flag set" sense, bits 3-0 select T0 / C / S /
// Z. With the set sense the condition holds when ANY selected flag is
// 1 (ZS = Z or S); with the clear sense when ALL selected flags are 0
// (NZS = neither).
const COND_ON: u32 = 0x40;
const COND_SET: u32 = 0x20;
const COND_Z: u32 = 0x01;
const COND_S: u32 = 0x02;
const COND_C: u32 = 0x04;
const COND_T0: u32 = 0x08;

/// Which memory a running D0-bus DMA owns.
const DMA_PROGRAM: u8 = 4;

#[inline]
fn sext32_48(v: u32) -> u64 {
    (v as i32 as i64 as u64) & MASK48
}

#[inline]
fn sign_bit_48(v: u64) -> bool {
    v & (1 << 47) != 0
}

/// Sign-extends the low `bits` bits of `v`.
#[inline]
fn sext(v: u32, bits: u32) -> u32 {
    let s = 32 - bits;
    (((v << s) as i32) >> s) as u32
}

#[derive(Clone)]
pub struct ScuDsp {
    prog: [u32; 256],
    data: [[u32; 64]; 4],
    pc: u8,
    /// EX: program executing.
    ex: bool,
    /// Paused by EP (only meaningful while EX is set).
    paused: bool,
    /// ES written while stopped: one instruction to execute.
    step_pending: bool,
    flag_s: bool,
    flag_z: bool,
    flag_c: bool,
    /// V and E clear when PPAF is read (`read_ppaf` takes `&self`).
    flag_v: Cell<bool>,
    flag_e: Cell<bool>,
    ct: [u8; 4],
    rx: u32,
    ry: u32,
    p: u64,
    a: u64,
    alu: u64,
    ra0: u32,
    wa0: u32,
    lop: u16,
    top: u8,
    /// LPS armed: the instruction at PC repeats until LOP runs out.
    lps: bool,
    /// Jump target taking effect after the next (prefetched)
    /// instruction.
    delayed: Option<u8>,
    /// Steps T0 stays set for the D0-bus DMA in flight.
    t0_left: u32,
    /// Memory the DMA in flight owns: data bank 0-3 or `DMA_PROGRAM`.
    dma_mem: u8,
    /// TN0, the transfer word count (kept for status / debugging).
    tn0: u16,
    /// Host data RAM port address (PDA): bank in bits 7-6.
    host_ra: u8,
}

impl Default for ScuDsp {
    fn default() -> Self {
        Self::new()
    }
}

impl ScuDsp {
    pub fn new() -> ScuDsp {
        ScuDsp {
            prog: [0; 256],
            data: [[0; 64]; 4],
            pc: 0,
            ex: false,
            paused: false,
            step_pending: false,
            flag_s: false,
            flag_z: false,
            flag_c: false,
            flag_v: Cell::new(false),
            flag_e: Cell::new(false),
            ct: [0; 4],
            rx: 0,
            ry: 0,
            p: 0,
            a: 0,
            alu: 0,
            ra0: 0,
            wa0: 0,
            lop: 0,
            top: 0,
            lps: false,
            delayed: None,
            t0_left: 0,
            dma_mem: 0,
            tn0: 0,
            host_ra: 0,
        }
    }

    /// Program control port write (SCU 0x80).
    ///
    /// Choice: a write carrying EP or PR only pauses / resumes and
    /// leaves EX alone (otherwise a lone EP / PR write, whose EX bit
    /// reads 0, would stop the program it means to pause). LE loads
    /// the program address when the DSP was stopped BEFORE this write,
    /// so `LE | EX | addr` in one write loads and starts.
    pub fn write_ppaf(&mut self, v: u32) {
        if v & (PPAF_EP | PPAF_PR) != 0 {
            if self.ex {
                if v & PPAF_EP != 0 {
                    self.paused = true;
                } else if self.paused {
                    self.paused = false;
                }
            }
            return;
        }
        let was_running = self.ex;
        if v & PPAF_LE != 0 && !was_running {
            self.pc = v as u8;
        }
        if v & PPAF_EX != 0 {
            self.ex = true;
        } else {
            self.ex = false;
            self.paused = false;
            if v & PPAF_ES != 0 && !was_running {
                self.step_pending = true;
            }
        }
    }

    /// Program control port read: T0, S, Z, C, V, E, EX and the
    /// program counter. Reading clears V and E, as the manual says.
    pub fn read_ppaf(&self) -> u32 {
        let v = self.peek_ppaf();
        self.flag_v.set(false);
        self.flag_e.set(false);
        v
    }

    /// `read_ppaf` without its side effects (debuggers, tests).
    pub fn peek_ppaf(&self) -> u32 {
        let mut v = self.pc as u32;
        let bits = [
            (self.ex, PPAF_EX),
            (self.flag_e.get(), PPAF_E),
            (self.flag_v.get(), PPAF_V),
            (self.flag_c, PPAF_C),
            (self.flag_z, PPAF_Z),
            (self.flag_s, PPAF_S),
            (self.t0_left > 0, PPAF_T0),
        ];
        for (on, bit) in bits {
            if on {
                v |= bit;
            }
        }
        v
    }

    /// Program RAM data port (0x84): stores at the program address and
    /// advances it. Write-protected while the program executes.
    pub fn write_ppd(&mut self, v: u32) {
        if self.ex {
            return;
        }
        self.prog[self.pc as usize] = v;
        self.pc = self.pc.wrapping_add(1);
    }

    /// Data RAM address port (0x88): bank in bits 7-6, word in 5-0.
    /// Write-protected while the program executes.
    pub fn write_pda(&mut self, v: u32) {
        if self.ex {
            return;
        }
        self.host_ra = v as u8;
    }

    /// Data RAM data port (0x8C), write. Ignored while the program
    /// executes (the manual forbids the access then).
    pub fn write_pdd(&mut self, v: u32) {
        if self.ex {
            return;
        }
        let (b, i) = self.host_slot();
        self.data[b][i] = v;
        self.host_ra = self.host_ra.wrapping_add(1);
    }

    /// Data RAM data port (0x8C), read.
    ///
    /// Choice: the port address is one 8-bit counter, so a run of
    /// accesses carries from the last word of a bank into the next
    /// bank. Reads while executing return the word without advancing.
    pub fn read_pdd(&mut self) -> u32 {
        let (b, i) = self.host_slot();
        let v = self.data[b][i];
        if !self.ex {
            self.host_ra = self.host_ra.wrapping_add(1);
        }
        v
    }

    fn host_slot(&self) -> (usize, usize) {
        ((self.host_ra >> 6) as usize, (self.host_ra & 63) as usize)
    }

    pub fn running(&self) -> bool {
        self.ex
    }

    /// True while the D0-bus DMA keeps T0 set.
    pub fn dma_busy(&self) -> bool {
        self.t0_left > 0
    }

    /// Runs up to `cycles` DSP steps, one instruction per step.
    /// Returns true when ENDI ended the program during this call (the
    /// SCU "DSP end" interrupt).
    ///
    /// Choice (the manual gives no cycle counts): a DMA instruction
    /// moves all its words at once, then keeps T0 set for one step per
    /// longword (TN0 steps). While T0 is set, an instruction waits
    /// (its step passes without executing it) when it is another DMA
    /// or touches what the transfer owns: the data RAM bank (any M /
    /// MC access or a write to that bank's CT) and the external
    /// address registers RA0 / WA0. A program-RAM transfer stalls only
    /// DMA. T0 also counts down while the program is stopped ("the
    /// transfer continues until it completes regardless of END").
    pub fn run(&mut self, cycles: u32, bus: &mut dyn DspBus) -> bool {
        let mut ended = false;
        for _ in 0..cycles {
            let execute = (self.ex && !self.paused) || self.step_pending;
            if !execute {
                if self.t0_left == 0 {
                    break;
                }
                self.t0_left -= 1;
                continue;
            }
            self.step_pending = false;
            if self.step(bus) {
                ended = true;
            }
        }
        ended
    }

    /// One step: fetch, (maybe) execute, count the DMA down.
    fn step(&mut self, bus: &mut dyn DspBus) -> bool {
        let busy = self.t0_left > 0;
        let instr = self.prog[self.pc as usize];
        let mut ended = false;
        if !(busy && self.waits_for_dma(instr)) {
            // LPS: the instruction repeats in place while LOP counts
            // down, so it runs LOP + 1 times in all.
            if self.lps {
                if self.lop != 0 {
                    self.lop -= 1;
                } else {
                    self.lps = false;
                    self.pc = self.pc.wrapping_add(1);
                }
            } else {
                self.pc = self.pc.wrapping_add(1);
            }
            let jump = self.delayed.take();
            ended = self.execute(instr, bus);
            // A jump pending into an END is dropped: the program stops
            // at the address after the END.
            if let Some(target) = jump
                && !is_end(instr)
            {
                self.pc = target;
            }
        }
        if busy {
            self.t0_left -= 1;
        }
        ended
    }

    fn execute(&mut self, instr: u32, bus: &mut dyn DspBus) -> bool {
        match instr >> 30 {
            0 => self.operation(instr),
            1 => {} // Choice: the unassigned class 01 does nothing.
            2 => self.load_immediate(instr),
            _ => match (instr >> 28) & 3 {
                0 => self.dma(instr, bus),
                1 => {
                    if self.condition((instr >> 19) & 0x7F) {
                        self.delayed = Some(instr as u8);
                    }
                }
                2 => {
                    if instr & (1 << 27) != 0 {
                        self.lps = true;
                    } else if self.lop != 0 {
                        // BTM. Choice: it changes the program address
                        // like JMP does, so the prefetched instruction
                        // after it runs too (the manual's JMP note).
                        self.lop -= 1;
                        self.delayed = Some(self.top);
                    }
                }
                _ => {
                    self.ex = false;
                    self.paused = false;
                    self.lps = false;
                    self.delayed = None;
                    if instr & (1 << 27) != 0 {
                        self.flag_e.set(true);
                        return true;
                    }
                }
            },
        }
        false
    }

    fn condition(&self, c: u32) -> bool {
        if c & COND_ON == 0 {
            return true;
        }
        let mut state = 0;
        if self.flag_z {
            state |= COND_Z;
        }
        if self.flag_s {
            state |= COND_S;
        }
        if self.flag_c {
            state |= COND_C;
        }
        if self.t0_left > 0 {
            state |= COND_T0;
        }
        let sel = c & 0x0F;
        if c & COND_SET != 0 {
            state & sel != 0
        } else {
            state & sel == 0
        }
    }

    /// Whether `instr` must wait for the DMA in flight (see `run`).
    fn waits_for_dma(&self, instr: u32) -> bool {
        if instr >> 28 == 0xC {
            return true;
        }
        if self.dma_mem == DMA_PROGRAM {
            return false;
        }
        let bank = self.dma_mem as u32;
        match instr >> 30 {
            0 => {
                let xop = (instr >> 23) & 7;
                let yop = (instr >> 17) & 7;
                let xs = (instr >> 20) & 3;
                let ys = (instr >> 14) & 3;
                let x_reads = xop & 4 != 0 || xop & 3 == 3;
                let y_reads = yop & 4 != 0 || yop & 3 == 3;
                if (x_reads && xs == bank) || (y_reads && ys == bank) {
                    return true;
                }
                let d1 = (instr >> 12) & 3;
                if d1 == 1 || d1 == 3 {
                    let dst = (instr >> 8) & 0xF;
                    if dst == bank || dst == 12 + bank || dst == 6 || dst == 7 {
                        return true;
                    }
                    let src = instr & 0xF;
                    if d1 == 3 && src < 8 && src & 3 == bank {
                        return true;
                    }
                }
                false
            }
            2 => {
                let dst = (instr >> 26) & 0xF;
                dst == bank || dst == 6 || dst == 7
            }
            _ => false,
        }
    }

    /// Reads data RAM through an X / Y / D1 source code (bit 2 = MC,
    /// increment), at the counter values from the start of the
    /// instruction.
    fn read_source(&self, s: u32, ct: &[u8; 4], inc: &mut [bool; 4]) -> u32 {
        let b = (s & 3) as usize;
        if s & 4 != 0 {
            inc[b] = true;
        }
        self.data[b][ct[b] as usize]
    }

    /// Stores into a D1 / MVI destination (codes 0-11 and the CT
    /// codes; PC is MVI's own business).
    fn write_dest(
        &mut self,
        d: u32,
        v: u32,
        ct: &[u8; 4],
        inc: &mut [bool; 4],
        ct_set: &mut [bool; 4],
    ) {
        match d {
            0..=3 => {
                let b = d as usize;
                self.data[b][ct[b] as usize] = v;
                inc[b] = true;
            }
            4 => self.rx = v,
            // Choice: PL written through D1 / MVI sign-extends into PH
            // like `MOV [s],P` does.
            5 => self.p = sext32_48(v),
            6 => self.ra0 = v,
            7 => self.wa0 = v,
            10 => self.lop = (v & 0xFFF) as u16,
            11 => self.top = v as u8,
            12..=15 => {
                let b = (d - 12) as usize;
                self.ct[b] = (v & 63) as u8;
                ct_set[b] = true;
            }
            _ => {} // 8 / 9: unused.
        }
    }

    /// Applies the counter increments of one instruction: once per
    /// bank however many MC accesses it made. Choice: an explicit CT
    /// write in the same instruction wins over the increment.
    fn bump_counters(&mut self, inc: [bool; 4], ct_set: [bool; 4]) {
        for b in 0..4 {
            if inc[b] && !ct_set[b] {
                self.ct[b] = (self.ct[b] + 1) & 63;
            }
        }
    }

    fn set_logic_flags(&mut self, r: u32) {
        self.flag_s = r & 0x8000_0000 != 0;
        self.flag_z = r == 0;
    }

    /// The ALU part. Returns the new 48-bit ALU latch, or `None` for
    /// NOP (latch and flags unchanged).
    ///
    /// Choice: the 32-bit operations pass ACH through as the upper 16
    /// bits of the latch ("normal calculation is executed in 32 bit").
    /// V is sticky: set by ADD / SUB / AD2 overflow, cleared only by
    /// reading PPAF ("this flag is reset by reading"). The C flag of
    /// SUB is the borrow. Unassigned ALU codes (7, 12-14) act as NOP.
    fn alu_op(&mut self, op: u32) -> Option<u64> {
        let acl = self.a as u32;
        let pl = self.p as u32;
        let r32 = match op {
            1 => {
                self.flag_c = false;
                acl & pl
            }
            2 => {
                self.flag_c = false;
                acl | pl
            }
            3 => {
                self.flag_c = false;
                acl ^ pl
            }
            4 => {
                let (r, c) = acl.overflowing_add(pl);
                self.flag_c = c;
                if (acl ^ r) & (pl ^ r) & 0x8000_0000 != 0 {
                    self.flag_v.set(true);
                }
                r
            }
            5 => {
                let r = acl.wrapping_sub(pl);
                self.flag_c = acl < pl;
                if (acl ^ pl) & (acl ^ r) & 0x8000_0000 != 0 {
                    self.flag_v.set(true);
                }
                r
            }
            6 => {
                let sum = self.a + self.p;
                let r = sum & MASK48;
                self.flag_c = sum >> 48 != 0;
                if sign_bit_48((self.a ^ r) & (self.p ^ r)) {
                    self.flag_v.set(true);
                }
                self.flag_s = sign_bit_48(r);
                self.flag_z = r == 0;
                return Some(r);
            }
            8 => {
                self.flag_c = acl & 1 != 0;
                ((acl as i32) >> 1) as u32
            }
            9 => {
                self.flag_c = acl & 1 != 0;
                acl.rotate_right(1)
            }
            10 => {
                self.flag_c = acl & 0x8000_0000 != 0;
                acl << 1
            }
            11 => {
                self.flag_c = acl & 0x8000_0000 != 0;
                acl.rotate_left(1)
            }
            15 => {
                self.flag_c = acl & (1 << 24) != 0;
                acl.rotate_left(8)
            }
            _ => return None,
        };
        self.set_logic_flags(r32);
        Some((self.a & 0xFFFF_0000_0000) | r32 as u64)
    }

    /// Operation command: ALU, X-bus, Y-bus and D1-bus in parallel.
    fn operation(&mut self, instr: u32) {
        let ct = self.ct;
        let mut inc = [false; 4];
        let mut ct_set = [false; 4];

        // Sources, all from the state before the instruction.
        let xop = (instr >> 23) & 7;
        let yop = (instr >> 17) & 7;
        let x_reads = xop & 4 != 0 || xop & 3 == 3;
        let y_reads = yop & 4 != 0 || yop & 3 == 3;
        let xv = if x_reads {
            self.read_source((instr >> 20) & 7, &ct, &mut inc)
        } else {
            0
        };
        let yv = if y_reads {
            self.read_source((instr >> 14) & 7, &ct, &mut inc)
        } else {
            0
        };
        let product = ((self.rx as i32 as i64).wrapping_mul(self.ry as i32 as i64) as u64) & MASK48;
        let d1 = (instr >> 12) & 3;
        let d1_src = instr & 0xF;
        let d1_ram = if d1 == 3 && d1_src < 8 {
            Some(self.read_source(d1_src, &ct, &mut inc))
        } else {
            None
        };

        // ALU, whose result the same instruction can move.
        if let Some(r) = self.alu_op((instr >> 26) & 0xF) {
            self.alu = r;
        }

        // X bus: bit 2 = MOV [s],X; low bits 2 = MOV MUL,P, 3 = MOV [s],P.
        if xop & 4 != 0 {
            self.rx = xv;
        }
        match xop & 3 {
            2 => self.p = product,
            3 => self.p = sext32_48(xv),
            _ => {}
        }
        // Y bus: bit 2 = MOV [s],Y; low bits 1 = CLR A, 2 = MOV ALU,A,
        // 3 = MOV [s],A.
        if yop & 4 != 0 {
            self.ry = yv;
        }
        match yop & 3 {
            1 => self.a = 0,
            2 => self.a = self.alu,
            3 => self.a = sext32_48(yv),
            _ => {}
        }

        // D1 bus: 1 = MOV SImm,[d], 3 = MOV [s],[d]. The manual's
        // table prints 01 for both; 11 is the one left for [s],[d].
        // Choice: code 10 does nothing, unused sources read 0. A D1
        // write to RX / PL lands after the X bus (D1 wins).
        let d1_value = match d1 {
            1 => Some(sext(instr & 0xFF, 8)),
            3 => Some(match d1_src {
                0..=7 => d1_ram.unwrap_or(0),
                9 => self.alu as u32,
                10 => (self.alu >> 16) as u32,
                _ => 0,
            }),
            _ => None,
        };
        if let Some(v) = d1_value {
            self.write_dest((instr >> 8) & 0xF, v, &ct, &mut inc, &mut ct_set);
        }
        self.bump_counters(inc, ct_set);
    }

    /// MVI: 25-bit signed immediate, or 19-bit with a condition.
    /// Destination 12 = PC: the current program address (the one after
    /// the MVI) goes to TOP and the jump takes effect after the
    /// prefetched instruction, which therefore runs "twice, before and
    /// after the subroutine".
    fn load_immediate(&mut self, instr: u32) {
        let (ok, imm) = if instr & (1 << 25) == 0 {
            (true, sext(instr & 0x1FF_FFFF, 25))
        } else {
            (
                self.condition((instr >> 19) & 0x7F),
                sext(instr & 0x7_FFFF, 19),
            )
        };
        if !ok {
            return;
        }
        let d = (instr >> 26) & 0xF;
        match d {
            12 => {
                self.top = self.pc;
                self.delayed = Some(imm as u8);
            }
            // Choice: the unused MVI codes (8, 9, 11, 13-15) do nothing.
            8 | 9 | 11 | 13..=15 => {}
            _ => {
                let ct = self.ct;
                let mut inc = [false; 4];
                let mut ct_set = [false; 4];
                self.write_dest(d, imm, &ct, &mut inc, &mut ct_set);
                self.bump_counters(inc, ct_set);
            }
        }
    }

    /// D0-bus DMA (DMA / DMAH). Bit 14 = hold, bit 13 = count from
    /// data RAM, bit 12 = direction (1 = DSP to D0), bits 17-15 = the
    /// address addition (0, 1, 2, 4 .. 64 16-bit units), bits 10-8 = the
    /// RAM (D0 to DSP: 0-3 data banks, 4 = program RAM; DSP to D0:
    /// bits 9-8 select the bank).
    ///
    /// Choices: the count is the low 8 bits of the immediate / data
    /// word and 0 means 256 (TN0 counts down to 0 after each word); a
    /// counter read through MC increments that CT before the transfer
    /// starts; a program-RAM transfer stores from program address 0;
    /// RAM codes 5-7 also select program RAM. Reads and A-bus / work
    /// RAM writes are one 32-bit access per word, `add x 2` bytes apart
    /// (from `(RA0|WA0) << 2`, 27-bit address); B-bus writes go out as two
    /// 16-bit halves, each `add x 2` bytes apart, as the manual says.
    /// Without hold RA0 / WA0 end past the last word and TN0 ends at 0;
    /// with hold both keep their start values. The data RAM counter
    /// advances by one per word either way.
    fn dma(&mut self, instr: u32, bus: &mut dyn DspBus) {
        // Bytes per step: the add number in 16-bit units.
        let step = DMA_ADD[((instr >> 15) & 7) as usize] * 2;
        let hold = instr & (1 << 14) != 0;
        let count = if instr & (1 << 13) != 0 {
            let s = instr & 7;
            let b = (s & 3) as usize;
            let v = self.data[b][self.ct[b] as usize];
            if s & 4 != 0 {
                self.ct[b] = (self.ct[b] + 1) & 63;
            }
            v & 0xFF
        } else {
            instr & 0xFF
        };
        let n = if count == 0 { 256 } else { count };

        if instr & (1 << 12) == 0 {
            let sel = (instr >> 8) & 7;
            let mut addr = self.ra0.wrapping_shl(2);
            // DMA4 reads from high work RAM advance one longword.
            // Capcom's palette converter consumes eight packed pairs
            // per pass. Applying the output stride skips half the colours.
            let step = if addr & ADDR_MASK >= 0x0600_0000 && step == 8 { 4 } else { step };
            for i in 0..n {
                let v = bus.read32(addr & ADDR_MASK);
                if sel >= 4 {
                    self.prog[(i & 0xFF) as usize] = v;
                } else {
                    let b = sel as usize;
                    self.data[b][self.ct[b] as usize] = v;
                    self.ct[b] = (self.ct[b] + 1) & 63;
                }
                addr = addr.wrapping_add(step);
            }
            if !hold {
                self.ra0 = addr >> 2;
            }
            self.dma_mem = if sel >= 4 { DMA_PROGRAM } else { sel as u8 };
        } else {
            let b = ((instr >> 8) & 3) as usize;
            let mut addr = self.wa0.wrapping_shl(2);
            for _ in 0..n {
                let v = self.data[b][self.ct[b] as usize];
                if is_bbus(addr) {
                    // Two halves, each `step` bytes apart.
                    bus.write16(addr & 0x07FF_FFFE, (v >> 16) as u16);
                    addr = addr.wrapping_add(step);
                    bus.write16(addr & 0x07FF_FFFE, v as u16);
                } else {
                    bus.write32(addr & ADDR_MASK, v);
                }
                addr = addr.wrapping_add(step);
                self.ct[b] = (self.ct[b] + 1) & 63;
            }
            if !hold {
                self.wa0 = addr >> 2;
            }
            self.dma_mem = b as u8;
        }
        self.tn0 = if hold { n as u16 } else { 0 };
        self.t0_left = n;
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32(STATE_VERSION);
        w.u32s(&self.prog);
        for bank in &self.data {
            w.u32s(bank);
        }
        w.u8(self.pc);
        w.bool(self.ex);
        w.bool(self.paused);
        w.bool(self.step_pending);
        w.bool(self.flag_s);
        w.bool(self.flag_z);
        w.bool(self.flag_c);
        w.bool(self.flag_v.get());
        w.bool(self.flag_e.get());
        w.bytes(&self.ct);
        w.u32(self.rx);
        w.u32(self.ry);
        w.u64(self.p);
        w.u64(self.a);
        w.u64(self.alu);
        w.u32(self.ra0);
        w.u32(self.wa0);
        w.u16(self.lop);
        w.u8(self.top);
        w.bool(self.lps);
        w.bool(self.delayed.is_some());
        w.u8(self.delayed.unwrap_or(0));
        w.u32(self.t0_left);
        w.u8(self.dma_mem);
        w.u16(self.tn0);
        w.u8(self.host_ra);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let version = r.u32()?;
        if version != STATE_VERSION {
            return Err(format!("SCU DSP state version {version} not supported"));
        }
        let mut s = ScuDsp::new();
        fill(&mut s.prog, r.u32s()?)?;
        for bank in s.data.iter_mut() {
            fill(bank, r.u32s()?)?;
        }
        s.pc = r.u8()?;
        s.ex = r.bool()?;
        s.paused = r.bool()?;
        s.step_pending = r.bool()?;
        s.flag_s = r.bool()?;
        s.flag_z = r.bool()?;
        s.flag_c = r.bool()?;
        s.flag_v.set(r.bool()?);
        s.flag_e.set(r.bool()?);
        r.bytes_into(&mut s.ct)?;
        for c in s.ct.iter_mut() {
            *c &= 63;
        }
        s.rx = r.u32()?;
        s.ry = r.u32()?;
        s.p = r.u64()? & MASK48;
        s.a = r.u64()? & MASK48;
        s.alu = r.u64()? & MASK48;
        s.ra0 = r.u32()?;
        s.wa0 = r.u32()?;
        s.lop = r.u16()? & 0xFFF;
        s.top = r.u8()?;
        s.lps = r.bool()?;
        let has_delayed = r.bool()?;
        let target = r.u8()?;
        s.delayed = has_delayed.then_some(target);
        s.t0_left = r.u32()?;
        s.dma_mem = r.u8()?.min(DMA_PROGRAM);
        s.tn0 = r.u16()?;
        s.host_ra = r.u8()?;
        *self = s;
        Ok(())
    }

    pub fn debug_report(&self) -> String {
        let mut o = String::new();
        let _ = writeln!(
            o,
            "SCU DSP: pc={:02X} ex={} paused={} lps={} delayed={:?}",
            self.pc, self.ex, self.paused, self.lps, self.delayed
        );
        let _ = writeln!(
            o,
            "  flags S={} Z={} C={} V={} E={}  T0={} (steps left {}, mem {}, TN0 {})",
            self.flag_s as u8,
            self.flag_z as u8,
            self.flag_c as u8,
            self.flag_v.get() as u8,
            self.flag_e.get() as u8,
            (self.t0_left > 0) as u8,
            self.t0_left,
            if self.dma_mem == DMA_PROGRAM {
                "PRG".to_string()
            } else {
                format!("RAM{}", self.dma_mem)
            },
            self.tn0
        );
        let _ = writeln!(
            o,
            "  RX={:08X} RY={:08X} P={:012X} A={:012X} ALU={:012X}",
            self.rx, self.ry, self.p, self.a, self.alu
        );
        let _ = writeln!(
            o,
            "  CT={:02X} {:02X} {:02X} {:02X}  RA0={:08X} WA0={:08X} LOP={:03X} TOP={:02X}",
            self.ct[0], self.ct[1], self.ct[2], self.ct[3], self.ra0, self.wa0, self.lop, self.top
        );
        let _ = writeln!(o, "  next instruction {:08X}", self.prog[self.pc as usize]);
        for (b, bank) in self.data.iter().enumerate() {
            let _ = write!(o, "  RAM{b}:");
            for w in &bank[..8] {
                let _ = write!(o, " {w:08X}");
            }
            let _ = writeln!(o, " ..");
        }
        o
    }
}

fn is_end(instr: u32) -> bool {
    instr >> 28 == 0xF
}

fn fill(dst: &mut [u32], src: Vec<u32>) -> Result<()> {
    if src.len() != dst.len() {
        return Err("SCU DSP state size mismatch".into());
    }
    dst.copy_from_slice(&src);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    // ---- a tiny assembler -------------------------------------------

    const M0: u32 = 0;
    const M1: u32 = 1;
    const MC0: u32 = 4;
    const MC1: u32 = 5;
    const MC3: u32 = 7;
    const ALL: u32 = 9;
    const ALH: u32 = 10;
    // Destinations (D1 / MVI).
    const D_MC0: u32 = 0;
    const D_MC1: u32 = 1;
    const D_MC2: u32 = 2;
    const D_MC3: u32 = 3;
    const D_RX: u32 = 4;
    const D_PL: u32 = 5;
    const D_RA0: u32 = 6;
    const D_WA0: u32 = 7;
    const D_LOP: u32 = 10;
    const D_TOP: u32 = 11;
    const D_CT0: u32 = 12;
    const D_CT1: u32 = 13;
    const D_CT2: u32 = 14;
    const D_PC: u32 = 12;
    // ALU codes.
    const AND: u32 = 1 << 26;
    const OR: u32 = 2 << 26;
    const XOR: u32 = 3 << 26;
    const ADD: u32 = 4 << 26;
    const SUB: u32 = 5 << 26;
    const AD2: u32 = 6 << 26;
    const SR: u32 = 8 << 26;
    const RR: u32 = 9 << 26;
    const SL: u32 = 10 << 26;
    const RL: u32 = 11 << 26;
    const RL8: u32 = 15 << 26;
    // Conditions.
    const Z: u32 = 0x61;
    const NZ: u32 = 0x41;
    const S: u32 = 0x62;
    const C: u32 = 0x64;
    const NC: u32 = 0x44;
    const T0: u32 = 0x68;
    const NT0: u32 = 0x48;
    const ZS: u32 = 0x63;
    const NZS: u32 = 0x43;
    const ALWAYS: u32 = 0;

    const NOP: u32 = 0;
    const BTM: u32 = 0xE000_0000;
    const LPS: u32 = 0xE800_0000;
    const END: u32 = 0xF000_0000;
    const ENDI: u32 = 0xF800_0000;

    fn mov_x(s: u32) -> u32 {
        (4 << 23) | (s << 20)
    }
    fn mov_mul_p() -> u32 {
        2 << 23
    }
    fn mov_p(s: u32) -> u32 {
        (3 << 23) | (s << 20)
    }
    fn mov_y(s: u32) -> u32 {
        (4 << 17) | (s << 14)
    }
    fn clr_a() -> u32 {
        1 << 17
    }
    fn mov_alu_a() -> u32 {
        2 << 17
    }
    fn mov_a(s: u32) -> u32 {
        (3 << 17) | (s << 14)
    }
    fn mov_imm(imm: i8, d: u32) -> u32 {
        (1 << 12) | (d << 8) | imm as u8 as u32
    }
    fn mov(s: u32, d: u32) -> u32 {
        (3 << 12) | (d << 8) | s
    }
    fn mvi(imm: i32, d: u32) -> u32 {
        0x8000_0000 | (d << 26) | (imm as u32 & 0x1FF_FFFF)
    }
    fn mvi_if(imm: i32, d: u32, cond: u32) -> u32 {
        0x8000_0000 | (d << 26) | (1 << 25) | (cond << 19) | (imm as u32 & 0x7_FFFF)
    }
    fn jmp(cond: u32, target: u8) -> u32 {
        0xD000_0000 | (cond << 19) | target as u32
    }
    /// DMA D0,[MCn / PRG],count with an addition code.
    fn dma_in(add: u32, ram: u32, n: u8) -> u32 {
        0xC000_0000 | (add << 15) | (ram << 8) | n as u32
    }
    /// DMA [MCn],D0,count.
    fn dma_out(add: u32, ram: u32, n: u8) -> u32 {
        0xC000_0000 | (add << 15) | (1 << 12) | (ram << 8) | n as u32
    }
    const HOLD: u32 = 1 << 14;
    /// Count from data RAM source `s` instead of the immediate.
    fn count_from(s: u32) -> u32 {
        (1 << 13) | s
    }

    struct Bus {
        mem: Vec<u32>,
        writes: Vec<(u32, u32)>,
        writes16: Vec<(u32, u16)>,
        reads: Vec<u32>,
    }

    impl Bus {
        fn new() -> Bus {
            Bus {
                mem: (0..0x1000).map(|i| 0x1000_0000 + i).collect(),
                writes: vec![],
                writes16: vec![],
                reads: vec![],
            }
        }
    }

    impl DspBus for Bus {
        fn read32(&mut self, addr: u32) -> u32 {
            self.reads.push(addr);
            self.mem[((addr >> 2) as usize) & 0xFFF]
        }
        fn write32(&mut self, addr: u32, v: u32) {
            self.writes.push((addr, v));
            self.mem[((addr >> 2) as usize) & 0xFFF] = v;
        }
        fn write16(&mut self, addr: u32, v: u16) {
            self.writes16.push((addr, v));
        }
    }

    fn load(dsp: &mut ScuDsp, prog: &[u32]) {
        dsp.write_ppaf(PPAF_LE);
        for &i in prog {
            dsp.write_ppd(i);
        }
        dsp.write_ppaf(PPAF_LE);
    }

    fn poke(dsp: &mut ScuDsp, bank: u32, addr: u32, words: &[u32]) {
        dsp.write_pda((bank << 6) | addr);
        for &w in words {
            dsp.write_pdd(w);
        }
    }

    fn peek(dsp: &mut ScuDsp, bank: u32, addr: u32) -> u32 {
        dsp.write_pda((bank << 6) | addr);
        dsp.read_pdd()
    }

    /// Loads, starts and runs a program to its end; returns the ENDI
    /// signal.
    fn exec(dsp: &mut ScuDsp, prog: &[u32], bus: &mut Bus) -> bool {
        load(dsp, prog);
        dsp.write_ppaf(PPAF_EX);
        let ended = dsp.run(10_000, bus);
        assert!(!dsp.running(), "program did not end");
        ended
    }

    fn flags(dsp: &ScuDsp) -> (bool, bool, bool) {
        (dsp.flag_s, dsp.flag_z, dsp.flag_c)
    }

    /// ACL = a, PL = p, then `op` with MOV ALU,A and ALL stored to RAM2[0].
    fn alu_case(op: u32, a: u32, p: u32) -> ScuDsp {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[a]);
        poke(&mut dsp, 1, 0, &[p]);
        let prog = [
            mov_a(M0) | mov_p(M1),
            op | mov_alu_a() | mov_imm(0, D_CT2),
            NOP | mov(ALL, D_MC2),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        dsp
    }

    // ---- tests ------------------------------------------------------

    #[test]
    fn logic_ops_and_their_flags() {
        let mut d = alu_case(AND, 0xF0F0_1234, 0xFF00_00FF);
        assert_eq!(peek(&mut d, 2, 0), 0xF000_0034);
        assert_eq!(flags(&d), (true, false, false));
        let mut d = alu_case(OR, 0x0000_0001, 0x0000_0100);
        assert_eq!(peek(&mut d, 2, 0), 0x101);
        let mut d = alu_case(XOR, 0x1234_5678, 0x1234_5678);
        assert_eq!(peek(&mut d, 2, 0), 0);
        assert_eq!(flags(&d), (false, true, false));
    }

    #[test]
    fn add_sub_carry_overflow_and_v_clears_on_read() {
        let d = alu_case(ADD, 0xFFFF_FFFF, 1);
        assert_eq!(d.alu as u32, 0);
        assert_eq!(flags(&d), (false, true, true));
        assert_eq!(d.peek_ppaf() & PPAF_V, 0);

        let d = alu_case(ADD, 0x7FFF_FFFF, 1);
        assert_eq!(d.alu as u32, 0x8000_0000);
        assert_eq!(flags(&d), (true, false, false));
        assert_ne!(d.read_ppaf() & PPAF_V, 0);
        assert_eq!(d.read_ppaf() & PPAF_V, 0, "V clears when PPAF is read");

        let d = alu_case(SUB, 3, 5);
        assert_eq!(d.alu as u32, (-2i32) as u32);
        assert_eq!(flags(&d), (true, false, true), "borrow sets C");
        let d = alu_case(SUB, 5, 5);
        assert_eq!(flags(&d), (false, true, false));
        let d = alu_case(SUB, 0x8000_0000, 1);
        assert_ne!(d.peek_ppaf() & PPAF_V, 0);
    }

    #[test]
    fn shifts_and_rotates() {
        let d = alu_case(SR, 0x8000_0003, 0);
        assert_eq!(d.alu as u32, 0xC000_0001);
        assert_eq!(flags(&d), (true, false, true));
        let d = alu_case(RR, 0x0000_0001, 0);
        assert_eq!(d.alu as u32, 0x8000_0000);
        assert_eq!(flags(&d), (true, false, true));
        let d = alu_case(SL, 0x8000_0000, 0);
        assert_eq!(d.alu as u32, 0);
        assert_eq!(flags(&d), (false, true, true));
        let d = alu_case(RL, 0x8000_0001, 0);
        assert_eq!(d.alu as u32, 3);
        assert_eq!(flags(&d), (false, false, true));
        let d = alu_case(RL8, 0x0100_00FF, 0);
        assert_eq!(d.alu as u32, 0x0000_FF01);
        assert_eq!(flags(&d), (false, false, true), "C = bit 24 of the input");
    }

    #[test]
    fn ad2_is_48_bit_with_carry_and_alh() {
        let mut dsp = ScuDsp::new();
        // A = -1 (48 bits) via MOV [s],A sign extension; P = 1.
        poke(&mut dsp, 0, 0, &[0xFFFF_FFFF, 0x7FFF_FFFF]);
        poke(&mut dsp, 1, 0, &[1, 0x10]);
        let prog = [
            mov_a(M0) | mov_p(M1),
            AD2 | mov_alu_a(),
            NOP | mov_imm(0, D_CT0) | mov_imm(0, D_CT1),
            // 0x7FFFFFFF * 0x10 = 0x7_FFFF_FFF0 (48-bit product).
            mov_x(MC0) | mov_y(MC1),
            mov_x(MC0) | mov_y(MC1) | clr_a(),
            mov_mul_p(),
            AD2 | mov_alu_a() | mov(ALH, D_MC3),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        // First AD2: -1 + 1 = 0 with carry out of bit 47.
        // Second: 0 + 0x7_FFFF_FFF0.
        assert_eq!(dsp.a, 0x7_FFFF_FFF0);
        assert_eq!(peek(&mut dsp, 3, 0), 0x0007_FFFF, "ALH = bits 47-16");
        assert_eq!(flags(&dsp), (false, false, false));
    }

    #[test]
    fn manual_sample_2b_multiply_accumulate() {
        // 2x3 + 4x5 = 26 into RAM2, the assembler manual's sample (2b).
        let mut dsp = ScuDsp::new();
        let prog = [
            mov_imm(0, D_CT0),
            mov_imm(0, D_CT1),
            mvi(2, D_MC0),
            mvi(3, D_MC1),
            mvi(4, D_MC0),
            mvi(5, D_MC1),
            mov_imm(0, D_CT0),
            mov_imm(0, D_CT1),
            mov_x(MC0) | mov_y(MC1) | mov_imm(0, D_CT2),
            mov_x(MC0) | mov_mul_p() | mov_y(MC1) | clr_a(),
            AD2 | mov_mul_p() | mov_alu_a(),
            AD2 | mov(ALL, D_MC2),
            ENDI,
        ];
        assert!(exec(&mut dsp, &prog, &mut Bus::new()));
        assert_eq!(peek(&mut dsp, 2, 0), 26);
        assert_eq!(dsp.ct[2], 1);
    }

    #[test]
    fn negative_products_sign_extend_through_p() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[(-3i32) as u32]);
        poke(&mut dsp, 1, 0, &[0x4000_0000]);
        let prog = [
            mov_x(M0) | mov_y(M1),
            mov_mul_p() | clr_a(),
            AD2 | mov_alu_a(),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.p, ((-3i64 * 0x4000_0000) as u64) & MASK48);
        assert_eq!(dsp.a, dsp.p);
        assert!(dsp.flag_s);
    }

    #[test]
    fn parallel_moves_read_the_old_state_and_ct_increments_once() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[10, 20, 30]);
        poke(&mut dsp, 1, 0, &[100, 200]);
        let prog = [
            // X and Y both read MC0: same word, CT0 + 1 only once.
            mov_x(MC0) | mov_y(MC0),
            // D1 copies MC0 -> MC1 while X reads MC1: X sees the old
            // RAM1[0]; MC0 is read once more (CT0 -> 2), CT1 -> 1.
            mov_x(MC1) | mov(MC0, D_MC1),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.ry, 10);
        assert_eq!(dsp.rx, 100, "X read RAM1[0] before D1 overwrote it");
        assert_eq!(peek(&mut dsp, 1, 0), 20);
        assert_eq!(dsp.ct, [2, 1, 0, 0]);
    }

    #[test]
    fn multiplier_uses_rx_ry_from_before_the_instruction() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[7, 9]);
        let prog = [mov_x(MC0) | mov_y(MC0), mov_x(MC0) | mov_mul_p(), ENDI];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.p, 49, "MUL = old RX * RY, not the RX loaded alongside");
        assert_eq!(dsp.rx, 9);
    }

    #[test]
    fn explicit_ct_write_wins_over_the_increment() {
        let mut dsp = ScuDsp::new();
        let prog = [mov_x(MC0) | mov_imm(5, D_CT0), mov_imm(-1, D_CT1), ENDI];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.ct[0], 5);
        assert_eq!(dsp.ct[1], 63, "CT is 6 bits");
    }

    #[test]
    fn ct_wraps_within_the_bank() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 63, &[0xAB]);
        poke(&mut dsp, 0, 0, &[0xCD]);
        let prog = [mov_imm(63, D_CT0), mov_x(MC0), mov_y(MC0), ENDI];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!((dsp.rx, dsp.ry), (0xAB, 0xCD));
        assert_eq!(dsp.ct[0], 1);
    }

    #[test]
    fn d1_and_mvi_destinations() {
        let mut dsp = ScuDsp::new();
        let prog = [
            mov_imm(-2, D_RX),
            mov_imm(-1, D_PL),
            mvi(0x123456, D_RA0),
            mvi(-0x100000, D_WA0),
            mvi(0x7FF, D_LOP),
            mov_imm(0x40, D_TOP),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.rx, 0xFFFF_FFFE);
        assert_eq!(dsp.p, MASK48, "PL write sign-extends into PH");
        assert_eq!(dsp.ra0, 0x123456);
        assert_eq!(
            dsp.wa0,
            (-0x100000i32) as u32,
            "25-bit immediate sign-extends"
        );
        assert_eq!(dsp.lop, 0x7FF);
        assert_eq!(dsp.top, 0x40);
    }

    #[test]
    fn mvi_conditions() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[5]);
        poke(&mut dsp, 1, 0, &[5]);
        let prog = [
            mov_a(M0) | mov_p(M1),
            SUB, // Z = 1, S = 0, C = 0
            mov_imm(0, D_CT2),
            mvi_if(1, D_MC2, Z),
            mvi_if(2, D_MC2, NZ),
            mvi_if(3, D_MC2, S),
            mvi_if(4, D_MC2, ZS),
            mvi_if(5, D_MC2, NZS),
            mvi_if(6, D_MC2, NC),
            mvi_if(7, D_MC2, C),
            mvi_if(8, D_MC2, NT0),
            mvi_if(9, D_MC2, T0),
            mvi_if(-1, D_MC2, Z),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        let got: Vec<u32> = (0..6).map(|i| peek(&mut dsp, 2, i)).collect();
        assert_eq!(got, vec![1, 4, 6, 8, 0x7FFFF | 0xFFF8_0000, 0]);
        assert_eq!(dsp.ct[2], 5, "only the taken MVIs advanced CT2");
    }

    #[test]
    fn lps_repeats_one_instruction_lop_plus_one_times() {
        // The assembler manual's sample (1): copy 12 words RAM0 -> RAM1.
        let mut dsp = ScuDsp::new();
        let words: Vec<u32> = (1..=13).collect();
        poke(&mut dsp, 0, 0, &words);
        let prog = [
            mov_imm(0, D_CT0),
            mov_imm(0, D_CT1),
            mov_imm(11, D_LOP),
            LPS,
            mov(MC0, D_MC1),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        let got: Vec<u32> = (0..13).map(|i| peek(&mut dsp, 1, i)).collect();
        let mut want: Vec<u32> = (1..=12).collect();
        want.push(0);
        assert_eq!(got, want);
        assert_eq!(dsp.lop, 0);
        assert_eq!(dsp.ct[0], 12);
    }

    #[test]
    fn btm_loops_with_a_delay_slot() {
        // RX counts loop-body passes, RY counts delay-slot passes.
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[1]);
        let prog = [
            /* 0 */ mov_imm(3, D_LOP),
            /* 1 */ mov_imm(4, D_TOP),
            /* 2 */ clr_a(),
            /* 3 */ mov_p(M0),
            /* 4 */ ADD | mov_alu_a(), // loop top: A += 1
            /* 5 */ BTM,
            /* 6 */ mov(ALL, D_MC1), // delay slot, also after the last pass
            /* 7 */ ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.a, 4, "LOP 3 = four passes");
        assert_eq!(dsp.ct[1], 4, "the delay slot ran after each BTM");
        assert_eq!(dsp.lop, 0);
    }

    #[test]
    fn jmp_runs_the_prefetched_instruction() {
        let mut dsp = ScuDsp::new();
        let prog = [
            /* 0 */ jmp(ALWAYS, 4),
            /* 1 */ mov_imm(1, D_RX), // delay slot: runs
            /* 2 */ mov_imm(2, D_RX), // skipped
            /* 3 */ ENDI,
            /* 4 */ mov_imm(9, D_LOP),
            /* 5 */ jmp(NZ, 8), // Z is 0 after reset: taken
            /* 6 */ NOP,
            /* 7 */ mov_imm(7, D_TOP), // skipped
            /* 8 */ jmp(Z, 3), // not taken
            /* 9 */ NOP,
            /* 10 */ ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.rx, 1);
        assert_eq!(dsp.lop, 9);
        assert_eq!(dsp.top, 0);
        assert_eq!(dsp.pc, 11, "stopped after ENDI at 10");
    }

    #[test]
    fn mvi_pc_saves_the_return_address_in_top() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 0, &[1]);
        let prog = [
            /* 0 */ mov_imm(1, D_LOP),
            /* 1 */ mov_p(M0) | clr_a(),
            /* 2 */ mvi(6, D_PC), // call 6, TOP = 3
            /* 3 */ ADD | mov_alu_a(), // runs twice: delay slot + return
            /* 4 */ ENDI,
            /* 5 */ NOP,
            /* 6 */ mov(ALL, D_MC1), // subroutine
            /* 7 */ BTM, // return to TOP (LOP 1 -> 0)
            /* 8 */ NOP,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.top, 3);
        assert_eq!(dsp.a, 2, "the instruction after the call ran twice");
        assert_eq!(peek(&mut dsp, 1, 0), 1);
    }

    #[test]
    fn dma_read_into_data_ram_updates_ra0_and_holds_t0() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        let prog = [
            /* 0 */ mvi(0x100, D_RA0),
            /* 1 */ mov_imm(2, D_CT0),
            /* 2 */ dma_in(2, 0, 4), // DMA2 D0,MC0,4
            /* 3 */ jmp(T0, 3), // wait
            /* 4 */ NOP,
            /* 5 */ ENDI,
        ];
        load(&mut dsp, &prog);
        dsp.write_ppaf(PPAF_EX);
        assert!(!dsp.run(3, &mut bus));
        assert_ne!(dsp.peek_ppaf() & PPAF_T0, 0);
        assert_eq!(bus.reads, vec![0x400, 0x404, 0x408, 0x40C]);
        let mut steps = 3;
        while dsp.running() {
            dsp.run(1, &mut bus);
            steps += 1;
        }
        // DMA at step 3, four busy steps (the JMP loop), then the
        // untaken JMP, its delay slot and ENDI.
        assert_eq!(steps, 3 + 4 + 3);
        assert_eq!(dsp.peek_ppaf() & PPAF_T0, 0);
        assert_eq!(dsp.ra0, 0x104);
        assert_eq!(dsp.ct[0], 6);
        assert_eq!(peek(&mut dsp, 0, 2), 0x1000_0100);
        assert_eq!(peek(&mut dsp, 0, 5), 0x1000_0103);
    }

    #[test]
    fn dma_hold_keeps_the_address_and_add_scales_the_step() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        let prog = [mvi(0x10, D_RA0), dma_in(3, 1, 3) | HOLD, ENDI];
        exec(&mut dsp, &prog, &mut bus);
        assert_eq!(
            bus.reads,
            vec![0x40, 0x48, 0x50],
            "addition code 3 = add 4 = 4 x 16 bits"
        );
        assert_eq!(dsp.ra0, 0x10, "hold keeps RA0");
        assert_eq!(dsp.tn0, 3, "hold keeps TN0");
        assert_eq!(dsp.ct[1], 3, "CT still advances");
    }

    #[test]
    fn dma_write_to_d0_with_count_from_ram() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        poke(&mut dsp, 2, 0, &[0xA, 0xB, 0xC]);
        poke(&mut dsp, 3, 0, &[3]);
        let prog = [
            mvi(0x200, D_WA0),
            NOP | mov_imm(0, D_CT2),
            dma_out(2, 2, 0) | count_from(MC3),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut bus);
        // DMA2 to work RAM: one longword after the other (Sonic R reads
        // its projected vertices back packed; 8-byte steps left every
        // other word at 0 and streaked its 3D).
        assert_eq!(bus.writes, vec![(0x800, 0xA), (0x804, 0xB), (0x808, 0xC)]);
        assert_eq!(dsp.wa0, 0x203);
        assert_eq!(dsp.ct, [0, 0, 3, 1]);
    }

    #[test]
    fn dma4_reads_a_packed_palette_from_high_work_ram() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        let start = 0x0600_0000u32;
        let prog = [mvi((start >> 2) as i32, D_RA0), dma_in(3, 2, 8), ENDI];
        exec(&mut dsp, &prog, &mut bus);
        assert_eq!(bus.reads, (0..8).map(|i| start + i * 4).collect::<Vec<_>>());
        assert_eq!((dsp.ra0 << 2) & ADDR_MASK, start + 32);
    }

    #[test]
    fn dma_steps_count_16_bit_units_and_b_bus_writes_go_out_in_halves() {
        // A Sonic R style vertex pass: DMA2 in, DMA2 out, packed.
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        let prog = [
            mvi(0x40, D_RA0),
            mov_imm(0, D_CT0),
            dma_in(2, 0, 3),
            jmp(T0, 3),
            NOP,
            mvi(0x80, D_WA0),
            mov_imm(0, D_CT0),
            dma_out(2, 0, 3),
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut bus);
        assert_eq!(bus.reads, vec![0x100, 0x104, 0x108]);
        assert_eq!(bus.writes, vec![(0x200, 0x1000_0040), (0x204, 0x1000_0041), (0x208, 0x1000_0042)]);
        // To the B-bus (VDP1 VRAM): each half `add x 2` bytes apart.
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        poke(&mut dsp, 1, 0, &[0x1111_2222, 0x3333_4444]);
        let prog = [mvi(0x05C0_0000 >> 2, D_WA0), mov_imm(0, D_CT1), dma_out(2, 1, 2), ENDI];
        exec(&mut dsp, &prog, &mut bus);
        let halves: Vec<(u32, u16)> = bus.writes16.clone();
        assert_eq!(halves, vec![(0x05C0_0000, 0x1111), (0x05C0_0004, 0x2222), (0x05C0_0008, 0x3333), (0x05C0_000C, 0x4444)]);
        assert_eq!((dsp.wa0 << 2) & 0x07FF_FFFF, 0x05C0_0010);
    }

    #[test]
    fn dma_count_zero_means_256() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        let prog = [dma_in(2, 0, 0), ENDI];
        exec(&mut dsp, &prog, &mut bus);
        assert_eq!(bus.reads.len(), 256);
        assert!(!dsp.dma_busy(), "the stopped DSP still counted T0 down");
        assert_eq!(dsp.ra0, 256);
    }

    #[test]
    fn instructions_touching_the_dma_bank_wait_for_t0() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        poke(&mut dsp, 1, 0, &[0x55]);
        poke(&mut dsp, 0, 5, &[0x77]);
        let prog = [
            /* 0 */ dma_in(2, 0, 5),
            /* 1 */ mov_x(M1), // other bank: runs at once
            /* 2 */ mov_y(M0), // DMA bank: waits until T0 clears
            /* 3 */ ENDI,
        ];
        load(&mut dsp, &prog);
        dsp.write_ppaf(PPAF_EX);
        dsp.run(2, &mut bus);
        assert_eq!(dsp.rx, 0x55);
        assert_eq!(dsp.pc, 2);
        dsp.run(3, &mut bus);
        assert_eq!(dsp.pc, 2, "still waiting");
        assert!(dsp.dma_busy());
        dsp.run(1, &mut bus);
        assert!(!dsp.dma_busy());
        assert_eq!(dsp.pc, 2);
        dsp.run(1, &mut bus);
        assert_eq!(dsp.pc, 3);
        assert_eq!(
            dsp.ry, 0x77,
            "read RAM0 at CT0 = 5, past the transferred words"
        );
        assert_eq!(dsp.data[0][4], 0x1000_0004);
    }

    #[test]
    fn dma_loads_program_ram() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        // External program at 0x400: MOV 42,RX ; ENDI.
        bus.mem[0x100] = mov_imm(42, D_RX);
        bus.mem[0x101] = ENDI;
        let mut prog = vec![NOP; 0x80];
        prog.extend([mvi(0x100, D_RA0), dma_in(2, 4, 2), mvi(0, D_PC), NOP]);
        dsp.write_ppaf(PPAF_LE | 0x80);
        for &i in &prog[0x80..] {
            dsp.write_ppd(i);
        }
        dsp.write_ppaf(PPAF_LE | 0x80);
        dsp.write_ppaf(PPAF_EX);
        assert!(dsp.run(100, &mut bus));
        assert_eq!(dsp.rx, 42);
        assert_eq!(dsp.prog[1], ENDI);
    }

    #[test]
    fn endi_raises_e_and_end_does_not() {
        let mut dsp = ScuDsp::new();
        assert!(!exec(&mut dsp, &[NOP, END], &mut Bus::new()));
        assert_eq!(dsp.peek_ppaf() & PPAF_E, 0);
        assert_eq!(dsp.pc, 2, "stopped at the address after END");

        let mut dsp = ScuDsp::new();
        assert!(exec(&mut dsp, &[NOP, NOP, ENDI], &mut Bus::new()));
        let st = dsp.read_ppaf();
        assert_ne!(st & PPAF_E, 0);
        assert_eq!(st & PPAF_EX, 0);
        assert_eq!(st & 0xFF, 3);
        assert_eq!(dsp.read_ppaf() & PPAF_E, 0, "E clears when read");
        // A second run does nothing and signals nothing.
        assert!(!dsp.run(10, &mut Bus::new()));
    }

    #[test]
    fn ppaf_load_start_step_and_pause() {
        let mut dsp = ScuDsp::new();
        let mut bus = Bus::new();
        load(
            &mut dsp,
            &[
                mov_imm(1, D_RX),
                mov_imm(2, D_RX),
                mov_imm(3, D_RX),
                mov_imm(4, D_RX),
                ENDI,
            ],
        );
        assert_eq!(dsp.read_ppaf(), 0);
        // Single steps while stopped.
        dsp.write_ppaf(PPAF_ES);
        dsp.run(10, &mut bus);
        assert_eq!((dsp.rx, dsp.pc, dsp.running()), (1, 1, false));
        // Start and pause.
        dsp.write_ppaf(PPAF_EX);
        assert_ne!(dsp.peek_ppaf() & PPAF_EX, 0);
        dsp.run(1, &mut bus);
        dsp.write_ppaf(PPAF_EP);
        assert!(dsp.running());
        dsp.run(10, &mut bus);
        assert_eq!(dsp.rx, 2, "paused");
        // Program ports are write-protected while EX is set.
        dsp.write_ppd(0xDEAD_BEEF);
        dsp.write_ppaf(PPAF_LE | PPAF_EX | 0x40);
        assert_eq!(dsp.pc, 2, "LE is refused while executing");
        assert_eq!(dsp.prog[2], mov_imm(3, D_RX));
        dsp.write_ppaf(PPAF_PR);
        assert!(dsp.run(10, &mut bus));
        assert_eq!(dsp.rx, 4);
        // Load-and-start in one write.
        dsp.write_ppaf(PPAF_LE | PPAF_EX | 3);
        dsp.run(10, &mut bus);
        assert_eq!(dsp.rx, 4);
        assert_eq!(dsp.pc, 5);
        // Stop by writing EX = 0.
        load(&mut dsp, &[jmp(ALWAYS, 0), NOP]);
        dsp.write_ppaf(PPAF_EX);
        dsp.run(50, &mut bus);
        assert!(dsp.running());
        dsp.write_ppaf(0);
        assert!(!dsp.running());
    }

    #[test]
    fn host_data_port_autoincrements_across_banks() {
        let mut dsp = ScuDsp::new();
        poke(&mut dsp, 0, 63, &[1, 2]);
        assert_eq!(dsp.data[0][63], 1);
        assert_eq!(dsp.data[1][0], 2);
        dsp.write_pda(0x3F);
        assert_eq!((dsp.read_pdd(), dsp.read_pdd()), (1, 2));
    }

    fn snapshot(dsp: &ScuDsp) -> Vec<u8> {
        let mut w = Writer::new();
        dsp.save(&mut w);
        w.buf
    }

    fn busy_program() -> (ScuDsp, Bus) {
        let mut dsp = ScuDsp::new();
        let bus = Bus::new();
        let prog = [
            /* 0 */ mvi(0x20, D_RA0),
            /* 1 */ mov_imm(0, D_CT0),
            /* 2 */ dma_in(2, 0, 16),
            /* 3 */ mov_imm(15, D_LOP),
            /* 4 */ mov_imm(5, D_TOP),
            /* 5 */ mov_x(MC1) | mov_y(MC1),
            /* 6 */ mov_mul_p() | clr_a(),
            /* 7 */ AD2 | mov_alu_a() | mov(ALL, D_MC2),
            /* 8 */ BTM,
            /* 9 */ RL8 | mov_alu_a(),
            /* 10 */ jmp(T0, 10),
            /* 11 */ NOP,
            /* 12 */ mov_imm(0, D_CT0),
            /* 13 */ mov_imm(15, D_LOP),
            /* 14 */ LPS,
            /* 15 */ mov_x(MC0) | mov_y(MC0) | XOR | mov_alu_a(),
            /* 16 */ ENDI,
        ];
        poke(
            &mut dsp,
            1,
            0,
            &(0..64).map(|i| i * 0x0101_0101).collect::<Vec<_>>(),
        );
        load(&mut dsp, &prog);
        dsp.write_ppaf(PPAF_EX);
        (dsp, bus)
    }

    #[test]
    fn savestate_round_trip_mid_program() {
        let (mut a, mut bus_a) = busy_program();
        a.run(13, &mut bus_a);
        assert!(a.running());
        let snap = snapshot(&a);
        let mut b = ScuDsp::new();
        b.load(&mut Reader::new(&snap)).unwrap();
        assert_eq!(snapshot(&b), snap);
        let mut bus_b = Bus::new();
        let ea = a.run(1000, &mut bus_a);
        let eb = b.run(1000, &mut bus_b);
        assert!(ea && eb);
        assert_eq!(snapshot(&a), snapshot(&b));
        assert_eq!(a.debug_report(), b.debug_report());

        let mut bad = snap.clone();
        bad[0] = 99;
        assert!(ScuDsp::new().load(&mut Reader::new(&bad)).is_err());
        assert!(
            ScuDsp::new()
                .load(&mut Reader::new(&snap[..snap.len() - 1]))
                .is_err()
        );
    }

    #[test]
    fn runs_are_deterministic_whatever_the_slice_size() {
        let (mut a, mut bus_a) = busy_program();
        let (mut b, mut bus_b) = busy_program();
        assert!(a.run(10_000, &mut bus_a));
        let mut ended = false;
        for i in 0..10_000 {
            ended |= b.run(1 + i % 3, &mut bus_b);
            if !b.running() && !b.dma_busy() {
                break;
            }
        }
        assert!(ended);
        assert_eq!(snapshot(&a), snapshot(&b));
        assert_eq!(bus_a.reads, bus_b.reads);
        assert!(a.debug_report().contains("SCU DSP"));
    }

    #[test]
    fn unused_codes_do_nothing() {
        let mut dsp = ScuDsp::new();
        let prog = [
            mov_imm(1, D_RX),
            (7 << 26) | (1 << 23) | (2 << 12), // ALU 7, X op 01, D1 10
            mvi(5, 9),
            0x4000_0000, // class 01
            ENDI,
        ];
        exec(&mut dsp, &prog, &mut Bus::new());
        assert_eq!(dsp.rx, 1);
        assert_eq!(dsp.alu, 0);
        assert_eq!(dsp.p, 0);
    }
}
