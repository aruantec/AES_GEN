//! The video display processor (mode 5 only).
//!
//! Timing model (master clocks, MCLK):
//! - Every line is 3420 MCLK in both H32 and H40. Offset 0 of a line is
//!   the start of the active picture (H counter 0); the active picture
//!   lasts 2560 MCLK (256 dots of 10 MCLK or 320 dots of 8 MCLK); the
//!   horizontal interrupt, the H-blank flag and the V counter increment
//!   come at `HINT_AT`.
//! - A visible line is drawn into palette indices when it starts, from
//!   the registers, VRAM and VSRAM as they are then (writes made during
//!   the previous line's blanking land on the next line). Colours are
//!   looked up when the active picture ends, replaying the CRAM writes
//!   made during the line at the dot they happened: mid-line palette
//!   changes and the "CRAM dots" a write leaves on screen both show.
//! - External accesses (68000 writes through the 4-word FIFO, DMA) are
//!   served in access slots spread evenly over the line: 16 (H32) / 18
//!   (H40) on an active line, 171 / 205 on a blanked one. A VRAM word
//!   takes two slots (the VRAM port is a byte wide), CRAM / VSRAM one;
//!   fill writes a byte per slot, copy needs two slots per byte. This
//!   gives the documented DMA bandwidths.

mod render;

use aruan_snap::{Reader, Writer};

pub const LINE_MCLK: u64 = 3420;
pub const ACTIVE_MCLK: u64 = 2560;
pub const HINT_AT: u64 = 2660;
/// The vertical interrupt follows the start of the first blanked line
/// by a few dots.
pub const VINT_AT: u64 = 24;

pub const MAX_W: usize = 320;
pub const MAX_H: usize = 480;

/// DAC output per level: normal, shadow, highlight (8 levels each).
const LEVELS: [[u8; 8]; 3] = [
    [0, 52, 87, 116, 144, 172, 206, 255],
    [0, 29, 52, 70, 87, 101, 116, 130],
    [130, 144, 158, 172, 187, 206, 228, 255],
];

#[derive(Clone, Copy, Debug, Default)]
struct FifoEntry {
    code: u8,
    addr: u16,
    data: u16,
    /// Slots still needed before the write lands.
    slots: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DmaKind {
    None,
    /// 68000 memory to VRAM / CRAM / VSRAM (the 68000 is halted).
    Bus,
    /// Waiting for the data-port write that starts a fill.
    FillArmed,
    Fill,
    Copy,
}

pub struct Vdp {
    pub vram: Vec<u8>,
    pub cram: [u16; 64],
    pub vsram: [u16; 40],
    pub reg: [u8; 24],
    pub pal: bool,

    // Control port.
    pending: bool,
    code: u8,
    addr: u16,

    /// The FIFO is a 4-entry ring that keeps what was last written in
    /// each entry; `fifo_w` is the next entry to be written, `fifo_len`
    /// the entries still waiting for a slot. Reads fill the bits a
    /// memory does not have from the entry at `fifo_w`.
    fifo: [FifoEntry; 4],
    fifo_w: usize,
    fifo_len: usize,

    // DMA.
    pub dma: DmaKind,
    dma_left: u32,
    dma_src: u32,
    fill_data: u16,
    copy_half: bool,

    // Status.
    pub vint_pending: bool,
    pub hint_pending: bool,
    sprite_overflow: bool,
    sprite_collision: bool,
    odd_frame: bool,
    hint_counter: u8,
    /// HV counter value held while register 0 bit 1 is set. The console
    /// updates it on external (light gun) interrupts, which are not
    /// emulated: it is taken the first time the latch is switched on
    /// and kept from then on.
    hv_latch: Option<u16>,

    // Time.
    /// Master clock the VDP has been run up to.
    pub t: u64,
    pub line: u32,
    pub line_start: u64,
    /// Next event inside the current line that `run_until` stops at:
    /// 0 = line start (draw), 1 = VINT, 2 = active end, 3 = HINT, 4 = end.
    phase: u8,
    /// Next slot index in this line (slots are `slot_time(k)`).
    slot_k: u32,
    /// Set when the first blanked line starts (one frame done).
    pub frame_done: bool,
    /// Master clock of the latest vertical interrupt (the Z80's INT line
    /// is held for one line from here).
    pub vint_time: u64,
    pub frames: u64,
    /// Statistics for debug reports: data-port writes, bus-DMA words,
    /// fill / copy bytes.
    pub stats: [u64; 3],

    // Line drawing.
    pub(crate) sat_cache: [u8; 320],
    pub(crate) prev_dot_overflow: bool,
    line_px: [u8; MAX_W],
    line_drawn: bool,
    line_width: usize,
    line_cram: [u16; 64],
    cram_log: Vec<(u16, u8, u16)>,
    /// Drawn lines, 320-pixel stride, up to 480 rows (interlace 2).
    fb: Vec<u32>,
    row_w: [u16; MAX_H],
    /// The finished picture of the last frame.
    pub out: Vec<u32>,
    pub out_w: usize,
    pub out_h: usize,
    /// Set bit 24 of picture pixels whose colour code is 0 (the 32X
    /// composites its picture through them).
    pub mark_code0: bool,
    /// When the frame being drawn started in interlace mode 2.
    frame_im2: bool,
    rgb: [[u32; 3]; 512],
}

impl Vdp {
    pub fn new(pal: bool) -> Vdp {
        let mut rgb = [[0u32; 3]; 512];
        for (c, e) in rgb.iter_mut().enumerate() {
            for (i, v) in e.iter_mut().enumerate() {
                let r = LEVELS[i][c & 7] as u32;
                let g = LEVELS[i][(c >> 3) & 7] as u32;
                let b = LEVELS[i][(c >> 6) & 7] as u32;
                *v = r << 16 | g << 8 | b;
            }
        }
        let mut v = Vdp {
            vram: vec![0; 0x10000],
            cram: [0; 64],
            vsram: [0; 40],
            reg: [0; 24],
            pal,
            pending: false,
            code: 0,
            addr: 0,
            fifo: [FifoEntry::default(); 4],
            fifo_w: 0,
            fifo_len: 0,
            dma: DmaKind::None,
            dma_left: 0,
            dma_src: 0,
            fill_data: 0,
            copy_half: false,
            vint_pending: false,
            hint_pending: false,
            sprite_overflow: false,
            sprite_collision: false,
            odd_frame: false,
            hint_counter: 0,
            hv_latch: None,
            t: 0,
            line: 0,
            line_start: 0,
            phase: 0,
            slot_k: 0,
            frame_done: false,
            vint_time: 0,
            frames: 0,
            stats: [0; 3],
            sat_cache: [0; 320],
            prev_dot_overflow: false,
            line_px: [0; MAX_W],
            line_drawn: false,
            line_width: 256,
            line_cram: [0; 64],
            cram_log: Vec::new(),
            fb: vec![0; MAX_W * MAX_H],
            row_w: [256; MAX_H],
            out: vec![0; 256 * 224],
            out_w: 256,
            mark_code0: false,
            out_h: 224,
            frame_im2: false,
            rgb,
        };
        v.reset();
        v
    }

    /// Soft reset: registers and port state (memories keep their
    /// contents, like the console's reset button).
    pub fn reset(&mut self) {
        self.reg = [0; 24];
        self.pending = false;
        self.code = 0;
        self.addr = 0;
        self.fifo_len = 0;
        self.dma = DmaKind::None;
        self.vint_pending = false;
        self.hint_pending = false;
        self.sprite_overflow = false;
        self.sprite_collision = false;
    }

    // ------------------------------------------------------------------
    // Mode helpers.

    #[inline]
    pub fn h40(&self) -> bool {
        self.reg[12] & 0x81 != 0
    }
    #[inline]
    pub fn v30(&self) -> bool {
        self.reg[1] & 0x08 != 0
    }
    #[inline]
    pub fn display_on(&self) -> bool {
        self.reg[1] & 0x40 != 0
    }
    #[inline]
    pub fn im2(&self) -> bool {
        self.reg[12] & 0x06 == 0x06
    }
    #[inline]
    fn interlaced(&self) -> bool {
        self.reg[12] & 0x02 != 0
    }
    /// Lines in the active picture (224, or 240 in V30).
    #[inline]
    pub fn active_lines(&self) -> u32 {
        if self.v30() { 240 } else { 224 }
    }
    #[inline]
    pub fn total_lines(&self) -> u32 {
        if self.pal { 313 } else { 262 }
    }
    #[inline]
    fn inc(&self) -> u16 {
        self.reg[15] as u16
    }
    #[inline]
    fn dma_enabled(&self) -> bool {
        self.reg[1] & 0x10 != 0
    }
    pub fn dma_length(&self) -> u32 {
        let n = self.reg[19] as u32 | (self.reg[20] as u32) << 8;
        if n == 0 { 0x10000 } else { n }
    }

    /// 68000 interrupt level the VDP asserts.
    pub fn irq_level(&self) -> u8 {
        if self.vint_pending && self.reg[1] & 0x20 != 0 {
            6
        } else if self.hint_pending && self.reg[0] & 0x10 != 0 {
            4
        } else {
            0
        }
    }

    /// Interrupt acknowledge from the 68000.
    pub fn int_ack(&mut self, level: u8) {
        match level {
            6 => self.vint_pending = false,
            4 => self.hint_pending = false,
            _ => {}
        }
    }

    // ------------------------------------------------------------------
    // Counters.

    /// Lines since the start of the frame as the V counter sees them
    /// (it steps at `HINT_AT`, not at the line start).
    fn v_linear(&self, t: u64) -> u32 {
        let off = t.saturating_sub(self.line_start);
        let mut v = self.line + (off / LINE_MCLK) as u32 + (off % LINE_MCLK >= HINT_AT) as u32;
        let n = self.total_lines();
        if v >= n {
            v -= n;
        }
        v
    }

    /// The 9-bit V counter value at `t`, with the jump back the hardware
    /// makes inside the vertical blank.
    pub fn v_counter(&self, t: u64) -> u32 {
        let v = self.v_linear(t);
        let (last, jump_to) = match (self.pal, self.v30()) {
            (false, false) => (0xEA, 0xE5),
            (false, true) => (0x1FF, 0),
            (true, false) => (0x102, 0x1CA),
            (true, true) => (0x10A, 0x1D2),
        };
        if v > last {
            (v - last - 1 + jump_to) & 0x1FF
        } else {
            v
        }
    }

    /// The 8-bit H counter at `t` (two dots per step, with the jump
    /// inside the horizontal blank).
    pub fn h_counter(&self, t: u64) -> u8 {
        let off = t.saturating_sub(self.line_start) % LINE_MCLK;
        if self.h40() {
            let c = (off * 420 / LINE_MCLK / 2) as u32;
            (if c > 0xB6 { c - 0xB7 + 0xE4 } else { c }) as u8
        } else {
            let c = (off / 20) as u32;
            (if c > 0x93 { c - 0x94 + 0xE9 } else { c }) as u8
        }
    }

    pub fn hv_counter(&self, t: u64) -> u16 {
        if let (true, Some(v)) = (self.reg[0] & 2 != 0, self.hv_latch) {
            return v;
        }
        self.hv_live(t)
    }

    fn hv_live(&self, t: u64) -> u16 {
        let v = self.v_counter(t);
        let vb = if self.im2() {
            ((v << 1) | (v >> 8 & 1)) & 0xFF
        } else if self.interlaced() {
            (v & 0xFE) | (v >> 8 & 1)
        } else {
            v & 0xFF
        };
        (vb as u16) << 8 | self.h_counter(t) as u16
    }

    pub fn status(&mut self, t: u64) -> u16 {
        self.pending = false;
        let off = t.saturating_sub(self.line_start) % LINE_MCLK;
        let vblank = self.v_linear(t) >= self.active_lines() || !self.display_on();
        let hblank = off >= HINT_AT;
        // Busy from the moment a fill is armed, not only once it runs.
        let dma = self.dma != DmaKind::None;
        let s = ((self.fifo_len == 0) as u16) << 9
            | ((self.fifo_len == 4) as u16) << 8
            | (self.vint_pending as u16) << 7
            | (self.sprite_overflow as u16) << 6
            | (self.sprite_collision as u16) << 5
            | ((self.odd_frame && self.interlaced()) as u16) << 4
            | (vblank as u16) << 3
            | (hblank as u16) << 2
            | (dma as u16) << 1
            | self.pal as u16;
        self.sprite_overflow = false;
        self.sprite_collision = false;
        s
    }

    // ------------------------------------------------------------------
    // Ports.

    /// Control port write. Returns true when it started a 68000-bus DMA
    /// (the caller halts the 68000 until `dma_feeding()` clears).
    pub fn write_control(&mut self, v: u16) -> bool {
        if self.pending {
            self.pending = false;
            self.code = (self.code & 0x03) | ((v >> 2) & 0x3C) as u8;
            self.addr = (self.addr & 0x3FFF) | (v & 3) << 14;
            if self.code & 0x20 != 0 && self.dma_enabled() {
                return self.start_dma();
            }
            return false;
        }
        if v & 0xC000 == 0x8000 {
            let r = ((v >> 8) & 0x1F) as usize;
            // In mode 4 only the first eleven registers respond.
            let mode5 = self.reg[1] & 0x04 != 0;
            if r < 24 && (mode5 || r <= 10) {
                if r == 0 && v & 2 != 0 && self.hv_latch.is_none() {
                    self.hv_latch = Some(self.hv_live(self.t));
                }
                self.reg[r] = v as u8;
            }
            // A register write also loads the code and address latches
            // like a command's first half (code bits 1-0 = 10).
            self.code = (self.code & 0x3C) | (v >> 14) as u8;
            self.addr = (self.addr & 0xC000) | (v & 0x3FFF);
            return false;
        }
        self.code = (self.code & 0x3C) | (v >> 14) as u8;
        self.addr = (self.addr & 0xC000) | (v & 0x3FFF);
        self.pending = true;
        false
    }

    fn start_dma(&mut self) -> bool {
        self.dma_left = self.dma_length();
        let mode = self.reg[23] >> 6;
        match mode {
            0 | 1 => {
                self.dma_src = (self.reg[21] as u32
                    | (self.reg[22] as u32) << 8
                    | ((self.reg[23] & 0x7F) as u32) << 16)
                    << 1;
                self.dma = DmaKind::Bus;
                true
            }
            2 => {
                // Fill counts the source registers on as it goes.
                self.dma_src = self.reg[21] as u32 | (self.reg[22] as u32) << 8;
                self.dma = DmaKind::FillArmed;
                false
            }
            _ => {
                self.dma_src = self.reg[21] as u32 | (self.reg[22] as u32) << 8;
                self.copy_half = false;
                self.dma = DmaKind::Copy;
                false
            }
        }
    }

    /// The 68000 is halted by a bus DMA still fetching words.
    #[inline]
    pub fn dma_feeding(&self) -> bool {
        self.dma == DmaKind::Bus
    }

    #[inline]
    pub fn fifo_full(&self) -> bool {
        self.fifo_len >= 4
    }

    #[inline]
    pub fn fifo_empty(&self) -> bool {
        self.fifo_len == 0
    }

    /// Data port write (the caller has made room in the FIFO).
    pub fn write_data(&mut self, v: u16) {
        self.stats[0] += 1;
        self.pending = false;
        self.push_fifo(v);
        match self.dma {
            DmaKind::FillArmed => {
                self.fill_data = v;
                self.dma = DmaKind::Fill;
            }
            // A write during a fill changes the data it fills with.
            DmaKind::Fill => self.fill_data = v,
            _ => {}
        }
    }

    fn push_fifo(&mut self, v: u16) {
        let slots = if self.code & 0x0F == 1 { 2 } else { 1 };
        let e = FifoEntry {
            code: self.code,
            addr: self.addr,
            data: v,
            slots,
        };
        if self.fifo_len == 4 {
            // Overrun (only when a caller skipped the wait): the oldest
            // entry is committed at once.
            let old = self.fifo[self.fifo_w];
            self.fifo_len -= 1;
            self.commit(old);
        }
        self.fifo[self.fifo_w] = e;
        self.fifo_w = (self.fifo_w + 1) & 3;
        self.fifo_len += 1;
        self.addr = self.addr.wrapping_add(self.inc());
    }

    /// Data port read (the caller waited for the FIFO to drain).
    pub fn read_data(&mut self) -> u16 {
        self.pending = false;
        let a = self.addr;
        let open = self.fifo[self.fifo_w].data;
        let v = match self.code & 0x0F {
            0 => u16::from_be_bytes([self.vram[(a & !1) as usize], self.vram[(a | 1) as usize]]),
            8 => (self.cram[(a >> 1) as usize & 0x3F] & 0x0EEE) | (open & !0x0EEE),
            4 => {
                let i = (a >> 1) as usize & 0x3F;
                let s = if i < 40 { self.vsram[i] } else { self.vsram[0] };
                (s & 0x7FF) | (open & !0x7FF)
            }
            0x0C => (self.vram[(a ^ 1) as usize] as u16) | (open & 0xFF00),
            _ => open,
        };
        self.addr = self.addr.wrapping_add(self.inc());
        v
    }

    /// Write one FIFO entry to its memory.
    fn commit(&mut self, e: FifoEntry) {
        match e.code & 0x0F {
            1 => {
                let [hi, lo] = e.data.to_be_bytes();
                self.vram_write(e.addr, hi);
                self.vram_write(e.addr ^ 1, lo);
            }
            3 => self.cram_write(e.addr, e.data),
            5 => {
                let i = (e.addr >> 1) as usize & 0x3F;
                if i < 40 {
                    self.vsram[i] = e.data & 0x7FF;
                }
            }
            _ => {}
        }
    }

    #[inline]
    fn sat_base(&self) -> u16 {
        let mask = if self.h40() { 0x7E } else { 0x7F };
        ((self.reg[5] & mask) as u16) << 9
    }

    fn vram_write(&mut self, a: u16, b: u8) {
        self.vram[a as usize] = b;
        // The sprite unit keeps its own copy of each entry's first four
        // bytes (Y, size, link), refreshed by writes into the table.
        let off = a.wrapping_sub(self.sat_base()) as usize;
        if off < 80 * 8 && off & 7 < 4 {
            self.sat_cache[(off >> 3) * 4 + (off & 3)] = b;
        }
    }

    fn cram_write(&mut self, a: u16, v: u16) {
        let i = (a >> 1) as usize & 0x3F;
        let v = v & 0x0EEE;
        self.cram[i] = v;
        // During the drawn part of a visible line the change shows from
        // this dot on.
        if self.line_drawn {
            let off = self.t.saturating_sub(self.line_start);
            if off < ACTIVE_MCLK {
                let x = (off * self.line_width as u64 / ACTIVE_MCLK) as u16;
                self.cram_log.push((x, i as u8, v));
            }
        }
    }

    // ------------------------------------------------------------------
    // Time.

    #[inline]
    fn blank_line(&self) -> bool {
        self.line >= self.active_lines() || !self.display_on()
    }

    fn slots_per_line(&self) -> u32 {
        match (self.h40(), self.blank_line()) {
            (false, false) => 16,
            (true, false) => 18,
            (false, true) => 171,
            (true, true) => 205,
        }
    }

    #[inline]
    fn slot_time(&self, k: u32) -> u64 {
        let n = self.slots_per_line() as u64;
        self.line_start + (k as u64 * LINE_MCLK + LINE_MCLK / 2) / n
    }

    #[inline]
    fn has_slot_work(&self) -> bool {
        self.fifo_len > 0 || matches!(self.dma, DmaKind::Bus | DmaKind::Fill | DmaKind::Copy)
    }

    fn phase_time(&self, phase: u8) -> u64 {
        self.line_start
            + match phase {
                0 => 0,
                1 => VINT_AT,
                2 => ACTIVE_MCLK,
                3 => HINT_AT,
                _ => LINE_MCLK,
            }
    }

    /// The next line event (for the scheduler).
    pub fn next_event(&self) -> u64 {
        self.phase_time(self.phase)
    }

    /// Run up to master clock `target`. `mem` reads a word of 68000
    /// memory for bus DMA.
    pub fn run_until(&mut self, target: u64, mem: &mut dyn FnMut(u32) -> u16) {
        self.run(target, mem, |_| false);
    }

    /// Run while `busy` holds (checked after every slot), returning the
    /// time reached.
    pub fn run_while(&mut self, mem: &mut dyn FnMut(u32) -> u16, busy: fn(&Vdp) -> bool) -> u64 {
        // The longest wait (a 64K-word bus DMA on active lines) is about
        // 30 frames; the cap only guards against a wait that cannot end.
        let limit = self.t + LINE_MCLK * 313 * 64;
        self.run(limit, mem, |v| !busy(v));
        self.t
    }

    fn run(&mut self, target: u64, mem: &mut dyn FnMut(u32) -> u16, stop: impl Fn(&Vdp) -> bool) {
        loop {
            if stop(self) {
                return;
            }
            let ev = self.phase_time(self.phase);
            let slot = if self.has_slot_work() {
                // Slots that went by while there was nothing to do are
                // gone.
                let n = self.slots_per_line();
                while self.slot_k < n && self.slot_time(self.slot_k) < self.t {
                    self.slot_k += 1;
                }
                if self.slot_k < n {
                    self.slot_time(self.slot_k)
                } else {
                    u64::MAX
                }
            } else {
                u64::MAX
            };
            let next = ev.min(slot);
            if next > target {
                self.t = self.t.max(target);
                return;
            }
            self.t = self.t.max(next);
            if slot <= ev {
                self.slot_k += 1;
                self.do_slot(mem);
            } else {
                self.do_phase();
            }
        }
    }

    fn do_phase(&mut self) {
        match self.phase {
            0 => {
                self.phase = 1;
                let active = self.active_lines();
                if self.line < active {
                    self.draw_line();
                } else if self.line == active {
                    self.frame_done = true;
                    self.finish_frame();
                }
                if self.line != active {
                    self.phase = 2;
                }
            }
            1 => {
                self.vint_pending = true;
                self.vint_time = self.t;
                self.phase = 2;
            }
            2 => {
                if self.line_drawn {
                    self.finish_line();
                }
                self.phase = 3;
            }
            3 => {
                // Horizontal interrupt counter, clocked here, where the V
                // counter steps to the next line: it counts while that
                // new line is an active one or the first blanked one,
                // and reloads elsewhere. So the first count of a frame
                // comes at the end of the last blanked line, and with
                // register 10 = 1 the interrupts fall at the end of
                // lines 1, 3, 5... in V-counter terms after the step
                // (a handler reading the V counter sees an odd line).
                let next = (self.line + 1) % self.total_lines();
                if next <= self.active_lines() {
                    if self.hint_counter == 0 {
                        self.hint_counter = self.reg[10];
                        self.hint_pending = true;
                    } else {
                        self.hint_counter -= 1;
                    }
                } else {
                    self.hint_counter = self.reg[10];
                }
                self.phase = 4;
            }
            _ => {
                self.line_start += LINE_MCLK;
                self.line += 1;
                if self.line >= self.total_lines() {
                    self.line = 0;
                    self.frames += 1;
                    if self.interlaced() {
                        self.odd_frame = !self.odd_frame;
                    } else {
                        self.odd_frame = false;
                    }
                }
                self.slot_k = 0;
                self.phase = 0;
            }
        }
    }

    fn do_slot(&mut self, mem: &mut dyn FnMut(u32) -> u16) {
        // A bus DMA keeps the FIFO topped up: its fetches run as fast as
        // the FIFO drains.
        if self.dma == DmaKind::Bus {
            while self.fifo_len < 4 && self.dma_left > 0 {
                let w = mem(self.dma_src);
                self.dma_src =
                    (self.dma_src & 0xFE_0000) | (self.dma_src.wrapping_add(2) & 0x1_FFFF);
                self.push_fifo(w);
                self.stats[1] += 1;
                self.dma_left -= 1;
            }
            if self.dma_left == 0 {
                self.end_dma();
            }
        }
        if self.fifo_len > 0 {
            let front = (self.fifo_w + 4 - self.fifo_len) & 3;
            self.fifo[front].slots -= 1;
            if self.fifo[front].slots == 0 {
                let e = self.fifo[front];
                self.fifo_len -= 1;
                self.commit(e);
            }
            return;
        }
        match self.dma {
            DmaKind::Fill => {
                self.stats[2] += 1;
                let a = self.addr;
                match self.code & 0x0F {
                    1 => self.vram_write(a ^ 1, (self.fill_data >> 8) as u8),
                    // CRAM and VSRAM fills write the word held in the FIFO
                    // entry after the one that started the fill (the
                    // oldest entry of the ring), not the fill data.
                    3 => self.cram_write(a, self.fifo[self.fifo_w].data),
                    5 => {
                        let i = (a >> 1) as usize & 0x3F;
                        if i < 40 {
                            self.vsram[i] = self.fifo[self.fifo_w].data & 0x7FF;
                        }
                    }
                    _ => {}
                }
                self.addr = a.wrapping_add(self.inc());
                self.dma_src = self.dma_src.wrapping_add(1);
                self.dma_left -= 1;
                if self.dma_left == 0 {
                    self.end_dma();
                }
            }
            DmaKind::Copy => {
                // Read one slot, write the next.
                self.copy_half = !self.copy_half;
                if !self.copy_half {
                    // Both addresses address bytes with bit 0 inverted,
                    // like the fill.
                    let b = self.vram[(self.dma_src as usize & 0xFFFF) ^ 1];
                    let a = self.addr;
                    self.vram_write(a ^ 1, b);
                    self.addr = a.wrapping_add(self.inc());
                    self.dma_src = (self.dma_src + 1) & 0xFFFF;
                    self.dma_left -= 1;
                    if self.dma_left == 0 {
                        self.end_dma();
                    }
                }
            }
            _ => {}
        }
    }

    fn end_dma(&mut self) {
        // The length counter has run down; the source registers moved on.
        self.reg[19] = 0;
        self.reg[20] = 0;
        match self.dma {
            DmaKind::Bus => {
                let w = self.dma_src >> 1;
                self.reg[21] = w as u8;
                self.reg[22] = (w >> 8) as u8;
            }
            _ => {
                self.reg[21] = self.dma_src as u8;
                self.reg[22] = (self.dma_src >> 8) as u8;
            }
        }
        self.dma = DmaKind::None;
    }

    // ------------------------------------------------------------------
    // Output.

    /// Turn the line's palette indices into colours, replaying the CRAM
    /// writes made while it was on screen.
    fn finish_line(&mut self) {
        self.line_drawn = false;
        let w = self.line_width;
        let row = self.fb_row();
        let base = row * MAX_W;
        let mut cram = self.line_cram;
        let mut log = std::mem::take(&mut self.cram_log);
        let mut li = 0;
        for x in 0..w {
            let p = self.line_px[x];
            let mut c = cram[(p & 0x3F) as usize];
            while li < log.len() && log[li].0 as usize <= x {
                let (lx, i, v) = log[li];
                cram[i as usize] = v;
                // The dot being drawn while CRAM is written shows the
                // written colour.
                if lx as usize == x {
                    c = v;
                } else {
                    c = cram[(p & 0x3F) as usize];
                }
                li += 1;
            }
            let c9 = ((c >> 1) & 7) | ((c >> 2) & 0x38) | ((c >> 3) & 0x1C0);
            let clear = (self.mark_code0 && p & 15 == 0) as u32;
            self.fb[base + x] = self.rgb[c9 as usize][(p >> 6).min(2) as usize] | clear << 24;
        }
        log.clear();
        self.cram_log = log;
        self.row_w[row] = w as u16;
    }

    fn fb_row(&self) -> usize {
        if self.frame_im2 {
            (self.line as usize * 2 + self.odd_frame as usize).min(MAX_H - 1)
        } else {
            (self.line as usize).min(MAX_H - 1)
        }
    }

    /// Gather the drawn rows into the output picture.
    fn finish_frame(&mut self) {
        let lines = self.active_lines() as usize;
        let h = if self.frame_im2 { lines * 2 } else { lines };
        let w = if self.h40() { 320 } else { 256 };
        self.out.resize(w * h, 0);
        for y in 0..h {
            let src = &self.fb[y * MAX_W..y * MAX_W + MAX_W];
            let sw = self.row_w[y] as usize;
            let dst = &mut self.out[y * w..y * w + w];
            if sw == w {
                dst.copy_from_slice(&src[..w]);
            } else {
                for (x, d) in dst.iter_mut().enumerate() {
                    *d = src[x * sw / w];
                }
            }
        }
        self.out_w = w;
        self.out_h = h;
        self.frame_im2 = self.im2();
    }

    // ------------------------------------------------------------------
    // Savestates.

    pub fn save(&self, w: &mut Writer) {
        w.bytes(&self.vram);
        w.u16s(&self.cram);
        w.u16s(&self.vsram);
        w.bytes(&self.reg);
        w.bool(self.pending);
        w.u8(self.code);
        w.u16(self.addr);
        w.u8(self.fifo_len as u8);
        w.u8(self.fifo_w as u8);
        for e in &self.fifo {
            w.u8(e.code);
            w.u16(e.addr);
            w.u16(e.data);
            w.u8(e.slots);
        }
        w.u8(match self.dma {
            DmaKind::None => 0,
            DmaKind::Bus => 1,
            DmaKind::FillArmed => 2,
            DmaKind::Fill => 3,
            DmaKind::Copy => 4,
        });
        w.u32(self.dma_left);
        w.u32(self.dma_src);
        w.u16(self.fill_data);
        w.bool(self.copy_half);
        w.bool(self.vint_pending);
        w.bool(self.hint_pending);
        w.bool(self.sprite_overflow);
        w.bool(self.sprite_collision);
        w.bool(self.odd_frame);
        w.u8(self.hint_counter);
        w.opt(self.hv_latch.map(|v| v as usize));
        w.u64(self.t);
        w.u32(self.line);
        w.u64(self.line_start);
        w.u8(self.phase);
        w.u32(self.slot_k);
        w.u64(self.vint_time);
        w.u64(self.frames);
        w.bytes(&self.sat_cache);
        w.bool(self.prev_dot_overflow);
        w.bool(self.frame_im2);
        // The picture on screen.
        w.u32(self.out_w as u32);
        w.u32(self.out_h as u32);
        w.u32s(&self.out);
        w.u32s(&self.fb);
        w.u16s(&self.row_w);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        r.bytes_into(&mut self.vram)?;
        r.u16s_into(&mut self.cram)?;
        r.u16s_into(&mut self.vsram)?;
        r.bytes_into(&mut self.reg)?;
        self.pending = r.bool()?;
        self.code = r.u8()?;
        self.addr = r.u16()?;
        self.fifo_len = (r.u8()? as usize).min(4);
        self.fifo_w = r.u8()? as usize & 3;
        for e in &mut self.fifo {
            e.code = r.u8()?;
            e.addr = r.u16()?;
            e.data = r.u16()?;
            e.slots = r.u8()?;
        }
        self.dma = match r.u8()? {
            1 => DmaKind::Bus,
            2 => DmaKind::FillArmed,
            3 => DmaKind::Fill,
            4 => DmaKind::Copy,
            _ => DmaKind::None,
        };
        self.dma_left = r.u32()?;
        self.dma_src = r.u32()?;
        self.fill_data = r.u16()?;
        self.copy_half = r.bool()?;
        self.vint_pending = r.bool()?;
        self.hint_pending = r.bool()?;
        self.sprite_overflow = r.bool()?;
        self.sprite_collision = r.bool()?;
        self.odd_frame = r.bool()?;
        self.hint_counter = r.u8()?;
        self.hv_latch = r.opt()?.map(|v| v as u16);
        self.t = r.u64()?;
        self.line = r.u32()?;
        self.line_start = r.u64()?;
        self.phase = r.u8()?;
        self.slot_k = r.u32()?;
        self.vint_time = r.u64()?;
        self.frames = r.u64()?;
        r.bytes_into(&mut self.sat_cache)?;
        self.prev_dot_overflow = r.bool()?;
        self.frame_im2 = r.bool()?;
        let (w, h) = (r.u32()? as usize, r.u32()? as usize);
        let out = r.u32s()?;
        if w > MAX_W || h > MAX_H || out.len() != w * h {
            return Err("savestate picture size mismatch".into());
        }
        self.out = out;
        self.out_w = w;
        self.out_h = h;
        let fb = r.u32s()?;
        if fb.len() != self.fb.len() {
            return Err("savestate picture size mismatch".into());
        }
        self.fb = fb;
        r.u16s_into(&mut self.row_w)?;
        self.line_drawn = false;
        self.cram_log.clear();
        Ok(())
    }
}

#[cfg(test)]
mod tests;
