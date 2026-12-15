//! The Saturn VDP1: the sprite / polygon processor that draws command
//! lists from its 512 KiB VRAM into one of two 256 KiB frame buffers
//! while the VDP2 shows the other.
//!
//! Written from Sega's VDP1 User's Manual (ST-013-R3, its version-0
//! supplement ST-013-SP1) and the Saturn technical bulletins (#15 fixes
//! the Clip / Cmod bit positions: Clip = bit 10, Cmod = bit 9).
//!
//! Structure: the command processor (here) walks the command tables
//! (jump next / assign / call / return and their skip forms, one return
//! level), applies the coordinate commands (system / user clipping, local
//! coordinates) and decodes every draw command into a flat `Prim`
//! (`raster.rs`), which the software rasterizer draws at once. The list
//! of a draw's primitives is kept (`prims`) for a renderer that replays
//! it elsewhere.
//!
//! Timing (deterministic; SH-2 clocks, the clock `run` is fed with):
//! a command is executed when the previous one has been paid for, its
//! pixels are written at that moment, and it then costs
//! * `FETCH` (16) for reading the table (every command, skipped ones and
//!   the draw end too), `GOURAUD_FETCH` (4) for a Gouraud table,
//!   `CLUT_FETCH` (16) for a colour lookup table;
//! * per drawn line `raster::LINE_SETUP` (2), + `raster::PRECLIP_TEST`
//!   (5) when pre-clipping is on (Pclp = 0);
//! * per pixel step 1 clock, 6 for a written pixel in the
//!   read-modify-write modes (shadow, half-transparency, Gouraud +
//!   half-transparency, MSB ON: "six times longer"); a reduced line
//!   without high-speed shrink also pays 1 per texel it skips (they are
//!   read); a step outside the system clipping rectangle costs nothing
//!   (`raster::OUTSIDE_CLIP`: the 24 Mpixel/s rate counts drawn pixels,
//!   and Sega Rally's off-screen road quads overran the display period
//!   otherwise).
//! The draw end is reached when the end command's fetch has been paid
//! for: CEF is set, COPR holds its address and `run` returns true (the
//! bus raises the SCU sprite-draw-end interrupt). A frame change aborts
//! a draw still running (transfer-over: BEF stays 0).
//!
//! Frame buffer change (the field latch, one line after `vblank_out`:
//! the manual's FBCR latch window; programs write FBCR right after the
//! V-blank OUT interrupt), in order:
//! 1. an erase armed for the field that just ended is done on the
//!    display buffer (erase during the display period: EWDR over
//!    EWLR..EWRR, limited to the display area when `set_display_area`
//!    gave one — 4 pixels past its right edge, 8 in high resolution —
//!    and never in rotation / HDTV modes, as the manual says);
//! 2. VBE = 1 (as sampled one line after `vblank_in`): erase of the
//!    display buffer during the vertical blank,
//!    limited to the words the blank had time for: (clocks counted by
//!    `run` between `vblank_in` and `vblank_out`, plus the line to the
//!    change) x (line clocks - 200) / line clocks — the manual's (pixels per line - 200) x blank lines,
//!    1 word (one 16-bit pixel or two 8-bit pixels) per clock, in raster
//!    order;
//!    The window starts at V-blank-in ("V-blank erase is started after
//!    completion of the V-blank IN interrupt") and ends at the frame
//!    change, one line after V-blank-out: 24 lines in NTSC 320 x 240, one
//!    more than Table 4.5's (lines per field - display lines). Batsugun
//!    erases rows 0-109 (35200 pixels) this way and covers the rest with
//!    a polygon; Table 4.5's 34684 left rows 108-109 unerased and sprite
//!    trails piled up there, a band the owner's hardware does not show —
//!    so the table reads as a guaranteed minimum, not the exact limit;
//! 3. FBCR (FCM, FCT as written during the field): FCM = 0 (one-cycle
//!    mode) changes every field and arms an erase for the coming field;
//!    FCM = 1 acts once per FBCR write: FCT = 1 changes, FCT = 0 arms an
//!    erase for the coming field (manual erase);
//! 4. on a change: buffers swap, LOPR = COPR, BEF = CEF, CEF = 0, and
//!    PTM, EOS, DIE, DIL and the erase registers are latched; PTM = 10b
//!    then starts a draw. The erase registers are also latched when a
//!    manual erase is armed (so an erase before the first change uses
//!    what the program wrote).
//! PTMR = 01b starts a draw at once (from the top of VRAM, also while a
//! draw runs; BEF = CEF, CEF = 0); ENDR stops one.
//!
//! Choices where the manual leaves the behaviour open (documented here so
//! they stay deliberate):
//! * vertex coordinates are 11-bit signed (bit 10 the sign, as the
//!   manual's range -1024..1023 says), local coordinates likewise; the
//!   clipping coordinates are 10-bit X / 9-bit Y unsigned;
//! * CMDLINK's two low bits are ignored (tables sit on 32-byte bounds);
//!   the character, lookup-table and Gouraud addresses use every bit
//!   (x 8);
//! * the scaled sprite's zoom point mirrors with the read direction (the
//!   manual: "the draw area differs depending on vertical or horizontal
//!   inversion"): a horizontally inverted sprite anchored left extends
//!   to the left of the point;
//! * prohibited command codes (3, 7, 11..15) are skipped like a no-op;
//!   colour calculation 5 is drawn as Gouraud (4); colour modes 6 and 7
//!   as 16-bit RGB; high-speed shrink is ignored on normal sprites;
//! * a return with no call pending continues with the next table;
//! * system / user clipping and local coordinates start at (1023, 511),
//!   (0, 0)-(1023, 511) and (0, 0) (the manual: undefined at power-on);
//! * VRAM powers on with every bit set (`POWER_ON_VRAM`), not zero: a
//!   command list that runs into memory the program never wrote then
//!   meets a draw end at once (CMDCTRL 0xFFFF has the END bit). On the
//!   real DRAM such a walk meets an END bit within a few tables (any
//!   garbage word with bit 15 set ends it); all-zero memory is the one
//!   content that never ends — 0x0000 is "normal sprite, jump next", so
//!   the walk wraps through VRAM forever. Batsugun hit exactly that: its
//!   mode-change DMA (fixed count 0x3EA0 from 060BC000 to VRAM 0x80)
//!   stops 4 tables short of its own list's END at VRAM 0x3F80, then the
//!   game polls CEF;
//! * DIL is the program's (FBCR); `set_interlace_field` only records the
//!   field for the report.

use aruan_snap::{Reader, Result as SnapResult, Writer};

#[path = "vdp1/raster.rs"]
pub mod raster;

pub use raster::{Prim, Shape};

#[cfg(test)]
#[path = "vdp1/tests.rs"]
mod tests;

pub const VRAM_SIZE: usize = 0x80000;
pub const FB_SIZE: usize = 0x40000;

/// Command-table fetch.
pub const FETCH: u64 = 16;
pub const GOURAUD_FETCH: u64 = 4;
pub const CLUT_FETCH: u64 = 16;
/// Clocks of one display line at the 26.8 MHz clock, and the part of
/// it a vertical-blank erase can use.
const LINE_CLOCKS: u64 = 1708;
/// Clocks from V-blank-out to the field latch (one line).
pub const LATCH_DELAY: u32 = LINE_CLOCKS as u32;
const ERASE_OVERHEAD: u64 = 200;
/// At most this many primitives are kept per draw (a command list that
/// loops forever keeps drawing; the list is for replay / debugging).
const MAX_PRIMS: usize = 16384;
const MAX_LOG: usize = 64;

const SNAP_MAGIC: u32 = 0x5644_3102;
/// States written before the field latch existed.
const SNAP_MAGIC_V1: u32 = 0x5644_3101;

/// The buffer the VDP2 shows.
pub struct Display<'a> {
    /// 256 KiB, big-endian 16-bit words (or bytes in 8-bit modes).
    pub fb: &'a [u8],
    /// Pixels per row: 512, or 1024 in the 8-bit high-resolution mode.
    pub width: usize,
    pub bits8: bool,
    /// TVM rotation (rotation 8 = 512 x 512 bytes).
    pub rotate: bool,
    pub hdtv: bool,
}

/// Everything needed to rebuild the frame buffer just put on display at
/// another resolution (`take_sprite_job`): the buffer as the draw found
/// it (after its erase, with whatever else it held), the draw's
/// primitives in order, VRAM as they read it, and the drawing modes.
/// Replaying `prims` over `base` with the software rules gives `native`
/// exactly.
#[derive(Clone)]
pub struct SpriteJob {
    /// Presentation-only interpolation of enlarged RGB texels.
    pub smooth_rgb: bool,
    pub prims: Vec<Prim>,
    /// VRAM (512 KiB) as the primitives read it.
    pub vram: Vec<u8>,
    /// The buffer when the draw started (256 KiB).
    pub base: Vec<u8>,
    /// The buffer as displayed: the software result (256 KiB).
    pub native: Vec<u8>,
    /// Pixels per row (512 / 1024) and rows (256 / 512).
    pub width: u32,
    pub height: u32,
    pub bits8: bool,
    pub rotate: bool,
    pub hdtv: bool,
    /// Double interlace (DIE) and the line parity drawn (DIL).
    pub die: bool,
    pub dil: bool,
    /// Even / odd select of high-speed shrink.
    pub eos: bool,
    /// `display_serial` when the job was made: when the serial moves on
    /// (an erase of the shown buffer, the next change), the picture made
    /// from this job is out of date.
    pub serial: u64,
}

/// Bookkeeping for `SpriteJob` (only while `set_gpu_jobs(true)`).
#[derive(Default)]
struct JobTrack {
    /// Draws started on the current draw buffer since it became one.
    draws: u32,
    /// Still exactly "base + prims" (no CPU write into the buffer after
    /// the draw started, no VRAM write over texels already read, no
    /// primitive dropped from the list, same TV mode).
    ok: bool,
    /// Why `ok` went false first.
    why: &'static str,
    base: Vec<u8>,
    vram: Option<Vec<u8>>,
    tvm: u16,
    fbcr: u16,
    /// 1 KiB VRAM pages read by the primitives drawn so far.
    read_pages: [u64; 8],
}

/// One entry of the command log (`debug_report`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct LogEntry {
    addr: u32,
    ctrl: u16,
    pmod: u16,
}

pub struct Vdp1 {
    pub vram: Box<[u8; VRAM_SIZE]>,
    fb: [Box<[u8; FB_SIZE]>; 2],
    /// Index of the buffer being drawn (the CPU's).
    draw_fb: usize,

    // Registers as written.
    tvmr: u16,
    fbcr: u16,
    ptmr: u16,
    trigger_pending: bool,
    ewdr: u16,
    ewlr: u16,
    ewrr: u16,
    /// An FBCR write not yet acted upon (manual mode acts once per write).
    fbcr_req: bool,

    // Latched at the frame change.
    l_ptm: u16,
    l_fbcr: u16,
    l_ewdr: u16,
    l_ewlr: u16,
    l_ewrr: u16,

    /// Erase of the display buffer during the current field.
    erase_armed: bool,

    // Status.
    edsr: u16,
    lopr: u16,
    copr: u16,

    // Draw engine.
    drawing: bool,
    end_pending: bool,
    cmd_addr: u32,
    ret_addr: Option<u32>,
    /// Clocks still owed by the command being processed.
    wait: u64,
    sys_clip: [i32; 2],
    user_clip: [i32; 4],
    local: [i32; 2],

    // Video timing.
    in_vblank: bool,
    vblank_clocks: u64,
    /// Clocks to the field latch / the VBE sample, when pending.
    latch_due: Option<u32>,
    vbe_due: Option<u32>,
    /// VBE as sampled in the last vertical blank (taken by the latch).
    vbe_sampled: Option<bool>,
    /// Words the last vertical blank had time to erase.
    vbe_budget: u64,
    field_odd: bool,
    disp_area: [u16; 2],

    // Statistics / debugging of the current (or last) draw.
    prims: Vec<Prim>,
    log: Vec<LogEntry>,
    draw_cmds: u32,
    draw_clocks: u64,
    last_cmds: u32,
    last_clocks: u64,
    draws_started: u64,
    draws_ended: u64,

    // Sprite jobs for a renderer at another resolution.
    gpu_jobs: bool,
    job: JobTrack,
    /// The job describing each buffer's content, kept until something
    /// touches that buffer (a draw starts on it, an erase, a CPU write, a
    /// TV mode change): a buffer shown again untouched shows it again.
    buf_job: [Option<SpriteJob>; 2],
    display_serial: u64,
    /// Frame changes by outcome of the sprite job ("job" or the refusal).
    job_stats: Vec<(&'static str, u64)>,
}

impl Default for Vdp1 {
    fn default() -> Self {
        Self::new()
    }
}

#[inline]
fn sext11(v: u16) -> i32 {
    ((v as i32) << 21) >> 21
}

fn zeroed<const N: usize>() -> Box<[u8; N]> {
    filled(0)
}

fn filled<const N: usize>(v: u8) -> Box<[u8; N]> {
    vec![v; N].into_boxed_slice().try_into().unwrap()
}

/// The byte every VRAM location holds at power-on (see the module doc).
pub const POWER_ON_VRAM: u8 = 0xFF;

impl Vdp1 {
    pub fn new() -> Vdp1 {
        Vdp1 {
            vram: filled(POWER_ON_VRAM),
            fb: [zeroed(), zeroed()],
            draw_fb: 0,
            tvmr: 0,
            fbcr: 0,
            ptmr: 0,
            trigger_pending: false,
            ewdr: 0,
            ewlr: 0,
            ewrr: 0,
            fbcr_req: false,
            l_ptm: 0,
            l_fbcr: 0,
            l_ewdr: 0,
            l_ewlr: 0,
            l_ewrr: 0,
            erase_armed: false,
            edsr: 0,
            lopr: 0,
            copr: 0,
            drawing: false,
            end_pending: false,
            cmd_addr: 0,
            ret_addr: None,
            wait: 0,
            sys_clip: [1023, 511],
            user_clip: [0, 0, 1023, 511],
            local: [0, 0],
            in_vblank: false,
            vblank_clocks: 0,
            latch_due: None,
            vbe_due: None,
            vbe_sampled: None,
            vbe_budget: 0,
            field_odd: false,
            disp_area: [0, 0],
            prims: Vec::new(),
            log: Vec::new(),
            draw_cmds: 0,
            draw_clocks: 0,
            last_cmds: 0,
            last_clocks: 0,
            draws_started: 0,
            draws_ended: 0,
            gpu_jobs: false,
            job: JobTrack::default(),
            buf_job: [None, None],
            display_serial: 0,
            job_stats: Vec::new(),
        }
    }

    // ---- modes ----

    fn tvm(&self) -> u16 {
        self.tvmr & 7
    }
    fn bits8(&self) -> bool {
        self.tvm() & 1 != 0
    }
    /// Frame-buffer geometry of the current TV mode: (pixels per row,
    /// rows).
    fn geometry(&self) -> (i32, i32) {
        match (self.bits8(), self.tvm() & 2 != 0) {
            (true, true) => (512, 512),
            (true, false) => (1024, 256),
            _ => (512, 256),
        }
    }

    /// The visible area for the erase during the display period (VDP1
    /// pixels per line, lines per field); 0 = not limited.
    pub fn set_display_area(&mut self, width: u16, height: u16) {
        self.disp_area = [width, height];
    }

    pub fn set_interlace_field(&mut self, odd: bool) {
        self.field_odd = odd;
    }

    pub fn drawing(&self) -> bool {
        self.drawing
    }

    /// The primitives of the current (or last) draw, in drawing order.
    pub fn prims(&self) -> &[Prim] {
        &self.prims
    }

    /// Index (0 / 1) of the frame buffer being drawn.
    pub fn draw_buffer(&self) -> usize {
        self.draw_fb
    }

    pub(super) fn manual_pages(&self) -> bool {
        self.fbcr & 3 == 3
    }

    pub(super) fn draws_on_manual_swap(&self) -> bool {
        self.manual_pages() && self.ptmr == 2
    }

    pub fn display(&self) -> Display<'_> {
        let (w, _) = self.geometry();
        Display {
            fb: &self.fb[self.draw_fb ^ 1][..],
            width: w as usize,
            bits8: self.bits8(),
            rotate: self.tvm() & 2 != 0,
            hdtv: self.tvm() & 4 != 0,
        }
    }

    /// The buffer being drawn (what the CPU sees at 0x80000).
    pub fn draw_fb(&self) -> &[u8] {
        &self.fb[self.draw_fb][..]
    }

    // ---- CPU access ----

    fn modr(&self) -> u16 {
        0x1000
            | (self.ptmr & 2) << 7
            | (self.fbcr & 0x1C) << 3
            | (self.fbcr & 2) << 3
            | (self.tvmr & 0xF)
    }

    fn reg_read(&self, off: u32) -> u16 {
        match off & 0x1E {
            0x10 => self.edsr,
            0x12 => self.lopr,
            0x14 => self.copr,
            0x16 => self.modr(),
            _ => 0,
        }
    }

    pub fn read16(&mut self, off: u32) -> u16 {
        let off = off & !1;
        match off {
            0..=0x7FFFF => {
                u16::from_be_bytes([self.vram[off as usize], self.vram[off as usize + 1]])
            }
            0x80000..=0xBFFFF => {
                let o = (off - 0x80000) as usize;
                let f = &self.fb[self.draw_fb];
                u16::from_be_bytes([f[o], f[o + 1]])
            }
            0x100000..=0x17FFFF => self.reg_read(off),
            _ => 0,
        }
    }

    pub fn read8(&mut self, off: u32) -> u8 {
        let w = self.read16(off);
        if off & 1 == 0 {
            (w >> 8) as u8
        } else {
            w as u8
        }
    }

    pub fn write16(&mut self, off: u32, v: u16) {
        let off = off & !1;
        match off {
            0..=0x7FFFF => {
                self.vram_touched(off);
                self.vram[off as usize..off as usize + 2].copy_from_slice(&v.to_be_bytes())
            }
            0x80000..=0xBFFFF => {
                let o = (off - 0x80000) as usize;
                self.fb_touched();
                self.fb[self.draw_fb][o..o + 2].copy_from_slice(&v.to_be_bytes());
            }
            0x100000..=0x17FFFF => self.reg_write(off, v),
            _ => {}
        }
    }

    /// Byte writes: VRAM and the frame buffer; the registers take words
    /// only (a byte write to them is ignored).
    pub fn write8(&mut self, off: u32, v: u8) {
        match off {
            0..=0x7FFFF => {
                self.vram_touched(off);
                self.vram[off as usize] = v;
            }
            0x80000..=0xBFFFF => {
                self.fb_touched();
                self.fb[self.draw_fb][(off - 0x80000) as usize] = v;
            }
            _ => {}
        }
    }

    fn reg_write(&mut self, off: u32, v: u16) {
        match off & 0x1E {
            0x00 => {
                if (v ^ self.tvmr) & 7 != 0 {
                    self.buf_job = [None, None];
                }
                self.tvmr = v & 0xF;
            }
            0x02 => {
                self.fbcr = v & 0x1F;
                self.fbcr_req = true;
            }
            0x04 => {
                self.ptmr = v & 3;
                // In the automatic swap window Space Harrier strobes
                // PTMR 1 then 2 before VDP1 gets a single clock. Sample
                // the trigger on that clock: otherwise the next list's
                // opening shadows overwrite the completed player sprite.
                self.trigger_pending = self.ptmr == 1 && self.latch_due.is_some()
                    && self.l_ptm == 2 && self.fbcr & 2 == 0;
                if self.ptmr == 1 && !self.trigger_pending {
                    self.start_draw();
                }
            }
            0x06 => self.ewdr = v,
            0x08 => self.ewlr = v,
            0x0A => self.ewrr = v,
            0x0C => {
                self.trigger_pending = false;
                // Forced termination: the draw stops (well within the
                // manual's ~30 clocks); COPR keeps the command it was in.
                if self.drawing {
                    self.finish_stats();
                    self.snap_vram();
                }
                self.drawing = false;
                self.end_pending = false;
                self.wait = 0;
            }
            _ => {}
        }
    }

    // ---- frame change / erase ----

    // A wide (352 / 704) line has 1820 clocks. Subtract the fixed
    // blanking overhead from that line, not a fraction of 1708.
    fn line_period(&self) -> u64 {
        match self.disp_area[0] {
            352 | 704 => 1820,
            _ => LINE_CLOCKS,
        }
    }

    pub fn vblank_in(&mut self) {
        if self.vbe_due.is_some() {
            self.sample_vbe();
        }
        self.in_vblank = true;
        self.vblank_clocks = 0;
        self.vbe_due = Some(self.line_period() as u32);
    }

    /// The end of the vertical blank. The field's frame-buffer work (erase,
    /// FCM / FCT, change) happens one line later (`LATCH_DELAY`), when the
    /// VDP1 latches FBCR: the manual has programs write FBCR "immediately
    /// after the V-blank OUT interrupt" and forbids access "from the first
    /// H-blank IN interrupt after the V-blank OUT interrupt until the next
    /// H-blank IN" — the latch window. Panzer Dragoon sets VBE at
    /// V-blank-in and writes FBCR = 3 right after V-blank-out; changing at
    /// V-blank-out itself erased the shown text page with no change
    /// following, and one field in three showed it half erased.
    pub fn vblank_out(&mut self) {
        if self.latch_due.is_some() {
            self.field_latch();
        }
        self.vbe_budget = if self.in_vblank {
            // The erase runs from V-blank-in to the change, one line after
            // V-blank-out (see the module doc: Batsugun's 110-row erase).
            let line = self.line_period();
            (self.vblank_clocks + line) * (line - ERASE_OVERHEAD) / line
        } else {
            0
        };
        self.in_vblank = false;
        self.latch_due = Some(self.line_period() as u32);
    }

    /// VBE as the vertical blank's erase sees it: "after the display of
    /// one line after the V-blank IN interrupt".
    fn sample_vbe(&mut self) {
        self.vbe_due = None;
        // Preserve a pending erase while a manual page is repeated.
        self.vbe_sampled = Some(self.vbe_sampled == Some(true) || self.tvmr & 8 != 0);
    }

    /// The field change point (see `vblank_out`).
    fn field_latch(&mut self) {
        self.latch_due = None;
        let budget = self.vbe_budget;
        let disp = self.draw_fb ^ 1;
        if self.erase_armed {
            self.erase_armed = false;
            if self.tvm() & 6 == 0 {
                self.erase(disp, None, true);
                self.display_serial += 1;
            }
        }
        let vbe = self.vbe_sampled.take().unwrap_or(self.tvmr & 8 != 0);
        let fcm = self.fbcr & 2 != 0;
        let fct = self.fbcr & 1 != 0;
        let req = std::mem::take(&mut self.fbcr_req);
        if vbe && fcm && !req {
            // The page is still being scanned. Erasing it now removes
            // the top of every repeated field in a multi-field draw.
            self.vbe_sampled = Some(true);
        } else if vbe {
            self.erase(disp, Some(budget), false);
            self.display_serial += 1;
        }
        if !fcm {
            self.change();
            self.erase_armed = true;
        } else if req {
            if fct {
                self.change();
            } else {
                self.erase_armed = true;
                self.latch_erase();
            }
        }
    }

    fn latch_erase(&mut self) {
        self.l_ewdr = self.ewdr;
        self.l_ewlr = self.ewlr;
        self.l_ewrr = self.ewrr;
    }

    fn change(&mut self) {
        self.display_serial += 1;
        let shown = self.draw_fb;
        let job = match self.buf_job[shown].take() {
            Some(mut j) if self.gpu_jobs && self.job.draws == 0 => {
                // Nothing touched it since its job was made.
                self.count_job("job kept from an earlier draw");
                j.serial = self.display_serial;
                Some(j)
            }
            _ => self.make_job(),
        };
        self.buf_job[shown] = job;
        self.job.draws = 0;
        self.job.ok = false;
        self.draw_fb ^= 1;
        self.lopr = self.copr;
        self.edsr = (self.edsr >> 1) & 1;
        self.l_ptm = self.ptmr;
        self.l_fbcr = self.fbcr;
        self.latch_erase();
        if self.drawing {
            self.finish_stats();
        }
        self.drawing = false;
        self.end_pending = false;
        self.wait = 0;
        if self.l_ptm == 2 {
            self.begin();
        }
    }

    /// PTMR = 01b.
    fn start_draw(&mut self) {
        if self.drawing {
            self.finish_stats();
        }
        self.edsr = (self.edsr >> 1) & 1;
        self.begin();
    }

    fn begin(&mut self) {
        self.drawing = true;
        self.end_pending = false;
        self.wait = 0;
        self.cmd_addr = 0;
        self.ret_addr = None;
        self.copr = 0;
        self.prims.clear();
        self.log.clear();
        self.draw_cmds = 0;
        self.draw_clocks = 0;
        self.draws_started += 1;
        self.buf_job[self.draw_fb] = None;
        if self.gpu_jobs {
            let j = &mut self.job;
            j.draws += 1;
            // A second pass starts from the actual result of the first,
            // including CPU writes. Its own primitives can be replayed
            // over that base with the same validity checks as any draw.
            j.ok = true;
            j.base.clear();
            j.base.extend_from_slice(&self.fb[self.draw_fb][..]);
            j.vram = None;
            j.read_pages = [0; 8];
            j.tvm = self.tvmr & 7;
            j.fbcr = self.l_fbcr;
        }
    }

    fn finish_stats(&mut self) {
        self.last_cmds = self.draw_cmds;
        self.last_clocks = self.draw_clocks;
    }

    /// Fill `buf` with the latched EWDR over the latched area. `budget`
    /// limits the words written (vertical-blank erase); `display` applies
    /// the display-area limit.
    fn erase(&mut self, buf: usize, budget: Option<u64>, display: bool) {
        self.buf_job[buf] = None;
        let bits8 = self.bits8();
        let special = self.tvm() & 6 != 0;
        let unit = if bits8 { 16 } else { 8 };
        let x1 = ((self.l_ewlr >> 9) & 0x3F) as i32 * unit;
        let mut x3 = ((self.l_ewrr >> 9) & 0x7F) as i32 * unit - 1;
        let y1 = (self.l_ewlr & 0x1FF) as i32;
        let mut y3 = (self.l_ewrr & 0x1FF) as i32;
        if x3 < x1 || y3 < y1 {
            // The manual: one dot (eight in rotation / HDTV), at X1, Y1.
            x3 = x1 + if special { 7 } else { 0 };
            y3 = y1;
        }
        if display && self.disp_area[0] != 0 {
            let extra = if bits8 { 8 } else { 4 };
            x3 = x3.min(self.disp_area[0] as i32 - 1 + extra);
            y3 = y3.min(self.disp_area[1] as i32 - 1);
        }
        let (w, h) = self.geometry();
        x3 = x3.min(w - 1);
        y3 = y3.min(h - 1);
        let data = self.l_ewdr;
        let f = &mut self.fb[buf];
        let mut left = budget.unwrap_or(u64::MAX);
        // Wide-screen VBE finishes the visible row already in progress.
        // At 352 dots a 40-line blank starts row 184, leaving a 320-dot
        // streak in Sonic R if the erase stops partway across that row.
        if budget.is_some() && self.disp_area[0] == 352 && x1 == 0 && x3 == 351 && !bits8 {
            left = left.div_ceil(352) * 352;
        }
        for y in y1..=y3 {
            if bits8 {
                let mut x = x1;
                while x <= x3 {
                    if left == 0 {
                        return;
                    }
                    left -= 1;
                    let o = (y * w + x) as usize;
                    f[o] = (data >> 8) as u8;
                    if x < x3 {
                        f[o + 1] = data as u8;
                    }
                    x += 2;
                }
            } else {
                for x in x1..=x3 {
                    if left == 0 {
                        return;
                    }
                    left -= 1;
                    let o = ((y * 512 + x) * 2) as usize;
                    f[o..o + 2].copy_from_slice(&data.to_be_bytes());
                }
            }
        }
    }

    // ---- sprite jobs ----

    /// Keep what `take_sprite_job` needs (a copy of the draw buffer at
    /// every draw start, of VRAM at every draw end). Off by default.
    pub fn set_gpu_jobs(&mut self, on: bool) {
        self.gpu_jobs = on;
        if !on {
            self.job = JobTrack::default();
            self.buf_job = [None, None];
        }
    }

    /// Bumped whenever the displayed buffer changes: a frame change, an
    /// erase of the shown buffer.
    pub fn display_serial(&self) -> u64 {
        self.display_serial
    }

    /// The job describing the buffer on display (a copy, for every field
    /// while that buffer is shown: the renderer asks every field, and a
    /// job handed out once left the later fields of a picture — every
    /// second field at 30 fps — to the native buffer stretched), or None
    /// when that buffer is not exactly "the buffer as its draw found it +
    /// the last draw's primitives": no draw on it, the CPU wrote into it
    /// after the last draw
    /// started, VRAM bytes already read were rewritten during the draw,
    /// the primitive list overflowed, the TV mode changed, or it was
    /// erased while shown. The caller then shows the native buffer.
    pub fn take_sprite_job(&mut self) -> Option<SpriteJob> {
        self.buf_job[self.draw_fb ^ 1].clone()
    }

    fn make_job(&mut self) -> Option<SpriteJob> {
        if !self.gpu_jobs {
            return None;
        }
        let refused = if self.job.draws == 0 {
            Some("no draw on the buffer")
        } else if self.job.draws > 1 && self.prims.is_empty() {
            // Nothing in the last pass can add detail to the native base.
            Some("empty final draw")
        } else if !self.job.ok {
            Some(self.job.why)
        } else if self.job.tvm != self.tvmr & 7 {
            Some("TV mode changed")
        } else {
            None
        };
        self.count_job(refused.unwrap_or("job"));
        if refused.is_some() {
            return None;
        }
        self.snap_vram();
        let (w, h) = self.geometry();
        let j = &mut self.job;
        Some(SpriteJob {
            smooth_rgb: false,
            prims: self.prims.clone(),
            vram: j.vram.take().unwrap_or_default(),
            base: std::mem::take(&mut j.base),
            native: self.fb[self.draw_fb].to_vec(),
            width: w as u32,
            height: h as u32,
            bits8: j.tvm & 1 != 0,
            rotate: j.tvm & 2 != 0,
            hdtv: j.tvm & 4 != 0,
            die: j.fbcr & 8 != 0,
            dil: j.fbcr & 4 != 0,
            eos: j.fbcr & 0x10 != 0,
            serial: self.display_serial,
        })
    }

    fn count_job(&mut self, what: &'static str) {
        match self.job_stats.iter_mut().find(|e| e.0 == what) {
            Some(e) => e.1 += 1,
            None => self.job_stats.push((what, 1)),
        }
    }

    /// Frame changes so far by the outcome of their sprite job: "job", or
    /// why none was made (while `set_gpu_jobs(true)`).
    pub fn sprite_job_stats(&self) -> &[(&'static str, u64)] {
        &self.job_stats
    }

    fn spoil_job(&mut self, why: &'static str) {
        if self.job.ok {
            self.job.ok = false;
            self.job.why = why;
        }
    }

    fn snap_vram(&mut self) {
        if self.gpu_jobs && self.job.draws > 0 && self.job.vram.is_none() {
            self.job.vram = Some(self.vram.to_vec());
        }
    }

    fn fb_touched(&mut self) {
        self.buf_job[self.draw_fb] = None;
        if self.job.draws > 0 {
            self.spoil_job("CPU wrote the frame buffer");
        }
    }

    fn vram_touched(&mut self, off: u32) {
        if self.drawing && self.gpu_jobs {
            let pg = (off >> 10) as usize & 511;
            if self.job.read_pages[pg >> 6] & (1 << (pg & 63)) != 0 {
                self.spoil_job("texels rewritten during the draw");
            }
        }
    }

    /// Note the VRAM pages a primitive's character pattern covers.
    fn mark_read(&mut self, p: &Prim) {
        if p.shape != Shape::Sprite || p.tex_w == 0 || p.tex_h == 0 {
            return;
        }
        let stride = match p.color_mode() {
            0 | 1 => p.tex_w / 2,
            2..=4 => p.tex_w,
            _ => p.tex_w * 2,
        };
        let first = p.tex_addr >> 10;
        let last = (p.tex_addr + stride * p.tex_h - 1) >> 10;
        for pg in first..=last {
            let pg = pg as usize & 511;
            self.job.read_pages[pg >> 6] |= 1 << (pg & 63);
        }
    }

    // ---- drawing ----

    /// Advance `cycles` clocks; true when a draw ended during them.
    pub fn run(&mut self, cycles: u32) -> bool {
        if cycles != 0 && std::mem::take(&mut self.trigger_pending) {
            self.start_draw();
        }
        let mut left = cycles;
        let mut ended = false;
        loop {
            let next = self
                .vbe_due
                .into_iter()
                .chain(self.latch_due)
                .min()
                .unwrap_or(u32::MAX);
            let step = next.min(left);
            if self.in_vblank {
                self.vblank_clocks += step as u64;
            }
            ended |= self.draw_for(step as u64);
            left -= step;
            if let Some(d) = self.vbe_due {
                self.vbe_due = Some(d - step);
                if d == step {
                    self.sample_vbe();
                }
            }
            if let Some(d) = self.latch_due {
                self.latch_due = Some(d - step);
                if d == step {
                    self.field_latch();
                }
            }
            if left == 0 {
                return ended;
            }
        }
    }

    /// Draw for `budget` clocks; true when the draw ended.
    fn draw_for(&mut self, mut budget: u64) -> bool {
        let mut ended = false;
        while self.drawing {
            if self.wait > 0 {
                let t = self.wait.min(budget);
                self.wait -= t;
                budget -= t;
                self.draw_clocks += t;
                if self.wait > 0 {
                    break;
                }
            }
            if self.end_pending {
                self.end_pending = false;
                self.drawing = false;
                self.edsr |= 2;
                self.draws_ended += 1;
                self.finish_stats();
                self.snap_vram();
                ended = true;
                break;
            }
            if budget == 0 {
                break;
            }
            self.wait = self.step();
        }
        ended
    }

    fn rd(&self, a: u32) -> u16 {
        let a = (a & 0x7FFFF) as usize;
        u16::from_be_bytes([self.vram[a], self.vram[(a + 1) & 0x7FFFF]])
    }

    /// Fetch and execute one command table; returns its clocks.
    fn step(&mut self) -> u64 {
        let a = self.cmd_addr & 0x7FFFF;
        self.copr = (a >> 3) as u16;
        let ctrl = self.rd(a);
        self.draw_cmds += 1;
        if self.log.len() < MAX_LOG {
            self.log.push(LogEntry {
                addr: a,
                ctrl,
                pmod: self.rd(a + 4),
            });
        }
        if ctrl & 0x8000 != 0 {
            self.end_pending = true;
            return FETCH;
        }
        let jp = (ctrl >> 12) & 7;
        let mut clocks = FETCH;
        if jp & 4 == 0 {
            clocks += self.execute(a, ctrl);
        }
        let link = ((self.rd(a + 2) & 0xFFFC) as u32) << 3;
        let next = (a + 0x20) & 0x7FFFF;
        self.cmd_addr = match jp & 3 {
            0 => next,
            1 => link,
            2 => {
                self.ret_addr = Some(next);
                link
            }
            _ => self.ret_addr.take().unwrap_or(next),
        };
        clocks
    }

    fn xy(&self, a: u32, i: u32) -> [i32; 2] {
        [
            sext11(self.rd(a + 0x0C + i * 4)),
            sext11(self.rd(a + 0x0E + i * 4)),
        ]
    }

    fn execute(&mut self, a: u32, ctrl: u16) -> u64 {
        match ctrl & 0xF {
            0x8 => {
                self.user_clip = [
                    (self.rd(a + 0x0C) & 0x3FF) as i32,
                    (self.rd(a + 0x0E) & 0x1FF) as i32,
                    (self.rd(a + 0x14) & 0x3FF) as i32,
                    (self.rd(a + 0x16) & 0x1FF) as i32,
                ];
                0
            }
            0x9 => {
                self.sys_clip = [
                    (self.rd(a + 0x14) & 0x3FF) as i32,
                    (self.rd(a + 0x16) & 0x1FF) as i32,
                ];
                0
            }
            0xA => {
                self.local = self.xy(a, 0);
                0
            }
            0 | 1 | 2 | 4 | 5 | 6 => {
                let (prim, extra) = self.decode(a, ctrl);
                let clocks = self.draw_prim(&prim);
                if self.gpu_jobs {
                    self.mark_read(&prim);
                }
                if self.prims.len() < MAX_PRIMS {
                    self.prims.push(prim);
                } else {
                    self.spoil_job("primitive list overflow");
                }
                clocks + extra
            }
            _ => 0,
        }
    }

    /// Draw one primitive into the draw buffer with the latched modes.
    pub fn draw_prim(&mut self, prim: &Prim) -> u64 {
        let (w, h) = self.geometry();
        let mut t = raster::Target {
            fb: &mut self.fb[self.draw_fb][..],
            bits8: self.tvmr & 1 != 0,
            width: w,
            height: h,
            die: self.l_fbcr & 8 != 0,
            dil: self.l_fbcr & 4 != 0,
            eos: self.l_fbcr & 0x10 != 0,
        };
        raster::draw(prim, &self.vram[..], &mut t)
    }

    /// Decode a draw command; returns the primitive and its table-fetch
    /// clocks beyond the command itself.
    fn decode(&self, a: u32, ctrl: u16) -> (Prim, u64) {
        let comm = ctrl & 0xF;
        let mut pmod = self.rd(a + 4);
        let color = self.rd(a + 6);
        let srca = self.rd(a + 8);
        let size = self.rd(a + 0x0A);
        let grda = self.rd(a + 0x1C);
        let [lx, ly] = self.local;
        let off = |p: [i32; 2]| [p[0] + lx, p[1] + ly];
        let textured = comm < 4;
        let tw = ((size >> 8) & 0x3F) as i32 * 8;
        let th = (size & 0xFF) as i32;
        let flip_h = textured && ctrl & 0x10 != 0;
        let flip_v = textured && ctrl & 0x20 != 0;
        let va = self.xy(a, 0);
        let v = match comm {
            0 => {
                let p = off(va);
                let (x1, y1) = (p[0] + tw - 1, p[1] + th - 1);
                [p, [x1, p[1]], [x1, y1], [p[0], y1]]
            }
            1 => {
                let zp = (ctrl >> 8) & 0xF;
                let (x0, y0, x1, y1) = if zp == 0 {
                    let c = self.xy(a, 2);
                    (va[0], va[1], c[0], c[1])
                } else {
                    let b = self.xy(a, 1);
                    let mirror = |k: u16, f: bool| if f && k != 2 { k ^ 2 } else { k };
                    let hz = mirror(if zp & 3 == 0 { 1 } else { zp & 3 }, flip_h);
                    let vz = mirror(if (zp >> 2) & 3 == 0 { 1 } else { (zp >> 2) & 3 }, flip_v);
                    let span = |p: i32, wd: i32, k: u16| match k {
                        2 => (p - wd / 2, p + (wd + 1) / 2),
                        3 => (p - wd, p),
                        _ => (p, p + wd),
                    };
                    let (l, r) = span(va[0], b[0], hz);
                    let (t, bt) = span(va[1], b[1], vz);
                    (l, t, r, bt)
                };
                [off([x0, y0]), off([x1, y0]), off([x1, y1]), off([x0, y1])]
            }
            6 => [off(va), off(self.xy(a, 1)), [0, 0], [0, 0]],
            _ => [
                off(va),
                off(self.xy(a, 1)),
                off(self.xy(a, 2)),
                off(self.xy(a, 3)),
            ],
        };
        let shape = match comm {
            0..=2 => Shape::Sprite,
            4 => Shape::Polygon,
            5 => Shape::Polyline,
            _ => Shape::Line,
        };
        let mut extra = 0;
        let mut gouraud = [0x4210u16; 4];
        if pmod & 4 != 0 {
            let ga = grda as u32 * 8;
            for (i, g) in gouraud.iter_mut().enumerate() {
                *g = self.rd(ga + i as u32 * 2);
            }
            extra += GOURAUD_FETCH;
        }
        let mut clut = [0u16; 16];
        if textured && (pmod >> 3) & 7 == 1 {
            let ca = color as u32 * 8;
            for (i, c) in clut.iter_mut().enumerate() {
                *c = self.rd(ca + i as u32 * 2);
            }
            extra += CLUT_FETCH;
        }
        if comm == 0 {
            // High-speed shrink means nothing for a normal sprite.
            pmod &= !0x1000;
        }
        if pmod & 7 == 5 {
            pmod = (pmod & !7) | 4;
        }
        let prim = Prim {
            cmd_addr: a,
            shape,
            v,
            pmod,
            color,
            clut,
            tex_addr: srca as u32 * 8,
            tex_w: if textured { tw as u32 } else { 0 },
            tex_h: if textured { th as u32 } else { 0 },
            flip_h,
            flip_v,
            gouraud,
            sys_clip: self.sys_clip,
            user_clip: self.user_clip,
        };
        (prim, extra)
    }

    // ---- savestates ----

    fn regs(&self) -> [u16; 14] {
        [
            self.tvmr,
            self.fbcr,
            // Preserve the old register block size and read legacy states.
            self.ptmr | (self.trigger_pending as u16) << 15,
            self.ewdr,
            self.ewlr,
            self.ewrr,
            self.l_ptm,
            self.l_fbcr,
            self.l_ewdr,
            self.l_ewlr,
            self.l_ewrr,
            self.edsr,
            self.lopr,
            self.copr,
        ]
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32(SNAP_MAGIC);
        w.bytes(&self.vram[..]);
        w.bytes(&self.fb[0][..]);
        w.bytes(&self.fb[1][..]);
        w.u8(self.draw_fb as u8);
        w.u16s(&self.regs());
        w.bool(self.fbcr_req);
        w.bool(self.erase_armed);
        w.bool(self.drawing);
        w.bool(self.end_pending);
        w.u32(self.cmd_addr);
        w.opt(self.ret_addr.map(|v| v as usize));
        w.u64(self.wait);
        let c: Vec<i32> = self
            .sys_clip
            .iter()
            .chain(&self.user_clip)
            .chain(&self.local)
            .copied()
            .collect();
        w.i32s(&c);
        w.bool(self.in_vblank);
        w.u64(self.vblank_clocks);
        w.bool(self.field_odd);
        w.u16s(&self.disp_area);
        w.u32(self.draw_cmds);
        w.u64(self.draw_clocks);
        w.u32(self.last_cmds);
        w.u64(self.last_clocks);
        w.u64(self.draws_started);
        w.u64(self.draws_ended);
        w.opt(self.latch_due.map(|v| v as usize));
        w.opt(self.vbe_due.map(|v| v as usize));
        w.u8(match self.vbe_sampled {
            None => 0,
            Some(false) => 1,
            Some(true) => 2,
        });
        w.u64(self.vbe_budget);
    }

    pub fn load(&mut self, r: &mut Reader) -> SnapResult<()> {
        let magic = r.u32()?;
        if magic != SNAP_MAGIC && magic != SNAP_MAGIC_V1 {
            return Err("vdp1: not a VDP1 state".into());
        }
        r.bytes_into(&mut self.vram[..])?;
        r.bytes_into(&mut self.fb[0][..])?;
        r.bytes_into(&mut self.fb[1][..])?;
        self.draw_fb = (r.u8()? & 1) as usize;
        let regs: [u16; 14] = r
            .u16s()?
            .try_into()
            .map_err(|_| "vdp1: bad register block".to_string())?;
        [
            self.tvmr,
            self.fbcr,
            self.ptmr,
            self.ewdr,
            self.ewlr,
            self.ewrr,
            self.l_ptm,
            self.l_fbcr,
            self.l_ewdr,
            self.l_ewlr,
            self.l_ewrr,
            self.edsr,
            self.lopr,
            self.copr,
        ] = regs;
        self.trigger_pending = self.ptmr & 0x8000 != 0;
        self.ptmr &= 3;
        self.fbcr_req = r.bool()?;
        self.erase_armed = r.bool()?;
        self.drawing = r.bool()?;
        self.end_pending = r.bool()?;
        self.cmd_addr = r.u32()?;
        self.ret_addr = r.opt()?.map(|v| v as u32);
        self.wait = r.u64()?;
        let c: [i32; 8] = r
            .i32s()?
            .try_into()
            .map_err(|_| "vdp1: bad clip block".to_string())?;
        self.sys_clip = [c[0], c[1]];
        self.user_clip = [c[2], c[3], c[4], c[5]];
        self.local = [c[6], c[7]];
        self.in_vblank = r.bool()?;
        self.vblank_clocks = r.u64()?;
        self.field_odd = r.bool()?;
        let d: [u16; 2] = r
            .u16s()?
            .try_into()
            .map_err(|_| "vdp1: bad display block".to_string())?;
        self.disp_area = d;
        self.draw_cmds = r.u32()?;
        self.draw_clocks = r.u64()?;
        self.last_cmds = r.u32()?;
        self.last_clocks = r.u64()?;
        self.draws_started = r.u64()?;
        self.draws_ended = r.u64()?;
        if magic == SNAP_MAGIC {
            self.latch_due = r.opt()?.map(|v| v as u32);
            self.vbe_due = r.opt()?.map(|v| v as u32);
            self.vbe_sampled = match r.u8()? {
                0 => None,
                v => Some(v == 2),
            };
            self.vbe_budget = r.u64()?;
        } else {
            self.latch_due = None;
            self.vbe_due = None;
            self.vbe_sampled = None;
            self.vbe_budget = 0;
        }
        self.prims.clear();
        self.log.clear();
        self.job = JobTrack::default();
        self.buf_job = [None, None];
        Ok(())
    }

    // ---- debugging ----

    pub fn debug_report(&self) -> String {
        use std::fmt::Write as _;
        let mut s = String::new();
        let _ = writeln!(
            s,
            "VDP1  TVMR={:04X} FBCR={:04X} PTMR={:04X} EWDR={:04X} EWLR={:04X} EWRR={:04X}",
            self.tvmr, self.fbcr, self.ptmr, self.ewdr, self.ewlr, self.ewrr
        );
        let _ = writeln!(
            s,
            "      EDSR={:04X} LOPR={:04X} COPR={:04X} MODR={:04X}  draw buffer {}  latched PTM={} FBCR={:04X}",
            self.edsr,
            self.lopr,
            self.copr,
            self.modr(),
            self.draw_fb,
            self.l_ptm,
            self.l_fbcr
        );
        let _ = writeln!(
            s,
            "      drawing={} next={:05X} sys clip={:?} user clip={:?} local={:?} field {}",
            self.drawing,
            self.cmd_addr,
            self.sys_clip,
            self.user_clip,
            self.local,
            if self.field_odd { "odd" } else { "even" }
        );
        let _ = writeln!(
            s,
            "      draws started {} ended {}; current {} commands / {} clocks; last {} commands / {} clocks; {} primitives",
            self.draws_started,
            self.draws_ended,
            self.draw_cmds,
            self.draw_clocks,
            self.last_cmds,
            self.last_clocks,
            self.prims.len()
        );
        const NAMES: [&str; 16] = [
            "normal",
            "scaled",
            "distorted",
            "?3",
            "polygon",
            "polyline",
            "line",
            "?7",
            "user clip",
            "sys clip",
            "local",
            "?B",
            "?C",
            "?D",
            "?E",
            "?F",
        ];
        for e in &self.log {
            let name = if e.ctrl & 0x8000 != 0 {
                "end"
            } else {
                NAMES[(e.ctrl & 15) as usize]
            };
            let jp = ["next", "assign", "call", "return"][((e.ctrl >> 12) & 3) as usize];
            let skip = if e.ctrl & 0x4000 != 0 { "skip " } else { "" };
            let _ = writeln!(
                s,
                "  {:05X}: {:04X} {:<9} {}{} pmod={:04X}",
                e.addr, e.ctrl, name, skip, jp, e.pmod
            );
        }
        s
    }

    /// Both frame buffers as 0x00RRGGBB images (RGB pixels in colour,
    /// palette pixels as grey levels of their low byte).
    pub fn debug_views(&self) -> Vec<(&'static str, usize, usize, Vec<u32>)> {
        let (w, h) = self.geometry();
        let (w, h) = (w as usize, h as usize);
        let bits8 = self.bits8();
        let view = |f: &[u8]| -> Vec<u32> {
            (0..w * h)
                .map(|i| {
                    if bits8 {
                        let g = f[i] as u32;
                        return g << 16 | g << 8 | g;
                    }
                    let c = u16::from_be_bytes([f[i * 2], f[i * 2 + 1]]);
                    if c & 0x8000 != 0 {
                        let e = |v: u16| ((v as u32 & 31) << 3) | ((v as u32 & 31) >> 2);
                        e(c) << 16 | e(c >> 5) << 8 | e(c >> 10)
                    } else {
                        let g = c as u32 & 0xFF;
                        g << 16 | g << 8 | g
                    }
                })
                .collect()
        };
        vec![
            ("vdp1 fb0", w, h, view(&self.fb[0][..])),
            ("vdp1 fb1", w, h, view(&self.fb[1][..])),
        ]
    }
}
