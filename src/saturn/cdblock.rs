//! The CD block: the Saturn's CD drive controller as the SH-2 sees it
//! through the CS2 registers on the A-bus (HIRQ, its mask, the command /
//! response registers CR1-CR4 and the data transfer port).
//!
//! Model, from Sega's CD communication interface manuals:
//! - The host writes a command into CR1-CR4; the write to CR4 starts it.
//!   The block answers in CR1-CR4 (status byte in CR1's high byte) and
//!   sets HIRQ.CMOK. When no answer waits to be read, the block puts its
//!   status into CR1-CR4 at every drive communication (the "periodic
//!   response", status flag PERI) and sets HIRQ.SCDQ.
//! - The drive (state, pickup FAD, play range, repeat count, 1x / 2x)
//!   reads one sector per 1/75 s (1/150 s for CD-ROM data at 2x). Data
//!   sectors go through the filter the CD device is connected to and land
//!   in a buffer partition (200 sectors, 24 filters / partitions); CD-DA
//!   sectors go to the sound output (`take_cdda`).
//! - The host fetches partition sectors through the data port at the get
//!   sector length (2048 / 2336 / 2340 / 2352) and can write sectors
//!   back (put), copy or move them between selectors.
//! - The block's own ISO 9660 file system (change / read directory, file
//!   information, read file).
//!
//! Time is counted in samples of 44.1 kHz (588 per sector at 1x). Every
//! state change happens in `run`, so the block depends only on the calls
//! made to it.

use std::collections::VecDeque;

use aruan_snap::{Reader, Result, Writer};

use super::disc::{FAD_OFFSET, SectorSource, Track};

/// `SATCDLOG=1`: every command with its answer and HIRQ on stderr.
fn cd_log() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var_os("SATCDLOG").is_some())
}

// HIRQ bits.
pub const CMOK: u16 = 1 << 0;
pub const DRDY: u16 = 1 << 1;
pub const CSCT: u16 = 1 << 2;
pub const BFUL: u16 = 1 << 3;
pub const PEND: u16 = 1 << 4;
pub const DCHG: u16 = 1 << 5;
pub const ESEL: u16 = 1 << 6;
pub const EHST: u16 = 1 << 7;
pub const ECPY: u16 = 1 << 8;
pub const EFLS: u16 = 1 << 9;
pub const SCDQ: u16 = 1 << 10;
pub const MPED: u16 = 1 << 11;
pub const MPCM: u16 = 1 << 12;
pub const MPST: u16 = 1 << 13;

/// HIRQ after power-on and after a soft reset (which keeps DCHG): CMOK
/// and every command end flag (ESEL, EHST, ECPY, EFLS, MPED) set.
pub const HIRQ_INIT: u16 = 0x0BC1;

// Status codes (CR1 bits 8-12) and flags.
pub const ST_BUSY: u8 = 0x00;
pub const ST_PAUSE: u8 = 0x01;
pub const ST_STANDBY: u8 = 0x02;
pub const ST_PLAY: u8 = 0x03;
pub const ST_SEEK: u8 = 0x04;
pub const ST_SCAN: u8 = 0x05;
pub const ST_OPEN: u8 = 0x06;
pub const ST_NODISC: u8 = 0x07;
pub const ST_RETRY: u8 = 0x08;
pub const ST_ERROR: u8 = 0x09;
pub const ST_FATAL: u8 = 0x0A;
/// Periodic response.
pub const ST_PERI: u8 = 0x20;
/// A data transfer waits for the host.
pub const ST_TRNS: u8 = 0x40;
/// The command could not be carried out now (drive status and report
/// are valid, the rest is not).
pub const ST_WAIT: u8 = 0x80;
/// The command was refused; the whole response is invalid.
pub const ST_REJECT: u8 = 0xFF;

/// Buffer size in sectors and the number of filters / partitions.
pub const BUF_SECTORS: usize = 200;
pub const SELECTORS: usize = 24;
/// "No connection" / "no partition" selector number.
const NUL: u8 = 0xFF;
/// "No change" / "all" 24-bit parameter.
const ALL24: u32 = 0xFF_FFFF;

/// Samples (44.1 kHz) per sector at 1x.
pub const SECTOR_SAMPLES: u32 = 588;
/// Periodic response outside PLAY: 16.7 ms.
const PERI_IDLE: u32 = 735;
/// Command latency: the block answers about 0.7 ms after CR4 is written.
/// Not documented as a number (only "within the specified time"); chosen.
pub const CMD_LATENCY: u32 = 30;
/// Seek time: 30 ms plus up to 150 ms over the full stroke of a 74
/// minute disc. Not documented; chosen as a deterministic estimate.
const SEEK_BASE: u32 = 1323;
const SEEK_STROKE: u64 = 6615;
const DISC_FADS: u64 = 333_000;
/// Disc authentication takes half a second. Not documented; chosen.
const AUTH_SAMPLES: u32 = 22_050;
/// Scan moves 15 sectors per 1/75 s. Not documented; chosen.
const SCAN_STEP: u32 = 15;
/// First sector of the program area (00:02:00).
const DISC_START: u32 = FAD_OFFSET;

/// One sector in the buffer: the raw 2352 bytes plus the header /
/// subheader fields the selector tests (subheader fields are 0 for
/// sectors that are not mode 2).
#[derive(Clone)]
struct Sector {
    fad: u32,
    file: u8,
    chan: u8,
    sub: u8,
    coding: u8,
    raw: Box<[u8; 2352]>,
}

impl Sector {
    fn from_raw(raw: Box<[u8; 2352]>, fad: u32) -> Sector {
        let h = if raw[15] == 2 {
            [raw[16], raw[17], raw[18], raw[19]]
        } else {
            [0; 4]
        };
        Sector {
            fad,
            file: h[0],
            chan: h[1],
            sub: h[2],
            coding: h[3],
            raw,
        }
    }

    /// The bytes the host gets at sector length `len`. At 2048, mode 1
    /// gives the user data after the header, mode 2 form 2 the 2324 bytes
    /// after the subheader, anything else the 2048 bytes after the
    /// subheader (the form 1 layout).
    fn bytes(&self, len: u16) -> &[u8] {
        match len {
            2048 if self.raw[15] == 1 => &self.raw[16..2064],
            2048 if self.raw[15] == 2 && self.sub & 0x20 != 0 => &self.raw[24..2348],
            2048 => &self.raw[24..2072],
            2336 => &self.raw[16..],
            2340 => &self.raw[12..],
            _ => &self.raw[..],
        }
    }
}

/// Where a host-written sector of each put length starts in the 2352-byte
/// layout (2048: after a zero header and subheader, the layout `bytes`
/// reads back).
fn put_offset(len: u16) -> usize {
    match len {
        2048 => 24,
        2336 => 16,
        2340 => 12,
        _ => 0,
    }
}

/// One filter: FAD range, subheader conditions, mode and its true
/// (partition) / false (filter) outputs.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
struct Filter {
    start: u32,
    count: u32,
    /// bit 0 file, 1 channel, 2 submode, 3 coding, 4 reverse subheader
    /// conditions, 6 FAD range.
    mode: u8,
    file: u8,
    chan: u8,
    sm_mask: u8,
    sm_val: u8,
    ci_mask: u8,
    ci_val: u8,
    t: u8,
    f: u8,
}

impl Filter {
    fn initial(n: usize) -> Filter {
        Filter {
            t: n as u8,
            f: NUL,
            ..Filter::default()
        }
    }

    fn clear_conditions(&mut self) {
        let (t, f) = (self.t, self.f);
        *self = Filter {
            t,
            f,
            ..Filter::default()
        };
    }

    /// True output when the FAD range (if selected) holds and the
    /// subheader conditions (if any selected) hold, reversed by mode bit
    /// 4. A range of 0 sectors passes nothing.
    fn passes(&self, s: &Sector) -> bool {
        if self.mode & 0x40 != 0
            && !(self.count != 0 && s.fad >= self.start && s.fad - self.start < self.count)
        {
            return false;
        }
        if self.mode & 0x0F == 0 {
            return true;
        }
        let mut ok = true;
        if self.mode & 1 != 0 {
            ok &= s.file == self.file;
        }
        if self.mode & 2 != 0 {
            ok &= s.chan == self.chan;
        }
        if self.mode & 4 != 0 {
            ok &= s.sub & self.sm_mask == self.sm_val;
        }
        if self.mode & 8 != 0 {
            ok &= s.coding & self.ci_mask == self.ci_val;
        }
        ok ^ (self.mode & 0x10 != 0)
    }
}

/// One file of the directory table (the 12 bytes the block reports).
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct FileInfo {
    pub fad: u32,
    pub size: u32,
    pub unit: u8,
    pub gap: u8,
    pub file: u8,
    /// bit 1 directory; bits 3-7 the CD-ROM XA attributes (form 1, form
    /// 2, interleaved, CD-DA, directory).
    pub attr: u8,
}

impl FileInfo {
    fn is_dir(&self) -> bool {
        self.attr & 0x82 != 0
    }

    fn words(&self, out: &mut Vec<u16>) {
        out.extend_from_slice(&[
            (self.fad >> 16) as u16,
            self.fad as u16,
            (self.size >> 16) as u16,
            self.size as u16,
            u16::from_be_bytes([self.unit, self.gap]),
            u16::from_be_bytes([self.file, self.attr]),
        ]);
    }
}

/// Files held besides the directory itself and its parent.
const HELD_FILES: u32 = 254;

/// What the data port is serving.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Xfer {
    None,
    /// Words built by the command (TOC, subcode, file information).
    Info,
    /// Partition sectors (`xfer_del`: get then delete).
    Get,
    /// Host writes sectors into a filter.
    Put,
}

fn p24(hi: u16, lo: u16) -> u32 {
    ((hi as u32 & 0xFF) << 16) | lo as u32
}

fn bcd(v: u8) -> u32 {
    (v >> 4) as u32 * 10 + (v & 15) as u32
}

pub struct CdBlock {
    disc: Option<Box<dyn SectorSource>>,
    tray_open: bool,
    hirq: u16,
    mask: u16,
    /// CR1-CR4 as the host sees them.
    cr: [u16; 4],
    /// The command in flight and the samples until its answer (0 = none).
    cmd: [u16; 4],
    cmd_left: u32,
    /// An answer sits in CR1-CR4 and CR4 has not been read since: the
    /// periodic response waits.
    resp_unread: bool,
    /// Periodic responses run (from the first command on; at power-on the
    /// registers keep the "CDBLOCK" signature).
    peri_on: bool,
    peri_left: u32,
    /// Samples to the next subcode Q update (SCDQ).
    scdq_left: u32,

    // Drive.
    state: u8,
    fad: u32,
    target: u32,
    seek_left: u32,
    seek_play: bool,
    /// Samples into the sector at `fad` (PLAY) or into the scan step.
    sect_pos: u32,
    play_start: u32,
    /// Last sector of the play range (inclusive).
    play_end: u32,
    rep_max: u8,
    rep_cnt: u8,
    /// 1 or 2 (CD-ROM data rate; CD-DA always plays at 1x).
    speed: u8,
    /// PAUSE -> STANDBY after this many seconds (0 = 180).
    standby: u16,
    pause_left: u64,
    ecc: u8,
    retry: u8,
    init_flags: u8,
    /// PLAY held because the buffer is full (reported as PAUSE).
    stalled: bool,
    scan_rev: bool,
    /// The pickup was sent home (stop): the report is invalid.
    home: bool,

    // Selector.
    filters: [Filter; SELECTORS],
    parts: Vec<Vec<Sector>>,
    used: usize,
    cd_conn: u8,
    last_dest: u8,
    get_len: u16,
    put_len: u16,
    act_size: u32,
    search: (u8, u16, u32),
    copy_err: u8,

    // Data port.
    xfer: Xfer,
    xfer_buf: Vec<u16>,
    xfer_pos: u32,
    xfer_part: u8,
    xfer_spos: u16,
    xfer_n: u16,
    xfer_del: bool,

    // File system: the whole current directory (entry 0 itself, 1 its
    // parent) and the first held file id.
    dir: Vec<FileInfo>,
    dir_valid: bool,
    scope: u32,
    file_read: bool,

    /// 0 none / not yet, 1 audio CD, 2 data CD, 3 not authentic, 4 Saturn
    /// disc.
    auth: u8,
    auth_left: u32,

    cdda: Vec<i16>,
    /// The CD-DA sector being played (a cache of the disc, not saved).
    abuf: Box<[u8; 2352]>,
    abuf_fad: u32,
    log: VecDeque<[u16; 4]>,
    /// Samples run since power-on (diagnostics only, not saved).
    clock: u64,
}

impl Default for CdBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl CdBlock {
    /// Power-on: no disc, CR1-CR4 show "CDBLOCK" ('C', 'DB', 'LO', 'CK').
    pub fn new() -> CdBlock {
        let mut cd = CdBlock {
            disc: None,
            tray_open: false,
            hirq: HIRQ_INIT,
            mask: 0,
            cr: [0x0043, 0x4442, 0x4C4F, 0x434B],
            cmd: [0; 4],
            cmd_left: 0,
            resp_unread: false,
            peri_on: false,
            peri_left: PERI_IDLE,
            scdq_left: PERI_IDLE,
            state: ST_NODISC,
            fad: DISC_START,
            target: DISC_START,
            seek_left: 0,
            seek_play: false,
            sect_pos: 0,
            play_start: DISC_START,
            play_end: DISC_START,
            rep_max: 0,
            rep_cnt: 0,
            speed: 2,
            standby: 0,
            pause_left: 0,
            ecc: 0,
            retry: 0,
            init_flags: 0,
            stalled: false,
            scan_rev: false,
            home: false,
            filters: [Filter::default(); SELECTORS],
            parts: vec![Vec::new(); SELECTORS],
            used: 0,
            cd_conn: NUL,
            last_dest: NUL,
            get_len: 2048,
            put_len: 2048,
            act_size: 0,
            search: (0, 0, 0),
            copy_err: 0,
            xfer: Xfer::None,
            xfer_buf: Vec::new(),
            xfer_pos: 0,
            xfer_part: 0,
            xfer_spos: 0,
            xfer_n: 0,
            xfer_del: false,
            dir: Vec::new(),
            dir_valid: false,
            scope: 2,
            file_read: false,
            auth: 0,
            auth_left: 0,
            cdda: Vec::new(),
            abuf: Box::new([0; 2352]),
            abuf_fad: u32::MAX,
            log: VecDeque::new(),
            clock: 0,
        };
        cd.reset_host();
        cd
    }

    /// Closes the tray on `disc`: the TOC is read and the drive pauses at
    /// the start of the disc.
    pub fn insert(&mut self, disc: Box<dyn SectorSource>) {
        self.disc = Some(disc);
        self.tray_open = false;
        self.auth = 0;
        self.auth_left = 0;
        self.home = false;
        self.abuf_fad = u32::MAX;
        self.dir_valid = false;
        self.dir.clear();
        self.fad = DISC_START;
        self.set_play_default();
        self.enter_pause();
    }

    /// Swaps the disc source without touching any state (re-attaching the
    /// disc after `load`).
    pub fn attach(&mut self, disc: Box<dyn SectorSource>) {
        self.disc = Some(disc);
        self.abuf_fad = u32::MAX;
    }

    /// Opens the tray and takes the disc out.
    pub fn eject(&mut self) {
        self.disc = None;
        self.open_tray();
    }

    pub fn irq(&self) -> bool {
        self.hirq & self.mask != 0
    }

    pub fn hirq(&self) -> u16 {
        self.hirq
    }

    /// Drive status code (`ST_*`).
    pub fn status(&self) -> u8 {
        self.status_code()
    }

    pub fn fad(&self) -> u32 {
        self.fad
    }

    // ---- bus ----------------------------------------------------------

    /// The data port: 0x18000-0x1FFFF and 0x98000-0x9FFFF, plus offset 0
    /// of the register block. Registers repeat every 0x40 bytes through
    /// 0x90000-0x97FFF. Mirror spans not documented; chosen.
    fn is_data(o: u32) -> bool {
        (0x18000..0x20000).contains(&o)
            || (0x98000..0xA0000).contains(&o)
            || ((0x90000..0x98000).contains(&o) && o & 0x3C == 0)
    }

    fn is_reg(o: u32) -> bool {
        (0x90000..0x98000).contains(&o)
    }

    pub fn read16(&mut self, off: u32) -> u16 {
        let o = off & 0xFFFFE;
        if Self::is_data(o) {
            return self.data_read();
        }
        if !Self::is_reg(o) {
            return 0;
        }
        match o & 0x3C {
            0x08 => self.hirq,
            0x0C => self.mask,
            0x18 => self.cr[0],
            0x1C => self.cr[1],
            0x20 => self.cr[2],
            0x24 => {
                self.resp_unread = false;
                self.cr[3]
            }
            _ => 0,
        }
    }

    pub fn write16(&mut self, off: u32, v: u16) {
        let o = off & 0xFFFFE;
        if Self::is_data(o) {
            self.data_write(v);
            return;
        }
        if !Self::is_reg(o) {
            return;
        }
        match o & 0x3C {
            // Writing 0 clears a bit, 1 leaves it.
            0x08 => self.hirq &= v,
            0x0C => self.mask = v,
            0x18 => self.cr[0] = v,
            0x1C => self.cr[1] = v,
            0x20 => self.cr[2] = v,
            0x24 => {
                self.cr[3] = v;
                // A command written before the previous one was answered
                // replaces it. Not documented; chosen.
                self.cmd = self.cr;
                self.cmd_left = CMD_LATENCY;
                self.resp_unread = false;
            }
            _ => {}
        }
    }

    /// Longword access: two words, the first in the high half.
    pub fn read32(&mut self, off: u32) -> u32 {
        let o2 = if Self::is_data(off & 0xFFFFE) {
            off
        } else {
            off + 2
        };
        let hi = self.read16(off) as u32;
        hi << 16 | self.read16(o2) as u32
    }

    pub fn write32(&mut self, off: u32, v: u32) {
        let o2 = if Self::is_data(off & 0xFFFFE) {
            off
        } else {
            off + 2
        };
        self.write16(off, (v >> 16) as u16);
        self.write16(o2, v as u16);
    }

    /// Words past the end of a transfer read as 0 (dummy data); every word
    /// moved counts toward what End data transfer reports.
    fn data_read(&mut self) -> u16 {
        let v = match self.xfer {
            Xfer::Info | Xfer::Get => self
                .xfer_buf
                .get(self.xfer_pos as usize)
                .copied()
                .unwrap_or(0),
            _ => 0,
        };
        if self.xfer != Xfer::None {
            self.xfer_pos = self.xfer_pos.saturating_add(1);
        }
        v
    }

    fn data_write(&mut self, v: u16) {
        if self.xfer == Xfer::Put {
            let cap = self.xfer_n as usize * self.put_len as usize / 2;
            if self.xfer_buf.len() < cap {
                self.xfer_buf.push(v);
            }
            self.xfer_pos = self.xfer_pos.saturating_add(1);
        }
    }

    // ---- time ---------------------------------------------------------

    fn tracks(&self) -> &[Track] {
        match self.disc.as_ref() {
            Some(d) => d.tracks(),
            None => &[],
        }
    }

    /// The track holding `fad`; in a pregap (INDEX 00, before `start`) the
    /// track that follows it; past the last track the last one.
    fn track_at(&self, fad: u32) -> Option<&Track> {
        let t = self.tracks();
        t.iter()
            .find(|t| fad >= t.start && fad - t.start < t.sectors)
            .or_else(|| t.iter().find(|t| t.start > fad))
            .or(t.last())
    }

    fn is_audio(&self, fad: u32) -> bool {
        self.track_at(fad).is_some_and(|t| t.audio)
    }

    fn lead_out(&self) -> u32 {
        self.disc.as_ref().map_or(DISC_START, |d| d.lead_out())
    }

    /// Samples per sector at the pickup: CD-DA always 1x.
    fn period(&self) -> u32 {
        if self.is_audio(self.fad) {
            SECTOR_SAMPLES
        } else {
            SECTOR_SAMPLES / self.speed.max(1) as u32
        }
    }

    /// Periodic response interval: one drive communication per sector
    /// while playing (13.3 ms at 1x, 6.7 ms at 2x), 16.7 ms otherwise.
    fn peri_period(&self) -> u32 {
        if self.state == ST_PLAY && !self.stalled {
            self.period()
        } else {
            PERI_IDLE
        }
    }

    /// Samples until the next scheduled change; `u32::MAX` if none.
    pub fn until_event(&self) -> u32 {
        let mut n = u32::MAX;
        if self.cmd_left > 0 {
            n = n.min(self.cmd_left);
        }
        if self.peri_on {
            n = n.min(self.peri_left.max(1)).min(self.scdq_left.max(1));
        }
        if self.auth_left > 0 {
            n = n.min(self.auth_left);
        }
        match self.state {
            ST_SEEK => n = n.min(self.seek_left.max(1)),
            ST_PLAY if !self.stalled => {
                n = n.min(self.period().saturating_sub(self.sect_pos).max(1))
            }
            ST_SCAN => n = n.min(SECTOR_SAMPLES.saturating_sub(self.sect_pos).max(1)),
            ST_PAUSE if self.pause_left > 0 => {
                n = n.min(self.pause_left.min(u32::MAX as u64) as u32)
            }
            _ => {}
        }
        n
    }

    /// Advances time by `samples` periods of 44.1 kHz.
    pub fn run(&mut self, samples: u32) {
        let mut left = samples;
        while left > 0 {
            let step = left.min(self.until_event());
            self.advance(step);
            left -= step;
        }
    }

    fn advance(&mut self, step: u32) {
        self.clock += step as u64;
        match self.state {
            ST_PLAY if !self.stalled => {
                let audio = self.is_audio(self.fad);
                if audio {
                    self.emit_audio(step);
                }
                self.sect_pos += step;
                if self.sect_pos >= self.period() {
                    self.sect_pos = 0;
                    self.sector_done(audio);
                }
            }
            ST_SCAN => {
                self.sect_pos += step;
                if self.sect_pos >= SECTOR_SAMPLES {
                    self.sect_pos = 0;
                    self.scan_step();
                }
            }
            ST_SEEK => {
                self.seek_left = self.seek_left.saturating_sub(step);
                if self.seek_left == 0 {
                    self.seek_done();
                }
            }
            ST_PAUSE if self.pause_left > 0 => {
                self.pause_left = self.pause_left.saturating_sub(step as u64);
                if self.pause_left == 0 {
                    self.state = ST_STANDBY;
                }
            }
            _ => {}
        }
        if self.auth_left > 0 {
            self.auth_left = self.auth_left.saturating_sub(step);
            if self.auth_left == 0 {
                self.auth = self.judge_disc();
                self.hirq |= EFLS;
            }
        }
        if self.cmd_left > 0 {
            self.cmd_left = self.cmd_left.saturating_sub(step);
            if self.cmd_left == 0 {
                self.execute();
            }
        }
        // SCDQ: subcode Q is updated at every drive communication, on the
        // drive's own cadence (6.7 / 13.3 / 16.7 ms), which commands do not
        // restart. The file library of Virtua Cop, Marvel Super Heroes vs.
        // SF and X-Men vs. SF polls Get Sector Number faster than that and
        // advances a read only when SCDQ shows a new status: tied to the
        // periodic response (restarted by every answer) it never rose.
        if self.peri_on {
            self.scdq_left = self.scdq_left.saturating_sub(step);
            if self.scdq_left == 0 {
                if self.disc.is_some() && !self.tray_open {
                    self.hirq |= SCDQ;
                }
                self.scdq_left = self.peri_period();
            }
        }
        if self.peri_on {
            self.peri_left = self.peri_left.saturating_sub(step);
            if self.peri_left == 0 {
                // Not updated while an answer waits to be read.
                if !self.resp_unread {
                    self.cr = self.report(ST_PERI);
                }
                self.peri_left = self.peri_period();
            }
        }
    }

    fn emit_audio(&mut self, step: u32) {
        if self.abuf_fad != self.fad {
            let fad = self.fad;
            let ok = self
                .disc
                .as_mut()
                .is_some_and(|d| d.read_raw(fad, &mut self.abuf));
            if !ok {
                self.abuf.fill(0);
            }
            self.abuf_fad = fad;
        }
        let from = self.sect_pos.min(SECTOR_SAMPLES) as usize;
        let to = (self.sect_pos + step).min(SECTOR_SAMPLES) as usize;
        for b in self.abuf[from * 4..to * 4].as_chunks::<4>().0 {
            self.cdda.push(i16::from_le_bytes([b[0], b[1]]));
            self.cdda.push(i16::from_le_bytes([b[2], b[3]]));
        }
    }

    /// Interleaved stereo 44.1 kHz CD-DA produced since the last call.
    pub fn take_cdda(&mut self, out: &mut Vec<i16>) {
        out.append(&mut self.cdda);
    }

    /// A sector the source cannot give comes back as zeros (what the drive
    /// hands on is not documented; chosen).
    fn read_sector(&mut self, fad: u32) -> Box<[u8; 2352]> {
        let mut raw = Box::new([0u8; 2352]);
        if !self
            .disc
            .as_mut()
            .is_some_and(|d| d.read_raw(fad, &mut raw))
        {
            raw.fill(0);
        }
        raw
    }

    /// The sector at the pickup has passed: data goes through the selector
    /// (a full buffer holds the drive on this sector), then the pickup moves
    /// on and the end of the play range is checked. CD-DA sectors are not
    /// buffered.
    fn sector_done(&mut self, audio: bool) {
        if !audio {
            if self.used >= BUF_SECTORS {
                self.stalled = true;
                self.hirq |= BFUL;
                return;
            }
            let fad = self.fad;
            let raw = self.read_sector(fad);
            let s = Sector::from_raw(raw, fad);
            if let Some(p) = self.route(self.cd_conn, s) {
                self.last_dest = p;
            }
            self.hirq |= CSCT;
        }
        self.fad += 1;
        if self.fad > self.play_end {
            self.end_of_range();
        }
    }

    /// Repeat while the count is under the maximum (0Fh: for ever; the
    /// count stops at 0Eh), else PAUSE at end + 1 with PEND.
    fn end_of_range(&mut self) {
        if self.rep_max == 0x0F || self.rep_cnt < self.rep_max {
            if self.rep_cnt < 0x0E {
                self.rep_cnt += 1;
            }
            let s = self.play_start;
            self.begin_seek(s, true);
        } else {
            self.enter_pause();
            self.hirq |= PEND;
            if self.file_read {
                self.file_read = false;
                self.hirq |= EFLS;
            }
        }
    }

    fn scan_step(&mut self) {
        let lo = self.play_start.max(DISC_START);
        let hi = self.play_end;
        let next = if self.scan_rev {
            self.fad.checked_sub(SCAN_STEP)
        } else {
            Some(self.fad + SCAN_STEP)
        };
        match next {
            Some(f) if f >= lo && f <= hi => self.fad = f,
            _ => {
                self.fad = if self.scan_rev {
                    lo
                } else {
                    hi.min(self.lead_out())
                };
                self.enter_pause();
                if self.rep_max == 0 {
                    self.hirq |= PEND;
                }
            }
        }
    }

    fn seek_time(&self, from: u32, to: u32) -> u32 {
        if from == to {
            return 1;
        }
        let d = from.abs_diff(to) as u64;
        SEEK_BASE + (d.min(DISC_FADS) * SEEK_STROKE / DISC_FADS) as u32
    }

    fn begin_seek(&mut self, to: u32, play: bool) {
        self.seek_left = self.seek_time(self.fad, to);
        self.target = to;
        self.seek_play = play;
        self.state = ST_SEEK;
        self.sect_pos = 0;
        self.stalled = false;
        self.home = false;
    }

    fn seek_done(&mut self) {
        self.fad = self.target;
        if self.seek_play {
            self.start_play();
        } else {
            self.enter_pause();
        }
    }

    fn start_play(&mut self) {
        self.sect_pos = 0;
        self.stalled = false;
        if self.play_end < self.play_start || self.fad > self.play_end {
            self.enter_pause();
        } else {
            self.state = ST_PLAY;
        }
    }

    fn enter_pause(&mut self) {
        self.state = ST_PAUSE;
        self.stalled = false;
        self.sect_pos = 0;
        let secs = if self.standby == 0 {
            180
        } else {
            self.standby as u64
        };
        self.pause_left = secs * 44_100;
    }

    /// The buffer has room again: a drive held on a full buffer reads on.
    fn unstall(&mut self) {
        if self.stalled && self.used < BUF_SECTORS {
            self.stalled = false;
        }
    }

    fn open_tray(&mut self) {
        self.tray_open = true;
        self.state = ST_OPEN;
        self.stalled = false;
        self.file_read = false;
        self.auth = 0;
        self.auth_left = 0;
        self.dir_valid = false;
        self.dir.clear();
        self.hirq |= DCHG | EFLS;
    }

    /// A drive command closes an open tray: the TOC is read and the drive
    /// pauses at the start of the disc (or reports no disc). The tray
    /// closes at once here (the mechanism's time is not modelled; chosen).
    /// False when there is nothing to drive.
    fn close_tray(&mut self) -> bool {
        if self.tray_open {
            self.tray_open = false;
            if self.disc.is_some() {
                self.fad = DISC_START;
                self.enter_pause();
            } else {
                self.state = ST_NODISC;
            }
        }
        self.disc.is_some()
    }

    /// Authentication result: audio-only disc 1, a data disc whose first
    /// data sector starts with the Saturn system ID 4, other data discs 2.
    /// (The protection ring is not on images; chosen.)
    fn judge_disc(&mut self) -> u8 {
        let Some(d) = self.disc.as_ref() else {
            return 0;
        };
        if d.tracks().iter().all(|t| t.audio) {
            return 1;
        }
        let first = d
            .tracks()
            .iter()
            .find(|t| !t.audio)
            .map_or(DISC_START, |t| t.start);
        let raw = self.read_sector(first);
        let user = if raw[15] == 2 {
            &raw[24..40]
        } else {
            &raw[16..32]
        };
        if user == b"SEGA SEGASATURN " { 4 } else { 2 }
    }

    // ---- selector -----------------------------------------------------

    /// Passes a sector into filter `start` and follows false outputs; it
    /// lands in the first true output's partition or is erased.
    fn route(&mut self, start: u8, s: Sector) -> Option<u8> {
        let mut f = start;
        for _ in 0..SELECTORS {
            let flt = *self.filters.get(f as usize)?;
            if flt.passes(&s) {
                let p = flt.t as usize;
                if p >= SELECTORS || self.used >= BUF_SECTORS {
                    return None;
                }
                self.parts[p].push(s);
                self.used += 1;
                return Some(p as u8);
            }
            f = flt.f;
        }
        None
    }

    fn clear_part(&mut self, p: usize) {
        self.used -= self.parts[p].len();
        self.parts[p].clear();
    }

    /// Selector initial values: buffer empty, filter n's true output to
    /// partition n, false outputs and the CD device unconnected.
    fn reset_selectors(&mut self) {
        for p in 0..SELECTORS {
            self.clear_part(p);
        }
        for (i, f) in self.filters.iter_mut().enumerate() {
            *f = Filter::initial(i);
        }
        self.cd_conn = NUL;
        self.last_dest = NUL;
        self.unstall();
    }

    /// Host information back to its initial values (soft reset): selector,
    /// buffer, sector lengths, file system, transfers, drive parameters,
    /// play range.
    fn reset_host(&mut self) {
        self.reset_selectors();
        self.get_len = 2048;
        self.put_len = 2048;
        self.act_size = 0;
        self.search = (0, 0, 0);
        self.copy_err = 0;
        self.xfer = Xfer::None;
        self.xfer_buf.clear();
        self.xfer_pos = 0;
        self.dir.clear();
        self.dir_valid = false;
        self.scope = 2;
        self.file_read = false;
        self.speed = 2;
        self.standby = 0;
        self.ecc = 0;
        self.retry = 0;
        self.init_flags = 0;
        self.rep_max = 0;
        self.rep_cnt = 0;
        self.set_play_default();
    }

    fn set_play_default(&mut self) {
        self.play_start = DISC_START;
        self.play_end = self.lead_out().saturating_sub(1).max(DISC_START);
    }

    /// Sector position / count against a partition (FFFFh = last / to the
    /// end). None for an empty partition or a range outside it (WAIT).
    fn range(&self, part: u8, spos: u16, n: u16) -> Option<(usize, usize)> {
        let cnt = self.parts.get(part as usize)?.len();
        if cnt == 0 {
            return None;
        }
        let sp = if spos == 0xFFFF {
            cnt - 1
        } else {
            spos as usize
        };
        if sp >= cnt {
            return None;
        }
        let num = if n == 0xFFFF { cnt - sp } else { n as usize };
        if num == 0 || sp + num > cnt {
            return None;
        }
        Some((sp, num))
    }

    // ---- responses ----------------------------------------------------

    fn status_code(&self) -> u8 {
        if self.state == ST_PLAY && self.stalled {
            ST_PAUSE
        } else {
            self.state
        }
    }

    /// Ctrl/ADR, track number and index at `fad` (lead-out = track AAh).
    fn locate(&self, fad: u32) -> (u8, u8, u8) {
        if self.disc.is_none() {
            return (0xFF, 0xFF, 0xFF);
        }
        if fad >= self.lead_out() {
            let c = self.tracks().last().map_or(0x41, |t| t.ctrl_adr);
            return (c, 0xAA, 1);
        }
        match self.track_at(fad) {
            Some(t) => (t.ctrl_adr, t.number, if fad < t.start { 0 } else { 1 }),
            None => (0xFF, 0xFF, 0xFF),
        }
    }

    /// Status byte plus the CD report: CD-ROM flag (80h) / repeat count,
    /// Ctrl/ADR, track, index, FAD (the target while seeking). BUSY / OPEN /
    /// NODISC / ERROR and a pickup sent home report FFh fields, FFFFFFh.
    fn report_as(&self, status: u8, flags: u8) -> [u16; 4] {
        let st = (status | flags) as u16;
        let invalid = matches!(status, ST_BUSY | ST_OPEN | ST_NODISC | ST_ERROR | ST_FATAL)
            || (status == ST_STANDBY && self.home);
        if invalid || self.disc.is_none() {
            return [st << 8 | 0xFF, 0xFFFF, 0xFFFF, 0xFFFF];
        }
        let pos = if status == ST_SEEK {
            self.target
        } else {
            self.fad
        };
        let (ctrl, tno, idx) = self.locate(pos);
        let rom: u16 = if status == ST_PLAY && !self.is_audio(pos) {
            0x80
        } else {
            0
        };
        [
            st << 8 | rom | (self.rep_cnt & 15) as u16,
            u16::from_be_bytes([ctrl, tno]),
            u16::from_be_bytes([idx, (pos >> 16) as u8]),
            pos as u16,
        ]
    }

    fn report(&self, flags: u8) -> [u16; 4] {
        self.report_as(self.status_code(), flags)
    }

    fn st(&self) -> u16 {
        (self.status_code() as u16) << 8
    }

    fn respond(&mut self, r: [u16; 4]) {
        self.cr = r;
        self.hirq |= CMOK;
        self.resp_unread = true;
        self.peri_on = true;
        self.peri_left = self.peri_period();
    }

    fn reject(&mut self) {
        self.respond([0xFFFF; 4]);
    }

    fn wait(&mut self) {
        let r = self.report(ST_WAIT);
        self.respond(r);
    }

    fn ok(&mut self) {
        let r = self.report(0);
        self.respond(r);
    }

    /// Drive commands answer BUSY (the change shows in later reports).
    fn busy(&mut self) {
        let r = self.report_as(ST_BUSY, 0);
        self.respond(r);
    }

    fn open_xfer(&mut self, kind: Xfer, words: Vec<u16>) {
        self.xfer = kind;
        self.xfer_buf = words;
        self.xfer_pos = 0;
        self.hirq |= DRDY;
    }

    /// Ends the open transfer; returns the words the block counts as
    /// transferred (FFFFFFh: none open). Sectors of a get then delete go
    /// now; put sectors (zero-filled past what was written) enter their
    /// filter now.
    fn end_xfer(&mut self) -> u32 {
        let kind = std::mem::replace(&mut self.xfer, Xfer::None);
        let n = match kind {
            Xfer::None => return ALL24,
            Xfer::Info => self.xfer_pos.min(self.xfer_buf.len() as u32),
            Xfer::Get => {
                let n = self.xfer_pos.min(self.xfer_buf.len() as u32);
                if self.xfer_del {
                    let (p, sp, num) = (
                        self.xfer_part as usize,
                        self.xfer_spos as usize,
                        self.xfer_n as usize,
                    );
                    let end = (sp + num).min(self.parts[p].len());
                    if sp < end {
                        self.parts[p].drain(sp..end);
                        self.used -= end - sp;
                    }
                    self.unstall();
                }
                self.hirq |= EHST;
                n
            }
            Xfer::Put => {
                let len = self.put_len as usize;
                let mut bytes: Vec<u8> =
                    self.xfer_buf.iter().flat_map(|w| w.to_be_bytes()).collect();
                let n = self.xfer_pos.min(self.xfer_buf.len() as u32);
                bytes.resize(self.xfer_n as usize * len, 0);
                let off = put_offset(self.put_len);
                for chunk in bytes.chunks(len) {
                    let mut raw = Box::new([0u8; 2352]);
                    raw[off..off + len].copy_from_slice(chunk);
                    let fad = if off <= 12 {
                        (bcd(raw[12]) * 60 + bcd(raw[13])) * 75 + bcd(raw[14])
                    } else {
                        0
                    };
                    let s = Sector::from_raw(raw, fad);
                    self.route(self.xfer_part, s);
                }
                self.hirq |= EHST;
                n
            }
        };
        self.xfer_buf.clear();
        self.xfer_pos = 0;
        n
    }

    // ---- positions ----------------------------------------------------

    fn track_no(&self, tno: u8, first: bool) -> Option<Track> {
        let t = self.tracks();
        let (lo, hi) = (t.first()?.number, t.last()?.number);
        let n = if tno == 0 {
            if first { lo } else { hi }
        } else {
            tno.clamp(lo, hi)
        };
        t.iter().find(|t| t.number == n).or(t.first()).cloned()
    }

    /// Start / seek position: FAD (bit 23) clamped to the disc, track /
    /// index (the track start: `Track` only knows INDEX 01, other indexes
    /// use it too; chosen), or 0 = disc start.
    fn start_pos(&self, p: u32) -> u32 {
        if p & 0x80_0000 != 0 {
            (p & 0x7F_FFFF).clamp(DISC_START, self.lead_out())
        } else if p == 0 {
            DISC_START
        } else {
            self.track_no((p >> 8) as u8, true)
                .map_or(DISC_START, |t| t.start)
        }
    }

    /// End position: a FAD sector count from `start`, a track (to its end),
    /// or 0 = disc end.
    fn end_pos(&self, p: u32, start: u32) -> u32 {
        let last = self.lead_out().saturating_sub(1);
        if p & 0x80_0000 != 0 {
            (start + (p & 0x7F_FFFF)).saturating_sub(1).min(last)
        } else if p == 0 {
            last
        } else {
            self.track_no((p >> 8) as u8, false)
                .map_or(last, |t| (t.start + t.sectors).saturating_sub(1).min(last))
        }
    }

    // ---- commands -----------------------------------------------------

    fn execute(&mut self) {
        let c = self.cmd;
        if self.log.len() == 16 {
            self.log.pop_front();
        }
        self.log.push_back(c);
        self.dispatch(c);
        if cd_log() {
            eprintln!(
                "cd {:>10} {:04X} {:04X} {:04X} {:04X} -> {:04X} {:04X} {:04X} {:04X} hirq {:04X} {}",
                self.clock,
                c[0],
                c[1],
                c[2],
                c[3],
                self.cr[0],
                self.cr[1],
                self.cr[2],
                self.cr[3],
                self.hirq,
                self.used
            );
        }
    }

    fn dispatch(&mut self, c: [u16; 4]) {
        let lo = c[0] & 0xFF;
        let sel = (c[2] >> 8) as u8;
        match c[0] >> 8 {
            // Get CD status.
            0x00 => self.ok(),
            // Get hardware info: CR2 = hardware flags (no MPEG card, no
            // error) << 8 | block version, CR3 = MPEG version, CR4 = drive
            // info << 8 | revision. Version numbers not documented; chosen:
            // block 1, drive 1, revision 0.
            0x01 => {
                let st = self.st();
                self.respond([st, 0x0001, 0x0000, 0x0100]);
            }
            // Get TOC: 102 longwords through the data port (CR2 = 204
            // words).
            0x02 => {
                if self.disc.is_none() || self.tray_open {
                    return self.wait();
                }
                let words = self.toc_words();
                self.end_xfer();
                self.open_xfer(Xfer::Info, words);
                let st = self.st() | (ST_TRNS as u16) << 8;
                self.respond([st, 0xCC, 0, 0]);
            }
            // Get session info (CR1 low = session): 0 = the disc (CR3 high
            // session count, lead-out FAD), n = session n's start. Images
            // hold one session.
            0x03 => {
                if self.disc.is_none() || self.tray_open {
                    return self.wait();
                }
                let st = self.st();
                let (n, fad) = match lo {
                    0 => (1u32, self.lead_out()),
                    1 => (1, 0),
                    _ => (0xFF, ALL24),
                };
                self.respond([st, 0, (n << 8 | fad >> 16) as u16, fad as u16]);
            }
            0x04 => self.cmd_init(c),
            // Open tray: DCHG and EFLS.
            0x05 => {
                self.open_tray();
                self.ok();
            }
            // End data transfer: the words transferred (FFFFFFh: none).
            0x06 => {
                let n = self.end_xfer();
                let st = self.st();
                self.respond([st | (n >> 16) as u16 & 0xFF, n as u16, 0, 0]);
            }
            0x10 => self.cmd_play(c),
            // Seek (CR1 low + CR2): FFFFFFh pauses, 0 stops (pickup home,
            // STANDBY), else a position (PAUSE there).
            0x11 => {
                if !self.close_tray() {
                    return self.ok();
                }
                self.file_read = false;
                let p = p24(c[0], c[1]);
                if p == ALL24 {
                    if self.state == ST_SEEK {
                        self.fad = self.target;
                    }
                    self.enter_pause();
                } else if p == 0 {
                    self.state = ST_STANDBY;
                    self.home = true;
                    self.stalled = false;
                    self.fad = DISC_START;
                } else {
                    let to = self.start_pos(p);
                    self.begin_seek(to, false);
                }
                self.busy();
            }
            // Scan: CR1 low byte 0 forward, 1 reverse, until a drive command
            // or the play range's edge. CD-ROM sectors are not read; sound
            // is muted (the -12 dB scan sound is not produced; chosen).
            0x12 => {
                if !self.close_tray() {
                    return self.ok();
                }
                self.scan_rev = lo & 1 != 0;
                self.state = ST_SCAN;
                self.sect_pos = 0;
                self.stalled = false;
                self.busy();
            }
            // Get subcode: 0 = Q (5 words), 1 = R-W (WAIT: images carry no
            // R-W packs, an empty pack buffer answers WAIT).
            0x20 => {
                if lo != 0 || self.disc.is_none() || self.tray_open {
                    return self.wait();
                }
                let words = self.subcode_q();
                self.end_xfer();
                self.open_xfer(Xfer::Info, words);
                let st = self.st() | (ST_TRNS as u16) << 8;
                self.respond([st, 5, 0, 0]);
            }
            // Set CD device connection (CR3 high, FFh = none).
            0x30 => {
                if sel as usize >= SELECTORS && sel != NUL {
                    return self.reject();
                }
                self.cd_conn = sel;
                self.hirq |= ESEL;
                self.ok();
            }
            0x31 => {
                let st = self.st();
                self.respond([st, 0, (self.cd_conn as u16) << 8, 0]);
            }
            // Get last buffer destination.
            0x32 => {
                let st = self.st();
                self.respond([st, 0, (self.last_dest as u16) << 8, 0]);
            }
            0x40..=0x47 => self.cmd_filter(c),
            // Reset selector: CR1 low = 0 clears partition CR3 high; else
            // bit 2 all partitions, 3 partition outputs, 4 filter
            // conditions, 5 filter inputs, 6 true outputs, 7 false outputs.
            0x48 => {
                if lo == 0 {
                    if sel as usize >= SELECTORS {
                        return self.reject();
                    }
                    self.clear_part(sel as usize);
                } else {
                    if lo & 0x04 != 0 {
                        for p in 0..SELECTORS {
                            self.clear_part(p);
                        }
                    }
                    // Bit 3: partition outputs are only connected for the
                    // duration of a get / copy / move here.
                    for (i, f) in self.filters.iter_mut().enumerate() {
                        if lo & 0x10 != 0 {
                            f.clear_conditions();
                        }
                        if lo & 0x40 != 0 {
                            f.t = i as u8;
                        }
                        if lo & 0x80 != 0 {
                            f.f = NUL;
                        }
                    }
                    if lo & 0x20 != 0 {
                        self.cd_conn = NUL;
                    }
                }
                self.unstall();
                self.hirq |= ESEL;
                self.ok();
            }
            // Get buffer size: CR2 free sectors, CR3 high selectors (24),
            // CR4 total sectors (200).
            0x50 => {
                let st = self.st();
                self.respond([
                    st,
                    (BUF_SECTORS - self.used) as u16,
                    (SELECTORS as u16) << 8,
                    BUF_SECTORS as u16,
                ]);
            }
            // Get sector number (CR4).
            0x51 => {
                let Some(p) = self.parts.get(sel as usize) else {
                    return self.reject();
                };
                let n = p.len() as u16;
                let st = self.st();
                self.respond([st, 0, 0, n]);
            }
            // Calculate actual size (words at the get sector length).
            0x52 => {
                let Some((sp, n)) = self.range(sel, c[1], c[3]) else {
                    return self.wait();
                };
                let len = self.get_len;
                self.act_size = self.parts[sel as usize][sp..sp + n]
                    .iter()
                    .map(|s| s.bytes(len).len() as u32 / 2)
                    .sum();
                self.hirq |= ESEL;
                self.ok();
            }
            // Get actual size (CR1 low + CR2).
            0x53 => {
                let st = self.st();
                let a = self.act_size;
                self.respond([st | (a >> 16) as u16 & 0xFF, a as u16, 0, 0]);
            }
            // Get sector info: FAD, file / channel, submode / coding.
            0x54 => {
                let Some((sp, _)) = self.range(sel, c[1], 1) else {
                    return self.wait();
                };
                let s = &self.parts[sel as usize][sp];
                let r = [
                    self.st() | (s.fad >> 16) as u16 & 0xFF,
                    s.fad as u16,
                    u16::from_be_bytes([s.file, s.chan]),
                    u16::from_be_bytes([s.sub, s.coding]),
                ];
                self.respond(r);
            }
            // Execute FAD search (CR2 position, CR3 high partition, CR3 low
            // + CR4 FAD): from the position on, the sector with the greatest
            // FAD not above the key (position FFFFh: none).
            0x55 => {
                let Some((sp, n)) = self.range(sel, c[1], 0xFFFF) else {
                    return self.wait();
                };
                let key = p24(c[2], c[3]);
                let best = self.parts[sel as usize][sp..sp + n]
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| s.fad <= key)
                    .max_by_key(|(i, s)| (s.fad, usize::MAX - i));
                self.search = match best {
                    Some((i, s)) => (sel, (sp + i) as u16, s.fad),
                    None => (sel, 0xFFFF, 0),
                };
                self.hirq |= ESEL;
                self.ok();
            }
            0x56 => {
                let (p, pos, fad) = self.search;
                let st = self.st();
                self.respond([
                    st,
                    pos,
                    (p as u16) << 8 | (fad >> 16) as u16 & 0xFF,
                    fad as u16,
                ]);
            }
            // Set sector length: CR1 low = get, CR2 high = put (0 2048, 1
            // 2336, 2 2340, 3 2352, FFh unchanged).
            0x60 => {
                let code = |v: u16| match v {
                    0 => Some(Some(2048)),
                    1 => Some(Some(2336)),
                    2 => Some(Some(2340)),
                    3 => Some(Some(2352)),
                    0xFF => Some(None),
                    _ => None,
                };
                let (Some(g), Some(p)) = (code(lo), code(c[1] >> 8)) else {
                    return self.reject();
                };
                if let Some(g) = g {
                    self.get_len = g;
                }
                if let Some(p) = p {
                    self.put_len = p;
                }
                self.hirq |= ESEL;
                self.ok();
            }
            0x61..=0x63 => self.cmd_get(c),
            // Put sector data into filter CR3 high, CR4 sectors. No room:
            // EHST without DRDY.
            0x64 => {
                if sel as usize >= SELECTORS {
                    return self.reject();
                }
                let n = c[3];
                if n == 0 || n == 0xFFFF {
                    return self.wait();
                }
                self.end_xfer();
                if BUF_SECTORS - self.used < n as usize {
                    self.hirq |= EHST;
                    return self.ok();
                }
                self.xfer_part = sel;
                self.xfer_n = n;
                self.open_xfer(Xfer::Put, Vec::new());
                let r = self.report(ST_TRNS);
                self.respond(r);
            }
            // Copy (0x65) / move (0x66) sector data: CR2 position, CR3 high
            // source partition, CR4 count, CR1 low destination filter. ECPY.
            0x65 | 0x66 => {
                let dst = lo as u8;
                if dst as usize >= SELECTORS || sel as usize >= SELECTORS {
                    return self.reject();
                }
                let Some((sp, n)) = self.range(sel, c[1], c[3]) else {
                    return self.wait();
                };
                let mv = c[0] >> 8 == 0x66;
                if !mv && BUF_SECTORS - self.used < n {
                    self.copy_err = 1;
                } else {
                    let src: Vec<Sector> = if mv {
                        self.used -= n;
                        self.parts[sel as usize].drain(sp..sp + n).collect()
                    } else {
                        self.parts[sel as usize][sp..sp + n].to_vec()
                    };
                    for s in src {
                        self.route(dst, s);
                    }
                    self.copy_err = 0;
                    self.unstall();
                }
                self.hirq |= ECPY;
                self.ok();
            }
            // Get copy error (CR1 low): 0 none, 1 failed. Copies finish
            // with their answer here, so "in progress" (FFh) never shows.
            0x67 => {
                let st = self.st();
                self.respond([st | self.copy_err as u16, 0, 0, 0]);
            }
            0x70..=0x75 => self.cmd_fs(c),
            // Authenticate device: CR2 0 = the disc (EFLS when done; chosen
            // flag), 1 = the MPEG card (none: MPED at once).
            0xE0 => {
                if c[1] == 0 {
                    if self.disc.is_some() && !self.tray_open {
                        self.auth = 0;
                        self.auth_left = AUTH_SAMPLES;
                    } else {
                        self.hirq |= EFLS;
                    }
                } else {
                    self.hirq |= MPED;
                }
                self.ok();
            }
            // Get authentication status (CR2 0 disc, 1 MPEG): CR2 = 4 for
            // a Saturn disc, 0 for the missing MPEG card.
            0xE1 => {
                let st = self.st();
                let a = if c[1] == 0 { self.auth as u16 } else { 0 };
                self.respond([st, a, 0, 0]);
            }
            // MPEG commands (0x90-0x9F, the MPEG card boot ROM 0xE2) and
            // anything unknown: no MPEG card, REJECT.
            _ => self.reject(),
        }
    }

    /// Entries 1-99: Ctrl/ADR << 24 | FAD per track (FFFFFFFFh: none);
    /// 100: first track (Ctrl/ADR, number << 16); 101: last track; 102:
    /// lead-out FAD.
    fn toc_words(&self) -> Vec<u16> {
        let mut toc = [0xFFFF_FFFFu32; 102];
        let t = self.tracks();
        for tr in t {
            if (1..=99).contains(&tr.number) {
                toc[tr.number as usize - 1] = (tr.ctrl_adr as u32) << 24 | tr.start;
            }
        }
        if let (Some(f), Some(l)) = (t.first(), t.last()) {
            toc[99] = (f.ctrl_adr as u32) << 24 | (f.number as u32) << 16;
            toc[100] = (l.ctrl_adr as u32) << 24 | (l.number as u32) << 16;
            toc[101] = (l.ctrl_adr as u32) << 24 | self.lead_out();
        }
        toc.iter()
            .flat_map(|v| [(v >> 16) as u16, *v as u16])
            .collect()
    }

    /// Q from the pickup position: Ctrl/ADR, track, index, FAD within the
    /// track, 0, absolute FAD (binary, not BCD).
    fn subcode_q(&self) -> Vec<u16> {
        let pos = if self.state == ST_SEEK {
            self.target
        } else {
            self.fad
        };
        let (ctrl, tno, idx) = self.locate(pos);
        let rel = self.track_at(pos).map_or(0, |t| pos.abs_diff(t.start));
        let b = [
            ctrl,
            tno,
            idx,
            (rel >> 16) as u8,
            (rel >> 8) as u8,
            rel as u8,
            0,
            (pos >> 16) as u8,
            (pos >> 8) as u8,
            pos as u8,
        ];
        b.chunks(2)
            .map(|p| u16::from_be_bytes([p[0], p[1]]))
            .collect()
    }

    /// Initialize CD system: CR1 low = flags (bit 0 soft reset, 1 R-W
    /// subcode decoding, 2 ignore the mode 2 subheader, 3 retry form 2,
    /// 4 CD-ROM at 1x, 7 flags unchanged), CR2 = standby time (0 = 180 s,
    /// FFFFh unchanged), CR4 = ECC count << 8 | retry count (FFh
    /// unchanged). A soft reset ignores the rest, keeps DCHG and leaves the
    /// drive paused where it is; without it the command closes an open
    /// tray. Ends with ESEL.
    fn cmd_init(&mut self, c: [u16; 4]) {
        let flags = (c[0] & 0xFF) as u8;
        if flags & 0x80 == 0 && flags & 1 != 0 {
            let keep = self.hirq & DCHG;
            self.reset_host();
            self.hirq = HIRQ_INIT | keep;
            if !matches!(self.state, ST_OPEN | ST_NODISC) {
                if self.state == ST_SEEK {
                    self.fad = self.target;
                }
                self.enter_pause();
            }
        } else {
            if flags & 0x80 == 0 {
                self.init_flags = flags;
                self.speed = if flags & 0x10 != 0 { 1 } else { 2 };
            }
            if c[1] != 0xFFFF {
                self.standby = c[1];
            }
            if c[3] >> 8 != 0xFF {
                self.ecc = (c[3] >> 8) as u8;
            }
            if c[3] & 0xFF != 0xFF {
                self.retry = c[3] as u8;
            }
            self.close_tray();
        }
        self.hirq |= ESEL;
        self.ok();
    }

    /// Play disc: CR1 low + CR2 = start, CR3 high = play mode (bits 0-3
    /// maximum repeat count, 0Fh endless, 7Fh unchanged; bit 7 = do not
    /// move the pickup), CR3 low + CR4 = end. Positions: bit 23 = FAD (the
    /// end as a sector count), else track << 8 | index, 0 = default,
    /// FFFFFFh = unchanged. FAD and track positions do not mix (REJECT). A
    /// new range or maximum resets the repeat count.
    fn cmd_play(&mut self, c: [u16; 4]) {
        let sp = p24(c[0], c[1]);
        let ep = p24(c[2], c[3]);
        let mode = (c[2] >> 8) as u8;
        let kind = |p: u32| match p {
            ALL24 | 0 => 0,
            p if p & 0x80_0000 != 0 => 1,
            _ => 2,
        };
        if kind(sp) * kind(ep) == 2 {
            return self.reject();
        }
        if !self.close_tray() {
            return self.ok();
        }
        self.file_read = false;
        // A data-only image may lack the music track requested by the game.
        // Clamping its start to the last data track feeds unrelated sectors
        // into the next transfer (Panzer Dragoon's opening movie).
        let track = (sp >> 8) as u8;
        if kind(sp) == 2 && track != 0 && !self.tracks().iter().any(|t| t.number == track) {
            self.enter_pause();
            self.hirq |= PEND;
            return self.busy();
        }
        let mut changed = false;
        if sp != ALL24 {
            self.play_start = self.start_pos(sp);
            changed = true;
        }
        if ep != ALL24 {
            self.play_end = self.end_pos(ep, self.play_start);
            changed = true;
        }
        if mode & 0x7F != 0x7F {
            self.rep_max = mode & 0x0F;
            changed = true;
        }
        if changed {
            self.rep_cnt = 0;
        }
        self.begin_play(sp == ALL24 || mode & 0x80 != 0);
        self.busy();
    }

    /// Plays on from the pickup when asked to stay and it is in the range
    /// (PAUSE when it stays outside), else seeks to the start first.
    fn begin_play(&mut self, stay: bool) {
        if self.state == ST_SEEK {
            self.fad = self.target;
        }
        let inside = self.fad >= self.play_start && self.fad <= self.play_end;
        if stay && inside {
            self.home = false;
            if self.state != ST_PLAY {
                self.start_play();
            }
            self.stalled = false;
        } else if stay {
            self.enter_pause();
        } else {
            let s = self.play_start;
            self.begin_seek(s, true);
        }
    }

    fn cmd_filter(&mut self, c: [u16; 4]) {
        let f = (c[2] >> 8) as usize;
        if f >= SELECTORS {
            return self.reject();
        }
        let lo = (c[0] & 0xFF) as u8;
        let st = self.st();
        let flt = self.filters[f];
        match c[0] >> 8 {
            // Set filter range: CR1 low + CR2 start FAD, CR3 low + CR4
            // sector count.
            0x40 => {
                self.filters[f].start = p24(c[0], c[1]);
                self.filters[f].count = p24(c[2], c[3]);
            }
            0x41 => {
                return self.respond([
                    st | (flt.start >> 16) as u16 & 0xFF,
                    flt.start as u16,
                    (f as u16) << 8 | (flt.count >> 16) as u16 & 0xFF,
                    flt.count as u16,
                ]);
            }
            // Set subheader conditions: CR1 low channel, CR2 submode mask
            // << 8 | coding mask, CR3 low file, CR4 submode value << 8 |
            // coding value.
            0x42 => {
                let x = &mut self.filters[f];
                x.chan = lo;
                [x.sm_mask, x.ci_mask] = c[1].to_be_bytes();
                x.file = c[2] as u8;
                [x.sm_val, x.ci_val] = c[3].to_be_bytes();
            }
            0x43 => {
                return self.respond([
                    st | flt.chan as u16,
                    u16::from_be_bytes([flt.sm_mask, flt.ci_mask]),
                    (f as u16) << 8 | flt.file as u16,
                    u16::from_be_bytes([flt.sm_val, flt.ci_val]),
                ]);
            }
            // Set filter mode (CR1 low); bit 7 = back to the initial
            // conditions.
            0x44 => {
                if lo & 0x80 != 0 {
                    self.filters[f].clear_conditions();
                } else {
                    self.filters[f].mode = lo & 0x5F;
                }
            }
            0x45 => return self.respond([st | flt.mode as u16, 0, (f as u16) << 8, 0]),
            // Set filter connection: CR1 low bit 0 = set the true output
            // (CR2 high, a partition), bit 1 = the false output (CR2 low, a
            // filter); FFh = none.
            0x46 => {
                let [t, fl] = c[1].to_be_bytes();
                let bad = |v: u8| v as usize >= SELECTORS && v != NUL;
                if (lo & 1 != 0 && bad(t)) || (lo & 2 != 0 && bad(fl)) {
                    return self.reject();
                }
                if lo & 1 != 0 {
                    self.filters[f].t = t;
                }
                if lo & 2 != 0 {
                    self.filters[f].f = fl;
                }
            }
            _ => return self.respond([st, u16::from_be_bytes([flt.t, flt.f]), (f as u16) << 8, 0]),
        }
        self.hirq |= ESEL;
        self.ok();
    }

    /// Get (0x61), delete (0x62), get then delete (0x63): CR2 sector
    /// position, CR3 high partition, CR4 count (FFFFh = last / to the end).
    /// Get then delete erases the whole range when the transfer ends,
    /// however much was read. EHST when done.
    fn cmd_get(&mut self, c: [u16; 4]) {
        let part = (c[2] >> 8) as u8;
        if part as usize >= SELECTORS {
            return self.reject();
        }
        let Some((sp, n)) = self.range(part, c[1], c[3]) else {
            return self.wait();
        };
        let op = c[0] >> 8;
        if op == 0x62 {
            self.parts[part as usize].drain(sp..sp + n);
            self.used -= n;
            self.unstall();
            self.hirq |= EHST;
            return self.ok();
        }
        self.end_xfer();
        let len = self.get_len;
        let mut words = Vec::new();
        for s in &self.parts[part as usize][sp..sp + n] {
            words.extend(
                s.bytes(len)
                    .chunks(2)
                    .map(|p| u16::from_be_bytes([p[0], p[1]])),
            );
        }
        self.xfer_part = part;
        self.xfer_spos = sp as u16;
        self.xfer_n = n as u16;
        self.xfer_del = op == 0x63;
        self.open_xfer(Xfer::Get, words);
        let r = self.report(ST_TRNS);
        self.respond(r);
    }

    // ---- file system --------------------------------------------------

    /// User data of a sector (mode 1 after the header, mode 2 after the
    /// subheader).
    fn user_data(raw: &[u8; 2352]) -> &[u8] {
        if raw[15] == 2 {
            &raw[24..2072]
        } else {
            &raw[16..2064]
        }
    }

    /// Reads a directory extent: every record, in order ("." and ".."
    /// first). Records do not cross sectors; a zero length byte ends a
    /// sector's records.
    fn read_directory(&mut self, fad: u32, size: u32) -> Vec<FileInfo> {
        let mut out = Vec::new();
        for i in 0..size.div_ceil(2048).min(4096) {
            let raw = self.read_sector(fad + i);
            let user = Self::user_data(&raw);
            let mut at = 0;
            while at + 34 <= 2048 {
                let len = user[at] as usize;
                if len < 34 || at + len > 2048 {
                    break;
                }
                let r = &user[at..at + len];
                let le = |o: usize| u32::from_le_bytes([r[o], r[o + 1], r[o + 2], r[o + 3]]);
                let nlen = r[32] as usize;
                // System use area after the name (padded to an even offset):
                // the CD-ROM XA record carries attributes and file number.
                let su = 33 + nlen + (1 - nlen % 2);
                let mut info = FileInfo {
                    fad: le(2) + FAD_OFFSET,
                    size: le(10),
                    unit: r[26],
                    gap: r[27],
                    file: 0,
                    attr: r[25] & 2,
                };
                if su + 14 <= len && r[su + 6..su + 8] == *b"XA" {
                    let xa = u16::from_be_bytes([r[su + 4], r[su + 5]]);
                    info.attr |= (xa >> 8) as u8 & 0xF8;
                    info.file = r[su + 8];
                }
                out.push(info);
                at += len;
            }
        }
        out
    }

    /// The root directory from the primary volume descriptor at FAD 166
    /// (None when it is not ISO 9660).
    fn root(&mut self) -> Option<FileInfo> {
        let raw = self.read_sector(DISC_START + 16);
        let u = Self::user_data(&raw);
        if u[0] != 1 || u[1..6] != *b"CD001" {
            return None;
        }
        let r = &u[156..190];
        let le = |o: usize| u32::from_le_bytes([r[o], r[o + 1], r[o + 2], r[o + 3]]);
        Some(FileInfo {
            fad: le(2) + FAD_OFFSET,
            size: le(10),
            attr: 2,
            ..FileInfo::default()
        })
    }

    fn held(&self, fid: u32) -> Option<FileInfo> {
        if !self.dir_valid {
            return None;
        }
        let ok = fid < 2 || (fid >= self.scope && fid - self.scope < HELD_FILES);
        if ok {
            self.dir.get(fid as usize).copied()
        } else {
            None
        }
    }

    fn held_count(&self) -> u32 {
        (self.dir.len() as u32)
            .saturating_sub(self.scope)
            .min(HELD_FILES)
    }

    /// File system commands: CR3 high = filter (the work selector), CR3
    /// low + CR4 = file id (id 0 the directory itself, 1 its parent, 2..
    /// its files). The directory is read straight from the disc and the
    /// work selector's partition is left alone (on the hardware the
    /// sectors pass through it and are erased after; chosen); directory
    /// commands finish with their answer (EFLS at once).
    fn cmd_fs(&mut self, c: [u16; 4]) {
        let sel = (c[2] >> 8) as usize;
        let fid = p24(c[2], c[3]);
        match c[0] >> 8 {
            // Change directory (FFFFFFh = root): reads the directory and
            // holds files 2.. (up to 254) besides itself and its parent.
            0x70 => {
                if sel >= SELECTORS || self.disc.is_none() || self.tray_open {
                    return self.reject();
                }
                let d = if fid == ALL24 {
                    self.root()
                } else {
                    self.held(fid).filter(|f| f.is_dir())
                };
                let Some(d) = d else { return self.reject() };
                let list = self.read_directory(d.fad, d.size);
                if list.len() < 2 {
                    return self.reject();
                }
                self.dir = list;
                self.dir_valid = true;
                self.scope = 2;
                self.hirq |= EFLS;
                self.ok();
            }
            // Read directory: hold the current directory's files from file
            // id on.
            0x71 => {
                if sel >= SELECTORS || !self.dir_valid || fid as usize >= self.dir.len().max(3) {
                    return self.reject();
                }
                self.scope = fid.max(2);
                self.hirq |= EFLS;
                self.ok();
            }
            // Get file system scope: CR2 files held, CR3 high = 1 when the
            // directory's end is held, CR3 low + CR4 the first file id.
            0x72 => {
                if !self.dir_valid {
                    return self.wait();
                }
                let n = self.held_count();
                let end = (self.scope + n >= self.dir.len() as u32) as u16;
                let st = self.st();
                self.respond([
                    st,
                    n as u16,
                    end << 8 | (self.scope >> 16) as u16 & 0xFF,
                    self.scope as u16,
                ]);
            }
            // Get file info: 6 words per file (FAD, size, unit / gap, file
            // number / attributes); FFFFFFh = every held file.
            0x73 => {
                let mut words = Vec::new();
                if fid == ALL24 {
                    if !self.dir_valid {
                        return self.reject();
                    }
                    let (s, n) = (self.scope as usize, self.held_count() as usize);
                    for f in &self.dir[s..s + n] {
                        f.words(&mut words);
                    }
                } else {
                    let Some(f) = self.held(fid) else {
                        return self.reject();
                    };
                    f.words(&mut words);
                }
                self.end_xfer();
                let n = words.len() as u16;
                self.open_xfer(Xfer::Info, words);
                let st = self.st() | (ST_TRNS as u16) << 8;
                self.respond([st, n, 0, 0]);
            }
            // Read file: CR1 low + CR2 = sector offset. The filter gets the
            // file's FAD range (mode: range only), the CD device connects to
            // it and the drive plays the range; EFLS when it is read.
            0x74 => {
                if sel >= SELECTORS {
                    return self.reject();
                }
                let Some(f) = self.held(fid).filter(|f| !f.is_dir()) else {
                    return self.reject();
                };
                let off = p24(c[0], c[1]);
                let total = f.size.div_ceil(2048).max(1);
                if off >= total || !self.close_tray() {
                    return self.reject();
                }
                let start = f.fad + off;
                let n = total - off;
                let flt = &mut self.filters[sel];
                flt.start = start;
                flt.count = n;
                flt.mode = 0x40;
                self.cd_conn = sel as u8;
                self.play_start = start;
                self.play_end = (start + n - 1).min(self.lead_out().saturating_sub(1));
                self.rep_max = 0;
                self.rep_cnt = 0;
                self.begin_play(false);
                self.file_read = true;
                self.busy();
            }
            // Abort file: the drive pauses, EFLS.
            0x75 => {
                if self.file_read || matches!(self.state, ST_PLAY | ST_SEEK) {
                    if self.state == ST_SEEK {
                        self.fad = self.target;
                    }
                    self.enter_pause();
                }
                self.file_read = false;
                self.hirq |= EFLS;
                self.ok();
            }
            _ => self.reject(),
        }
    }

    // ---- start-up -----------------------------------------------------

    /// The state the console's start-up leaves after booting a Saturn disc:
    /// authenticated, paused at the start of the disc, host information
    /// reset, HIRQ as after initialization, periodic responses running.
    pub fn hle_boot(&mut self) {
        self.reset_host();
        self.hirq = HIRQ_INIT;
        self.cmd_left = 0;
        self.resp_unread = false;
        self.tray_open = false;
        self.home = false;
        self.auth_left = 0;
        if self.disc.is_some() {
            self.auth = 4;
            self.fad = DISC_START;
            self.enter_pause();
        } else {
            self.auth = 0;
            self.state = ST_NODISC;
        }
        self.peri_on = true;
        self.peri_left = self.peri_period();
        self.scdq_left = self.peri_period();
        self.cr = self.report(ST_PERI);
    }

    // ---- savestates ---------------------------------------------------

    pub fn save(&self, w: &mut Writer) {
        w.u8(2);
        w.bool(self.tray_open);
        w.u16(self.hirq);
        w.u16(self.mask);
        w.u16s(&self.cr);
        w.u16s(&self.cmd);
        w.u32(self.cmd_left);
        w.bool(self.resp_unread);
        w.bool(self.peri_on);
        w.u32(self.peri_left);
        w.u8(self.state);
        w.u32(self.fad);
        w.u32(self.target);
        w.u32(self.seek_left);
        w.bool(self.seek_play);
        w.u32(self.sect_pos);
        w.u32(self.play_start);
        w.u32(self.play_end);
        w.u8(self.rep_max);
        w.u8(self.rep_cnt);
        w.u8(self.speed);
        w.u16(self.standby);
        w.u64(self.pause_left);
        w.u8(self.ecc);
        w.u8(self.retry);
        w.u8(self.init_flags);
        w.bool(self.stalled);
        w.bool(self.scan_rev);
        w.bool(self.home);
        for f in &self.filters {
            w.u32(f.start);
            w.u32(f.count);
            w.bytes(&[
                f.mode, f.file, f.chan, f.sm_mask, f.sm_val, f.ci_mask, f.ci_val, f.t, f.f,
            ]);
        }
        for p in &self.parts {
            w.u32(p.len() as u32);
            for s in p {
                w.u32(s.fad);
                w.bytes(&[s.file, s.chan, s.sub, s.coding]);
                w.bytes(&s.raw[..]);
            }
        }
        w.u8(self.cd_conn);
        w.u8(self.last_dest);
        w.u16(self.get_len);
        w.u16(self.put_len);
        w.u32(self.act_size);
        w.u8(self.search.0);
        w.u16(self.search.1);
        w.u32(self.search.2);
        w.u8(self.copy_err);
        w.u8(match self.xfer {
            Xfer::None => 0,
            Xfer::Info => 1,
            Xfer::Get => 2,
            Xfer::Put => 3,
        });
        w.u16s(&self.xfer_buf);
        w.u32(self.xfer_pos);
        w.u8(self.xfer_part);
        w.u16(self.xfer_spos);
        w.u16(self.xfer_n);
        w.bool(self.xfer_del);
        w.u32(self.dir.len() as u32);
        for d in &self.dir {
            w.u32(d.fad);
            w.u32(d.size);
            w.bytes(&[d.unit, d.gap, d.file, d.attr]);
        }
        w.bool(self.dir_valid);
        w.u32(self.scope);
        w.bool(self.file_read);
        w.u8(self.auth);
        w.u32(self.auth_left);
        let cdda: Vec<u16> = self.cdda.iter().map(|&v| v as u16).collect();
        w.u16s(&cdda);
        let log: Vec<u16> = self.log.iter().flatten().copied().collect();
        w.u16s(&log);
        w.u32(self.scdq_left);
    }

    /// Restores everything but the disc: the one inserted (or attached)
    /// stays.
    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let ver = r.u8()?;
        if ver != 1 && ver != 2 {
            return Err("CD block state version".into());
        }
        let arr4 = |v: Vec<u16>| -> Result<[u16; 4]> {
            v.try_into().map_err(|_| "CD block registers".to_string())
        };
        self.tray_open = r.bool()?;
        self.hirq = r.u16()?;
        self.mask = r.u16()?;
        self.cr = arr4(r.u16s()?)?;
        self.cmd = arr4(r.u16s()?)?;
        self.cmd_left = r.u32()?;
        self.resp_unread = r.bool()?;
        self.peri_on = r.bool()?;
        self.peri_left = r.u32()?;
        self.state = r.u8()?;
        self.fad = r.u32()?;
        self.target = r.u32()?;
        self.seek_left = r.u32()?;
        self.seek_play = r.bool()?;
        self.sect_pos = r.u32()?;
        self.play_start = r.u32()?;
        self.play_end = r.u32()?;
        self.rep_max = r.u8()?;
        self.rep_cnt = r.u8()?;
        self.speed = r.u8()?.clamp(1, 2);
        self.standby = r.u16()?;
        self.pause_left = r.u64()?;
        self.ecc = r.u8()?;
        self.retry = r.u8()?;
        self.init_flags = r.u8()?;
        self.stalled = r.bool()?;
        self.scan_rev = r.bool()?;
        self.home = r.bool()?;
        for f in self.filters.iter_mut() {
            let start = r.u32()?;
            let count = r.u32()?;
            let b = r.bytes()?;
            let [mode, file, chan, sm_mask, sm_val, ci_mask, ci_val, t, ff] =
                <[u8; 9]>::try_from(b).map_err(|_| "CD block filter".to_string())?;
            *f = Filter {
                start,
                count,
                mode,
                file,
                chan,
                sm_mask,
                sm_val,
                ci_mask,
                ci_val,
                t,
                f: ff,
            };
        }
        self.used = 0;
        for p in self.parts.iter_mut() {
            p.clear();
            let n = r.u32()? as usize;
            if self.used + n > BUF_SECTORS {
                return Err("CD block buffer".into());
            }
            for _ in 0..n {
                let fad = r.u32()?;
                let h = r.bytes()?;
                let raw = r.bytes()?;
                if h.len() != 4 {
                    return Err("CD block sector".into());
                }
                let raw: Box<[u8; 2352]> = raw
                    .into_boxed_slice()
                    .try_into()
                    .map_err(|_| "CD block sector".to_string())?;
                p.push(Sector {
                    fad,
                    file: h[0],
                    chan: h[1],
                    sub: h[2],
                    coding: h[3],
                    raw,
                });
            }
            self.used += n;
        }
        self.cd_conn = r.u8()?;
        self.last_dest = r.u8()?;
        self.get_len = r.u16()?;
        self.put_len = r.u16()?;
        let lens = [2048, 2336, 2340, 2352];
        if !lens.contains(&self.get_len) || !lens.contains(&self.put_len) {
            return Err("CD block sector length".into());
        }
        self.act_size = r.u32()?;
        self.search = (r.u8()?, r.u16()?, r.u32()?);
        self.copy_err = r.u8()?;
        self.xfer = match r.u8()? {
            0 => Xfer::None,
            1 => Xfer::Info,
            2 => Xfer::Get,
            3 => Xfer::Put,
            _ => return Err("CD block transfer".into()),
        };
        self.xfer_buf = r.u16s()?;
        self.xfer_pos = r.u32()?;
        self.xfer_part = r.u8()?;
        self.xfer_spos = r.u16()?;
        self.xfer_n = r.u16()?;
        self.xfer_del = r.bool()?;
        if self.xfer_part as usize >= SELECTORS {
            return Err("CD block transfer".into());
        }
        let n = r.u32()?;
        self.dir.clear();
        for _ in 0..n {
            let fad = r.u32()?;
            let size = r.u32()?;
            let b = r.bytes()?;
            if b.len() != 4 {
                return Err("CD block directory".into());
            }
            self.dir.push(FileInfo {
                fad,
                size,
                unit: b[0],
                gap: b[1],
                file: b[2],
                attr: b[3],
            });
        }
        self.dir_valid = r.bool()?;
        self.scope = r.u32()?;
        self.file_read = r.bool()?;
        self.auth = r.u8()?;
        self.auth_left = r.u32()?;
        self.cdda = r.u16s()?.into_iter().map(|v| v as i16).collect();
        let log = r.u16s()?;
        self.log = log.as_chunks::<4>().0.iter().copied().collect();
        self.scdq_left = if ver >= 2 { r.u32()? } else { self.peri_left };
        self.abuf_fad = u32::MAX;
        Ok(())
    }

    // ---- debugging ----------------------------------------------------

    pub fn debug_report(&self) -> String {
        use std::fmt::Write;
        let name = |s: u8| match s {
            ST_BUSY => "BUSY",
            ST_PAUSE => "PAUSE",
            ST_STANDBY => "STANDBY",
            ST_PLAY => "PLAY",
            ST_SEEK => "SEEK",
            ST_SCAN => "SCAN",
            ST_OPEN => "OPEN",
            ST_NODISC => "NODISC",
            ST_RETRY => "RETRY",
            ST_ERROR => "ERROR",
            _ => "FATAL",
        };
        let mut s = String::new();
        let _ = writeln!(
            s,
            "CD block: {}{} FAD {} (target {}), play {}..={} repeat {}/{}, {}x, auth {}",
            name(self.status_code()),
            if self.stalled { " (buffer full)" } else { "" },
            self.fad,
            self.target,
            self.play_start,
            self.play_end,
            self.rep_cnt,
            self.rep_max,
            self.speed,
            self.auth
        );
        let _ = writeln!(
            s,
            "HIRQ {:04X} mask {:04X} CR {:04X} {:04X} {:04X} {:04X}{}",
            self.hirq,
            self.mask,
            self.cr[0],
            self.cr[1],
            self.cr[2],
            self.cr[3],
            if self.cmd_left > 0 {
                " (command pending)"
            } else {
                ""
            }
        );
        let _ = writeln!(
            s,
            "CD -> filter {:02X}, last partition {:02X}, sector length get {} put {}, buffer {}/{}, transfer {:?} {}/{}",
            self.cd_conn,
            self.last_dest,
            self.get_len,
            self.put_len,
            self.used,
            BUF_SECTORS,
            self.xfer,
            self.xfer_pos,
            self.xfer_buf.len()
        );
        for (i, p) in self.parts.iter().enumerate() {
            let f = &self.filters[i];
            if !p.is_empty() || f.mode != 0 || f.t != i as u8 || f.f != NUL {
                let _ = writeln!(
                    s,
                    "  {:2}: {} sectors{} | filter mode {:02X} FAD {}+{} -> true {:02X} false {:02X}",
                    i,
                    p.len(),
                    p.first()
                        .map_or(String::new(), |x| format!(" (from FAD {})", x.fad)),
                    f.mode,
                    f.start,
                    f.count,
                    f.t,
                    f.f
                );
            }
        }
        if self.dir_valid {
            let _ = writeln!(
                s,
                "directory: {} entries, holding from {}",
                self.dir.len(),
                self.scope
            );
        }
        let _ = write!(s, "last commands:");
        for c in &self.log {
            let _ = write!(s, " [{:04X} {:04X} {:04X} {:04X}]", c[0], c[1], c[2], c[3]);
        }
        s.push('\n');
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A synthetic disc: a mode 1 data track with an ISO 9660 file system
    /// (FAD 150-299, the XA file in mode 2 form 1) and an audio track (FAD
    /// 300-374).
    struct Mock {
        tracks: Vec<Track>,
        sectors: Vec<[u8; 2352]>,
    }

    const AUDIO: u32 = 300;
    const LEAD: u32 = 375;

    fn msf(fad: u32) -> [u8; 3] {
        let b = |v: u32| (((v / 10) << 4) | (v % 10)) as u8;
        [b(fad / 4500), b(fad / 75 % 60), b(fad % 75)]
    }

    fn data_sector(fad: u32, mode: u8, sub: [u8; 4], user: &[u8]) -> [u8; 2352] {
        let mut s = [0u8; 2352];
        s[1..11].fill(0xFF);
        s[12..15].copy_from_slice(&msf(fad));
        s[15] = mode;
        let off = if mode == 2 {
            s[16..20].copy_from_slice(&sub);
            s[20..24].copy_from_slice(&sub);
            24
        } else {
            16
        };
        s[off..off + user.len()].copy_from_slice(user);
        s
    }

    fn record(name: &[u8], lba: u32, size: u32, dir: bool, xa: Option<(u16, u8)>) -> Vec<u8> {
        let nlen = name.len();
        let pad = 1 - nlen % 2;
        let len = 33 + nlen + pad + if xa.is_some() { 14 } else { 0 };
        let mut r = vec![0u8; len];
        r[0] = len as u8;
        r[2..6].copy_from_slice(&lba.to_le_bytes());
        r[6..10].copy_from_slice(&lba.to_be_bytes());
        r[10..14].copy_from_slice(&size.to_le_bytes());
        r[14..18].copy_from_slice(&size.to_be_bytes());
        r[25] = if dir { 2 } else { 0 };
        r[32] = nlen as u8;
        r[33..33 + nlen].copy_from_slice(name);
        if let Some((attr, file)) = xa {
            let su = 33 + nlen + pad;
            r[su + 4..su + 6].copy_from_slice(&attr.to_be_bytes());
            r[su + 6..su + 8].copy_from_slice(b"XA");
            r[su + 8] = file;
        }
        r
    }

    fn file_byte(lba: u32, i: usize) -> u8 {
        (lba as usize * 7 + i * 13) as u8
    }

    impl Mock {
        fn new() -> Mock {
            let mut user = vec![vec![0u8; 2048]; 150];
            user[0][..16].copy_from_slice(b"SEGA SEGASATURN ");
            // PVD (LBA 16) and the set terminator (17).
            let pvd = &mut user[16];
            pvd[0] = 1;
            pvd[1..6].copy_from_slice(b"CD001");
            pvd[6] = 1;
            pvd[156..190].copy_from_slice(&record(&[0], 20, 2048, true, None)[..34]);
            user[17][0] = 255;
            user[17][1..6].copy_from_slice(b"CD001");
            // Root (LBA 20): ., .., A.BIN, SUB, XA.STR. SUB (21): ., .., B.TXT.
            let mut dir = Vec::new();
            dir.extend(record(&[0], 20, 2048, true, None));
            dir.extend(record(&[1], 20, 2048, true, None));
            dir.extend(record(b"A.BIN;1", 30, 5000, false, None));
            dir.extend(record(b"SUB", 21, 2048, true, None));
            dir.extend(record(b"XA.STR;1", 40, 4 * 2048, false, Some((0x0D55, 1))));
            user[20][..dir.len()].copy_from_slice(&dir);
            let mut sub = Vec::new();
            sub.extend(record(&[0], 21, 2048, true, None));
            sub.extend(record(&[1], 20, 2048, true, None));
            sub.extend(record(b"B.TXT;1", 35, 100, false, None));
            user[21][..sub.len()].copy_from_slice(&sub);
            for lba in 30..36u32 {
                for (i, b) in user[lba as usize].iter_mut().enumerate() {
                    *b = file_byte(lba, i);
                }
            }
            let mut sectors = Vec::new();
            for lba in 0..150u32 {
                let fad = lba + 150;
                if (40..44).contains(&lba) {
                    let mut u = vec![0u8; 2048];
                    u[0] = lba as u8;
                    sectors.push(data_sector(fad, 2, [1, (lba % 2) as u8, 0x08, 0], &u));
                } else {
                    sectors.push(data_sector(fad, 1, [0; 4], &user[lba as usize]));
                }
            }
            for fad in AUDIO..LEAD {
                let mut s = [0u8; 2352];
                for i in 0..588usize {
                    let l = (fad as usize * 588 + i) as i16;
                    s[i * 4..i * 4 + 2].copy_from_slice(&l.to_le_bytes());
                    s[i * 4 + 2..i * 4 + 4].copy_from_slice(&(!l).to_le_bytes());
                }
                sectors.push(s);
            }
            let tracks = vec![
                Track {
                    number: 1,
                    start: 150,
                    sectors: AUDIO - 150,
                    audio: false,
                    ctrl_adr: 0x41,
                    mode: 1,
                    pregap: 0,
                },
                Track {
                    number: 2,
                    start: AUDIO,
                    sectors: LEAD - AUDIO,
                    audio: true,
                    ctrl_adr: 0x01,
                    mode: 0,
                    pregap: 0,
                },
            ];
            Mock { tracks, sectors }
        }
    }

    impl SectorSource for Mock {
        fn tracks(&self) -> &[Track] {
            &self.tracks
        }
        fn lead_out(&self) -> u32 {
            LEAD
        }
        fn read_raw(&mut self, fad: u32, out: &mut [u8; 2352]) -> bool {
            match fad
                .checked_sub(150)
                .and_then(|i| self.sectors.get(i as usize))
            {
                Some(s) => {
                    out.copy_from_slice(s);
                    true
                }
                None => false,
            }
        }
    }

    const CR1: u32 = 0x90018;
    const HIRQ: u32 = 0x90008;
    const DATA: u32 = 0x18000;

    fn block() -> CdBlock {
        let mut cd = CdBlock::new();
        cd.insert(Box::new(Mock::new()));
        cd
    }

    /// Issues a command the way the host does and returns the answer.
    fn cmd(cd: &mut CdBlock, c: [u16; 4]) -> [u16; 4] {
        cd.write16(HIRQ, !CMOK);
        for (i, v) in c.iter().enumerate() {
            cd.write16(CR1 + 4 * i as u32, *v);
        }
        assert_eq!(cd.hirq() & CMOK, 0);
        for _ in 0..100 {
            cd.run(cd.until_event().min(10));
            if cd.hirq() & CMOK != 0 {
                break;
            }
        }
        assert_ne!(cd.hirq() & CMOK, 0, "no answer to {c:04X?}");
        [0, 1, 2, 3].map(|i| cd.read16(CR1 + 4 * i))
    }

    fn run_until(cd: &mut CdBlock, bit: u16, max: u32) {
        let mut t = 0;
        while cd.hirq() & bit == 0 {
            assert!(t < max, "HIRQ {bit:04X} never set:\n{}", cd.debug_report());
            cd.run(100);
            t += 100;
        }
    }

    fn read_words(cd: &mut CdBlock, n: usize) -> Vec<u16> {
        (0..n).map(|_| cd.read16(DATA)).collect()
    }

    fn end_xfer(cd: &mut CdBlock) -> u32 {
        let r = cmd(cd, [0x0600, 0, 0, 0]);
        p24(r[0], r[1])
    }

    fn count(cd: &mut CdBlock, part: u16) -> u16 {
        cmd(cd, [0x5100, 0, part << 8, 0])[3]
    }

    /// Plays `n` sectors from FAD `fad` into partition 0 (filter 0).
    fn read_into_0(cd: &mut CdBlock, fad: u32, n: u32) {
        cmd(cd, [0x48FC, 0, 0, 0]);
        cmd(cd, [0x3000, 0, 0, 0]);
        cd.write16(HIRQ, !PEND);
        cmd(
            cd,
            [0x1080 | (fad >> 16) as u16, fad as u16, 0x0080, n as u16],
        );
        run_until(cd, PEND, 2_000_000);
    }

    #[test]
    fn scdq_keeps_its_cadence_while_the_host_polls() {
        let mut cd = block();
        cmd(&mut cd, [0, 0, 0, 0]);
        run_until(&mut cd, SCDQ, 2_000);
        // Poll Get Sector Number every ~5 ms (faster than the 16.7 ms
        // drive cycle): SCDQ must still come back.
        cd.write16(HIRQ, !SCDQ);
        let mut seen = false;
        for _ in 0..20 {
            cmd(&mut cd, [0x5100, 0, 0, 0]);
            cd.run(200);
            if cd.hirq() & SCDQ != 0 {
                seen = true;
                break;
            }
        }
        assert!(seen, "SCDQ never rose while commands kept coming");
    }

    #[test]
    fn power_on_shows_cdblock() {
        let mut cd = CdBlock::new();
        assert_eq!(
            [0, 1, 2, 3].map(|i| cd.read16(CR1 + 4 * i)),
            [0x0043, 0x4442, 0x4C4F, 0x434B]
        );
        assert_eq!(cd.hirq(), HIRQ_INIT);
        // No periodic report overwrites the signature before a command.
        cd.run(10_000);
        assert_eq!(cd.read16(CR1), 0x0043);
        let r = cmd(&mut cd, [0, 0, 0, 0]);
        assert_eq!(r[0] >> 8, ST_NODISC as u16);
    }

    #[test]
    fn handshake_and_periodic_report() {
        let mut cd = block();
        cd.write16(HIRQ, !CMOK);
        for i in 0..4 {
            cd.write16(CR1 + 4 * i, 0);
        }
        cd.run(CMD_LATENCY - 1);
        assert_eq!(cd.hirq() & CMOK, 0);
        cd.run(1);
        assert_ne!(cd.hirq() & CMOK, 0);
        assert_eq!(cd.read16(CR1), (ST_PAUSE as u16) << 8);
        assert_eq!(cd.read16(CR1 + 4), 0x4101);
        assert_eq!(cd.read16(CR1 + 8), 0x0100);
        // The answer stays until CR4 is read.
        cd.write16(HIRQ, !SCDQ);
        cd.run(2000);
        assert_ne!(cd.hirq() & SCDQ, 0);
        assert_eq!(cd.read16(CR1) >> 8, ST_PAUSE as u16);
        assert_eq!(cd.read16(CR1 + 12), 150);
        cd.run(800);
        assert_eq!(cd.read16(CR1) >> 8, (ST_PAUSE | ST_PERI) as u16);
        // IRQ follows the mask.
        assert!(!cd.irq());
        cd.write16(0x9000C, SCDQ);
        assert!(cd.irq());
        // Registers repeat every 0x40 bytes.
        assert_eq!(cd.read16(0x90048), cd.read16(HIRQ));
    }

    #[test]
    fn toc_lists_tracks_and_lead_out() {
        let mut cd = block();
        let r = cmd(&mut cd, [0x0200, 0, 0, 0]);
        assert_eq!(r[0] >> 8, (ST_PAUSE | ST_TRNS) as u16);
        assert_eq!(r[1], 0xCC);
        assert_ne!(cd.hirq() & DRDY, 0);
        let toc: Vec<u32> = (0..102).map(|_| cd.read32(DATA)).collect();
        assert_eq!(toc[0], 0x4100_0096);
        assert_eq!(toc[1], 0x0100_0000 | AUDIO);
        assert_eq!(toc[2], 0xFFFF_FFFF);
        assert_eq!(toc[99], 0x4101_0000);
        assert_eq!(toc[100], 0x0102_0000);
        assert_eq!(toc[101], 0x0100_0000 | LEAD);
        assert_eq!(end_xfer(&mut cd), 204);
        assert_eq!(end_xfer(&mut cd), ALL24);
        let s = cmd(&mut cd, [0x0300, 0, 0, 0]);
        assert_eq!((s[2], s[3]), (0x0100, LEAD as u16));
    }

    #[test]
    fn play_reads_sectors_into_a_partition() {
        let mut cd = block();
        read_into_0(&mut cd, 166, 3);
        assert_eq!(count(&mut cd, 0), 3);
        assert_eq!(cmd(&mut cd, [0x3200, 0, 0, 0])[2], 0);
        // Paused after the range, at end + 1.
        let r = cmd(&mut cd, [0, 0, 0, 0]);
        assert_eq!((r[0] >> 8, r[3]), (ST_PAUSE as u16, 169));
        let buf = cmd(&mut cd, [0x5000, 0, 0, 0]);
        assert_eq!(buf[1..], [197, 0x1800, 200]);
        // Words, then longwords.
        let r = cmd(&mut cd, [0x6100, 0, 0, 2]);
        assert_eq!(r[0] >> 8, (ST_PAUSE | ST_TRNS) as u16);
        assert_eq!(read_words(&mut cd, 3), [0x0143, 0x4430, 0x3031]);
        assert_eq!(cd.read32(DATA), 0x0100_0000);
        assert_eq!(end_xfer(&mut cd), 5);
        assert_eq!(count(&mut cd, 0), 3);
        // Sector info and actual size.
        let i = cmd(&mut cd, [0x5400, 1, 0, 0]);
        assert_eq!((i[0] & 0xFF, i[1]), (0, 167));
        cmd(&mut cd, [0x5200, 0, 0, 0xFFFF]);
        assert_eq!(cmd(&mut cd, [0x5300, 0, 0, 0])[1], 3 * 1024);
        cmd(&mut cd, [0x6003, 0x0300, 0, 0]);
        cmd(&mut cd, [0x5200, 0, 0, 1]);
        assert_eq!(cmd(&mut cd, [0x5300, 0, 0, 0])[1], 1176);
        cmd(&mut cd, [0x6000, 0x0000, 0, 0]);
        // FAD search.
        cmd(&mut cd, [0x5500, 0, 0x0000, 168]);
        let s = cmd(&mut cd, [0x5600, 0, 0, 0]);
        assert_eq!((s[1], s[3]), (2, 168));
    }

    #[test]
    fn get_then_delete_and_delete() {
        let mut cd = block();
        read_into_0(&mut cd, 170, 5);
        cmd(&mut cd, [0x6200, 0, 0, 1]);
        assert_eq!(count(&mut cd, 0), 4);
        cd.write16(HIRQ, !EHST);
        cmd(&mut cd, [0x6300, 0, 0, 2]);
        // Only part is read; the whole range goes anyway.
        let w = read_words(&mut cd, 10);
        assert_eq!(w[0], 0x2200); // SUB's first record: 34 bytes long
        assert_eq!(cd.hirq() & EHST, 0);
        assert_eq!(end_xfer(&mut cd), 10);
        assert_ne!(cd.hirq() & EHST, 0);
        assert_eq!(count(&mut cd, 0), 2);
        assert_eq!(cmd(&mut cd, [0x5400, 0, 0, 0])[1], 173);
        // Empty partition: WAIT.
        let r = cmd(&mut cd, [0x6100, 0, 0x0100, 1]);
        assert_eq!(r[0] >> 8, (ST_PAUSE | ST_WAIT) as u16);
        // MPEG and unknown commands: REJECT.
        assert_eq!(cmd(&mut cd, [0x9300, 0, 0, 0])[0] >> 8, 0xFF);
        assert_eq!(cmd(&mut cd, [0xE200, 0, 0, 0])[0] >> 8, 0xFF);
    }

    #[test]
    fn filters_split_by_channel_and_range() {
        let mut cd = block();
        cmd(&mut cd, [0x48FC, 0, 0, 0]);
        // Filter 0: channel 1 -> partition 0, else -> filter 1 -> partition 1.
        cmd(&mut cd, [0x4201, 0, 0x0000, 0]);
        cmd(&mut cd, [0x4402, 0, 0x0000, 0]);
        cmd(&mut cd, [0x4603, 0x0001, 0x0000, 0]);
        assert_eq!(cmd(&mut cd, [0x4700, 0, 0x0000, 0])[1], 0x0001);
        assert_eq!(cmd(&mut cd, [0x4500, 0, 0x0000, 0])[0] & 0xFF, 2);
        cmd(&mut cd, [0x3000, 0, 0, 0]);
        cd.write16(HIRQ, !PEND);
        cmd(&mut cd, [0x1080, 190, 0x0080, 4]);
        run_until(&mut cd, PEND, 1_000_000);
        assert_eq!(count(&mut cd, 0), 2);
        assert_eq!(count(&mut cd, 1), 2);
        let i = cmd(&mut cd, [0x5400, 0, 0x0000, 0]);
        assert_eq!((i[1], i[2], i[3]), (191, 0x0101, 0x0800));
        // Reversed: channel 1 now goes to the false output.
        cmd(&mut cd, [0x4810, 0, 0, 0]);
        cmd(&mut cd, [0x4201, 0, 0x0000, 0]);
        cmd(&mut cd, [0x4412, 0, 0x0000, 0]);
        cmd(&mut cd, [0x4804, 0, 0, 0]);
        cd.write16(HIRQ, !PEND);
        cmd(&mut cd, [0x1080, 190, 0x0080, 4]);
        run_until(&mut cd, PEND, 1_000_000);
        assert_eq!(cmd(&mut cd, [0x5400, 0, 0x0000, 0])[1], 190);
        // FAD range: only 192.. passes filter 2.
        cmd(&mut cd, [0x48FC, 0, 0, 0]);
        cmd(&mut cd, [0x4000, 192, 0x0200, 10]);
        cmd(&mut cd, [0x4440, 0, 0x0200, 0]);
        cmd(&mut cd, [0x3000, 0, 0x0200, 0]);
        cd.write16(HIRQ, !PEND);
        cmd(&mut cd, [0x1080, 190, 0x0080, 4]);
        run_until(&mut cd, PEND, 1_000_000);
        assert_eq!(count(&mut cd, 2), 2);
        let r = cmd(&mut cd, [0x4100, 0, 0x0200, 0]);
        assert_eq!((r[1], r[3]), (192, 10));
        // Mode 2 form 1 at 2048: the user data after the subheader.
        cmd(&mut cd, [0x6100, 0, 0x0200, 1]);
        assert_eq!(cd.read16(DATA), 42 << 8);
        end_xfer(&mut cd);
    }

    #[test]
    fn put_copy_and_move() {
        let mut cd = block();
        cmd(&mut cd, [0x48FC, 0, 0, 0]);
        cmd(&mut cd, [0x6400, 0, 0x0300, 2]);
        assert_ne!(cd.hirq() & DRDY, 0);
        for i in 0..1024u32 {
            cd.write32(DATA, i);
        }
        assert_eq!(end_xfer(&mut cd), 2048);
        assert_eq!(count(&mut cd, 3), 2);
        cmd(&mut cd, [0x6505, 0, 0x0300, 0xFFFF]);
        assert_eq!(count(&mut cd, 5), 2);
        cmd(&mut cd, [0x6606, 1, 0x0300, 1]);
        assert_eq!(count(&mut cd, 3), 1);
        assert_eq!(count(&mut cd, 6), 1);
        assert_eq!(cmd(&mut cd, [0x6700, 0, 0, 0])[0] & 0xFF, 0);
        cmd(&mut cd, [0x6100, 0, 0x0600, 1]);
        assert_eq!(read_words(&mut cd, 4), [0, 512, 0, 513]);
        end_xfer(&mut cd);
    }

    #[test]
    fn file_system_commands() {
        let mut cd = block();
        cmd(&mut cd, [0x48FC, 0, 0, 0]);
        cd.write16(HIRQ, !EFLS);
        cmd(&mut cd, [0x7000, 0, 0x00FF, 0xFFFF]);
        assert_ne!(cd.hirq() & EFLS, 0);
        let s = cmd(&mut cd, [0x7200, 0, 0, 0]);
        assert_eq!((s[1], s[2], s[3]), (3, 0x0100, 2));
        let r = cmd(&mut cd, [0x7300, 0, 0x00FF, 0xFFFF]);
        assert_eq!(r[1], 18);
        let w = read_words(&mut cd, 18);
        end_xfer(&mut cd);
        assert_eq!(w[0..6], [0, 180, 0, 5000, 0, 0]);
        assert_eq!(w[6..12], [0, 171, 0, 2048, 0, 2]);
        assert_eq!(w[12..18], [0, 190, 0, 8192, 0, 0x0108]);
        // Into SUB (file id 3), its B.TXT (file id 2).
        cmd(&mut cd, [0x7000, 0, 0x0000, 3]);
        assert_eq!(cmd(&mut cd, [0x7200, 0, 0, 0])[1], 1);
        cmd(&mut cd, [0x7300, 0, 0x0000, 2]);
        let w = read_words(&mut cd, 6);
        end_xfer(&mut cd);
        assert_eq!(w[..4], [0, 185, 0, 100]);
        // Not a directory: REJECT.
        assert_eq!(cmd(&mut cd, [0x7000, 0, 0x0000, 2])[0] >> 8, 0xFF);
        cd.write16(HIRQ, !EFLS);
        cmd(&mut cd, [0x7400, 0, 0x0400, 2]);
        run_until(&mut cd, EFLS, 1_000_000);
        assert_eq!(count(&mut cd, 4), 1);
        assert_eq!(cmd(&mut cd, [0x3100, 0, 0, 0])[2], 0x0400);
        cmd(&mut cd, [0x6100, 0, 0x0400, 1]);
        assert_eq!(
            cd.read16(DATA),
            u16::from_be_bytes([file_byte(35, 0), file_byte(35, 1)])
        );
        end_xfer(&mut cd);
        // Back to the root through "..", then hold from file id 3.
        cmd(&mut cd, [0x7000, 0, 0x0000, 1]);
        cmd(&mut cd, [0x7100, 0, 0x0000, 3]);
        let s = cmd(&mut cd, [0x7200, 0, 0, 0]);
        assert_eq!((s[1], s[3]), (2, 3));
        // A file outside the held range: REJECT.
        assert_eq!(cmd(&mut cd, [0x7300, 0, 0x0000, 2])[0] >> 8, 0xFF);
    }

    #[test]
    fn missing_audio_track_does_not_feed_data_into_the_next_movie() {
        let mut disc = Mock::new();
        disc.tracks.truncate(1);
        let mut cd = CdBlock::new();
        cd.insert(Box::new(disc));
        cmd(&mut cd, [0x3000, 0, 0, 0]);
        cd.write16(HIRQ, !PEND);
        cmd(&mut cd, [0x1000, 0x0200, 0, 0x0200]);
        cd.run(44_100);
        assert_eq!(cd.used, 0);
        assert_eq!(cd.status(), ST_PAUSE);
        assert_ne!(cd.hirq() & PEND, 0);
        cd.write16(HIRQ, !PEND);
        cmd(&mut cd, [0x1080, 180, 0x0080, 3]);
        run_until(&mut cd, PEND, 44_100);
        assert_eq!(cd.parts[0].len(), 3);
        assert_eq!(cd.parts[0][0].fad, 180);
    }

    #[test]
    fn cdda_plays_the_audio_track() {
        let mut cd = block();
        cmd(&mut cd, [0x1000, 0x0201, 0x0000, 0x0201]);
        let mut out = Vec::new();
        for _ in 0..200 {
            cd.run(100);
            if cd.status() == ST_PLAY {
                break;
            }
        }
        cd.take_cdda(&mut out);
        out.clear();
        cd.run(1000);
        cd.take_cdda(&mut out);
        assert_eq!(out.len(), 2000);
        for p in out.chunks(2) {
            assert_eq!(p[1], !p[0]);
        }
        for w in out.chunks(2).collect::<Vec<_>>().windows(2) {
            assert_eq!(w[1][0], w[0][0].wrapping_add(1));
        }
        let r = cmd(&mut cd, [0, 0, 0, 0]);
        assert_eq!((r[0] >> 8, r[0] & 0x80, r[1]), (ST_PLAY as u16, 0, 0x0102));
        cmd(&mut cd, [0x2000, 0, 0, 0]);
        let q = read_words(&mut cd, 5);
        end_xfer(&mut cd);
        assert_eq!(q[0], 0x0102);
        // The track's end: PAUSE at the lead-out, PEND; nothing after it.
        run_until(&mut cd, PEND, 100_000);
        cd.take_cdda(&mut out);
        let n = out.len();
        cd.run(5000);
        cd.take_cdda(&mut out);
        assert_eq!(out.len(), n);
        assert_eq!(cmd(&mut cd, [0, 0, 0, 0])[3], LEAD as u16);
    }

    #[test]
    fn full_buffer_holds_the_drive() {
        let mut cd = block();
        cmd(&mut cd, [0x48FC, 0, 0, 0]);
        for _ in 0..4 {
            cmd(&mut cd, [0x6400, 0, 0x0100, 50]);
            end_xfer(&mut cd);
        }
        assert_eq!(cmd(&mut cd, [0x5000, 0, 0, 0])[1], 0);
        // No room for a put: EHST without DRDY.
        cd.write16(HIRQ, !(EHST | DRDY));
        cmd(&mut cd, [0x6400, 0, 0x0100, 1]);
        assert_eq!(cd.hirq() & (EHST | DRDY), EHST);
        cmd(&mut cd, [0x3000, 0, 0, 0]);
        cmd(&mut cd, [0x1080, 150, 0x0080, 3]);
        run_until(&mut cd, BFUL, 100_000);
        cd.run(5000);
        assert_eq!(cmd(&mut cd, [0, 0, 0, 0])[0] >> 8, ST_PAUSE as u16);
        cmd(&mut cd, [0x6200, 0, 0x0100, 10]);
        cd.write16(HIRQ, !PEND);
        run_until(&mut cd, PEND, 100_000);
        assert_eq!(count(&mut cd, 0), 3);
    }

    #[test]
    fn authentication_init_and_tray() {
        let mut cd = block();
        assert_eq!(cmd(&mut cd, [0xE100, 0, 0, 0])[1], 0);
        cd.write16(HIRQ, !EFLS);
        cmd(&mut cd, [0xE000, 0, 0, 0]);
        run_until(&mut cd, EFLS, 100_000);
        assert_eq!(cmd(&mut cd, [0xE100, 0, 0, 0])[1], 4);
        assert_eq!(cmd(&mut cd, [0xE100, 1, 0, 0])[1], 0);
        // Open tray, soft reset: HIRQ back to its pattern, DCHG kept.
        cmd(&mut cd, [0x0500, 0, 0, 0]);
        assert_eq!(cmd(&mut cd, [0, 0, 0, 0])[0] >> 8, ST_OPEN as u16);
        cmd(&mut cd, [0x0401, 0, 0, 0]);
        assert_eq!(cd.hirq(), HIRQ_INIT | DCHG);
        // A drive command closes the tray.
        cmd(&mut cd, [0x1100, 0, 0, 0]);
        assert_eq!(
            cmd(&mut cd, [0, 0, 0, 0])[0],
            (ST_STANDBY as u16) << 8 | 0xFF
        );
        cmd(&mut cd, [0x1180, 200, 0, 0]);
        cd.run(5000);
        let r = cmd(&mut cd, [0, 0, 0, 0]);
        assert_eq!((r[0] >> 8, r[3]), (ST_PAUSE as u16, 200));
        // Hardware info: no MPEG card.
        assert_eq!(cmd(&mut cd, [0x0100, 0, 0, 0])[1] >> 8, 0);
        let mut cd = block();
        cd.hle_boot();
        assert_eq!(cd.read16(CR1) >> 8, (ST_PAUSE | ST_PERI) as u16);
        assert_eq!(cmd(&mut cd, [0xE100, 0, 0, 0])[1], 4);
        cd.eject();
        assert_eq!(cmd(&mut cd, [0, 0, 0, 0])[0] >> 8, ST_OPEN as u16);
        cmd(&mut cd, [0x1000, 0, 0, 0]);
        assert_eq!(cmd(&mut cd, [0, 0, 0, 0])[0] >> 8, ST_NODISC as u16);
    }

    /// A fixed script touching most of the block.
    fn script(cd: &mut CdBlock) {
        read_into_0(cd, 160, 7);
        cmd(cd, [0x6300, 1, 0, 2]);
        read_words(cd, 100);
        cmd(cd, [0x1000, 0x0201, 0x0000, 0x0201]);
        cd.run(30_000);
        let mut v = Vec::new();
        cd.take_cdda(&mut v);
        cmd(cd, [0x7000, 0, 0x00FF, 0xFFFF]);
        cd.run(1234);
    }

    fn state(cd: &CdBlock) -> Vec<u8> {
        let mut w = Writer::new();
        cd.save(&mut w);
        w.buf
    }

    #[test]
    fn two_blocks_fed_the_same_calls_match() {
        let mut a = block();
        let mut b = block();
        script(&mut a);
        script(&mut b);
        assert_eq!(state(&a), state(&b));
    }

    #[test]
    fn savestate_round_trip() {
        let mut a = block();
        script(&mut a);
        let s = state(&a);
        let mut b = CdBlock::new();
        b.attach(Box::new(Mock::new()));
        b.load(&mut Reader::new(&s)).unwrap();
        assert_eq!(state(&b), s);
        for cd in [&mut a, &mut b] {
            cd.run(5000);
            cmd(cd, [0x5100, 0, 0, 0]);
        }
        let (mut x, mut y) = (Vec::new(), Vec::new());
        a.take_cdda(&mut x);
        b.take_cdda(&mut y);
        assert!(!x.is_empty());
        assert_eq!(x, y);
        assert_eq!(state(&a), state(&b));
        assert!(a.debug_report().contains("last commands"));
        assert!(b.load(&mut Reader::new(&s[..s.len() / 2])).is_err());
    }

    /// A real disc through the commands: TOC, the system area (FAD
    /// 150-165), authentication and the root directory. `AES_SAT_GAME`
    /// picks the image.
    #[test]
    #[ignore]
    fn real_game_toc_and_system_area() {
        let game = std::env::var("AES_SAT_GAME").unwrap_or_else(|_| {
            r"F:\Gaming\Games\Consoles\Sega\Saturn\Sega Rally\Sega Rally.cue".into()
        });
        let disc = super::super::disc::Disc::open(std::path::Path::new(&game)).unwrap();
        let mut cd = CdBlock::new();
        cd.insert(Box::new(disc));
        cmd(&mut cd, [0x0200, 0, 0, 0]);
        let toc: Vec<u32> = (0..102).map(|_| cd.read32(DATA)).collect();
        assert_eq!(end_xfer(&mut cd), 204);
        let tracks: Vec<String> = toc[..99]
            .iter()
            .filter(|&&e| e != 0xFFFF_FFFF)
            .map(|e| format!("{:02X}:{}", e >> 24, e & 0xFF_FFFF))
            .collect();
        println!(
            "TOC: {} tracks [{}], lead-out {}",
            tracks.len(),
            tracks.join(" "),
            toc[101] & 0xFF_FFFF
        );
        assert_eq!(toc[0], 0x4100_0096);
        assert_eq!(toc[99] >> 16 & 0xFF, 1);
        read_into_0(&mut cd, 150, 16);
        assert_eq!(count(&mut cd, 0), 16);
        let r = cmd(&mut cd, [0x6300, 0, 0, 0xFFFF]);
        assert_eq!(r[0] >> 8, (ST_PAUSE | ST_TRNS) as u16);
        let bytes: Vec<u8> = read_words(&mut cd, 16 * 1024)
            .iter()
            .flat_map(|w| w.to_be_bytes())
            .collect();
        assert_eq!(end_xfer(&mut cd), 16 * 1024);
        assert_eq!(&bytes[..16], b"SEGA SEGASATURN ");
        println!("system ID: {}", String::from_utf8_lossy(&bytes[16..0x70]));
        assert_eq!(count(&mut cd, 0), 0);
        cd.write16(HIRQ, !EFLS);
        cmd(&mut cd, [0xE000, 0, 0, 0]);
        run_until(&mut cd, EFLS, 100_000);
        assert_eq!(cmd(&mut cd, [0xE100, 0, 0, 0])[1], 4);
        cmd(&mut cd, [0x7000, 0, 0x00FF, 0xFFFF]);
        let s = cmd(&mut cd, [0x7200, 0, 0, 0]);
        println!("root: {} files held from id {}", s[1], s[3]);
        assert!(s[1] > 0);
    }
}
