//! The GD-ROM drive: the disc, the drive state the system calls report
//! (requests, streams, CD audio playback), and the drive's ATA register
//! file with its packet interface.

use aruan_snap::{Reader, Result, Writer};

use super::disc::{Disc, FAD_OFFSET, HD_AREA_LBA};
use super::holly::{Intc, ext};

/// `GDLOG=1`: the drive's ATA and packet commands on stderr.
fn gd_log() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var_os("GDLOG").is_some())
}

/// How long a completed, uncollected read keeps the drive busy (SH-4
/// clocks, 0.5 s).
const READ_HOLD: u64 = 100_000_000;

/// GD-ROM request state for the system-call interface.
#[derive(Clone, Debug)]
pub struct Request {
    pub id: u32,
    pub cmd: u32,
    pub params: [u32; 4],
    /// 2 = completed, 3 = streaming, -1 = failed.
    pub state: i32,
    /// Bytes moved so far (streams) / total.
    pub size: u32,
    /// Stream position (FAD) and sectors left.
    pub fad: u32,
    pub left: u32,
    /// Bytes of the current sector not yet handed out.
    pub buf: Vec<u8>,
    pub err: u32,
    /// SH-4 clock at which a read in progress (state 1) completes. Not
    /// saved: a loaded state completes its read at once.
    pub due: u64,
}

/// CD audio playback.
#[derive(Clone, Copy, Debug, Default)]
pub struct Cdda {
    pub playing: bool,
    pub paused: bool,
    pub fad: u32,
    pub start: u32,
    pub end: u32,
    pub repeat: u32,
}

pub struct Gdrom {
    pub disc: Option<Disc>,
    pub next_id: u32,
    pub reqs: Vec<Request>,
    pub sector_mode: [u32; 4],
    /// Stream transfer-end callbacks (DMA, PIO): (function, argument).
    pub dma_cb: (u32, u32),
    pub pio_cb: (u32, u32),
    pub cdda: Cdda,
    /// Sector position of the head (for status reports).
    pub head: u32,
    // ATA side
    pub status: u8,
    pub error: u8,
    pub features: u8,
    pub ireason: u8,
    pub sector_num: u8,
    /// Bytes the host still has to send for a data-out packet command.
    pub out_left: usize,
    /// Where SET_MODE's data-out bytes go in `mode`.
    out_at: usize,
    /// The drive's mode page (REQ_MODE / SET_MODE): settings in 0x00-0x09,
    /// then the drive's maker, firmware revision and date. Not saved
    /// (only the register path of the real BIOS uses it).
    pub mode: [u8; 32],
    pub byte_count: u16,
    pub drive_sel: u8,
    pub control: u8,
    packet: Vec<u8>,
    /// Data waiting to be read by PIO or DMA.
    pub data: Vec<u8>,
    data_pos: usize,
    intrq: bool,
    pub reads: u64,
    /// Serve the bootstrap (IP.BIN) as made for every region
    /// (`disc::region_free_sector`). Set for the real BIOS; not part of
    /// savestates.
    pub region_free: bool,
    /// The lid is open until this SH-4 clock (a disc change; not part of
    /// savestates).
    pub open_until: u64,
    /// The disc was changed and the program has not looked at the drive
    /// since.
    pub changed: bool,
}

impl Default for Gdrom {
    fn default() -> Self {
        Self::new()
    }
}

/// How long the lid stays open when the disc is changed (1.5 s).
pub const LID_OPEN_CLOCKS: u64 = 300_000_000;

/// The mode page a drive powers up with: standby time 180 (0x00B4,
/// big-endian, bytes 4-5), read flags 0x19, 8 read retries (byte 9),
/// maker "SE" (0x0A), firmware revision (0x12) and its date (0x1A).
fn default_mode() -> [u8; 32] {
    let mut m = [0u8; 32];
    m[4] = 0x00;
    m[5] = 0xB4;
    m[6] = 0x19;
    m[9] = 0x08;
    m[0x0A..0x12].copy_from_slice(b"SE      ");
    m[0x12..0x1A].copy_from_slice(b"Rev 6.43");
    m[0x1A..0x20].copy_from_slice(b"990408");
    m
}

const DRDY: u8 = 0x40;
const DSC: u8 = 0x10;
const DRQ: u8 = 0x08;
const ERR: u8 = 0x01;

impl Gdrom {
    pub fn new() -> Gdrom {
        Gdrom {
            disc: None,
            next_id: 1,
            reqs: Vec::new(),
            sector_mode: [0, 0x2000, 0x400, 2048],
            dma_cb: (0, 0),
            pio_cb: (0, 0),
            cdda: Cdda::default(),
            head: FAD_OFFSET,
            status: DRDY | DSC,
            error: 0,
            features: 0,
            ireason: 0,
            sector_num: 0x22, // standby, GD-ROM
            out_left: 0,
            out_at: 0,
            mode: default_mode(),
            byte_count: 0,
            drive_sel: 0,
            control: 0,
            packet: Vec::new(),
            data: Vec::new(),
            data_pos: 0,
            intrq: false,
            reads: 0,
            region_free: false,
            open_until: 0,
            changed: false,
        }
    }

    /// Put another disc in the drive (None = take it out): the lid is
    /// open for `LID_OPEN_CLOCKS` from `now`, CD audio stops and requests
    /// under way are dropped.
    pub fn change_disc(&mut self, disc: Option<Disc>, now: u64) {
        self.disc = disc;
        self.open_until = now + LID_OPEN_CLOCKS;
        self.changed = true;
        self.cdda = Cdda::default();
        self.reqs.clear();
        self.head = FAD_OFFSET;
    }

    pub fn lid_open(&self, now: u64) -> bool {
        now < self.open_until
    }

    // The ROM selects its boot protocol from the physical medium. A
    // rebuilt GD game on a CD still boots from the CD's last session.
    fn medium(&self) -> u8 {
        match &self.disc {
            Some(d) if d.gd => 0x80,
            Some(_) => 0x20,
            None => 0,
        }
    }

    /// The disc type code the game sees through the system call.
    pub fn disc_type(&self) -> u32 {
        match &self.disc {
            // CD-Rs whose bootstrap names a GD-ROM device are reported as
            // GD-ROMs: their programs (made for GD-ROM) refuse a CD-ROM.
            Some(d) if d.gd_like => 0x80,
            _ => self.medium() as u32,
        }
    }

    /// Read `count` data sectors from frame address `fad`.
    pub fn read_sectors(&mut self, fad: u32, count: u32) -> Option<Vec<u8>> {
        let d = self.disc.as_mut()?;
        let mut out = vec![0u8; count as usize * 2048];
        let lba = fad.checked_sub(FAD_OFFSET)?;
        let boot = if self.region_free { d.boot_lba() } else { None };
        for i in 0..count {
            let s = &mut out[i as usize * 2048..(i as usize + 1) * 2048];
            if !d.read_sector(lba + i, s) {
                return None;
            }
            if let Some(b) = boot
                && (b..b + 16).contains(&(lba + i))
            {
                super::disc::region_free_sector(lba + i - b, s);
            }
        }
        self.reads += count as u64;
        self.head = fad + count;
        Some(out)
    }

    /// The table of contents of an area (0 = single density / CD,
    /// 1 = high density), in the layout the system call returns:
    /// 99 entries, first, last, lead-out.
    pub fn toc(&self, area: u32) -> Option<Vec<u32>> {
        let d = self.disc.as_ref()?;
        let tracks: Vec<_> = d
            .tracks
            .iter()
            .filter(|t| {
                if d.gd {
                    (t.lba >= HD_AREA_LBA) == (area == 1)
                } else {
                    area == 0
                }
            })
            .collect();
        if tracks.is_empty() {
            return None;
        }
        let mut v = vec![0xFFFF_FFFFu32; 102];
        let ctrl = |audio: bool| if audio { 0x01u32 } else { 0x41 };
        for t in &tracks {
            let i = t.number as usize - 1;
            if i < 99 {
                v[i] = ctrl(t.audio) << 24 | (t.lba + FAD_OFFSET);
            }
        }
        let first = tracks.first().unwrap();
        let last = tracks.last().unwrap();
        v[99] = ctrl(first.audio) << 24 | (first.number as u32) << 16;
        v[100] = ctrl(last.audio) << 24 | (last.number as u32) << 16;
        v[101] = ctrl(last.audio) << 24 | (last.end() + FAD_OFFSET);
        Some(v)
    }

    // ---- ATA registers (0x005F7000-0x005F70FF) ----

    pub fn read_reg(&mut self, a: u32, intc: &mut Intc) -> u32 {
        match a & 0xFF {
            0x18 => self.status as u32, // alternate status
            0x80 => {
                // Data: two bytes at a time.
                let lo = self.data.get(self.data_pos).copied().unwrap_or(0) as u32;
                let hi = self.data.get(self.data_pos + 1).copied().unwrap_or(0) as u32;
                self.data_pos += 2;
                if self.data_pos >= self.data.len() && self.status & DRQ != 0 {
                    self.finish(intc);
                }
                lo | hi << 8
            }
            0x84 => self.error as u32,
            0x88 => self.ireason as u32,
            // Sector number register: disc format in the high nibble
            // (0 CD-DA, 1 CD-ROM, 2 CD-ROM XA, 3 CD-I, 8 GD-ROM), drive
            // state in the low one.
            0x8C => (self.medium() | self.drive_state()) as u32,
            0x90 => (self.byte_count & 0xFF) as u32,
            0x94 => (self.byte_count >> 8) as u32,
            0x98 => self.drive_sel as u32,
            0x9C => {
                // Status: reading it clears the interrupt.
                self.intrq = false;
                intc.ext &= !ext::GDROM;
                self.status as u32
            }
            _ => 0,
        }
    }

    pub fn write_reg(&mut self, a: u32, v: u32, intc: &mut Intc) {
        match a & 0xFF {
            0x18 => self.control = v as u8,
            0x80 => {
                if self.out_left > 0 && self.status & DRQ != 0 && self.ireason & 3 == 0 {
                    for b in [v as u8, (v >> 8) as u8].into_iter().take(self.out_left) {
                        // Settings bytes only: the drive's own strings stay.
                        if self.out_at < 0x0A {
                            self.mode[self.out_at] = b;
                        }
                        self.out_at += 1;
                    }
                    self.out_left = self.out_left.saturating_sub(2);
                    if self.out_left == 0 {
                        self.finish(intc);
                    }
                } else if self.packet.len() < 12 && self.status & DRQ != 0 && self.ireason & 1 != 0 {
                    self.packet.push(v as u8);
                    self.packet.push((v >> 8) as u8);
                    if self.packet.len() >= 12 {
                        let p = std::mem::take(&mut self.packet);
                        self.packet_command(&p, intc);
                    }
                }
            }
            0x84 => self.features = v as u8,
            0x88 => {}
            0x8C => {}
            0x90 => self.byte_count = (self.byte_count & 0xFF00) | (v as u16 & 0xFF),
            0x94 => self.byte_count = (self.byte_count & 0xFF) | (v as u16 & 0xFF) << 8,
            0x98 => self.drive_sel = v as u8,
            0x9C => self.ata_command(v as u8, intc),
            _ => {}
        }
    }

    fn interrupt(&mut self, intc: &mut Intc) {
        if self.control & 2 == 0 {
            self.intrq = true;
            intc.ext |= ext::GDROM;
        }
    }

    fn finish(&mut self, intc: &mut Intc) {
        self.status = DRDY | DSC;
        self.ireason = 3;
        self.data.clear();
        self.data_pos = 0;
        self.interrupt(intc);
    }

    fn ata_command(&mut self, cmd: u8, intc: &mut Intc) {
        if gd_log() {
            eprintln!("gd ata {cmd:02X} features {:02X}", self.features);
        }
        match cmd {
            0xA0 => {
                // PACKET: ready for the 12 command bytes.
                self.packet.clear();
                self.status = DRDY | DRQ;
                self.ireason = 1;
            }
            0x08 => {
                // Soft reset.
                self.status = DRDY | DSC;
                self.error = 0;
                self.interrupt(intc);
            }
            0xA1 => {
                // Identify packet device.
                let mut id = vec![0u8; 80];
                id[0] = 0x00;
                id[1] = 0xB4;
                id[2] = 0x19;
                id[3] = 0x00;
                id[4] = 0x00;
                id[5] = 0x08;
                let mut text = b"SE      CD-ROM DRIVE    6.42".to_vec();
                text.resize(40, b' ');
                id[8..48].copy_from_slice(&text);
                self.send_pio(id, intc);
            }
            0xEF => {
                // Set features.
                self.status = DRDY | DSC;
                self.interrupt(intc);
            }
            _ => {
                self.status = DRDY | ERR;
                self.error = 0x04;
                self.interrupt(intc);
            }
        }
    }

    fn send_pio(&mut self, data: Vec<u8>, intc: &mut Intc) {
        self.byte_count = data.len().min(0xFFFE) as u16;
        self.data = data;
        self.data_pos = 0;
        self.status = DRDY | DRQ;
        self.ireason = 2;
        self.interrupt(intc);
    }

    /// The SPI packet commands.
    fn packet_command(&mut self, p: &[u8], intc: &mut Intc) {
        let dma = self.features & 1 != 0;
        if gd_log() {
            eprintln!("gd packet {:02X?} dma {dma}", p);
        }
        match p[0] {
            0x00 => {
                // TEST_UNIT
                self.finish(intc);
            }
            0x10 => {
                // REQ_STAT
                let st = self.drive_state();
                let mut r = vec![st, self.medium(), 0, 0, 0, 0, 0, 0, 0, 0];
                let fad = self.head;
                r[5] = (fad >> 16) as u8;
                r[6] = (fad >> 8) as u8;
                r[7] = fad as u8;
                let (off, n) = (p[2] as usize, p[4] as usize);
                let r: Vec<u8> = r.into_iter().skip(off).take(n.max(1)).collect();
                self.send_pio(r, intc);
            }
            0x11 => {
                // REQ_MODE: `n` bytes of the mode page from `off`.
                let (off, n) = (p[2] as usize, p[4] as usize);
                let r: Vec<u8> = self.mode.iter().copied().skip(off).take(n.max(1)).collect();
                self.send_pio(r, intc);
            }
            0x12 => {
                // SET_MODE: the host sends the mode bytes (PIO out) for
                // the page from offset p[2].
                let n = p[4] as usize;
                self.out_at = p[2] as usize;
                if n == 0 {
                    self.finish(intc);
                } else {
                    self.out_left = n;
                    self.byte_count = n as u16;
                    self.status = DRDY | DRQ;
                    self.ireason = 0;
                    self.interrupt(intc);
                }
            }
            0x14 => {
                // GET_TOC
                let area = (p[1] & 1) as u32;
                let n = (p[3] as usize) << 8 | p[4] as usize;
                match self.toc(area) {
                    Some(t) => {
                        let mut r = Vec::new();
                        for w in t {
                            // Big-endian FAD, control/address in the top byte.
                            r.push((w >> 24) as u8);
                            r.push((w >> 16) as u8);
                            r.push((w >> 8) as u8);
                            r.push(w as u8);
                        }
                        let r: Vec<u8> = r.into_iter().take(n.max(4)).collect();
                        self.send_pio(r, intc);
                    }
                    None => {
                        self.status = DRDY | ERR;
                        self.error = 0x50;
                        self.interrupt(intc);
                    }
                }
            }
            0x15 => {
                // REQ_SES 0 returns the session count and lead-out.
                // A numbered session returns its first track and start FAD.
                let entry = self.disc.as_ref().and_then(|d| {
                    if p[2] == 0 {
                        let count = d.tracks.last()?.session;
                        Some((count, d.leadout()))
                    } else {
                        let first = d.tracks.iter().find(|t| t.session == p[2])?;
                        Some((first.number, first.lba))
                    }
                });
                let Some((number, lba)) = entry else {
                    self.status = DRDY | ERR;
                    self.error = 0x50;
                    self.interrupt(intc);
                    return;
                };
                let [_, hi, mid, lo] = (lba + FAD_OFFSET).to_be_bytes();
                let r = vec![self.drive_state(), 0, number, hi, mid, lo];
                self.send_pio(r, intc);
            }
            0x30 => {
                // CD_READ: FAD in bytes 2-4, count in 8-10.
                let fad = (p[2] as u32) << 16 | (p[3] as u32) << 8 | p[4] as u32;
                let n = (p[8] as u32) << 16 | (p[9] as u32) << 8 | p[10] as u32;
                match self.read_sectors(fad, n) {
                    Some(data) => {
                        if dma {
                            self.data = data;
                            self.data_pos = 0;
                            self.status = DRDY | DRQ;
                            self.ireason = 2;
                        } else {
                            self.send_pio(data, intc);
                        }
                    }
                    None => {
                        self.status = DRDY | ERR;
                        self.error = 0x50;
                        self.interrupt(intc);
                    }
                }
            }
            0x40 => {
                // CD_SCD: subcode, nothing playing.
                let n = (p[3] as usize) << 8 | p[4] as usize;
                let mut r = vec![0u8; n.max(4)];
                r[1] = if self.cdda.playing { 0x11 } else { 0x15 };
                r[3] = n.min(255) as u8;
                self.send_pio(r, intc);
            }
            0x70 => {
                // Security check: the drive unlocks the disc.
                self.sector_num = 0x22 | if self.disc_type() == 0x80 { 0x80 } else { 0 };
                self.finish(intc);
            }
            0x71 => {
                // Security response block.
                let r = vec![0u8; 0x200];
                self.send_pio(r, intc);
            }
            _ => self.finish(intc),
        }
    }

    fn drive_state(&self) -> u8 {
        if self.cdda.playing { 3 } else { 1 }
    }

    /// Data for a G1 DMA of `len` bytes.
    pub fn take_dma(&mut self, len: usize, intc: &mut Intc) -> Vec<u8> {
        let end = (self.data_pos + len).min(self.data.len());
        let v = self.data[self.data_pos..end].to_vec();
        self.data_pos = end;
        if self.data_pos >= self.data.len() {
            // The command is done: the drive raises its interrupt (ISTEXT
            // bit 0), which the boot ROM waits for after the G1 DMA.
            self.status = DRDY | DSC;
            self.ireason = 3;
            self.data.clear();
            self.data_pos = 0;
            self.interrupt(intc);
        }
        v
    }

    /// Scheduled drive work; returns the delay to the next step.
    pub fn step(&mut self, intc: &mut Intc) -> Option<u64> {
        if self.intrq {
            intc.ext |= ext::GDROM;
        }
        None
    }

    /// A read is in progress, or completed but not yet collected by
    /// CHECK_COMMAND (the system calls take no new command meanwhile).
    /// An uncollected read stops blocking half a second after it
    /// completed, so a program that never asks can't lock the drive.
    pub fn busy(&self, now: u64) -> bool {
        self.reqs.iter().any(|r| {
            r.state == 1 || (r.state == 2 && matches!(r.cmd, 16 | 17) && now < r.due + READ_HOLD)
        })
    }

    /// Complete the reads whose time has come.
    pub fn advance(&mut self, now: u64) {
        for r in self.reqs.iter_mut() {
            if r.state == 1 && r.due <= now {
                r.state = 2;
            }
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32(self.next_id);
        w.u32s(&self.sector_mode);
        w.u32(self.dma_cb.0);
        w.u32(self.dma_cb.1);
        w.u32(self.pio_cb.0);
        w.u32(self.pio_cb.1);
        w.bool(self.cdda.playing);
        w.bool(self.cdda.paused);
        w.u32(self.cdda.fad);
        w.u32(self.cdda.start);
        w.u32(self.cdda.end);
        w.u32(self.cdda.repeat);
        w.u32(self.head);
        w.u32(self.reqs.len() as u32);
        for r in &self.reqs {
            w.u32(r.id);
            w.u32(r.cmd);
            w.u32s(&r.params);
            w.i32(r.state);
            w.u32(r.size);
            w.u32(r.fad);
            w.u32(r.left);
            w.bytes(&r.buf);
            w.u32(r.err);
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        self.next_id = r.u32()?;
        let sm = r.u32s()?;
        if sm.len() != 4 {
            return Err("GD-ROM sector mode".into());
        }
        self.sector_mode.copy_from_slice(&sm);
        self.dma_cb = (r.u32()?, r.u32()?);
        self.pio_cb = (r.u32()?, r.u32()?);
        self.cdda.playing = r.bool()?;
        self.cdda.paused = r.bool()?;
        self.cdda.fad = r.u32()?;
        self.cdda.start = r.u32()?;
        self.cdda.end = r.u32()?;
        self.cdda.repeat = r.u32()?;
        self.head = r.u32()?;
        let n = r.u32()?;
        self.reqs.clear();
        for _ in 0..n {
            let id = r.u32()?;
            let cmd = r.u32()?;
            let p = r.u32s()?;
            let mut params = [0u32; 4];
            for (d, s) in params.iter_mut().zip(p.iter()) {
                *d = *s;
            }
            self.reqs.push(Request {
                id,
                cmd,
                params,
                state: r.i32()?,
                size: r.u32()?,
                fad: r.u32()?,
                left: r.u32()?,
                buf: r.bytes()?.to_vec(),
                err: r.u32()?,
                due: 0,
            });
        }
        Ok(())
    }
}
