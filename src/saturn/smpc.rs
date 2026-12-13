//! SMPC: the system manager and peripheral control chip (a 4-bit
//! microcontroller on the Saturn board). Written from Sega's SMPC user's
//! manual: the command register and its commands (CPU / sound / CD power,
//! reset, clock change, INTBACK, the RTC, the four bytes of battery-backed
//! SMEM), the input / output registers, the status flag, and the parallel
//! ports in direct mode.
//!
//! Registers sit on odd byte addresses from $0010_0001: IREG0-6 ($01-$0D),
//! COMREG ($1F), OREG0-31 ($21-$5F), SR ($61), SF ($63), PDR1 / PDR2
//! ($75 / $77), DDR1 / DDR2 ($79 / $7B), IOSEL ($7D), EXLE ($7F).
//!
//! Time is counted in SH-2 clocks. The RTC never reads the host: it starts
//! at a fixed power-on time (or what the front end sets) and advances with
//! emulated time only.

use aruan_snap::{Reader, Result, Writer};

/// Saturn pad bits (1 = pressed) for [`Smpc::set_pads`].
pub mod pad {
    pub const RIGHT: u16 = 1 << 15;
    pub const LEFT: u16 = 1 << 14;
    pub const DOWN: u16 = 1 << 13;
    pub const UP: u16 = 1 << 12;
    pub const START: u16 = 1 << 11;
    pub const A: u16 = 1 << 10;
    pub const C: u16 = 1 << 9;
    pub const B: u16 = 1 << 8;
    pub const R: u16 = 1 << 7;
    pub const X: u16 = 1 << 6;
    pub const Y: u16 = 1 << 5;
    pub const Z: u16 = 1 << 4;
    pub const L: u16 = 1 << 3;
}

/// What a command asks the rest of the machine to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    MasterReset,
    SlaveOn,
    SlaveOff,
    SoundOn,
    SoundOff,
    CdOn,
    CdOff,
    SystemReset,
    /// true = 352 mode (28.6 MHz), false = 320 mode (26.8 MHz).
    Clock(bool),
    Nmi,
}

/// 1998-01-01 00:00:00, Thursday: the power-on clock (seconds since
/// 1980-01-01 in our own count).
pub const POWER_ON_CLOCK: u64 = 568_080_000;

/// SH-2 clocks from a continue request to the next peripheral data
/// (a few pad reads: tens of microseconds).
const CONTINUE_CLOCKS: u32 = 2000;

pub struct Smpc {
    ireg: [u8; 7],
    oreg: [u8; 32],
    comreg: u8,
    sr: u8,
    sf: bool,
    pdr: [u8; 2],
    ddr: [u8; 2],
    iosel: u8,
    exle: u8,
    /// Battery-backed SMEM.
    pub smem: [u8; 4],
    /// Seconds since 1980-01-01.
    clock: u64,
    /// SH-2 clocks into the current second.
    sub: u64,
    /// SH-2 clocks per second (follows the clock mode).
    pub hz: u64,
    /// Command in progress and clocks until it completes.
    busy: Option<(u8, u32)>,
    /// INTBACK: peripheral data still to hand out (after the status, or
    /// what did not fit in the OREGs).
    pending_pads: bool,
    /// IREG0 bit 7 as last seen: a continue request is a CHANGE of it.
    cont_bit: bool,
    /// IREG1 of the running INTBACK (port modes, PEN).
    intback_ireg1: u8,
    /// Peripheral bytes not handed out yet (the next continue's OREGs).
    per_rest: Vec<u8>,
    /// Whether the next result is the first peripheral data (SR PDL).
    per_first: bool,
    /// The running INTBACK command is a continue request.
    continuing: bool,
    /// What is plugged into ports 1 / 2 (a standard pad or nothing).
    pub connected: [bool; 2],
    resd: bool,
    /// Console area code (1 Japan, 4 North America, 0xC Europe PAL).
    pub area: u8,
    pads: [u16; 2],
    actions: Vec<Action>,
    irq: bool,
    pub clock352: bool,
    /// Time was set by the program (OREG0 STE).
    ste: bool,
}

impl Default for Smpc {
    fn default() -> Self {
        Self::new()
    }
}

/// `AES_SAT_SMPCLOG=1`: commands and IREG0 writes to stderr
/// (`AES_SAT_SMPCREAD=1` adds every register read).
fn log_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("AES_SAT_SMPCLOG").is_some())
}

fn bcd(v: u32) -> u8 {
    (((v / 10) % 10) << 4 | (v % 10)) as u8
}

fn from_bcd(v: u8) -> u32 {
    (v >> 4) as u32 * 10 + (v & 15) as u32
}

const DAYS: [u32; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];

fn leap(y: u32) -> bool {
    (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
}

/// (year, month 1-12, day, weekday 0 = Sunday, hour, minute, second).
pub fn civil(secs: u64) -> (u32, u32, u32, u32, u32, u32, u32) {
    let mut days = (secs / 86400) as u32;
    let rem = (secs % 86400) as u32;
    // 1980-01-01 was a Tuesday.
    let wday = (days + 2) % 7;
    let mut y = 1980;
    loop {
        let n = if leap(y) { 366 } else { 365 };
        if days < n {
            break;
        }
        days -= n;
        y += 1;
    }
    let mut m = 0;
    loop {
        let n = DAYS[m] + (m == 1 && leap(y)) as u32;
        if days < n {
            break;
        }
        days -= n;
        m += 1;
    }
    (y, m as u32 + 1, days + 1, wday, rem / 3600, rem / 60 % 60, rem % 60)
}

/// Seconds since 1980-01-01 of a date.
pub fn to_secs(y: u32, mo: u32, d: u32, h: u32, mi: u32, s: u32) -> u64 {
    let mut days = 0u64;
    for yy in 1980..y.max(1980) {
        days += if leap(yy) { 366 } else { 365 };
    }
    for m in 0..(mo.clamp(1, 12) - 1) as usize {
        days += (DAYS[m] + (m == 1 && leap(y)) as u32) as u64;
    }
    days += d.max(1) as u64 - 1;
    days * 86400 + (h * 3600 + mi * 60 + s) as u64
}

impl Smpc {
    pub fn new() -> Smpc {
        Smpc {
            ireg: [0; 7],
            oreg: [0; 32],
            comreg: 0,
            sr: 0,
            sf: false,
            pdr: [0x7F; 2],
            ddr: [0; 2],
            iosel: 0,
            exle: 0,
            smem: [0; 4],
            clock: POWER_ON_CLOCK,
            sub: 0,
            hz: 26_846_587,
            busy: None,
            pending_pads: false,
            cont_bit: false,
            intback_ireg1: 0,
            per_rest: Vec::new(),
            per_first: true,
            continuing: false,
            connected: [true, false],
            resd: true,
            area: 4,
            pads: [0; 2],
            actions: Vec::new(),
            irq: false,
            clock352: false,
            ste: false,
        }
    }

    /// Seconds since 1980-01-01 the RTC holds.
    pub fn rtc(&self) -> u64 {
        self.clock
    }

    pub fn set_rtc(&mut self, secs: u64) {
        self.clock = secs;
        self.sub = 0;
    }

    pub fn set_pads(&mut self, pads: [u16; 2]) {
        self.pads = pads;
    }

    pub fn take_actions(&mut self) -> Vec<Action> {
        std::mem::take(&mut self.actions)
    }

    /// The System Manager interrupt (INTBACK results ready); cleared when
    /// taken.
    pub fn take_irq(&mut self) -> bool {
        std::mem::take(&mut self.irq)
    }

    /// Clocks until a command completes (u32::MAX = idle).
    pub fn until_event(&self) -> u32 {
        self.busy.map_or(u32::MAX, |(_, t)| t)
    }

    pub fn run(&mut self, cycles: u32) {
        self.sub += cycles as u64;
        while self.sub >= self.hz {
            self.sub -= self.hz;
            self.clock += 1;
        }
        if let Some((cmd, t)) = self.busy {
            if t <= cycles {
                self.busy = None;
                self.complete(cmd);
            } else {
                self.busy = Some((cmd, t - cycles));
            }
        }
    }

    /// A standard pad's report in SMPC control mode: port status F1
    /// (direct connection, one connector), Saturn peripheral ID 02
    /// (digital device, 2 data bytes), then Right Left Down Up Start A C B
    /// and R X Y Z L 1 0 0, a pressed button reading 0 (SMPC manual,
    /// "SATURN Standard PAD Data Format in SMPC Control Mode").
    fn pad_bytes(&self, port: usize) -> [u8; 4] {
        let p = self.pads[port];
        [0xF1, 0x02, !(p >> 8) as u8, (!(p as u8) & 0xF8) | 0x04]
    }

    /// The peripheral data of one INTBACK: each port not in 0-byte mode
    /// gives its port status and data; a port in 0-byte mode is left out
    /// (the next port's data moves up).
    fn peripheral_stream(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for port in 0..2 {
            let mode = self.intback_ireg1 >> (4 + 2 * port) & 3;
            if mode == 3 {
                continue;
            }
            if self.connected[port] {
                out.extend_from_slice(&self.pad_bytes(port));
            } else {
                // Nothing connected: multitap ID F, no connectors.
                out.push(0xF0);
            }
        }
        out
    }

    /// SR while peripheral data is handed out: 1, PDL, NPE, RESB, the
    /// port modes of IREG1.
    fn peripheral_sr(&self, first: bool, remaining: bool) -> u8 {
        0x80 | (first as u8) << 6 | (remaining as u8) << 5 | (self.intback_ireg1 >> 4 & 0x0F)
    }

    fn complete(&mut self, cmd: u8) {
        match cmd {
            0x10 => self.intback_done(),
            0x16 => {
                // SETTIME: IREG0-6 = year (2 bytes), weekday/month, day,
                // hour, minute, second, BCD.
                let i = self.ireg;
                let y = from_bcd(i[0]) * 100 + from_bcd(i[1]);
                let mo = (i[2] & 15) as u32;
                self.clock = to_secs(y, mo, from_bcd(i[3]), from_bcd(i[4]), from_bcd(i[5]), from_bcd(i[6]));
                self.sub = 0;
                self.ste = true;
                self.oreg[31] = cmd;
            }
            0x17 => {
                self.smem.copy_from_slice(&self.ireg[..4]);
                self.oreg[31] = cmd;
            }
            _ => {
                let a = match cmd {
                    0x00 => Some(Action::MasterReset),
                    0x02 => Some(Action::SlaveOn),
                    0x03 => Some(Action::SlaveOff),
                    0x06 => Some(Action::SoundOn),
                    0x07 => Some(Action::SoundOff),
                    0x08 => Some(Action::CdOn),
                    0x09 => Some(Action::CdOff),
                    0x0D => Some(Action::SystemReset),
                    0x0E => {
                        self.clock352 = true;
                        Some(Action::Clock(true))
                    }
                    0x0F => {
                        self.clock352 = false;
                        Some(Action::Clock(false))
                    }
                    0x18 => Some(Action::Nmi),
                    0x19 => {
                        self.resd = false;
                        None
                    }
                    0x1A => {
                        self.resd = true;
                        None
                    }
                    _ => None,
                };
                if let Some(a) = a {
                    self.actions.push(a);
                }
                self.oreg[31] = cmd;
            }
        }
        self.sf = false;
    }

    fn intback_done(&mut self) {
        if std::mem::take(&mut self.continuing) {
            self.pads_out();
            self.irq = true;
            return;
        }
        let status = self.ireg[0] & 1 != 0;
        self.intback_ireg1 = self.ireg[1];
        let pen = self.intback_ireg1 & 0x08 != 0;
        self.per_rest.clear();
        self.per_first = true;
        if status {
            let (y, mo, d, wd, h, mi, s) = civil(self.clock);
            self.oreg[0] = 0x80 * self.ste as u8 | 0x40 * self.resd as u8;
            self.oreg[1] = bcd(y / 100);
            self.oreg[2] = bcd(y % 100);
            self.oreg[3] = (wd << 4 | mo) as u8;
            self.oreg[4] = bcd(d);
            self.oreg[5] = bcd(h);
            self.oreg[6] = bcd(mi);
            self.oreg[7] = bcd(s);
            self.oreg[8] = 0; // cartridge code
            self.oreg[9] = self.area;
            // System status 1: DOTSEL (352 mode), MSHNMI, SYSRES, SNDRES
            // high bits fixed to 0011.
            self.oreg[10] = 0x34 | (self.clock352 as u8) << 6 | 0x0A;
            self.oreg[11] = 0;
            self.oreg[12..16].copy_from_slice(&self.smem);
            self.oreg[31] = 0x10;
            self.pending_pads = pen;
            // SR after the status: 0, 1, PDE (peripheral data remain),
            // RESB.
            self.sr = 0x40 | (pen as u8) << 5 | (self.intback_ireg1 >> 4 & 0x0F);
        } else if pen {
            self.pending_pads = true;
            self.pads_out();
        } else {
            self.pending_pads = false;
        }
        self.irq = true;
    }

    /// Hands out the next (up to 32) bytes of peripheral data.
    fn pads_out(&mut self) {
        if self.per_first {
            self.per_rest = self.peripheral_stream();
        }
        self.oreg = [0xFF; 32];
        let n = self.per_rest.len().min(32);
        self.oreg[..n].copy_from_slice(&self.per_rest[..n]);
        self.per_rest.drain(..n);
        if n < 32 {
            self.oreg[31] = 0x10;
        }
        let remaining = !self.per_rest.is_empty();
        self.sr = self.peripheral_sr(self.per_first, remaining);
        self.per_first = false;
        self.pending_pads = remaining;
    }

    fn command(&mut self, cmd: u8) {
        if log_on() {
            eprintln!("smpc command {cmd:02X} ireg {:02X?}", self.ireg);
        }
        self.comreg = cmd;
        self.sf = true;
        self.continuing = false;
        self.pending_pads = false;
        let t = match cmd {
            // INTBACK: about 320 us for the status.
            0x10 => 8000,
            // Clock change / resets: a few hundred microseconds.
            0x0D..=0x0F => 3000,
            _ => 800,
        };
        self.busy = Some((cmd, t));
    }

    pub fn read8(&mut self, off: u32) -> u8 {
        let r = (off & 0x7F) as usize;
        let v = self.read8_inner(r);
        if log_on() && std::env::var_os("AES_SAT_SMPCREAD").is_some() {
            eprintln!("smpc read {r:02X} = {v:02X}");
        }
        v
    }

    fn read8_inner(&mut self, r: usize) -> u8 {
        match r {
            0x21..=0x5F if r & 1 == 1 => self.oreg[(r - 0x21) / 2],
            0x61 => self.sr,
            0x63 => self.sf as u8,
            0x75 | 0x77 => {
                let p = (r - 0x75) / 2;
                self.direct_read(p)
            }
            0x79 | 0x7B => self.ddr[(r - 0x79) / 2],
            _ => 0,
        }
    }

    /// Direct mode (IOSEL set): what the port's pins read. Output bits
    /// (DDR 1) read back PDR; inputs come from the pad. A standard pad
    /// answers TH / TR with (SMPC manual, "SATURN Standard PAD Data
    /// Format for SH-2 Direct Mode"; TL = 1, a pressed button = 0):
    /// TH 1 TR 1: L 1 0 0 (its Mega Drive ID 7 with TH 0 below),
    /// TH 0 TR 1: Right Left Down Up, TH 1 TR 0: Start A C B,
    /// TH 0 TR 0: R X Y Z. Nothing connected reads all ones (pull-ups).
    fn direct_read(&self, p: usize) -> u8 {
        let ddr = self.ddr[p] & 0x7F;
        let out = self.pdr[p] & ddr;
        if self.iosel >> p & 1 == 0 {
            return out;
        }
        // Undriven lines float high.
        let th = (self.pdr[p] | !ddr) & 0x40 != 0;
        let tr = (self.pdr[p] | !ddr) & 0x20 != 0;
        let input = if self.connected[p] {
            let pad = !self.pads[p];
            let n = match (th, tr) {
                (true, true) => (pad >> 3 & 1) << 3 | 0x04,
                (false, true) => pad >> 12 & 0x0F,
                (true, false) => pad >> 8 & 0x0F,
                (false, false) => pad >> 4 & 0x0F,
            } as u8;
            0x70 | n
        } else {
            0x7F
        };
        out | (input & !ddr & 0x7F)
    }

    pub fn write8(&mut self, off: u32, v: u8) {
        let r = (off & 0x7F) as usize;
        match r {
            0x01 => {
                // IREG0 while an INTBACK has data left: a break request
                // (bit 6 = 1) ends it, a continue request (bit 7 CHANGED
                // since the last write) asks for the next data.
                if log_on() && self.comreg == 0x10 {
                    eprintln!("smpc ireg0 {v:02X} (pending pads {})", self.pending_pads);
                }
                self.ireg[0] = v;
                let cont = v & 0x80 != 0;
                let toggled = cont != self.cont_bit;
                self.cont_bit = cont;
                if self.comreg == 0x10 && self.busy.is_none() && self.pending_pads {
                    if v & 0x40 != 0 {
                        self.pending_pads = false;
                        self.per_rest.clear();
                        self.sr &= !0x20;
                    } else if toggled {
                        self.continuing = true;
                        self.sf = true;
                        self.busy = Some((0x10, CONTINUE_CLOCKS));
                    }
                }
            }
            0x03..=0x0D if r & 1 == 1 => self.ireg[(r - 1) / 2] = v,
            0x1F => self.command(v),
            0x63 => self.sf = v & 1 != 0,
            0x75 | 0x77 => self.pdr[(r - 0x75) / 2] = v & 0x7F,
            0x79 | 0x7B => self.ddr[(r - 0x79) / 2] = v & 0x7F,
            0x7D => self.iosel = v & 3,
            0x7F => self.exle = v & 3,
            _ => {}
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.u8(2);
        w.bytes(&self.ireg);
        w.bytes(&self.oreg);
        for v in [self.comreg, self.sr, self.iosel, self.exle, self.area] {
            w.u8(v);
        }
        w.bool(self.sf);
        w.bytes(&self.pdr);
        w.bytes(&self.ddr);
        w.bytes(&self.smem);
        w.u64(self.clock);
        w.u64(self.sub);
        w.u64(self.hz);
        w.bool(self.busy.is_some());
        let (c, t) = self.busy.unwrap_or((0, 0));
        w.u8(c);
        w.u32(t);
        for v in [self.pending_pads, self.cont_bit, self.resd, self.irq, self.clock352, self.ste] {
            w.bool(v);
        }
        w.u8(self.intback_ireg1);
        w.bool(self.per_first);
        w.bool(self.continuing);
        w.bool(self.connected[0]);
        w.bool(self.connected[1]);
        w.bytes(&self.per_rest);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let ver = r.u8()?;
        if ver != 1 && ver != 2 {
            return Err("SMPC state version".into());
        }
        r.bytes_into(&mut self.ireg)?;
        r.bytes_into(&mut self.oreg)?;
        self.comreg = r.u8()?;
        self.sr = r.u8()?;
        self.iosel = r.u8()?;
        self.exle = r.u8()?;
        self.area = r.u8()?;
        self.sf = r.bool()?;
        r.bytes_into(&mut self.pdr)?;
        r.bytes_into(&mut self.ddr)?;
        r.bytes_into(&mut self.smem)?;
        self.clock = r.u64()?;
        self.sub = r.u64()?;
        self.hz = r.u64()?;
        let b = r.bool()?;
        let c = r.u8()?;
        let t = r.u32()?;
        self.busy = b.then_some((c, t));
        self.pending_pads = r.bool()?;
        self.cont_bit = r.bool()?;
        self.resd = r.bool()?;
        self.irq = r.bool()?;
        self.clock352 = r.bool()?;
        self.ste = r.bool()?;
        self.per_rest.clear();
        if ver >= 2 {
            self.intback_ireg1 = r.u8()?;
            self.per_first = r.bool()?;
            self.continuing = r.bool()?;
            self.connected = [r.bool()?, r.bool()?];
            self.per_rest = r.bytes()?;
        } else {
            self.intback_ireg1 = self.ireg[1];
            self.per_first = true;
            self.continuing = false;
        }
        self.actions.clear();
        Ok(())
    }

    pub fn debug_line(&self) -> String {
        let (y, mo, d, _, h, mi, s) = civil(self.clock);
        format!(
            "SMPC: COMREG {:02X} SF {} SR {:02X} area {:X} RTC {y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02} IOSEL {}",
            self.comreg, self.sf as u8, self.sr, self.area, self.iosel
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd(s: &mut Smpc, c: u8) {
        s.write8(0x1F, c);
        s.run(10_000);
    }

    #[test]
    fn calendar_round_trips() {
        let t = to_secs(1999, 12, 31, 23, 59, 58);
        assert_eq!(civil(t), (1999, 12, 31, 5, 23, 59, 58));
        assert_eq!(civil(POWER_ON_CLOCK).0, 1998);
        assert_eq!(civil(to_secs(2000, 2, 29, 0, 0, 0)).1, 2);
    }

    #[test]
    fn intback_reports_status_then_pads() {
        let mut s = Smpc::new();
        s.set_pads([pad::START | pad::A, 0]);
        s.write8(0x01, 0x01);
        s.write8(0x03, 0x08);
        s.write8(0x05, 0xF0);
        cmd(&mut s, 0x10);
        assert!(s.take_irq());
        assert_eq!(s.read8(0x63), 0);
        assert_eq!(s.read8(0x21 + 9 * 2), 4);
        assert_eq!(s.read8(0x61) & 0x20, 0x20);
        s.write8(0x01, 0x80);
        s.run(10_000);
        assert!(s.take_irq());
        assert_eq!(s.read8(0x21), 0xF1);
        assert_eq!(s.read8(0x23), 0x02);
        // START and A pressed = their bits low.
        assert_eq!(s.read8(0x25), !((pad::START | pad::A) >> 8) as u8);
        assert_eq!(s.read8(0x61) & 0x20, 0);
    }

    #[test]
    fn rtc_ticks_with_emulated_time_only() {
        let mut s = Smpc::new();
        let t0 = s.rtc();
        s.run(s.hz as u32 - 1);
        assert_eq!(s.rtc(), t0);
        s.run(1);
        assert_eq!(s.rtc(), t0 + 1);
    }

    #[test]
    fn commands_raise_actions() {
        let mut s = Smpc::new();
        cmd(&mut s, 0x06);
        cmd(&mut s, 0x0E);
        assert_eq!(s.take_actions(), vec![Action::SoundOn, Action::Clock(true)]);
        assert!(s.clock352);
    }

    #[test]
    fn settime_sets_the_clock() {
        let mut s = Smpc::new();
        for (i, v) in [0x20, 0x24, 0x03, 0x15, 0x12, 0x34, 0x56].iter().enumerate() {
            s.write8(1 + i as u32 * 2, *v);
        }
        cmd(&mut s, 0x16);
        assert_eq!(civil(s.rtc()), (2024, 3, 15, civil(s.rtc()).3, 12, 34, 56));
    }

    fn intback(s: &mut Smpc, ireg0: u8, ireg1: u8) {
        s.write8(0x01, ireg0);
        s.write8(0x03, ireg1);
        s.write8(0x05, 0xF0);
        cmd(s, 0x10);
    }

    #[test]
    fn peripheral_sr_carries_the_port_modes_of_ireg1() {
        // Radiant Silvergun / MvSF / X-Men: peripheral only, both ports in
        // 15-byte mode. SR must say 15-byte mode (00) for both ports: 0-byte
        // mode (11) there made their parser skip the pad data, and Start
        // never registered.
        let mut s = Smpc::new();
        s.set_pads([pad::START, 0]);
        intback(&mut s, 0x00, 0x08);
        assert!(s.take_irq());
        assert_eq!(s.read8(0x61), 0xC0, "1, PDL, no data left, both ports 15-byte mode");
        assert_eq!(s.read8(0x21), 0xF1);
        assert_eq!(s.read8(0x25), !(pad::START >> 8) as u8);
        assert_eq!(s.read8(0x29), 0xF0, "port 2: nothing connected");
        // Port modes are reported as given.
        intback(&mut s, 0x00, 0x08 | 0x10);
        assert_eq!(s.read8(0x61) & 0x0F, 0x01);
    }

    #[test]
    fn a_port_in_0_byte_mode_is_left_out() {
        let mut s = Smpc::new();
        s.connected = [true, true];
        s.set_pads([0, pad::A]);
        // Port 1 in 0-byte mode: port 2's data comes first.
        intback(&mut s, 0x00, 0x08 | 0x30);
        assert_eq!(s.read8(0x21), 0xF1);
        assert_eq!(s.read8(0x25), !(pad::A >> 8) as u8);
        assert_eq!(s.read8(0x29), 0xFF);
        assert_eq!(s.read8(0x61), 0xC3);
    }

    #[test]
    fn continue_is_a_change_of_ireg0_bit_7() {
        // The SMPC manual: "CONTINUE is requested by changing the value of
        // this bit". A program whose shadow of IREG0 has bit 7 set
        // continues by writing it clear.
        let mut s = Smpc::new();
        s.set_pads([pad::B, 0]);
        intback(&mut s, 0x81, 0x08);
        assert!(s.take_irq());
        assert_eq!(s.read8(0x61) & 0xE0, 0x60, "status: 0, 1, peripheral data remain");
        s.write8(0x01, 0x01);
        s.run(10_000);
        assert!(s.take_irq());
        assert_eq!(s.read8(0x61) & 0xE0, 0xC0);
        assert_eq!(s.read8(0x25), !(pad::B >> 8) as u8);
        // Writing the same bit again is no request.
        intback(&mut s, 0x01, 0x08);
        assert!(s.take_irq());
        s.write8(0x01, 0x01);
        s.run(10_000);
        assert!(!s.take_irq());
        // A break ends the command.
        s.write8(0x01, 0x40);
        assert_eq!(s.read8(0x61) & 0x20, 0);
        s.write8(0x01, 0x80);
        s.run(10_000);
        assert!(!s.take_irq());
    }

    #[test]
    fn direct_mode_follows_th_and_tr() {
        let mut s = Smpc::new();
        s.set_pads([pad::RIGHT | pad::START | pad::Z | pad::L, 0]);
        s.write8(0x7D, 1); // IOSEL1: direct mode
        s.write8(0x79, 0x60); // DDR1: TH and TR out
        let rd = |s: &mut Smpc, th: u8, tr: u8| {
            s.write8(0x75, th << 6 | tr << 5);
            s.read8(0x75) & 0x1F
        };
        // TL = 1 always; a pressed button reads 0.
        assert_eq!(rd(&mut s, 1, 1), 0x10 | 0b0100, "L 1 0 0");
        assert_eq!(rd(&mut s, 0, 1), 0x10 | 0b0111, "Right Left Down Up");
        assert_eq!(rd(&mut s, 1, 0), 0x10 | 0b0111, "Start A C B");
        assert_eq!(rd(&mut s, 0, 0), 0x10 | 0b1110, "R X Y Z");
        // Output pins read back what was written.
        assert_eq!(s.read8(0x75) & 0x60, 0);
    }
}
