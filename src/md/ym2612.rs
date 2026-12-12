//! YM2612 (OPN2): six 4-operator FM channels, channel 6 as an 8-bit DAC,
//! LFO (tremolo / vibrato), timers A and B with CSM key-on, channel 3's
//! per-operator frequencies, SSG-EG, and the discrete chip's 9-bit
//! output with its crossover step ("ladder effect").
//!
//! Written from the YM2608 / YM2612 register documentation and published
//! hardware measurements: operator output = 2^-(log-sine + attenuation),
//! 10-bit attenuation envelope ticking every third sample with the
//! documented rate / increment pattern, the detune table, 20-bit phase
//! counters. One output sample every 144 clocks of the 68000 clock
//! (1008 master clocks): 53.27 kHz NTSC.
//!
//! Operator registers are laid out S1, S3, S2, S4 (offsets +0, +4, +8,
//! +12); operators are evaluated in that order each sample, so a
//! modulator evaluated later in the sample reaches its carrier one
//! sample late.

use aruan_snap::{Reader, Writer};

/// Master clocks per output sample.
pub const SAMPLE_MCLK: u64 = 7 * 144;

/// Register offset (bits 3-2) to operator number (0 = OP1 .. 3 = OP4).
const SLOT: [usize; 4] = [0, 2, 1, 3];

/// Detune in phase-increment units by key code, for DT1 = 1, 2, 3.
const DETUNE: [[u8; 32]; 3] = [
    [
        0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 6, 6, 7, 8, 8,
        8, 8,
    ],
    [
        1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 6, 6, 7, 8, 8, 9, 10, 11, 12, 13, 14,
        16, 16, 16, 16,
    ],
    [
        2, 2, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 6, 6, 7, 8, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19,
        20, 22, 22, 22, 22,
    ],
];

/// LFO step period in samples per rate setting.
const LFO_PERIOD: [u8; 8] = [108, 77, 71, 67, 62, 44, 8, 5];

/// Vibrato depth per PMS setting, in fnum fractions (x 2^-15) per
/// eighth of the LFO's quarter wave (0, 3.4, 6.7, 10, 14, 20, 40, 80
/// cents at the peak).
const PM_DEPTH: [i32; 8] = [0, 9, 18, 27, 38, 54, 108, 216];

/// Tremolo depth shift per AMS setting (0, 1.4, 5.9, 11.8 dB peaks).
const AM_SHIFT: [u8; 4] = [8, 3, 1, 0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Eg {
    Attack,
    Decay,
    Sustain,
    Release,
}

#[derive(Clone, Copy)]
struct Op {
    dt: u8,
    mul: u8,
    tl: u8,
    ks: u8,
    ar: u8,
    am: bool,
    d1r: u8,
    d2r: u8,
    sl: u8,
    rr: u8,
    ssg: u8,
    phase: u32,
    env: u16,
    state: Eg,
    key: bool,
    inv: bool,
    /// SSG-EG hold reached (no more repeats until the next key-on).
    held: bool,
    out: i32,
}

impl Op {
    fn new() -> Op {
        Op {
            dt: 0,
            mul: 0,
            tl: 0,
            ks: 0,
            ar: 0,
            am: false,
            d1r: 0,
            d2r: 0,
            sl: 0,
            rr: 0,
            ssg: 0,
            phase: 0,
            env: 0x3FF,
            state: Eg::Release,
            key: false,
            inv: false,
            held: false,
            out: 0,
        }
    }

    fn key_on(&mut self, kc: u8) {
        if self.key {
            return;
        }
        self.key = true;
        self.phase = 0;
        self.held = false;
        self.inv = self.ssg & 0x08 != 0 && self.ssg & 0x04 != 0;
        self.state = Eg::Attack;
        if rate(self.ar, kc, self.ks) >= 62 {
            self.env = 0;
            self.state = Eg::Decay;
        }
    }

    fn key_off(&mut self) {
        if !self.key {
            return;
        }
        self.key = false;
        if self.inv {
            // The inverted level becomes the real one for the release.
            self.env = 0x200u16.wrapping_sub(self.env) & 0x3FF;
            self.inv = false;
        }
        self.state = Eg::Release;
    }

    /// Attenuation the envelope outputs (before TL and tremolo).
    #[inline]
    fn level(&self) -> u32 {
        (if self.inv {
            0x200u16.wrapping_sub(self.env) & 0x3FF
        } else {
            self.env
        }) as u32
    }

    fn sustain_level(&self) -> u16 {
        if self.sl == 15 {
            0x3E0
        } else {
            (self.sl as u16) << 5
        }
    }

    /// One envelope clock with global counter `cnt`.
    fn eg_tick(&mut self, cnt: u32, kc: u8) {
        let ssg_on = self.ssg & 0x08 != 0;
        if ssg_on
            && self.env >= 0x200
            && self.key
            && matches!(self.state, Eg::Decay | Eg::Sustain)
            && !self.held
        {
            let (alt, hold) = (self.ssg & 2 != 0, self.ssg & 1 != 0);
            if hold {
                // Final level: loud when the last stretch is inverted.
                let loud = (self.ssg & 4 != 0) ^ alt;
                self.held = true;
                if loud {
                    self.inv = true;
                    self.env = 0x200;
                } else {
                    self.inv = false;
                    self.env = 0x3FF;
                }
            } else {
                if alt {
                    self.inv = !self.inv;
                } else {
                    self.phase = 0;
                }
                self.env = 0;
                self.state = Eg::Attack;
                if rate(self.ar, kc, self.ks) >= 62 {
                    self.state = Eg::Decay;
                }
            }
        }
        if self.held {
            return;
        }
        let r = match self.state {
            Eg::Attack => self.ar,
            Eg::Decay => self.d1r,
            Eg::Sustain => self.d2r,
            Eg::Release => self.rr << 1 | 1,
        };
        let rt = rate(r, kc, self.ks);
        let shift = 11u32.saturating_sub(rt as u32 >> 2);
        if cnt & ((1 << shift) - 1) != 0 {
            return;
        }
        let inc = eg_inc(rt, (cnt >> shift) & 7) as i32;
        match self.state {
            Eg::Attack => {
                if rt >= 62 {
                    self.env = 0;
                } else if inc > 0 {
                    let e = self.env as i32;
                    self.env = (e + ((!e * inc) >> 4)).max(0) as u16;
                }
                if self.env == 0 {
                    self.state = Eg::Decay;
                }
            }
            _ => {
                let mut inc = inc as u16;
                if ssg_on && self.state != Eg::Release {
                    if self.env < 0x200 {
                        inc *= 4;
                    } else {
                        inc = 0;
                    }
                } else if ssg_on && self.env < 0x200 {
                    inc *= 4;
                }
                self.env = (self.env + inc).min(0x3FF);
                if self.state == Eg::Decay && self.env >= self.sustain_level() {
                    self.state = Eg::Sustain;
                }
            }
        }
    }
}

/// Effective rate 0..63 from a 5-bit rate, the key code and key scaling.
#[inline]
fn rate(r: u8, kc: u8, ks: u8) -> u8 {
    if r == 0 {
        return 0;
    }
    (2 * r as u32 + (kc >> (3 - ks)) as u32).min(63) as u8
}

/// Envelope increment for rate `r` at step `i` (0..7) of its pattern.
#[inline]
fn eg_inc(r: u8, i: u32) -> u8 {
    const LOW: [[u8; 8]; 4] = [
        [0, 1, 0, 1, 0, 1, 0, 1],
        [0, 1, 0, 1, 1, 1, 0, 1],
        [0, 1, 1, 1, 0, 1, 1, 1],
        [0, 1, 1, 1, 1, 1, 1, 1],
    ];
    const HIGH: [[u8; 8]; 4] = [
        [1, 1, 1, 1, 1, 1, 1, 1],
        [1, 1, 1, 2, 1, 1, 1, 2],
        [1, 2, 1, 2, 1, 2, 1, 2],
        [1, 2, 2, 2, 1, 2, 2, 2],
    ];
    let i = i as usize;
    match r {
        0 | 1 => 0,
        2..=47 => LOW[(r & 3) as usize][i],
        48..=59 => HIGH[(r & 3) as usize][i] << ((r - 48) >> 2),
        _ => 8,
    }
}

#[derive(Clone, Copy)]
struct Channel {
    op: [Op; 4],
    fnum: u16,
    block: u8,
    alg: u8,
    fb: u8,
    left: bool,
    right: bool,
    ams: u8,
    pms: u8,
    /// OP1's last two outputs (feedback).
    fb_hist: [i32; 2],
    /// Output of the channel's last sample (14-bit signed).
    out: i32,
}

impl Channel {
    fn new() -> Channel {
        Channel {
            op: [Op::new(); 4],
            fnum: 0,
            block: 0,
            alg: 0,
            fb: 0,
            left: true,
            right: true,
            ams: 0,
            pms: 0,
            fb_hist: [0; 2],
            out: 0,
        }
    }
}

/// Key code: block and the top fnum bits.
#[inline]
fn key_code(fnum: u16, block: u8) -> u8 {
    let n4 = (fnum >> 10) & 1;
    let n3 = if n4 != 0 {
        ((fnum >> 7) & 7 != 0) as u16
    } else {
        ((fnum >> 7) & 7 == 7) as u16
    };
    (block << 2) | (n4 << 1 | n3) as u8
}

pub struct Ym2612 {
    tables: &'static Tables,
    ch: [Channel; 6],
    addr: [u8; 2],
    latch: u8,
    ch3_latch: u8,
    ch3_fnum: [u16; 3],
    ch3_block: [u8; 3],
    mode: u8,
    dac_on: bool,
    dac: u8,
    lfo_on: bool,
    lfo_rate: u8,
    lfo_div: u8,
    lfo_step: u8,
    timer_a: u16,
    timer_a_cnt: u16,
    timer_b: u8,
    timer_b_cnt: u16,
    timer_b_sub: u8,
    status: u8,
    eg_div: u8,
    eg_cnt: u32,
    csm_keyed: bool,
    /// Model the discrete chip's crossover step (Model 1 consoles).
    pub ladder: bool,
    /// Registers as written (debug).
    pub regs: [[u8; 256]; 2],
}

struct Tables {
    /// -log2(sin) quarter wave, x256.
    logsin: [u16; 256],
    /// 2^-x mantissa, 11 bits.
    exp: [u16; 256],
}

fn tables() -> &'static Tables {
    static T: std::sync::OnceLock<Tables> = std::sync::OnceLock::new();
    T.get_or_init(|| {
        let mut logsin = [0u16; 256];
        let mut exp = [0u16; 256];
        for i in 0..256 {
            let s = (((2 * i + 1) as f64) / 512.0 * std::f64::consts::FRAC_PI_2).sin();
            logsin[i] = (-s.log2() * 256.0).round() as u16;
            exp[i] = (2f64.powf(-(i as f64) / 256.0) * 2047.0).round() as u16;
        }
        Tables { logsin, exp }
    })
}

impl Ym2612 {
    pub fn new() -> Ym2612 {
        let mut y = Ym2612 {
            tables: tables(),
            ch: [Channel::new(); 6],
            addr: [0; 2],
            latch: 0,
            ch3_latch: 0,
            ch3_fnum: [0; 3],
            ch3_block: [0; 3],
            mode: 0,
            dac_on: false,
            dac: 0x80,
            lfo_on: false,
            lfo_rate: 0,
            lfo_div: 0,
            lfo_step: 0,
            timer_a: 0,
            timer_a_cnt: 0,
            timer_b: 0,
            timer_b_cnt: 0,
            timer_b_sub: 0,
            status: 0,
            eg_div: 0,
            eg_cnt: 1,
            csm_keyed: false,
            ladder: true,
            regs: [[0; 256]; 2],
        };
        y.reset();
        y
    }

    /// The chip's reset line.
    pub fn reset(&mut self) {
        let ladder = self.ladder;
        let t = self.tables;
        *self = Ym2612 {
            tables: t,
            ch: [Channel::new(); 6],
            addr: [0; 2],
            latch: 0,
            ch3_latch: 0,
            ch3_fnum: [0; 3],
            ch3_block: [0; 3],
            mode: 0,
            dac_on: false,
            dac: 0x80,
            lfo_on: false,
            lfo_rate: 0,
            lfo_div: 0,
            lfo_step: 0,
            timer_a: 0,
            timer_a_cnt: 0,
            timer_b: 0,
            timer_b_cnt: 0,
            timer_b_sub: 0,
            status: 0,
            eg_div: 0,
            eg_cnt: 1,
            csm_keyed: false,
            ladder,
            regs: [[0; 256]; 2],
        };
    }

    /// Status byte: bit 0 timer A overflow, bit 1 timer B overflow (busy
    /// in bit 7 is added by the caller, who knows the time).
    pub fn status(&self) -> u8 {
        self.status
    }

    /// Port write: `port` 0/2 = address (part I / II), 1/3 = data.
    pub fn write(&mut self, port: u8, v: u8) {
        let part = (port >> 1) as usize & 1;
        if port & 1 == 0 {
            self.addr[part] = v;
            return;
        }
        let a = self.addr[part];
        self.regs[part][a as usize] = v;
        if part == 0 && (0x21..0x30).contains(&a) {
            self.write_global(a, v);
        } else if a >= 0x30 {
            self.write_channel(part, a, v);
        }
    }

    fn write_global(&mut self, a: u8, v: u8) {
        match a {
            0x22 => {
                self.lfo_on = v & 8 != 0;
                self.lfo_rate = v & 7;
                if !self.lfo_on {
                    self.lfo_step = 0;
                    self.lfo_div = 0;
                }
            }
            0x24 => self.timer_a = (self.timer_a & 3) | (v as u16) << 2,
            0x25 => self.timer_a = (self.timer_a & 0x3FC) | (v as u16 & 3),
            0x26 => self.timer_b = v,
            0x27 => {
                let old = self.mode;
                if old & 1 == 0 && v & 1 != 0 {
                    self.timer_a_cnt = self.timer_a;
                }
                if old & 2 == 0 && v & 2 != 0 {
                    self.timer_b_cnt = self.timer_b as u16;
                    self.timer_b_sub = 0;
                }
                if v & 0x10 != 0 {
                    self.status &= !1;
                }
                if v & 0x20 != 0 {
                    self.status &= !2;
                }
                self.mode = v & 0xCF;
            }
            0x28 => {
                let c = match v & 7 {
                    0..=2 => (v & 3) as usize,
                    4..=6 => (v & 3) as usize + 3,
                    _ => return,
                };
                for i in 0..4 {
                    let on = v & (0x10 << i) != 0;
                    let kc = self.op_keycode(c, i);
                    let op = &mut self.ch[c].op[i];
                    if on { op.key_on(kc) } else { op.key_off() }
                }
            }
            0x2A => self.dac = v,
            0x2B => self.dac_on = v & 0x80 != 0,
            _ => {}
        }
    }

    fn write_channel(&mut self, part: usize, a: u8, v: u8) {
        let c3 = (a & 3) as usize;
        if c3 == 3 {
            return;
        }
        let ci = c3 + 3 * part;
        if a < 0xA0 {
            let op = &mut self.ch[ci].op[SLOT[((a >> 2) & 3) as usize]];
            match a & 0xF0 {
                0x30 => {
                    op.dt = (v >> 4) & 7;
                    op.mul = v & 15;
                }
                0x40 => op.tl = v & 0x7F,
                0x50 => {
                    op.ks = v >> 6;
                    op.ar = v & 0x1F;
                }
                0x60 => {
                    op.am = v & 0x80 != 0;
                    op.d1r = v & 0x1F;
                }
                0x70 => op.d2r = v & 0x1F,
                0x80 => {
                    op.sl = v >> 4;
                    op.rr = v & 15;
                }
                _ => op.ssg = v & 15,
            }
            return;
        }
        match a & 0xFC {
            0xA0 => {
                let ch = &mut self.ch[ci];
                ch.fnum = ((self.latch as u16 & 7) << 8) | v as u16;
                ch.block = (self.latch >> 3) & 7;
            }
            0xA4 => self.latch = v,
            0xA8 if part == 0 => {
                self.ch3_fnum[c3] = ((self.ch3_latch as u16 & 7) << 8) | v as u16;
                self.ch3_block[c3] = (self.ch3_latch >> 3) & 7;
            }
            0xAC if part == 0 => self.ch3_latch = v,
            0xB0 => {
                let ch = &mut self.ch[ci];
                ch.fb = (v >> 3) & 7;
                ch.alg = v & 7;
            }
            0xB4 => {
                let ch = &mut self.ch[ci];
                ch.left = v & 0x80 != 0;
                ch.right = v & 0x40 != 0;
                ch.ams = (v >> 4) & 3;
                ch.pms = v & 7;
            }
            _ => {}
        }
    }

    /// Frequency of operator `i` of channel `c` (channel 3's special
    /// mode gives OP1-OP3 their own).
    #[inline]
    fn op_freq(&self, c: usize, i: usize) -> (u16, u8) {
        if c == 2 && self.mode & 0xC0 != 0 && i < 3 {
            // OP1 <- $A9, OP2 <- $AA, OP3 <- $A8.
            let k = [1, 2, 0][i];
            (self.ch3_fnum[k], self.ch3_block[k])
        } else {
            (self.ch[c].fnum, self.ch[c].block)
        }
    }

    #[inline]
    fn op_keycode(&self, c: usize, i: usize) -> u8 {
        let (f, b) = self.op_freq(c, i);
        key_code(f, b)
    }

    /// Operator output for phase `p` (10 bits, modulation added) and
    /// attenuation `att` (10 bits): 14-bit signed.
    #[inline]
    fn op_out(&self, p: u32, att: u32) -> i32 {
        let q = p & 0xFF;
        let idx = if p & 0x100 != 0 { 255 - q } else { q };
        let l = self.tables.logsin[idx as usize] as u32 + (att << 2);
        let int = l >> 8;
        let v = if int >= 13 {
            0
        } else {
            ((self.tables.exp[(l & 0xFF) as usize] as i32) << 2) >> int
        };
        if p & 0x200 != 0 { -v } else { v }
    }

    /// One output sample: (left, right) channel sums in 9-bit DAC units.
    pub fn clock(&mut self) -> (i32, i32) {
        // Timers.
        if self.mode & 1 != 0 {
            self.timer_a_cnt += 1;
            if self.timer_a_cnt >= 1024 {
                self.timer_a_cnt = self.timer_a;
                if self.mode & 4 != 0 {
                    self.status |= 1;
                }
                if self.mode & 0xC0 == 0x80 {
                    // CSM: timer A keys channel 3 on for a sample.
                    for i in 0..4 {
                        let kc = self.op_keycode(2, i);
                        self.ch[2].op[i].key_on(kc);
                    }
                    self.csm_keyed = true;
                }
            }
        }
        if self.mode & 2 != 0 {
            self.timer_b_sub += 1;
            if self.timer_b_sub >= 16 {
                self.timer_b_sub = 0;
                self.timer_b_cnt += 1;
                if self.timer_b_cnt >= 256 {
                    self.timer_b_cnt = self.timer_b as u16;
                    if self.mode & 8 != 0 {
                        self.status |= 2;
                    }
                }
            }
        }

        // LFO.
        if self.lfo_on {
            self.lfo_div += 1;
            if self.lfo_div >= LFO_PERIOD[self.lfo_rate as usize] {
                self.lfo_div = 0;
                self.lfo_step = (self.lfo_step + 1) & 127;
            }
        }
        let am_raw = (if self.lfo_step & 0x40 != 0 {
            0x3F - (self.lfo_step & 0x3F)
        } else {
            self.lfo_step & 0x3F
        }) as u32
            * 2;
        let pm_pos = self.lfo_step >> 2;
        let pm_mag = {
            let q = (pm_pos & 7) as i32;
            let m = if pm_pos & 8 != 0 { 7 - q } else { q };
            if pm_pos & 16 != 0 { -m } else { m }
        };

        // Envelopes every third sample.
        self.eg_div += 1;
        let eg_now = self.eg_div == 3;
        if eg_now {
            self.eg_div = 0;
            self.eg_cnt = (self.eg_cnt + 1) & 0xFFF;
            if self.eg_cnt == 0 {
                self.eg_cnt = 1;
            }
        }

        let (mut l, mut r) = (0i32, 0i32);
        for c in 0..6 {
            // Phase increments and envelope clocks.
            for i in 0..4 {
                let (fnum, block) = self.op_freq(c, i);
                let kc = key_code(fnum, block);
                let ch = &self.ch[c];
                let mut f = fnum as i32;
                if ch.pms != 0 && self.lfo_on {
                    f += (fnum as i32 * PM_DEPTH[ch.pms as usize] * pm_mag) >> 15;
                }
                let op = &self.ch[c].op[i];
                let mut inc = ((f.max(0) as u32) << block) >> 1;
                let dt = op.dt & 3;
                if dt != 0 {
                    let d = DETUNE[dt as usize - 1][kc as usize] as u32;
                    inc = if op.dt & 4 != 0 {
                        inc.wrapping_sub(d)
                    } else {
                        inc + d
                    };
                }
                inc &= 0x1FFFF;
                inc = if op.mul == 0 {
                    inc >> 1
                } else {
                    inc * op.mul as u32
                };
                let op = &mut self.ch[c].op[i];
                if eg_now {
                    op.eg_tick(self.eg_cnt, kc);
                }
                op.phase = (op.phase + inc) & 0xFFFFF;
            }

            let ch = self.ch[c];
            let am = if ch.ams != 0 {
                am_raw >> AM_SHIFT[ch.ams as usize]
            } else {
                0
            };
            let att = |op: &Op| -> u32 {
                (op.level() + ((op.tl as u32) << 3) + if op.am { am } else { 0 }).min(0x3FF)
            };
            let ph =
                |op: &Op, m: i32| -> u32 { ((op.phase >> 10) as i32 + (m >> 1)) as u32 & 0x3FF };

            // OP1 with feedback.
            let fbm = if ch.fb != 0 {
                (ch.fb_hist[0] + ch.fb_hist[1]) >> (10 - ch.fb)
            } else {
                0
            };
            let o1 = self.op_out(
                ((ch.op[0].phase >> 10) as i32 + fbm) as u32 & 0x3FF,
                att(&ch.op[0]),
            );
            let o2_prev = ch.op[1].out;
            // OP3 (evaluated before OP2).
            let m3 = match ch.alg {
                0 | 2 => o2_prev,
                1 => o1 + o2_prev,
                5 => o1,
                _ => 0,
            };
            let o3 = self.op_out(ph(&ch.op[2], m3), att(&ch.op[2]));
            let m2 = match ch.alg {
                0 | 3 | 4 | 5 | 6 => o1,
                _ => 0,
            };
            let o2 = self.op_out(ph(&ch.op[1], m2), att(&ch.op[1]));
            let m4 = match ch.alg {
                0 | 1 | 2 => o3 + if ch.alg == 2 { o1 } else { 0 },
                3 => o2 + o3,
                4 => o3,
                5 => o1,
                _ => 0,
            };
            let o4 = self.op_out(ph(&ch.op[3], m4), att(&ch.op[3]));
            let sum = match ch.alg {
                0..=3 => o4,
                4 => o2 + o4,
                5 | 6 => o2 + o3 + o4,
                _ => o1 + o2 + o3 + o4,
            };
            let chm = &mut self.ch[c];
            chm.fb_hist = [o1, chm.fb_hist[0]];
            chm.op[0].out = o1;
            chm.op[1].out = o2;
            chm.op[2].out = o3;
            chm.op[3].out = o4;
            let mut out = sum.clamp(-8192, 8191);
            if c == 5 && self.dac_on {
                out = (self.dac as i32 - 128) << 6;
            }
            chm.out = out;
            // 9-bit DAC.
            let mut v = out >> 5;
            if self.ladder {
                // The discrete chip's DAC steps across zero: positive
                // values sit a few units higher, negative ones lower.
                v = if v >= 0 { v + 4 } else { v - 4 };
            }
            if chm.left {
                l += v;
            }
            if chm.right {
                r += v;
            }
        }
        if self.csm_keyed {
            self.csm_keyed = false;
            for op in &mut self.ch[2].op {
                op.key_off();
            }
        }
        (l, r)
    }

    pub fn debug_report(&self) -> String {
        let mut s = format!(
            "YM2612 mode {:02X} lfo {} rate {} timers A {:03X} B {:02X} status {:02X} dac {} {:02X}\n",
            self.mode,
            self.lfo_on,
            self.lfo_rate,
            self.timer_a,
            self.timer_b,
            self.status,
            self.dac_on,
            self.dac
        );
        for (i, c) in self.ch.iter().enumerate() {
            s += &format!(
                "  ch{} fnum {:03X} blk {} alg {} fb {} {}{} | env {:03X} {:03X} {:03X} {:03X} | tl {:02X} {:02X} {:02X} {:02X}\n",
                i + 1,
                c.fnum,
                c.block,
                c.alg,
                c.fb,
                if c.left { 'L' } else { '-' },
                if c.right { 'R' } else { '-' },
                c.op[0].env,
                c.op[1].env,
                c.op[2].env,
                c.op[3].env,
                c.op[0].tl,
                c.op[1].tl,
                c.op[2].tl,
                c.op[3].tl
            );
        }
        s
    }

    pub fn save(&self, w: &mut Writer) {
        for c in &self.ch {
            for op in &c.op {
                for b in [
                    op.dt,
                    op.mul,
                    op.tl,
                    op.ks,
                    op.ar,
                    op.am as u8,
                    op.d1r,
                    op.d2r,
                    op.sl,
                    op.rr,
                    op.ssg,
                ] {
                    w.u8(b);
                }
                w.u32(op.phase);
                w.u16(op.env);
                w.u8(op.state as u8);
                w.bool(op.key);
                w.bool(op.inv);
                w.bool(op.held);
                w.i32(op.out);
            }
            w.u16(c.fnum);
            for b in [
                c.block,
                c.alg,
                c.fb,
                c.left as u8,
                c.right as u8,
                c.ams,
                c.pms,
            ] {
                w.u8(b);
            }
            w.i32(c.fb_hist[0]);
            w.i32(c.fb_hist[1]);
            w.i32(c.out);
        }
        w.bytes(&self.addr);
        w.u8(self.latch);
        w.u8(self.ch3_latch);
        w.u16s(&self.ch3_fnum);
        w.bytes(&self.ch3_block);
        for b in [
            self.mode,
            self.dac_on as u8,
            self.dac,
            self.lfo_on as u8,
            self.lfo_rate,
            self.lfo_div,
            self.lfo_step,
        ] {
            w.u8(b);
        }
        w.u16(self.timer_a);
        w.u16(self.timer_a_cnt);
        w.u8(self.timer_b);
        w.u16(self.timer_b_cnt);
        w.u8(self.timer_b_sub);
        w.u8(self.status);
        w.u8(self.eg_div);
        w.u32(self.eg_cnt);
        w.bool(self.csm_keyed);
        for p in &self.regs {
            w.bytes(p);
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        for c in &mut self.ch {
            for op in &mut c.op {
                op.dt = r.u8()?;
                op.mul = r.u8()?;
                op.tl = r.u8()?;
                op.ks = r.u8()?;
                op.ar = r.u8()?;
                op.am = r.u8()? != 0;
                op.d1r = r.u8()?;
                op.d2r = r.u8()?;
                op.sl = r.u8()?;
                op.rr = r.u8()?;
                op.ssg = r.u8()?;
                op.phase = r.u32()?;
                op.env = r.u16()?;
                op.state = match r.u8()? {
                    0 => Eg::Attack,
                    1 => Eg::Decay,
                    2 => Eg::Sustain,
                    _ => Eg::Release,
                };
                op.key = r.bool()?;
                op.inv = r.bool()?;
                op.held = r.bool()?;
                op.out = r.i32()?;
            }
            c.fnum = r.u16()?;
            c.block = r.u8()?;
            c.alg = r.u8()?;
            c.fb = r.u8()?;
            c.left = r.u8()? != 0;
            c.right = r.u8()? != 0;
            c.ams = r.u8()?;
            c.pms = r.u8()?;
            c.fb_hist = [r.i32()?, r.i32()?];
            c.out = r.i32()?;
        }
        r.bytes_into(&mut self.addr)?;
        self.latch = r.u8()?;
        self.ch3_latch = r.u8()?;
        r.u16s_into(&mut self.ch3_fnum)?;
        r.bytes_into(&mut self.ch3_block)?;
        self.mode = r.u8()?;
        self.dac_on = r.u8()? != 0;
        self.dac = r.u8()?;
        self.lfo_on = r.u8()? != 0;
        self.lfo_rate = r.u8()?;
        self.lfo_div = r.u8()?;
        self.lfo_step = r.u8()?;
        self.timer_a = r.u16()?;
        self.timer_a_cnt = r.u16()?;
        self.timer_b = r.u8()?;
        self.timer_b_cnt = r.u16()?;
        self.timer_b_sub = r.u8()?;
        self.status = r.u8()?;
        self.eg_div = r.u8()?;
        self.eg_cnt = r.u32()?;
        self.csm_keyed = r.bool()?;
        for p in &mut self.regs {
            r.bytes_into(p)?;
        }
        Ok(())
    }
}

impl Default for Ym2612 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(y: &mut Ym2612, part: u8, a: u8, v: u8) {
        y.write(part * 2, a);
        y.write(part * 2 + 1, v);
    }

    /// A single sine carrier (algorithm 7, OP1..3 muted) on channel 1.
    fn sine(y: &mut Ym2612, fnum: u16, block: u8) {
        w(y, 0, 0xB0, 0x07);
        w(y, 0, 0xB4, 0xC0);
        for op in 0..4u8 {
            let off = op * 4;
            w(y, 0, 0x30 + off, 0x01); // MUL 1
            w(y, 0, 0x40 + off, if off == 12 { 0 } else { 0x7F });
            w(y, 0, 0x50 + off, 0x1F); // fastest attack
            w(y, 0, 0x60 + off, 0);
            w(y, 0, 0x70 + off, 0);
            w(y, 0, 0x80 + off, 0x0F);
        }
        w(y, 0, 0xA4, (block << 3) | (fnum >> 8) as u8);
        w(y, 0, 0xA0, fnum as u8);
        w(y, 0, 0x28, 0xF0);
    }

    #[test]
    fn carrier_pitch_matches_fnum() {
        // f = fnum * 2^(block-1) * fs / 2^20 (fs = sample rate): fnum
        // 0x400 block 4 -> 8 * 1024 / 2^20 cycles per sample.
        let mut y = Ym2612::new();
        y.ladder = false;
        sine(&mut y, 0x400, 4);
        let s: Vec<i32> = (0..8192).map(|_| y.clock().0).collect();
        let crossings = s.windows(2).filter(|p| p[0] < 0 && p[1] >= 0).count();
        let expect = 8192.0 * 8.0 * 1024.0 / 1048576.0;
        assert!(
            (crossings as f64 - expect).abs() <= 1.5,
            "{crossings} vs {expect}"
        );
        let peak = s.iter().map(|v| v.abs()).max().unwrap();
        assert!((240..=256).contains(&peak), "full-scale sine peak {peak}");
    }

    #[test]
    fn total_level_attenuates_6db_per_16_steps() {
        let mut y = Ym2612::new();
        y.ladder = false;
        sine(&mut y, 0x400, 4);
        w(&mut y, 0, 0x4C, 16); // OP4 TL 16 = 12 dB
        let peak = (0..4096).map(|_| y.clock().0.abs()).max().unwrap();
        assert!((60..=68).contains(&peak), "peak {peak}");
    }

    #[test]
    fn timer_a_sets_its_flag() {
        let mut y = Ym2612::new();
        w(&mut y, 0, 0x24, 0xFF);
        w(&mut y, 0, 0x25, 0x01); // period 1024 - 1021 = 3 samples
        w(&mut y, 0, 0x27, 0x05);
        y.clock();
        y.clock();
        assert_eq!(y.status() & 1, 0);
        y.clock();
        assert_eq!(y.status() & 1, 1);
        w(&mut y, 0, 0x27, 0x15);
        assert_eq!(y.status() & 1, 0);
    }

    #[test]
    fn dac_replaces_channel_6() {
        let mut y = Ym2612::new();
        y.ladder = false;
        w(&mut y, 1, 0xB6, 0xC0);
        w(&mut y, 0, 0x2B, 0x80);
        w(&mut y, 0, 0x2A, 0xFF);
        assert_eq!(y.clock(), (254, 254));
        w(&mut y, 0, 0x2A, 0x00);
        assert_eq!(y.clock(), (-256, -256));
    }

    #[test]
    fn ladder_step_around_zero() {
        let mut y = Ym2612::new();
        w(&mut y, 1, 0xB6, 0x80);
        w(&mut y, 0, 0x2B, 0x80);
        w(&mut y, 0, 0x2A, 0x80);
        // Five silent channels at +4 each plus the DAC's zero at +4.
        assert_eq!(y.clock().0, 24);
    }

    #[test]
    fn release_reaches_silence() {
        let mut y = Ym2612::new();
        sine(&mut y, 0x400, 4);
        for _ in 0..100 {
            y.clock();
        }
        w(&mut y, 0, 0x28, 0x00);
        for _ in 0..53_000 {
            y.clock();
        }
        assert_eq!(y.ch[0].op[3].env, 0x3FF);
    }
}
