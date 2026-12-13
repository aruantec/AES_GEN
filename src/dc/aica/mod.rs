//! AICA: the sound block — 2 MiB of wave memory, the ARM7 sound CPU,
//! 64 channels (16 / 8-bit PCM, 4-bit ADPCM, forward loops, the
//! four-segment envelope, LFOs, panning), the effect DSP (`dsp`), the
//! three timers, both interrupt controllers (ARM side, main-CPU side)
//! and the real-time clock. Output: 44.1 kHz stereo.
//!
//! Written from Sega's AICA sound-block user's manual (register map,
//! envelope rate tables, ADPCM decoding rules, LFO tables).

pub mod dsp;

use aruan_snap::{Reader, Result, Writer};
use aruangen_arm7::Arm7;

pub const WAVE_SIZE: usize = 2 << 20;
/// Output sample rate.
pub const AUDIO_HZ: u32 = 44_100;
/// SH-4 clocks per output sample (200 MHz / 44.1 kHz).
pub const SH4_PER_SAMPLE: u64 = 4535;
/// ARM7 clocks per sample: the core runs at 22.58 MHz but waits on
/// sound memory, which leaves it about an eighth of that.
pub const ARM_PER_SAMPLE: u64 = 64;

fn trace_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| std::env::var_os("AICATRACE").is_some())
}

/// Attack times (ms, full scale) by effective rate (0-63).
const ATTACK_MS: [f32; 64] = [
    0.0, 0.0, 8100.0, 6900.0, 6000.0, 4800.0, 4000.0, 3400.0, 3000.0, 2400.0, 2000.0, 1700.0,
    1500.0, 1200.0, 1000.0, 860.0, 760.0, 600.0, 500.0, 430.0, 380.0, 300.0, 250.0, 220.0, 190.0,
    150.0, 130.0, 110.0, 95.0, 76.0, 63.0, 55.0, 47.0, 38.0, 31.0, 27.0, 24.0, 19.0, 15.0, 13.0,
    12.0, 9.4, 7.9, 6.8, 6.0, 4.7, 3.8, 3.4, 3.0, 2.4, 2.0, 1.8, 1.6, 1.3, 1.1, 0.93, 0.85, 0.65,
    0.53, 0.44, 0.40, 0.35, 0.0, 0.0,
];
/// Decay / release times (ms, 0 dB to -96 dB).
const DECAY_MS: [f32; 64] = [
    0.0, 0.0, 118200.0, 101300.0, 88600.0, 70900.0, 59100.0, 50700.0, 44300.0, 35500.0, 29600.0,
    25300.0, 22200.0, 17700.0, 14800.0, 12700.0, 11100.0, 8900.0, 7400.0, 6300.0, 5500.0, 4400.0,
    3700.0, 3200.0, 2800.0, 2200.0, 1800.0, 1600.0, 1400.0, 1100.0, 920.0, 790.0, 690.0, 550.0,
    460.0, 390.0, 340.0, 270.0, 230.0, 200.0, 170.0, 140.0, 110.0, 98.0, 85.0, 68.0, 57.0, 49.0,
    43.0, 34.0, 28.0, 25.0, 22.0, 18.0, 14.0, 12.0, 11.0, 8.5, 7.1, 6.1, 5.4, 4.3, 3.6, 3.1,
];
/// LFO frequencies (Hz) by LFOF.
const LFO_HZ: [f32; 32] = [
    0.17, 0.19, 0.23, 0.27, 0.34, 0.39, 0.45, 0.55, 0.68, 0.78, 0.92, 1.10, 1.39, 1.60, 1.87, 2.27,
    2.87, 3.31, 3.92, 4.79, 6.15, 7.18, 8.60, 10.80, 14.40, 17.20, 21.50, 28.70, 43.10, 57.40,
    86.10, 172.30,
];
/// ADPCM step-size multipliers (x 256) by the magnitude bits.
const ADPCM_SCALE: [i32; 8] = [230, 230, 230, 230, 307, 409, 512, 614];

/// Attenuation units: 1024 steps over 96 dB.
const ATT_MAX: f32 = 1023.0;

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub enum Eg {
    Attack,
    Decay1,
    Decay2,
    #[default]
    Release,
}

#[derive(Clone, Copy, Default)]
pub struct Channel {
    pub on: bool,
    /// Key state as of the last KYONEX. A one-shot that reached its end
    /// stops sounding (`on` false) but stays keyed: only a key-off and a
    /// new key-on start it again.
    pub key: bool,
    /// Sample position (integer part) from SA, and 14-bit fraction.
    pub pos: u32,
    pub frac: u32,
    pub eg: Eg,
    /// Envelope attenuation, 0 (loud) - 1023 (silent).
    pub att: f32,
    /// ADPCM decoder state; the state at the loop start.
    pub adpcm: (i32, i32),
    pub loop_adpcm: Option<(i32, i32)>,
    pub prev: i32,
    pub cur: i32,
    /// Position of `cur` (the sample last fetched).
    pub fetched: u32,
    pub looped: bool,
    pub lfo: u32,
    pub noise: u32,
}

pub struct Aica {
    pub wave: Vec<u8>,
    /// 0x00700000-0x00707FFF (ARM: 0x00800000-) by byte.
    pub regs: Vec<u8>,
    pub ch: [Channel; 64],
    pub arm: Arm7,
    pub arm_running: bool,
    /// RTC: seconds since 1950-01-01.
    pub rtc: u32,
    rtc_we: bool,
    /// The program set the clock (a write with write-enable): the front
    /// end keeps the new time (`Dreamcast::take_clock_set`). Not saved.
    pub rtc_set: bool,
    pub audio: Vec<i16>,
    /// CD audio waiting to be mixed (digital audio input L / R).
    pub cdda: std::collections::VecDeque<(i16, i16)>,
    /// Timers A-C: prescale counters.
    tdiv: [u32; 3],
    /// Interrupt levels the ARM sees (L) after an acknowledge (M).
    pub samples: u64,
    /// SH-4 clock up to which sound has been produced.
    pub synced: u64,
    pub dsp: dsp::Dsp,
    /// Main-CPU interrupt line (ISTEXT AICA).
    pub mc_irq: bool,
    /// The ARM's FIQ input.
    pub fiq_line: bool,
    lfsr: u32,
    /// Debug (`AICATRACE`): loudest output per channel since the last
    /// report.
    peak: [f32; 64],
}

impl Default for Aica {
    fn default() -> Self {
        Self::new()
    }
}

/// The clock a machine powers on with: 2000-01-01 00:00 (seconds since
/// 1950-01-01, the console's clock epoch). The machine never reads the
/// host's clock: two machines started from the same disc must run the
/// same, whenever they were created (a game copies the clock to RAM; a
/// second boundary crossed between two `load`s made the recompiler /
/// interpreter trace differ by 1 in that word). A front end that wants
/// the real date calls `Dreamcast::set_clock` once per session (e.g.
/// with `rtc_now`); from there it runs on in emulated time only.
pub const POWER_ON_CLOCK: u32 = 1_577_836_800;

/// Seconds from 1950-01-01 to now, UTC (the console's clock epoch): for
/// front ends, to pass to `Dreamcast::set_clock`. The core itself never
/// calls it.
pub fn rtc_now() -> u32 {
    let unix = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    (unix + 631_152_000) as u32
}

/// Gain for an attenuation in 0.09375 dB steps.
#[inline]
fn gain(att: f32) -> f32 {
    if att >= 1023.0 {
        0.0
    } else {
        (10f32).powf(-att * 0.09375 / 20.0)
    }
}

/// Send / master levels (4 bits): 0 = off, else 3 dB steps below 0 dB.
#[inline]
fn level4(v: u32) -> f32 {
    if v == 0 {
        0.0
    } else {
        10f32.powf(-((15 - v) as f32 * 3.0) / 20.0)
    }
}

/// (left, right) gains for a 5-bit pan.
#[inline]
fn pan(p: u32) -> (f32, f32) {
    let a = p & 15;
    let g = if a == 15 {
        0.0
    } else {
        10f32.powf(-(a as f32 * 3.0) / 20.0)
    };
    if p & 16 == 0 { (g, 1.0) } else { (1.0, g) }
}

// Slot registers (16-bit words at 4-byte steps, 0x80 per slot). The
// manual's register map is the reference for words 0-7 and 11-17; for
// words 8-10 its drawing was checked against what games write, which
// settles the layout (Soul Calibur, Virtua Fighter 3tb, every slot):
//   word 8  (0x20): ISEL bits 7-4, IMXL bits 3-0;
//   word 9  (0x24): DISDL bits 11-8, DIPAN bits 4-0;
//   word 10 (0x28): TL bits 15-8, Q bits 4-0 (bit 5 set with Q = 0 on
//                   slots whose filter is left out).
// Games leave bits 15-12 of word 9 at 0 and write volume-like values
// (0x11-0x67) to the high byte of word 10, with Q = 4 / FLV = 0x1FFx
// (the manual's "filter through" setting) in the same words. Reading TL
// from word 8 instead (all zeros there) played every voice at full
// level: Soul Calibur's mix went up to nine times full scale and
// clipped constantly.

/// Common register offsets.
const R_MASTER: usize = 0x2800;
const R_MON: usize = 0x2810;
const R_CA: usize = 0x2814;
const R_TIMA: usize = 0x2890;
const R_SCIEB: usize = 0x289C;
const R_SCIPD: usize = 0x28A0;
const R_SCIRE: usize = 0x28A4;
const R_SCILV: usize = 0x28A8;
const R_MCIEB: usize = 0x28B4;
const R_MCIPD: usize = 0x28B8;
const R_MCIRE: usize = 0x28BC;
const R_ARMRST: usize = 0x2C00;
const R_INTL: usize = 0x2D00;
const R_INTM: usize = 0x2D04;

impl Aica {
    pub fn new() -> Aica {
        let mut a = Aica {
            wave: vec![0; WAVE_SIZE],
            regs: vec![0; 0x8000],
            ch: [Channel::default(); 64],
            arm: Arm7::new(),
            arm_running: false,
            rtc: POWER_ON_CLOCK,
            rtc_we: false,
            rtc_set: false,
            audio: Vec::new(),
            cdda: Default::default(),
            tdiv: [0; 3],
            samples: 0,
            synced: 0,
            dsp: dsp::Dsp::default(),
            mc_irq: false,
            fiq_line: false,
            lfsr: 1,
            peak: [0.0; 64],
        };
        for c in a.ch.iter_mut() {
            c.att = ATT_MAX;
        }
        a
    }

    #[inline]
    fn r16(&self, o: usize) -> u32 {
        u16::from_le_bytes([self.regs[o], self.regs[o + 1]]) as u32
    }

    #[inline]
    fn w16(&mut self, o: usize, v: u32) {
        self.regs[o..o + 2].copy_from_slice(&(v as u16).to_le_bytes());
    }

    /// A channel register (16-bit) by word index 0-17.
    #[inline]
    fn cr(&self, ch: usize, k: usize) -> u32 {
        self.r16(ch * 0x80 + k * 4)
    }

    // ---- register access (shared by both CPUs; `arm` = the ARM side) ----

    pub fn read_reg(&mut self, a: u32, size: u32) -> u32 {
        let o = (a & 0x7FFF) as usize;
        let base = o & !3;
        // Registers are 16 bits wide on 4-byte steps: the upper half of
        // each step reads 0 (the ARM's 32-bit loads see it).
        if o & 2 != 0 && matches!(base, R_MON | R_CA | 0x2808 | 0x2800 | R_INTL | 0x2E00 | 0x2E04) {
            return 0;
        }
        let v = match base {
            R_MON => {
                // LP / SGC / EG of the monitored slot.
                let m = (self.r16(0x280C) >> 8) & 0x3F;
                let c = &mut self.ch[m as usize];
                let eg = if !c.on {
                    0x1FFF
                } else {
                    ((c.att as u32).min(1023) << 3) & 0x1FFF
                };
                let sgc = match c.eg {
                    Eg::Attack => 0,
                    Eg::Decay1 => 1,
                    Eg::Decay2 => 2,
                    Eg::Release => 3,
                };
                let lp = std::mem::take(&mut c.looped) as u32;
                lp << 15 | sgc << 13 | eg
            }
            R_CA => {
                let m = (self.r16(0x280C) >> 8) & 0x3F;
                self.ch[m as usize].pos & 0xFFFF
            }
            0x2808 => {
                // MIDI: output FIFO empty, input empty.
                (self.r16(0x2808) & 0xFF) | 1 << 11
            }
            0x2800 => (self.r16(0x2800) & 0xFF0F) | 0x10, // version 1
            R_INTL => self.int_level() as u32,
            0x2E00 => self.rtc >> 16,
            0x2E04 => self.rtc & 0xFFFF,
            _ => {
                return match size {
                    1 => self.regs[o] as u32,
                    2 => self.r16(o & !1),
                    _ => u32::from_le_bytes(self.regs[base..base + 4].try_into().unwrap()),
                };
            }
        };
        match size {
            1 => (v >> ((o & 1) * 8)) & 0xFF,
            _ => v,
        }
    }

    /// The sound CPU's interrupt routing as the boot ROM's own sound
    /// driver leaves it when a disc starts (observed on the register bus
    /// of a real boot ROM run, never read from its code): SCILV0-2 = 0x18
    /// / 0x50 / 0x08 (timer A at level code 2, bit 3 at 1, bit 4 at 3) and
    /// SCIEB = 0x48. The ARM reset a program does keeps registers, so
    /// drivers that never set them rely on this: the KallistiOS-style
    /// driver of Sonic Adventure 2's self-boot intro (the ECHELON screen)
    /// counts timer-A FIQs of level code 2 to pace its module player and
    /// waited forever, silent, without them.
    pub fn boot_rom_routing(&mut self) {
        for (reg, v) in [
            (R_SCILV, 0x18),
            (R_SCILV + 4, 0x50),
            (R_SCILV + 8, 0x08),
            (R_SCIEB, 0x48),
        ] {
            self.write16(reg, v);
        }
    }

    pub fn write_reg(&mut self, a: u32, v: u32, size: u32) {
        let o = (a & 0x7FFF) as usize;
        // Bring byte / word writes to their 16-bit register.
        let (reg, val) = match size {
            1 => {
                let r = o & !1;
                let old = self.r16(r);
                let sh = (o & 1) * 8;
                (r, (old & !(0xFF << sh)) | (v & 0xFF) << sh)
            }
            2 => (o & !1, v & 0xFFFF),
            _ => {
                // 32-bit: the low half to the register, the high half to
                // the next (registers sit on 4-byte steps).
                let r = o & !3;
                self.write16(r + 2, v >> 16);
                (r, v & 0xFFFF)
            }
        };
        self.write16(reg, val);
    }

    fn write16(&mut self, o: usize, v: u32) {
        if o >= 0x8000 {
            return;
        }
        match o {
            0..=0x1FFF => {
                let ch = o >> 7;
                if o & 0x7F == 0 && v & 0x8000 != 0 {
                    // KYONEX: every channel takes its KYONB now.
                    self.w16(o, v & 0x7FFF);
                    self.key_execute();
                    return;
                }
                let _ = ch;
                self.w16(o, v);
            }
            R_SCIPD => {
                // Only bit 5 can be set by a write.
                let pd = self.r16(R_SCIPD) | (v & 0x20);
                self.w16(R_SCIPD, pd);
                self.update_irq();
            }
            R_SCIRE => {
                let pd = self.r16(R_SCIPD) & !v;
                self.w16(R_SCIPD, pd);
                self.update_irq();
            }
            R_MCIPD => {
                let pd = self.r16(R_MCIPD) | (v & 0x20);
                self.w16(R_MCIPD, pd);
                self.update_irq();
            }
            R_MCIRE => {
                let pd = self.r16(R_MCIPD) & !v;
                self.w16(R_MCIPD, pd);
                self.update_irq();
            }
            R_SCIEB | R_MCIEB | 0x28A8 | 0x28AC | 0x28B0 => {
                self.w16(o, v);
                self.update_irq();
            }
            R_INTM => {
                // Interrupt end from the ARM.
                self.w16(o, 0);
                self.update_irq();
            }
            R_ARMRST => {
                let held = v & 1 != 0;
                self.w16(o, v);
                if held {
                    self.arm_running = false;
                } else if !self.arm_running {
                    self.arm.reset();
                    self.arm_running = true;
                }
            }
            0x2890 | 0x2894 | 0x2898 => {
                self.w16(o, v);
                self.tdiv[(o - 0x2890) / 4] = 0;
            }
            0x2E00 | 0x2E04 => {
                if o == 0x2E00 {
                    self.rtc = (self.rtc & 0xFFFF) | (v & 0xFFFF) << 16;
                } else {
                    self.rtc = (self.rtc & 0xFFFF_0000) | (v & 0xFFFF);
                }
            }
            _ => self.w16(o, v),
        }
    }

    /// Interrupt level code for the highest pending ARM interrupt.
    fn int_level(&self) -> u8 {
        let pend = self.r16(R_SCIPD) & self.r16(R_SCIEB);
        if pend == 0 {
            return 0;
        }
        let bit = pend.trailing_zeros().min(7);
        let l0 = (self.r16(R_SCILV) >> bit) & 1;
        let l1 = (self.r16(R_SCILV + 4) >> bit) & 1;
        let l2 = (self.r16(R_SCILV + 8) >> bit) & 1;
        (l0 | l1 << 1 | l2 << 2) as u8
    }

    fn update_irq(&mut self) {
        self.fiq_line = self.r16(R_SCIPD) & self.r16(R_SCIEB) != 0;
        self.mc_irq = self.r16(R_MCIPD) & self.r16(R_MCIEB) != 0;
    }

    /// Raise interrupt bit `b` on both sides.
    fn raise(&mut self, b: u32) {
        let s = self.r16(R_SCIPD) | 1 << b;
        self.w16(R_SCIPD, s);
        let m = self.r16(R_MCIPD) | 1 << b;
        self.w16(R_MCIPD, m);
        self.update_irq();
    }

    fn key_execute(&mut self) {
        for i in 0..64 {
            let r0 = self.cr(i, 0);
            let kb = r0 & 0x4000 != 0;
            let instant = self.cr(i, 4) & 0x1F >= 0x1F;
            let c = &mut self.ch[i];
            if kb && !c.key {
                *c = Channel {
                    on: true,
                    key: true,
                    eg: Eg::Attack,
                    att: ATT_MAX,
                    adpcm: (0, 127),
                    noise: c.noise,
                    fetched: u32::MAX,
                    ..Default::default()
                };
                if instant {
                    c.att = 0.0;
                }
            } else if !kb && c.key {
                c.key = false;
                if c.on {
                    c.eg = Eg::Release;
                }
            }
        }
    }

    pub fn read_rtc(&self, a: u32) -> u32 {
        match a & 0xF {
            0 => self.rtc >> 16,
            4 => self.rtc & 0xFFFF,
            _ => 0,
        }
    }

    pub fn write_rtc(&mut self, a: u32, v: u32) {
        match a & 0xF {
            8 => self.rtc_we = v & 1 != 0,
            0 if self.rtc_we => self.rtc = (self.rtc & 0xFFFF) | (v & 0xFFFF) << 16,
            4 if self.rtc_we => {
                self.rtc = (self.rtc & 0xFFFF_0000) | (v & 0xFFFF);
                self.rtc_we = false;
                self.rtc_set = true;
            }
            _ => {}
        }
    }

    // ---- sound generation ----

    /// Effective envelope rate.
    fn eff_rate(&self, ch: usize, rate: u32) -> usize {
        if rate == 0 {
            return 0;
        }
        let krs = (self.cr(ch, 5) >> 10) & 15;
        let r6 = self.cr(ch, 6);
        let oct = (((r6 >> 11) & 15) as i32) << 28 >> 28;
        let fns9 = ((r6 >> 9) & 1) as i32;
        let e = if krs == 15 {
            rate as i32 * 2
        } else {
            (krs as i32 + oct) * 2 + fns9 + rate as i32 * 2
        };
        e.clamp(0, 63) as usize
    }

    fn sample_at(&mut self, ch: usize, n: u32) -> i32 {
        let r0 = self.cr(ch, 0);
        let sa = ((r0 & 0x7F) << 16 | self.cr(ch, 1)) as usize;
        let pcms = (r0 >> 7) & 3;
        match pcms {
            0 => {
                let a = (sa + n as usize * 2) & (self.wave.len() - 2);
                i16::from_le_bytes([self.wave[a], self.wave[a + 1]]) as i32
            }
            1 => (self.wave[(sa + n as usize) & (self.wave.len() - 1)] as i8 as i32) << 8,
            _ => {
                // ADPCM decodes sequentially: step the decoder to `n`.
                let c = &mut self.ch[ch];
                let b = self.wave[(sa + n as usize / 2) & (self.wave.len() - 1)];
                let nib = if n & 1 == 0 { b & 15 } else { b >> 4 } as i32;
                let (mut x, mut step) = c.adpcm;
                let mag = nib & 7;
                let diff = ((2 * mag + 1) * step) >> 3;
                x = if nib & 8 != 0 { x - diff } else { x + diff };
                x = x.clamp(-32768, 32767);
                step = ((step * ADPCM_SCALE[mag as usize]) >> 8).clamp(127, 24576);
                c.adpcm = (x, step);
                x
            }
        }
    }

    /// One output sample of one channel: (direct L, direct R, DSP send).
    fn channel_sample(&mut self, i: usize) -> (f32, f32, f32) {
        if !self.ch[i].on {
            return (0.0, 0.0, 0.0);
        }
        let r0 = self.cr(i, 0);
        let pcms = (r0 >> 7) & 3;
        let looping = r0 & 0x200 != 0;
        let lsa = self.cr(i, 2);
        let lea = self.cr(i, 3);
        // A 32 KiB streaming ADPCM ring needs an exclusive end of
        // 65536, which does not fit in LEA. With the last byte address
        // (0xfffe) both nibbles still belong to the stream. Skipping
        // them throws off the running step size after every wrap.
        let lea = if looping && pcms == 3 && lsa == 0 && lea == 0xfffe {
            0x10000
        } else {
            lea
        };
        let r6 = self.cr(i, 6);
        let mut oct = (((r6 >> 11) & 15) as i32) << 28 >> 28;
        if pcms >= 2 {
            oct = oct.min(1);
        }
        let fns = r6 & 0x3FF;
        // LFO
        let r7 = self.cr(i, 7);
        let lfof = ((r7 >> 10) & 0x1F) as usize;
        let plfows = (r7 >> 8) & 3;
        let plfos = (r7 >> 5) & 7;
        let alfows = (r7 >> 3) & 3;
        let alfos = r7 & 7;
        let lfo_phase = self.ch[i].lfo;
        let lfo_step = (LFO_HZ[lfof] * 256.0 * 65536.0 / AUDIO_HZ as f32) as u32;
        self.ch[i].lfo = self.ch[i].lfo.wrapping_add(lfo_step);
        if self.ch[i].lfo >> 24 != lfo_phase >> 24 {
            self.lfsr = self.lfsr.wrapping_mul(1_103_515_245).wrapping_add(12345);
            self.ch[i].noise = self.lfsr >> 16;
        }
        let ph = (lfo_phase >> 16) & 0xFF;
        let wave = |ws: u32, noise: u32| -> i32 {
            match ws {
                0 => ph as i32 - 128,
                1 => {
                    if ph < 128 {
                        127
                    } else {
                        -128
                    }
                }
                2 => {
                    if ph < 128 {
                        ph as i32 * 2 - 128
                    } else {
                        (255 - ph as i32) * 2 - 128
                    }
                }
                _ => (noise & 0xFF) as i32 - 128,
            }
        };
        let noise = self.ch[i].noise;
        let mut step = ((0x400 | fns) << 4) as i64;
        if plfos != 0 {
            // Pitch LFO: up to about +-2 semitones at the deepest.
            let depth = [0.0, 3.0, 7.0, 14.0, 27.0, 55.0, 112.0, 231.0][plfos as usize];
            let cents = wave(plfows, noise) as f32 / 128.0 * depth;
            step = (step as f32 * 2f32.powf(cents / 1200.0)) as i64;
        }
        let step = if oct >= 0 { step << oct } else { step >> -oct };
        // Fetch samples up to the new position.
        let c = self.ch[i];
        let mut pos = c.pos;
        let mut frac = c.frac + step as u32;
        let mut prev = c.prev;
        let mut cur = c.cur;
        let mut fetched = c.fetched;
        let mut adv = frac >> 14;
        frac &= 0x3FFF;
        if fetched == u32::MAX {
            if pcms == 2 && pos == lsa {
                self.ch[i].loop_adpcm = Some(self.ch[i].adpcm);
            }
            cur = self.sample_at(i, pos);
            fetched = pos;
            prev = cur;
        }
        while adv > 0 {
            adv -= 1;
            pos += 1;
            // The loop runs from LSA up to, not including, LEA: the sample
            // at LEA stands for the one at LSA (the manual: both "have the
            // same value"), so a pass is LEA - LSA samples long. Stream
            // rings are filled on that premise (Soul Calibur: LEA 0x2000
            // over a 0x4000-byte 16-bit ring; the word at LEA is never
            // written).
            if pos >= lea || pos >= 0x10000 {
                if looping {
                    pos = lsa;
                    // PCMS 2 decodes every pass from the state it had at
                    // the loop start; PCMS 3 (a stream through a ring: the
                    // data of each pass continues the last) keeps decoding.
                    if pcms == 2
                        && let Some(s) = self.ch[i].loop_adpcm
                    {
                        self.ch[i].adpcm = s;
                    }
                    self.ch[i].looped = true;
                } else {
                    self.ch[i].on = false;
                    self.ch[i].looped = true;
                    self.ch[i].att = ATT_MAX;
                    return (0.0, 0.0, 0.0);
                }
            }
            if pcms == 2 && pos == lsa && self.ch[i].loop_adpcm.is_none() {
                self.ch[i].loop_adpcm = Some(self.ch[i].adpcm);
            }
            // LPSLNK: the attack ends where the loop starts.
            if pos >= lsa && self.ch[i].eg == Eg::Attack && self.cr(i, 5) & 0x4000 != 0 {
                self.ch[i].eg = Eg::Decay1;
            }
            prev = cur;
            cur = self.sample_at(i, pos);
            fetched = pos;
        }
        let c = &mut self.ch[i];
        c.pos = pos;
        c.frac = frac;
        c.prev = prev;
        c.cur = cur;
        c.fetched = fetched;
        let mut s = prev + (((cur - prev) * frac as i32) >> 14);
        if r0 & 0x400 != 0 {
            // SSCTL: noise instead of sound memory.
            self.lfsr = self.lfsr.wrapping_mul(1_103_515_245).wrapping_add(12345);
            s = (self.lfsr >> 16) as u16 as i16 as i32;
        }
        // Envelope.
        let r4 = self.cr(i, 4);
        let r5 = self.cr(i, 5);
        let (ar, d1r, d2r) = (r4 & 0x1F, (r4 >> 6) & 0x1F, (r4 >> 11) & 0x1F);
        let (rr, dl) = (r5 & 0x1F, (r5 >> 5) & 0x1F);
        let eg = self.ch[i].eg;
        let rate = match eg {
            Eg::Attack => ar,
            Eg::Decay1 => d1r,
            Eg::Decay2 => d2r,
            Eg::Release => rr,
        };
        let er = self.eff_rate(i, rate);
        let tl = (self.cr(i, 10) >> 8) & 0xFF;
        let c = &mut self.ch[i];
        match eg {
            Eg::Attack => {
                let t = ATTACK_MS[er];
                if er >= 62 {
                    c.att = 0.0;
                } else if t > 0.0 {
                    c.att -= ATT_MAX / (t * 44.1);
                }
                if c.att <= 0.0 {
                    c.att = 0.0;
                    c.eg = Eg::Decay1;
                }
            }
            _ => {
                let t = DECAY_MS[er];
                if t > 0.0 {
                    c.att += ATT_MAX / (t * 44.1);
                }
                if c.eg == Eg::Decay1 && c.att >= (dl << 5) as f32 {
                    c.eg = Eg::Decay2;
                }
                if c.att >= ATT_MAX {
                    c.att = ATT_MAX;
                    if c.eg == Eg::Release {
                        c.on = false;
                        return (0.0, 0.0, 0.0);
                    }
                }
            }
        }
        let mut att = c.att + tl as f32 * 4.0;
        if alfos != 0 {
            let depth = [0.0, 0.4, 0.8, 1.5, 3.0, 6.0, 12.0, 24.0][alfos as usize];
            let a = (wave(alfows, noise) + 128) as f32 / 255.0;
            att += a * depth / 0.09375;
        }
        let v = s as f32 * gain(att);
        let r9 = self.cr(i, 9);
        let disdl = (r9 >> 8) & 15;
        let dipan = r9 & 0x1F;
        let r8 = self.cr(i, 8);
        let (isel, imxl) = ((r8 >> 4) & 15, r8 & 15);
        let direct = v * level4(disdl);
        let (pl, pr) = pan(dipan);
        if imxl != 0 {
            self.dsp.mix_in(isel as usize, v * level4(imxl));
        }
        (direct * pl, direct * pr, 0.0)
    }

    /// One 44.1 kHz output frame: channels, DSP, mix, timers.
    fn produce(&mut self) {
        let mut l = 0.0f32;
        let mut r = 0.0f32;
        let trace = trace_on();
        for i in 0..64 {
            let (a, b, _) = self.channel_sample(i);
            if trace {
                self.peak[i] = self.peak[i].max(a.abs()).max(b.abs());
            }
            l += a;
            r += b;
        }
        if trace && self.samples % 22050 == 0 {
            let mut line = format!("aica {:.1}s:", self.samples as f64 / 44100.0);
            for i in 0..64 {
                if self.peak[i] > 4000.0 {
                    let r0 = self.cr(i, 0);
                    line += &format!(
                        " ch{i}[{:.0} pcms{} sa{:X} pitch{:04X} tl{:02X} send{:04X} lsa{:X} lea{:X}]",
                        self.peak[i],
                        (r0 >> 7) & 3,
                        ((r0 & 0x7F) << 16) | self.cr(i, 1),
                        self.cr(i, 6),
                        self.cr(i, 8),
                        self.cr(i, 9),
                        self.cr(i, 2),
                        self.cr(i, 3)
                    );
                }
            }
            eprintln!("{line}");
            self.peak = [0.0; 64];
        }
        // Effect returns: EFREG 0-15 with EFSDL / EFPAN (slot registers
        // 0x2000 + 4 n).
        let eff = self.dsp.run(&self.regs, &mut self.wave);
        for (k, &e) in eff.iter().enumerate() {
            if e == 0 {
                continue;
            }
            let reg = self.r16(0x2000 + k * 4);
            let lv = level4((reg >> 8) & 15);
            if lv == 0.0 {
                continue;
            }
            let (pl, pr) = pan(reg & 0x1F);
            l += e as f32 * lv * pl;
            r += e as f32 * lv * pr;
        }
        // Digital audio input (CD audio): mixer slots 16 / 17.
        if let Some((cl, cr)) = self.cdda.pop_front() {
            for (k, v) in [(16usize, cl), (17, cr)] {
                let reg = self.r16(0x2000 + k * 4);
                let lv = level4((reg >> 8) & 15);
                let (pl, pr) = pan(reg & 0x1F);
                l += v as f32 * lv * pl;
                r += v as f32 * lv * pr;
            }
        }
        let master = self.r16(R_MASTER);
        let mv = level4(master & 15);
        if master & 0x8000 != 0 {
            let m = (l + r) * 0.5;
            l = m;
            r = m;
        }
        // A linked soft knee keeps the stereo balance on loud peaks.
        // Leave quiet passages and the DSP's internal signal untouched.
        let peak = l.abs().max(r.abs()) * mv;
        let gain = if peak > 24576.0 {
            let over = peak - 24576.0;
            mv * (24576.0 + 8191.0 * over / (8191.0 + over)) / peak
        } else {
            mv
        };
        let out_l = (l * gain) as i16;
        let out_r = (r * gain) as i16;
        self.audio.push(out_l);
        self.audio.push(out_r);
        self.samples += 1;
        // Timers A-C and the per-sample interrupt.
        for t in 0..3 {
            let o = R_TIMA + t * 4;
            let reg = self.r16(o);
            let div = 1u32 << ((reg >> 8) & 7);
            self.tdiv[t] += 1;
            if self.tdiv[t] >= div {
                self.tdiv[t] = 0;
                let cnt = (reg & 0xFF) + 1;
                if cnt > 0xFF {
                    self.w16(o, reg & 0x700);
                    self.raise(6 + t as u32);
                } else {
                    self.w16(o, (reg & 0x700) | cnt);
                }
            }
        }
        self.raise(10);
        if self.samples.is_multiple_of(AUDIO_HZ as u64) {
            self.rtc = self.rtc.wrapping_add(1);
        }
    }

    /// Bring sound and the ARM up to SH-4 clock `now`.
    pub fn sync(&mut self, now: u64) {
        while self.synced + SH4_PER_SAMPLE <= now {
            self.synced += SH4_PER_SAMPLE;
            if self.arm_running {
                let mut arm = std::mem::take(&mut self.arm);
                let until = arm.cycles + ARM_PER_SAMPLE;
                arm.run(&mut ArmBus { aica: self }, until);
                self.arm = arm;
            }
            self.produce();
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.bytes(&self.wave);
        w.bytes(&self.regs);
        w.u32(self.rtc);
        self.arm.save(w);
        w.bool(self.arm_running);
        w.u64(self.samples);
        w.u64(self.synced);
        for c in &self.ch {
            w.bool(c.on);
            w.u32(c.pos);
            w.u32(c.frac);
            w.u8(c.eg as u8);
            w.f64(c.att as f64);
            w.i32(c.adpcm.0);
            w.i32(c.adpcm.1);
            w.bool(c.loop_adpcm.is_some());
            let la = c.loop_adpcm.unwrap_or((0, 0));
            w.i32(la.0);
            w.i32(la.1);
            w.i32(c.prev);
            w.i32(c.cur);
            w.u32(c.fetched);
            w.u32(c.lfo);
        }
        w.u32s(&self.tdiv);
        self.dsp.save(w);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let wave = r.bytes()?;
        let regs = r.bytes()?;
        if wave.len() != self.wave.len() || regs.len() != 0x8000 {
            return Err("AICA state sizes".into());
        }
        self.wave = wave.to_vec();
        self.regs = regs.to_vec();
        self.rtc = r.u32()?;
        self.arm.load(r)?;
        self.arm_running = r.bool()?;
        self.samples = r.u64()?;
        self.synced = r.u64()?;
        for c in self.ch.iter_mut() {
            c.on = r.bool()?;
            c.pos = r.u32()?;
            c.frac = r.u32()?;
            c.eg = match r.u8()? {
                0 => Eg::Attack,
                1 => Eg::Decay1,
                2 => Eg::Decay2,
                _ => Eg::Release,
            };
            c.att = r.f64()? as f32;
            c.adpcm = (r.i32()?, r.i32()?);
            let has = r.bool()?;
            let la = (r.i32()?, r.i32()?);
            c.loop_adpcm = has.then_some(la);
            c.prev = r.i32()?;
            c.cur = r.i32()?;
            c.fetched = r.u32()?;
            c.lfo = r.u32()?;
        }
        for i in 0..64 {
            self.ch[i].key = self.cr(i, 0) & 0x4000 != 0;
        }
        let t = r.u32s()?;
        if t.len() != 3 {
            return Err("AICA timers".into());
        }
        self.tdiv.copy_from_slice(&t);
        self.dsp.load(r)?;
        self.update_irq();
        self.audio.clear();
        Ok(())
    }
}

/// The ARM7's view: wave memory at 0x000000 (mirrored over 8 MiB), the
/// registers at 0x800000.
struct ArmBus<'a> {
    aica: &'a mut Aica,
}

impl aruangen_arm7::Bus for ArmBus<'_> {
    fn read8(&mut self, a: u32) -> u8 {
        if a & 0x0080_0000 == 0 {
            self.aica.wave[a as usize & (self.aica.wave.len() - 1)]
        } else {
            self.aica.read_reg(a, 1) as u8
        }
    }
    fn read16(&mut self, a: u32) -> u16 {
        if a & 0x0080_0000 == 0 {
            let i = a as usize & (self.aica.wave.len() - 2);
            u16::from_le_bytes([self.aica.wave[i], self.aica.wave[i + 1]])
        } else {
            self.aica.read_reg(a, 2) as u16
        }
    }
    fn read32(&mut self, a: u32) -> u32 {
        if a & 0x0080_0000 == 0 {
            let i = a as usize & (self.aica.wave.len() - 4);
            u32::from_le_bytes(self.aica.wave[i..i + 4].try_into().unwrap())
        } else {
            let lo = self.aica.read_reg(a, 2);
            let hi = self.aica.read_reg(a + 2, 2);
            lo | hi << 16
        }
    }
    fn write8(&mut self, a: u32, v: u8) {
        if a & 0x0080_0000 == 0 {
            let i = a as usize & (self.aica.wave.len() - 1);
            self.aica.wave[i] = v;
        } else {
            self.aica.write_reg(a, v as u32, 1);
        }
    }
    fn write16(&mut self, a: u32, v: u16) {
        if a & 0x0080_0000 == 0 {
            let i = a as usize & (self.aica.wave.len() - 2);
            self.aica.wave[i..i + 2].copy_from_slice(&v.to_le_bytes());
        } else {
            self.aica.write_reg(a, v as u32, 2);
        }
    }
    fn write32(&mut self, a: u32, v: u32) {
        if a & 0x0080_0000 == 0 {
            let i = a as usize & (self.aica.wave.len() - 4);
            self.aica.wave[i..i + 4].copy_from_slice(&v.to_le_bytes());
        } else {
            self.aica.write_reg(a, v, 4);
        }
    }
    fn lines(&mut self) -> Option<(bool, bool)> {
        Some((false, self.aica.fiq_line))
    }
}
