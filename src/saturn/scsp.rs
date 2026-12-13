//! SCSP (Yamaha YMF292, "Saturn Custom Sound Processor"): the Saturn's
//! sound block — 512 KiB of sound RAM, the MC68EC000 sound CPU at
//! 11.2896 MHz, 32 PCM / FM slots, the per-slot LFOs and envelopes, the
//! sound stack that carries FM modulation between slots, the digital
//! mixer (direct path, DSP send / return, the two external inputs that
//! carry CD audio, master volume), three 8-bit timers, the two interrupt
//! controllers (sound CPU, main CPU) and the register / memory DMA.
//! Output: 44.1 kHz stereo.
//!
//! Written from Sega's SCSP User's Manual (register map, slot register
//! layout, loop modes, KYONEX / KYONB, the EG segments and LPSLNK /
//! EGHOLD, the sound stack and the MDXSL / MDYSL table, the MDL
//! displacement table, TL bit weights, the OCT / FNS pitch formula, LFO
//! frequencies, waveforms and sensitivities, the mixer level / pan
//! tables, timers, interrupt bits and the SCILV layout, DMA, MIDI flags)
//! and Sega's SCSP / DSP assembler manual (DSP resources). Where the SCSP
//! manual gives no numbers — the envelope rate times, key rate scaling,
//! the monitor register's segment / level fields, the master volume step
//! — the Dreamcast AICA manual's values are used: the AICA is the SCSP's
//! direct successor with the same slot / EG design (see `dc::aica`).
//!
//! DSP: the SCSP manual names its resources (MPRO 128 steps, COEF, MADRS,
//! TEMP, MEMS, MIXS, EFREG, EXTS, the ring buffer RBP / RBL) and the
//! AICA manual describes the shared data path field by field (INPUTS map,
//! TEMP ring, multiplier / adder / shifter, memory access on odd steps,
//! MDEC_CT, the two-step read latency), but neither gives the places of
//! the fields in the 64-bit word: those were measured on the programs
//! games load (see `MP_*`). Fields no measured program uses (YRL / Y_REG,
//! NEGB, FRCL / ADRL, TABLE, NOFL, ADREB, the second shift bit) are not
//! decoded: they act as 0. The memory word format of the float conversion
//! is not documented either; ours (`to_float`) is self-consistent. With no
//! program loaded, EFREG n = MIXS n so sound sent only to the effect path
//! stays audible where EFSDL / EFPAN route it.

use aruan_m68k::{Bus, M68000};
use aruan_snap::{Reader, Result, Writer};

/// Output sample rate.
pub const AUDIO_HZ: u32 = 44_100;
/// 68000 clocks per output sample (11.2896 MHz / 44.1 kHz).
pub const CPU_PER_SAMPLE: i32 = 256;
/// Sound RAM size.
pub const RAM_SIZE: usize = 0x80000;

/// Savestate tags: "SCS2" (with the DSP), "SCSP" (before it; still loads).
const STATE_TAG: u32 = 0x5343_5332;
const STATE_TAG_V1: u32 = 0x5343_5350;

/// Fraction bits of the slot phase (one sample = 1 << FRAC).
const FRAC: u32 = 18;
/// Envelope attenuation, 10 bits with 16 fraction bits.
const EG_MAX: u32 = 0x3FF << 16;

/// Attack times (ms, full scale) by effective rate (AICA manual; same EG).
const ATTACK_MS: [f64; 64] = [
    0.0, 0.0, 8100.0, 6900.0, 6000.0, 4800.0, 4000.0, 3400.0, 3000.0, 2400.0, 2000.0, 1700.0,
    1500.0, 1200.0, 1000.0, 860.0, 760.0, 600.0, 500.0, 430.0, 380.0, 300.0, 250.0, 220.0, 190.0,
    150.0, 130.0, 110.0, 95.0, 76.0, 63.0, 55.0, 47.0, 38.0, 31.0, 27.0, 24.0, 19.0, 15.0, 13.0,
    12.0, 9.4, 7.9, 6.8, 6.0, 4.7, 3.8, 3.4, 3.0, 2.4, 2.0, 1.8, 1.6, 1.3, 1.1, 0.93, 0.85, 0.65,
    0.53, 0.44, 0.40, 0.35, 0.0, 0.0,
];
/// Decay / release times (ms, 0 dB to -96 dB) by effective rate.
const DECAY_MS: [f64; 64] = [
    0.0, 0.0, 118200.0, 101300.0, 88600.0, 70900.0, 59100.0, 50700.0, 44300.0, 35500.0, 29600.0,
    25300.0, 22200.0, 17700.0, 14800.0, 12700.0, 11100.0, 8900.0, 7400.0, 6300.0, 5500.0, 4400.0,
    3700.0, 3200.0, 2800.0, 2200.0, 1800.0, 1600.0, 1400.0, 1100.0, 920.0, 790.0, 690.0, 550.0,
    460.0, 390.0, 340.0, 270.0, 230.0, 200.0, 170.0, 140.0, 110.0, 98.0, 85.0, 68.0, 57.0, 49.0,
    43.0, 34.0, 28.0, 25.0, 22.0, 18.0, 14.0, 12.0, 11.0, 8.5, 7.1, 6.1, 5.4, 4.3, 3.6, 3.1,
];
/// LFO frequencies (Hz) by LFOF (SCSP manual table 4.14).
const LFO_HZ: [f64; 32] = [
    0.17, 0.19, 0.23, 0.27, 0.34, 0.39, 0.45, 0.55, 0.68, 0.78, 0.92, 1.10, 1.39, 1.60, 1.87, 2.27,
    2.87, 3.31, 3.92, 4.79, 6.15, 7.18, 8.60, 10.80, 14.40, 17.20, 21.50, 28.70, 43.10, 57.40,
    86.10, 172.30,
];
/// PLFOS: peak pitch displacement in cents (table 4.17).
const PLFO_CENTS: [f64; 8] = [0.0, 7.0, 13.5, 27.0, 55.0, 112.0, 230.0, 494.0];
/// ALFOS: peak attenuation in EG steps of 0.09375 dB (table 4.17:
/// 0.4 / 0.8 / 1.5 / 3 / 6 / 12 / 24 dB).
const ALFO_STEPS: [u32; 8] = [0, 4, 8, 16, 32, 64, 128, 256];

// Common register byte offsets (from 0x100000).
const R_CTRL: usize = 0x400;
const R_RING: usize = 0x402;
const R_MIDI_IN: usize = 0x404;
const R_MIDI_OUT: usize = 0x406;
const R_MON: usize = 0x408;
const R_DMEA: usize = 0x412;
const R_DRGA: usize = 0x414;
const R_DTLG: usize = 0x416;
const R_TIMA: usize = 0x418;
const R_SCIEB: usize = 0x41E;
const R_SCIPD: usize = 0x420;
const R_SCIRE: usize = 0x422;
const R_SCILV: usize = 0x424;
const R_MCIEB: usize = 0x42A;
const R_MCIPD: usize = 0x42C;
const R_MCIRE: usize = 0x42E;
const R_STACK: usize = 0x600;
const R_MIXS: usize = 0xE80;
const R_EFREG: usize = 0xEC0;
const R_EXTS: usize = 0xEE0;
/// End of the register block (0x100EE4).
const R_END: usize = 0xEE4;

// Interrupt factors (bit numbers of SCIEB / SCIPD / MCIEB / MCIPD).
const INT_DMA: u32 = 4;
const INT_CPU: u32 = 1 << 5;
const INT_TIMER_A: u32 = 6;
const INT_MIDI_OUT: u32 = 9;
const INT_SAMPLE: u32 = 10;

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
enum Seg {
    Attack,
    Decay1,
    Decay2,
    #[default]
    Release,
}

impl Seg {
    fn code(self) -> u32 {
        match self {
            Seg::Attack => 0,
            Seg::Decay1 => 1,
            Seg::Decay2 => 2,
            Seg::Release => 3,
        }
    }
    fn from(v: u32) -> Seg {
        match v & 3 {
            0 => Seg::Attack,
            1 => Seg::Decay1,
            2 => Seg::Decay2,
            _ => Seg::Release,
        }
    }
}

/// The running state of one slot (its settings live in the registers).
#[derive(Clone, Copy, Default)]
struct Slot {
    /// Key state as of the last KYONEX.
    keyed: bool,
    /// Sounding (reads memory); off after a finished release or the end
    /// of a one-shot.
    active: bool,
    /// Read position in samples from SA, its fraction, and the direction
    /// (reverse / alternating loops run backwards).
    pos: i32,
    frac: u32,
    back: bool,
    seg: Seg,
    /// Envelope attenuation (10.16): 0 = full level.
    att: u32,
    /// EGHOLD: the attack that runs behind the held full level.
    hold: u32,
    /// The read address reached the loop start since key on (LPSLNK).
    at_loop: bool,
    /// LFO phase (one cycle = 2^32) and the last noise byte.
    lfo: u32,
    noise: u8,
}

/// Lookup tables, rebuilt identically by every instance (not saved).
struct Tables {
    /// Level for a total attenuation (EG + TL + ALFO) in 0.09375 dB steps,
    /// 1.0 = 1 << 15.
    gain: [u32; 1024],
    /// Pan attenuation in 3 dB steps (15 = off), 1.0 = 1 << 15.
    pan: [u32; 16],
    /// EG steps per sample (10.16) by effective rate.
    attack: [u32; 64],
    decay: [u32; 64],
    /// LFO phase step per sample by LFOF.
    lfo_step: [u32; 32],
    /// Pitch factor (1.0 = 1 << 16) by PLFOS and PLFO value (+128).
    plfo: [[u32; 256]; 8],
    /// Master volume gain by MVOL (1.0 = 1 << 15).
    mvol: [u32; 16],
}

impl Tables {
    fn new() -> Box<Tables> {
        let mut t = Box::new(Tables {
            gain: [0; 1024],
            pan: [0; 16],
            attack: [0; 64],
            decay: [0; 64],
            lfo_step: [0; 32],
            plfo: [[0; 256]; 8],
            mvol: [0; 16],
        });
        for (i, g) in t.gain.iter_mut().enumerate() {
            *g = (32768.0 * 10f64.powf(-(i as f64) * 0.09375 / 20.0)).round() as u32;
        }
        for (i, p) in t.pan.iter_mut().enumerate() {
            *p = if i == 15 {
                0
            } else {
                (32768.0 * 10f64.powf(-(i as f64) * 3.0 / 20.0)).round() as u32
            };
        }
        let per_ms = AUDIO_HZ as f64 / 1000.0;
        let full = EG_MAX as f64;
        for r in 0..64 {
            t.attack[r] = if ATTACK_MS[r] > 0.0 {
                (full / (ATTACK_MS[r] * per_ms)).max(1.0) as u32
            } else {
                0
            };
            t.decay[r] = if DECAY_MS[r] > 0.0 {
                (full / (DECAY_MS[r] * per_ms)).max(1.0) as u32
            } else {
                0
            };
        }
        for (i, s) in t.lfo_step.iter_mut().enumerate() {
            *s = (LFO_HZ[i] / AUDIO_HZ as f64 * 4_294_967_296.0) as u32;
        }
        for (s, row) in t.plfo.iter_mut().enumerate() {
            for (v, f) in row.iter_mut().enumerate() {
                let cents = (v as f64 - 128.0) / 128.0 * PLFO_CENTS[s];
                *f = (65536.0 * 2f64.powf(cents / 1200.0)).round() as u32;
            }
        }
        for (v, m) in t.mvol.iter_mut().enumerate() {
            *m = if v == 0 {
                0
            } else {
                (32768.0 * 10f64.powf(-((15 - v) as f64) * 3.0 / 20.0)).round() as u32
            };
        }
        t
    }
}

pub struct Scsp {
    /// Sound RAM (big-endian words, as both CPUs see it).
    pub ram: Box<[u8; RAM_SIZE]>,
    /// The register block 0x100000-0x100FFF by 16-bit word (latched
    /// writes; reads go through `reg_read`).
    regs: Box<[u16; 0x800]>,
    slots: [Slot; 32],
    /// Sound stack (SOUS): the last 64 slot outputs, two generations.
    stack: [i16; 64],
    /// Slot outputs on their way to the stack: a slot's output lands four
    /// slot times after it was computed (the manual: a slot can read
    /// another slot's current-sample output only five slots later).
    stack_delay: [(u8, i16, bool); 4],
    cpu: M68000,
    cpu_running: bool,
    /// 68000 clocks still owed to the current sample.
    cpu_debt: i32,
    /// The 68000's interrupt level as the controller drives it.
    cpu_level: u8,
    /// Timers A-C: counters and prescaler counts.
    tcnt: [u8; 3],
    tdiv: [u32; 3],
    /// Samples produced since power-on.
    samples: u64,
    lfsr: u32,
    /// The current external inputs (CD audio L / R).
    exts: [i16; 2],
    audio: Vec<i16>,
    t: Box<Tables>,
    dsp: Dsp,
    /// The last sample's MIXS (20 bits: 16.4).
    mixs: [i32; 16],
}

// DSP microprogram word (MPRO, 64 bits). The manuals list the fields but
// not their places; these were measured on the programs games load (Burning
// Rangers, Sega Rally, Sonic R, Guardian Heroes, Radiant Silvergun, Virtua
// Cop 2): value ranges, which bits only ever appear on the odd steps the
// manual reserves for memory access, the two-step lag from a memory read
// to its MEMS write, a read with the same MASA plus one, and the multiply-
// accumulate chains (first term without, the others with the accumulator).
const MP_TRA: u32 = 56; // 7 bits, TEMP read address
const MP_TWT: u32 = 55;
const MP_TWA: u32 = 48; // 7 bits
const MP_XSEL: u32 = 47; // X = INPUTS (else TEMP)
const MP_YCOEF: u32 = 45; // Y = COEF (else FRC_REG)
const MP_IRA: u32 = 38; // 6 bits
const MP_IWT: u32 = 37;
const MP_IWA: u32 = 32; // 5 bits
const MP_MWT: u32 = 30;
const MP_MRD: u32 = 29;
const MP_EWT: u32 = 28;
const MP_EWA: u32 = 24; // 4 bits
const MP_SHFT: u32 = 20; // x2 (with overflow protection)
const MP_ZERO: u32 = 17; // adder B = 0
const MP_BSEL: u32 = 16; // adder B = accumulator (else TEMP)
const MP_CRA: u32 = 9; // 6 bits, COEF address
const MP_MASA: u32 = 2; // 5 bits
const MP_NXADR: u32 = 0;

// Decoded step flags.
const F_TWT: u16 = 1;
const F_XSEL: u16 = 2;
const F_YCOEF: u16 = 4;
const F_IWT: u16 = 8;
const F_MWT: u16 = 16;
const F_MRD: u16 = 32;
const F_EWT: u16 = 64;
const F_SHFT: u16 = 128;
const F_ZERO: u16 = 256;
const F_BSEL: u16 = 512;
const F_NXADR: u16 = 1024;

#[derive(Clone, Copy, Default)]
struct Step {
    flags: u16,
    tra: u8,
    twa: u8,
    ira: u8,
    iwa: u8,
    ewa: u8,
    masa: u8,
    coef: i32,
}

/// The effect DSP: 128 steps a sample over TEMP (a ring that moves one
/// word a sample), MEMS (sound-memory reads), MIXS / EXTS (inputs), COEF,
/// MADRS and the ring buffer in sound memory (RBP / RBL, the MDEC_CT
/// counter), writing EFREG. Arithmetic as the AICA manual draws the shared
/// design: a 24 x 13-bit multiply (COEF 4096 = 1.0) added to TEMP, the
/// accumulator or 0 in a 26-bit adder; the result is latched and shifted
/// (x1 / x2, saturating at 24 bits) on its way to TEMP, EFREG (upper 16
/// bits) or memory in the step after.
struct Dsp {
    temp: [i32; 128],
    mems: [i32; 32],
    efreg: [i16; 16],
    steps: [Step; 128],
    /// Steps up to the last non-zero word.
    len: usize,
    /// MPRO / COEF changed: decode again before the next sample.
    dirty: bool,
    /// The program is empty (MIXS passes to EFREG instead).
    empty: bool,
    /// SFT_REG (26 bits) and the memory read latch.
    acc: i32,
    read: i32,
    /// TEMP ring pointer and MDEC_CT.
    tptr: u8,
    mdec: u32,
}

impl Dsp {
    fn new() -> Dsp {
        Dsp {
            temp: [0; 128],
            mems: [0; 32],
            efreg: [0; 16],
            steps: [Step::default(); 128],
            len: 0,
            dirty: true,
            empty: true,
            acc: 0,
            read: 0,
            tptr: 0,
            mdec: 0,
        }
    }
}

/// Sign-extend the low `bits` of `v`.
#[inline]
fn sext(v: i32, bits: u32) -> i32 {
    (v << (32 - bits)) >> (32 - bits)
}

/// 24-bit DSP value -> 16-bit sound-memory word: 12-bit signed mantissa and
/// a 4-bit shift (the manuals name the conversion but not its format; this
/// one keeps 11 bits of precision at every level).
fn to_float(v: i32) -> u16 {
    let mut e = 0;
    while e < 12 && !(-2048..2048).contains(&(v >> e)) {
        e += 1;
    }
    ((e as u16) << 12) | ((v >> e) as u16 & 0xFFF)
}

fn from_float(w: u16) -> i32 {
    let e = (w >> 12) as u32 & 15;
    sext((w & 0xFFF) as i32, 12) << e.min(12)
}

impl Default for Scsp {
    fn default() -> Self {
        Self::new()
    }
}

/// 3-bit send levels: 0 = off, 1-7 = -36 .. 0 dB in 6 dB steps (a shift).
#[inline]
fn level_shift(v: u32) -> Option<u32> {
    if v == 0 { None } else { Some(7 - v) }
}

impl Scsp {
    /// Power-on: registers cleared, the 68000 held in reset (SNDOFF).
    pub fn new() -> Scsp {
        Scsp {
            ram: vec![0u8; RAM_SIZE].into_boxed_slice().try_into().unwrap(),
            regs: Box::new([0; 0x800]),
            slots: [Slot {
                att: EG_MAX,
                ..Default::default()
            }; 32],
            stack: [0; 64],
            stack_delay: [(0, 0, false); 4],
            cpu: M68000::new(),
            cpu_running: false,
            cpu_debt: 0,
            cpu_level: 0,
            tcnt: [0; 3],
            tdiv: [0; 3],
            samples: 0,
            lfsr: 1,
            exts: [0; 2],
            audio: Vec::new(),
            t: Tables::new(),
            dsp: Dsp::new(),
            mixs: [0; 16],
        }
    }

    /// Decode MPRO with the current COEF.
    fn dsp_decode(&mut self) {
        let mut len = 0;
        for i in 0..128 {
            let b = 0x400 + i * 4;
            let w = (self.regs[b] as u64) << 48
                | (self.regs[b + 1] as u64) << 32
                | (self.regs[b + 2] as u64) << 16
                | self.regs[b + 3] as u64;
            if w != 0 {
                len = i + 1;
            }
            let f = |s: u32, n: u32| ((w >> s) & ((1 << n) - 1)) as u8;
            let bit = |s: u32, fl: u16| if w >> s & 1 != 0 { fl } else { 0 };
            let cra = f(MP_CRA, 6) as usize;
            self.dsp.steps[i] = Step {
                flags: bit(MP_TWT, F_TWT)
                    | bit(MP_XSEL, F_XSEL)
                    | bit(MP_YCOEF, F_YCOEF)
                    | bit(MP_IWT, F_IWT)
                    | bit(MP_MWT, F_MWT)
                    | bit(MP_MRD, F_MRD)
                    | bit(MP_EWT, F_EWT)
                    | bit(MP_SHFT, F_SHFT)
                    | bit(MP_ZERO, F_ZERO)
                    | bit(MP_BSEL, F_BSEL)
                    | bit(MP_NXADR, F_NXADR),
                tra: f(MP_TRA, 7),
                twa: f(MP_TWA, 7),
                ira: f(MP_IRA, 6),
                iwa: f(MP_IWA, 5),
                ewa: f(MP_EWA, 4),
                masa: f(MP_MASA, 5),
                // COEF[12:0] sits in bits 15-3.
                coef: (self.regs[0x380 + cra] as i16 as i32) >> 3,
            };
        }
        self.dsp.len = len;
        self.dsp.empty = len == 0;
        self.dsp.dirty = false;
    }

    /// One sample of the DSP program.
    fn dsp_run(&mut self, mixs: &[i32; 16]) {
        if self.dsp.dirty {
            self.dsp_decode();
        }
        let ring = self.r(R_RING);
        let rlen = 0x2000u32 << ((ring >> 7) & 3);
        let base = (ring & 0x7F) << 13;
        let d = &mut self.dsp;
        let tp = d.tptr as usize;
        let mdec = d.mdec;
        for k in 0..d.len {
            let s = d.steps[k];
            let fl = s.flags;
            // The latched result of the step before, shifted.
            let mut sh = d.acc;
            if fl & F_SHFT != 0 {
                sh <<= 1;
            }
            let sh = sh.clamp(-0x80_0000, 0x7F_FFFF);
            let t = d.temp[(s.tra as usize + tp) & 127];
            let inputs = match s.ira {
                0..=31 => d.mems[s.ira as usize],
                32..=47 => mixs[s.ira as usize - 32] << 4,
                48 => (self.exts[0] as i32) << 8,
                49 => (self.exts[1] as i32) << 8,
                _ => 0,
            };
            let x = if fl & F_XSEL != 0 { inputs } else { t };
            // FRC_REG is never latched by the programs measured: 0.
            let y = if fl & F_YCOEF != 0 { s.coef } else { 0 };
            let b = if fl & F_ZERO != 0 {
                0
            } else if fl & F_BSEL != 0 {
                d.acc
            } else {
                t
            };
            let acc = sext((((x as i64) * (y as i64)) >> 12) as i32 + b, 26);
            // Writes land after the reads of the step.
            if fl & F_TWT != 0 {
                d.temp[(s.twa as usize + tp) & 127] = sh;
            }
            if fl & F_EWT != 0 {
                d.efreg[s.ewa as usize] = (sh >> 8) as i16;
            }
            if fl & F_IWT != 0 {
                d.mems[s.iwa as usize] = d.read;
            }
            if fl & (F_MRD | F_MWT) != 0 {
                let madrs = self.regs[0x3C0 + s.masa as usize] as u32;
                let a = (madrs + mdec + (fl & F_NXADR != 0) as u32) & (rlen - 1);
                let byte = ((base + a * 2) as usize) & (RAM_SIZE - 2);
                if fl & F_MRD != 0 {
                    let w = u16::from_be_bytes([self.ram[byte], self.ram[byte + 1]]);
                    d.read = from_float(w);
                }
                if fl & F_MWT != 0 {
                    self.ram[byte..byte + 2].copy_from_slice(&to_float(sh).to_be_bytes());
                }
            }
            d.acc = acc;
        }
        if d.len < 128 {
            // The empty steps left: X = TEMP, Y = FRC_REG (0), B = TEMP.
            d.acc = d.temp[tp];
        }
        d.tptr = (d.tptr.wrapping_sub(1)) & 127;
        d.mdec = if mdec == 0 { rlen - 1 } else { mdec - 1 };
    }

    #[inline]
    fn r(&self, off: usize) -> u32 {
        self.regs[(off & 0xFFF) >> 1] as u32
    }

    #[inline]
    fn set(&mut self, off: usize, v: u32) {
        self.regs[(off & 0xFFF) >> 1] = v as u16;
    }

    /// Slot register `k` (word index 0-11) of slot `s`.
    #[inline]
    fn sr(&self, s: usize, k: usize) -> u32 {
        self.regs[s * 16 + k] as u32
    }

    // ---------------------------------------------------------------
    // Main-CPU side (offsets from 0x05A00000).
    // ---------------------------------------------------------------

    pub fn read16(&mut self, off: u32) -> u16 {
        if off & 0x10_0000 == 0 {
            let a = (off & 0x7FFFE) as usize;
            u16::from_be_bytes([self.ram[a], self.ram[a + 1]])
        } else {
            self.reg_read((off & 0xFFE) as usize)
        }
    }

    pub fn read8(&mut self, off: u32) -> u8 {
        if off & 0x10_0000 == 0 {
            self.ram[(off & 0x7FFFF) as usize]
        } else {
            let w = self.reg_read((off & 0xFFE) as usize);
            if off & 1 == 0 {
                (w >> 8) as u8
            } else {
                w as u8
            }
        }
    }

    pub fn write16(&mut self, off: u32, v: u16) {
        if off & 0x10_0000 == 0 {
            let a = (off & 0x7FFFE) as usize;
            self.ram[a..a + 2].copy_from_slice(&v.to_be_bytes());
        } else {
            self.reg_write((off & 0xFFE) as usize, v as u32);
        }
    }

    pub fn write8(&mut self, off: u32, v: u8) {
        if off & 0x10_0000 == 0 {
            self.ram[(off & 0x7FFFF) as usize] = v;
        } else {
            // A byte reaches its 16-bit register merged with the latched
            // other half.
            let o = (off & 0xFFE) as usize;
            let old = self.r(o);
            let w = if off & 1 == 0 {
                (old & 0x00FF) | (v as u32) << 8
            } else {
                (old & 0xFF00) | v as u32
            };
            self.reg_write(o, w);
        }
    }

    /// SMPC SNDON (true: reset and run the 68000) / SNDOFF (hold it).
    pub fn set_cpu_running(&mut self, on: bool) {
        if on && !self.cpu_running {
            let mut cpu = std::mem::take(&mut self.cpu);
            cpu.reset(&mut CpuBus { s: self });
            cpu.set_irq(self.cpu_level);
            self.cpu = cpu;
            self.cpu_debt = 0;
        }
        self.cpu_running = on;
    }

    /// GS-9108 leaves the 68000 parked after RESET (4e70, then BRA.S
    /// to itself). Pulse only the sound CPU, preserving RAM and SCSP
    /// state. Check the driver code too, so another loop is left alone.
    pub(super) fn recover_harrier_driver(&mut self) {
        if self.cpu_running && self.cpu.pc == 0xe1a
            && self.ram[0xe18..0xe1c] == [0x4e, 0x70, 0x60, 0xfe]
        {
            self.set_cpu_running(false);
            self.set_cpu_running(true);
        }
    }

    /// Skipping the Capcom logo can halt the driver before it releases
    /// its 64 KiB PCM8 loops. The loader then overwrites their samples.
    /// Only release this pair, leaving the fight movie and CD audio alone.
    pub(super) fn release_xmen_logo(&mut self) {
        for i in 0..2 {
            if self.sr(i, 0) != 0x0832 + i as u32 || self.sr(i, 1) != 0
                || self.sr(i, 2) != 0 || self.sr(i, 3) != 0xffff
            {
                return;
            }
        }
        for i in 0..2 {
            self.set(i * 32, self.sr(i, 0) & !0x0800);
            let slot = &mut self.slots[i];
            slot.keyed = false;
            if slot.active {
                slot.seg = Seg::Release;
            }
        }
    }

    /// The interrupt line to the main CPU (SCU "sound request").
    pub fn sh2_irq(&self) -> bool {
        self.r(R_MCIPD) & self.r(R_MCIEB) & 0x7FF != 0
    }

    /// Append the produced audio (interleaved stereo).
    pub fn take_audio(&mut self, out: &mut Vec<i16>) {
        out.append(&mut self.audio);
    }

    // ---------------------------------------------------------------
    // Registers.
    // ---------------------------------------------------------------

    fn reg_read(&mut self, o: usize) -> u16 {
        let o = o & 0xFFE;
        let v = match o {
            0..=0x3FF => self.r(o),
            // VER = 0; M4 / DB / MVOL, RBL / RBP and MOBUF are write-only.
            R_CTRL | R_RING | R_MIDI_OUT => 0,
            // MIDI: no input ever arrives, the output FIFO is always empty
            // (MOEMP).
            R_MIDI_IN => 1 << 11,
            R_MON => {
                // CA (4K-sample units) and, as on the AICA, the monitored
                // slot's segment and the upper 5 bits of its EG level.
                let s = &self.slots[(self.r(R_MON) >> 11) as usize & 31];
                let ca = ((s.pos.max(0) as u32) >> 12) & 0xF;
                let eg = if s.active { s.att >> 21 } else { 0x1F };
                ca << 7 | s.seg.code() << 5 | eg
            }
            R_DMEA | R_DRGA => 0,
            R_DTLG => self.r(o) & 0x7000,
            // The counters (TxCTL is write-only).
            0x418 | 0x41A | 0x41C => self.tcnt[(o - R_TIMA) / 2] as u32,
            R_SCIEB | R_SCIPD | R_MCIEB | R_MCIPD => self.r(o) & 0x7FF,
            R_SCIRE | R_MCIRE | 0x424 | 0x426 | 0x428 => 0,
            0x600..=0x67F => self.stack[(o - R_STACK) / 2] as u16 as u32,
            // 24-bit DSP words: [7:0] in the first word, [23:8] in the next.
            0xC00..=0xE7F => {
                let v = if o < 0xE00 {
                    self.dsp.temp[(o - 0xC00) >> 2]
                } else {
                    self.dsp.mems[(o - 0xE00) >> 2]
                } as u32;
                if o & 2 == 0 {
                    v & 0xFF
                } else {
                    (v >> 8) & 0xFFFF
                }
            }
            0xE80..=0xEBF => {
                let m = self.mixs[(o - R_MIXS) >> 2] as u32;
                if o & 2 == 0 {
                    m & 0xF
                } else {
                    (m >> 4) & 0xFFFF
                }
            }
            0xEC0..=0xEDF => self.dsp.efreg[(o - R_EFREG) >> 1] as u16 as u32,
            0xEE0 | 0xEE2 => self.exts[(o - R_EXTS) / 2] as u16 as u32,
            _ if o >= R_END => 0,
            _ => self.r(o),
        };
        v as u16
    }

    fn reg_write(&mut self, o: usize, v: u32) {
        let o = o & 0xFFE;
        let v = v & 0xFFFF;
        match o {
            0..=0x3FF => {
                if o & 0x1F == 0 {
                    // KYONEX is not stored; writing it keys every slot.
                    self.set(o, v & 0x0FFF);
                    if v & 0x1000 != 0 {
                        self.key_execute();
                    }
                } else {
                    self.set(o, v);
                }
            }
            R_MIDI_OUT => {
                // Sent at once: the output FIFO is empty again.
                self.set(o, v);
                self.raise(INT_MIDI_OUT);
            }
            R_DTLG => {
                self.set(o, v & 0x7FFE);
                if v & 0x1000 != 0 {
                    self.dma();
                }
            }
            0x418 | 0x41A | 0x41C => {
                let t = (o - R_TIMA) / 2;
                self.set(o, v & 0x7FF);
                self.tcnt[t] = v as u8;
                self.tdiv[t] = 0;
            }
            R_SCIEB | R_MCIEB => {
                self.set(o, v & 0x7FF);
                self.update_irq();
            }
            R_SCIPD | R_MCIPD => {
                // Only bit 5 (the CPU's own request) can be set.
                let pd = self.r(o) | (v & INT_CPU);
                self.set(o, pd);
                self.update_irq();
            }
            R_SCIRE | R_MCIRE => {
                let pd = o - 2;
                let left = self.r(pd) & !v;
                self.set(pd, left);
                self.update_irq();
            }
            0x424 | 0x426 | 0x428 => {
                self.set(o, v & 0xFF);
                self.update_irq();
            }
            0x600..=0x67F => self.stack[(o - R_STACK) / 2] = v as i16,
            0x700..=0xBFF => {
                // COEF / MADRS / MPRO: decode the program again.
                self.set(o, v);
                self.dsp.dirty = true;
            }
            0xC00..=0xE7F => {
                let w = if o < 0xE00 {
                    &mut self.dsp.temp[(o - 0xC00) >> 2]
                } else {
                    &mut self.dsp.mems[(o - 0xE00) >> 2]
                };
                *w = if o & 2 == 0 {
                    (*w & !0xFF) | (v & 0xFF) as i32
                } else {
                    sext((*w & 0xFF) | (v << 8) as i32, 24)
                };
            }
            // MIXS is written by the slots only.
            0xE80..=0xEBF => {}
            0xEC0..=0xEDF => self.dsp.efreg[(o - R_EFREG) >> 1] = v as i16,
            _ if o >= R_END => {}
            _ => self.set(o, v),
        }
    }

    /// KYONEX: every slot takes its KYONB now.
    fn key_execute(&mut self) {
        for i in 0..32 {
            let kb = self.sr(i, 0) & 0x0800 != 0;
            let hold = self.sr(i, 4) & 0x20 != 0;
            let s = &mut self.slots[i];
            if kb && !s.keyed {
                *s = Slot {
                    keyed: true,
                    active: true,
                    seg: Seg::Attack,
                    att: if hold { 0 } else { EG_MAX },
                    hold: EG_MAX,
                    lfo: s.lfo,
                    noise: s.noise,
                    ..Default::default()
                };
            } else if !kb && s.keyed {
                s.keyed = false;
                if s.active {
                    s.seg = Seg::Release;
                }
            }
        }
    }

    /// Register / memory DMA, run to the end at once.
    fn dma(&mut self) {
        let ctl = self.r(R_DTLG);
        let mem = ((self.r(R_DRGA) >> 12) << 16 | self.r(R_DMEA)) as usize & 0xFFFFE;
        let reg = (self.r(R_DRGA) & 0xFFE) as usize;
        let words = ((ctl & 0xFFE) >> 1) as usize;
        let gate = ctl & 0x4000 != 0;
        let to_mem = ctl & 0x2000 != 0;
        for i in 0..words {
            let m = (mem + 2 * i) & (RAM_SIZE - 2);
            let g = (reg + 2 * i) & 0xFFE;
            // The DMA's own registers are never a transfer target.
            if (R_DMEA..=R_DTLG).contains(&g) {
                continue;
            }
            if to_mem {
                let v = if gate { 0 } else { self.reg_read(g) };
                self.ram[m..m + 2].copy_from_slice(&v.to_be_bytes());
            } else {
                let v = if gate {
                    0
                } else {
                    u16::from_be_bytes([self.ram[m], self.ram[m + 1]]) as u32
                };
                self.reg_write(g, v);
            }
        }
        let c = self.r(R_DTLG) & !0x1000;
        self.set(R_DTLG, c);
        self.raise(INT_DMA);
    }

    /// Raise interrupt factor `b` on both controllers.
    fn raise(&mut self, b: u32) {
        let s = self.r(R_SCIPD) | 1 << b;
        self.set(R_SCIPD, s);
        let m = self.r(R_MCIPD) | 1 << b;
        self.set(R_MCIPD, m);
        self.update_irq();
    }

    /// The 68000's level: the highest level coded (SCILV0-2) for an
    /// enabled pending factor. Factors 7-10 share the bit-7 code.
    fn update_irq(&mut self) {
        let pend = self.r(R_SCIPD) & self.r(R_SCIEB) & 0x7FF;
        let mut level = 0;
        if pend != 0 {
            let (l0, l1, l2) = (self.r(R_SCILV), self.r(R_SCILV + 2), self.r(R_SCILV + 4));
            for b in 0..11 {
                if pend & 1 << b != 0 {
                    let k = b.min(7);
                    let l = ((l0 >> k) & 1) | ((l1 >> k) & 1) << 1 | ((l2 >> k) & 1) << 2;
                    level = level.max(l as u8);
                }
            }
        }
        self.cpu_level = level;
    }

    // ---------------------------------------------------------------
    // Sound generation.
    // ---------------------------------------------------------------

    fn eff_rate(&self, s: usize, rate: u32) -> usize {
        if rate == 0 {
            return 0;
        }
        let krs = (self.sr(s, 5) >> 10) & 15;
        if krs == 15 {
            return (rate * 2) as usize;
        }
        let w8 = self.sr(s, 8);
        let oct = (((w8 >> 11) & 15) as i32) << 28 >> 28;
        let fns9 = ((w8 >> 9) & 1) as i32;
        ((krs as i32 + oct) * 2 + fns9 + rate as i32 * 2).clamp(0, 63) as usize
    }

    #[inline]
    fn next_noise(&mut self) -> u32 {
        // 32-bit Galois LFSR.
        let l = self.lfsr;
        self.lfsr = (l >> 1) ^ (0u32.wrapping_sub(l & 1) & 0x8020_0003);
        self.lfsr
    }

    /// Waveform sample `i` (from SA) for slot register word 0 `w0`.
    #[inline]
    fn fetch(&self, w0: u32, sa: u32, i: i32) -> i32 {
        let sbctl = (w0 >> 9) & 3;
        if w0 & 0x10 != 0 {
            let a = (sa.wrapping_add(i as u32) as usize) & (RAM_SIZE - 1);
            let mut b = self.ram[a] as u32;
            if sbctl & 1 != 0 {
                b ^= 0x7F;
            }
            if sbctl & 2 != 0 {
                b ^= 0x80;
            }
            (b as u8 as i8 as i32) << 8
        } else {
            let a = (sa.wrapping_add((i as u32).wrapping_mul(2)) as usize) & (RAM_SIZE - 2);
            let mut w = u16::from_be_bytes([self.ram[a], self.ram[a + 1]]) as u32;
            if sbctl & 1 != 0 {
                w ^= 0x7FFF;
            }
            if sbctl & 2 != 0 {
                w ^= 0x8000;
            }
            w as u16 as i16 as i32
        }
    }

    /// Advance slot `i` and return its output (after EG / TL / ALFO
    /// unless SDIR).
    fn slot_output(&mut self, i: usize) -> i32 {
        let w9 = self.sr(i, 9);
        // LFO (runs whether or not the slot sounds; LFORE holds it).
        let step = self.t.lfo_step[((w9 >> 10) & 31) as usize];
        let lfo = if w9 & 0x8000 != 0 {
            0
        } else {
            self.slots[i].lfo.wrapping_add(step)
        };
        self.slots[i].lfo = lfo;
        let n = self.next_noise();
        self.slots[i].noise = (n >> 8) as u8;
        if !self.slots[i].active {
            return 0;
        }
        let w0 = self.sr(i, 0);
        let sa = (w0 & 0xF) << 16 | self.sr(i, 1);
        let lsa = self.sr(i, 2) as i32;
        let lea = self.sr(i, 3) as i32;
        let w8 = self.sr(i, 8);
        let oct = (((w8 >> 11) & 15) as i32) << 28 >> 28;
        let fns = w8 & 0x3FF;

        // LFO waveforms: ALFO 0..FF (attenuation); PLFO is the same wave
        // with its lower bits inverted, read signed: +7F..-80 (pitch).
        let p = lfo >> 24;
        let noise = self.slots[i].noise as u32;
        let wave = |ws: u32| -> u32 {
            match ws {
                0 => p,
                1 => {
                    if p < 128 {
                        0
                    } else {
                        0xFF
                    }
                }
                2 => {
                    if p < 128 {
                        p * 2
                    } else {
                        (255 - p) * 2 + 1
                    }
                }
                _ => noise,
            }
        };
        let plfos = (w9 >> 5) & 7;
        let alfos = w9 & 7;

        // Phase generator: (1024 + FNS) << OCT, where 1024 = one sample per
        // output sample (OCT = FNS = 0 plays at the source rate).
        let mut inc = ((0x400 | fns) as u64) << (oct + 8) as u32;
        if plfos != 0 {
            let plfo = (wave((w9 >> 8) & 3) ^ 0x7F) as u8 as i8 as i32;
            inc = (inc * self.t.plfo[plfos as usize][(plfo + 128) as usize] as u64) >> 16;
        }

        // FM: the average of the two selected sound-stack words, scaled by
        // MDL (table 4.10: 32 << (MDL - 5) samples at full scale), wrapped
        // at 1K samples (the displacement has 10 address bits).
        let w7 = self.sr(i, 7);
        let mdl = w7 >> 12;
        let mut disp: i64 = 0;
        if mdl >= 5 {
            let base = ((self.samples & 1) as usize) * 32 + i;
            let x = self.stack[(base + ((w7 >> 6) & 63) as usize) & 63] as i64;
            let y = self.stack[(base + (w7 & 63) as usize) & 63] as i64;
            disp = ((x + y) >> 1) << (mdl + 3);
            disp %= 1024 << FRAC;
        }

        // Read and interpolate (first order) at the current position; the
        // displacement is subtracted while the loop runs backwards.
        let ssctl = (w0 >> 7) & 3;
        let s = self.slots[i];
        let dir: i64 = if s.back { -1 } else { 1 };
        let at = ((s.pos as i64) << FRAC) + dir * (s.frac as i64 + disp);
        let idx = (at >> FRAC) as i32;
        let f = at & ((1 << FRAC) - 1);
        let sample = match ssctl {
            0 => {
                let a = self.fetch(w0, sa, idx);
                let b = self.fetch(w0, sa, idx + 1);
                a + (((b - a) as i64 * f) >> FRAC) as i32
            }
            1 => self.next_noise() as u16 as i16 as i32,
            _ => 0,
        };

        // Advance the address pointer.
        let lpctl = (w0 >> 5) & 3;
        let mut s = self.slots[i];
        let total = s.frac as u64 + inc;
        s.frac = (total & ((1 << FRAC) - 1)) as u32;
        let steps = (total >> FRAC) as i32;
        if steps > 0 {
            let len = (lea - lsa).max(1);
            if s.back {
                s.pos -= steps;
            } else {
                s.pos += steps;
            }
            match lpctl {
                0 => {
                    if s.pos >= lea {
                        s.active = false;
                        s.att = EG_MAX;
                        s.pos = lea;
                        self.slots[i] = s;
                        return 0;
                    }
                }
                1 => {
                    if s.pos >= lea {
                        s.pos = lsa + (s.pos - lea) % len;
                    }
                }
                2 => {
                    // Forwards through the attack part to LSA, then the
                    // loop runs backwards from LEA to LSA, again and again.
                    if !s.back {
                        if s.pos >= lsa {
                            s.back = true;
                            s.pos = lea - (s.pos - lsa) % len;
                        }
                    } else if s.pos <= lsa {
                        s.pos = lea - (lsa - s.pos) % len;
                    }
                }
                _ => {
                    // Alternating: forwards to LEA, back to LSA, ...
                    for _ in 0..64 {
                        if !s.back && s.pos > lea {
                            s.pos = 2 * lea - s.pos;
                            s.back = true;
                        } else if s.back && s.pos < lsa {
                            s.pos = 2 * lsa - s.pos;
                            s.back = false;
                        } else {
                            break;
                        }
                    }
                    s.pos = s.pos.clamp(lsa.min(lea), lea.max(lsa));
                }
            }
            if s.pos >= lsa || s.back {
                s.at_loop = true;
            }
        }
        self.slots[i] = s;

        // Envelope.
        let w4 = self.sr(i, 4);
        let w5 = self.sr(i, 5);
        let (ar, d1r, d2r) = (w4 & 31, (w4 >> 6) & 31, (w4 >> 11) & 31);
        let (rr, dl) = (w5 & 31, (w5 >> 5) & 31);
        let rate = match self.slots[i].seg {
            Seg::Attack => ar,
            Seg::Decay1 => d1r,
            Seg::Decay2 => d2r,
            Seg::Release => rr,
        };
        let er = self.eff_rate(i, rate);
        let (atk, dec) = (self.t.attack[er], self.t.decay[er]);
        let s = &mut self.slots[i];
        match s.seg {
            Seg::Attack => {
                let held = w4 & 0x20 != 0;
                let mut a = if held { s.hold } else { s.att };
                if er >= 62 {
                    a = 0;
                } else {
                    a = a.saturating_sub(atk);
                }
                if held {
                    // EGHOLD: full level while the attack time runs out.
                    s.hold = a;
                    s.att = 0;
                } else {
                    s.att = a;
                }
                // LPSLNK: the attack ends where the loop starts, whatever
                // the level; otherwise when the level is full.
                let done = if w5 & 0x4000 != 0 { s.at_loop } else { a == 0 };
                if done {
                    s.seg = Seg::Decay1;
                }
            }
            _ => {
                s.att = (s.att + dec).min(EG_MAX);
                if s.seg == Seg::Release && s.att >= EG_MAX {
                    s.active = false;
                    return 0;
                }
            }
        }
        // DL is compared with the upper 5 bits of the level.
        if s.seg == Seg::Decay1 && (s.att >> 21) >= dl {
            s.seg = Seg::Decay2;
        }
        let att = s.att >> 16;

        let w6 = self.sr(i, 6);
        if w6 & 0x100 != 0 {
            // SDIR: the waveform as read, without EG / TL / ALFO.
            return sample;
        }
        let mut total = att + (w6 & 0xFF) * 4;
        if alfos != 0 {
            let alfo = wave((w9 >> 3) & 3);
            total += (alfo * ALFO_STEPS[alfos as usize]) >> 8;
        }
        if total >= 1024 {
            0
        } else {
            (sample * self.t.gain[total as usize] as i32) >> 15
        }
    }

    /// One 44.1 kHz output sample: slots, sound stack, mixer, timers.
    fn produce(&mut self) {
        let mut l: i64 = 0;
        let mut r: i64 = 0;
        let mut mixs = [0i32; 16];
        let gen_base = ((self.samples & 1) as u8) * 32;
        for i in 0..32 {
            let out = self.slot_output(i).clamp(-32768, 32767);
            // Sound stack: this slot's output lands four slots later.
            let k = i & 3;
            let (idx, val, write) = self.stack_delay[k];
            if write {
                self.stack[idx as usize] = val;
            }
            let inhibit = self.sr(i, 6) & 0x200 != 0;
            self.stack_delay[k] = (gen_base + i as u8, out as i16, !inhibit);
            if out == 0 {
                continue;
            }
            let w10 = self.sr(i, 10);
            if let Some(sh) = level_shift(w10 & 7) {
                mixs[((w10 >> 3) & 15) as usize] += (out << 4) >> sh;
            }
            let w11 = self.sr(i, 11);
            if let Some(sh) = level_shift(w11 >> 13) {
                let d = (out >> sh) as i64;
                let (pl, pr) = self.pan_gains((w11 >> 8) & 31);
                l += d * pl as i64;
                r += d * pr as i64;
            }
        }
        self.mixs = mixs;
        if self.dsp.dirty {
            self.dsp_decode();
        }
        if self.dsp.empty {
            // No program loaded: each MIXS input passes to the EFREG of the
            // same number, so sound a game routes only through the effect
            // path still reaches EFSDL / EFPAN.
            for (e, &m) in self.dsp.efreg.iter_mut().zip(&mixs) {
                *e = (m >> 4).clamp(-32768, 32767) as i16;
            }
        } else {
            self.dsp_run(&mixs);
        }
        // Effect returns EFREG 0-15 and the external inputs EXTS 0/1 (CD
        // audio) through the EFSDL / EFPAN of slots 0-17.
        for k in 0..18 {
            let v = if k < 16 {
                self.dsp.efreg[k] as i64
            } else {
                self.exts[k - 16] as i64
            };
            if v == 0 {
                continue;
            }
            let w11 = self.sr(k, 11);
            if let Some(sh) = level_shift((w11 >> 5) & 7) {
                let (pl, pr) = self.pan_gains(w11 & 31);
                let d = v >> sh;
                l += d * pl as i64;
                r += d * pr as i64;
            }
        }
        let mv = self.t.mvol[(self.r(R_CTRL) & 15) as usize] as i64;
        let out_l = (((l >> 15) * mv) >> 15).clamp(-32768, 32767) as i16;
        let out_r = (((r >> 15) * mv) >> 15).clamp(-32768, 32767) as i16;
        self.audio.push(out_l);
        self.audio.push(out_r);
        self.samples += 1;

        // Timers: up counters, interrupt on reaching FFh.
        for t in 0..3 {
            let ctl = (self.r(R_TIMA + t * 2) >> 8) & 7;
            self.tdiv[t] += 1;
            if self.tdiv[t] >= 1 << ctl {
                self.tdiv[t] = 0;
                self.tcnt[t] = self.tcnt[t].wrapping_add(1);
                if self.tcnt[t] == 0xFF {
                    self.raise(INT_TIMER_A + t as u32);
                }
            }
        }
        self.raise(INT_SAMPLE);
    }

    /// (left, right) gains for a 5-bit pan: 0 / 10h centre, bit 4 clear
    /// attenuates the left side (moves right), set the right side.
    #[inline]
    fn pan_gains(&self, p: u32) -> (u32, u32) {
        let g = self.t.pan[(p & 15) as usize];
        if p & 16 == 0 {
            (g, 1 << 15)
        } else {
            (1 << 15, g)
        }
    }

    /// Advance `samples` output periods: the 68000 (256 clocks each), then
    /// the slots, mixer and timers. `cdda` = interleaved stereo CD audio
    /// for these samples (shorter = silence after its end).
    pub fn run(&mut self, samples: u32, cdda: &[i16]) {
        let mut cpu = std::mem::take(&mut self.cpu);
        for n in 0..samples as usize {
            if self.cpu_running {
                self.cpu_debt += CPU_PER_SAMPLE;
                while self.cpu_debt > 0 {
                    if cpu.irq_level != self.cpu_level {
                        cpu.set_irq(self.cpu_level);
                    }
                    if cpu.stopped && self.cpu_level <= cpu.int_mask() && self.cpu_level < 7 {
                        // STOP with nothing to wake it: the rest of the
                        // sample passes idle.
                        self.cpu_debt = 0;
                        break;
                    }
                    let c = cpu.step(&mut CpuBus { s: self });
                    self.cpu_debt -= c as i32;
                }
            }
            self.exts = [
                cdda.get(2 * n).copied().unwrap_or(0),
                cdda.get(2 * n + 1).copied().unwrap_or(0),
            ];
            self.produce();
        }
        if cpu.irq_level != self.cpu_level {
            cpu.set_irq(self.cpu_level);
        }
        self.cpu = cpu;
    }

    // ---------------------------------------------------------------
    // Savestates.
    // ---------------------------------------------------------------

    pub fn save(&self, w: &mut Writer) {
        w.u32(STATE_TAG);
        w.bytes(&self.ram[..]);
        w.u16s(&self.regs[..]);
        for s in &self.slots {
            w.u32s(&[
                s.keyed as u32
                    | (s.active as u32) << 1
                    | (s.back as u32) << 2
                    | (s.at_loop as u32) << 3
                    | s.seg.code() << 4
                    | (s.noise as u32) << 8,
                s.pos as u32,
                s.frac,
                s.att,
                s.hold,
                s.lfo,
            ]);
        }
        let st: Vec<u16> = self.stack.iter().map(|&v| v as u16).collect();
        w.u16s(&st);
        for &(idx, val, write) in &self.stack_delay {
            w.u8(idx);
            w.u16(val as u16);
            w.bool(write);
        }
        self.cpu.save(w);
        w.bool(self.cpu_running);
        w.i32(self.cpu_debt);
        w.u8(self.cpu_level);
        w.bytes(&self.tcnt);
        w.u32s(&self.tdiv);
        w.u64(self.samples);
        w.u32(self.lfsr);
        w.i32(self.exts[0] as i32);
        w.i32(self.exts[1] as i32);
        let d = &self.dsp;
        w.i32s(&d.temp);
        w.i32s(&d.mems);
        let e: Vec<u16> = d.efreg.iter().map(|&v| v as u16).collect();
        w.u16s(&e);
        w.i32(d.acc);
        w.i32(d.read);
        w.u8(d.tptr);
        w.u32(d.mdec);
        w.i32s(&self.mixs);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        let tag = r.u32()?;
        if tag != STATE_TAG && tag != STATE_TAG_V1 {
            return Err("SCSP state tag".into());
        }
        r.bytes_into(&mut self.ram[..])?;
        r.u16s_into(&mut self.regs[..])?;
        for s in self.slots.iter_mut() {
            let v = r.u32s()?;
            if v.len() != 6 {
                return Err("SCSP slot state".into());
            }
            *s = Slot {
                keyed: v[0] & 1 != 0,
                active: v[0] & 2 != 0,
                back: v[0] & 4 != 0,
                at_loop: v[0] & 8 != 0,
                seg: Seg::from(v[0] >> 4),
                noise: (v[0] >> 8) as u8,
                pos: v[1] as i32,
                frac: v[2] & ((1 << FRAC) - 1),
                att: v[3].min(EG_MAX),
                hold: v[4].min(EG_MAX),
                lfo: v[5],
            };
        }
        let st = r.u16s()?;
        if st.len() != 64 {
            return Err("SCSP stack state".into());
        }
        for (d, &v) in self.stack.iter_mut().zip(&st) {
            *d = v as i16;
        }
        for e in self.stack_delay.iter_mut() {
            let idx = r.u8()? & 63;
            let val = r.u16()? as i16;
            let write = r.bool()?;
            *e = (idx, val, write);
        }
        self.cpu.load(r)?;
        self.cpu_running = r.bool()?;
        self.cpu_debt = r.i32()?;
        self.cpu_level = r.u8()?;
        let t = r.bytes()?;
        if t.len() != 3 {
            return Err("SCSP timer state".into());
        }
        self.tcnt.copy_from_slice(&t);
        let d = r.u32s()?;
        if d.len() != 3 {
            return Err("SCSP timer state".into());
        }
        self.tdiv.copy_from_slice(&d);
        self.samples = r.u64()?;
        self.lfsr = r.u32()?.max(1);
        self.exts = [r.i32()? as i16, r.i32()? as i16];
        self.dsp = Dsp::new();
        self.mixs = [0; 16];
        if tag == STATE_TAG {
            let d = &mut self.dsp;
            let temp = r.i32s()?;
            let mems = r.i32s()?;
            let ef = r.u16s()?;
            if temp.len() != 128 || mems.len() != 32 || ef.len() != 16 {
                return Err("SCSP DSP state".into());
            }
            d.temp.copy_from_slice(&temp);
            d.mems.copy_from_slice(&mems);
            for (e, &v) in d.efreg.iter_mut().zip(&ef) {
                *e = v as i16;
            }
            d.acc = r.i32()?;
            d.read = r.i32()?;
            d.tptr = r.u8()? & 127;
            d.mdec = r.u32()? & 0xFFFF;
            let m = r.i32s()?;
            if m.len() != 16 {
                return Err("SCSP MIXS state".into());
            }
            self.mixs.copy_from_slice(&m);
        }
        self.update_irq();
        self.audio.clear();
        Ok(())
    }

    /// Keyed slots, the 68000, timers and interrupt registers.
    pub fn debug_report(&self) -> String {
        let mut s = String::new();
        s += &format!(
            "68000: {} pc={:06X} sr={:04X} level={} stopped={}\n",
            if self.cpu_running { "running" } else { "held" },
            self.cpu.pc,
            self.cpu.sr,
            self.cpu_level,
            self.cpu.stopped
        );
        s += &format!(
            "timers: A={:02X}/{} B={:02X}/{} C={:02X}/{}\n",
            self.tcnt[0],
            (self.r(R_TIMA) >> 8) & 7,
            self.tcnt[1],
            (self.r(R_TIMA + 2) >> 8) & 7,
            self.tcnt[2],
            (self.r(R_TIMA + 4) >> 8) & 7
        );
        s += &format!(
            "irq: SCIEB={:03X} SCIPD={:03X} MCIEB={:03X} MCIPD={:03X} SCILV={:02X}/{:02X}/{:02X} mvol={}\n",
            self.r(R_SCIEB),
            self.r(R_SCIPD),
            self.r(R_MCIEB),
            self.r(R_MCIPD),
            self.r(R_SCILV),
            self.r(R_SCILV + 2),
            self.r(R_SCILV + 4),
            self.r(R_CTRL) & 15
        );
        for i in 0..32 {
            let sl = &self.slots[i];
            if !sl.keyed && !sl.active {
                continue;
            }
            let w0 = self.sr(i, 0);
            s += &format!(
                "slot {i:2}: {} {:?} att={:03X} sa={:05X} lsa={:04X} lea={:04X} pos={:04X} pcm{}{} loop={} pitch={:04X} tl={:02X} out={:04X}\n",
                if sl.keyed { "on " } else { "off" },
                sl.seg,
                sl.att >> 16,
                (w0 & 0xF) << 16 | self.sr(i, 1),
                self.sr(i, 2),
                self.sr(i, 3),
                sl.pos,
                if w0 & 0x10 != 0 { 8 } else { 16 },
                if sl.active { "" } else { " (silent)" },
                (w0 >> 5) & 3,
                self.sr(i, 8),
                self.sr(i, 6) & 0xFF,
                self.sr(i, 11)
            );
        }
        s
    }
}

/// The 68000's view: sound RAM at 0x000000 (mirrored), registers at
/// 0x100000.
struct CpuBus<'a> {
    s: &'a mut Scsp,
}

impl Bus for CpuBus<'_> {
    #[inline]
    fn read8(&mut self, a: u32) -> u8 {
        self.s.read8(a & 0x1F_FFFF)
    }
    #[inline]
    fn read16(&mut self, a: u32) -> u16 {
        self.s.read16(a & 0x1F_FFFF)
    }
    #[inline]
    fn write8(&mut self, a: u32, v: u8) {
        self.s.write8(a & 0x1F_FFFF, v)
    }
    #[inline]
    fn write16(&mut self, a: u32, v: u16) {
        self.s.write16(a & 0x1F_FFFF, v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const REG: u32 = 0x10_0000;

    fn w16(s: &mut Scsp, a: u32, v: u16) {
        s.write16(a, v);
    }

    /// Put 68000 words at `a`.
    fn code(s: &mut Scsp, a: u32, words: &[u16]) {
        for (k, &w) in words.iter().enumerate() {
            w16(s, a + 2 * k as u32, w);
        }
    }

    fn vectors(s: &mut Scsp, pc: u32) {
        code(s, 0, &[0x0007, 0xFF00, (pc >> 16) as u16, pc as u16]);
    }

    fn slot_reg(s: &mut Scsp, slot: u32, k: u32, v: u16) {
        w16(s, REG + slot * 0x20 + k * 2, v);
    }

    /// A 16-bit sine of `period` samples at byte address `at`, `cycles`
    /// periods long.
    fn sine(s: &mut Scsp, at: u32, period: usize, cycles: usize) {
        for n in 0..period * cycles {
            let v =
                (16000.0 * (2.0 * std::f64::consts::PI * n as f64 / period as f64).sin()) as i16;
            w16(s, at + 2 * n as u32, v as u16);
        }
    }

    fn mvol(s: &mut Scsp) {
        w16(s, REG + 0x400, 0x020F);
    }

    /// Slot `n` plays a looped 16-bit sine at full level, centred.
    fn key_sine(s: &mut Scsp, n: u32, sa: u32, len: u16, oct: u16) {
        let w0 = 0x0800 | 0x20 | (sa >> 16) as u16;
        slot_reg(s, n, 0, w0);
        slot_reg(s, n, 1, sa as u16);
        slot_reg(s, n, 2, 0);
        slot_reg(s, n, 3, len);
        slot_reg(s, n, 4, 0x1F); // AR max, no decay
        slot_reg(s, n, 5, 0x3C00 | 0x0F); // KRS off, RR 15
        slot_reg(s, n, 6, 0);
        slot_reg(s, n, 8, (oct & 15) << 11);
        slot_reg(s, n, 11, 0xE000); // DISDL 7, centre
        slot_reg(s, n, 0, w0 | 0x1000); // KYONEX
    }

    fn zero_crossings(a: &[i16], ch: usize) -> usize {
        let v: Vec<i16> = a.iter().skip(ch).step_by(2).copied().collect();
        v.windows(2).filter(|w| (w[0] < 0) != (w[1] < 0)).count()
    }

    #[test]
    fn cpu_runs_from_its_reset_vector_and_writes_ram() {
        let mut s = Scsp::new();
        vectors(&mut s, 0x400);
        // move.w #$1234,($1000).l ; bra.s *
        code(&mut s, 0x400, &[0x33FC, 0x1234, 0x0000, 0x1000, 0x60FE]);
        s.run(4, &[]);
        assert_eq!(s.read16(0x1000), 0, "held in reset");
        s.set_cpu_running(true);
        s.run(4, &[]);
        assert_eq!(s.read16(0x1000), 0x1234);
        // Sound RAM mirrors over the first MiB on the SH-2 side.
        assert_eq!(s.read16(0x81000), 0x1234);
        assert!(s.debug_report().contains("running"));
    }

    #[test]
    fn timer_a_interrupts_the_cpu_at_its_coded_level() {
        let mut s = Scsp::new();
        vectors(&mut s, 0x400);
        // move #$2000,sr ; loop: addq.w #1,d0 ; bra.s loop
        code(&mut s, 0x400, &[0x46FC, 0x2000, 0x5240, 0x60FC]);
        for lv in 1..=7u32 {
            let h = 0x600 + lv * 0x20;
            // move.w #lv,($1000).l ; move.w #$40,($100422).l (SCIRE) ; rte
            code(
                &mut s,
                h,
                &[
                    0x33FC, lv as u16, 0x0000, 0x1000, 0x33FC, 0x0040, 0x0010, 0x0422, 0x4E73,
                ],
            );
            code(&mut s, 0x60 + lv * 4, &[0, h as u16]);
        }
        // Level 6 = 110b for factor bit 6 (timer A).
        w16(&mut s, REG + 0x424, 0x00);
        w16(&mut s, REG + 0x426, 0x40);
        w16(&mut s, REG + 0x428, 0x40);
        w16(&mut s, REG + 0x41E, 0x40);
        s.set_cpu_running(true);
        w16(&mut s, REG + 0x418, 0x00F0); // 15 samples to FFh
        s.run(10, &[]);
        assert_eq!(s.read16(0x1000), 0, "not yet");
        s.run(10, &[]);
        assert_eq!(s.read16(0x1000), 6);
        // The handler acknowledged it.
        assert_eq!(s.read16(REG + 0x420) & 0x40, 0);
        assert_eq!(s.cpu_level, 0);
    }

    #[test]
    fn main_cpu_interrupt_sets_and_clears() {
        let mut s = Scsp::new();
        assert!(!s.sh2_irq());
        w16(&mut s, REG + 0x42C, 0x20); // MCIPD bit 5: request
        assert!(!s.sh2_irq(), "not enabled");
        w16(&mut s, REG + 0x42A, 0x20);
        assert!(s.sh2_irq());
        w16(&mut s, REG + 0x42E, 0x20); // MCIRE
        assert!(!s.sh2_irq());
        // Timer B reaching FFh raises bit 7 for the main CPU too.
        w16(&mut s, REG + 0x42A, 0x80);
        w16(&mut s, REG + 0x41A, 0x01FD); // every 2 samples, 2 counts
        s.run(3, &[]);
        assert!(!s.sh2_irq());
        s.run(1, &[]);
        assert!(s.sh2_irq());
    }

    #[test]
    fn keyed_sine_plays_at_its_pitch_and_loops() {
        let mut s = Scsp::new();
        mvol(&mut s);
        sine(&mut s, 0x10000, 64, 1);
        key_sine(&mut s, 0, 0x10000, 64, 0);
        s.run(44100, &[]);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert_eq!(a.len(), 88200);
        // 44100 / 64 = 689 Hz: 2 crossings per period, over a second.
        let z = zero_crossings(&a, 0);
        assert!((1370..=1385).contains(&z), "{z}");
        // Still sounding at the end (looped).
        assert!(a[a.len() - 200..].iter().any(|&v| v.abs() > 8000));
        // One octave up doubles it.
        let mut s = Scsp::new();
        mvol(&mut s);
        sine(&mut s, 0x10000, 64, 1);
        key_sine(&mut s, 0, 0x10000, 64, 1);
        s.run(44100, &[]);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        let z = zero_crossings(&a, 1);
        assert!((2745..=2770).contains(&z), "{z}");
    }

    #[test]
    fn one_shot_stops_at_the_loop_end() {
        let mut s = Scsp::new();
        mvol(&mut s);
        sine(&mut s, 0x10000, 64, 4);
        key_sine(&mut s, 0, 0x10000, 256, 0);
        slot_reg(&mut s, 0, 0, 0x0801); // loop off (still keyed)
        s.run(1000, &[]);
        assert!(!s.slots[0].active);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert!(a[..400].iter().any(|&v| v.abs() > 8000));
        assert!(a[600..].iter().all(|&v| v == 0));
    }

    #[test]
    fn reverse_and_alternating_loops_stay_inside_the_loop() {
        for lpctl in [2u16, 3] {
            let mut s = Scsp::new();
            mvol(&mut s);
            sine(&mut s, 0x10000, 64, 4);
            key_sine(&mut s, 0, 0x10000, 200, 2);
            slot_reg(&mut s, 0, 2, 100);
            slot_reg(&mut s, 0, 0, 0x0801 | lpctl << 5);
            let mut back = false;
            for _ in 0..2000 {
                s.run(1, &[]);
                let sl = s.slots[0];
                assert!(sl.active);
                back |= sl.back;
                if sl.at_loop {
                    assert!((100..=200).contains(&sl.pos), "{lpctl}: {}", sl.pos);
                }
            }
            assert!(back);
        }
    }

    #[test]
    fn envelope_attack_and_release_are_monotonic() {
        let mut s = Scsp::new();
        mvol(&mut s);
        sine(&mut s, 0x10000, 64, 1);
        key_sine(&mut s, 0, 0x10000, 64, 0);
        // AR 0x10 (slow), D1R 0, D2R 0 -> holds; RR 0x0E.
        slot_reg(&mut s, 0, 4, 0x10);
        slot_reg(&mut s, 0, 5, 0x3C00 | 0x0E);
        // Key off, then on again from scratch.
        slot_reg(&mut s, 0, 0, 0x1000);
        slot_reg(&mut s, 0, 0, 0x1821);
        assert_eq!(s.slots[0].seg, Seg::Attack);
        let mut last = u32::MAX;
        let mut steps = 0;
        while s.slots[0].seg == Seg::Attack {
            s.run(64, &[]);
            let a = s.slots[0].att;
            assert!(a <= last);
            last = a;
            steps += 1;
            assert!(steps < 10_000);
        }
        // Effective rate 32 (KRS off): 47 ms = 2073 samples.
        assert!((31..=34).contains(&steps), "{steps}");
        assert_eq!(s.slots[0].att, 0);
        // EG readback through the monitor register: full level.
        w16(&mut s, REG + 0x408, 0);
        assert_eq!(s.read16(REG + 0x408) & 0x1F, 0);
        // Key off: release rises to silence and the slot stops.
        slot_reg(&mut s, 0, 0, 0x1021);
        assert_eq!(s.slots[0].seg, Seg::Release);
        let mut last = 0;
        while s.slots[0].active {
            s.run(64, &[]);
            let a = s.slots[0].att;
            assert!(a >= last);
            last = a;
        }
        assert_eq!(s.read16(REG + 0x408) & 0x7F, 0x7F);
    }

    #[test]
    fn fm_modulation_changes_the_carrier() {
        let run = |mdl: u16| {
            let mut s = Scsp::new();
            mvol(&mut s);
            // A 1K-sample sine with a spare cycle around it (manual 4.34).
            sine(&mut s, 0x10000, 1024, 3);
            // Slot 0: modulator, silent on the direct path.
            key_sine(&mut s, 0, 0x10000 + 2048, 1024, 0);
            slot_reg(&mut s, 0, 11, 0);
            // Slot 1: carrier, modulated by slot 0 (one slot below: 1Fh).
            key_sine(&mut s, 1, 0x10000 + 2048, 1024, 0);
            slot_reg(&mut s, 1, 7, mdl << 12 | 0x1F << 6 | 0x1F);
            s.run(4410, &[]);
            let mut a = Vec::new();
            s.take_audio(&mut a);
            a
        };
        let plain = run(0);
        let fm = run(0xA);
        let diff: i64 = plain
            .iter()
            .zip(&fm)
            .map(|(&a, &b)| (a as i64 - b as i64).abs())
            .sum();
        assert!(diff > 1_000_000, "{diff}");
        // MDL 0-4 = no modulation.
        assert_eq!(plain, run(4));
    }

    #[test]
    fn sound_stack_holds_two_generations() {
        let mut s = Scsp::new();
        for n in 0..64 {
            w16(&mut s, 0x20000 + 2 * n, 0x1000);
        }
        key_sine(&mut s, 2, 0x20000, 32, 0);
        s.run(4, &[]);
        // Slot 2's entries in both generations hold its output; carrier 3
        // reading it with 1Fh (latest) / 3Fh (past) lands on them.
        assert_eq!(s.read16(REG + 0x600 + 2 * 2), 0x1000);
        assert_eq!(s.read16(REG + 0x600 + 2 * 34), 0x1000);
        assert_eq!((32 + 3 + 0x1F) & 63, 2);
        assert_eq!((3 + 0x3F) & 63, 2);
        // STWINH keeps the stack.
        slot_reg(&mut s, 2, 6, 0x200);
        w16(&mut s, REG + 0x604, 0x0055);
        w16(&mut s, REG + 0x644, 0x0055);
        s.run(4, &[]);
        assert_eq!(s.read16(REG + 0x604), 0x55);
        assert_eq!(s.read16(REG + 0x644), 0x55);
    }

    #[test]
    fn dma_copies_both_ways_and_signals_the_end() {
        let mut s = Scsp::new();
        for k in 0..16u32 {
            w16(&mut s, 0x2000 + 2 * k, 0x1100 + k as u16);
        }
        w16(&mut s, REG + 0x42A, 0x10);
        // Memory 0x2000 -> COEF (0x100700), 32 bytes.
        w16(&mut s, REG + 0x412, 0x2000);
        w16(&mut s, REG + 0x414, 0x0700);
        w16(&mut s, REG + 0x416, 0x1000 | 0x20);
        for k in 0..16u32 {
            assert_eq!(s.read16(REG + 0x700 + 2 * k), 0x1100 + k as u16);
        }
        assert_eq!(s.read16(REG + 0x416) & 0x1000, 0, "DEXE clears");
        assert!(s.sh2_irq());
        // Back: COEF -> memory 0x3000.
        w16(&mut s, REG + 0x412, 0x3000);
        w16(&mut s, REG + 0x416, 0x3000 | 0x20);
        for k in 0..16u32 {
            assert_eq!(s.read16(0x3000 + 2 * k), 0x1100 + k as u16);
        }
        // DGATE: zero fill.
        w16(&mut s, REG + 0x416, 0x7000 | 0x20);
        assert!((0..16).all(|k| s.read16(0x3000 + 2 * k) == 0));
    }

    #[test]
    fn sound_sent_only_to_the_effect_path_is_audible() {
        let mut s = Scsp::new();
        mvol(&mut s);
        sine(&mut s, 0x10000, 64, 1);
        key_sine(&mut s, 0, 0x10000, 64, 0);
        slot_reg(&mut s, 0, 11, 0); // DISDL 0
        slot_reg(&mut s, 0, 10, 7); // ISEL 0, IMXL 7
        s.run(200, &[]);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert!(a.iter().all(|&v| v == 0), "EFSDL0 = 0: not routed");
        // EFSDL0 = 7, centred: EFREG 0 carries MIXS 0.
        slot_reg(&mut s, 0, 11, 0x00E0);
        s.run(200, &[]);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        let peak = a.iter().map(|&v| v.unsigned_abs()).max().unwrap();
        assert!((15_000..=16_100).contains(&peak), "{peak}");
        assert_ne!(s.read16(REG + 0xEC0), 0);
    }

    /// Write DSP step `n`.
    fn mpro(s: &mut Scsp, n: u32, w: u64) {
        for k in 0..4 {
            w16(s, REG + 0x800 + n * 8 + k * 2, (w >> (48 - 16 * k)) as u16);
        }
    }

    /// X = INPUTS[ira] x COEF[0] + 0.
    fn mul_input(ira: u64) -> u64 {
        1 << MP_XSEL | 1 << MP_YCOEF | 1 << MP_ZERO | ira << MP_IRA
    }

    fn ewt(ewa: u64) -> u64 {
        1 << MP_EWT | ewa << MP_EWA
    }

    /// EFREG 0 / 1 to the left / right output at full level.
    fn efreg_out(s: &mut Scsp) {
        mvol(s);
        slot_reg(s, 0, 11, 0x00FF);
        slot_reg(s, 1, 11, 0x00EF);
        w16(s, REG + 0x700, 0x7FF8); // COEF 0 = 4095 / 4096
    }

    #[test]
    fn dsp_program_passes_cd_audio_to_efreg() {
        let mut s = Scsp::new();
        efreg_out(&mut s);
        mpro(&mut s, 0, mul_input(0x30));
        mpro(&mut s, 1, ewt(0)); // the result of step 0
        mpro(&mut s, 2, mul_input(0x31));
        mpro(&mut s, 3, ewt(1));
        let cd: Vec<i16> = (0..8).flat_map(|_| [1000i16, -2000]).collect();
        s.run(4, &cd);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        // x 4095/4096, then the upper 16 of 24 bits (rounded down).
        assert_eq!(&a[..4], &[999, -2000, 999, -2000]);
        assert_eq!(s.read16(REG + 0xEC0), 999);
        // With EFSDL 0 the result is computed but not heard.
        slot_reg(&mut s, 0, 11, 0x001F);
        s.run(1, &cd);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert_eq!(&a[..], &[0, -2000]);
    }

    #[test]
    fn dsp_temp_ring_moves_one_word_a_sample() {
        let mut s = Scsp::new();
        efreg_out(&mut s);
        mpro(&mut s, 0, mul_input(0x30));
        mpro(&mut s, 1, 1 << MP_TWT); // TEMP[0] = step 0
        // TEMP[1] = what TEMP[0] held one sample ago (+ 0).
        mpro(&mut s, 2, 1 << MP_YCOEF | 1 << MP_ZERO | 1 << MP_TRA);
        mpro(&mut s, 3, ewt(0));
        let cd = [8000i16, 0, 0, 0, 0, 0];
        s.run(3, &cd);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        let left: Vec<i16> = a.iter().step_by(2).copied().collect();
        assert_eq!(left, [0, 7996, 0]);
        // TEMP is readable as 24 bits.
        s.write16(REG + 0xC02, 0x1234);
        s.write16(REG + 0xC00, 0x0056);
        assert_eq!(s.read16(REG + 0xC02), 0x1234);
        assert_eq!(s.read16(REG + 0xC00), 0x56);
    }

    #[test]
    fn dsp_ring_buffer_delays_through_sound_memory() {
        let mut s = Scsp::new();
        efreg_out(&mut s);
        w16(&mut s, REG + 0x402, 0x0001); // RBL 8K words at 0x2000
        w16(&mut s, REG + 0x780, 0); // MADRS 0: write
        w16(&mut s, REG + 0x782, 10); // MADRS 1: read, 10 samples older
        mpro(&mut s, 0, mul_input(0x30));
        mpro(&mut s, 1, 1 << MP_MWT); // write step 0's result at MADRS 0
        mpro(&mut s, 3, 1 << MP_MRD | 1 << MP_MASA);
        mpro(&mut s, 5, 1 << MP_IWT); // MEMS 0 = the read, two steps on
        mpro(&mut s, 6, mul_input(0));
        mpro(&mut s, 7, ewt(0));
        let mut cd = vec![0i16; 40];
        cd[0] = 10000;
        s.run(20, &cd);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        let left: Vec<i16> = a.iter().step_by(2).copied().collect();
        let hits: Vec<usize> = (0..20).filter(|&i| left[i] != 0).collect();
        assert_eq!(hits, [10]);
        // 10000 x 4095/4096 twice, through the 16-bit memory format.
        assert!((9980..=9998).contains(&left[10]), "{}", left[10]);
        // Written in the ring at RBP (0x2000).
        assert!((0x2000..0x6000).step_by(2).any(|a| s.read16(a) != 0));
    }

    #[test]
    fn dsp_memory_format_round_trips() {
        for v in [
            0, 1, -1, 2047, -2048, 0x12345, -0x7F_FFFF, 0x7F_FFFF, 123_456,
        ] {
            let back = from_float(to_float(v));
            let tol = (v.abs() >> 11).max(1);
            assert!((back - v).abs() <= tol, "{v} -> {back}");
        }
    }

    #[test]
    fn cd_audio_reaches_the_output_through_efsdl_efpan() {
        let mut s = Scsp::new();
        mvol(&mut s);
        // EFSDL16/17 = 7, EFPAN16 = 1Fh (left), EFPAN17 = 0Fh (right):
        // the manual's CD-DA setting.
        slot_reg(&mut s, 16, 11, 0x00FF);
        slot_reg(&mut s, 17, 11, 0x00EF);
        let cd: Vec<i16> = (0..20).flat_map(|_| [1000i16, -2000]).collect();
        s.run(10, &cd);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert_eq!(&a[..4], &[1000, -2000, 1000, -2000]);
        assert_eq!(s.read16(REG + 0xEE2) as i16, -2000);
        // EFSDL 6 = -6 dB; a shorter input is silence after its end.
        slot_reg(&mut s, 16, 11, 0x00DF);
        s.run(2, &cd[..2]);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert_eq!(&a[..], &[500, -2000, 0, 0]);
        // MVOL 0 = silence.
        w16(&mut s, REG + 0x400, 0x0200);
        s.run(1, &cd);
        let mut a = Vec::new();
        s.take_audio(&mut a);
        assert_eq!(&a[..], &[0, 0]);
    }

    fn busy_machine() -> Scsp {
        let mut s = Scsp::new();
        mvol(&mut s);
        vectors(&mut s, 0x400);
        // loop: addq.w #1,d0 ; move.w d0,($1000).l ; bra.s loop
        code(&mut s, 0x400, &[0x5240, 0x33C0, 0x0000, 0x1000, 0x60F6]);
        sine(&mut s, 0x10000, 64, 1);
        s.set_cpu_running(true);
        for n in 0..32 {
            key_sine(&mut s, n, 0x10000, 64, (n % 3) as u16);
            slot_reg(&mut s, n, 6, 0x40);
            // LFO 1Fh, PLFO triangle / 3, ALFO noise / 3, sent to MIXS too.
            slot_reg(&mut s, n, 9, 0x7C00 | 0x0200 | 0x60 | 0x18 | 0x03);
            slot_reg(&mut s, n, 10, (n as u16 & 15) << 3 | 4);
        }
        s
    }

    #[test]
    fn savestate_round_trip_continues_identically() {
        let mut a = busy_machine();
        a.run(3000, &[]);
        let mut w = Writer::new();
        a.save(&mut w);
        let mut b = Scsp::new();
        b.load(&mut Reader::new(&w.buf)).unwrap();
        a.audio.clear();
        a.run(5000, &[]);
        b.run(5000, &[]);
        let (mut x, mut y) = (Vec::new(), Vec::new());
        a.take_audio(&mut x);
        b.take_audio(&mut y);
        assert_eq!(x, y);
        assert_eq!(a.ram[..], b.ram[..]);
        assert_eq!(a.cpu.pc, b.cpu.pc);
        assert!(x.iter().any(|&v| v != 0));
    }

    #[test]
    fn same_calls_give_the_same_audio() {
        let mut a = busy_machine();
        let mut b = busy_machine();
        let cd: Vec<i16> = (0..1470).map(|n| (n * 37 % 2000) as i16).collect();
        for _ in 0..20 {
            a.run(735, &cd);
            b.run(735, &cd);
        }
        let (mut x, mut y) = (Vec::new(), Vec::new());
        a.take_audio(&mut x);
        b.take_audio(&mut y);
        assert_eq!(x, y);
        assert!(x.iter().any(|&v| v != 0));
        assert_ne!(a.read16(0x1000), 0, "the 68000 ran");
    }

    /// `cargo test --release -- --ignored --nocapture scsp_speed`
    #[test]
    #[ignore]
    fn scsp_speed() {
        let mut s = busy_machine();
        let frames = 600;
        let t = std::time::Instant::now();
        for _ in 0..frames {
            s.run(735, &[]);
            s.audio.clear();
        }
        let ms = t.elapsed().as_secs_f64() * 1000.0 / frames as f64;
        eprintln!("scsp: {ms:.3} ms per 735 samples (32 slots keyed, 68000 busy)");
        // Plus a full 128-step DSP program (multiply-accumulate chains,
        // memory reads / writes on the odd steps).
        for n in 0..128u32 {
            let mut w = mul_input(0x20 + (n as u64 & 15)) | (n as u64 & 63) << MP_CRA;
            if n % 4 != 0 {
                w |= 1 << MP_BSEL;
                w &= !(1 << MP_ZERO);
            }
            if n & 1 == 1 {
                w |= if n % 4 == 1 {
                    1 << MP_MRD
                } else {
                    1 << MP_MWT | 1 << MP_TWT
                };
                w |= (n as u64 & 31) << MP_MASA | (n as u64 & 31) << MP_IWA | 1 << MP_IWT;
            }
            if n % 8 == 7 {
                w |= ewt((n as u64 / 8) & 15);
            }
            mpro(&mut s, n, w);
        }
        let t = std::time::Instant::now();
        for _ in 0..frames {
            s.run(735, &[]);
            s.audio.clear();
        }
        let ms = t.elapsed().as_secs_f64() * 1000.0 / frames as f64;
        eprintln!("scsp: {ms:.3} ms per 735 samples with a 128-step DSP program");
    }
}
