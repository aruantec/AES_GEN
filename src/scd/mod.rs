//! Sega CD expansion. Run the initial and sub programs from the disc,
//! with host services at the documented system jump tables.
mod audio;
mod disc;
mod firmware;
mod graphics;
use crate::md::{Cart, MegaDrive, Region};
use aruan_m68k::{Bus, M68000};
use aruan_snap::{Reader, Writer};
use disc::Media;
use std::path::Path;

fn word(b: &[u8], i: usize) -> u16 {
    u16::from_be_bytes([b[i], b[i + 1]])
}
fn long(b: &[u8], i: usize) -> u32 {
    u32::from_be_bytes(b[i..i + 4].try_into().unwrap())
}
fn put(b: &mut [u8], i: usize, x: u16) {
    b[i..i + 2].copy_from_slice(&x.to_be_bytes())
}
fn set(b: &mut [u8], i: usize, x: u32) {
    b[i..i + 4].copy_from_slice(&x.to_be_bytes())
}
fn jump(b: &mut [u8], i: usize, x: u32) {
    put(b, i, 0x4ef9);
    set(b, i + 2, x)
}
fn bcd(n: u32) -> u8 {
    ((n / 10) << 4 | n % 10) as u8
}
fn msf(lba: u32) -> [u8; 4] {
    let t = lba + 150;
    [bcd(t / 4500), bcd(t / 75 % 60), bcd(t % 75), 1]
}

pub struct SegaCd(MegaDrive);
impl std::ops::Deref for SegaCd {
    type Target = MegaDrive;
    fn deref(&self) -> &MegaDrive {
        &self.0
    }
}
impl std::ops::DerefMut for SegaCd {
    fn deref_mut(&mut self) -> &mut MegaDrive {
        &mut self.0
    }
}
impl SegaCd {
    pub fn load(path: &Path) -> Result<Self, String> {
        let mut media = Media::open(path)?;
        let h = media.data(0, 2048)?;
        if !h.starts_with(b"SEGADISCSYSTEM") {
            return Err("Expected a Sega CD system disc".into());
        }
        let region = match h[0x1f0..0x200].iter().find(|x| x.is_ascii_alphabetic()) {
            Some(b'J') => Region::Japan,
            Some(b'E') => Region::Europe,
            _ => Region::Usa,
        };
        let ip_len = long(&h, 0x34) as usize;
        let sp_len = long(&h, 0x44) as usize;
        if ip_len > 0xf000 || !(32..=0x7a000).contains(&sp_len) {
            return Err("Invalid Sega CD program sizes".into());
        }
        let mut ip = h[0x200..].to_vec();
        let start = long(&h, 0x30) as usize;
        if start >= 2048 {
            ip.extend(media.data(start, ip_len)?)
        } else if ip_len > 1536 {
            ip.extend(media.data(2048, ip_len - 1536)?)
        }
        let sp = media.data(long(&h, 0x40) as usize, sp_len)?;
        let table = long(&sp, 24) as usize;
        if table + 8 > sp.len() {
            return Err("Invalid sub program entry table".into());
        }
        // Keep unused boot ROM space erased. A zero longword here can
        // satisfy a transfer watermark before the sub-CPU has loaded it.
        let mut rom = vec![0xff; 0x20000];
        rom[..0x200].fill(0);
        rom[0x100..0x200].copy_from_slice(&h[0x100..0x200]);
        rom[0x1b0..0x1bc].fill(0);
        for i in (0x200..0x1000).step_by(2) {
            put(&mut rom, i, 0x4e75)
        }
        put(&mut rom, 0x1040, 0x4e73);
        for i in 0..16 {
            set(&mut rom, 0x80 + 4 * i, 0xfffffd18 + i as u32 * 6)
        }
        for (i, w) in [0x13fc, 1, 0x00a1, 0x2000, 0x4e73].into_iter().enumerate() {
            put(&mut rom, 0x1000 + i * 2, w)
        }
        // Set the main-side communication command and parameter.
        put(&mut rom, 0x35c, 0x4ef8);
        put(&mut rom, 0x35e, 0x1042);
        for (i, w) in [0x31c0, 0xfde4, 0x31c1, 0xfde6, 0x4e75]
            .into_iter()
            .enumerate()
        {
            put(&mut rom, 0x1042 + i * 2, w)
        }
        put(&mut rom, 0x358, 0x4ef8);
        put(&mut rom, 0x35a, 0x1050);
        for (i, w) in [0x31c0, 0xfdec, 0x31c1, 0xfdee, 0x4e75]
            .into_iter()
            .enumerate()
        {
            put(&mut rom, 0x1050 + i * 2, w)
        }
        put(&mut rom, 0x350, 0x4ef8);
        put(&mut rom, 0x352, 0x1070);
        for (i, w) in [0x31c0, 0xfde0, 0x31c1, 0xfde2, 0x4e75]
            .into_iter()
            .enumerate()
        {
            put(&mut rom, 0x1070 + i * 2, w)
        }
        put(&mut rom, 0x354, 0x4ef8);
        put(&mut rom, 0x356, 0x1060);
        for (i, w) in [0x31c0, 0xfde8, 0x31c1, 0xfdea, 0x4e75]
            .into_iter()
            .enumerate()
        {
            put(&mut rom, 0x1060 + i * 2, w)
        }
        put(&mut rom, 0x368, 0x21c9);
        put(&mut rom, 0x36a, 0xfd08);
        for entry in [0x344, 0x360] {
            put(&mut rom, entry, 0x4ef8);
            put(&mut rom, entry + 2, 0x1020)
        }
        for (i, w) in [0x13fc, 1, 0x00a1, 0x2000, 0x4e75].into_iter().enumerate() {
            put(&mut rom, 0x1020 + i * 2, w)
        }
        for (vec, addr) in [(0x70, 0xfffffd0c), (0x78, 0xfffffd06), (0x68, 0xfffffd00)] {
            set(&mut rom, vec, addr)
        }
        set(&mut rom, 0, 0xfffffd00);
        set(
            &mut rom,
            4,
            0xffff0000
                + match region {
                    Region::Japan => 0x156,
                    _ => 0x584,
                },
        );
        let mut md = MegaDrive::new(Cart::new(rom)?, Some(region));
        let id = crate::saturn::disc::edc(&h) ^ crate::saturn::disc::edc(&sp);
        let drive = Drive { id, media, ip, sp };
        md.bus.cd = Some(Box::new(Unit::new(drive)));
        let mut cd = Self(md);
        cd.boot();
        Ok(cd)
    }
    fn boot(&mut self) {
        let b = &mut self.0.bus;
        let u = b.cd.as_mut().unwrap();
        // The sub program initializes before the main-side bootstrap.
        u.run(b.cpu_time + 12000);
        u.clock = b.cpu_time;
        b.ram.fill(0);
        b.ram[..u.hw.drive.ip.len()].copy_from_slice(&u.hw.drive.ip);
        for i in (0xfd00..0xfda8).step_by(6) {
            jump(&mut b.ram, i, 0x1040)
        }
        jump(&mut b.ram, 0xfda8, 0x360);
        jump(&mut b.ram, 0xfdae, 0x364);
        put(&mut b.ram, 0xfdb6, 0x8134);
        jump(&mut b.ram, 0xfd06, 0x1000);
        b.vdp.reg[1] = 0x34;
        b.vdp.reg[15] = 2;
        self.0.cpu.sr = 0x2000;
    }
    pub fn set_region(&mut self, r: Region) {
        if r == self.region() {
            return;
        }
        let u = self.0.bus.cd.take().unwrap();
        self.0.set_region(r);
        self.0.bus.cd = Some(u);
        self.reset();
    }
    pub fn reset(&mut self) {
        self.0.reset();
        let b = &mut self.0.bus;
        let old = b.cd.take().unwrap();
        let mut u = Unit::new(old.hw.drive);
        u.hw.bram = old.hw.bram;
        u.hw.dirty = old.hw.dirty;
        u.clock = b.cpu_time;
        b.cd = Some(Box::new(u));
        self.boot();
    }
    pub fn disc_id(&self) -> u32 {
        self.bus.cd.as_ref().unwrap().hw.drive.id
    }
    pub fn nvram(&self) -> Option<Vec<u8>> {
        Some(self.bus.cd.as_ref()?.hw.bram.clone())
    }
    pub fn set_nvram(&mut self, d: &[u8]) {
        if d.len() == 8192 {
            self.bus.cd.as_mut().unwrap().hw.bram.copy_from_slice(d)
        }
    }
    pub fn take_nvram_dirty(&mut self) -> bool {
        std::mem::take(&mut self.bus.cd.as_mut().unwrap().hw.dirty)
    }
    pub fn take_audio(&mut self) -> Vec<i16> {
        let mut a = self.0.take_audio();
        self.bus.cd.as_mut().unwrap().hw.mix(&mut a);
        a
    }
    pub fn debug_report(&self) -> String {
        format!("{}\n{}", self.0.debug_report(), self.status())
    }
    pub fn status(&self) -> String {
        let u = self.bus.cd.as_ref().unwrap();
        format!(
            "main {:06x} sub {:06x} sr {:04x} gate {:02x?} lba {} call {:x}",
            self.cpu.pc,
            u.cpu.pc,
            u.cpu.sr,
            &u.hw.reg[..0x24],
            u.hw.lba,
            u.hw.last_call
        )
    }
}
struct Drive {
    id: u32,
    media: Media,
    ip: Vec<u8>,
    sp: Vec<u8>,
}
pub(crate) struct Unit {
    cpu: M68000,
    hw: Hardware,
    clock: u64,
    pub z80_grant: u64,
}
struct Hardware {
    drive: Drive,
    prg: Vec<u8>,
    ram: Vec<u8>,
    bram: Vec<u8>,
    dirty: bool,
    reg: [u8; 256],
    irq: u8,
    ticks: u64,
    timer: u64,
    grant: u64,
    sector_ready: u64,
    reading_toc: bool,
    seeking: bool,
    paused: bool,
    gfx_until: u64,
    sector_tick: u64,
    lba: u32,
    left: u32,
    buf: [u8; 2352],
    pos: u16,
    last_call: u16,
    audio: u32,
    limit: u32,
    repeat: u32,
    phase: u32,
    sound: [u8; 2352],
    wave: Vec<u8>,
    pcm: [u8; 80],
    frac: [u32; 8],
    pcm_time: u64,
    pcm_sample: [i16; 2],
    pcm_queue: std::collections::VecDeque<[i16; 2]>,
    pcm_phase: u32,
    volume: u32,
    target: u32,
    fade: u32,
}
impl Unit {
    fn new(drive: Drive) -> Self {
        let mut prg = vec![0; 0x80000];
        prg[0x6000..0x6000 + drive.sp.len()].copy_from_slice(&drive.sp);
        let table = 0x6000 + long(&prg, 0x6018) as usize;
        for i in (0x5ee0..0x6000).step_by(2) {
            put(&mut prg, i, 0x4e75)
        }
        for i in 0..4 {
            let off = word(&prg, table + i * 2) as usize;
            if off != 0 {
                jump(&mut prg, 0x5f28 + i * 6, (table + off) as u32)
            }
        }
        // Call initialization, then schedule the main user entry after each vertical interrupt.
        for (i, w) in [
            0x4eb8, 0x5f28, 0x46fc, 0x2000, 0x7000, 0x4eb8, 0x5f2e, 0x4eb8, 0x5f10, 0x60f4,
        ]
        .into_iter()
        .enumerate()
        {
            put(&mut prg, 0x400 + i * 2, w)
        }
        for i in 1..8 {
            let entry = 0x5f70 + i * 6;
            set(&mut prg, (24 + i) * 4, entry as u32);
            jump(&mut prg, entry, if i == 2 { 0x420 } else { 0x440 });
        }
        for i in 0..16 {
            let entry = 0x5fa0 + 6 * i;
            set(&mut prg, 0x80 + 4 * i, entry as u32);
            jump(&mut prg, entry, 0x440);
        }
        for i in 0..9 {
            let entry = 0x5f40 + 6 * i;
            set(&mut prg, 12 + 4 * i, entry as u32);
            jump(&mut prg, entry, 0x440);
        }
        put(&mut prg, 0x440, 0x4e73);

        for (i, w) in [0x48e7, 0xfffe, 0x4eb8, 0x5f34, 0x4cdf, 0x7fff, 0x4e73]
            .into_iter()
            .enumerate()
        {
            put(&mut prg, 0x420 + i * 2, w)
        }
        let mut cpu = M68000::new();
        cpu.a[7] = 0x5e80;
        cpu.pc = 0x400;
        cpu.sr = 0x2700;
        let mut reg = [0; 256];
        reg[1] = 1;
        reg[3] = 1;
        reg[0x33] = 0x14;
        Self {
            cpu,
            clock: 0,
            z80_grant: 0,
            hw: Hardware {
                drive,
                prg,
                ram: vec![0; 0x40000],
                bram: vec![0; 8192],
                dirty: false,
                reg,
                irq: 0,
                ticks: 0,
                timer: 0,
                grant: 0,
                sector_ready: 0,
                reading_toc: false,
                seeking: false,
                paused: false,
                gfx_until: 0,
                sector_tick: 0,
                lba: 0,
                left: 0,
                buf: [0; 2352],
                pos: 0,
                last_call: 0,
                audio: 0,
                limit: 0,
                repeat: 0,
                phase: 0,
                sound: [0; 2352],
                wave: vec![0; 65536],
                pcm: [0; 80],
                frac: [0; 8],
                pcm_time: 0,
                pcm_sample: [0; 2],
                pcm_queue: Default::default(),
                pcm_phase: 0,
                volume: 1024,
                target: 1024,
                fade: 0,
            },
        }
    }
    pub fn run(&mut self, t: u64) {
        let h = &mut self.hw;
        if h.reg[1] & 3 != 1 {
            self.clock = t;
            return;
        }
        while self.clock < t {
            let c = &mut self.cpu;
            if h.timer != 0 && h.ticks >= h.timer {
                h.irq |= 8;
                h.timer += h.reg[0x31] as u64 * 384
            }
            if h.grant != 0 && h.ticks >= h.grant {
                h.reg[3] = (h.reg[3] & !3) | 2;
                h.grant = 0;
            }
            if h.pcm_time <= h.ticks {
                h.pcm_time += 384;
                let sample = h.pcm_tick();
                if h.pcm_queue.len() >= 4096 {
                    h.pcm_queue.pop_front();
                }
                h.pcm_queue.push_back(sample);
            }
            if h.gfx_until != 0 && h.ticks >= h.gfx_until {
                h.gfx_until = 0;
                h.reg[0x58] = 0;
                put(&mut h.reg, 0x64, 0);
                h.irq |= 2;
            }
            if h.ticks >= h.sector_tick {
                if h.left != 0 && h.ticks >= h.sector_ready && h.prg[0x5e81] == 8 {
                    h.prg[0x5e81] = 1
                }
                h.sector_tick += 166667;
                if h.volume < h.target {
                    h.volume = (h.volume + h.fade).min(h.target)
                } else {
                    h.volume = h.volume.saturating_sub(h.fade).max(h.target)
                }
                if h.left != 0 && (long(&h.prg, 0x74) != 0x5f8e || long(&h.prg, 0x5f90) != 0x440) {
                    h.irq |= 32;
                }
                if long(&h.prg, 0x70) != 0x5f88 || long(&h.prg, 0x5f8a) != 0x440 {
                    h.irq |= 16;
                }
            }
            let pending = h.irq & (h.reg[0x33] | if h.left != 0 { 32 } else { 0 });
            if c.stopped && pending == 0 {
                let jump = ((t - self.clock) * 12500 / 53693).min(h.sector_tick - h.ticks);
                let jump = jump.min(h.pcm_time - h.ticks);
                let jump = if h.timer > h.ticks {
                    jump.min(h.timer - h.ticks)
                } else {
                    jump
                };
                if jump > 0 {
                    h.ticks += jump;
                    self.clock += jump * 53693 / 12500;
                    continue;
                }
            }
            c.irq_level = if pending == 0 {
                0
            } else {
                7 - pending.leading_zeros() as u8
            };
            // An accepted interrupt pushes the current PC. Dispatch the service
            // only when its RTS will actually run, never twice across an RTE.
            if (c.pc == 0x5f22 || c.pc == 0x5f16) && c.irq_level <= c.int_mask() {
                h.service(c)
            }
            if c.pc == 0x5f10 && c.irq_level == 0 && c.int_mask() >= 2 {
                c.sr &= !0x700
            }
            if c.pc == 0x5f10 && c.irq_level == 0 {
                c.stopped = true;
                c.pc = h.get32(c.a[7]);
                c.a[7] = c.a[7].wrapping_add(4)
            }
            let cycles = c.step(h).max(1) as u64;
            h.ticks += cycles;
            self.clock += (cycles * 53693 + 6250) / 12500;
        }
    }
}
impl Hardware {
    fn mapped(&self, a: usize, sub: bool) -> usize {
        if self.reg[3] & 4 == 0 {
            return a & 0x3ffff;
        }
        let bank = (self.reg[3] as usize & 1) ^ sub as usize;
        let index = if !sub && a & 0x20000 != 0 {
            // Cell view: consecutive 8x8 patterns down each column.
            let p = a & 0x1ffff;
            let (base, rows) = match p {
                0..=0xffff => (0, 32),
                0x10000..=0x17fff => (0x10000, 16),
                0x18000..=0x1bfff => (0x18000, 8),
                0x1c000..=0x1dfff => (0x1c000, 4),
                _ => (0x1e000, 4),
            };
            let d = p - base;
            base + ((d >> 2) % (rows * 8)) * 256 + (d / (rows * 32)) * 4 + (d & 3)
        } else {
            a & 0x1ffff
        };
        (index & 0x1fffe) * 2 + bank * 2 + (index & 1)
    }
    fn gate(&mut self, i: usize, sub: bool) -> u8 {
        match i {
            0 if !sub => (self.reg[0x33] & 4) << 5,
            0..=1 if sub => 1,
            2 if sub => 0,
            3 if self.grant != 0 => {
                if sub {
                    self.reg[3] & 0x1d
                } else {
                    self.reg[3] & !1
                }
            }
            3 if sub => self.reg[3] & 0x1f,
            4 => self.reg[4],
            8 | 9 => {
                let p = self.pos as usize;
                let v = self.buf[(12 + p + (i & 1)) % 2352];
                if i == 9 {
                    self.pos = self.pos.saturating_add(2);
                    if self.pos >= 2052 {
                        self.reg[4] = self.reg[4] & 7 | 128
                    }
                }
                v
            }
            12 | 13 => (((self.ticks / 384) & 4095) as u16).to_be_bytes()[i - 12],
            0x50..=0x57 => {
                let bits = word(&self.reg, 0x4e) >> (15 - (i - 0x50) * 2);
                let col = |x: u16| {
                    if x & 1 != 0 {
                        self.reg[0x4d] >> 4
                    } else {
                        self.reg[0x4d] & 15
                    }
                };
                col(bits) << 4 | col(word(&self.reg, 0x4e) >> (14 - (i - 0x50) * 2))
            }
            _ => self.reg[i],
        }
    }
    fn control(&mut self, i: usize, v: u8, sub: bool) {
        match i {
            0 if !sub => {
                if v & 1 != 0 {
                    self.irq |= 4
                }
            }
            0..=2 if sub => {}
            3 => {
                let old = self.reg[3];
                self.reg[3] = if sub {
                    let bits = if v & 4 != 0 {
                        if (old ^ v) & 5 != 0 { v & 1 } else { old & 3 }
                    } else if v & 1 != 0 {
                        1
                    } else if old & 4 != 0 {
                        2
                    } else {
                        old & 3
                    };
                    (old & 0xc0) | (v & 0x1c) | bits
                } else {
                    (v & 0xc0)
                        | (old & 0x1f)
                        | if (v & 2 != 0) != (old & 4 != 0) {
                            2
                        } else {
                            old & 2
                        }
                };
                if !sub && old & 4 == 0 && v & 2 != 0 && old & 1 != 0 {
                    self.reg[3] |= 1;
                    self.grant = self.ticks + 48;
                }
            }
            4 if sub => self.reg[4] = (self.reg[4] & 0xc0) | (v & 7),
            0xe | 0xf => self.reg[14 + sub as usize] = v,
            0x10..=0x1f if sub => {}
            0x20..=0x2f if !sub => {}
            0x67 => {
                self.reg[i] = v;
                self.draw_stamps()
            }
            0x31 => {
                self.reg[i] = v;
                self.timer = if v == 0 {
                    0
                } else {
                    self.ticks + v as u64 * 384
                }
            }
            0x33 => {
                self.reg[i] = v;
                self.irq &= v
            }
            _ => self.reg[i] = v,
        }
    }
    fn get32(&mut self, a: u32) -> u32 {
        ((self.read16(a) as u32) << 16) | self.read16(a.wrapping_add(2)) as u32
    }
}
impl Bus for Hardware {
    fn read8(&mut self, addr: u32) -> u8 {
        let a = (addr & 0xffffff) as usize;
        match a {
            0..=0x7ffff => self.prg[a],
            0x80000..=0xbffff if self.reg[3] & 4 != 0 => {
                let p = self.mapped(a >> 1, true);
                (self.ram[p] >> ((1 - a % 2) * 4)) & 15
            }
            0x80000..=0xdffff => self.ram[self.mapped(a, true)],
            0xfe0000..=0xfeffff => self.bram[(a >> 1) & 8191],
            0xff0000..=0xff1fff => ((self.frac[(a >> 2) & 7] >> (11 + (a & 2) * 4)) & 255) as u8,
            0xff2000..=0xff3fff => {
                self.wave[(self.pcm[7] as usize & 15) * 4096 + ((a >> 1) & 4095)]
            }
            0xff8000..=0xff80ff => self.gate(a & 255, true),
            _ => 0xff,
        }
    }
    fn write8(&mut self, addr: u32, v: u8) {
        let a = (addr & 0xffffff) as usize;
        match a {
            0..=0x7ffff => self.prg[a] = v,
            0x80000..=0xbffff if self.reg[3] & 4 != 0 => {
                let p = self.mapped(a >> 1, true);
                let s = (1 - a % 2) * 4;
                let priority = self.reg[3] >> 3 & 3;
                if priority == 1 && self.ram[p] & (15 << s) != 0 || priority >= 2 && v & 15 == 0 {
                    return;
                }
                self.ram[p] = (self.ram[p] & !(15 << s)) | ((v & 15) << s)
            }
            0x80000..=0xdffff => {
                let p = self.mapped(a, true);
                self.ram[p] = v
            }
            0xfe0000..=0xfeffff if a & 1 != 0 => {
                self.bram[(a >> 1) & 8191] = v;
                self.dirty = true
            }
            0xff0000..=0xff1fff if a & 1 != 0 => {
                let i = (a >> 1) & 15;
                if i == 7 {
                    self.pcm[9] = v;
                    if v & 64 != 0 {
                        self.pcm[10] = v & 7
                    } else {
                        self.pcm[7] = v & 15
                    }
                } else if i == 8 {
                    for n in 0..8 {
                        if v & (1 << n) != 0 {
                            self.frac[n] = (self.pcm[22 + 8 * n] as u32) << 19
                        }
                    }
                    self.pcm[8] = v
                } else if i < 7 {
                    let n = self.pcm[10] as usize;
                    self.pcm[16 + 8 * n + i] = v;
                    if i == 6 && self.pcm[8] & (1 << n) != 0 {
                        self.frac[n] = (v as u32) << 19
                    }
                }
            }
            0xff2000..=0xff3fff if a & 1 != 0 => {
                self.wave[(self.pcm[7] as usize & 15) * 4096 + ((a >> 1) & 4095)] = v
            }
            0xff8000..=0xff80ff => self.control(a & 255, v, true),
            _ => {}
        }
    }
    fn read16(&mut self, a: u32) -> u16 {
        u16::from_be_bytes([self.read8(a), self.read8(a.wrapping_add(1))])
    }
    fn write16(&mut self, a: u32, v: u16) {
        if a & 0xffffff == 0xff800e {
            self.reg[15] = v as u8;
            return;
        }
        self.write8(a, (v >> 8) as u8);
        self.write8(a.wrapping_add(1), v as u8)
    }
    fn int_ack(&mut self, l: u8) -> Option<u8> {
        self.irq &= !(1 << l);
        None
    }
}
impl Unit {
    // The main BIOS publishes each pad as held and newly pressed bytes.
    // The previous sample lives in work RAM and is restored with a state.
    pub fn read_pads(&self, ram: &mut [u8], io: &crate::md::io::Io) {
        for (port, pair) in io.ports.iter().zip(ram[0xfe20..0xfe24].chunks_exact_mut(2)) {
            let held = if port.connected { port.buttons as u8 } else { 0 };
            pair[1] = held & !pair[0];
            pair[0] = held;
        }
    }

    pub fn exchange(&mut self, ram: &mut [u8]) {
        let regs = &mut self.hw.reg;
        regs[14] |= 3;
        ram[0xfdde] &= !2;
        if regs[15] & 1 != 0 {
            ram[0xfdde] |= 2;
            ram[0xfddf] = regs[15];
            regs[16..32].copy_from_slice(&ram[0xfde0..0xfdf0]);
            ram[0xfde0..0xfdf0].fill(0);
            ram[0xfdf0..0xfe00].copy_from_slice(&regs[32..48]);
        }
    }
    pub fn maps(a: u32) -> bool {
        matches!(a,0x20000..=0x3ffff|0x200000..=0x23ffff|0xa12000..=0xa1202f|0x72..=0x73)
    }
    pub fn read(&mut self, a: u32) -> u8 {
        let h = &mut self.hw;
        match a {
            0x72..=0x73 => h.reg[6 + (a & 1) as usize],
            0x20000..=0x3ffff => h.prg[(a as usize & 0x1ffff) + (h.reg[3] as usize >> 6) * 0x20000],
            0x200000..=0x23ffff => h.ram[h.mapped(a as usize, false)],
            _ => h.gate(a as usize & 255, false),
        }
    }
    pub fn write(&mut self, a: u32, v: u8) {
        let h = &mut self.hw;
        match a {
            0x20000..=0x3ffff => {
                h.prg[(a as usize & 0x1ffff) + (h.reg[3] as usize >> 6) * 0x20000] = v
            }
            0x200000..=0x23ffff => {
                let i = h.mapped(a as usize, false);
                h.ram[i] = v
            }
            0xa12000..=0xa1202f => h.control(a as usize & 255, v, false),
            _ => {}
        }
    }
    pub fn save(&self, w: &mut Writer) {
        let h = &self.hw;
        self.cpu.save(w);
        w.u64(self.clock);
        for a in [
            &h.prg[..],
            &h.ram,
            &h.bram,
            &h.reg,
            &h.buf,
            &h.sound,
            &h.wave,
            &h.pcm,
        ] {
            w.bytes(a)
        }
        w.bool(h.dirty);
        w.u8(h.irq);
        w.u64(h.ticks);
        w.u64(h.timer);
        w.u64(h.sector_tick);
        w.u64(h.gfx_until);
        w.u64(h.grant);
        w.u64(h.sector_ready);
        w.bool(h.reading_toc);
        w.bool(h.paused);
        w.bool(h.seeking);
        for x in [h.lba, h.left, h.audio, h.limit, h.repeat, h.phase] {
            w.u32(x)
        }
        w.u64(h.pcm_time);
        w.u32(h.pcm_phase);
        w.u32(h.volume);
        w.u32(h.target);
        w.u32(h.fade);
        w.u32(h.pcm_queue.len() as u32);
        for pair in std::iter::once(&h.pcm_sample).chain(&h.pcm_queue) {
            w.u16(pair[0] as u16);
            w.u16(pair[1] as u16)
        }
        w.u16(h.pos);
        w.u16(h.last_call);
        for x in h.frac {
            w.u32(x)
        }
        w.u64(self.z80_grant);
        w.u32(h.drive.id);
    }
    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        let h = &mut self.hw;
        self.cpu.load(r)?;
        self.clock = r.u64()?;
        for a in [
            &mut h.prg[..],
            &mut h.ram,
            &mut h.bram,
            &mut h.reg,
            &mut h.buf,
            &mut h.sound,
            &mut h.wave,
            &mut h.pcm,
        ] {
            r.bytes_into(a)?
        }
        h.dirty = r.bool()?;
        h.irq = r.u8()?;
        h.ticks = r.u64()?;
        h.timer = r.u64()?;
        h.sector_tick = r.u64()?;
        h.gfx_until = r.u64()?;
        h.grant = r.u64()?;
        h.sector_ready = r.u64()?;
        h.reading_toc = r.bool()?;
        h.paused = r.bool()?;
        h.seeking = r.bool()?;
        for x in [
            &mut h.lba,
            &mut h.left,
            &mut h.audio,
            &mut h.limit,
            &mut h.repeat,
            &mut h.phase,
        ] {
            *x = r.u32()?
        }
        h.pcm_time = r.u64()?;
        h.pcm_phase = r.u32()?;
        h.volume = r.u32()?;
        h.target = r.u32()?;
        h.fade = r.u32()?;
        let count = r.u32()?;
        if count > 4096
            || h.pcm_phase >= 384 * 48000
            || h.volume > 1024
            || h.target > 1024
            || h.fade > 65535
        {
            return Err("Invalid CD audio state".into());
        }
        h.pcm_sample = [r.u16()? as i16, r.u16()? as i16];
        h.pcm_queue.clear();
        for _ in 0..count {
            h.pcm_queue.push_back([r.u16()? as i16, r.u16()? as i16])
        }
        h.pos = r.u16()?;
        h.last_call = r.u16()?;
        for x in &mut h.frac {
            *x = r.u32()?
        }
        self.z80_grant = r.u64()?;
        if r.u32()? != h.drive.id {
            return Err("State belongs to a different Sega CD disc".into());
        }
        if h.pcm[10] > 7 || h.phase >= 48000 {
            return Err("Invalid Sega CD state".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
