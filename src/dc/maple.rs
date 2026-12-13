//! Maple bus: the DMA-driven command / response exchange with the
//! controller ports — a standard controller on each connected port and
//! a Visual Memory unit in its first expansion slot (port A only by
//! default).

use aruan_snap::{Reader, Result, Writer};

/// Controller buttons (pressed = set). Bit positions follow the
/// controller's own condition word (where a pressed button reads 0).
pub mod button {
    pub const C: u16 = 1 << 0;
    pub const B: u16 = 1 << 1;
    pub const A: u16 = 1 << 2;
    pub const START: u16 = 1 << 3;
    pub const UP: u16 = 1 << 4;
    pub const DOWN: u16 = 1 << 5;
    pub const LEFT: u16 = 1 << 6;
    pub const RIGHT: u16 = 1 << 7;
    pub const Z: u16 = 1 << 8;
    pub const Y: u16 = 1 << 9;
    pub const X: u16 = 1 << 10;
    pub const D: u16 = 1 << 11;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pad {
    pub buttons: u16,
    /// Triggers 0-255.
    pub lt: u8,
    pub rt: u8,
    /// Analog stick, 128 = centre.
    pub x: u8,
    pub y: u8,
}

impl Default for Pad {
    fn default() -> Self {
        Pad {
            buttons: 0,
            lt: 0,
            rt: 0,
            x: 128,
            y: 128,
        }
    }
}

const FUNC_CONTROLLER: u32 = 0x0100_0000;
pub const FUNC_MEMCARD: u32 = 0x0200_0000;
const FUNC_LCD: u32 = 0x0400_0000;
const FUNC_CLOCK: u32 = 0x0800_0000;

/// Blocks of 512 bytes in a Visual Memory unit.
pub const VMU_BLOCKS: usize = 256;
pub const VMU_SIZE: usize = VMU_BLOCKS * 512;

/// A freshly formatted Visual Memory image: root block 255, FAT 254,
/// a 13-block directory at 253-241, 200 user blocks.
pub fn formatted_vmu() -> Vec<u8> {
    let mut m = vec![0u8; VMU_SIZE];
    let root = 255 * 512;
    m[root..root + 16].fill(0x55);
    m[root + 16] = 1; // custom colour
    m[root + 17..root + 21].copy_from_slice(&[0x80, 0x40, 0xFF, 0xFF]);
    // Format time stamp (BCD): 1999-01-01 00:00:00.
    m[root + 0x30..root + 0x38].copy_from_slice(&[0x19, 0x99, 0x01, 0x01, 0x00, 0x00, 0x00, 0x05]);
    let put16 =
        |m: &mut Vec<u8>, at: usize, v: u16| m[at..at + 2].copy_from_slice(&v.to_le_bytes());
    put16(&mut m, root + 0x46, 254); // FAT location
    put16(&mut m, root + 0x48, 1); // FAT size
    put16(&mut m, root + 0x4A, 253); // directory location
    put16(&mut m, root + 0x4C, 13); // directory size
    put16(&mut m, root + 0x4E, 0); // icon shape
    put16(&mut m, root + 0x50, 200); // user blocks
    let fat = 254 * 512;
    for b in 0..VMU_BLOCKS {
        let v: u16 = match b {
            255 | 254 => 0xFFFA,
            242..=253 => b as u16 - 1,
            241 => 0xFFFA,
            _ => 0xFFFC,
        };
        put16(&mut m, fat + b * 2, v);
    }
    m
}


/// SH-4 clocks per 32-bit word on the 2 Mbit/s Maple bus.
pub const MAPLE_WORD_CLOCKS: u64 = 3200;
/// Bus time per frame beyond its words (start / end patterns and the
/// device's turnaround), in words.
const MAPLE_TURNAROUND_WORDS: u64 = 2;

pub struct Maple {
    pub(super) bridge: Option<super::jvs::Bridge>,
    pub pads: [Pad; 4],
    /// Ports with a controller.
    pub connected: [bool; 4],
    /// Visual Memory in slot 1 of each port.
    pub vmu: [Option<Vec<u8>>; 4],
    pub vmu_dirty: bool,
    /// Last LCD picture written to each VMU (48 x 32, 1 bit per dot).
    pub lcd: [Vec<u8>; 4],
    pub dmas: u64,
    /// Recent commands to expansion devices (debug).
    pub log: Vec<String>,
}

impl Default for Maple {
    fn default() -> Self {
        Self::new()
    }
}

fn put32<M: super::pvr::VramWrite + std::ops::Deref<Target = [u8]> + ?Sized>(ram: &mut M, a: u32, v: u32) {
    let i = a as usize & (ram.len() - 4);
    ram.put(i, &v.to_le_bytes());
}

fn get32(ram: &[u8], a: u32) -> u32 {
    let i = a as usize & (ram.len() - 4);
    u32::from_le_bytes(ram[i..i + 4].try_into().unwrap())
}

fn ascii(dst: &mut Vec<u32>, s: &str, len: usize) {
    let mut b: Vec<u8> = s.bytes().collect();
    b.resize(len, b' ');
    for c in b.chunks(4) {
        let mut w = [b' '; 4];
        w[..c.len()].copy_from_slice(c);
        dst.push(u32::from_le_bytes(w));
    }
}

impl Maple {
    pub fn new() -> Maple {
        Maple {
            bridge: None,
            pads: [Pad::default(); 4],
            connected: [true, true, false, false],
            vmu: [Some(formatted_vmu()), None, None, None],
            vmu_dirty: false,
            lcd: Default::default(),
            dmas: 0,
            log: Vec::new(),
        }
    }

    /// Run the DMA descriptor list at `start` (a RAM offset). RAM is the
    /// 16 MiB main memory; addresses are masked into it.
    ///
    /// Returns the SH-4 clocks the transfer takes on the bus: the Maple
    /// bus moves 2 Mbit/s, 16 us (3200 SH-4 clocks) per 32-bit word sent
    /// or received, plus a short turnaround per frame.
    pub fn dma<M>(&mut self, ram: &mut M, start: u32) -> u64
    where
        M: std::ops::Deref<Target = [u8]> + super::pvr::VramWrite,
    {
        self.dmas += 1;
        let mut words = 0u64;
        let mut p = start;
        for _ in 0..64 {
            let hdr = get32(&ram[..], p);
            let len = (hdr & 0xFF) + 1;
            let port = ((hdr >> 16) & 3) as usize;
            let last = hdr & 0x8000_0000 != 0;
            if hdr & 0x200 != 0 {
                // Light-gun mode: nothing is sent.
                if last {
                    break;
                }
                p += 4;
                continue;
            }
            let result = get32(&ram[..], p + 4);
            let frame: Vec<u32> = (0..len).map(|i| get32(&ram[..], p + 8 + i * 4)).collect();
            let resp = self.command(port, &frame);
            words += len as u64 + MAPLE_TURNAROUND_WORDS;
            match resp {
                Some(reply) => {
                    words += reply.len() as u64;
                    for (i, w) in reply.iter().enumerate() {
                        put32(ram, result + i as u32 * 4, *w);
                    }
                }
                None => put32(ram, result, 0xFFFF_FFFF),
            }
            p += 8 + len * 4;
            if last {
                break;
            }
        }
        words * MAPLE_WORD_CLOCKS
    }

    /// One frame to a device; the response frame (or None = no answer).
    fn command(&mut self, port: usize, frame: &[u32]) -> Option<Vec<u32>> {
        let hdr = frame[0];
        let cmd = hdr & 0xFF;
        let dest = (hdr >> 8) & 0xFF;
        let src = (hdr >> 16) & 0xFF;
        let data = &frame[1..];
        if let Some(io) = &mut self.bridge {
            if port != 0 { return None; }
            return io.command(cmd, src, dest, data, self.pads[0]);
        }
        let unit = dest & 0x3F;
        if unit & 0x1F != 0 && self.log.len() < 200 {
            let func = data.first().copied().unwrap_or(0);
            let arg = data.get(1).copied().unwrap_or(0);
            self.log.push(format!(
                "port {port} unit {unit:02X} cmd {cmd} func {func:08X} arg {arg:08X} len {}",
                data.len()
            ));
        }
        if !self.connected[port] {
            return None;
        }
        let has_vmu = self.vmu[port].is_some();
        let reply = |code: u32, from: u32, words: Vec<u32>| {
            let mut v = vec![code | src << 8 | from << 16 | (words.len() as u32) << 24];
            v.extend(words);
            Some(v)
        };
        if unit & 0x20 != 0 {
            // The controller.
            let me = (port as u32) << 6 | 0x20 | has_vmu as u32;
            match cmd {
                1 | 2 => {
                    // Functions, function data, then area code 0xFF,
                    // connector 0, product name (30), licence (60), power.
                    let mut w = vec![FUNC_CONTROLLER, 0xFE06_0F00, 0, 0];
                    let mut b: Vec<u8> = vec![0xFF, 0];
                    let mut name = b"Dreamcast Controller".to_vec();
                    name.resize(30, b' ');
                    b.extend(name);
                    let mut lic =
                        b"Produced By or Under License From SEGA ENTERPRISES,LTD.".to_vec();
                    lic.resize(60, b' ');
                    b.extend(lic);
                    b.extend_from_slice(&0x01AEu16.to_le_bytes());
                    b.extend_from_slice(&0x01F4u16.to_le_bytes());
                    for c in b.chunks(4) {
                        let mut x = [0u8; 4];
                        x[..c.len()].copy_from_slice(c);
                        w.push(u32::from_le_bytes(x));
                    }
                    if cmd == 2 {
                        ascii(
                            &mut w,
                            "Version 1.010,1998/09/28,315-6211-AB   ,Analog Module : The 4th Edition.5/8  +DF",
                            80,
                        );
                    }
                    reply(if cmd == 1 { 5 } else { 6 }, me, w)
                }
                3 | 4 => reply(7, me, vec![]),
                9 => {
                    let p = self.pads[port];
                    let b = !p.buttons as u32 & 0xFFFF;
                    let w1 = b | (p.rt as u32) << 16 | (p.lt as u32) << 24;
                    let w2 = p.x as u32 | (p.y as u32) << 8 | 0x80 << 16 | 0x80 << 24;
                    reply(8, me, vec![FUNC_CONTROLLER, w1, w2])
                }
                14 => reply(7, me, vec![]),
                _ => reply(0xFD, me, vec![]),
            }
        } else if unit & 1 != 0 && has_vmu {
            let me = (port as u32) << 6 | 1;
            let func = data.first().copied().unwrap_or(0);
            match cmd {
                1 | 2 => {
                    let mut w = vec![
                        FUNC_MEMCARD | FUNC_LCD | FUNC_CLOCK,
                        0x403F_7E7E,
                        0x0010_0500,
                        0x0041_0F00,
                    ];
                    let mut b: Vec<u8> = vec![0xFF, 0];
                    let mut name = b"Visual Memory".to_vec();
                    name.resize(30, b' ');
                    b.extend(name);
                    let mut lic =
                        b"Produced By or Under License From SEGA ENTERPRISES,LTD.".to_vec();
                    lic.resize(60, b' ');
                    b.extend(lic);
                    b.extend_from_slice(&0x007Cu16.to_le_bytes());
                    b.extend_from_slice(&0x0082u16.to_le_bytes());
                    for c in b.chunks(4) {
                        let mut x = [0u8; 4];
                        x[..c.len()].copy_from_slice(c);
                        w.push(u32::from_le_bytes(x));
                    }
                    if cmd == 2 {
                        ascii(
                            &mut w,
                            "Version 1.005,1999/04/15,315-6208-03,SEGA Visual Memory System BIOS",
                            80,
                        );
                    }
                    reply(if cmd == 1 { 5 } else { 6 }, me, w)
                }
                3 | 4 => reply(7, me, vec![]),
                9 => {
                    if func == FUNC_CLOCK {
                        // A fixed date: 2000-01-01 00:00:00.
                        return reply(
                            8,
                            me,
                            vec![FUNC_CLOCK, 0x0107_D000, 0x0000_0000, 0x0000_0006],
                        );
                    }
                    reply(8, me, vec![func, 0])
                }
                10 => {
                    // Media information, twelve 16-bit fields: last
                    // block, partition, system (root) block, FAT block,
                    // FAT blocks, directory block, directory blocks,
                    // icon, user blocks, reserved, save area...
                    let h = |a: u16, b: u16| a as u32 | (b as u32) << 16;
                    reply(
                        8,
                        me,
                        vec![
                            FUNC_MEMCARD,
                            h(255, 0),
                            h(255, 254),
                            h(1, 253),
                            h(13, 0),
                            h(200, 0),
                            h(31, 0),
                        ],
                    )
                }
                11 => {
                    let addr = data.get(1).copied().unwrap_or(0);
                    let block = (addr.swap_bytes() & 0xFFFF) as usize;
                    let m = self.vmu[port].as_ref().unwrap();
                    if block >= VMU_BLOCKS {
                        return reply(0xFB, me, vec![FUNC_MEMCARD, 4]);
                    }
                    let mut w = vec![FUNC_MEMCARD, addr];
                    for c in m[block * 512..block * 512 + 512].chunks(4) {
                        w.push(u32::from_le_bytes(c.try_into().unwrap()));
                    }
                    reply(8, me, w)
                }
                12 => {
                    let addr = data.get(1).copied().unwrap_or(0);
                    let a = addr.swap_bytes();
                    let block = (a & 0xFFFF) as usize;
                    let phase = ((a >> 16) & 0xFF) as usize;
                    if func == FUNC_LCD {
                        let mut pic = Vec::new();
                        for w in &data[2..] {
                            pic.extend_from_slice(&w.to_le_bytes());
                        }
                        self.lcd[port] = pic;
                        return reply(7, me, vec![]);
                    }
                    if block >= VMU_BLOCKS || phase > 3 {
                        return reply(0xFB, me, vec![FUNC_MEMCARD, 4]);
                    }
                    let m = self.vmu[port].as_mut().unwrap();
                    let mut at = block * 512 + phase * 128;
                    for w in &data[2..] {
                        if at + 4 > (block + 1) * 512 {
                            break;
                        }
                        m[at..at + 4].copy_from_slice(&w.to_le_bytes());
                        at += 4;
                    }
                    self.vmu_dirty = true;
                    reply(7, me, vec![])
                }
                13 => reply(7, me, vec![]),
                14 => reply(7, me, vec![]),
                _ => reply(0xFD, me, vec![]),
            }
        } else {
            None
        }
    }

    pub fn save(&self, w: &mut Writer) {
        if let Some(io) = &self.bridge { io.save(w); }
        for v in &self.vmu {
            w.bool(v.is_some());
            if let Some(m) = v {
                w.bytes(m);
            }
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        if let Some(io) = &mut self.bridge { io.load(r)?; }
        for v in self.vmu.iter_mut() {
            *v = if r.bool()? {
                Some(r.bytes()?.to_vec())
            } else {
                None
            };
        }
        Ok(())
    }
}
