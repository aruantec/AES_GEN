//! Sega Mega Drive / Genesis: 68000 (`aruan_m68k`) and Z80 (`aruan_z80`)
//! on one master clock, the VDP (`vdp`), YM2612 + PSG sound (`audio`),
//! the I/O chip with 3- and 6-button pads (`io`), and cartridges with
//! battery RAM, serial EEPROM and the 512 KiB page mapper (`cart`).
//!
//! The console modelled is a first model without the trademark security
//! system (version register 0): games run without writing "SEGA" to
//! $A14000, and writing it changes nothing.

pub mod audio;
pub mod bus;
pub mod cart;
pub mod eeprom;
pub mod io;
pub mod psg;
pub mod vdp;
pub mod ym2612;

use std::path::Path;

use aruan_m68k::M68000;
use aruan_snap::{Reader, Writer};

pub use audio::AUDIO_HZ;
use bus::Bus;
pub use cart::{Cart, Region};
pub use io::button;

/// Master clock, NTSC consoles.
pub const MCLK_NTSC: f64 = 53_693_175.0;
/// Master clock, PAL consoles.
pub const MCLK_PAL: f64 = 53_203_424.0;

const STATE_MAGIC: &[u8; 8] = b"AGMDST01";

/// Controller state for both ports: `button::*` bits held.
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    pub pads: [u16; 2],
}

pub struct MegaDrive {
    pub cpu: M68000,
    pub bus: Bus,
    region: Region,
    frames: u64,
}

impl MegaDrive {
    /// An image (.md / .gen / .bin / .smd) or a zip holding one; the
    /// region comes from the header.
    pub fn load(path: &Path) -> Result<MegaDrive, String> {
        Ok(MegaDrive::new(Cart::load(path)?, None))
    }

    /// Like `load`, with the console region chosen by the host.
    pub fn load_with_region(path: &Path, region: Region) -> Result<MegaDrive, String> {
        Ok(MegaDrive::new(Cart::load(path)?, Some(region)))
    }

    /// `region` None = the header's preference (Americas first, then
    /// Japan, then Europe; Americas when the header lists none).
    pub fn new(cart: Cart, region: Option<Region>) -> MegaDrive {
        let region = region.unwrap_or_else(|| {
            let r = cart.header.regions();
            if r.contains(&Region::Usa) {
                Region::Usa
            } else {
                r.first().copied().unwrap_or(Region::Usa)
            }
        });
        let pal = region == Region::Europe;
        let mclk = if pal { MCLK_PAL } else { MCLK_NTSC };
        let mut md = MegaDrive {
            cpu: M68000::new(),
            bus: Bus::new(cart, pal, mclk),
            region,
            frames: 0,
        };
        md.bus.io.pal = pal;
        md.bus.io.overseas = region != Region::Japan;
        md.cpu.reset(&mut md.bus);
        md
    }

    pub fn region(&self) -> Region {
        self.region
    }

    /// Switch the console region (a power cycle; battery data kept).
    pub fn set_region(&mut self, region: Region) {
        if region == self.region {
            return;
        }
        let nv = self.bus.cart.nvram();
        let six = [self.bus.io.ports[0].six, self.bus.io.ports[1].six];
        let rom = std::mem::take(&mut self.bus.cart.rom);
        let len = self.bus.cart.rom_len;
        let mut rom = rom;
        rom.truncate(len);
        let mut cart = Cart::new(rom).expect("the loaded image stays valid");
        if let Some(nv) = nv {
            cart.set_nvram(&nv);
        }
        *self = MegaDrive::new(cart, Some(region));
        for (p, s) in six.iter().enumerate() {
            self.bus.io.ports[p].six = *s;
        }
    }

    pub fn title(&self) -> &str {
        self.bus.cart.header.title()
    }

    /// Frames per second of the selected region.
    pub fn refresh_rate(&self) -> f64 {
        let mclk = if self.bus.vdp.pal {
            MCLK_PAL
        } else {
            MCLK_NTSC
        };
        mclk / (vdp::LINE_MCLK as f64 * self.bus.vdp.total_lines() as f64)
    }

    pub fn set_inputs(&mut self, i: Inputs) {
        for (p, b) in i.pads.iter().enumerate() {
            self.bus.io.ports[p].buttons = *b;
        }
    }

    /// Plug a 6-button pad (true) or a 3-button pad into `port` (0, 1).
    pub fn set_six_button(&mut self, port: usize, six: bool) {
        if let Some(p) = self.bus.io.ports.get_mut(port) {
            p.six = six;
        }
    }

    /// The reset button: the 68000 restarts, the Z80 and the YM2612 are
    /// held in reset again; memories keep their contents.
    pub fn reset(&mut self) {
        self.bus.sync_all();
        self.bus.z80_busreq = false;
        self.bus.z80_reset = true;
        if let Some(z) = self.bus.z80.as_mut() {
            z.reset();
        }
        self.bus.audio.ym.reset();
        self.bus.io.reset();
        self.bus.cart.reset();
        self.bus.vdp.reset();
        self.cpu.reset(&mut self.bus);
    }

    /// Run until the next vertical blank starts (one frame).
    pub fn run_frame(&mut self) {
        let b = &mut self.bus;
        b.vdp.frame_done = false;
        while !b.vdp.frame_done {
            let target = b.vdp.next_event();
            while b.cpu_time < target {
                self.cpu.irq_level = b.vdp.irq_level();
                if matches!(self.cpu.pc, 0x298 | 0x344)
                    && self.cpu.irq_level <= self.cpu.int_mask()
                    && let Some(cd) = &mut b.cd
                {
                    if self.cpu.pc == 0x298 {
                        cd.read_pads(&mut b.ram, &b.io);
                    } else {
                        cd.exchange(&mut b.ram);
                    }
                }
                b.begin_instruction();
                let c = self.cpu.step(b);
                b.cpu_time += c as u64 * 7 + b.stall;
                if b.vdp.frame_done {
                    break;
                }
            }
            let t = b.cpu_time;
            b.vdp_run(t);
            b.z80_sync(t);
            b.mars_sync(t);
            if let Some(cd) = &mut b.cd { cd.run(t); }
            b.audio.run_until(t);
        }
        self.frames += 1;
    }

    /// Execute one 68000 instruction and bring the rest of the system
    /// up to it (debugging).
    pub fn step_instruction(&mut self) {
        let b = &mut self.bus;
        self.cpu.irq_level = b.vdp.irq_level();
        b.begin_instruction();
        let c = self.cpu.step(b);
        b.cpu_time += c as u64 * 7 + b.stall;
        b.sync_all();
    }

    /// The picture: 0x00RRGGBB, 256 or 320 wide, 224 or 240 lines
    /// (448 / 480 in interlace mode 2).
    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        let v = &self.bus.vdp;
        (&v.out, v.out_w, v.out_h)
    }

    /// Interleaved stereo samples at `AUDIO_HZ` since the last call.
    pub fn take_audio(&mut self) -> Vec<i16> {
        let mut out = Vec::new();
        self.bus.audio.take(&mut out);
        out
    }

    pub fn frame_count(&self) -> u64 {
        self.frames
    }

    /// Battery data (SRAM or EEPROM contents), None without any.
    pub fn nvram(&self) -> Option<Vec<u8>> {
        self.bus.cart.nvram()
    }

    pub fn set_nvram(&mut self, data: &[u8]) {
        self.bus.cart.set_nvram(data);
    }

    /// Battery data changed since the last call (for periodic flushes).
    pub fn take_nvram_dirty(&mut self) -> bool {
        std::mem::take(&mut self.bus.cart.dirty)
    }

    /// Model the discrete YM2612's crossover distortion (on by default,
    /// as on the first console models).
    pub fn set_ladder_effect(&mut self, on: bool) {
        self.bus.audio.ym.ladder = on;
    }

    pub fn save_state(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.buf.extend_from_slice(if self.bus.cd.is_some() { b"AGCDST01" } else { STATE_MAGIC });
        w.u64(self.frames);
        w.u8(self.region as u8);
        self.cpu.save(&mut w);
        self.bus.save(&mut w);
        w.buf
    }

    /// Load a state; on a malformed one the machine is left as it was.
    pub fn load_state(&mut self, data: &[u8]) -> Result<(), String> {
        if data.len() < 8 || &data[..8] != if self.bus.cd.is_some() { b"AGCDST01" } else { STATE_MAGIC } {
            return Err("not a Mega Drive savestate".into());
        }
        let backup = self.save_state();
        let res = self.load_inner(&data[8..]);
        if res.is_err() {
            let _ = self.load_inner(&backup[8..]);
        }
        res
    }

    fn load_inner(&mut self, data: &[u8]) -> Result<(), String> {
        let mut r = Reader::new(data);
        self.frames = r.u64()?;
        let region = r.u8()?;
        if region != self.region as u8 {
            return Err("savestate is from another console region".into());
        }
        self.cpu.load(&mut r)?;
        self.bus.load(&mut r)
    }

    pub fn debug_report(&self) -> String {
        let c = &self.cpu;
        let b = &self.bus;
        let v = &b.vdp;
        let h = &b.cart.header;
        let mut s = format!(
            "Mega Drive \"{}\" serial {} region {:?} ({}) rom {} KiB sram {} eeprom {} mapper {}\n",
            h.title(),
            h.serial,
            self.region,
            h.region,
            b.cart.rom_len / 1024,
            b.cart
                .sram
                .as_ref()
                .map(|s| format!("{:06X}-{:06X} {:?}", s.start, s.end, s.lanes))
                .unwrap_or("-".into()),
            b.cart.eeprom.is_some(),
            b.cart.banks.map(|k| format!("{k:?}")).unwrap_or("-".into()),
        );
        s += &format!(
            "68000 pc {:06X} sr {:04X} ssp {:08X} usp {:08X} stopped {} halted {} | frame {}\n",
            c.pc,
            c.sr,
            c.ssp(),
            c.usp(),
            c.stopped,
            c.halted,
            self.frames
        );
        s += &format!("  d {:08X?}\n  a {:08X?}\n", c.d, c.a);
        if let Some(z) = &b.z80 {
            s += &format!(
                "Z80 pc {:04X} sp {:04X} af {:04X} bc {:04X} de {:04X} hl {:04X} im {} iff {} halted {} | busreq {} reset {} bank {:06X}\n",
                z.pc,
                z.sp,
                z.af(),
                z.bc(),
                z.de(),
                z.hl(),
                z.im,
                z.iff1,
                z.halted,
                b.z80_busreq,
                b.z80_reset,
                b.z80_bank << 15
            );
        }
        s += &format!(
            "VDP line {} {}x{} {} {} im2 {} display {} dma {:?} vint {} hint {} | regs",
            v.line,
            v.width(),
            v.active_lines(),
            if v.pal { "PAL" } else { "NTSC" },
            if v.h40() { "H40" } else { "H32" },
            v.im2(),
            v.display_on(),
            v.dma,
            v.vint_pending,
            v.hint_pending
        );
        for (i, r) in v.reg.iter().enumerate() {
            if i % 8 == 0 {
                s += "\n ";
            }
            s += &format!(" {i:02}:{r:02X}");
        }
        s += &format!(
            "\n  vram used {} bytes, cram used {}, vsram {:03X} {:03X} | data writes {} dma words {} fill bytes {}\n",
            v.vram.iter().filter(|&&x| x != 0).count(),
            v.cram.iter().filter(|&&x| x != 0).count(),
            v.vsram[0],
            v.vsram[1],
            v.stats[0],
            v.stats[1],
            v.stats[2]
        );
        s += &b.audio.ym.debug_report();
        s += &b.audio.psg.debug_report();
        for (i, p) in b.io.ports.iter().enumerate() {
            s += &format!(
                "port {} data {:02X} ctrl {:02X} six {}  ",
                i + 1,
                p.data,
                p.ctrl,
                p.six
            );
        }
        s + "\n"
    }

    /// Debug pictures: planes A, B and the window, the sprite plane, the
    /// tiles in palette 0 and the palette.
    pub fn debug_views(&self) -> Vec<(&'static str, usize, usize, Vec<u32>)> {
        let v = &self.bus.vdp;
        let mut out = Vec::new();
        for (name, which) in [("plane_a", 0), ("plane_b", 1), ("window", 2)] {
            let (w, h, px) = v.plane_view(which);
            out.push((name, w, h, px));
        }
        let (w, h, px) = v.sprite_view();
        out.push(("sprites", w, h, px));
        let (w, h, px) = v.tiles_view(0);
        out.push(("tiles", w, h, px));
        let (w, h, px) = v.palette_view();
        out.push(("palette", w, h, px));
        out
    }
}
