//! Sega 32X (Mega Drive 32X / Genesis 32X / Super 32X): the Mega Drive
//! (`crate::md`) with the 32X adapter on its cartridge port — two SH-2s
//! (`aruan_sh2::soc::Sh7604`, 23 MHz), 256 KiB of SDRAM, the 32X VDP
//! with its two frame buffers (`vdp`), PWM sound (`pwm`), and the
//! adapter's registers, communication ports, interrupts and DREQ FIFO
//! (`adapter`).
//!
//! No BIOS is needed: the adapter's 68000 vector ROM and both SH-2 boot
//! programs are our own (`boot`), written from the hardware manual's
//! description of the start-up. Sega's three boot ROMs can be supplied
//! instead (`Bios32x`); the cartridge's own initial program (the
//! "security" code every 32X game carries at $3F0) runs either way.
//!
//! Embedding: `Mars::load(path)` (or `load_with_bios`), then the same
//! loop as `MegaDrive` — `set_inputs`, `run_frame`, `framebuffer`,
//! `take_audio`, `save_state` / `load_state`, `nvram`.

pub mod adapter;
pub mod boot;
pub mod pwm;
pub mod vdp;

use std::path::Path;

use aruan_snap::{Reader, Writer};

use crate::md::{Cart, Inputs, MegaDrive, Region};
use adapter::Adapter;

const STATE_MAGIC: &[u8; 8] = b"AGMXST01";

/// Sega's three 32X boot ROMs (optional; never needed).
#[derive(Clone)]
pub struct Bios32x {
    /// `32X_G_BIOS.BIN`: the 68000 vector ROM, 256 bytes.
    pub m68k: Vec<u8>,
    /// `32X_M_BIOS.BIN`: the master SH-2's, 2 KiB.
    pub master: Vec<u8>,
    /// `32X_S_BIOS.BIN`: the slave SH-2's, 1 KiB.
    pub slave: Vec<u8>,
}

impl Bios32x {
    pub fn new(m68k: Vec<u8>, master: Vec<u8>, slave: Vec<u8>) -> Result<Bios32x, String> {
        let ok = |v: &[u8], n: usize| v.len() == n;
        if !ok(&m68k, 256) || !ok(&master, 2048) || !ok(&slave, 1024) {
            return Err(
                "32X boot ROMs must be 256 (68000), 2048 (master) and 1024 (slave) bytes".into(),
            );
        }
        Ok(Bios32x {
            m68k,
            master,
            slave,
        })
    }

    /// The three files by path.
    pub fn from_files(m68k: &Path, master: &Path, slave: &Path) -> Result<Bios32x, String> {
        let rd = |p: &Path| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()));
        Bios32x::new(rd(m68k)?, rd(master)?, rd(slave)?)
    }

    /// `32X_G_BIOS.BIN`, `32X_M_BIOS.BIN`, `32X_S_BIOS.BIN` from a folder
    /// (names matched without regard to case).
    pub fn from_dir(dir: &Path) -> Result<Bios32x, String> {
        let entries: Vec<_> = std::fs::read_dir(dir)
            .map_err(|e| format!("{}: {e}", dir.display()))?
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .collect();
        let find = |name: &str| {
            entries
                .iter()
                .find(|p| {
                    p.file_name()
                        .is_some_and(|f| f.to_string_lossy().eq_ignore_ascii_case(name))
                })
                .cloned()
                .ok_or_else(|| format!("{name} not found in {}", dir.display()))
        };
        Bios32x::from_files(
            &find("32X_G_BIOS.BIN")?,
            &find("32X_M_BIOS.BIN")?,
            &find("32X_S_BIOS.BIN")?,
        )
    }
}

/// True for a 32X cartridge image: "SEGA 32X" in the system field, or
/// the 32X user header ("MARS") at $3C0.
pub fn is_32x_image(rom: &[u8]) -> bool {
    rom.get(0x100..0x108) == Some(b"SEGA 32X") || rom.get(0x3C0..0x3C4) == Some(b"MARS")
}

/// A Mega Drive with a 32X.
pub struct Mars {
    pub md: MegaDrive,
    bios: Option<Bios32x>,
    out: Vec<u32>,
    out_w: usize,
    out_h: usize,
}

impl Mars {
    /// A 32X image (.32x / .bin) or a zip holding one; built-in boot.
    pub fn load(path: &Path) -> Result<Mars, String> {
        Self::load_with_bios(path, None)
    }

    /// Like `load`; with `bios`, Sega's boot ROMs run instead of the
    /// built-in start-up.
    pub fn load_with_bios(path: &Path, bios: Option<Bios32x>) -> Result<Mars, String> {
        Ok(Mars::new(Cart::load(path)?, None, bios))
    }

    /// `region` None = the header's preference.
    pub fn new(cart: Cart, region: Option<Region>, bios: Option<Bios32x>) -> Mars {
        let mut md = MegaDrive::new(cart, region);
        let pal = md.bus.vdp.pal;
        let images = bios
            .as_ref()
            .map(|b| (b.master.clone(), b.slave.clone(), b.m68k.clone()));
        md.bus.mars = Some(Box::new(Adapter::new(pal, images)));
        md.bus.vdp.mark_code0 = true;
        Mars {
            md,
            bios,
            out: vec![0; 320 * 224],
            out_w: 320,
            out_h: 224,
        }
    }

    /// Sega's boot ROMs are in use.
    pub fn uses_bios(&self) -> bool {
        self.bios.is_some()
    }

    pub fn adapter(&self) -> &Adapter {
        self.md.bus.mars.as_ref().expect("32X")
    }

    pub fn adapter_mut(&mut self) -> &mut Adapter {
        self.md.bus.mars.as_mut().expect("32X")
    }

    pub fn region(&self) -> Region {
        self.md.region()
    }

    /// Switch the console region (a power cycle; battery data kept).
    pub fn set_region(&mut self, region: Region) {
        if region == self.region() {
            return;
        }
        let nv = self.md.bus.cart.nvram();
        let six = [self.md.bus.io.ports[0].six, self.md.bus.io.ports[1].six];
        let mut rom = std::mem::take(&mut self.md.bus.cart.rom);
        rom.truncate(self.md.bus.cart.rom_len);
        let mut cart = Cart::new(rom).expect("the loaded image stays valid");
        if let Some(nv) = nv {
            cart.set_nvram(&nv);
        }
        *self = Mars::new(cart, Some(region), self.bios.take());
        for (p, s) in six.iter().enumerate() {
            self.md.set_six_button(p, *s);
        }
    }

    pub fn title(&self) -> &str {
        self.md.title()
    }

    pub fn refresh_rate(&self) -> f64 {
        self.md.refresh_rate()
    }

    pub fn set_inputs(&mut self, i: Inputs) {
        self.md.set_inputs(i);
    }

    pub fn set_six_button(&mut self, port: usize, six: bool) {
        self.md.set_six_button(port, six);
    }

    /// The reset button: the Mega Drive resets and both SH-2s get the
    /// VRES interrupt (the adapter stays enabled, as on the console).
    pub fn reset(&mut self) {
        self.md.reset();
        self.adapter_mut().vres();
    }

    /// Run one frame (to the next vertical blank) and composite the 32X
    /// picture with the Mega Drive's.
    pub fn run_frame(&mut self) {
        self.md.run_frame();
        let v = &self.md.bus.vdp;
        let a = self.md.bus.mars.as_ref().expect("32X");
        let (w, h) = a.s.vdp.compose(&v.out, v.out_w, v.out_h, &mut self.out);
        self.out_w = w;
        self.out_h = h;
    }

    /// The picture: 0x00RRGGBB; 320 x 224 / 240 while the 32X shows
    /// anything, else the Mega Drive's own size.
    pub fn framebuffer(&self) -> (&[u32], usize, usize) {
        (&self.out, self.out_w, self.out_h)
    }

    /// Interleaved stereo samples at `md::AUDIO_HZ` (Mega Drive sound
    /// and PWM mixed).
    pub fn take_audio(&mut self) -> Vec<i16> {
        self.md.take_audio()
    }

    pub fn frame_count(&self) -> u64 {
        self.md.frame_count()
    }

    pub fn nvram(&self) -> Option<Vec<u8>> {
        self.md.nvram()
    }

    pub fn set_nvram(&mut self, data: &[u8]) {
        self.md.set_nvram(data);
    }

    pub fn take_nvram_dirty(&mut self) -> bool {
        self.md.take_nvram_dirty()
    }

    pub fn set_ladder_effect(&mut self, on: bool) {
        self.md.set_ladder_effect(on);
    }

    /// A savestate; it carries the composited frame on screen.
    pub fn save_state(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.buf.extend_from_slice(STATE_MAGIC);
        w.bool(self.bios.is_some());
        w.bytes(&self.md.save_state());
        self.adapter().save(&mut w);
        w.u32(self.out_w as u32);
        w.u32(self.out_h as u32);
        w.u32s(&self.out);
        w.buf
    }

    /// Load a state; on a malformed one the machine is left as it was.
    pub fn load_state(&mut self, data: &[u8]) -> Result<(), String> {
        if data.len() < 8 || &data[..8] != STATE_MAGIC {
            return Err("not a 32X savestate".into());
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
        let _bios = r.bool()?;
        let md = r.bytes()?;
        self.md.load_state(&md)?;
        self.adapter_mut().load(&mut r)?;
        let w = r.u32()? as usize;
        let h = r.u32()? as usize;
        let out = r.u32s()?;
        if out.len() != w * h || w > 320 || h > 480 {
            return Err("savestate picture size mismatch".into());
        }
        self.out = out;
        self.out_w = w;
        self.out_h = h;
        let level = self.adapter().s.pwm.level;
        self.md.bus.audio.ext_level = level;
        self.md.bus.audio.ext_log.clear();
        Ok(())
    }

    pub fn debug_report(&self) -> String {
        self.md.debug_report() + &self.adapter().debug_report()
    }

    /// The Mega Drive's debug pictures plus the two frame buffers (as
    /// the current mode reads them) and the 32X palette.
    pub fn debug_views(&self) -> Vec<(&'static str, usize, usize, Vec<u32>)> {
        let mut v = self.md.debug_views();
        for p in v.iter_mut() {
            for px in p.3.iter_mut() {
                *px &= 0xFF_FFFF;
            }
        }
        let a = self.adapter();
        for (name, which) in [("fb0", 0), ("fb1", 1)] {
            let (w, h, px) = a.s.vdp.buffer_view(which);
            v.push((name, w, h, px));
        }
        let (w, h, px) = a.s.vdp.palette_view();
        v.push(("palette32x", w, h, px));
        v
    }
}

#[cfg(test)]
mod tests;
