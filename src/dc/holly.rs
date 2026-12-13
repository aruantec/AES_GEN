//! The system ASIC's interrupt block: three status words (normal,
//! external, error) and their masks for the three interrupt levels it
//! drives into the SH-4's IRL inputs.

use aruan_snap::{Reader, Result, Writer};

/// Normal interrupt bits (ISTNRM).
pub mod nrm {
    pub const RENDER_VIDEO: u32 = 1 << 0;
    pub const RENDER_ISP: u32 = 1 << 1;
    pub const RENDER_TSP: u32 = 1 << 2;
    pub const VBLANK_IN: u32 = 1 << 3;
    pub const VBLANK_OUT: u32 = 1 << 4;
    pub const HBLANK: u32 = 1 << 5;
    pub const YUV_DONE: u32 = 1 << 6;
    pub const OPAQUE_DONE: u32 = 1 << 7;
    pub const OPAQUE_MOD_DONE: u32 = 1 << 8;
    pub const TRANS_DONE: u32 = 1 << 9;
    pub const TRANS_MOD_DONE: u32 = 1 << 10;
    pub const PVR_DMA: u32 = 1 << 11;
    pub const MAPLE_DMA: u32 = 1 << 12;
    pub const MAPLE_VBLANK: u32 = 1 << 13;
    pub const GD_DMA: u32 = 1 << 14;
    pub const AICA_DMA: u32 = 1 << 15;
    pub const EXT1_DMA: u32 = 1 << 16;
    pub const EXT2_DMA: u32 = 1 << 17;
    pub const DEV_DMA: u32 = 1 << 18;
    pub const CH2_DMA: u32 = 1 << 19;
    pub const SORT_DMA: u32 = 1 << 20;
    pub const PUNCH_DONE: u32 = 1 << 21;
}

/// External interrupt bits (ISTEXT): level signals from the devices.
pub mod ext {
    pub const GDROM: u32 = 1 << 0;
    pub const AICA: u32 = 1 << 1;
}

#[derive(Clone, Default)]
pub struct Intc {
    pub nrm: u32,
    pub ext: u32,
    pub err: u32,
    /// Masks per level (index 0 = level 2, 1 = level 4, 2 = level 6),
    /// each [normal, external, error].
    pub mask: [[u32; 3]; 3],
}

impl Intc {
    pub fn raise(&mut self, bits: u32) {
        self.nrm |= bits;
    }

    /// ISTNRM as read: bits 31 / 30 summarize the error / external words.
    pub fn read_nrm(&self) -> u32 {
        self.nrm | ((self.ext != 0) as u32) << 30 | ((self.err != 0) as u32) << 31
    }

    /// The IRL value for the SH-4 (9 / 11 / 13 for levels 6 / 4 / 2;
    /// 15 = nothing pending).
    pub fn irl(&self) -> u8 {
        let hit = |l: usize| {
            let m = &self.mask[l];
            self.nrm & m[0] != 0 || self.ext & m[1] != 0 || self.err & m[2] != 0
        };
        if hit(2) {
            9
        } else if hit(1) {
            11
        } else if hit(0) {
            13
        } else {
            15
        }
    }

    pub fn read(&self, off: u32) -> u32 {
        match off {
            0x00 => self.read_nrm(),
            0x04 => self.ext,
            0x08 => self.err,
            0x10..=0x38 => {
                let l = ((off - 0x10) / 0x10) as usize;
                let k = ((off & 0xF) / 4) as usize;
                if l < 3 && k < 3 { self.mask[l][k] } else { 0 }
            }
            _ => 0,
        }
    }

    pub fn write(&mut self, off: u32, v: u32) {
        match off {
            0x00 => self.nrm &= !v,
            0x08 => self.err &= !v,
            0x10..=0x38 => {
                let l = ((off - 0x10) / 0x10) as usize;
                let k = ((off & 0xF) / 4) as usize;
                if l < 3 && k < 3 {
                    self.mask[l][k] = v;
                }
            }
            _ => {}
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32(self.nrm);
        w.u32(self.ext);
        w.u32(self.err);
        for l in &self.mask {
            w.u32s(l);
        }
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<()> {
        self.nrm = r.u32()?;
        self.ext = r.u32()?;
        self.err = r.u32()?;
        for l in self.mask.iter_mut() {
            let v = r.u32s()?;
            if v.len() != 3 {
                return Err("interrupt masks".into());
            }
            l.copy_from_slice(&v);
        }
        Ok(())
    }
}
