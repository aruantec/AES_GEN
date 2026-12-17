//! The TA's YUV converter: 16 x 16 macroblocks of YUV 4:2:0 (U 8x8,
//! V 8x8, then the four 8x8 Y blocks) or 4:2:2 fed to 0x10800000 become
//! a scan-order YUV 4:2:2 texture at TA_YUV_TEX_BASE (two texels per
//! 32 bits: U, Y0, V, Y1), macroblocks left to right, top to bottom.

use super::regs::{TA_YUV_TEX_BASE, TA_YUV_TEX_CNT, TA_YUV_TEX_CTRL};
use super::{Pvr, VramWrite};

#[derive(Default)]
pub struct Yuv {
    buf: Vec<u8>,
    /// Macroblocks converted since TA_YUV_TEX_BASE was set.
    pub count: u32,
}

impl Yuv {
    /// Restart (TA_YUV_TEX_BASE written).
    pub fn restart(&mut self) {
        self.buf.clear();
        self.count = 0;
    }

    /// 32 bits of input; true when the last macroblock of the frame was
    /// converted (the converter's end interrupt).
    pub fn write(&mut self, pvr: &mut Pvr, vram: &mut super::Vram, v: u32) -> bool {
        self.buf.extend_from_slice(&v.to_le_bytes());
        let ctrl = pvr.get(TA_YUV_TEX_CTRL);
        let is422 = ctrl & (1 << 24) != 0;
        let need = if is422 { 512 } else { 384 };
        if self.buf.len() < need {
            return false;
        }
        let mbw = (ctrl & 0x3F) + 1;
        let mbh = ((ctrl >> 8) & 0x3F) + 1;
        let (mx, my) = (self.count % mbw, (self.count / mbw) % mbh);
        let width = mbw * 16;
        let base = pvr.get(TA_YUV_TEX_BASE) & vram.mask();
        let blk: Vec<u8> = self.buf.drain(..need).collect();
        for y in 0..16u32 {
            for x in (0..16u32).step_by(2) {
                let (u, v, y0, y1) = if is422 {
                    // Rows of U Y V Y already.
                    let i = (y * 32 + x * 2) as usize;
                    (blk[i], blk[i + 2], blk[i + 1], blk[i + 3])
                } else {
                    let c = ((y / 2) * 8 + x / 2) as usize;
                    let yb = |xx: u32| {
                        let b = (yy_block(xx, y)) as usize;
                        blk[128 + b * 64 + ((y % 8) * 8 + xx % 8) as usize]
                    };
                    (blk[c], blk[64 + c], yb(x), yb(x + 1))
                };
                let px = mx * 16 + x;
                let py = my * 16 + y;
                let a = (base + (py * width + px) * 2) & vram.mask();
                let w = u as u32 | (y0 as u32) << 8 | (v as u32) << 16 | (y1 as u32) << 24;
                let i = (a & !3) as usize;
                super::VramWrite::put(vram, i, &w.to_le_bytes());
            }
        }
        self.count += 1;
        pvr.set(TA_YUV_TEX_CNT, self.count);
        self.count % (mbw * mbh) == 0
    }
}

/// Which of the four 8 x 8 Y blocks holds (x, y) of the macroblock.
fn yy_block(x: u32, y: u32) -> u32 {
    (y / 8) * 2 + x / 8
}
