//! The I/O chip: version register, the three 7-bit ports (two control
//! pads and the expansion port), their direction registers, and the
//! controllers plugged into them.
//!
//! Pads read through the TH line (port bit 6), driven by the console:
//! - 3-button: TH=1 reads `?1CBRLDU`, TH=0 reads `?0SA00DU` (active low).
//! - 6-button: counts the console's TH pulses. The third TH=0 read
//!   returns `?0SA0000` (the identification), the following TH=1 read
//!   `?1CBMXYZ`, the next TH=0 `?0SA1111`; after about 1.5 ms without a
//!   TH change the count starts over.

use aruan_snap::{Reader, Writer};

/// Pad buttons (set = pressed).
pub mod button {
    pub const UP: u16 = 1 << 0;
    pub const DOWN: u16 = 1 << 1;
    pub const LEFT: u16 = 1 << 2;
    pub const RIGHT: u16 = 1 << 3;
    pub const B: u16 = 1 << 4;
    pub const C: u16 = 1 << 5;
    pub const A: u16 = 1 << 6;
    pub const START: u16 = 1 << 7;
    pub const Z: u16 = 1 << 8;
    pub const Y: u16 = 1 << 9;
    pub const X: u16 = 1 << 10;
    pub const MODE: u16 = 1 << 11;
}

/// Master clocks after which a 6-button pad forgets its TH count
/// (about 1.5 ms).
const SIX_TIMEOUT: u64 = 80_000;

#[derive(Clone, Debug)]
pub struct Port {
    /// Data register (output latch).
    pub data: u8,
    /// Direction register: bits 0-6 set = output; bit 7 = TH interrupt.
    pub ctrl: u8,
    /// A pad is plugged in.
    pub connected: bool,
    pub six: bool,
    pub buttons: u16,
    /// TH falling edges seen (6-button sequence position).
    count: u8,
    th: bool,
    /// Master clock of the last TH change.
    th_at: u64,
}

impl Port {
    fn new(connected: bool) -> Port {
        Port {
            data: 0,
            ctrl: 0,
            connected,
            six: false,
            buttons: 0,
            count: 0,
            th: true,
            th_at: 0,
        }
    }

    /// The TH level: driven by the console when bit 6 is an output,
    /// pulled up otherwise.
    fn th_line(&self) -> bool {
        if self.ctrl & 0x40 != 0 {
            self.data & 0x40 != 0
        } else {
            true
        }
    }

    fn update_th(&mut self, now: u64) {
        let th = self.th_line();
        if self.six && now.saturating_sub(self.th_at) > SIX_TIMEOUT {
            self.count = 0;
        }
        if th != self.th {
            if !th {
                self.count = self.count.saturating_add(1);
            }
            self.th = th;
            self.th_at = now;
        }
    }

    /// What the pad drives on bits 0-5 (and TH as read back).
    fn pad_bits(&self) -> u8 {
        let b = self.buttons;
        let p = |m: u16| (b & m == 0) as u8;
        let (up, down, left, right) = (
            p(button::UP),
            p(button::DOWN),
            p(button::LEFT),
            p(button::RIGHT),
        );
        let (a, bb, c, st) = (p(button::A), p(button::B), p(button::C), p(button::START));
        let count = if self.six { self.count } else { 0 };
        if self.th {
            if count == 3 {
                let (x, y, z, m) = (p(button::X), p(button::Y), p(button::Z), p(button::MODE));
                0x40 | c << 5 | bb << 4 | m << 3 | x << 2 | y << 1 | z
            } else {
                0x40 | c << 5 | bb << 4 | right << 3 | left << 2 | down << 1 | up
            }
        } else {
            match count {
                3 => st << 5 | a << 4,
                4 => st << 5 | a << 4 | 0x0F,
                _ => st << 5 | a << 4 | down << 1 | up,
            }
        }
    }

    pub fn read(&mut self, now: u64) -> u8 {
        self.update_th(now);
        let input = if self.connected {
            self.pad_bits()
        } else {
            0x7F
        };
        let out = self.ctrl & 0x7F;
        (self.data & (out | 0x80)) | (input & !out & 0x7F)
    }

    pub fn write_data(&mut self, v: u8, now: u64) {
        self.update_th(now);
        self.data = v;
        self.update_th(now);
    }

    pub fn write_ctrl(&mut self, v: u8, now: u64) {
        self.update_th(now);
        self.ctrl = v;
        self.update_th(now);
    }

    fn save(&self, w: &mut Writer) {
        w.u8(self.data);
        w.u8(self.ctrl);
        w.u8(self.count);
        w.bool(self.th);
        w.u64(self.th_at);
    }

    fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        self.data = r.u8()?;
        self.ctrl = r.u8()?;
        self.count = r.u8()?;
        self.th = r.bool()?;
        self.th_at = r.u64()?;
        Ok(())
    }
}

pub struct Io {
    pub ports: [Port; 3],
    /// Version register bits 7-6: overseas, PAL.
    pub overseas: bool,
    pub pal: bool,
    /// Serial-interface registers of each port (stored, not wired).
    serial: [u8; 9],
}

impl Io {
    pub fn new() -> Io {
        let mut ports = [Port::new(true), Port::new(true), Port::new(false)];
        // The pads' power-on default; the host picks the model.
        for p in &mut ports {
            p.ctrl = 0;
            p.data = 0x7F;
        }
        Io {
            ports,
            overseas: true,
            pal: false,
            serial: [0; 9],
        }
    }

    pub fn reset(&mut self) {
        for p in &mut self.ports {
            p.ctrl = 0;
            p.data = 0x7F;
            p.count = 0;
            p.th = true;
        }
        self.serial = [0; 9];
    }

    /// Byte read at $A10000 + `reg` (odd addresses carry the registers).
    pub fn read(&mut self, reg: u32, now: u64) -> u8 {
        match (reg >> 1) & 0xF {
            // Version: no expansion unit (bit 5), version 0 = a console
            // without the trademark security system.
            0 => (self.overseas as u8) << 7 | (self.pal as u8) << 6 | 0x20,
            1 => self.ports[0].read(now),
            2 => self.ports[1].read(now),
            3 => self.ports[2].read(now),
            4 => self.ports[0].ctrl,
            5 => self.ports[1].ctrl,
            6 => self.ports[2].ctrl,
            i @ 7..=15 => self.serial[i as usize - 7],
            _ => 0,
        }
    }

    pub fn write(&mut self, reg: u32, v: u8, now: u64) {
        match (reg >> 1) & 0xF {
            1 => self.ports[0].write_data(v, now),
            2 => self.ports[1].write_data(v, now),
            3 => self.ports[2].write_data(v, now),
            4 => self.ports[0].write_ctrl(v, now),
            5 => self.ports[1].write_ctrl(v, now),
            6 => self.ports[2].write_ctrl(v, now),
            i @ 7..=15 => self.serial[i as usize - 7] = v,
            _ => {}
        }
    }

    pub fn save(&self, w: &mut Writer) {
        for p in &self.ports {
            p.save(w);
        }
        w.bytes(&self.serial);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        for p in &mut self.ports {
            p.load(r)?;
        }
        r.bytes_into(&mut self.serial)
    }
}

impl Default for Io {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Read the pad the way games do: write TH, read the port.
    fn read_th(p: &mut Port, th: bool, now: u64) -> u8 {
        p.write_data(if th { 0x40 } else { 0 }, now);
        p.read(now) & 0x7F
    }

    #[test]
    fn three_button_pad() {
        let mut p = Port::new(true);
        p.write_ctrl(0x40, 0);
        p.buttons = button::A | button::UP | button::C;
        assert_eq!(read_th(&mut p, true, 0), 0x40 | 0x10 | 0x0E); // C pressed (bit 5 low), U low
        assert_eq!(read_th(&mut p, false, 10), 0x20 | 0x02); // A low, START high, U low
        // A 3-button pad never identifies as six buttons.
        for i in 0..4 {
            read_th(&mut p, true, 20 + i);
            assert_ne!(read_th(&mut p, false, 30 + i) & 0x0F, 0);
        }
    }

    #[test]
    fn six_button_sequence_and_timeout() {
        let mut p = Port::new(true);
        p.six = true;
        p.write_data(0x40, 0);
        p.write_ctrl(0x40, 0);
        p.buttons = button::X | button::MODE;
        let mut t = 100;
        let mut step = |p: &mut Port, th| {
            t += 50;
            read_th(p, th, t)
        };
        assert_eq!(step(&mut p, true), 0x7F);
        assert_eq!(step(&mut p, false), 0x33);
        assert_eq!(step(&mut p, true), 0x7F);
        assert_eq!(step(&mut p, false), 0x33);
        assert_eq!(step(&mut p, true), 0x7F);
        assert_eq!(step(&mut p, false), 0x30, "identification: low nibble 0");
        assert_eq!(step(&mut p, true), 0x40 | 0x30 | 0x03, "MODE and X pressed");
        assert_eq!(step(&mut p, false), 0x3F);
        // After a pause the sequence restarts.
        assert_eq!(read_th(&mut p, true, 1_000_000), 0x7F);
        assert_eq!(read_th(&mut p, false, 1_000_050), 0x33);
    }

    #[test]
    fn output_bits_read_back_the_latch() {
        let mut p = Port::new(false);
        p.write_ctrl(0x0F, 0);
        p.write_data(0x05, 0);
        assert_eq!(p.read(0) & 0x7F, 0x70 | 0x05);
    }
}
