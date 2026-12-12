//! Serial EEPROM on the cartridge: a two-wire (I2C-style) X24C01, 128
//! bytes, in its single-byte addressing mode — after a start condition
//! the first byte carries the 7-bit word address and the read/write bit.
//!
//! Sega's wiring (what the header's "RA" $E840 declares): one byte
//! register at $200001, bit 0 = SDA (data), bit 1 = SCL (clock); reads
//! return SDA in bit 0. Other boards wire the lines elsewhere; `Eeprom`
//! keeps the line positions as fields so they can be set up per board.

use aruan_snap::{Reader, Writer};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// Waiting for a start condition.
    Idle,
    /// Shifting in the address/command byte.
    Command,
    /// Shifting in a data byte to write.
    Write,
    /// Shifting out a data byte.
    Read,
}

#[derive(Clone, Debug)]
pub struct Eeprom {
    pub mem: Vec<u8>,
    /// Byte address of the register the lines sit on.
    base: u32,
    sda_bit: u8,
    scl_bit: u8,
    sda_out_bit: u8,
    // Line state (as last driven by the console).
    sda: bool,
    scl: bool,
    phase: Phase,
    /// Bits shifted so far in the current byte (0..=8; 8 = ack cycle).
    bit: u8,
    shift: u8,
    addr: u8,
    /// What the chip drives on SDA (true = released / 1).
    out: bool,
}

impl Eeprom {
    /// Sega's board: SDA bit 0, SCL bit 1, at `base` (normally $200001).
    pub fn sega(base: u32) -> Eeprom {
        Eeprom {
            mem: vec![0xFF; 128],
            base: base | 1,
            sda_bit: 0,
            scl_bit: 1,
            sda_out_bit: 0,
            sda: true,
            scl: true,
            phase: Phase::Idle,
            bit: 0,
            shift: 0,
            addr: 0,
            out: true,
        }
    }

    #[inline]
    pub fn covers(&self, addr: u32) -> bool {
        addr | 1 == self.base
    }

    pub fn reset_lines(&mut self) {
        self.sda = true;
        self.scl = true;
        self.phase = Phase::Idle;
        self.out = true;
    }

    pub fn read(&self, addr: u32) -> u8 {
        if addr != self.base {
            return 0;
        }
        // The console sees the wire: low if either side pulls it low.
        let line = self.out && self.sda;
        (line as u8) << self.sda_out_bit
    }

    /// Returns true when the memory contents changed.
    pub fn write(&mut self, addr: u32, v: u8) -> bool {
        if addr != self.base {
            return false;
        }
        let sda = v >> self.sda_bit & 1 != 0;
        let scl = v >> self.scl_bit & 1 != 0;
        let mut changed = false;
        if self.scl && scl {
            // Data changing while the clock is high: start / stop.
            if self.sda && !sda {
                self.phase = Phase::Command;
                self.bit = 0;
                self.shift = 0;
                self.out = true;
            } else if !self.sda && sda {
                self.phase = Phase::Idle;
                self.out = true;
            }
        } else if !self.scl && scl {
            changed = self.rise(sda);
        } else if self.scl && !scl {
            self.fall();
        }
        self.sda = sda;
        self.scl = scl;
        changed
    }

    /// Clock rising edge: the receiver samples SDA.
    fn rise(&mut self, sda: bool) -> bool {
        match self.phase {
            Phase::Idle => false,
            Phase::Command | Phase::Write => {
                if self.bit < 8 {
                    self.shift = self.shift << 1 | sda as u8;
                    self.bit += 1;
                }
                false
            }
            Phase::Read => {
                // The console's acknowledge: released (1) = no more bytes.
                if self.bit == 10 && sda {
                    self.phase = Phase::Idle;
                    self.out = true;
                }
                false
            }
        }
    }

    /// Clock falling edge: the chip changes what it drives.
    fn fall(&mut self) -> bool {
        match self.phase {
            Phase::Idle => {
                self.out = true;
                false
            }
            Phase::Command => {
                if self.bit == 8 {
                    // Byte complete: acknowledge it.
                    self.addr = self.shift >> 1 & 0x7F;
                    let read = self.shift & 1 != 0;
                    self.out = false;
                    self.bit = 9;
                    self.phase = if read { Phase::Read } else { Phase::Write };
                } else {
                    self.out = true;
                }
                false
            }
            Phase::Write => {
                if self.bit == 9 {
                    // Ack cycle over: start the next byte.
                    self.out = true;
                    self.bit = 0;
                    self.shift = 0;
                    false
                } else if self.bit == 8 {
                    let i = self.addr as usize & 0x7F;
                    let changed = self.mem[i] != self.shift;
                    self.mem[i] = self.shift;
                    // Page writes wrap within a 4-byte page.
                    self.addr = (self.addr & !3) | (self.addr + 1) & 3;
                    self.out = false;
                    self.bit = 9;
                    changed
                } else {
                    false
                }
            }
            Phase::Read => {
                match self.bit {
                    // After the command's ack, or after the console acked
                    // a byte: drive the first bit of the next one.
                    9 | 10 => {
                        if self.bit == 10 {
                            self.addr = (self.addr + 1) & 0x7F;
                        }
                        self.shift = self.mem[self.addr as usize & 0x7F];
                        self.bit = 0;
                    }
                    // Byte done: release SDA for the console's ack.
                    8 => {
                        self.out = true;
                        self.bit = 10;
                        return false;
                    }
                    _ => {}
                }
                self.out = self.shift & 0x80 != 0;
                self.shift <<= 1;
                self.bit += 1;
                false
            }
        }
    }

    pub fn save(&self, w: &mut Writer) {
        w.bytes(&self.mem);
        w.bool(self.sda);
        w.bool(self.scl);
        w.u8(self.phase as u8);
        w.u8(self.bit);
        w.u8(self.shift);
        w.u8(self.addr);
        w.bool(self.out);
    }

    pub fn load(&mut self, r: &mut Reader) -> Result<(), String> {
        r.bytes_into(&mut self.mem)?;
        self.sda = r.bool()?;
        self.scl = r.bool()?;
        self.phase = match r.u8()? {
            0 => Phase::Idle,
            1 => Phase::Command,
            2 => Phase::Write,
            _ => Phase::Read,
        };
        self.bit = r.u8()?;
        self.shift = r.u8()?;
        self.addr = r.u8()?;
        self.out = r.bool()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Drive the two lines like a game's bit-banging routine.
    struct Host<'a>(&'a mut Eeprom);

    impl Host<'_> {
        fn set(&mut self, sda: bool, scl: bool) {
            self.0.write(0x20_0001, sda as u8 | (scl as u8) << 1);
        }
        fn start(&mut self) {
            self.set(true, true);
            self.set(false, true);
            self.set(false, false);
        }
        fn stop(&mut self) {
            self.set(false, false);
            self.set(false, true);
            self.set(true, true);
        }
        /// Send a byte; returns the chip's acknowledge (true = acked).
        fn send(&mut self, b: u8) -> bool {
            for i in (0..8).rev() {
                let d = b >> i & 1 != 0;
                self.set(d, false);
                self.set(d, true);
                self.set(d, false);
            }
            self.set(true, false);
            self.set(true, true);
            let ack = self.0.read(0x20_0001) & 1 == 0;
            self.set(true, false);
            ack
        }
        fn recv(&mut self, more: bool) -> u8 {
            let mut v = 0;
            for _ in 0..8 {
                self.set(true, false);
                self.set(true, true);
                v = v << 1 | (self.0.read(0x20_0001) & 1);
                self.set(true, false);
            }
            self.set(!more, false);
            self.set(!more, true);
            self.set(!more, false);
            v
        }
    }

    #[test]
    fn write_then_read_back() {
        let mut e = Eeprom::sega(0x20_0001);
        let mut h = Host(&mut e);
        h.start();
        assert!(h.send(0x10 << 1), "command acked");
        assert!(h.send(0xAB));
        assert!(h.send(0xCD));
        h.stop();
        assert_eq!(&e.mem[0x10..0x12], &[0xAB, 0xCD]);

        let mut h = Host(&mut e);
        h.start();
        assert!(h.send(0x10 << 1 | 1));
        assert_eq!(h.recv(true), 0xAB);
        assert_eq!(h.recv(false), 0xCD);
        h.stop();
    }

    #[test]
    fn page_write_wraps_in_four_bytes() {
        let mut e = Eeprom::sega(0x20_0001);
        let mut h = Host(&mut e);
        h.start();
        h.send(0x0B << 1);
        for b in [1, 2, 3] {
            h.send(b);
        }
        h.stop();
        assert_eq!(e.mem[0x0B], 1);
        assert_eq!(e.mem[0x08], 2);
        assert_eq!(e.mem[0x09], 3);
    }
}
