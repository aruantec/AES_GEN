//! NAOMI M2 security port. Word addresses, network inputs and the
//! two-bit skew are independent of SH-4 byte order.
use super::m2_tables::*;
use aruan_snap::{Reader, Result, Writer};

type BoxData = ([u8; 64], [i8; 6], [u8; 2]);

fn route(bits: u32, layout: &[(u8, u8)]) -> u128 {
    layout.iter().fold(0, |v, &(from, to)| {
        v ^ (u128::from((bits >> from) & 1) << to)
    })
}

fn wire(input: u16, layout: &[u8; 16]) -> u16 {
    layout
        .iter()
        .enumerate()
        .fold(0, |v, (dst, src)| v | (((input >> src) & 1) << dst))
}

// Expand each 8-bit half once into the four parallel six-bit input
// lanes. Values include output routing so each lookup can be XORed
// directly into the opposite half.
struct Network {
    select: [[u32; 256]; 4],
    maps: [[u8; 64]; 16],
}

impl Network {
    fn build(data: &[BoxData; 16]) -> Self {
        let mut select = [[0; 256]; 4];
        let mut maps = [[0; 64]; 16];
        for (i, (values, inputs, outputs)) in data.iter().enumerate() {
            for (lane, &src) in inputs.iter().enumerate() {
                if src >= 0 {
                    for (n, x) in select[i / 4].iter_mut().enumerate() {
                        *x |= ((n as u32 >> src) & 1) << (6 * (i % 4) + lane);
                    }
                }
            }
            for (dst, &v) in maps[i].iter_mut().zip(values) {
                *dst = (v & 1) << outputs[0] | ((v >> 1) & 1) << outputs[1];
            }
        }
        Self { select, maps }
    }

    fn apply(&self, x: u16, key: u128) -> u16 {
        let mut pair = x.to_be_bytes();
        for r in 0..4 {
            let lanes = self.select[r][pair[r & 1] as usize] ^ (key >> (24 * r)) as u32;
            for i in 0..4 {
                pair[1 - (r & 1)] ^= self.maps[4 * r + i][((lanes >> (6 * i)) & 63) as usize];
            }
        }
        u16::from_be_bytes(pair)
    }
}

#[derive(Default)]
pub(super) struct Stream {
    address: u32,
    sequence: u16,
    keys: [u128; 2],
    tail: u16,
    left: u32,
    // Optional cartridge staging RAM, populated by PIO before a stream.
    staging: Vec<u8>,
}

impl Stream {
    fn program(&mut self, key: u32, seq: u16) {
        self.sequence = seq;
        self.keys = [
            route(key, ADDRESS_KEY) ^ route(seq as u32, ADDRESS_SEQ),
            route(key, DATA_KEY) ^ route(seq as u32, DATA_SEQ),
        ];
    }

    pub fn write(&mut self, port: u32, value: u16, key: u32) {
        match port {
            0x4202_0000..=0x4202_ffff => {
                let offset = (port & 0xfffe) as usize;
                if self.staging.is_empty() {
                    self.staging.resize(65536, 0);
                }
                self.staging[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
                return;
            }
            0x4001_fff8 => self.address = (self.address & 0xffff_0000) | value as u32,
            0x4001_fffa => self.address = (self.address & 0xffff) | ((value as u32) << 16),
            0x4001_fffc => self.program(key, value),
            _ => return,
        }
        self.left = 0;
    }

    fn next_word(&mut self, rom: &[u8]) -> Option<u16> {
        static NETWORKS: std::sync::LazyLock<[Network; 2]> =
            std::sync::LazyLock::new(|| [Network::build(&ADDRESS), Network::build(&DATA)]);
        let offset = self.address as usize * 2;
        let bytes = if (0x0200_0000..0x0201_0000).contains(&offset) && !self.staging.is_empty() {
            &self.staging[offset & 0xffff..]
        } else {
            rom.get(offset..)?
        };
        let raw = u16::from_be_bytes(bytes.get(..2)?.try_into().ok()?);
        let tag = NETWORKS[0].apply(wire(self.address as u16, &COUNTER), self.keys[0]);
        let k = self.keys[1] ^ route(tag as u32, LINK);
        let value = NETWORKS[1].apply(wire(raw, &PAYLOAD), k);
        self.address += 1;
        Some(wire(value, &OUTPUT))
    }

    pub fn read(&mut self, rom: &[u8]) -> Option<u16> {
        if self.left == 0 {
            let high = self.next_word(rom)?;
            self.tail = self.next_word(rom)?;
            // An 18-bit descriptor precedes each stream. Only raw
            // streams are supported. Compressed data needs a line decoder.
            if high & 2 != 0 {
                return None;
            }
            let size =
                (u32::from(high & 1) << 16) | u32::from(high & !3) | u32::from(self.tail & 3);
            self.left = (((size >> 8) + 1) * ((size & 255) + 1)).div_ceil(2);
        }
        let next = self.next_word(rom)?;
        self.left -= 1;
        let data = (self.tail & !3) | (next & 3);
        self.tail = next;
        Some(data)
    }

    pub fn save(&self, w: &mut Writer) {
        w.u32(self.address);
        w.u32(self.sequence as u32 | ((self.tail as u32) << 16));
        // Raw descriptors never reach bit 31. Old states have no staging blob.
        w.u32(self.left | (u32::from(!self.staging.is_empty()) << 31));
        if !self.staging.is_empty() {
            w.bytes(&self.staging);
        }
    }

    pub fn load(&mut self, r: &mut Reader, key: u32) -> Result<()> {
        self.address = r.u32()?;
        let bits = r.u32()?;
        self.program(key, bits as u16);
        self.tail = (bits >> 16) as u16;
        let count = r.u32()?;
        self.left = count & 0x7fff_ffff;
        self.staging.clear();
        if count >> 31 != 0 {
            let bytes = r.bytes()?;
            if bytes.len() != 65536 {
                return Err("invalid NAOMI staging RAM size".into());
            }
            self.staging.extend_from_slice(&bytes);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn staged_words_use_the_port_byte_order_and_survive_resume() {
        let mut port = Stream::default();
        for n in (0..64u32).step_by(2) {
            port.write(0x4202_0000 + n, u16::from_le_bytes([n as u8, n as u8 + 1]), 0);
        }
        port.write(0x4001_fffa, 0x100, 0x456789);
        port.write(0x4001_fffc, 2, 0x456789);
        // Same synthetic stream as the ROM test, now entirely from staging RAM.
        assert_eq!(port.read(&[]), Some(0x291e));
        let mut w = Writer::new();
        port.save(&mut w);
        let mut resumed = Stream::default();
        resumed.load(&mut Reader::new(&w.buf), 0x456789).unwrap();
        assert_eq!(resumed.read(&[]), Some(0xe33e));

        // Loading a legacy ROM-only state must discard newer RAM contents.
        let mut old = Writer::new();
        Stream::default().save(&mut old);
        assert_eq!(old.buf.len(), 12);
        resumed.load(&mut Reader::new(&old.buf), 0x456789).unwrap();
        assert!(resumed.staging.is_empty());
    }

    #[test]
    fn word_alignment_and_resume() {
        let input: Vec<u8> = (0..64).collect();
        let mut port = Stream::default();
        port.write(0x4001_fffc, 2, 0x456789);
        assert_eq!(port.read(&input), Some(0x291e));
        let mut w = Writer::new();
        port.save(&mut w);
        let mut resumed = Stream::default();
        resumed.load(&mut Reader::new(&w.buf), 0x456789).unwrap();
        for word in [0xe33e, 0x5661, 0x0fde] {
            assert_eq!(resumed.read(&input), Some(word));
            assert_eq!(port.read(&input), Some(word));
        }
        port.write(0x4001_fffa, 1, 0x456789);
        assert_eq!(port.read(&input), None);
    }
}
