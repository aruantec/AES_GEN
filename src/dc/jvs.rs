//! NAOMI Maple to JVS interface.
use super::maple::{Pad, button};

#[derive(Default)]
pub(super) struct Bridge {
    pending: Vec<u8>,
    poll: Vec<u8>,
    coins: u16,
    held: bool,
}

impl Bridge {
    pub fn save(&self, w: &mut aruan_snap::Writer) {
        w.bytes(&self.pending);
        w.bytes(&self.poll);
        w.u16(self.coins);
        w.bool(self.held);
    }

    pub fn load(&mut self, r: &mut aruan_snap::Reader) -> aruan_snap::Result<()> {
        self.pending = r.bytes()?;
        self.poll = r.bytes()?;
        if self.pending.len() > 256 || self.poll.len() > 255 {
            return Err("invalid JVS packet length".into());
        }
        self.coins = r.u16()? & 0x3fff;
        self.held = r.bool()?;
        Ok(())
    }

    fn request(&mut self, mut cmd: &[u8], pad: Pad) {
        let mut data = vec![1];
        while let Some((&op, rest)) = cmd.split_first() {
            cmd = rest;
            data.push(1);
            match op {
                0xf0 | 0xf1 => break,
                0x10 => {
                    data.extend_from_slice(b"SEGA ENTERPRISES,LTD.;I/O BD JVS;837-13551;Ver1.00\0")
                }
                0x11 => data.push(0x11),
                0x12 => data.push(0x20),
                0x13 => data.push(0x10),
                0x14 => data.extend_from_slice(&[1, 2, 12, 0, 2, 2, 0, 0, 0x12, 6, 0, 0, 0]),
                0x20 if cmd.len() >= 2 => {
                    let mut keys = 0u16;
                    for (n, b) in [
                        button::START,
                        0,
                        button::UP,
                        button::DOWN,
                        button::LEFT,
                        button::RIGHT,
                        button::A,
                        button::B,
                        button::X,
                        button::Y,
                        button::C,
                        button::Z,
                    ]
                    .iter()
                    .enumerate()
                    {
                        if pad.buttons & b != 0 {
                            keys |= 0x8000 >> n;
                        }
                    }
                    data.push(0);
                    for i in 0..cmd[0].min(2) {
                        let bits = if i == 0 { keys } else { 0 };
                        data.extend_from_slice(&bits.to_be_bytes()[..cmd[1].min(2) as usize]);
                    }
                    cmd = &cmd[2..];
                }
                0x21 if !cmd.is_empty() => {
                    for i in 0..cmd[0].min(2) {
                        let count = if i == 0 { self.coins } else { 0 };
                        data.extend_from_slice(&count.to_be_bytes());
                    }
                    cmd = &cmd[1..];
                }
                0x30 if cmd.len() >= 3 => {
                    self.coins = self
                        .coins
                        .saturating_sub(u16::from_be_bytes([cmd[1], cmd[2]]));
                    cmd = &cmd[3..];
                }
                _ => break,
            }
        }
        if data.len() > 248 {
            data = vec![2];
        }
        let n = data.len() as u8;
        self.pending = vec![1, 0x8e, 1, 0, n + 4, 0xe0, 0, n + 1];
        self.pending.extend(data);
        let sum = self.pending[6..]
            .iter()
            .fold(0u8, |s, v| s.wrapping_add(*v));
        self.pending.push(sum);
    }

    pub fn command(
        &mut self,
        cmd: u32,
        src: u32,
        dest: u32,
        words: &[u32],
        pad: Pad,
    ) -> Option<Vec<u32>> {
        let down = pad.lt >= 128;
        if down && !self.held {
            self.coins = (self.coins + 1) & 0x3fff;
        }
        self.held = down;
        let mut bytes = Vec::new();
        let reply = match cmd {
            1 => {
                bytes.resize(112, 0);
                5
            }
            3 => 7,
            0x82 => 0x83,
            0x86 => {
                let b: Vec<_> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
                match *b.first()? {
                    0x13 if b.len() >= 3 => {
                        self.poll = b.get(3..3 + b[2] as usize)?.to_vec();
                        bytes.extend([0x14, 0, 0x8e, 0]);
                    }
                    0x21 => {
                        let poll = std::mem::take(&mut self.poll);
                        self.request(&poll, pad);
                        self.poll = poll;
                        bytes.extend([0x22, 0, 0x8e, 0]);
                    }
                    0x17 if b.len() >= 8 => {
                        self.request(b.get(8..8 + b[7] as usize)?, pad);
                        bytes.extend([0x18, 0, 0x8e, 0]);
                    }
                    0x15 | 0x31 => {
                        bytes.resize(17, 0xff);
                        bytes[0] = 0x16;
                        bytes.append(&mut self.pending);
                    }
                    3 => bytes.resize(128, 0xff),
                    op => bytes.extend([op.wrapping_add(1), 0, 0, 0]),
                }
                0x87
            }
            _ => 0xfd,
        };
        bytes.resize(bytes.len().next_multiple_of(4), 0);
        let mut result = vec![reply | src << 8 | dest << 16 | (bytes.len() as u32) << 22];
        result.extend(
            bytes
                .chunks_exact(4)
                .map(|w| u32::from_le_bytes(w.try_into().unwrap())),
        );
        Some(result)
    }
}

/// Common coin chute. The application supplies the JVS coin deltas on
/// the stack and deducts the price itself after a successful query.
/// Credit and pricing records live in guest RAM, including on resume.
pub(super) fn credit_service(
    sys: &mut super::bus::Sys,
    service: u32,
    config: u32,
    ledger: u32,
    report: u32,
    service_coin: u32,
    stack: u32,
) -> u32 {
    if !matches!(service, 8 | 9) {
        return 0;
    }
    let balance = ledger.wrapping_add(16);
    let mut credits = sys.ram_read32(balance).min(99);
    let mut added = 0;
    if service == 9 {
        let pulses = sys.ram_read32(stack);
        added = u32::from(service_coin != 0);
        if pulses != 0 {
            for i in [0, 4] {
                added += u32::from(sys.ram_read32(pulses.wrapping_add(i)) != 0);
            }
        }
        credits = (credits + added).min(99);
        sys.ram_write32(balance, credits);
        for i in 0..8 {
            sys.ram_write32(config.wrapping_add(20 + i * 4), 1);
        }
    }
    let status = if credits > 0 { 2 << 24 } else { 0 };
    for i in [0, 4] {
        sys.ram_write32(report.wrapping_add(i), credits | (1 << 16) | status);
    }
    added
}

#[cfg(test)]
mod tests {
    use super::*;
    use aruan_snap::{Reader, Writer};

    #[test]
    fn held_coin_and_pending_poll_survive_state_load() {
        let mut io = Bridge::default();
        let pad = Pad {
            buttons: button::START | button::A | button::C | button::Z,
            lt: 255,
            ..Pad::default()
        };
        io.command(0x86, 0, 32, &[0x20050113, 0x02210202], pad)
            .unwrap();
        io.command(0x86, 0, 32, &[0x7721, 0x10000], pad).unwrap();
        let mut saved = Writer::new();
        io.save(&mut saved);
        let mut after = Bridge::default();
        after.load(&mut Reader::new(&saved.buf)).unwrap();
        let packet: Vec<u8> = after
            .command(0x86, 0, 32, &[0x15], pad)
            .unwrap()
            .into_iter()
            .flat_map(u32::to_le_bytes)
            .collect();
        assert_eq!(&packet[29..41], &[1, 1, 0, 0x82, 0x30, 0, 0, 1, 0, 1, 0, 0]);
        assert_eq!(after.coins, 1);
        assert!(after.pending.is_empty());
    }

    #[test]
    fn cabinet_pulses_price_and_balance() {
        let mut sys = super::super::bus::Sys::new();
        let a = 0xc010000;
        sys.ram_write32(a, a + 4);
        sys.ram_write32(a + 4, 1);
        let (cfg, ledger, report) = (a + 16, a + 128, a + 256);
        assert_eq!(credit_service(&mut sys, 9, cfg, ledger, report, 0, a), 1);
        assert_eq!(sys.ram_read32(cfg + 20), 1);
        assert_eq!(sys.ram_read32(ledger + 16), 1);
        assert_eq!(sys.ram_read32(report) >> 24, 2);
        sys.ram_write32(ledger + 16, 0);
        credit_service(&mut sys, 8, cfg, ledger, report, 0, a);
        assert_eq!(sys.ram_read32(report) >> 24, 0);
    }
}
