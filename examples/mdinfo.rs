//! `mdinfo <rom>...`: header fields, board and region of each image.
use aruangen::md::Cart;

fn main() {
    for p in std::env::args().skip(1) {
        match Cart::load(p.as_ref()) {
            Ok(c) => {
                let h = &c.header;
                println!(
                    "{p}: \"{}\" / \"{}\" [{}] serial {} io {} region {} {:?} rom {} KiB sram {} eeprom {} mapper {}",
                    h.overseas,
                    h.domestic,
                    h.system,
                    h.serial,
                    h.io,
                    h.region,
                    h.regions(),
                    c.rom_len / 1024,
                    c.sram
                        .as_ref()
                        .map(|s| format!("{:06X}-{:06X} {:?}", s.start, s.end, s.lanes))
                        .unwrap_or("-".into()),
                    c.eeprom.is_some(),
                    c.banks.is_some()
                );
                let r = &c.rom;
                println!("  $100: {:02X?}", &r[0x100..0x120]);
            }
            Err(e) => println!("{p}: {e}"),
        }
    }
}
