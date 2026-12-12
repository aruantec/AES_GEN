//! `mdsave <rom> <frames> [key@frame[-frame],...]`: run a game and report
//! what its battery memory holds (bytes that differ from erased).
use aruangen::md::{Inputs, MegaDrive, button};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut md = MegaDrive::load(a[1].as_ref()).unwrap_or_else(|e| panic!("{e}"));
    let frames: u64 = a[2].parse().unwrap();
    let mut presses = Vec::new();
    if let Some(spec) = a.get(3) {
        for p in spec.split(',') {
            let (k, at) = p.split_once('@').unwrap();
            let (f0, f1): (u64, u64) = match at.split_once('-') {
                Some((x, y)) => (x.parse().unwrap(), y.parse().unwrap()),
                None => (at.parse().unwrap(), at.parse::<u64>().unwrap() + 5),
            };
            let b = match k {
                "start" => button::START,
                "a" => button::A,
                "b" => button::B,
                "c" => button::C,
                "up" => button::UP,
                "down" => button::DOWN,
                "left" => button::LEFT,
                "right" => button::RIGHT,
                _ => panic!("key {k}"),
            };
            presses.push((b, f0, f1));
        }
    }
    for f in 0..frames {
        let pad = presses
            .iter()
            .filter(|p| f >= p.1 && f < p.2)
            .fold(0, |x, p| x | p.0);
        md.set_inputs(Inputs { pads: [pad, 0] });
        md.run_frame();
    }
    match md.nvram() {
        Some(nv) => {
            let used = nv.iter().filter(|&&b| b != 0xFF).count();
            println!(
                "{} bytes, {used} written; first: {:02X?}",
                nv.len(),
                &nv[..nv.len().min(32)]
            );
        }
        None => println!("no battery memory"),
    }
}
