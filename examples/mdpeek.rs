//! `mdpeek <rom> <frames> <every> <addr:len>...`: run a game and print
//! 68000 RAM bytes ($FF0000-$FFFFFF addresses) every `every` frames.
use aruangen::md::MegaDrive;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut md = MegaDrive::load(a[1].as_ref()).unwrap_or_else(|e| panic!("{e}"));
    let frames: u64 = a[2].parse().unwrap();
    let every: u64 = a[3].parse().unwrap();
    let spans: Vec<(usize, usize)> = a[4..]
        .iter()
        .map(|s| {
            let (x, n) = s.split_once(':').unwrap();
            (
                usize::from_str_radix(x, 16).unwrap() & 0xFFFF,
                n.parse().unwrap(),
            )
        })
        .collect();
    for f in 0..frames {
        md.run_frame();
        if f % every == 0 {
            let mut line = format!("{f:5}");
            for &(x, n) in &spans {
                line += &format!(" {:02X?}", &md.bus.ram[x..x + n]);
            }
            println!("{line}");
        }
    }
}
