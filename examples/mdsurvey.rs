//! `mdsurvey <dir> [frames] [shots dir]`: boot every image in a folder
//! for `frames` frames (default 900) and report per game: speed, a
//! halted 68000, no picture ever, a picture that never changes, silence.
//! After 5 seconds the pads cycle through down, B, C, A and Start (gets
//! past title screens and the menus some dumps put in front of the
//! game). With a shots dir, the last picture of each game is saved there.
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

use aruangen::md::{Inputs, MegaDrive, button};

fn write_png(path: &Path, px: &[u32], w: usize, h: usize) {
    let f = std::fs::File::create(path).unwrap();
    let mut e = png::Encoder::new(BufWriter::new(f), w as u32, h as u32);
    e.set_color(png::ColorType::Rgb);
    e.set_depth(png::BitDepth::Eight);
    let data: Vec<u8> = px
        .iter()
        .flat_map(|p| [(p >> 16) as u8, (p >> 8) as u8, *p as u8])
        .collect();
    e.write_header().unwrap().write_image_data(&data).unwrap();
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let frames: u64 = a.get(2).and_then(|s| s.parse().ok()).unwrap_or(900);
    let shots = a.get(3).map(Path::new);
    let mut files: Vec<_> = std::fs::read_dir(&a[1])
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .collect();
    files.sort();
    let (mut ok, mut bad) = (0, 0);
    for p in files {
        let name = p.file_stem().unwrap().to_string_lossy().to_string();
        let mut md = match MegaDrive::load(&p) {
            Ok(m) => m,
            Err(e) => {
                println!("{name:12} LOAD FAILED: {e}");
                bad += 1;
                continue;
            }
        };
        let t = Instant::now();
        let mut peak = 0i32;
        let mut distinct_frames = 0;
        let mut last_hash = 0u64;
        let mut max_colours = 0;
        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            for f in 0..frames {
                const CYCLE: [u16; 7] = [
                    button::DOWN,
                    button::DOWN,
                    button::DOWN,
                    button::B,
                    button::C,
                    button::A,
                    button::START,
                ];
                let pad = if f >= 300 && f % 40 < 4 {
                    CYCLE[(f / 40) as usize % CYCLE.len()]
                } else {
                    0
                };
                md.set_inputs(Inputs { pads: [pad, 0] });
                md.run_frame();
                let s = md.take_audio();
                peak = peak.max(s.iter().map(|&v| (v as i32).abs()).max().unwrap_or(0));
                if f % 30 == 0 {
                    let (px, _, _) = md.framebuffer();
                    let mut c: Vec<u32> = px.iter().step_by(7).copied().collect();
                    c.sort_unstable();
                    c.dedup();
                    max_colours = max_colours.max(c.len());
                    let h = px.iter().fold(0xcbf29ce484222325u64, |h, &v| {
                        (h ^ v as u64).wrapping_mul(0x100000001b3)
                    });
                    if h != last_hash {
                        distinct_frames += 1;
                        last_hash = h;
                    }
                }
            }
        }));
        let el = t.elapsed().as_secs_f64();
        if res.is_err() {
            println!("{name:12} PANIC");
            bad += 1;
            continue;
        }
        let (px, w, h) = md.framebuffer();
        let colours = {
            let mut c: Vec<u32> = px.iter().step_by(7).copied().collect();
            c.sort_unstable();
            c.dedup();
            c.len()
        };
        let mut flags = Vec::new();
        if md.cpu.halted {
            flags.push("HALTED");
        }
        if max_colours <= 1 {
            flags.push("NOPIC");
        }
        if distinct_frames <= 2 {
            flags.push("STATIC");
        }
        if peak < 500 {
            flags.push("SILENT");
        }
        if flags.is_empty() {
            ok += 1;
        } else {
            bad += 1;
        }
        println!(
            "{name:12} {:5.0} fps  {w}x{h} colours {colours:3}/{max_colours:3} changes {distinct_frames:2} peak {peak:5}  {} \"{}\"",
            frames as f64 / el,
            flags.join(" "),
            md.title()
        );
        if let Some(dir) = shots {
            write_png(&dir.join(format!("{name}.png")), px, w, h);
        }
    }
    println!("{ok} fine, {bad} flagged");
}
