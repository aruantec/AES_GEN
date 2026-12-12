//! `marsshot <rom> <frames> <out.png> [key@frame[-frame],...]`: run a 32X
//! game headless, write the last picture and print the debug report.
//! Keys as `mdshot`. Environment: `BIOS=<dir>` boots with Sega's boot
//! ROMs from that folder, `STATE=<file>` loads a state first,
//! `SAVE=<file>` the battery data, `SIX=1` plugs 6-button pads,
//! `REGION=j|u|e` overrides the region, `WAV=<file>` writes the sound,
//! `VIEWS=<prefix>` writes the debug views (Mega Drive planes, sprites,
//! tiles, palette; both 32X frame buffers and the 32X palette),
//! `SHOTS=<prefix>:<every>` writes a picture every n frames,
//! `COMM=1` prints the communication ports every 60 frames,
//! `WATCH=<lo>-<hi>` (hex SDRAM offsets) logs SH-2 writes there,
//! `TRACE=<n>` prints the last n instructions of both SH-2s at the end.
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

use aruangen::mars::{Bios32x, Mars};
use aruangen::md::{Cart, Inputs, Region, button};

fn key(name: &str) -> (usize, u16) {
    let (pad, name) = match name.strip_prefix('2') {
        Some(n) => (1, n),
        None => (0, name),
    };
    let b = match name {
        "up" => button::UP,
        "down" => button::DOWN,
        "left" => button::LEFT,
        "right" => button::RIGHT,
        "a" => button::A,
        "b" => button::B,
        "c" => button::C,
        "x" => button::X,
        "y" => button::Y,
        "z" => button::Z,
        "start" => button::START,
        "mode" => button::MODE,
        _ => panic!("unknown key {name}"),
    };
    (pad, b)
}

pub fn write_png(path: &str, px: &[u32], w: usize, h: usize) {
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

fn write_wav(path: &str, s: &[i16]) {
    let mut b = Vec::with_capacity(44 + s.len() * 2);
    let data_len = (s.len() * 2) as u32;
    b.extend_from_slice(b"RIFF");
    b.extend_from_slice(&(36 + data_len).to_le_bytes());
    b.extend_from_slice(b"WAVEfmt ");
    b.extend_from_slice(&16u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&48_000u32.to_le_bytes());
    b.extend_from_slice(&(48_000u32 * 4).to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(b"data");
    b.extend_from_slice(&data_len.to_le_bytes());
    for v in s {
        b.extend_from_slice(&v.to_le_bytes());
    }
    std::fs::write(path, b).unwrap();
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let path = Path::new(&a[1]);
    let region = match std::env::var("REGION").as_deref() {
        Ok("j") => Some(Region::Japan),
        Ok("e") => Some(Region::Europe),
        Ok("u") => Some(Region::Usa),
        _ => None,
    };
    let bios = std::env::var("BIOS")
        .ok()
        .map(|d| Bios32x::from_dir(Path::new(&d)).unwrap());
    let mut md = Mars::new(
        Cart::load(path).unwrap_or_else(|e| panic!("{e}")),
        region,
        bios,
    );
    if std::env::var("SIX").is_ok() {
        md.set_six_button(0, true);
        md.set_six_button(1, true);
    }
    if let Ok(p) = std::env::var("SAVE") {
        md.set_nvram(&std::fs::read(p).unwrap());
    }
    if let Ok(p) = std::env::var("STATE") {
        md.load_state(&std::fs::read(p).unwrap()).unwrap();
    }
    if let Ok(w) = std::env::var("WATCH") {
        let (lo, hi) = w.split_once('-').unwrap();
        md.adapter_mut().s.watch = Some((
            u32::from_str_radix(lo, 16).unwrap(),
            u32::from_str_radix(hi, 16).unwrap(),
        ));
    }
    if let Ok(n) = std::env::var("TRACE") {
        md.adapter_mut().trace_len = n.parse().unwrap();
    }
    let frames: u64 = a[2].parse().unwrap();
    let mut presses: Vec<(usize, u16, u64, u64)> = Vec::new();
    if let Some(spec) = a.get(4) {
        for p in spec.split(',').filter(|p| !p.is_empty()) {
            let (k, at) = p.split_once('@').unwrap();
            let (f0, f1) = match at.split_once('-') {
                Some((x, y)) => (x.parse().unwrap(), y.parse().unwrap()),
                None => {
                    let f: u64 = at.parse().unwrap();
                    (f, f + 5)
                }
            };
            let (pad, b) = key(k);
            presses.push((pad, b, f0, f1));
        }
    }
    let wav = std::env::var("WAV").ok();
    let shots: Option<(String, u64)> = std::env::var("SHOTS").ok().map(|s| {
        let (p, n) = s.rsplit_once(':').unwrap();
        (p.to_string(), n.parse().unwrap())
    });
    let comm = std::env::var("COMM").is_ok();
    let mut sound = Vec::new();
    let mut peak = 0i32;
    let mut samples = 0usize;
    let t = Instant::now();
    for f in 0..frames {
        let mut i = Inputs::default();
        for p in presses.iter().filter(|p| f >= p.2 && f < p.3) {
            i.pads[p.0] |= p.1;
        }
        md.set_inputs(i);
        md.run_frame();
        if let Some((prefix, every)) = shots.as_ref() {
            if (f + 1) % every == 0 {
                let (px, w, h) = md.framebuffer();
                write_png(&format!("{prefix}_{:05}.png", f + 1), px, w, h);
            }
        }
        if comm && f % 60 == 0 {
            let a = md.adapter();
            println!(
                "f{f} comm {:04X?} m pc {:08X} s pc {:08X}",
                a.s.comm, a.cpu[0].cpu.pc, a.cpu[1].cpu.pc
            );
        }
        for l in md.adapter_mut().s.watch_log.drain(..) {
            println!("f{f} {l}");
        }
        let s = md.take_audio();
        samples += s.len() / 2;
        peak = peak.max(s.iter().map(|&v| (v as i32).abs()).max().unwrap_or(0));
        if wav.is_some() {
            sound.extend_from_slice(&s);
        }
    }
    let el = t.elapsed();
    println!(
        "{frames} frames in {:.2}s ({:.0} fps), {samples} audio frames, peak {peak}",
        el.as_secs_f64(),
        frames as f64 / el.as_secs_f64()
    );
    let (px, w, h) = md.framebuffer();
    write_png(&a[3], px, w, h);
    if let Some(p) = wav {
        write_wav(&p, &sound);
    }
    if let Ok(prefix) = std::env::var("VIEWS") {
        for (name, w, h, px) in md.debug_views() {
            write_png(&format!("{prefix}_{name}.png"), &px, w, h);
        }
    }
    for (w, t) in md.adapter().trace.iter().enumerate() {
        for (pc, sr, r0, r1) in t {
            println!(
                "{} {pc:08X} sr {sr:03X} r0 {r0:08X} clk {r1}",
                ["M", "S"][w]
            );
        }
    }
    print!("{}", md.debug_report());
}
