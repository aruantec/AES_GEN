//! `mdshot <rom> <frames> <out.png> [key@frame[-frame],...]`: run a Mega
//! Drive game headless, write the last picture and print the debug
//! report. Keys: up down left right a b c x y z start mode, with a `2`
//! prefix for the second pad (`start@200-205`, `2a@300`). Environment:
//! `STATE=<file>` loads a state first, `SAVE=<file>` the battery data,
//! `SIX=1` plugs 6-button pads, `REGION=j|u|e` overrides the region,
//! `WAV=<file>` writes the sound, `VIEWS=<prefix>` writes the debug
//! views (planes, sprites, tiles, palette) as PNGs.
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

use aruangen::md::{Inputs, MegaDrive, Region, button};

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
    let mut md = match std::env::var("REGION").as_deref() {
        Ok("j") => MegaDrive::load_with_region(path, Region::Japan),
        Ok("e") => MegaDrive::load_with_region(path, Region::Europe),
        Ok("u") => MegaDrive::load_with_region(path, Region::Usa),
        _ => MegaDrive::load(path),
    }
    .unwrap_or_else(|e| panic!("{e}"));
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
    if let Ok(spec) = std::env::var("ZRAM") {
        // Z80 RAM dump: start:len in hex.
        let (a, n) = spec.split_once(':').unwrap();
        let (a, n) = (
            usize::from_str_radix(a, 16).unwrap(),
            usize::from_str_radix(n, 16).unwrap(),
        );
        for (i, row) in md.bus.zram[a..a + n].chunks(16).enumerate() {
            println!("z {:04X}: {:02X?}", a + i * 16, row);
        }
    }
    if std::env::var("VRAMMAP").is_ok() {
        // Non-zero bytes per 1 KiB of VRAM (0-9, * = 1000+).
        let m: String = md
            .bus
            .vdp
            .vram
            .chunks(1024)
            .map(|c| match c.iter().filter(|&&b| b != 0).count() {
                0 => '.',
                n if n >= 1000 => '*',
                n => char::from(b'0' + (n / 100) as u8),
            })
            .collect();
        println!("vram {m}");
    }
    print!("{}", md.debug_report());
}
