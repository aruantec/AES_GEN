//! `satshot <image> <frames> <out.png> [key@frame[-frame],...]`: run a
//! Saturn disc headless, write the last picture and print the debug
//! report. Keys: up down left right a b c x y z l r start (pad 1).
//! Environment: `STATE=<file>` loads a state first, `SAVE=<file>` writes
//! one at the end, `WAV=<file>` writes the sound, `SHOTS=<prefix>:<n>`
//! writes a picture every n frames, `VIEWS=<prefix>` writes the debug
//! views (VDP1 frame buffers, VDP2 layers), `BIOS=<file>` boots through
//! a real boot ROM (read only), `PCS=<n>` prints both SH-2 PCs every n
//! frames, `WATCH=<hex>:<n>` prints n bytes of work RAM high every frame
//! they changed, `SCALE=<1-4>` draws on the GPU at that internal
//! resolution (`AES_SAT_RENDERER=software` forces software), `DUMP=<file>`
//! writes work RAM high (and `<file>.low`), `TRACE=<n>` prints the last n
//! PCs of both SH-2s (stops at the first exception).
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

use aruangen::saturn::smpc::pad;
use aruangen::saturn::{Bios, Inputs, Saturn};

pub fn write_png(path: &str, px: &[u32], w: usize, h: usize) {
    let f = std::fs::File::create(path).unwrap();
    let mut e = png::Encoder::new(BufWriter::new(f), w as u32, h as u32);
    e.set_color(png::ColorType::Rgb);
    e.set_depth(png::BitDepth::Eight);
    let data: Vec<u8> = px.iter().flat_map(|p| [(p >> 16) as u8, (p >> 8) as u8, *p as u8]).collect();
    e.write_header().unwrap().write_image_data(&data).unwrap();
}

fn write_wav(path: &str, s: &[i16], rate: u32) {
    let mut b = Vec::with_capacity(44 + s.len() * 2);
    let data_len = (s.len() * 2) as u32;
    b.extend_from_slice(b"RIFF");
    b.extend_from_slice(&(36 + data_len).to_le_bytes());
    b.extend_from_slice(b"WAVEfmt ");
    b.extend_from_slice(&16u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&rate.to_le_bytes());
    b.extend_from_slice(&(rate * 4).to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(b"data");
    b.extend_from_slice(&data_len.to_le_bytes());
    for v in s {
        b.extend_from_slice(&v.to_le_bytes());
    }
    std::fs::write(path, b).unwrap();
}

pub fn key_bit(name: &str) -> u16 {
    match name {
        "up" => pad::UP,
        "down" => pad::DOWN,
        "left" => pad::LEFT,
        "right" => pad::RIGHT,
        "a" => pad::A,
        "b" => pad::B,
        "c" => pad::C,
        "x" => pad::X,
        "y" => pad::Y,
        "z" => pad::Z,
        "l" => pad::L,
        "r" => pad::R,
        "start" => pad::START,
        _ => panic!("unknown key {name}"),
    }
}

pub fn parse_keys(spec: &str) -> Vec<(u16, u64, u64)> {
    spec.split(',')
        .filter(|s| !s.is_empty())
        .map(|k| {
            let (name, when) = k.split_once('@').expect("key@frame");
            let (a, b) = match when.split_once('-') {
                Some((a, b)) => (a.parse().unwrap(), b.parse().unwrap()),
                None => {
                    let a: u64 = when.parse().unwrap();
                    (a, a + 5)
                }
            };
            (key_bit(name), a, b)
        })
        .collect()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: satshot <image> <frames> <out.png> [keys]");
        std::process::exit(1);
    }
    let frames: u64 = args[2].parse().unwrap();
    let keys = args.get(4).map(|s| parse_keys(s)).unwrap_or_default();
    let t = Instant::now();
    let mut sat = match std::env::var("BIOS") {
        Ok(b) => Saturn::load_with_bios(Path::new(&args[1]), Bios::from_file(Path::new(&b)).unwrap()),
        Err(_) => Saturn::load(Path::new(&args[1])),
    }
    .unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    eprintln!("loaded {} ({}) in {:?}", sat.title(), sat.product(), t.elapsed());
    if let Ok(s) = std::env::var("STATE") {
        sat.load_state(&std::fs::read(s).unwrap()).unwrap();
    }
    if let Some(k) = std::env::var("SCALE").ok().and_then(|v| v.parse().ok()) {
        sat.set_renderer_gpu(true);
        sat.set_scale(k);
    }
    if let Some(n) = std::env::var("TRACE").ok().and_then(|v| v.parse().ok()) {
        sat.trace = Some(Default::default());
        sat.trace_len = n;
    }
    let shots = std::env::var("SHOTS").ok().map(|s| {
        let (p, n) = s.rsplit_once(':').unwrap();
        (p.to_string(), n.parse::<u64>().unwrap())
    });
    let pcs: u64 = std::env::var("PCS").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let watch = std::env::var("WATCH").ok().map(|s| {
        let (a, n) = s.split_once(':').unwrap();
        (u32::from_str_radix(a, 16).unwrap(), n.parse::<u32>().unwrap())
    });
    let prof: u64 = std::env::var("PROF").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    sat.set_profile(prof > 0);
    let mut last_watch = Vec::new();
    let mut audio = Vec::new();
    let t = Instant::now();
    for f in 0..frames {
        let mut p = 0;
        for &(bit, a, b) in &keys {
            if (a..b).contains(&f) {
                p |= bit;
            }
        }
        sat.set_inputs(Inputs { pads: [p, 0] });
        sat.run_frame();
        audio.extend(sat.take_audio());
        if let Some((pre, n)) = &shots {
            if (f + 1) % n == 0 {
                let (px, w, h) = sat.framebuffer();
                write_png(&format!("{pre}{:06}.png", f + 1), px, w, h);
            }
        }
        if prof > 0 && (f + 1) % prof == 0 {
            eprintln!("frame {}: {}", f + 1, sat.take_profile().line());
        }
        if pcs > 0 && (f + 1) % pcs == 0 {
            eprintln!(
                "frame {}: master PC {:08X} SR {:03X} slave {} PC {:08X}",
                f + 1,
                sat.master.cpu.pc,
                sat.master.cpu.sr,
                sat.slave_on,
                sat.slave.cpu.pc
            );
        }
        if let Some((a, n)) = watch {
            let v: Vec<u8> = (0..n).map(|i| sat.bus.wram_h[((a + i) & 0xFFFFF) as usize]).collect();
            if v != last_watch {
                eprintln!("frame {}: {:02X?}", f + 1, v);
                last_watch = v;
            }
        }
    }
    let el = t.elapsed();
    eprintln!("renderer: {} {}x {}", if sat.gpu_active() { "GPU" } else { "software" }, sat.active_scale(), sat.gpu_note);
    eprintln!(
        "{frames} frames in {:?} ({:.1} fps, {:.2} ms/frame)",
        el,
        frames as f64 / el.as_secs_f64(),
        el.as_secs_f64() * 1000.0 / frames.max(1) as f64
    );
    let (px, w, h) = sat.framebuffer();
    write_png(&args[3], px, w, h);
    if let Ok(p) = std::env::var("WAV") {
        write_wav(&p, &audio, 44100);
    }
    if let Ok(p) = std::env::var("VIEWS") {
        for (name, w, h, px) in sat.debug_views() {
            write_png(&format!("{p}{name}.png"), &px, w, h);
        }
    }
    if let Ok(p) = std::env::var("DUMP") {
        std::fs::write(&p, &sat.bus.wram_h[..]).unwrap();
        std::fs::write(format!("{p}.low"), &sat.bus.wram_l[..]).unwrap();
    }
    if let Ok(p) = std::env::var("SAVE") {
        std::fs::write(p, sat.save_state()).unwrap();
    }
    if let Some(t) = &sat.trace {
        for (c, pc) in t {
            println!("{} {pc:08X}", if *c == 0 { "M" } else { "S" });
        }
    }
    let peak = audio.iter().map(|v| v.unsigned_abs()).max().unwrap_or(0);
    println!("{}", sat.debug_report());
    println!("audio: {} samples, peak {peak}", audio.len() / 2);
}
