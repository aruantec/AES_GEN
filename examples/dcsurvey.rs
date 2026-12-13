//! `dcsurvey <dir> [frames] [shots dir]`: boot every Dreamcast image in
//! a folder (`.gdi` folders and `.cdi` files) for `frames` frames (1800
//! by default) with the pad's buttons cycling, and print one line each:
//! fps, renders, TA parameters, GD-ROM sectors read, sound samples and
//! flags — LOADERR, PANIC, ILLEGAL, EXITED, NOPIC (black last picture),
//! NORENDER (the PowerVR never drew), SILENT, UNKNOWN[...] (system calls
//! the built-in start-up has no answer for). With a shots folder, the
//! last picture of each goes there as PNG. `SKIP=a,b` skips names that
//! contain a listed text; `ONLY=text` keeps names containing it;
//! `BIOS=<dir>` starts every disc through the real BIOS; `SCALE=<1-4>`
//! sets the internal resolution. The line ends with where the host time
//! went in the heaviest 300 frames after the first 600.
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::time::Instant;

use aruangen::dc::{Dreamcast, Inputs, button, is_dreamcast_image};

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
    let args: Vec<String> = std::env::args().collect();
    let dir = PathBuf::from(args.get(1).expect("usage: dcsurvey <dir> [frames] [shots]"));
    let frames: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(1800);
    let shots = args.get(3).map(PathBuf::from);
    if let Some(s) = &shots {
        std::fs::create_dir_all(s).unwrap();
    }
    let skip: Vec<String> = std::env::var("SKIP")
        .map(|s| s.split(',').map(|x| x.to_lowercase()).collect())
        .unwrap_or_default();
    let only = std::env::var("ONLY").ok().map(|s| s.to_lowercase());
    let mut entries: Vec<PathBuf> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .collect();
    entries.sort();
    for p in entries {
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        let lname = name.to_lowercase();
        if !is_dreamcast_image(&p) || skip.iter().any(|s| lname.contains(s.as_str())) {
            continue;
        }
        if let Some(o) = &only
            && !lname.contains(o.as_str())
        {
            continue;
        }
        let r = std::panic::catch_unwind(|| {
            let loaded = match std::env::var_os("BIOS") {
                Some(dir) => aruangen::dc::bios::Bios::from_dir(Path::new(&dir), None)
                    .and_then(|b| Dreamcast::load_with_bios(&p, b)),
                None => Dreamcast::load(&p),
            };
            let mut dc = match loaded {
                Ok(d) => d,
                Err(e) => return format!("LOADERR {e}"),
            };
            let t0 = Instant::now();
            let mut samples = 0usize;
            let mut loud = 0i32;
            // The heaviest stretch of 300 frames (host ms per frame).
            let mut worst = (0.0f64, String::new());
            if let Some(k) = std::env::var("SCALE").ok().and_then(|v| v.parse().ok()) {
                dc.set_scale(k);
            }
            for f in 0..frames {
                let mut inp = Inputs::default();
                // Press start, then A, now and then.
                let phase = f % 240;
                if f > 300 && phase < 6 {
                    inp.pads[0].buttons = if (f / 240) % 2 == 0 {
                        button::START
                    } else {
                        button::A
                    };
                }
                dc.set_inputs(inp);
                dc.run_frame();
                let a = dc.take_audio();
                samples += a.len();
                loud = loud.max(a.iter().map(|s| (*s as i32).abs()).max().unwrap_or(0));
                if dc.hle.exited {
                    break;
                }
                if f % 300 == 299 {
                    let p = dc.take_profile();
                    let ms = p.total as f64 / p.frames.max(1) as f64 / 1e6;
                    if f > 600 && ms > worst.0 {
                        worst = (ms, p.line());
                    }
                }
            }
            let el = t0.elapsed().as_secs_f64();
            let (px, w, h) = dc.framebuffer();
            let lit = px.iter().filter(|&&p| p & 0xF0F0F0 != 0).count();
            let mut flags = Vec::new();
            if dc.cpu.illegal.is_some() {
                flags.push("ILLEGAL".to_string());
            }
            if dc.hle.exited {
                flags.push("EXITED".into());
            }
            if lit < 100 {
                flags.push("NOPIC".into());
            }
            if dc.sys.pvr.renders == 0 {
                flags.push("NORENDER".into());
            }
            if loud < 64 {
                flags.push("SILENT".into());
            }
            if !dc.hle.unknown.is_empty() {
                flags.push(format!("UNKNOWN[{}]", dc.hle.unknown.join("; ")));
            }
            if let Some(s) = &shots {
                let stem: String = name
                    .chars()
                    .filter(|c| c.is_ascii_alphanumeric() || *c == '_')
                    .take(40)
                    .collect();
                write_png(&s.join(format!("{stem}.png")), px, w, h);
            }
            format!(
                "{:6.1} fps  renders {:5}  TA {:8}  GD {:7}  snd {:8}  pc {:08X}  {}  | heaviest {}",
                dc.frame_count() as f64 / el,
                dc.sys.pvr.renders,
                dc.sys.pvr.ta.params,
                dc.sys.gd.reads,
                samples,
                dc.cpu.pc,
                flags.join(" "),
                worst.1
            )
        });
        let line = r.unwrap_or_else(|_| "PANIC".to_string());
        println!("{:<60} {line}", &name[..name.len().min(60)]);
    }
}
