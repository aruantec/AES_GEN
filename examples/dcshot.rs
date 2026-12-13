//! `dcshot <image> <frames> <out.png> [key@frame[-frame],...]`: run a
//! Dreamcast disc headless, write the last picture and print the debug
//! report. Keys: up down left right a b x y start lt rt (port A).
//! Environment: `STATE=<file>` loads a state first, `WATCH=<hex>:<n>`
//! prints n bytes of memory at every frame that changed them, `NOVMU=1`
//! takes the memory card out, `WAV=<file>` writes
//! the sound, `BIOS=<dir>` starts through the real BIOS (dc_boot.bin +
//! dc_flash.bin, read only; `REGIONLOCK=1` turns region-free off),
//! `SHOTS=<prefix>:<every>` writes a picture every n frames,
//! `TRACE=<n>` prints the last n SH-4 PCs at the end, `SCALE=<1-4>` sets
//! the GPU renderer's internal resolution (`AES_DC_RENDERER=software`
//! forces the software renderer), `DUMP=<file>` writes main RAM at the
//! end, `DUMPWAVE=<file>` the sound memory, `DUMPAICA=<file>` the sound
//! registers (32 KiB), `SAVE=<file>` a savestate at
//! the end, `PROF=<n>` prints where the host time went every n frames,
//! `PACE=1` runs at 60 frames a second like the app: the GPU draws while
//! the frame is slept out and the picture is taken afterwards (lazy
//! presentation), `FRAMELOG=1` prints per frame: STARTRENDERs, the
//! scanned frame buffer, and a hash of the picture shown (repeats show
//! frames presented twice). A `STATE` may be an AES `.stateN` file.
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

use aruangen::dc::{Dreamcast, Inputs, button};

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

/// The core's state inside a front end's state file: AES wraps it as
/// `AESSTATE`, u32 version, u32 PNG length, the PNG, then the core's bytes.
fn core_state(b: &[u8]) -> &[u8] {
    if b.len() >= 16 && &b[..8] == b"AESSTATE" {
        let n = u32::from_le_bytes([b[12], b[13], b[14], b[15]]) as usize;
        return &b[16 + n..];
    }
    b
}

/// (button, from, to) from "key@frame[-frame]".
fn parse_keys(spec: &str) -> Vec<(u16, u64, u64)> {
    spec.split(',')
        .filter(|s| !s.is_empty())
        .map(|k| {
            let (name, at) = k.split_once('@').expect("key@frame");
            let (a, b) = match at.split_once('-') {
                Some((a, b)) => (a.parse().unwrap(), b.parse().unwrap()),
                None => {
                    let a: u64 = at.parse().unwrap();
                    (a, a + 5)
                }
            };
            let bit = match name {
                "up" => button::UP,
                "down" => button::DOWN,
                "left" => button::LEFT,
                "right" => button::RIGHT,
                "a" => button::A,
                "b" => button::B,
                "x" => button::X,
                "y" => button::Y,
                "start" => button::START,
                "lt" => 0x8000,
                "rt" => 0x4000,
                _ => panic!("unknown key {name}"),
            };
            (bit, a, b)
        })
        .collect()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: dcshot <image> <frames> <out.png> [keys]");
        std::process::exit(1);
    }
    let frames: u64 = args[2].parse().unwrap();
    let keys = parse_keys(args.get(4).map(|s| s.as_str()).unwrap_or(""));
    let loaded = match std::env::var_os("BIOS") {
        Some(dir) => aruangen::dc::bios::Bios::from_dir(Path::new(&dir), None)
            .and_then(|b| Dreamcast::load_with_bios(Path::new(&args[1]), b)),
        None => Dreamcast::load(Path::new(&args[1])),
    };
    let mut dc = loaded.unwrap_or_else(|e| {
        eprintln!("load: {e}");
        std::process::exit(1)
    });
    if std::env::var_os("REGIONLOCK").is_some() {
        dc.set_region_free(false);
    }
    if std::env::var_os("NOVMU").is_some() {
        dc.sys.maple.vmu[0] = None;
    }
    if std::env::var_os("BLANKVMU").is_some() {
        dc.sys.maple.vmu[0] = Some(vec![0; 128 * 1024]);
    }
    if let Ok(st) = std::env::var("STATE") {
        let bytes = std::fs::read(st).unwrap();
        dc.load_state(core_state(&bytes)).unwrap();
    }
    // CLOCK=<seconds>: the console's clock is the host's UTC time plus
    // this (e.g. the local time zone's offset to UTC). Without it the
    // clock starts at the core's fixed power-on time (runs repeat).
    if let Ok(c) = std::env::var("CLOCK") {
        let d: i64 = c.parse().unwrap();
        let now = aruangen::dc::aica::rtc_now() as i64 + d;
        dc.set_clock(now as u32);
    }
    if let Ok(k) = std::env::var("SCALE") {
        dc.set_scale(k.parse().unwrap());
    }
    if let Ok(t) = std::env::var("TRACE") {
        dc.cpu.trace_len = t.parse().unwrap();
    }
    let shots = std::env::var("SHOTS").ok().map(|s| {
        let (p, n) = s.rsplit_once(':').unwrap();
        (p.to_string(), n.parse::<u64>().unwrap())
    });
    let prof_every: Option<u64> = std::env::var("PROF").ok().and_then(|v| v.parse().ok());
    let pace = std::env::var_os("PACE").is_some();
    dc.set_lazy_present(pace);
    // WATCH=<hex address>:<bytes>: print the bytes whenever a frame
    // changed them.
    let watch = std::env::var("WATCH").ok().map(|s| {
        let (a, n) = s.split_once(':').unwrap();
        (u32::from_str_radix(a.trim_start_matches("0x"), 16).unwrap(), n.parse::<usize>().unwrap())
    });
    let mut watched = Vec::new();
    let framelog = std::env::var_os("FRAMELOG").is_some();
    let mut last_renders = dc.sys.pvr.renders;
    let mut last_hash = 0u64;
    let mut last_idle = dc.cpu.idle_skipped;
    let mut last_params = dc.sys.pvr.ta.params;
    // PCHIST=1: where the SH-4's time goes (32-byte buckets).
    let pchist = std::env::var_os("PCHIST").is_some();
    let mut hist = std::collections::HashMap::new();
    let wait_ranges: Vec<(u32, u32)> = std::env::var("PCWAIT")
        .ok()
        .map(|v| {
            v.split(',')
                .map(|r| {
                    let (a, b) = r.split_once('-').unwrap();
                    (u32::from_str_radix(a, 16).unwrap(), u32::from_str_radix(b, 16).unwrap())
                })
                .collect()
        })
        .unwrap_or_default();
    let mut audio = Vec::new();
    let t0 = Instant::now();
    for f in 0..frames {
        let mut inp = Inputs::default();
        for &(bit, a, b) in &keys {
            if f >= a && f < b {
                match bit {
                    0x8000 => inp.pads[0].lt = 255,
                    0x4000 => inp.pads[0].rt = 255,
                    _ => inp.pads[0].buttons |= bit,
                }
            }
        }
        dc.set_inputs(inp);
        let t_pace = Instant::now();
        let frame_start = dc.vblank_at;
        if pchist {
            // Sample the PC every 2000 clocks through the frame.
            let target = dc.vblanks + 1;
            let mut line = String::new();
            let mut n = 0;
            while dc.vblanks < target {
                dc.run_clocks(2000);
                *hist.entry(dc.cpu.pc & !0x1F).or_insert(0u64) += 1;
                n += 1;
                if n % 25 == 0 {
                    // One mark per 50k clocks: W = the PC is in one of the
                    // PCWAIT ranges (hex lo-hi,...), R = a render was started.
                    let pc = dc.cpu.pc;
                    let w = wait_ranges.iter().any(|&(a, b)| pc >= a && pc < b);
                    line.push(if !dc.render_log.is_empty() && !framelog {
                        dc.render_log.clear();
                        'R'
                    } else if w {
                        'W'
                    } else {
                        '.'
                    });
                }
            }
            if !wait_ranges.is_empty() {
                println!("{line}");
            }
        } else {
            dc.run_frame();
        }
        if pace {
            // As the app runs it: one frame per 1/60 s, the host idle in
            // between.
            let left = std::time::Duration::from_micros(16_683).saturating_sub(t_pace.elapsed());
            std::thread::sleep(left);
            dc.refresh_picture();
        }
        if framelog {
            let (px, w, h) = dc.framebuffer();
            let mut hsh = 0xcbf2_9ce4_8422_2325u64;
            for &p in px.iter().step_by(7) {
                hsh = (hsh ^ p as u64).wrapping_mul(0x100_0000_01b3);
            }
            let r = dc.sys.pvr.renders;
            let starts: Vec<String> = dc
                .render_log
                .drain(..)
                .map(|(at, d, sof, pb)| {
                    format!("{}k+{}k->{sof:X} pb {pb:X}", at.saturating_sub(frame_start) / 1000, d / 1000)
                })
                .collect();
            let inits: Vec<String> =
                dc.sys.pvr.ta.init_log.drain(..).map(|b| format!("{b:X}")).collect();
            let params = dc.sys.pvr.ta.params - last_params;
            last_params = dc.sys.pvr.ta.params;
            let idle = dc.cpu.idle_skipped - last_idle;
            last_idle = dc.cpu.idle_skipped;
            println!(
                "frame {:>6}: ta inits [{}] +{params} renders +{} [{}] idle {}k sof1 {:08X} picture {w}x{h} {:016X}{}",
                f + 1,
                inits.join(" "),
                r - last_renders,
                starts.join(" "),
                idle / 1000,
                dc.sys.pvr.get(aruangen::dc::pvr::regs::FB_R_SOF1),
                hsh,
                if hsh == last_hash { " SAME" } else { "" }
            );
            last_renders = r;
            last_hash = hsh;
        }
        if let Some((a, n)) = watch {
            let now = dc.sys.read_bytes(a, n);
            if now != watched {
                let hex: Vec<String> = now.chunks(4).map(|c| format!("{:08X}", u32::from_le_bytes([c[0], c[1], c.get(2).copied().unwrap_or(0), c.get(3).copied().unwrap_or(0)]))).collect();
                println!("watch frame {:>6}: {}", f + 1, hex.join(" "));
                watched = now;
            }
        }
        audio.extend(dc.take_audio());
        if let Some(n) = prof_every
            && f % n == n - 1
        {
            println!("frame {:>6}: {}", f + 1, dc.take_profile().line());
        }
        if let Some((p, n)) = &shots
            && f % n == n - 1
        {
            let (px, w, h) = dc.framebuffer();
            write_png(&format!("{p}{:05}.png", f + 1), px, w, h);
        }
    }
    let el = t0.elapsed().as_secs_f64();
    if pchist {
        let mut v: Vec<_> = hist.iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        let total: u64 = hist.values().sum();
        for (pc, n) in v.iter().take(30) {
            println!("pc {:08X}: {:5.1}%", pc, **n as f64 * 100.0 / total as f64);
        }
    }
    if std::env::var_os("TMULOG").is_some() {
        let oc = &dc.cpu.oc;
        println!("TMU tstr {:X} ipra {:04X}", oc.tstr, oc.ipra);
        for (i, t) in oc.tmu.iter().enumerate() {
            println!("  tmu{i} tcor {:08X} tcr {:04X} running {}", t.tcor, t.tcr, t.running);
        }
    }
    if let Ok(d) = std::env::var("SAVE") {
        std::fs::write(d, dc.save_state()).unwrap();
    }
    if let Ok(d) = std::env::var("DUMP") {
        std::fs::write(d, &dc.sys.ram[..]).unwrap();
    }
    if let Ok(d) = std::env::var("DUMPVRAM") {
        std::fs::write(d, &dc.sys.vram[..]).unwrap();
    }
    if let Ok(d) = std::env::var("DUMPAICA") {
        std::fs::write(d, &dc.sys.aica.regs).unwrap();
    }
    if let Ok(d) = std::env::var("DUMPWAVE") {
        std::fs::write(d, &dc.sys.aica.wave).unwrap();
    }
    let (px, w, h) = dc.framebuffer();
    write_png(&args[3], px, w, h);
    if let Ok(wav) = std::env::var("WAV") {
        write_wav(&wav, &audio, aruangen::dc::AUDIO_HZ);
    }
    print!("{}", dc.debug_report());
    println!(
        "renderer: {} (scale {}) {}",
        if dc.gpu_active() { "GPU" } else { "software" },
        dc.active_scale(),
        dc.gpu_note
    );
    if let Some(j) = dc.cpu.jit_stats() {
        println!(
            "SH-4 recompiler: {} blocks, {} KiB, {} runs, {} flushes, {} inline / {} through the interpreter, {} revalidated, {} conflicts, {} changed, {} links",
            j.blocks,
            j.bytes / 1024,
            j.runs,
            j.flushes,
            j.native,
            j.fallback, j.revalidated, j.conflicts, j.changed, j.links
        );
    }
    println!(
        "{frames} frames in {el:.2}s = {:.1} fps; picture {w}x{h}",
        frames as f64 / el
    );
    if dc.cpu.trace_len > 0 {
        for pc in dc.cpu.trace_pcs() {
            print!("{pc:08X} ");
        }
        println!();
    }
}
