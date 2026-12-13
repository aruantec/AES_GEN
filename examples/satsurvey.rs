//! `satsurvey <dir> [frames] [shots dir]`: boot every Saturn image in a
//! folder (one per game folder: .cue > .ccd > .mds > .iso / .bin, plus
//! .7z / .zip archives) and print one line each: fps, the flags
//! EXCEPTION / UNKNOWN[...] / NOPIC (last picture black) / STATIC (the
//! picture did not change over the last 10 s) / SILENT, and the last
//! picture. The pad follows a schedule that gets most games past their
//! titles: Start for a moment every 4 s; after 20 s A, C and Start take
//! turns every second. With a shots dir, `SHOTS=<n>` pictures per game
//! are written spread over the run (default 6) plus the last one, and
//! the first second with sound is printed. `ONLY=<text>` /
//! `SKIP=<text>` filter by name.
use std::path::{Path, PathBuf};
use std::time::Instant;

use aruangen::saturn::smpc::pad;
use aruangen::saturn::{Inputs, Saturn};

#[path = "satshot.rs"]
#[allow(dead_code)]
mod shot;

fn images(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let Ok(rd) = std::fs::read_dir(dir) else { return out };
    let mut entries: Vec<PathBuf> = rd.flatten().map(|e| e.path()).collect();
    entries.sort();
    for p in entries {
        if p.is_dir() {
            let n = p.file_name().unwrap().to_string_lossy().to_lowercase();
            if n == "media" || n.contains("bios") || n.contains("batch cia") {
                continue;
            }
            out.push(p);
        } else {
            let ext = p.extension().map(|e| e.to_string_lossy().to_lowercase()).unwrap_or_default();
            if ["7z", "zip", "cue", "ccd", "iso", "rar"].contains(&ext.as_str()) {
                out.push(p);
            }
        }
    }
    out
}

/// Pad 1 at frame `f`: Start for 6 frames every 4 s; after 20 s A, C
/// and Start in turn, 6 frames every second.
fn schedule(f: u64) -> u16 {
    let mut p = 0;
    if f % 240 >= 200 && f % 240 < 206 {
        p |= pad::START;
    }
    if f >= 1200 && f % 60 >= 30 && f % 60 < 36 {
        p |= [pad::A, pad::C, pad::START][(f / 60 % 3) as usize];
    }
    p
}

fn hash(px: &[u32]) -> u64 {
    px.iter().fold(0xcbf29ce484222325u64, |h, &p| (h ^ p as u64).wrapping_mul(0x100000001b3))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir = PathBuf::from(&args[1]);
    let frames: u64 = args.get(2).and_then(|v| v.parse().ok()).unwrap_or(3600);
    let nshots: u64 = std::env::var("SHOTS").ok().and_then(|v| v.parse().ok()).unwrap_or(6).max(1);
    let shots = args.get(3).map(PathBuf::from);
    let only = std::env::var("ONLY").ok();
    let skip = std::env::var("SKIP").ok();
    for img in images(&dir) {
        let name = img.file_name().unwrap().to_string_lossy().to_string();
        if only.as_ref().is_some_and(|o| !name.contains(o.as_str())) || skip.as_ref().is_some_and(|s| name.contains(s.as_str())) {
            continue;
        }
        if let Err(e) = aruangen::saturn::disc::check_file(&img).or(if img.is_dir() { Ok(()) } else { Err(String::new()) }) {
            if !img.is_dir() {
                println!("{name}: REFUSED {e}");
                continue;
            }
        }
        let t = Instant::now();
        let mut sat = match Saturn::load(&img) {
            Ok(s) => s,
            Err(e) => {
                println!("{name}: LOAD ERROR {e}");
                continue;
            }
        };
        let mut peak = 0u16;
        let mut first_sound: Option<u64> = None;
        let mut first_exception: Option<u64> = None;
        let mut hashes = std::collections::VecDeque::new();
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            for f in 0..frames {
                sat.set_inputs(Inputs { pads: [schedule(f), 0] });
                sat.run_frame();
                for v in sat.take_audio() {
                    peak = peak.max(v.unsigned_abs());
                }
                if first_exception.is_none() && !sat.bus.exceptions.is_empty() {
                    first_exception = Some(f);
                }
                if first_sound.is_none() && peak >= 64 {
                    first_sound = Some(f / 60);
                }
                if let Some(d) = &shots
                    && f > 0
                    && f % (frames / nshots).max(1) == 0
                {
                    let _ = std::fs::create_dir_all(d);
                    let (px, w, h) = sat.framebuffer();
                    let n = format!("{}_{f:05}.png", name.replace(['/', '\\'], "_"));
                    shot::write_png(&d.join(n).to_string_lossy(), px, w, h);
                }
                if f % 60 == 0 {
                    let (px, _, _) = sat.framebuffer();
                    hashes.push_back(hash(px));
                    if hashes.len() > 10 {
                        hashes.pop_front();
                    }
                }
            }
        }));
        let el = t.elapsed();
        let mut flags = Vec::new();
        if r.is_err() {
            flags.push("PANIC".to_string());
        }
        if !sat.bus.exceptions.is_empty() {
            flags.push(format!("EXCEPTION({} at frame {})", sat.bus.exceptions[0], first_exception.unwrap_or(0)));
        }
        if !sat.bus.unknown.is_empty() {
            let u: Vec<String> = sat.bus.unknown.keys().map(|a| format!("{a:X}")).collect();
            flags.push(format!("UNKNOWN[{}]", u.join(" ")));
        }
        let (px, w, h) = sat.framebuffer();
        let lit = px.iter().filter(|&&p| p & 0xF0F0F0 != 0).count();
        if lit < px.len() / 100 {
            flags.push("NOPIC".into());
        }
        if hashes.len() >= 10 && hashes.iter().all(|&x| x == hashes[0]) {
            flags.push("STATIC".into());
        }
        if peak < 64 {
            flags.push("SILENT".into());
        }
        if let Some(d) = &shots {
            let _ = std::fs::create_dir_all(d);
            let f = d.join(format!("{}.png", name.replace(['/', '\\'], "_")));
            shot::write_png(&f.to_string_lossy(), px, w, h);
        }
        println!(
            "{name}: {} ({}) {:.0} fps {}x{} master {:08X} slave {} sound from {} {}",
            sat.title(),
            sat.product(),
            frames as f64 / el.as_secs_f64(),
            w,
            h,
            sat.master.cpu.pc,
            if sat.slave_on { format!("{:08X}", sat.slave.cpu.pc) } else { "off".into() },
            first_sound.map_or("-".into(), |s| format!("{s} s")),
            flags.join(" ")
        );
    }
}
