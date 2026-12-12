//! Tests on commercial games from the owner's library (`MD_GAMES`, default
//! `F:\Gaming\Games\Consoles\Sega\Genesis`, zips read-only). Each test
//! skips when its game is absent.

use std::path::PathBuf;

use aruangen::md::{Inputs, MegaDrive, button};

fn game(zip: &str) -> Option<PathBuf> {
    let dir = std::env::var("MD_GAMES")
        .unwrap_or_else(|_| r"F:\Gaming\Games\Consoles\Sega\Genesis".into());
    let p = PathBuf::from(dir).join(zip);
    if p.is_file() {
        Some(p)
    } else {
        eprintln!("skipping: {} not found", p.display());
        None
    }
}

fn hash(px: &[u32]) -> u64 {
    px.iter().fold(0xcbf2_9ce4_8422_2325, |h, &v| {
        (h ^ v as u64).wrapping_mul(0x100_0000_01b3)
    })
}

fn run(md: &mut MegaDrive, frames: u32, start_at: &[u32]) -> Vec<i16> {
    let mut audio = Vec::new();
    for f in 0..frames {
        let s = start_at.iter().any(|&a| f >= a && f < a + 4);
        md.set_inputs(Inputs {
            pads: [if s { button::START } else { 0 }, 0],
        });
        md.run_frame();
        audio.extend(md.take_audio());
    }
    audio
}

/// A savestate brings back the picture on screen and replays the same
/// frames and sound afterwards.
#[test]
fn savestate_round_trip_is_exact() {
    let Some(p) = game("SONIC1.ZIP") else { return };
    let mut md = MegaDrive::load(&p).unwrap();
    run(&mut md, 500, &[400]);
    let state = md.save_state();
    let shown = hash(md.framebuffer().0);
    let a1 = run(&mut md, 120, &[]);
    let h1 = hash(md.framebuffer().0);

    // Into a fresh console: the saved frame is on screen at once.
    let mut other = MegaDrive::load(&p).unwrap();
    other.load_state(&state).unwrap();
    assert_eq!(
        hash(other.framebuffer().0),
        shown,
        "frame on screen restored"
    );
    let a2 = run(&mut other, 120, &[]);
    assert_eq!(
        hash(other.framebuffer().0),
        h1,
        "same frames after the load"
    );
    assert_eq!(a1, a2, "same sound after the load");

    // A damaged state leaves the machine as it was.
    let before = hash(other.framebuffer().0);
    assert!(other.load_state(&state[..state.len() / 2]).is_err());
    assert_eq!(hash(other.framebuffer().0), before);
}

/// Sonic 1's title screen music: sound comes out, no clipping.
#[test]
fn sonic1_title_has_sound() {
    let Some(p) = game("SONIC1.ZIP") else { return };
    let mut md = MegaDrive::load(&p).unwrap();
    let a = run(&mut md, 900, &[]);
    let peak = a.iter().map(|&v| (v as i32).abs()).max().unwrap();
    assert!(peak > 4000 && peak < 32767, "peak {peak}");
    // 48 kHz stereo at the NTSC frame rate.
    let per_frame = a.len() as f64 / 2.0 / 900.0;
    assert!(
        (per_frame - 48_000.0 / md.refresh_rate()).abs() < 2.0,
        "{per_frame}"
    );
}

/// Boot every game in the library for 15 seconds (pressing through title
/// screens): none may panic or halt the 68000. Slow; run with
/// `cargo test --release --test games -- --ignored --nocapture`. The
/// `mdsurvey` example gives the fuller per-game report (pictures, sound,
/// speed).
#[test]
#[ignore]
fn library_survey() {
    let dir = PathBuf::from(
        std::env::var("MD_GAMES")
            .unwrap_or_else(|_| r"F:\Gaming\Games\Consoles\Sega\Genesis".into()),
    );
    let Ok(rd) = std::fs::read_dir(&dir) else {
        eprintln!("skipping: {} not found", dir.display());
        return;
    };
    let mut files: Vec<_> = rd.filter_map(|e| e.ok()).map(|e| e.path()).collect();
    files.sort();
    let mut bad = Vec::new();
    for p in files {
        let Ok(mut md) = MegaDrive::load(&p) else {
            println!("{}: does not load", p.display());
            continue;
        };
        let ok = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            run(&mut md, 900, &[300, 500, 700]);
        }))
        .is_ok();
        if !ok || md.cpu.halted {
            bad.push(p.display().to_string());
        }
    }
    assert!(bad.is_empty(), "panicked or halted: {bad:?}");
}

/// Old archive formats in the library: an imploded entry (PKZIP 1.x) and
/// an archive with bytes in front of it.
#[test]
fn old_zip_variants_load() {
    for (zip, title) in [
        ("VECTOR2.ZIP", "VECTORMAN 2"),
        ("CAPTAINA.ZIP", "AVENGERS"),
        ("SMASHTV.ZIP", "SMASH T.V."),
    ] {
        let Some(p) = game(zip) else { continue };
        let md = MegaDrive::load(&p).unwrap();
        assert_eq!(md.title(), title, "{zip}");
    }
}
