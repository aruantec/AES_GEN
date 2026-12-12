//! 32X tests on the owner's library (`MARS_GAMES`, default
//! `F:\Gaming\Games\Consoles\Sega\32X`, zips read-only) and the public
//! 32X 240p test suite (`%LOCALAPPDATA%/AruanGEN/testdata/32x` or
//! `MARS_TEST_ROMS`). Each test skips when its file is absent.

use std::path::PathBuf;

use aruangen::mars::{Bios32x, Mars, is_32x_image};
use aruangen::md::{Cart, Inputs, button};

fn game(zip: &str) -> Option<PathBuf> {
    let dir =
        std::env::var("MARS_GAMES").unwrap_or_else(|_| r"F:\Gaming\Games\Consoles\Sega\32X".into());
    let p = PathBuf::from(dir).join(zip);
    if p.is_file() {
        Some(p)
    } else {
        eprintln!("skipping: {} not found", p.display());
        None
    }
}

fn test_rom(name: &str) -> Option<PathBuf> {
    let dir = match std::env::var("MARS_TEST_ROMS") {
        Ok(d) => PathBuf::from(d),
        Err(_) => PathBuf::from(std::env::var("LOCALAPPDATA").ok()?)
            .join("AruanGEN")
            .join("testdata")
            .join("32x"),
    };
    let p = dir.join(name);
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

fn colours(px: &[u32]) -> usize {
    let mut c: Vec<u32> = px.iter().step_by(3).copied().collect();
    c.sort_unstable();
    c.dedup();
    c.len()
}

fn run(m: &mut Mars, frames: u32, start_at: &[u32]) -> Vec<i16> {
    let mut audio = Vec::new();
    for f in 0..frames {
        let s = start_at.iter().any(|&a| f >= a && f < a + 4);
        m.set_inputs(Inputs {
            pads: [if s { button::START } else { 0 }, 0],
        });
        m.run_frame();
        audio.extend(m.take_audio());
    }
    audio
}

/// The 240p test suite (everything on the 32X layer) reaches its menu.
#[test]
fn test_suite_240p_menu() {
    let Some(p) = test_rom("240pSuite_32X_1.0.32x") else {
        return;
    };
    let mut m = Mars::load(&p).unwrap();
    run(&mut m, 600, &[]);
    let (px, w, h) = m.framebuffer();
    assert_eq!((w, h), (320, 224));
    assert!(m.adapter().s.vdp.any_shown(224));
    assert!(colours(px) > 8, "menu drawn");
}

/// Knuckles' Chaotix: the title screen (32X picture over the Mega
/// Drive's) with PWM + FM sound; battery RAM present.
#[test]
fn chaotix_title() {
    let Some(p) = game("Knuckles' Chaotix.zip") else {
        return;
    };
    let mut m = Mars::load(&p).unwrap();
    let audio = run(&mut m, 700, &[]);
    let (px, _, _) = m.framebuffer();
    assert!(colours(px) > 40, "title screen");
    assert!(audio.iter().any(|&s| s.abs() > 4000), "sound");
    assert!(m.nvram().is_some());
}

/// A savestate brings back the frame on screen and replays exactly.
#[test]
fn savestate_round_trip_is_exact() {
    let Some(p) = game("Virtua Racing Deluxe.zip") else {
        return;
    };
    let mut m = Mars::load(&p).unwrap();
    run(&mut m, 600, &[]);
    let st = m.save_state();
    let shown = hash(m.framebuffer().0);
    let a1 = run(&mut m, 90, &[30]);
    let h1 = hash(m.framebuffer().0);
    let mut n = Mars::load(&p).unwrap();
    n.load_state(&st).unwrap();
    assert_eq!(hash(n.framebuffer().0), shown);
    let a2 = run(&mut n, 90, &[30]);
    assert_eq!(hash(n.framebuffer().0), h1);
    assert_eq!(a1, a2);
}

/// Every 32X image in the library boots and shows a 32X picture, with
/// the built-in start-up (and with Sega's boot ROMs when `MARS_BIOS`
/// names their folder).
#[test]
#[ignore]
fn library_survey() {
    let dir =
        std::env::var("MARS_GAMES").unwrap_or_else(|_| r"F:\Gaming\Games\Consoles\Sega\32X".into());
    let Ok(rd) = std::fs::read_dir(&dir) else {
        return;
    };
    let bios = std::env::var("MARS_BIOS")
        .ok()
        .map(|d| Bios32x::from_dir(d.as_ref()).unwrap());
    let mut bad = Vec::new();
    for e in rd.filter_map(|e| e.ok()) {
        let p = e.path();
        if !p.is_file() {
            continue;
        }
        let Ok(cart) = Cart::load(&p) else { continue };
        if !is_32x_image(&cart.rom) {
            continue;
        }
        let mut m = Mars::new(cart, None, bios.clone());
        let mut shown = false;
        for f in 0..900u32 {
            let pad = if f >= 300 && f % 60 < 4 {
                button::START
            } else {
                0
            };
            m.set_inputs(Inputs { pads: [pad, 0] });
            m.run_frame();
            shown |= m.adapter().s.vdp.any_shown(224);
        }
        let illegal = m.adapter().cpu.iter().any(|c| c.cpu.illegal.is_some());
        println!(
            "{:40} 32X picture {shown} illegal {illegal}",
            p.file_name().unwrap().to_string_lossy()
        );
        if !shown || illegal {
            bad.push(p);
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}
