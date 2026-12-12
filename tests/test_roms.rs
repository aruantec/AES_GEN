//! Public Mega Drive test ROMs that report on screen (`testdata/*.bin`;
//! each test skips when its ROM is absent). Download sources: the test
//! ROM collection listed in AGENTS.md.

mod common;

use aruangen::md::{Inputs, MegaDrive, button};

fn run(name: &str, frames: u32, press: &[(u32, u32, u16)]) -> Option<MegaDrive> {
    let path = common::rom(name)?;
    let mut md = MegaDrive::load(&path).unwrap();
    for f in 0..frames {
        let pad = press
            .iter()
            .filter(|p| f >= p.0 && f < p.1)
            .fold(0, |a, p| a | p.2);
        md.set_inputs(Inputs { pads: [pad, 0] });
        md.run_frame();
    }
    Some(md)
}

fn rgb(p: u32) -> (u32, u32, u32) {
    (p >> 16 & 0xFF, p >> 8 & 0xFF, p & 0xFF)
}

fn count(md: &MegaDrive, f: impl Fn(u32, u32, u32) -> bool) -> usize {
    md.framebuffer()
        .0
        .iter()
        .filter(|&&p| {
            let (r, g, b) = rgb(p);
            f(r, g, b)
        })
        .count()
}

/// Nemesis's sprite masking / overflow ROM: nine cases per mode, each a
/// PASS / tick drawn in green or white over a red FAIL that the correct
/// masking hides.
#[test]
fn sprite_masking_and_overflow() {
    for (mode, press) in [("H32", vec![]), ("H40", vec![(100, 130, button::C)])] {
        let Some(md) = run("sprite_masking.bin", 300, &press) else {
            return;
        };
        let red = count(&md, |r, g, b| r > 180 && g < 80 && b < 80);
        assert_eq!(red, 0, "{mode}: a FAIL marker is visible");
        let green = count(&md, |r, g, b| g > 180 && r < 80 && b < 80);
        assert!(green > 100, "{mode}: the result column is drawn");
    }
}

/// flamewing's 68000 BCD verifier: ABCD / SBCD / NBCD over all operands;
/// the error counters on screen must be zero. The counters are drawn
/// from RAM words at the start of its results table (checked through the
/// screen: no red text).
#[test]
fn bcd_verifier() {
    let Some(md) = run("bcd_verifier.bin", 600, &[]) else {
        return;
    };
    let red = count(&md, |r, g, b| r > 180 && g < 80 && b < 80);
    assert_eq!(red, 0);
}

/// r57shell's opcode size test: two CRC indicators, green when right.
#[test]
fn m68k_opcode_sizes() {
    let Some(md) = run("opcode_sizes.bin", 900, &[]) else {
        return;
    };
    let (px, w, h) = md.framebuffer();
    let bottom = &px[(h - 32) * w..];
    let red = bottom
        .iter()
        .filter(|&&p| rgb(p).0 > 180 && rgb(p).1 < 80)
        .count();
    let green = bottom
        .iter()
        .filter(|&&p| rgb(p).1 > 180 && rgb(p).0 < 80)
        .count();
    assert_eq!(red, 0, "a CRC indicator is red");
    assert!(green >= 2 * 32, "both CRC indicators green");
}

/// Charles MacDonald's illegal-opcode test turns the screen green when
/// every illegal opcode raised its exception.
#[test]
fn m68k_illegal_opcodes() {
    let Some(md) = run("illegal_ops.bin", 300, &[]) else {
        return;
    };
    let n = md.framebuffer().0.len();
    let green = count(&md, |r, g, b| g > 180 && r < 80 && b < 80);
    assert!(green > n * 9 / 10, "{green} of {n} green");
}
