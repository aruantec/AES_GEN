//! Nemesis's VDP Port Access Test ROM (VDPFIFOTesting, 2019): 122 tests
//! of VDP port, FIFO and DMA behaviour. Each test leaves a record in
//! 68000 RAM from $FF0000: line count, text length, data length, the
//! name, a "data present" flag, the expected data, then the data the
//! console produced. A test passes when both data blocks match.
//!
//! The ROM sits in `testdata/vdp_port_access.bin`; the test skips without
//! it. Press A once to run every test without stopping at each page.

mod common;

use aruangen::md::{Inputs, MegaDrive, button};

/// Tests that pass today (all but 16, "FIFO Wait States", which needs
/// the exact positions of the access slots in the line); none may drop
/// out.
const MUST_PASS: std::ops::RangeInclusive<u32> = 1..=122;
const KNOWN_FAILING: &[u32] = &[16];

fn be16(r: &[u8], p: usize) -> usize {
    u16::from_be_bytes([r[p], r[p + 1]]) as usize
}

/// (number, name, passed, expected, actual) for every record.
fn results(ram: &[u8]) -> Vec<(u32, String, bool, Vec<u8>, Vec<u8>)> {
    let mut out = Vec::new();
    let mut p = 0;
    let mut n = 1;
    while p + 6 < ram.len() {
        let lines = be16(ram, p);
        if lines == 0 || lines == 0xFFFF {
            break;
        }
        if lines == 0x8000 {
            p += 2;
            continue;
        }
        let (tl, dl) = (be16(ram, p + 2), be16(ram, p + 4));
        let name = String::from_utf8_lossy(&ram[p + 6..p + 6 + tl])
            .trim()
            .to_string();
        let mut q = p + 6 + tl;
        let present = be16(ram, q) != 0;
        q += 2;
        let (exp, got) = if present {
            (ram[q..q + dl].to_vec(), ram[q + dl..q + 2 * dl].to_vec())
        } else {
            (Vec::new(), Vec::new())
        };
        if present {
            q += dl;
        }
        q += dl;
        out.push((n, name, exp == got, exp, got));
        n += 1;
        p = q;
    }
    out
}

fn hex(b: &[u8]) -> String {
    b.chunks(2)
        .map(|w| format!("{:02X}{:02X}", w[0], w.get(1).copied().unwrap_or(0)))
        .collect::<Vec<_>>()
        .join(" ")
}

#[test]
fn vdp_port_access() {
    let Some(path) = common::rom("vdp_port_access.bin") else {
        return;
    };
    let mut md = MegaDrive::load(&path).unwrap();
    for f in 0..3000 {
        let pad = if (100..104).contains(&f) {
            button::A
        } else {
            0
        };
        md.set_inputs(Inputs { pads: [pad, 0] });
        md.run_frame();
    }
    let r = results(&md.bus.ram);
    let passed: Vec<u32> = r.iter().filter(|t| t.2).map(|t| t.0).collect();
    // VPA_SHOW=<n>[,<n>...] prints expected / actual data of those tests.
    let show: Vec<u32> = std::env::var("VPA_SHOW")
        .unwrap_or_default()
        .split(',')
        .filter_map(|s| s.parse().ok())
        .collect();
    for (n, name, ok, exp, got) in &r {
        println!("{n:3} {} {name}", if *ok { "pass" } else { "FAIL" });
        if show.contains(n) {
            println!("    expected {}", hex(exp));
            println!("    actual   {}", hex(got));
        }
    }
    println!("{} / {} passed", passed.len(), r.len());
    assert_eq!(r.len(), 122, "all records found");
    let lost: Vec<_> = MUST_PASS
        .filter(|n| !KNOWN_FAILING.contains(n) && !passed.contains(n))
        .collect();
    assert!(
        lost.is_empty(),
        "tests that used to pass now fail: {lost:?}"
    );
}
