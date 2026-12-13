//! `dcinfo <image>...`: tracks, boot area, IP.BIN fields and the boot
//! program of Dreamcast disc images (.gdi / .cdi). `LIST=1` also lists
//! every file of the boot area's ISO 9660 tree (path, LBA, size);
//! `EXTRACT=<root file>=<out>` copies a root-directory file (or
//! `<lba>:<bytes>`, any file of a `LIST`) out.
use std::path::Path;

use aruangen::dc::disc::Disc;

fn main() {
    for a in std::env::args().skip(1) {
        println!("== {a}");
        let mut d = match Disc::open(Path::new(&a)) {
            Ok(d) => d,
            Err(e) => {
                println!("  error: {e}");
                continue;
            }
        };
        for t in &d.tracks {
            println!(
                "  track {:2} lba {:6} sectors {:7} {} mode {} session {}",
                t.number,
                t.lba,
                t.sectors,
                if t.audio { "audio" } else { "data " },
                t.mode,
                t.session
            );
        }
        println!("  gd {} boot lba {:?}", d.gd, d.boot_lba());
        match d.ip_bin() {
            Some(ip) => {
                let s =
                    |r: std::ops::Range<usize>| String::from_utf8_lossy(&ip[r]).trim().to_string();
                println!("  hardware {:?} maker {:?}", s(0..16), s(16..32));
                println!(
                    "  device {:?} area {:?} peripherals {:?}",
                    s(32..48),
                    s(48..56),
                    s(56..64)
                );
                println!(
                    "  product {:?} version {:?} date {:?}",
                    s(64..74),
                    s(74..80),
                    s(80..96)
                );
                println!("  boot file {:?} company {:?}", s(96..112), s(112..128));
                println!("  title {:?}", s(128..256));
                let boot = s(96..112);
                match d.find_file(&boot) {
                    Some((lba, size)) => println!("  {boot}: lba {lba} size {size}"),
                    None => println!("  {boot}: NOT FOUND"),
                }
            }
            None => println!("  no IP.BIN"),
        }
        if let Ok(x) = std::env::var("EXTRACT")
            && let Some((name, out)) = x.split_once('=')
        {
            let at = name
                .split_once(':')
                .and_then(|(l, n)| Some((l.parse().ok()?, n.parse().ok()?)))
                .or_else(|| d.find_file(name));
            match at.and_then(|(lba, size)| d.read_file(lba, size)) {
                Some(data) => std::fs::write(out, data).unwrap(),
                None => println!("  {name}: NOT FOUND"),
            }
        }
        if std::env::var_os("LIST").is_some() {
            list_files(&mut d);
        }
    }
}

fn rd32(b: &[u8], p: usize) -> u32 {
    u32::from_le_bytes([b[p], b[p + 1], b[p + 2], b[p + 3]])
}

/// Walk the ISO 9660 tree of the boot area and print every file.
fn list_files(d: &mut Disc) {
    let Some(base) = d.boot_lba() else { return };
    let mut pvd = [0u8; 2048];
    if !d.read_sector(base + 16, &mut pvd) || &pvd[1..6] != b"CD001" {
        return;
    }
    let mut stack = vec![(String::new(), rd32(&pvd, 156 + 2), rd32(&pvd, 156 + 10))];
    let mut seen = std::collections::HashSet::new();
    while let Some((path, lba, size)) = stack.pop() {
        if !seen.insert(lba) {
            continue;
        }
        let mut sec = [0u8; 2048];
        for s in 0..size.div_ceil(2048) {
            if !d.read_sector(lba + s, &mut sec) {
                break;
            }
            let mut p = 0;
            while p < 2048 {
                let len = sec[p] as usize;
                if len == 0 || p + len > 2048 {
                    break;
                }
                let nl = sec[p + 32] as usize;
                let raw = &sec[p + 33..(p + 33 + nl).min(2048)];
                let (flba, fsize, dir) = (rd32(&sec, p + 2), rd32(&sec, p + 10), sec[p + 25] & 2 != 0);
                p += len;
                if raw == [0] || raw == [1] {
                    continue;
                }
                let n = String::from_utf8_lossy(raw);
                let n = n.split(';').next().unwrap_or("");
                let full = format!("{path}/{n}");
                if dir {
                    stack.push((full, flba, fsize));
                } else {
                    println!("  file {full} lba {flba} size {fsize}");
                }
            }
        }
    }
}
