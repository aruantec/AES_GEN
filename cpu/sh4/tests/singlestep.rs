//! SingleStepTests SH-4 vectors (github.com/SingleStepTests/sh4): one
//! file per encoding and FPSCR.SZ / PR combination, 500 cases each, in
//! the repository's binary `.json.bin` form. Each case runs from an
//! initial register state through four instructions (NOP, the opcode,
//! a delay-slot candidate, NOP) against a memory that answers the one
//! recorded read and checks the one recorded write.
//!
//! Location: `SH4_TESTS`, else `%LOCALAPPDATA%/AruanGEN/testdata/dc/sh4`.
//! Missing data skips the test. `SH4_ONLY=<substring>` limits the files,
//! `SH4_SHOW=n` prints the first n differences per file.

use std::path::PathBuf;

use aruangen_sh4::{Bus, Sh4};

#[derive(Clone, Default, Debug)]
struct State {
    r: [u32; 16],
    rb: [u32; 8],
    fp0: [u32; 16],
    fp1: [u32; 16],
    pc: u32,
    gbr: u32,
    sr: u32,
    ssr: u32,
    spc: u32,
    vbr: u32,
    sgr: u32,
    dbr: u32,
    macl: u32,
    mach: u32,
    pr: u32,
    fpscr: u32,
    fpul: u32,
}

#[derive(Clone, Default, Debug)]
struct Cycle {
    actions: u32,
    fetch_addr: u32,
    write_addr: u32,
    write_val: u64,
    write_size: u32,
    read_addr: u32,
    read_val: u64,
    read_size: u32,
}

struct Case {
    init: State,
    fin: State,
    cycles: Vec<Cycle>,
    opcodes: [u32; 5],
}

fn u32_at(b: &[u8], p: usize) -> u32 {
    u32::from_le_bytes(b[p..p + 4].try_into().unwrap())
}
fn u64_at(b: &[u8], p: usize) -> u64 {
    u64::from_le_bytes(b[p..p + 8].try_into().unwrap())
}

fn state(b: &[u8], p: usize) -> State {
    let v: Vec<u32> = (0..69).map(|i| u32_at(b, p + 8 + i * 4)).collect();
    let mut s = State::default();
    s.r.copy_from_slice(&v[0..16]);
    s.rb.copy_from_slice(&v[16..24]);
    s.fp0.copy_from_slice(&v[24..40]);
    s.fp1.copy_from_slice(&v[40..56]);
    s.pc = v[56];
    s.gbr = v[57];
    s.sr = v[58];
    s.ssr = v[59];
    s.spc = v[60];
    s.vbr = v[61];
    s.sgr = v[62];
    s.dbr = v[63];
    s.macl = v[64];
    s.mach = v[65];
    s.pr = v[66];
    s.fpscr = v[67];
    s.fpul = v[68];
    s
}

fn parse(b: &[u8]) -> Vec<Case> {
    let mut out = Vec::new();
    let mut p = 0;
    while p + 4 <= b.len() {
        let size = u32_at(b, p) as usize;
        if size == 0 {
            break;
        }
        let mut q = p + 4;
        let init = state(b, q);
        q += u32_at(b, q) as usize;
        let fin = state(b, q);
        q += u32_at(b, q) as usize;
        let csz = u32_at(b, q) as usize;
        let mut c = q + 12;
        let mut cycles = Vec::new();
        for _ in 0..4 {
            cycles.push(Cycle {
                actions: u32_at(b, c),
                fetch_addr: u32_at(b, c + 4),
                write_addr: u32_at(b, c + 12),
                write_val: u64_at(b, c + 16),
                write_size: u32_at(b, c + 24),
                read_addr: u32_at(b, c + 28),
                read_val: u64_at(b, c + 32),
                read_size: u32_at(b, c + 40),
            });
            c += 44;
        }
        q += csz;
        let mut opcodes = [0u32; 5];
        for (i, o) in opcodes.iter_mut().enumerate() {
            *o = u32_at(b, q + 8 + i * 4);
        }
        out.push(Case {
            init,
            fin,
            cycles,
            opcodes,
        });
        p += size;
    }
    out
}

struct TestBus<'a> {
    case: &'a Case,
    base: u32,
    fetches: usize,
    errors: Vec<String>,
    did_read: bool,
    did_write: bool,
}

impl TestBus<'_> {
    fn read(&mut self, a: u32, size: u32) -> u64 {
        self.did_read = true;
        match self.case.cycles.iter().find(|c| c.actions & 1 != 0) {
            Some(c) => {
                if c.read_addr != a || c.read_size != size {
                    self.errors.push(format!(
                        "read {a:08X}/{size} expected {:08X}/{}",
                        c.read_addr, c.read_size
                    ));
                }
                c.read_val
            }
            None => {
                self.errors.push(format!("unexpected read {a:08X}/{size}"));
                0
            }
        }
    }
    fn write(&mut self, a: u32, v: u64, size: u32) {
        self.did_write = true;
        match self.case.cycles.iter().find(|c| c.actions & 2 != 0) {
            Some(c) => {
                let mask = if size == 8 {
                    u64::MAX
                } else {
                    (1u64 << (size * 8)) - 1
                };
                if c.write_addr != a || c.write_size != size || c.write_val & mask != v & mask {
                    self.errors.push(format!(
                        "write {a:08X}={v:X}/{size} expected {:08X}={:X}/{}",
                        c.write_addr, c.write_val, c.write_size
                    ));
                }
            }
            None => self
                .errors
                .push(format!("unexpected write {a:08X}={v:X}/{size}")),
        }
    }
}

impl Bus for TestBus<'_> {
    fn read8(&mut self, a: u32) -> u8 {
        self.read(a, 1) as u8
    }
    fn read16(&mut self, a: u32) -> u16 {
        self.read(a, 2) as u16
    }
    fn read32(&mut self, a: u32) -> u32 {
        self.read(a, 4) as u32
    }
    fn read64(&mut self, a: u32) -> u64 {
        self.read(a, 8)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.write(a, v as u64, 1)
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.write(a, v as u64, 2)
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.write(a, v as u64, 4)
    }
    fn write64(&mut self, a: u32, v: u64) {
        self.write(a, v, 8)
    }
    fn fetch16(&mut self, a: u32) -> u16 {
        if let Some(c) = self.case.cycles.get(self.fetches)
            && c.fetch_addr != a
        {
            self.errors
                .push(format!("fetch {a:08X} expected {:08X}", c.fetch_addr));
        }
        self.fetches += 1;
        self.peek16(a)
    }
    fn peek16(&mut self, a: u32) -> u16 {
        let k = a.wrapping_sub(self.base) / 2;
        let i = if a >= self.base && k <= 3 {
            k as usize
        } else {
            4
        };
        self.case.opcodes[i] as u16
    }
}

/// Float comparison with the tolerance the vectors' README describes
/// (their generator's host FPU and ours may round the last bit apart).
fn float_ok(mine: u32, theirs: u32) -> bool {
    if mine == theirs {
        return true;
    }
    let (a, b) = (f32::from_bits(mine), f32::from_bits(theirs));
    if a.is_nan() && b.is_nan() {
        return true;
    }
    let d = mine.wrapping_sub(theirs);
    if !(5..=0xFFFF_FFFD).contains(&d) {
        return true;
    }
    (b - a).abs() < 1e-7
}

fn compare(cpu: &Sh4, f: &State, double: bool) -> Vec<String> {
    let mut e = Vec::new();
    let mut chk = |name: &str, mine: u32, theirs: u32| {
        if mine != theirs {
            e.push(format!("{name}: {mine:08X} expected {theirs:08X}"));
        }
    };
    for i in 0..16 {
        chk(&format!("R{i}"), cpu.r[i], f.r[i]);
    }
    for i in 0..8 {
        chk(&format!("R{i}_BANK"), cpu.rb[i], f.rb[i]);
    }
    chk("PC", cpu.pc, f.pc);
    chk("GBR", cpu.gbr, f.gbr);
    chk("SR", cpu.sr, f.sr);
    chk("SSR", cpu.ssr, f.ssr);
    chk("SPC", cpu.spc, f.spc);
    chk("VBR", cpu.vbr, f.vbr);
    chk("SGR", cpu.sgr, f.sgr);
    chk("DBR", cpu.dbr, f.dbr);
    chk("MACL", cpu.macl, f.macl);
    chk("MACH", cpu.mach, f.mach);
    chk("PR", cpu.pr, f.pr);
    // FPSCR bits 31-22 do not exist; the generator kept them.
    chk("FPSCR", cpu.fpscr, f.fpscr & 0x003F_FFFF);
    chk("FPUL", cpu.fpul, f.fpul);
    for (bank, mine, theirs) in [("FR", &cpu.fr, &f.fp1), ("XF", &cpu.xf, &f.fp0)] {
        if double {
            for i in (0..16).step_by(2) {
                let m = (mine[i] as u64) << 32 | mine[i + 1] as u64;
                let t = (theirs[i] as u64) << 32 | theirs[i + 1] as u64;
                let (a, b) = (f64::from_bits(m), f64::from_bits(t));
                if m != t && !(a.is_nan() && b.is_nan()) && (a - b).abs() > b.abs() * 1e-12 {
                    e.push(format!("{bank}{i}:{} {m:016X} expected {t:016X}", i + 1));
                }
            }
        } else {
            for i in 0..16 {
                if !float_ok(mine[i], theirs[i]) {
                    e.push(format!(
                        "{bank}{i}: {:08X} expected {:08X}",
                        mine[i], theirs[i]
                    ));
                }
            }
        }
    }
    e
}

fn run_case(case: &Case) -> Vec<String> {
    let mut cpu = Sh4::new();
    cpu.flat = true;
    let s = &case.init;
    cpu.r = s.r;
    cpu.rb = s.rb;
    // The generator dumps the banks as (XF, FR).
    cpu.fr = s.fp1;
    cpu.xf = s.fp0;
    cpu.pc = s.pc;
    cpu.gbr = s.gbr;
    cpu.sr = s.sr;
    cpu.ssr = s.ssr;
    cpu.spc = s.spc;
    cpu.vbr = s.vbr;
    cpu.sgr = s.sgr;
    cpu.dbr = s.dbr;
    cpu.macl = s.macl;
    cpu.mach = s.mach;
    cpu.pr = s.pr;
    cpu.fpscr = s.fpscr;
    cpu.fpul = s.fpul;
    cpu.oc.irq_prio = 0;
    let mut bus = TestBus {
        case,
        base: s.pc,
        fetches: 0,
        errors: Vec::new(),
        did_read: false,
        did_write: false,
    };
    let mut guard = 0;
    while bus.fetches < 4 && guard < 8 {
        cpu.step(&mut bus);
        guard += 1;
    }
    let mut e = bus.errors;
    if !bus.did_read && case.cycles.iter().any(|c| c.actions & 1 != 0) {
        e.push("missing read".into());
    }
    if !bus.did_write && case.cycles.iter().any(|c| c.actions & 2 != 0) {
        e.push("missing write".into());
    }
    // Double-precision results are compared as doubles.
    let double = case.fin.fpscr & (1 << 19) != 0;
    e.extend(compare(&cpu, &case.fin, double));
    e
}

fn dir() -> Option<PathBuf> {
    let d = match std::env::var("SH4_TESTS") {
        Ok(d) => PathBuf::from(d),
        Err(_) => {
            PathBuf::from(std::env::var("LOCALAPPDATA").ok()?).join("AruanGEN/testdata/dc/sh4")
        }
    };
    d.is_dir().then_some(d)
}

/// Files the generator got wrong (it ran on another emulator, not on a
/// console): skipped entirely.
const SKIP: &[(&str, &str)] = &[
    (
        "0000000000011011_sz0_pr0",
        "SLEEP: the generator leaves the PC on the SLEEP",
    ),
    (
        "11000011iiiiiiii_sz0_pr0",
        "TRAPA: the generator does not take the trap",
    ),
    (
        "1111nnn010101101_sz0_pr0",
        "FCNVSD with PR = 0 is undefined on the SH-4",
    ),
    (
        "1111mmm010111101_sz0_pr0",
        "FCNVDS with PR = 0 is undefined on the SH-4",
    ),
];

/// Files with a known number of differences, all at the edges of the
/// generator's host floating point: its round-to-zero overflows (max
/// finite instead of infinity), denormal flushing, FTRC of positive
/// out-of-range values (0x7FFFFF80, the manual says 0x7FFFFFFF) and of
/// NaN (0, the manual says 0x80000000), the sign of infinities in FIPR /
/// FTRV sums. A file may not get worse than this.
const BUDGET: &[(&str, usize)] = &[
    ("1111mmmm00111101_sz0_pr0", 100),
    ("1111nn0111111101_sz0_pr0", 30),
    ("1111nnmm11101101_sz0_pr0", 7),
    ("1111nnn0mmm00010_sz0_pr1", 32),
    ("1111nnn0mmm00011_sz0_pr1", 14),
    ("1111nnnnmmmm0011_sz0_pr0", 2),
];

#[test]
fn singlestep_vectors() {
    let Some(dir) = dir() else {
        eprintln!("skipping: SH-4 vectors not found");
        return;
    };
    let only = std::env::var("SH4_ONLY").ok();
    let show: usize = std::env::var("SH4_SHOW")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let mut files: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.to_string_lossy().ends_with(".json.bin"))
        .collect();
    files.sort();
    let (mut total, mut failed_files) = (0usize, Vec::new());
    for f in &files {
        let name = f
            .file_name()
            .unwrap()
            .to_string_lossy()
            .replace(".json.bin", "");
        if let Some(o) = &only
            && !name.contains(o.as_str())
        {
            continue;
        }
        if SKIP.iter().any(|(k, _)| *k == name) {
            continue;
        }
        let cases = parse(&std::fs::read(f).unwrap());
        let mut bad = 0;
        let mut shown = 0;
        for (i, c) in cases.iter().enumerate() {
            // DIV1 Rn,Rn: the generator divides by the shifted value.
            let op = c.opcodes[1];
            if op & 0xF00F == 0x3004 && (op >> 8) & 0xF == (op >> 4) & 0xF {
                continue;
            }
            let e = run_case(c);
            total += 1;
            if !e.is_empty() {
                bad += 1;
                if shown < show {
                    shown += 1;
                    eprintln!("{name} #{i} op {:04X}: {}", c.opcodes[1], e.join("; "));
                }
            }
        }
        let allowed = BUDGET.iter().find(|(k, _)| *k == name).map_or(0, |b| b.1);
        if bad > allowed {
            failed_files.push(format!("{name}: {bad}/{}", cases.len()));
        }
    }
    eprintln!("{total} cases, {} files with failures", failed_files.len());
    for f in &failed_files {
        eprintln!("  {f}");
    }
    assert!(failed_files.is_empty(), "SH-4 vectors failed");
}
