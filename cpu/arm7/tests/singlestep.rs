//! SingleStepTests ARM7TDMI vectors (github.com/SingleStepTests/ARM7TDMI,
//! `v1/arm_*.json.bin`): each case runs one ARM-state instruction from a
//! register state against a memory answering the recorded reads and
//! checks the recorded writes. Thumb files are not used.
//!
//! Location: `ARM7_TESTS`, else `%LOCALAPPDATA%/AruanGEN/testdata/dc/arm7`.
//! `ARM7_ONLY=<substring>`, `ARM7_SHOW=n` as in the SH-4 runner.

use std::path::PathBuf;

use aruangen_arm7::{Arm7, Bus};

#[derive(Clone, Default, Debug)]
struct State {
    r: [u32; 16],
    fiq: [u32; 7],
    svc: [u32; 2],
    abt: [u32; 2],
    irq: [u32; 2],
    und: [u32; 2],
    cpsr: u32,
    spsr: [u32; 5],
}

#[derive(Clone, Debug)]
struct Tr {
    kind: u32,
    size: u32,
    addr: u32,
    data: u32,
}

struct Case {
    init: State,
    fin: State,
    trs: Vec<Tr>,
    opcode: u32,
    base: u32,
}

fn u32_at(b: &[u8], p: usize) -> u32 {
    u32::from_le_bytes(b[p..p + 4].try_into().unwrap())
}

fn state(b: &[u8], p: usize) -> State {
    let v: Vec<u32> = (0..40).map(|i| u32_at(b, p + 8 + i * 4)).collect();
    let mut s = State::default();
    s.r.copy_from_slice(&v[0..16]);
    s.fiq.copy_from_slice(&v[16..23]);
    s.svc.copy_from_slice(&v[23..25]);
    s.abt.copy_from_slice(&v[25..27]);
    s.irq.copy_from_slice(&v[27..29]);
    s.und.copy_from_slice(&v[29..31]);
    s.cpsr = v[31];
    s.spsr.copy_from_slice(&v[32..37]);
    s
}

fn parse(b: &[u8]) -> Vec<Case> {
    if u32_at(b, 0) != 0xD33D_BAE0 {
        return Vec::new();
    }
    let n = u32_at(b, 4) as usize;
    let mut p = 8;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        let size = u32_at(b, p) as usize;
        let mut q = p + 4;
        let init = state(b, q);
        q += u32_at(b, q) as usize;
        let fin = state(b, q);
        q += u32_at(b, q) as usize;
        let tsz = u32_at(b, q) as usize;
        let count = u32_at(b, q + 8) as usize;
        let mut trs = Vec::new();
        for i in 0..count {
            let t = q + 12 + i * 24;
            trs.push(Tr {
                kind: u32_at(b, t),
                size: u32_at(b, t + 4),
                addr: u32_at(b, t + 8),
                data: u32_at(b, t + 12),
            });
        }
        q += tsz;
        let opcode = u32_at(b, q + 8);
        let base = u32_at(b, q + 12);
        out.push(Case {
            init,
            fin,
            trs,
            opcode,
            base,
        });
        p += size;
    }
    out
}

struct TestBus<'a> {
    case: &'a Case,
    errors: Vec<String>,
    writes: usize,
}

impl TestBus<'_> {
    fn read(&mut self, a: u32, size: u32) -> u32 {
        let hit = self
            .case
            .trs
            .iter()
            .find(|t| t.kind == 1 && t.size == size && (t.addr & !(size - 1)) == a);
        match hit {
            Some(t) => t.data,
            None => {
                self.errors.push(format!("unexpected read {a:08X}/{size}"));
                0
            }
        }
    }
    fn write(&mut self, a: u32, v: u32, size: u32) {
        self.writes += 1;
        let hit = self
            .case
            .trs
            .iter()
            .filter(|t| t.kind == 2)
            .nth(self.writes - 1);
        match hit {
            Some(t) => {
                let mask = if size == 4 {
                    u32::MAX
                } else {
                    (1 << (size * 8)) - 1
                };
                if (t.addr & !(size - 1)) != a || t.size != size || t.data & mask != v & mask {
                    self.errors.push(format!(
                        "write {a:08X}={v:X}/{size} expected {:08X}={:X}/{}",
                        t.addr, t.data, t.size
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
        self.read(a, 4)
    }
    fn write8(&mut self, a: u32, v: u8) {
        self.write(a, v as u32, 1)
    }
    fn write16(&mut self, a: u32, v: u16) {
        self.write(a, v as u32, 2)
    }
    fn write32(&mut self, a: u32, v: u32) {
        self.write(a, v, 4)
    }
    fn fetch32(&mut self, a: u32) -> u32 {
        if a == self.case.base {
            self.case.opcode
        } else {
            a
        }
    }
}

/// Put a vector state into the core. The vectors keep registers
/// physically: `R` is the user bank, R_xxx each mode's own copies.
fn setup(cpu: &mut Arm7, s: &State) {
    *cpu = Arm7::new();
    cpu.bank_hi[0].copy_from_slice(&s.r[8..15]);
    cpu.bank_hi[1] = s.fiq;
    cpu.bank_sp = [s.svc, s.abt, s.irq, s.und];
    cpu.r = s.r;
    cpu.cpsr = s.cpsr;
    cpu.spsr = s.spsr;
    cpu.bank_in();
    cpu.r[15] = s.r[15].wrapping_sub(8);
}

/// The core's state in the vector's layout.
fn dump(cpu: &Arm7) -> State {
    let mut c = cpu.clone();
    c.bank_out();
    let mut s = State::default();
    s.r[..8].copy_from_slice(&c.r[..8]);
    s.r[8..15].copy_from_slice(&c.bank_hi[0]);
    // R15 runs a pipeline ahead: 8 bytes in ARM state, 4 in Thumb.
    s.r[15] = c.r[15].wrapping_add(if c.cpsr & 0x20 != 0 { 4 } else { 8 });
    s.cpsr = c.cpsr;
    s.spsr = c.spsr;
    s.fiq = c.bank_hi[1];
    s.svc = c.bank_sp[0];
    s.abt = c.bank_sp[1];
    s.irq = c.bank_sp[2];
    s.und = c.bank_sp[3];
    s
}

fn compare(mine: &State, want: &State) -> Vec<String> {
    let mut e = Vec::new();
    let mut chk = |n: String, a: u32, b: u32| {
        if a != b {
            e.push(format!("{n}: {a:08X} expected {b:08X}"));
        }
    };
    for i in 0..16 {
        chk(format!("R{i}"), mine.r[i], want.r[i]);
    }
    chk("CPSR".into(), mine.cpsr, want.cpsr);
    for i in 0..5 {
        chk(format!("SPSR{i}"), mine.spsr[i], want.spsr[i]);
    }
    for i in 0..7 {
        chk(format!("R{}_fiq", i + 8), mine.fiq[i], want.fiq[i]);
    }
    for (n, a, b) in [
        ("svc", mine.svc, want.svc),
        ("abt", mine.abt, want.abt),
        ("irq", mine.irq, want.irq),
        ("und", mine.und, want.und),
    ] {
        chk(format!("R13_{n}"), a[0], b[0]);
        chk(format!("R14_{n}"), a[1], b[1]);
    }
    e
}

fn run_case(c: &Case) -> Vec<String> {
    let mut cpu = Arm7::new();
    setup(&mut cpu, &c.init);
    let mut bus = TestBus {
        case: c,
        errors: Vec::new(),
        writes: 0,
    };
    cpu.step(&mut bus);
    let want_writes = c.trs.iter().filter(|t| t.kind == 2).count();
    if bus.writes != want_writes {
        bus.errors
            .push(format!("{} writes, expected {want_writes}", bus.writes));
    }
    let mut e = bus.errors;
    e.extend(compare(&dump(&cpu), &c.fin));
    e
}

/// Encodings the architecture leaves unpredictable (R15 as a base with
/// write-back, as a multiply or swap operand, MRS into R15): the
/// generator's choices there are skipped.
fn unpredictable(file: &str, op: u32) -> bool {
    let rn = (op >> 16) & 15;
    let rd = (op >> 12) & 15;
    let rs = (op >> 8) & 15;
    let rm = op & 15;
    if file.contains("ldr") || file.contains("swp") {
        let wb = op & (1 << 21) != 0 || op & (1 << 24) == 0;
        if rn == 15 && (wb || file.contains("swp")) {
            return true;
        }
        if file.contains("swp") && (rd == 15 || rm == 15) {
            return true;
        }
    }
    if file.contains("ldm") && rn == 15 {
        return true;
    }
    if file.contains("mul") && [rn, rd, rs, rm].contains(&15) {
        return true;
    }
    if file.contains("mrs") && rd == 15 {
        return true;
    }
    false
}

fn dir() -> Option<PathBuf> {
    let d = match std::env::var("ARM7_TESTS") {
        Ok(d) => PathBuf::from(d),
        Err(_) => {
            PathBuf::from(std::env::var("LOCALAPPDATA").ok()?).join("AruanGEN/testdata/dc/arm7")
        }
    };
    d.is_dir().then_some(d)
}

#[test]
fn singlestep_vectors() {
    let Some(dir) = dir() else {
        eprintln!("skipping: ARM7 vectors not found");
        return;
    };
    let only = std::env::var("ARM7_ONLY").ok();
    let show: usize = std::env::var("ARM7_SHOW")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let mut files: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| {
            let n = p.file_name().unwrap().to_string_lossy();
            n.starts_with("arm_") && n.ends_with(".json.bin")
        })
        .collect();
    files.sort();
    let mut failed = Vec::new();
    let mut total = 0;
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
        let cases = parse(&std::fs::read(f).unwrap());
        let mut bad = 0;
        let mut shown = 0;
        for (i, c) in cases.iter().enumerate() {
            if unpredictable(&name, c.opcode) {
                continue;
            }
            total += 1;
            let mut e = run_case(c);
            if name.contains("msr") {
                // MSR writing the T bit is unpredictable; the generator
                // stores it without leaving ARM state.
                e.retain(|x| {
                    !x.starts_with("CPSR") || {
                        let mut it = x.split_whitespace();
                        let a = u32::from_str_radix(it.nth(1).unwrap_or("0"), 16).unwrap_or(0);
                        let b = u32::from_str_radix(it.nth(1).unwrap_or("0"), 16).unwrap_or(0);
                        (a ^ b) & !0x20 != 0
                    }
                });
            }
            if name.contains("mul") {
                // The carry after a multiply is not architecturally
                // defined.
                e.retain(|x| {
                    !x.starts_with("CPSR") || {
                        let mut it = x.split_whitespace();
                        let a = u32::from_str_radix(it.nth(1).unwrap_or("0"), 16).unwrap_or(0);
                        let b = u32::from_str_radix(it.nth(1).unwrap_or("0"), 16).unwrap_or(0);
                        (a ^ b) & !0x2000_0000 != 0
                    }
                });
            }
            if !e.is_empty() {
                bad += 1;
                if shown < show {
                    shown += 1;
                    eprintln!(
                        "{name} #{i} op {:08X} cpsr {:08X}: {}",
                        c.opcode,
                        c.init.cpsr,
                        e.join("; ")
                    );
                }
            }
        }
        if bad > 0 {
            failed.push(format!("{name}: {bad}/{}", cases.len()));
        }
    }
    eprintln!("{total} cases, {} files with failures", failed.len());
    for f in &failed {
        eprintln!("  {f}");
    }
    assert!(failed.is_empty(), "ARM7 vectors failed");
}
