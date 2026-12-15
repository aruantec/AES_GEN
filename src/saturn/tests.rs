//! Machine-level tests: the SH-2 glue (input capture, FRT vectors),
//! determinism, savestates, and real discs (`--ignored`).

use super::*;

#[test]
fn harrier_master_has_extra_draw_time_without_advancing_the_bus() {
    let path = tiny_disc(&counting_program());
    for (id, level, expected) in [("T-00000", 15, 9600), ("GS-9108", 0, 9600), ("GS-9108", 15, 38400)] {
        let mut s = Saturn::load(&path).unwrap();
        s.product = id.into();
        s.bus.wram_h[0x6343] = level;
        s.bus.wram_h[0x6347] = level;
        let start = s.bus.now;
        let before = s.stats.master_clocks + s.stats.master_idle;
        s.run_clocks(9600);
        assert_eq!(s.bus.now - start, 9600);
        let used = s.stats.master_clocks + s.stats.master_idle - before;
        assert!(used.abs_diff(expected) < 96, "{id} ran {used} clocks");
    }
}

#[cfg(feature = "host-gpu")]
#[test]
fn manual_page_presentation_has_a_fixed_phase() {
    let path = tiny_disc(&counting_program());
    let mut s = Saturn::load(&path).unwrap();
    let Ok(gpu) = gpu::Renderer::open() else { return };
    s.gpu = Some(gpu);
    s.bus.vdp1.write16(0x100002, 3);
    assert!(!s.buffered_presentation());
    s.set_lazy_present(true);
    assert!(s.buffered_presentation());
    s.bus.vdp1.write16(0x100002, 0);
    assert!(!s.buffered_presentation());
}

#[test]
fn panzer_master_time_requires_manual_swap_and_auto_draw() {
    let path = tiny_disc(&counting_program());
    for (id, fbcr, ptmr, expected) in [
        ("MK-81022", 3, 2, 14400),
        ("MK-81022", 0, 2, 9600),
        ("MK-81022", 3, 1, 9600),
        ("MK-81009", 3, 2, 19200),
        ("MK-81009", 2, 2, 9600),
        ("MK-81307", 3, 2, 9600),
    ] {
        let mut s = Saturn::load(&path).unwrap();
        s.product = id.into();
        s.slave_on = true;
        s.bus.vdp1.write16(0x100002, fbcr);
        s.bus.vdp1.write16(0x100004, ptmr);
        let start = s.bus.now;
        let before = s.stats.master_clocks + s.stats.master_idle;
        s.run_clocks(9600);
        assert_eq!(s.bus.now - start, 9600);
        let used = s.stats.master_clocks + s.stats.master_idle - before;
        assert!(used.abs_diff(expected) < 96, "{id} ran {used} clocks");
    }
}

#[test]
#[ignore]
fn panzer_combat_swap_cadence() {
    let mut sat = Saturn::load(&real_game().expect("set AES_SAT_GAME")).unwrap();
    let expected = match sat.product() {
        "MK-81009" => 20,
        "MK-81022" => 30,
        _ => panic!("expected Panzer Dragoon or Zwei"),
    };
    let state = std::env::var_os("AES_PANZER_STATE").expect("raw stage one state");
    sat.load_state(&std::fs::read(state).unwrap()).unwrap();
    for _ in 0..5 {
        let mut swaps = 0;
        for _ in 0..60 {
            let buffer = sat.bus.vdp1.draw_buffer();
            sat.run_frame();
            sat.take_audio();
            swaps += usize::from(buffer != sat.bus.vdp1.draw_buffer());
        }
        assert!(swaps.abs_diff(expected) <= 1, "{swaps} swaps in 60 fields");
    }
}

// A reset followed by a self-branch in the GS-9108 driver waits
// forever without a new reset pulse. A normal idle loop must stay put.
#[test]
fn harrier_sound_wait_restarts_only_the_parked_driver() {
    let path = tiny_disc(&counting_program());
    for (id, instruction, expected) in [
        ("T-00000", 0x4e70, 0),
        ("GS-9108", 0x4e71, 0),
        ("GS-9108", 0x4e70, 0x1234),
    ] {
        let mut sat = Saturn::load(&path).unwrap();
        sat.product = id.into();
        let s = &mut sat.bus.scsp;
        s.write16(2, 0x4000);
        s.write16(6, 0xe18);
        s.write16(0xe18, instruction);
        s.write16(0xe1a, 0x60fe);
        s.set_cpu_running(true);
        s.run(4, &[]);
        // A fresh start now reaches a marker write and an idle loop.
        s.write16(6, 0x240);
        for (i, w) in [0x33fc, 0x1234, 0, 0x1000, 0x60fe].into_iter().enumerate() {
            s.write16(0x240 + 2 * i as u32, w);
        }
        sat.run_frame();
        assert_eq!(sat.bus.scsp.read16(0x1000), expected, "{id} {instruction:x}");
    }
}

#[test]
fn xmen_logo_skip_does_not_play_reused_sound_ram() {
    let path = tiny_disc(&counting_program());
    for (product, end, silent) in [
        ("T-1226G", 0xffff, true),
        ("T-00000", 0xffff, false),
        ("T-1226G", 0x1000, false),
    ] {
        let mut sat = Saturn::load(&path).unwrap();
        sat.product = product.into();
        let s = &mut sat.bus.scsp;
        s.write16(0x100400, 0x20f);
        for (off, control, pan) in [(0, 0x0832, 0xef00), (32, 0x0833, 0xff00)] {
            let a = 0x100000 + off;
            s.write16(a + 6, end);
            s.write16(a + 8, 0x1f);
            s.write16(a + 10, 0x1f);
            s.write16(a + 22, pan);
            s.write16(a, control | 0x1000);
        }
        s.run(100, &[]);
        sat.bus.smpc.write8(0x1f, 0x07);
        sat.bus.smpc.run(10_000);
        sat.smpc_actions();
        sat.take_audio();
        sat.bus.scsp.ram[0x20000..0x40000].fill(0x50);
        sat.bus.scsp.run(2048, &[]);
        let audio = sat.take_audio();
        assert_eq!(audio[2048..].iter().all(|&x| x == 0), silent, "{product} {end:x}");
    }
}

/// The FRT vectors and the input capture reach the chip (its own hooks:
/// VCRC / VCRD as the start-up leaves them, ICR = FRC and ICF set).
#[test]
fn frt_vectors_and_input_capture_reach_the_chip() {
    let mut bus = Bus::new(hle::rom(), true);
    let mut chip = Sh7604::new(true);
    chip.reset(&mut View { b: &mut bus });
    set_frt_vectors(&mut chip);
    chip.idle(8 * 37, &mut View { b: &mut bus });
    let frc = chip.io.frc();
    assert_eq!(frc, 37);
    chip.input_capture();
    let mut w = Writer::new();
    chip.save(&mut w);
    // The FRT block of the state image (aruan-sh2's layout, 4 extra
    // bytes after it): tier, ftcsr, tcr, tocr, temp, frc, ocra, ocrb, icr.
    let b = &w.buf;
    let f = b.len() - 4 - 182;
    assert_eq!(b[f + 1] & 0x80, 0x80, "ICF");
    assert_eq!(u16::from_le_bytes([b[f + 11], b[f + 12]]), 37, "ICR = FRC");
    let v = f - (28 + 16 - 8);
    assert_eq!(u16::from_le_bytes([b[v], b[v + 1]]), 0x6465, "VCRC");
}

/// A fake disc: an ISO 9660 image built in memory with a system ID,
/// a 1st read file holding a small SH-2 program.
pub(crate) fn tiny_disc(program: &[u16]) -> std::path::PathBuf {
    static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("aruangen-sat-tiny-{}-{n}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let mut img = vec![0u8; 2048 * 40];
    // System ID.
    let mut ip = [b' '; 256];
    ip[..16].copy_from_slice(b"SEGA SEGASATURN ");
    ip[0x20..0x2A].copy_from_slice(b"T-00000   ");
    ip[0x40..0x44].copy_from_slice(b"JTUE");
    ip[0x60..0x64].copy_from_slice(b"TEST");
    for (o, v) in [(0xE0, 0x1000u32), (0xE8, 0), (0xEC, 0), (0xF0, 0x0600_4000), (0xF4, 0)] {
        ip[o..o + 4].copy_from_slice(&v.to_be_bytes());
    }
    img[..256].copy_from_slice(&ip);
    // Primary volume descriptor at LBA 16, root directory at LBA 20,
    // the 1st read file at LBA 24.
    let pvd = &mut img[16 * 2048..17 * 2048];
    pvd[0] = 1;
    pvd[1..6].copy_from_slice(b"CD001");
    pvd[6] = 1;
    let rec = |name: &[u8], lba: u32, size: u32, dir: bool| -> Vec<u8> {
        let mut r = vec![0u8; 33 + name.len() + (name.len() + 1) % 2];
        r[0] = r.len() as u8;
        r[2..6].copy_from_slice(&lba.to_le_bytes());
        r[6..10].copy_from_slice(&lba.to_be_bytes());
        r[10..14].copy_from_slice(&size.to_le_bytes());
        r[14..18].copy_from_slice(&size.to_be_bytes());
        r[25] = if dir { 2 } else { 0 };
        r[28..30].copy_from_slice(&1u16.to_le_bytes());
        r[32] = name.len() as u8;
        r[33..33 + name.len()].copy_from_slice(name);
        r
    };
    let root = rec(&[0], 20, 2048, true);
    pvd[156..156 + root.len()].copy_from_slice(&root);
    let pvdt = &mut img[17 * 2048..18 * 2048];
    pvdt[0] = 255;
    pvdt[1..6].copy_from_slice(b"CD001");
    let code: Vec<u8> = program.iter().flat_map(|w| w.to_be_bytes()).collect();
    let mut d = Vec::new();
    d.extend(rec(&[0], 20, 2048, true));
    d.extend(rec(&[1], 20, 2048, true));
    d.extend(rec(b"0.BIN;1", 24, code.len() as u32, false));
    img[20 * 2048..20 * 2048 + d.len()].copy_from_slice(&d);
    img[24 * 2048..24 * 2048 + code.len()].copy_from_slice(&code);
    let p = dir.join("tiny.iso");
    std::fs::write(&p, &img).unwrap();
    p
}

/// A program that counts V-blank interrupts registered through
/// SYS_SETUINT into memory and writes the SMPC's RTC year via INTBACK —
/// enough to see the start-up, the interrupt path and the scheduler.
fn counting_program() -> Vec<u16> {
    // 06004000: R4 = $40, R5 = handler, JSR @(SYS_SETUINT)
    // then SYS_CHGSCUMSK(~1, 0), SR = 0, loop forever.
    // handler (06004040): R1 = $06005000; R0 = @R1; ADD #1,R0; @R1 = R0; RTS
    let mut w = vec![
        0xE440, // MOV #$40,R4
        0xD508, // MOV.L pool,R5 = the handler
        0xD008, // MOV.L pool[1],R0 = $06000300
        0x6002, // MOV.L @R0,R0
        0x400B, // JSR @R0
        0x0009,
        0xE4FE, // MOV #-2,R4
        0xE500, // MOV #0,R5
        0xD006, // MOV.L pool[2],R0 = $06000340
        0x6002, // MOV.L @R0,R0
        0x400B, // JSR @R0
        0x0009,
        0xE000, // MOV #0,R0
        0x400E, // LDC R0,SR
        0xAFFE, // BRA $ (loop)
        0x0009,
    ];
    // The literal pool: MOV.L @(disp,PC) reads (PC & ~3) + 4 + disp x 4.
    w.resize(32, 0x0009);
    let put32 = |w: &mut Vec<u16>, at: usize, v: u32| {
        w[at] = (v >> 16) as u16;
        w[at + 1] = v as u16;
    };
    // MOV.L at word 1 (06004002): (06004002 & !3) + 4 + 8*4 = 06004024 -> word 18.
    put32(&mut w, 18, 0x0600_4040);
    // word 2 (06004004): 06004004 + 4 + 32 = 06004028 -> word 20.
    put32(&mut w, 20, 0x0600_0300);
    // word 8 (06004010): 06004010 + 4 + 24 = 0600402C -> word 22.
    put32(&mut w, 22, 0x0600_0340);
    // Handler at word 32 (06004040).
    w.extend_from_slice(&[
        0xD102, // MOV.L @(2*4,PC),R1 -> 06004040+4+8 = 0600404C (word 38)
        0x6012, // MOV.L @R1,R0
        0x7001, // ADD #1,R0
        0x2102, // MOV.L R0,@R1
        0x000B, // RTS
        0x0009,
    ]);
    w.resize(38, 0x0009);
    w.extend_from_slice(&[0x0600, 0x5000]);
    w
}

/// The built-in start-up boots a disc, the program registers a V-blank
/// routine through the service table, and it runs once a frame.
#[test]
fn built_in_start_up_runs_a_program_and_its_interrupts() {
    let p = tiny_disc(&counting_program());
    let mut s = Saturn::load(&p).map_err(|e| e.to_string()).unwrap();
    for _ in 0..10 {
        s.run_frame();
    }
    assert!(s.bus.exceptions.is_empty(), "{:?}", s.bus.exceptions);
    let n = s.peek32(0x0600_5000);
    assert!((9..=10).contains(&n), "V-blank routine ran {n} times");
    assert_eq!(s.bus.calls.get(&0x40), Some(&1), "SYS_SETUINT");
}

/// Determinism: two machines created a host second apart run the same
/// program to identical states (the RTC starts at a fixed time and ticks
/// with emulated time only).
#[test]
fn machines_created_apart_run_identically() {
    let p = tiny_disc(&counting_program());
    let mut a = Saturn::load(&p).unwrap();
    std::thread::sleep(std::time::Duration::from_millis(1100));
    let mut b = Saturn::load(&p).unwrap();
    for _ in 0..30 {
        a.run_frame();
        b.run_frame();
    }
    assert_eq!(a.bus.smpc.rtc(), b.bus.smpc.rtc());
    assert!(a.save_state() == b.save_state(), "states differ");
}

/// A savestate taken mid-run continues exactly like the original.
#[test]
fn savestate_round_trip_continues_identically() {
    let p = tiny_disc(&counting_program());
    let mut a = Saturn::load(&p).unwrap();
    for _ in 0..7 {
        a.run_frame();
    }
    let st = a.save_state();
    let mut b = Saturn::load(&p).unwrap();
    b.load_state(&st).unwrap();
    for _ in 0..12 {
        a.run_frame();
        b.run_frame();
    }
    assert!(a.save_state() == b.save_state());
    assert!(b.load_state(b"nonsense").is_err());
}

/// The picture on screen travels in the state (a paused load shows it).
#[test]
fn savestates_carry_the_picture() {
    let p = tiny_disc(&counting_program());
    let mut a = Saturn::load(&p).unwrap();
    a.run_frame();
    a.shown = Some((crate::Picture::Cpu(std::sync::Arc::new(vec![0x123456; 320 * 224])), 320, 224));
    let st = a.save_state();
    let mut b = Saturn::load(&p).unwrap();
    b.load_state(&st).unwrap();
    let (px, w, h) = b.framebuffer();
    assert_eq!((w, h, px[0]), (320, 224, 0x123456));
}

fn real_game() -> Option<std::path::PathBuf> {
    let p = std::env::var_os("AES_SAT_GAME")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| "F:/Gaming/Games/Consoles/Sega/Saturn/Sega Rally/Sega Rally.cue".into());
    if p.exists() {
        Some(p)
    } else {
        eprintln!("skipped: {} not found", p.display());
        None
    }
}

/// AES_SAT_GAME = GS-9108, AES_HARRIER_STATE = raw Stage 1 state,
/// in motion before firing. Count stale PCM, even if video stays at 60 Hz.
#[test]
#[ignore]
fn harrier_shots_keep_the_pcm_ring_fed() {
    let path = real_game().expect("set AES_SAT_GAME");
    let mut sat = Saturn::load(&path).unwrap();
    assert_eq!(sat.product(), "GS-9108");
    let state = std::env::var_os("AES_HARRIER_STATE").expect("raw Stage 1 state");
    sat.load_state(&std::fs::read(state).unwrap()).unwrap();
    let mut audio = Vec::new();
    for frame in 0..600 {
        let fire = (30..542).contains(&frame) && (frame - 30) % 32 < 6;
        sat.set_inputs(Inputs { pads: [if fire { smpc::pad::B } else { 0 }, 0] });
        sat.run_frame();
        audio.extend(sat.take_audio());
    }
    let frames = audio.chunks_exact(2);
    let stale = frames.clone().zip(frames.skip(8192)).filter(|(a, b)| a == b).count();
    eprintln!("{stale} identical stereo samples one loop apart");
    assert!(stale < 1024, "replayed at least one full PCM page");
}

/// A real disc (read in place, never written): it boots without a BIOS,
/// draws, plays sound, and a savestate round trip continues identically.
#[test]
#[ignore]
fn real_game_boots_draws_and_sounds() {
    let Some(p) = real_game() else { return };
    let mut s = Saturn::load(&p).unwrap();
    let mut peak = 0u16;
    for f in 0..1200u32 {
        let pad = if (700..706).contains(&f) { smpc::pad::START } else { 0 };
        s.set_inputs(Inputs { pads: [pad, 0] });
        s.run_frame();
        for v in s.take_audio() {
            peak = peak.max(v.unsigned_abs());
        }
    }
    assert!(s.bus.exceptions.is_empty(), "{:?}", s.bus.exceptions);
    let (px, _, _) = s.framebuffer();
    let lit = px.iter().filter(|&&p| p & 0xF0F0F0 != 0).count();
    assert!(lit > px.len() / 4, "picture ({lit} lit)");
    assert!(peak > 1000, "sound (peak {peak})");
    let st = s.save_state();
    let mut b = Saturn::load(&p).unwrap();
    b.load_state(&st).unwrap();
    for _ in 0..60 {
        s.run_frame();
        b.run_frame();
    }
    assert!(s.save_state() == b.save_state(), "state round trip diverged");
}

/// SYS_CHGUIPR's table: a dispatcher entering V-blank-in's routine sets
/// the SCU mask of the table's entry and opens the SH-2 mask (Panzer
/// Dragoon waits there for a DMA-end interrupt), leaving restores it.
#[test]
fn priority_table_opens_the_interrupts_a_routine_allows() {
    let mut b = Bus::new(hle::rom(), true);
    let port = hle::PORT_PHYS;
    let table = 0x0600_8000u32;
    for i in 0..32u32 {
        b.write32(table + i * 4, if i == 0 { 0xB1FF } else { 0xBFFF });
    }
    b.scu.ims = 0xBFFC;
    // Without a program table the start-up's own: H-blank-in's routine
    // may be interrupted only by higher levels (V-blank in / out).
    b.scu.ims = 0;
    b.write32(port, 0x42);
    b.write32(port + hle::PORT_CALL, hle::ID_ENTER);
    assert_eq!(b.read32(port + hle::PORT_ANSWER), 0, "the answer reaches the stub");
    assert_eq!(b.scu.ims & 0x3FFF, 0x3FFC);
    b.write32(port + hle::PORT_CALL, hle::ID_LEAVE);
    assert_eq!(b.scu.ims, 0);
    // A slave's dispatcher leaves everything as it is (answer -1).
    b.cpu = 1;
    b.write32(port, 0x43);
    b.write32(port + hle::PORT_CALL, hle::ID_ENTER);
    assert_eq!(b.read32(port + hle::PORT_ANSWER), 0xFFFF_FFFF);
    b.write32(port + hle::PORT_CALL, hle::ID_LEAVE);
    b.cpu = 0;
    // SYS_SETSCUMSK ($340 = id $50): the program's mask set value.
    b.write32(port, 0xFFFF_FFFC);
    b.write32(port + hle::PORT_CALL, 0x50);
    // SYS_CHGUIPR ($06000280 = service id $20), then a V-blank-in entry.
    b.write32(port, table);
    b.write32(port + hle::PORT_CALL, 0x20);
    // The calling program can reuse its temporary table after installation.
    b.write32(table, 0xDDDD_DDDD);
    let mut w = Writer::new();
    b.save(&mut w);
    let mut b = Bus::new(hle::rom(), true);
    b.load(&mut Reader::new(&w.buf)).unwrap();
    b.write32(port, 0x40);
    // A service answer (SYS_TASSEM: 1 = taken) is read back by the stub.
    b.write32(port + hle::PORT_CALL, 0x4C);
    assert_eq!(b.read32(port + hle::PORT_ANSWER), 1);
    b.write32(port + hle::PORT_CALL, 0x4C);
    assert_eq!(b.read32(port + hle::PORT_ANSWER), 0, "already taken");
    b.write32(port, 0x40);
    b.write32(port + hle::PORT_CALL, hle::ID_ENTER);
    assert_eq!(b.scu.ims, 0xB1FF | 0xBFFC, "the entry's SCU mask ORed with the mask set value");
    b.write32(port + hle::PORT_CALL, hle::ID_LEAVE);
    assert_eq!(b.scu.ims, 0xBFFC, "restored");
}

/// satsurvey's pad schedule: Start for 6 frames every 4 s; after 20 s A,
/// C and Start in turn, 6 frames every second.
fn survey_pad(f: u64) -> u16 {
    let mut p = 0;
    if f % 240 >= 200 && f % 240 < 206 {
        p |= smpc::pad::START;
    }
    if f >= 1200 && f % 60 >= 30 && f % 60 < 36 {
        p |= [smpc::pad::A, smpc::pad::C, smpc::pad::START][(f / 60 % 3) as usize];
    }
    p
}

/// The recompiled SH-2s against the interpreted ones on real games: the
/// machine state (memories, devices, both chips, the picture) after every
/// frame must be the same. `AES_SAT_GAMES` = paths separated by `;`
/// (default: Sega Rally, Sonic R, Burning Rangers, Sonic 3D Blast),
/// `AES_SAT_FRAMES` (default 1300: Sonic 3D Blast's first difference was
/// at frame 1195), pads as satsurvey presses them.
#[test]
#[ignore]
fn recompiler_matches_the_interpreter_on_games() {
    let root = "F:/Gaming/Games/Consoles/Sega/Saturn";
    let games: Vec<std::path::PathBuf> = match std::env::var("AES_SAT_GAMES") {
        Ok(v) => v.split(';').map(std::path::PathBuf::from).collect(),
        Err(_) => [
            "Sega Rally/Sega Rally.cue",
            "Sonic R/Sonic R.cue",
            "Burning Rangers/Burning Rangers.cue",
            "Sonic 3D Blast/Sonic 3D Blast.cue",
        ]
        .iter()
        .map(|g| std::path::Path::new(root).join(g))
        .collect(),
    };
    let frames: u64 = std::env::var("AES_SAT_FRAMES").ok().and_then(|v| v.parse().ok()).unwrap_or(1300);
    for g in games.iter().filter(|g| g.exists()) {
        let mut a = Saturn::load(g).unwrap();
        let mut b = Saturn::load(g).unwrap();
        a.set_jit(true);
        b.set_jit(false);
        for f in 0..frames {
            for s in [&mut a, &mut b] {
                s.set_inputs(Inputs { pads: [survey_pad(f), 0] });
                s.run_frame();
            }
            assert!(a.save_state() == b.save_state(), "{}: frame {f} differs", g.display());
        }
        let j = a.master.jit_stats().unwrap();
        eprintln!("{}: {frames} frames identical; master {j:?}", g.display());
    }
}

/// Debugging aid: `AES_SAT_GAME` (+ `AES_SAT_FRAMES`, keys = satsurvey's
/// schedule) on the recompiler and the interpreter. At the first frame
/// whose state differs, both machines restart from the frame before and
/// run a CPU turn at a time to name the turn (and the CPU) that differs,
/// then that CPU's run is cut down to the smallest budget that differs.
#[test]
#[ignore]
fn recompiler_divergence_on_a_game() {
    let Some(p) = std::env::var_os("AES_SAT_GAME").map(std::path::PathBuf::from) else { return };
    let frames: u64 = std::env::var("AES_SAT_FRAMES").ok().and_then(|v| v.parse().ok()).unwrap_or(1300);
    let pad = survey_pad;
    let mut a = Saturn::load(&p).unwrap();
    let mut b = Saturn::load(&p).unwrap();
    a.set_jit(true);
    b.set_jit(false);
    let mut before = b.save_state();
    let mut bad = None;
    for f in 0..frames {
        before = b.save_state();
        for s in [&mut a, &mut b] {
            s.set_inputs(Inputs { pads: [pad(f), 0] });
            s.run_frame();
        }
        if a.save_state() != b.save_state() {
            bad = Some(f);
            break;
        }
    }
    let Some(f) = bad else {
        eprintln!("{frames} frames identical");
        return;
    };
    eprintln!("frame {f} differs");
    let fresh = |jit: bool| {
        let mut s = Saturn::load(&p).unwrap();
        s.load_state(&before).unwrap();
        s.set_jit(jit);
        s.set_inputs(Inputs { pads: [pad(f), 0] });
        s
    };
    let (mut a, mut b) = (fresh(true), fresh(false));
    let chips = |s: &Saturn| {
        let mut w = Writer::new();
        s.master.save(&mut w);
        s.slave.save(&mut w);
        s.bus.save(&mut w);
        w.buf
    };
    // A turn at a time (run_clocks splits the same way).
    for line in 0..400 {
        let lc = a.line_clocks();
        let hres = a.bus.vdp2.hres();
        let active_dots = if hres >= 640 { hres / 2 } else { hres };
        let hb = (active_dots * 4).min(lc - 4);
        let t1 = (a.bus.scu.t1s * 4).min(lc - 1);
        let mut points = [(hb, 0u8), (t1, 1u8)];
        points.sort();
        let mut at = 0;
        let mut pieces = Vec::new();
        for (pt, what) in points {
            pieces.push((pt - at, Some(what)));
            at = pt.max(at);
        }
        pieces.push((lc - at, None));
        for s in [&mut a, &mut b] {
            s.line_start();
        }
        for (n, what) in pieces {
            let mut left = n as i64;
            while left > 0 {
                let step = left.min(SLICE) as u32;
                let (ma, sa) = (a.save_state(), b.save_state());
                assert!(ma == sa);
                a.run_clocks(step);
                b.run_clocks(step);
                if chips(&a) != chips(&b) {
                    let m = a.master.cpu.r != b.master.cpu.r || a.master.cpu.pc != b.master.cpu.pc;
                    eprintln!(
                        "line {line} ({}) turn of {step}: master pc {:08X}/{:08X} slave pc {:08X}/{:08X} master regs differ {m}",
                        a.line, a.master.cpu.pc, b.master.cpu.pc, a.slave.cpu.pc, b.slave.cpu.pc
                    );
                    // The CPU's turn alone, with growing budgets.
                    for cpu in 0..2 {
                        for budget in 1..=step as i64 {
                            let mk = |jit: bool| {
                                let mut s = Saturn::load(&p).unwrap();
                                s.load_state(&ma).unwrap();
                                s.set_jit(jit);
                                s
                            };
                            let (mut x, mut y) = (mk(true), mk(false));
                            if cpu == 1 {
                                x.turn(0, step as i64);
                                y.turn(0, step as i64);
                            }
                            x.turn(cpu, budget);
                            y.turn(cpu, budget);
                            if chips(&x) != chips(&y) {
                                let (cx, cy) = if cpu == 0 { (&x.master, &y.master) } else { (&x.slave, &y.slave) };
                                eprintln!(
                                    "cpu {cpu} budget {budget}: pc {:08X}/{:08X} sr {:X}/{:X} r {:08X?}/{:08X?} clock {}/{} irq {:?}/{:?} ccr {:X}",
                                    cx.cpu.pc, cy.cpu.pc, cx.cpu.sr, cy.cpu.sr, cx.cpu.r, cy.cpu.r, cx.clock, cy.clock,
                                    cx.cpu.irq_level, cy.cpu.irq_level, cx.cache.ccr
                                );
                                let ia = x.bus.wram_h.iter().zip(y.bus.wram_h.iter()).position(|(p, q)| p != q);
                                eprintln!("work RAM high first difference {ia:X?}; ist {:X}/{:X} ims {:X}/{:X}", x.bus.scu.ist, y.bus.scu.ist, x.bus.scu.ims, y.bus.scu.ims);
                                panic!("found");
                            }
                        }
                    }
                    panic!("turn differs but no single-CPU budget shows it");
                }
                left -= step as i64;
            }
            for s in [&mut a, &mut b] {
                match what {
                    Some(0) => s.hblank_in(),
                    Some(_) => s.timer1(),
                    None => {}
                }
            }
        }
        for s in [&mut a, &mut b] {
            s.bus.sync_sound();
            s.bus.smpc.run(lc);
            if s.bus.smpc.take_irq() {
                s.bus.scu.raise(scu::SYSTEM_MANAGER);
            }
            s.smpc_actions();
            let active = s.bus.vdp2.active_lines();
            let total = s.bus.vdp2.total_lines();
            s.line += 1;
            if s.line == active {
                s.vblank_in();
            }
            if s.line >= total {
                s.line = 0;
            }
        }
        if a.line == a.bus.vdp2.active_lines() {
            break;
        }
    }
    panic!("frame {f} differs but no turn showed it");
}

#[test]
fn cartridge_longword_cost_scales_with_work_ram() {
    let mut b = Bus::new(hle::rom(), true);
    b.cart = cart::Cart::new(cart::Cartridge::Ram4M);
    b.read32(0x0600_8000);
    let work = b.take_wait();
    b.write32(cart::DRAM0, 0x1234_5678);
    assert_eq!(b.take_wait(), work * 4);
    assert_eq!(b.read32(cart::DRAM0), 0x1234_5678);
    assert_eq!(b.take_wait(), work * 4);
}

#[test]
fn legacy_dma_recovery_requires_matching_dispatch_frames() {
    let mut b = Bus::new(hle::rom(), true);
    let sp = 0x0600_1f00;
    let ret = sp + 80;
    b.scu.ims = 0;
    b.write32(hle::PORT_PHYS, 0x41);
    b.write32(hle::PORT_PHYS + hle::PORT_CALL, hle::ID_ENTER);
    b.scu.ims = 0;
    b.write32(hle::MASTER_VBR + 4 * 0x4b, hle::dispatcher(0, 0x4b));
    b.write32(sp, 0x403a);
    b.write32(ret - 4, 0x4b);
    b.write32(ret, 0x4010);
    b.write32(ret + 4, 0x50);
    b.write32(ret + 8, 123);
    b.resume_dma_entry(sp, hle::MASTER_VBR);
    assert_eq!(b.read32(ret), 0x4010);
    assert_eq!(b.scu.ist & 0x800, 0);
    b.write32(ret - 40, 123);
    b.resume_dma_entry(sp, hle::MASTER_VBR);
    assert_eq!(b.read32(ret), 0x4042);
    assert_eq!(b.read16(0x4042), 0x4f06); // resume at the MACH pop
    assert_ne!(b.scu.ist & 0x800, 0);
}

#[test]
fn dma_dispatch_installs_its_priority_before_accepting_vblank() {
    let mut b = Bus::new(hle::rom(), true);
    let mut chip = Sh7604::new(true);
    chip.reset(&mut View { b: &mut b });
    chip.cpu.vbr = hle::MASTER_VBR;
    chip.cpu.r[15] = 0x0600_2000;
    chip.cpu.sr = 0x50;
    chip.cpu.pc = hle::dispatcher(0, 0x4b);
    b.scu.ims = 0;
    b.write32(hle::MASTER_VBR + 4 * 0x41, hle::dispatcher(0, 0x41));
    b.write32(hle::USER_TABLE[0] + 4 * 0x4b, 0x0601_0000);
    b.write32(hle::PORT_PHYS, 0x0600_8000);
    b.write32(0x0600_8000 + 4 * 11, 0xbfff);
    b.write32(hle::PORT_PHYS + hle::PORT_CALL, 0x20);
    for _ in 0..80 {
        if chip.cpu.pc == 0x4010 {
            b.scu.raise(scu::VBLANK_OUT);
        }
        if chip.cpu.pc == 0x0601_0000 {
            break;
        }
        chip.step(&mut View { b: &mut b });
    }
    assert_eq!(chip.cpu.pc, 0x0601_0000);
    assert_ne!(b.scu.ist & (1 << scu::VBLANK_OUT), 0);
}
