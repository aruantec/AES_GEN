//! Dreamcast games from the local library (`DC_GAMES`, default
//! `F:/Gaming/Games/Consoles/Sega/Dreamcast`); every test skips when the
//! folder or the game is missing. Game files are only read.

use std::path::PathBuf;

use aruangen::dc::{Dreamcast, Inputs, button};

fn library() -> Option<PathBuf> {
    let d = PathBuf::from(
        std::env::var("DC_GAMES")
            .unwrap_or_else(|_| "F:/Gaming/Games/Consoles/Sega/Dreamcast".into()),
    );
    d.is_dir().then_some(d)
}

fn game(part: &str) -> Option<PathBuf> {
    let lib = library()?;
    let p = std::fs::read_dir(&lib)
        .ok()?
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .find(|p| {
            p.file_name()
                .is_some_and(|n| n.to_string_lossy().to_lowercase().contains(part))
        });
    if p.is_none() {
        eprintln!("skipping: no game matching {part:?}");
    }
    p
}

fn run(dc: &mut Dreamcast, frames: u64, press: u16) -> Vec<i16> {
    let mut audio = Vec::new();
    for f in 0..frames {
        let mut i = Inputs::default();
        if press != 0 && f % 120 < 4 {
            i.pads[0].buttons = press;
        }
        dc.set_inputs(i);
        dc.run_frame();
        audio.extend(dc.take_audio());
    }
    audio
}

fn lit(dc: &Dreamcast) -> usize {
    dc.framebuffer()
        .0
        .iter()
        .filter(|&&p| p & 0xF0F0F0 != 0)
        .count()
}

/// Resident Evil 3 boots without a BIOS, draws through the PowerVR and
/// plays sound through the AICA's ARM driver.
#[test]
fn re3_boots_draws_and_sounds() {
    let Some(p) = game("resident evil 3") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).unwrap();
    let audio = run(&mut dc, 1200, 0);
    assert!(dc.sys.pvr.renders > 100, "renders {}", dc.sys.pvr.renders);
    assert!(dc.sys.gd.reads > 100);
    let peak = audio.iter().map(|s| (*s as i32).abs()).max().unwrap_or(0);
    assert!(peak > 500, "sound peak {peak}");
    assert!(!dc.hle.exited);
}

/// Daytona USA 2001 finds the Visual Memory (its memory card screen
/// lists 200 free blocks) and reaches its menus.
#[test]
fn daytona_finds_the_visual_memory() {
    let Some(p) = game("daytona") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).unwrap();
    run(&mut dc, 1500, 0);
    assert!(
        dc.sys.maple.log.iter().any(|l| l.contains("cmd 11")),
        "no block reads from the VMU"
    );
    assert!(lit(&dc) > 10_000);
}

/// A savestate taken mid-game restores the picture and runs on to the
/// same state as the original.
#[test]
fn savestate_round_trip() {
    let Some(p) = game("sonic_adventure") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).unwrap();
    dc.set_renderer_gpu(false);
    run(&mut dc, 600, button::START);
    let st = dc.save_state();
    let pic = dc.framebuffer().0.to_vec();
    run(&mut dc, 120, 0);
    let after = dc.save_state();
    let mut other = Dreamcast::load(&p).unwrap();
    other.set_renderer_gpu(false);
    other.load_state(&st).unwrap();
    assert_eq!(
        other.framebuffer().0,
        &pic[..],
        "the state carries the picture"
    );
    run(&mut other, 120, 0);
    assert_eq!(other.cpu.pc, dc.cpu.pc);
    assert!(other.sys.ram[..] == dc.sys.ram[..], "main memory after 120 frames");
    let _ = after;
}

/// The recompiler against the interpreter on real games: the same
/// machine run both ways stays identical (registers, clocks, main
/// memory, sound) through boot, menus and play (software renderer, so
/// nothing else differs). `DC_TRACE_FRAMES` sets the length.
#[test]
fn recompiler_matches_the_interpreter_on_games() {
    let frames: u64 = std::env::var("DC_TRACE_FRAMES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(600);
    for part in ["resident evil 3", "soul calibur", "dead_or_alive_2"] {
        let Some(p) = game(part) else {
            continue;
        };
        let mut a = Dreamcast::load(&p).unwrap();
        let mut b = Dreamcast::load(&p).unwrap();
        a.set_renderer_gpu(false);
        b.set_renderer_gpu(false);
        a.set_jit(false);
        if !b.set_jit(true) {
            eprintln!("skipping: no recompiler on this host");
            return;
        }
        for f in 0..frames {
            let mut i = Inputs::default();
            if f > 300 && f % 120 < 4 {
                i.pads[0].buttons = if (f / 120) % 2 == 0 { button::START } else { button::A };
            }
            a.set_inputs(i);
            b.set_inputs(i);
            a.run_frame();
            b.run_frame();
            assert_eq!(a.take_audio(), b.take_audio(), "{part}: sound at frame {f}");
            if f % 30 == 29 || std::env::var_os("DC_TRACE_EVERY").is_some() {
                let st = |d: &Dreamcast| (d.cpu.r, d.cpu.pc, d.cpu.sr, d.cpu.cycles, d.cpu.fr);
                assert_eq!(st(&a), st(&b), "{part}: CPU at frame {f}");
                if let Some(i) = (0..a.sys.ram.len()).find(|&i| a.sys.ram[i] != b.sys.ram[i]) {
                    let w = |d: &Dreamcast| u32::from_le_bytes(d.sys.ram[i & !3..(i & !3) + 4].try_into().unwrap());
                    panic!(
                        "{part}: memory at frame {f}: {:08X} interpreter {:08X} recompiler {:08X}",
                        0x8C00_0000 + (i & !3),
                        w(&a),
                        w(&b)
                    );
                }
            }
        }
        let j = b.cpu.jit_stats().unwrap();
        assert!(j.runs > 100_000, "{part}: {j:?}");
    }
}

/// Debugging aid for the test above: from frame `DC_BISECT_FRAME` on,
/// step both engines `DC_BISECT_CLOCKS` at a time and report where the
/// state first differs (`--ignored`).
#[test]
#[ignore]
fn recompiler_divergence_bisect() {
    let part = std::env::var("DC_BISECT_GAME").unwrap_or_else(|_| "resident evil 3".into());
    let Some(p) = game(&part) else {
        return;
    };
    let from: u64 = std::env::var("DC_BISECT_FRAME").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let step: u64 = std::env::var("DC_BISECT_CLOCKS").ok().and_then(|v| v.parse().ok()).unwrap_or(2000);
    let mut a = Dreamcast::load(&p).unwrap();
    let mut b = Dreamcast::load(&p).unwrap();
    a.set_renderer_gpu(false);
    b.set_renderer_gpu(false);
    a.set_jit(false);
    b.set_jit(true);
    for _ in 0..from {
        a.run_frame();
        b.run_frame();
    }
    for k in 0..2_000_000u64 {
        let before = (a.cpu.pc, a.cpu.cycles, b.cpu.pc, b.cpu.cycles, a.sys.next_event(), a.cpu.oc.next_event);
        a.run_clocks(step);
        b.run_clocks(step);
        if k > 0 && (a.cpu.pc != b.cpu.pc || a.cpu.cycles != b.cpu.cycles) {
            eprintln!("before step {k}: {before:X?}");
        }
        let st = |d: &Dreamcast| (d.cpu.r, d.cpu.pc, d.cpu.sr, d.cpu.cycles, d.cpu.pr);
        let diff_mem = (0..a.sys.ram.len()).find(|&i| a.sys.ram[i] != b.sys.ram[i]);
        if st(&a) != st(&b) || diff_mem.is_some() {
            panic!(
                "step {k}: interpreter {:X?}
recompiler {:X?}
memory {:X?}",
                st(&a),
                st(&b),
                diff_mem.map(|i| (0x8C00_0000 + i, a.sys.ram[i], b.sys.ram[i]))
            );
        }
    }
}

/// The whole library, with a line per game (`--ignored`).
#[test]
#[ignore]
fn library_survey() {
    let Some(lib) = library() else {
        return;
    };
    let mut entries: Vec<_> = std::fs::read_dir(&lib)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .collect();
    entries.sort();
    for p in entries {
        if !aruangen::dc::is_dreamcast_image(&p) {
            continue;
        }
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        match Dreamcast::load(&p) {
            Ok(mut dc) => {
                let audio = run(&mut dc, 1800, button::START);
                let peak = audio.iter().map(|s| (*s as i32).abs()).max().unwrap_or(0);
                eprintln!(
                    "{name:<60} renders {:5} lit {:6} peak {peak:5} exited {}",
                    dc.sys.pvr.renders,
                    lit(&dc),
                    dc.hle.exited
                );
            }
            Err(e) => eprintln!("{name:<60} LOADERR {e}"),
        }
    }
}

/// Capcom vs. SNK Pro reaches its title screen: its file system polls the
/// subcode while a read is under way and relies on the system calls
/// refusing that request until the read was collected (it used to wait
/// forever after its first multi-sector read, never drawing).
#[test]
fn capcom_vs_snk_pro_boots() {
    let Some(p) = game("capcom vs. snk") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).expect("load");
    run(&mut dc, 1500, button::START);
    assert!(dc.sys.pvr.renders > 100, "renders {}", dc.sys.pvr.renders);
    assert!(dc.sys.gd.reads > 100, "sectors {}", dc.sys.gd.reads);
}

/// Legacy of Kain checks the memory card from a thread of its own that
/// polls for the completion of each block read; with the Maple DMA end a
/// fixed 0.1 ms after the start, the completion of the directory read
/// was always replaced by a later LCD write's before the thread looked,
/// and the game stopped after its first disc reads (no picture).
#[test]
fn legacy_of_kain_gets_past_its_card_check() {
    let Some(p) = game("legacy_of_kain") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).expect("load");
    run(&mut dc, 900, 0);
    assert!(dc.sys.gd.reads > 200, "sectors {}", dc.sys.gd.reads);
    assert!(dc.sys.pvr.renders > 100, "renders {}", dc.sys.pvr.renders);
}

/// The real BIOS (`DC_BIOS` = a folder with dc_boot.bin + dc_flash.bin,
/// copied to a temp folder first; nothing is ever written back) starts
/// Resident Evil 3: the boot ROM's animation, then the drive is read
/// through its registers (IP.BIN and the boot program by G1 DMA).
#[test]
#[ignore]
fn real_bios_reads_the_boot_program() {
    let Some(dir) = std::env::var_os("DC_BIOS").map(PathBuf::from) else {
        eprintln!("skipping: DC_BIOS not set");
        return;
    };
    let Some(p) = game("resident evil 3") else {
        return;
    };
    let tmp = std::env::temp_dir().join(format!("aruangen_dc_bios_{}", std::process::id()));
    std::fs::create_dir_all(&tmp).unwrap();
    for name in [aruangen::dc::bios::BOOT_FILE, aruangen::dc::bios::FLASH_FILE] {
        let src = aruangen::dc::bios::Bios::find(&dir, name).expect("BIOS file");
        std::fs::copy(src, tmp.join(name)).unwrap();
    }
    let bios = aruangen::dc::bios::Bios::from_dir(&tmp, None).expect("BIOS");
    let mut dc = Dreamcast::load_with_bios(&p, bios).expect("load");
    assert!(dc.bios_mode());
    // The date screen of a clock the flash knows nothing about: to the
    // year (right x 2), eight years on (the 1998 default is refused), to
    // "Select" (right x 3), then A.
    for f in 0..2400u64 {
        let mut i = Inputs::default();
        let held = |from: u64, n: u64, every: u64, len: u64| {
            (from..from + n * every).contains(&f) && (f - from) % every < len
        };
        if held(700, 2, 50, 20) || held(1100, 3, 50, 20) {
            i.pads[0].buttons = button::RIGHT;
        }
        if held(800, 8, 30, 10) {
            i.pads[0].buttons = button::UP;
        }
        if (1300..1320).contains(&f) {
            i.pads[0].buttons = button::A;
        }
        dc.set_inputs(i);
        dc.run_frame();
        dc.take_audio();
    }
    assert!(dc.sys.pvr.renders > 100, "the boot ROM draws");
    assert!(dc.sys.gd.reads >= 16, "IP.BIN and the boot program read: {}", dc.sys.gd.reads);
    let _ = std::fs::remove_dir_all(&tmp);
}

/// Real BIOS, region-free (`DC_BIOS`, copied to a temp folder first): the
/// PAL-only Sonic Adventure on the owner's American console. With the
/// region marks as the disc has them the boot ROM says "Please insert game
/// disc." and reads nothing past the bootstrap; region-free (the default
/// with the real BIOS) it loads the boot program (thousands of sectors).
/// Black box: only the drive's traffic is looked at.
#[test]
#[ignore]
fn real_bios_boots_a_disc_of_another_region() {
    let Some(dir) = std::env::var_os("DC_BIOS").map(PathBuf::from) else {
        eprintln!("skipping: DC_BIOS not set");
        return;
    };
    let Some(p) = game("sonic_adventure_v1.003") else {
        return;
    };
    let tmp = std::env::temp_dir().join(format!("aruangen_dc_bios_region_{}", std::process::id()));
    std::fs::create_dir_all(&tmp).unwrap();
    for name in [aruangen::dc::bios::BOOT_FILE, aruangen::dc::bios::FLASH_FILE] {
        let src = aruangen::dc::bios::Bios::find(&dir, name).expect("BIOS file");
        std::fs::copy(src, tmp.join(name)).unwrap();
    }
    let reads = |region_free: bool| {
        let bios = aruangen::dc::bios::Bios::from_dir(&tmp, None).expect("BIOS");
        let mut dc = Dreamcast::load_with_bios(&p, bios).expect("load");
        assert!(dc.region_free(), "on by default with the real BIOS");
        dc.set_region_free(region_free);
        // The date screen (as `real_bios_reads_the_boot_program`), then
        // the menu: Play.
        for f in 0..2700u64 {
            let mut i = Inputs::default();
            let held = |from: u64, n: u64, every: u64, len: u64| {
                (from..from + n * every).contains(&f) && (f - from) % every < len
            };
            if held(700, 2, 50, 20) || held(1100, 3, 50, 20) {
                i.pads[0].buttons = button::RIGHT;
            }
            if held(800, 8, 30, 10) {
                i.pads[0].buttons = button::UP;
            }
            if (1300..1320).contains(&f) || (2400..2410).contains(&f) {
                i.pads[0].buttons = button::A;
            }
            if (2300..2310).contains(&f) {
                i.pads[0].buttons = button::LEFT;
            }
            dc.set_inputs(i);
            dc.run_frame();
            dc.take_audio();
        }
        dc.sys.gd.reads
    };
    let locked = reads(false);
    let free = reads(true);
    let _ = std::fs::remove_dir_all(&tmp);
    assert!(locked < 100, "region-locked: the boot ROM read {locked} sectors");
    assert!(free > 1000, "region-free: {free} sectors (the boot program)");
}

/// Lazy presentation (the front end's mode: the GPU is never waited for
/// at the vertical blank, `refresh_picture` shows a render when it is
/// done) changes nothing in the machine: the same game run with it and
/// without ends in the same state, VRAM included, with the same sound and
/// the same picture.
#[test]
fn lazy_presentation_leaves_the_machine_alone() {
    let Some(p) = game("resident evil 3") else {
        return;
    };
    let mut a = Dreamcast::load(&p).unwrap();
    let mut b = Dreamcast::load(&p).unwrap();
    a.set_scale(2);
    b.set_scale(2);
    b.set_lazy_present(true);
    let (mut sa, mut sb) = (Vec::new(), Vec::new());
    for f in 0..900u64 {
        let mut i = Inputs::default();
        if f % 120 < 4 {
            i.pads[0].buttons = button::START;
        }
        a.set_inputs(i);
        b.set_inputs(i);
        a.run_frame();
        b.run_frame();
        // Some frames are shown at once, some late, some never.
        if f % 3 != 0 {
            b.refresh_picture();
        }
        let _ = b.framebuffer();
        sa.extend(a.take_audio());
        sb.extend(b.take_audio());
    }
    if !a.gpu_active() {
        eprintln!("skipping the comparison: no GPU renderer ({})", a.gpu_note);
        return;
    }
    assert!(sa == sb, "sound");
    assert_eq!(a.cpu.cycles, b.cpu.cycles);
    let (x, y) = (a.save_state(), b.save_state());
    assert!(x == y, "states (memory, VRAM, the picture) differ");
    assert!(a.framebuffer().1 > 640, "an internal-resolution picture is shown");
}

/// Sonic Adventure 2 (the self-boot CD-R): its ECHELON intro plays a
/// module through a sound driver that counts timer-A FIQs and never sets
/// the interrupt routing itself; with the routing the boot ROM leaves
/// (`sound_driver_gets_timer_fiqs_with_the_boot_roms_routing`) it plays,
/// without it the screen was silent.
#[test]
fn sonic_adventure_2_echelon_intro_has_sound() {
    let Some(p) = game("e-sonic2") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).unwrap();
    let audio = run(&mut dc, 600, 0);
    // From the second second on (the logo is up at frame ~60).
    let tail = &audio[2 * 44100 * 2..];
    let loud = tail.iter().filter(|s| s.unsigned_abs() > 1000).count();
    assert!(loud > tail.len() / 5, "intro silent ({loud} of {})", tail.len());
}

/// The core's state inside an AES `.stateN` file (`AESSTATE`, version,
/// PNG length, PNG, core bytes), or the file as it is.
fn core_state(b: &[u8]) -> &[u8] {
    if b.len() >= 16 && &b[..8] == b"AESSTATE" {
        let n = u32::from_le_bytes([b[12], b[13], b[14], b[15]]) as usize;
        return &b[16 + n..];
    }
    b
}

/// An owner's savestate: `var` names a COPY of the state file (never the
/// original next to the game), `part` the game. None = skip.
fn owner_state(var: &str, part: &str) -> Option<Dreamcast> {
    let Ok(st) = std::env::var(var) else {
        eprintln!("skipping: {var} not set");
        return None;
    };
    let mut dc = Dreamcast::load(&game(part)?).unwrap();
    dc.load_state(core_state(&std::fs::read(st).unwrap())).unwrap();
    Some(dc)
}

/// Code Veronica (owner's state, `DC_STATE_CV`): Start opens the menu;
/// the screen goes from the scene to black and the menu fades in. The
/// empty list sets of the transition used to fall back to old scene sets
/// of the same base, so the picture alternated between a stale scene and
/// black every frame.
#[test]
#[ignore]
fn code_veronica_menu_does_not_flicker() {
    let Some(mut dc) = owner_state("DC_STATE_CV", "code veronica (us)(disc 1)") else {
        return;
    };
    let mut shown = Vec::new();
    for f in 0..70 {
        let mut i = Inputs::default();
        if (10..15).contains(&f) {
            i.pads[0].buttons = button::START;
        }
        dc.set_inputs(i);
        dc.run_frame();
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for &p in dc.framebuffer().0 {
            h = (h ^ p as u64).wrapping_mul(0x100_0000_01b3);
        }
        shown.push(h);
    }
    // Flicker: a picture that comes back every second frame with another
    // one in between (A B A B).
    let flips = shown
        .windows(3)
        .filter(|w| w[0] == w[2] && w[0] != w[1])
        .count();
    assert_eq!(flips, 0, "pictures alternate");
}

/// Dead or Alive 2 (owner's state, `DC_STATE_DOA2`, its attract story):
/// the game draws a new picture every vertical blank when its frame fits
/// in one; it did one every second blank while divides cost their whole
/// latency (`a_divide_costs_only_the_wait_of_the_instruction_that_needs_it`).
#[test]
#[ignore]
fn dead_or_alive_2_story_renders_every_frame() {
    let Some(mut dc) = owner_state("DC_STATE_DOA2", "dead_or_alive_2") else {
        return;
    };
    let mut renders = Vec::new();
    for _ in 0..20 {
        let r = dc.sys.pvr.renders;
        dc.run_frame();
        renders.push(dc.sys.pvr.renders - r);
    }
    assert!(renders[1..].iter().all(|&n| n == 1), "renders per frame {renders:?}");
}

/// Dead or Alive 2 (owner's state, `DC_STATE_DOA2`): Kasumi's training
/// scene, up to the ninja's attack (~12.5 s), renders every vertical
/// blank. The game steps its animation once per rendered frame and cuts
/// the story's shots on time: at one bus clock per main-memory access
/// (`main_memory_accesses_cost_no_bus_clock`) the scene dropped to 30
/// renders a second from ~8 s on, the characters moved at half speed and
/// the shot was cut before it finished. The ninja's cut-scene that
/// follows renders every second blank by the game's own choice (it does
/// so with a CPU twice as fast too).
#[test]
#[ignore]
fn dead_or_alive_2_training_scene_runs_at_full_speed() {
    let Some(mut dc) = owner_state("DC_STATE_DOA2", "dead_or_alive_2") else {
        return;
    };
    let mut slow = Vec::new();
    for f in 0..750 {
        let r = dc.sys.pvr.renders;
        dc.run_frame();
        if f > 0 && dc.sys.pvr.renders - r != 1 {
            slow.push(f);
        }
    }
    assert!(
        slow.is_empty(),
        "{} frames without a render, first {:?}",
        slow.len(),
        &slow[..slow.len().min(8)]
    );
}

/// Pixels that form thin vertical lines: vertical runs of at least 8
/// pixels that are each part of a horizontal run of at most 2. Shadow
/// footprints are blobs; the lines are what dropped volume walls leave.
fn thin_vertical_lines(mask: &[bool], w: usize, h: usize) -> usize {
    let mut thin = vec![false; w * h];
    for y in 0..h {
        let mut x = 0;
        while x < w {
            if !mask[y * w + x] {
                x += 1;
                continue;
            }
            let s = x;
            while x < w && mask[y * w + x] {
                x += 1;
            }
            if x - s <= 2 {
                thin[y * w + s..y * w + x].fill(true);
            }
        }
    }
    let mut n = 0;
    for x in 0..w {
        let mut run = 0;
        for y in 0..=h {
            if y < h && thin[y * w + x] {
                run += 1;
            } else {
                if run >= 8 {
                    n += run;
                }
                run = 0;
            }
        }
    }
    n
}

/// Sonic Adventure 2 (owner's state, `DC_STATE_SA2`, City Escape): the
/// shadow volumes are extruded to a far cap at y ~2e9. Four walls of each
/// had their area rounded to 0 and were dropped (`a_far_extruded_volume_
/// in_front_of_the_floor_shades_nothing`): thin dark lines rose from
/// Sonic's shadow along both of his sides. Counted in the software
/// renderer's shaded pixels over 30 frames.
#[test]
#[ignore]
fn sonic_adventure_2_shadows_leave_no_lines() {
    use aruangen::dc::pvr::{regs::PARAM_BASE, soft, ta};
    let Some(mut dc) = owner_state("DC_STATE_SA2", "e-sonic2") else {
        return;
    };
    dc.set_renderer_gpu(false);
    let (mut lines, mut masked) = (0, 0);
    for _ in 0..30 {
        dc.run_frame();
        let pb = dc.sys.pvr.get(PARAM_BASE);
        let lists = dc.sys.pvr.ta.take_for_render(pb);
        let s = soft::region_setup(&dc.sys.pvr, &dc.sys.vram);
        let f = soft::render_frame(&dc.sys.pvr, &dc.sys.vram, &lists, &s);
        // Shaded = differs from the picture drawn without the volumes.
        let mut bare = lists.clone();
        bare.lists[ta::OPAQUE_MOD] = Default::default();
        let g = soft::render_frame(&dc.sys.pvr, &dc.sys.vram, &bare, &s);
        // Sonic and the street around him (the lower 180 rows). Higher up
        // a few 1-px lines remain where a car's volume wall grazes a
        // surface at the same depth (z within 0.15%): geometry, not walls
        // left out.
        let shaded: Vec<bool> = (0..f.w * f.h)
            .map(|i| i / f.w >= 300 && f.color[i] != g.color[i])
            .collect();
        masked += shaded.iter().filter(|&&m| m).count();
        lines += thin_vertical_lines(&shaded, f.w, f.h);
    }
    assert!(masked > 30 * 1000, "shadows drawn ({masked} shaded pixels)");
    assert_eq!(lines, 0, "thin vertical lines of shadow");
}

/// Mean difference between horizontal neighbours (luma, 0-255): a few
/// units for game pictures, far more for VRAM drawn as noise.
fn noise(dc: &Dreamcast) -> f64 {
    let (px, w, h) = dc.framebuffer();
    let l = |p: u32| ((p >> 16 & 255) * 3 + (p >> 8 & 255) * 6 + (p & 255)) as i32 / 10;
    let mut sum = 0u64;
    let mut n = 0u64;
    for y in (0..h).step_by(4) {
        for x in 0..w - 1 {
            sum += (l(px[y * w + x]) - l(px[y * w + x + 1])).unsigned_abs() as u64;
            n += 1;
        }
    }
    sum as f64 / n.max(1) as f64
}

/// Ecco the Dolphin (owner's F9 dump, `DC_STATE_ECCO` = a copy of its
/// `core.state`, taken on the SEGA logo): the title screen fades out
/// through empty list sets (lists opened and ended with no polygon). They
/// fell back to an old set of the same base, whose textures the game had
/// replaced meanwhile: a frame of VRAM drawn as noise (the "distortion").
#[test]
#[ignore]
fn ecco_title_fade_draws_no_stale_lists() {
    let Some(mut dc) = owner_state("DC_STATE_ECCO", "ecco_the_dolphin") else {
        return;
    };
    let mut worst = 0f64;
    for f in 0..700 {
        dc.run_frame();
        if f >= 550 {
            worst = worst.max(noise(&dc));
        }
    }
    assert!(worst < 12.0, "noisiest frame {worst:.1}");
}

/// Guilty Gear X: its attract screens fade through empty list sets like
/// Code Veronica's menu (`code_veronica_menu_does_not_flicker`); the old
/// fallback to a stale set alternated two pictures (107 A-B-A frames in
/// 3000; none in the first 600 now). Its intro music is CD audio started
/// with table-of-contents entries (`play_by_frame_address_ignores_the_
/// toc_entrys_top_byte`): it must be heard.
#[test]
fn guilty_gear_x_intro_has_music_and_no_flicker() {
    let Some(p) = game("guilty_gear_x") else {
        return;
    };
    let mut dc = Dreamcast::load(&p).unwrap();
    let mut shown = Vec::new();
    let mut audio = Vec::new();
    for _ in 0..600 {
        dc.run_frame();
        audio.extend(dc.take_audio());
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for &x in dc.framebuffer().0 {
            h = (h ^ x as u64).wrapping_mul(0x100_0000_01b3);
        }
        shown.push(h);
    }
    let flips = shown.windows(3).filter(|w| w[0] == w[2] && w[0] != w[1]).count();
    assert_eq!(flips, 0, "pictures alternate");
    // Music from ~8.5 s (frame 521) on.
    let tail = &audio[audio.len() * 9 / 10..];
    let loud = tail.iter().filter(|s| s.unsigned_abs() > 500).count();
    assert!(loud > tail.len() / 10, "intro music silent ({loud} of {})", tail.len());
}
