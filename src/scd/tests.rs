use super::*;

fn system(tag: &str) -> SegaCd {
    let path = std::env::temp_dir().join(format!("aruangen-scd-{}-{tag}.iso", std::process::id()));
    let mut image = vec![0; 32 * 2048];
    image[..16].copy_from_slice(b"SEGADISCSYSTEM  ");
    image[0x100..0x110].copy_from_slice(b"SEGA MEGA DRIVE ");
    image[0x1f0] = b'U';
    for (addr, v) in [
        (0x30, 0x200),
        (0x34, 0x600),
        (0x40, 0x800),
        (0x44, 0x800),
        (0x818, 0x20),
    ] {
        set(&mut image, addr, v)
    }
    put(&mut image, 0x820, 8);
    put(&mut image, 0x822, 10);
    put(&mut image, 0x828, 0x4e75);
    for (at, code) in [
        (0x784, [0x33fc, 0x1234, 0xa1, 0x2010, 0x60fe]),
        (0x82a, [0x33fc, 0x5678, 0xff, 0x8020, 0x60fe]),
    ] {
        for (i, w) in code.into_iter().enumerate() {
            put(&mut image, at + i * 2, w)
        }
    }
    std::fs::write(&path, image).unwrap();
    let cd = SegaCd::load(&path);
    let _ = std::fs::remove_file(path);
    cd.unwrap()
}

#[test]
fn both_processors_boot_and_restore_without_firmware() {
    let mut cd = system("boot");
    cd.run_frame();
    let h = &cd.bus.cd.as_ref().unwrap().hw;
    assert_eq!(word(&h.reg, 16), 0x1234);
    assert_eq!(word(&h.reg, 32), 0x5678);
    let state = cd.save_state();
    cd.run_frame();
    cd.load_state(&state).unwrap();
    assert_eq!(cd.save_state(), state);
    assert!(cd.load_state(&state[..600]).is_err());
    assert_eq!(cd.save_state(), state);
    cd.set_nvram(&[42; 8192]);
    cd.set_region(Region::Europe);
    cd.reset();
    assert_eq!(cd.nvram().unwrap(), vec![42; 8192]);
}

#[test]
fn stamp_pixels_and_cell_banks_keep_their_order() {
    let mut cd = system("stamp");
    let h = &mut cd.bus.cd.as_mut().unwrap().hw;
    put(&mut h.ram, 0, 1);
    h.ram[128..132].copy_from_slice(&[0x12, 0x34, 0x56, 0x78]);
    for (offset, value) in [(0x5e, 0x1000), (0x62, 8), (0x64, 1), (0x66, 0x800)] {
        put(&mut h.reg, offset, value)
    }
    put(&mut h.ram, 0x2004, 0x0800);
    h.draw_stamps();
    assert_eq!(&h.ram[0x4000..0x4004], &[0x12, 0x34, 0x56, 0x78]);
    h.reg[3] = 4;
    assert_eq!(h.mapped(0x20004, false), 512);
    assert_eq!(h.mapped(0, true), 2);
    h.write8(0x80000, 0xa);
    h.write8(0x80001, 0xb);
    assert_eq!(h.read8(0xc0000), 0xab);
    assert_eq!(h.read8(0x80000), 0xa);
    h.reg[3] = 12;
    h.write8(0x80001, 0xf);
    assert_eq!(h.read8(0x80001), 0xb);
    h.reg[3] = 5;
    assert_eq!(h.mapped(0x20004, false), 514);
    assert_eq!(h.mapped(0, true), 0);
}

#[test]
fn pcm_loop_and_pan() {
    let mut cd = system("pcm");
    let h = &mut cd.bus.cd.as_mut().unwrap().hw;
    h.pcm[9] = 128;
    h.pcm[8] = 254;
    h.pcm[16..22].copy_from_slice(&[255, 15, 0, 8, 1, 0]);
    h.wave[..3].copy_from_slice(&[1, 129, 255]);
    assert_eq!(h.pcm_tick(), [-119, 0]);
    assert_eq!(h.pcm_tick(), [119, 0]);
    assert_eq!(h.pcm_tick(), [119, 0]);
}

#[test]
fn vdp_word_ram_dma_latches_the_previous_word_across_wrap() {
    let mut cd = system("dma");
    let b = &mut cd.bus;
    let h = &mut b.cd.as_mut().unwrap().hw;
    put(&mut h.ram, 0x1fffe, 0x222);
    put(&mut h.ram, 0, 0x444);
    put(&mut h.ram, 2, 0x666);
    // Transfer three words from $200000 into CRAM.
    for command in [0x9303, 0x9400, 0x9500, 0x9600, 0x9710, 0xc000] {
        b.vdp.write_control(command);
    }
    assert!(b.vdp.write_control(0x0080));
    b.vdp_run(50000);
    assert_eq!(&b.vdp.cram[..3], &[0x222, 0x444, 0x666]);
}

#[test]
fn consecutive_sectors_do_not_restart_the_seek() {
    let mut cd = system("seek");
    let unit = cd.bus.cd.as_mut().unwrap();
    let (h, c) = (&mut unit.hw, &mut unit.cpu);
    c.pc = 0x5f22;
    c.a[0] = 0x7000;
    set(&mut h.prg, 0x7000, 1);
    set(&mut h.prg, 0x7004, 3);
    c.d[0] = 0x20;
    h.service(c);
    c.d[0] = 0x81;
    h.service(c);
    assert_eq!(h.prg[0x5e81], 8);
    h.ticks = h.sector_ready;
    h.service(c);
    assert_eq!(h.prg[0x5e81], 1);
    h.sector_tick = h.ticks + 166667;
    c.d[0] = 0x8d;
    h.service(c);
    c.d[0] = 0x81;
    h.service(c);
    assert_eq!(h.prg[0x5e81], 1);
    c.d[0] = 0x8a;
    h.service(c);
    assert_eq!(c.sr & 1, 1);
}

#[test]
fn pad_service_reports_edges_once_and_restores_held_buttons() {
    use crate::md::{Inputs, button};
    let mut cd = system("pads");
    let poll = |cd: &mut SegaCd, pads| {
        cd.set_inputs(Inputs { pads });
        cd.cpu.pc = 0xff0000;
        cd.bus.ram[..6].copy_from_slice(&[0x4e, 0xb8, 0x02, 0x98, 0x60, 0xfe]);
        cd.run_frame();
        long(&cd.bus.ram, 0xfe20)
    };
    assert_eq!(poll(&mut cd, [button::START, button::B]), 0x8080_1010);
    let held = cd.save_state();
    assert_eq!(poll(&mut cd, [0, 0]), 0);
    cd.load_state(&held).unwrap();
    assert_eq!(
        poll(&mut cd, [button::START | button::UP, button::B]),
        0x8101_1000
    );
    assert_eq!(poll(&mut cd, [0, 0]), 0);
    assert_eq!(poll(&mut cd, [button::START, 0]), 0x8080_0000);
}

#[test]
fn unused_boot_rom_does_not_signal_an_early_transfer() {
    let mut cd = system("rom");
    assert_eq!(cd.bus.read16(0x1c800), 0xffff);
    assert_eq!(cd.bus.read16(0x1c802), 0xffff);
}

#[test]
fn timed_playback_reports_seek_before_playing() {
    let mut cd = system("music");
    let unit = cd.bus.cd.as_mut().unwrap();
    let (h, c) = (&mut unit.hw, &mut unit.cpu);
    c.pc = 0x5f22;
    c.a[0] = 0x7000;
    set(&mut h.prg, 0x7000, 0x0002_0000);
    c.d[0] = 0x14;
    h.service(c);
    c.d[0] = 0x81;
    h.service(c);
    assert_eq!(h.prg[0x5e80], 8);
    h.service(c);
    assert_eq!(h.prg[0x5e80], 1);
}
