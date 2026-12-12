use super::*;

fn no_mem(_: u32) -> u16 {
    0
}

/// A VDP with the display on, H40, auto-increment 2.
fn vdp() -> Vdp {
    let mut v = Vdp::new(false);
    for (r, val) in [(1u16, 0x54u16), (12, 0x81), (15, 2)] {
        v.write_control(0x8000 | r << 8 | val);
    }
    v
}

fn set_addr(v: &mut Vdp, code: u8, addr: u16) {
    let c = code as u16;
    v.write_control((c & 3) << 14 | (addr & 0x3FFF));
    v.write_control((c & 0x3C) << 2 | addr >> 14);
}

#[test]
fn vram_writes_go_through_the_fifo() {
    let mut v = vdp();
    set_addr(&mut v, 1, 0x1000);
    v.write_data(0x1234);
    assert_eq!(v.vram[0x1000], 0, "not written before a slot");
    v.run_until(v.t + LINE_MCLK, &mut no_mem);
    assert_eq!(&v.vram[0x1000..0x1002], &[0x12, 0x34]);
    // Odd addresses swap the bytes.
    set_addr(&mut v, 1, 0x2001);
    v.write_data(0xABCD);
    v.run_until(v.t + LINE_MCLK, &mut no_mem);
    assert_eq!(&v.vram[0x2000..0x2002], &[0xCD, 0xAB]);
}

#[test]
fn fifo_fills_after_four_writes_on_an_active_line() {
    let mut v = vdp();
    set_addr(&mut v, 1, 0);
    for i in 0..4 {
        assert!(!v.fifo_full());
        v.write_data(i);
    }
    assert!(v.fifo_full());
    let t0 = v.t;
    let t = v.run_while(&mut no_mem, Vdp::fifo_full);
    // A VRAM word needs two of the 18 slots of an active H40 line.
    assert!(t - t0 <= 2 * LINE_MCLK / 18 + LINE_MCLK / 18, "{}", t - t0);
}

#[test]
fn vram_fill_writes_the_high_byte() {
    let mut v = vdp();
    v.write_control(0x8F01); // increment 1
    v.write_control(0x9300 | 8); // length 8
    v.write_control(0x9400);
    v.write_control(0x9780); // fill
    // VRAM write with DMA: CD5 set.
    v.write_control(0x4000 | 0x0100);
    v.write_control(0x0080);
    assert_eq!(v.dma, DmaKind::FillArmed);
    v.write_data(0xAA55);
    v.run_while(&mut no_mem, |v| v.dma != DmaKind::None || !v.fifo_empty());
    assert_eq!(
        &v.vram[0x100..0x10A],
        &[0xAA, 0x55, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x00, 0xAA]
    );
    assert_eq!(v.reg[19] | v.reg[20], 0, "length counted down");
}

#[test]
fn bus_dma_copies_words_and_wraps_the_source() {
    let mut v = vdp();
    v.write_control(0x9300 | 3);
    v.write_control(0x9400);
    // Source 0x01FFFC (word address 0xFFFE).
    v.write_control(0x95FE);
    v.write_control(0x96FF);
    v.write_control(0x9700);
    v.write_control(0xC000); // CRAM write
    let started = v.write_control(0x0080);
    assert!(started);
    let mut mem = |a: u32| (a >> 1) as u16;
    v.run_while(&mut mem, |v| v.dma_feeding() || !v.fifo_empty());
    // 0x1FFFC, 0x1FFFE, then the low 17 bits wrap to 0x00000.
    assert_eq!(&v.cram[..3], &[0xFFFE & 0xEEE, 0xFFFF & 0xEEE, 0]);
}

#[test]
fn counters_and_status() {
    let mut v = vdp();
    // Run to line 100 offset 0.
    v.run_until(100 * LINE_MCLK, &mut no_mem);
    assert_eq!(v.line, 100);
    assert_eq!(v.hv_counter(v.t) >> 8, 100);
    assert_eq!(v.h_counter(v.t), 0);
    // After the H-blank starts the V counter has moved on.
    let t = v.t + HINT_AT + 10;
    v.run_until(t, &mut no_mem);
    assert_eq!(v.hv_counter(t) >> 8, 101);
    assert_ne!(v.status(t) & 4, 0, "H-blank flag");
    // Into the vertical blank: V counter 0xE0, VB flag.
    v.run_until(224 * LINE_MCLK + 100, &mut no_mem);
    assert!(v.frame_done);
    assert!(v.vint_pending);
    assert_ne!(v.status(v.t) & 8, 0);
    assert_eq!(v.hv_counter(v.t) >> 8, 0xE0);
    // NTSC counter jumps from EA to E5.
    v.run_until(234 * LINE_MCLK + 100, &mut no_mem);
    assert_eq!(v.hv_counter(v.t) >> 8, 0xEA);
    v.run_until(235 * LINE_MCLK + 100, &mut no_mem);
    assert_eq!(v.hv_counter(v.t) >> 8, 0xE5);
}

#[test]
fn hint_every_n_lines() {
    let mut v = vdp();
    v.write_control(0x8A03); // every 4th line
    v.write_control(0x8014); // HINT on
    // Reload the counter during a blank line first.
    v.run_until(262 * LINE_MCLK, &mut no_mem);
    v.int_ack(4);
    let mut lines = Vec::new();
    for l in 0..20u64 {
        v.run_until(262 * LINE_MCLK + l * LINE_MCLK + HINT_AT + 1, &mut no_mem);
        if v.hint_pending {
            lines.push(l);
            v.int_ack(4);
        }
    }
    // The count starts at the end of the last blanked line: with a
    // reload of 3 the interrupts come at the end of lines 2, 6, 10...
    assert_eq!(lines, vec![2, 6, 10, 14, 18]);
}

#[test]
fn long_bus_dma_runs_to_the_end() {
    // 16K words on active lines take about 2.5 frames; the wait used to
    // give up after one frame and let the 68000 run into the transfer.
    let mut v = vdp();
    v.write_control(0x9300);
    v.write_control(0x9440); // 0x4000 words
    v.write_control(0x9500);
    v.write_control(0x9680);
    v.write_control(0x977F); // source 0xFF0000
    v.write_control(0x4000);
    assert!(v.write_control(0x0080));
    let mut mem = |a: u32| (a >> 1) as u16;
    let t0 = v.t;
    let t = v.run_while(&mut mem, Vdp::dma_feeding);
    assert_eq!(v.dma, DmaKind::None);
    assert!(t - t0 > 2 * 262 * LINE_MCLK, "{}", (t - t0) / LINE_MCLK);
    v.run_while(&mut mem, |v| !v.fifo_empty());
    assert_eq!(
        &v.vram[0x7FFE..0x8000],
        &[0xBF, 0xFF],
        "last word of 0x7F8000..=0x7FBFFF"
    );
}

#[test]
fn fifo_stays_full_while_the_oldest_word_is_written() {
    let mut v = vdp();
    v.run_until(10 * LINE_MCLK + 100, &mut no_mem);
    set_addr(&mut v, 1, 0x8000);
    for i in 0..6 {
        if v.fifo_full() {
            v.run_while(&mut no_mem, Vdp::fifo_full);
        }
        v.write_data(i);
    }
    let t0 = v.t;
    let mut seen = Vec::new();
    for k in 1..8u64 {
        v.run_until(t0 + k * 112, &mut no_mem);
        seen.push(v.status(v.t) & 0x0300);
    }
    assert_eq!(seen[0], 0x0100, "still full right after the wait");
}

/// Drain everything pending.
fn settle(v: &mut Vdp) {
    v.run_while(&mut no_mem, |v| !v.fifo_empty() || v.dma != DmaKind::None);
}

#[test]
fn unused_read_bits_come_from_the_next_fifo_entry() {
    let mut v = vdp();
    set_addr(&mut v, 1, 0x8000);
    for w in [0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666] {
        if v.fifo_full() {
            v.run_while(&mut no_mem, Vdp::fifo_full);
        }
        v.write_data(w);
    }
    settle(&mut v);
    // Six writes into a 4-entry ring: the next entry holds 0x3333.
    set_addr(&mut v, 4, 0); // VSRAM read
    assert_eq!(v.read_data(), 0x3000);
    set_addr(&mut v, 8, 0); // CRAM read
    assert_eq!(v.read_data(), 0x3111);
}

#[test]
fn register_write_reloads_the_code_register() {
    let mut v = vdp();
    set_addr(&mut v, 1, 0x8000);
    v.write_control(0x8F02); // register write: code becomes 0b10
    v.write_data(0x1234);
    settle(&mut v);
    assert_eq!(&v.vram[0x8000..0x8002], &[0, 0], "write went to no memory");
}

#[test]
fn vram_copy_inverts_address_bit_0() {
    let mut v = vdp();
    v.vram[0x9000..0x9004].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
    v.write_control(0x8F01);
    v.write_control(0x9303); // 3 bytes
    v.write_control(0x9400);
    v.write_control(0x9500);
    v.write_control(0x9690);
    v.write_control(0x97C0); // copy
    v.write_control(0x0000); // VRAM read code with CD5: copy to 0x8000
    v.write_control(0x00C2);
    settle(&mut v);
    // Byte n goes from 0x9000+n^1 to 0x8000+n^1.
    assert_eq!(&v.vram[0x8000..0x8004], &[0x11, 0x22, 0x00, 0x44]);
}

#[test]
fn fill_counts_the_source_registers_and_shows_busy_when_armed() {
    let mut v = vdp();
    v.write_control(0x8F01);
    v.write_control(0x9304);
    v.write_control(0x9400);
    v.write_control(0x95FA);
    v.write_control(0x9600);
    v.write_control(0x9780);
    v.write_control(0x4000);
    v.write_control(0x0082);
    assert_ne!(v.status(v.t) & 2, 0, "busy before the data write");
    v.write_data(0x1234);
    settle(&mut v);
    assert_eq!(v.reg[21], 0xFE);
}

#[test]
fn cram_fill_writes_the_next_fifo_entry() {
    let mut v = vdp();
    set_addr(&mut v, 3, 0);
    for w in [0x0222, 0x0444, 0x0666, 0x0888] {
        if v.fifo_full() {
            v.run_while(&mut no_mem, Vdp::fifo_full);
        }
        v.write_data(w);
    }
    settle(&mut v);
    v.write_control(0x8F00);
    v.write_control(0x9302);
    v.write_control(0x9400);
    v.write_control(0x9780);
    v.write_control(0xC020); // CRAM write at 0x20 with DMA
    v.write_control(0x0080);
    v.write_data(0x0AAA);
    settle(&mut v);
    // The ring after the fill's own write: 0x0444 is the oldest entry.
    assert_eq!(v.cram[0x10], 0x0444);
}

#[test]
fn data_write_during_a_fill_changes_the_fill_byte() {
    let mut v = vdp();
    v.write_control(0x8F01);
    v.write_control(0x9300);
    v.write_control(0x9401); // 256 bytes
    v.write_control(0x9780);
    v.write_control(0x4000);
    v.write_control(0x0082); // fill at 0x8000
    v.write_data(0x1234);
    v.run_until(v.t + 300, &mut no_mem);
    v.write_data(0x5678);
    settle(&mut v);
    assert_eq!(v.vram[0x80FE], 0x56);
}

#[test]
fn hv_latch_holds_its_value() {
    let mut v = vdp();
    v.run_until(50 * LINE_MCLK + 500, &mut no_mem);
    v.write_control(0x8006);
    let a = v.hv_counter(v.t);
    v.run_until(v.t + 5000, &mut no_mem);
    assert_eq!(v.hv_counter(v.t), a);
    v.write_control(0x8004);
    assert_ne!(v.hv_counter(v.t), a);
    v.run_until(v.t + 5000, &mut no_mem);
    v.write_control(0x8006);
    assert_eq!(v.hv_counter(v.t), a, "re-enabling keeps the latched value");
}

/// Write one sprite table entry (H32 table at 0xE000).
fn sprite(v: &mut Vdp, i: usize, y: u16, size: u8, link: u8, tile: u16, x: u16) {
    let e = 0xE000 + i * 8;
    let bytes = [
        (y >> 8) as u8,
        y as u8,
        size,
        link,
        (tile >> 8) as u8,
        tile as u8,
        (x >> 8) as u8,
        x as u8,
    ];
    for (k, b) in bytes.iter().enumerate() {
        v.vram_write((e + k) as u16, *b);
    }
}

#[test]
fn line_full_of_dots_lets_a_first_sprite_mask_the_next_line() {
    let mut v = Vdp::new(false);
    for (r, val) in [(1u16, 0x44u16), (5, 0x70), (12, 0x00)] {
        v.write_control(0x8000 | r << 8 | val);
    }
    // Tile 1: solid colour 1.
    for b in &mut v.vram[32..64] {
        *b = 0x11;
    }
    // From line 21: a first-place X=0 sprite, then a visible one.
    sprite(&mut v, 0, 128 + 21, 0x00, 1, 0, 0);
    sprite(&mut v, 1, 128 + 21, 0x00, 2, 1, 128 + 100);
    // Line 20: eight 32-dot sprites = the whole 256-dot budget.
    for i in 2..10 {
        sprite(&mut v, i, 128 + 20, 0x0C, i as u8 + 1, 0, 160);
    }
    sprite(&mut v, 9, 128 + 20, 0x0C, 0, 0, 160);
    let mut buf = [0u8; MAX_W];
    v.line = 20;
    v.draw_sprites(&mut buf, 256);
    assert!(
        v.prev_dot_overflow,
        "an exactly full line counts as overflow"
    );
    v.line = 21;
    let mut buf = [0u8; MAX_W];
    v.draw_sprites(&mut buf, 256);
    assert_eq!(buf[100] & 15, 0, "masked by the X=0 sprite in first place");
}
