# AruanGEN

AES Oxide - Sega console emulator cores in Rust: Mega Drive / Genesis and 32X

A standalone library crate. The host loads a game image, drives
`run_frame`, pulls the picture and stereo audio, and feeds controller
input back in.

Implemented clean-room from public hardware documentation and observed
behavior. No per-game tables: the cartridge board comes from the
header and the image itself.

## Features

- **CPUs**: the 68000 and Z80 cores from AruanCPSX (`aruan-m68k`,
  `aruan-z80`), both passing the SingleStepTests vectors (the 68000
  with cycle counts), on one master clock: 68000 at 7.67 MHz (NTSC) /
  7.60 MHz (PAL), Z80 at 3.58 / 3.55 MHz. Z80 bus request and reset,
  the Z80's bank window into 68000 space, TAS without write-back as on
  the console's bus.
- **VDP**: all mode 5 registers, VRAM / CRAM / VSRAM, planes A and B,
  the window, sprites with the per-line sprite and dot limits, masking,
  collision and overflow flags, the sprite attribute cache, H32 / H40,
  interlace modes 1 and 2 (448 / 480 lines), full / cell / line
  horizontal scroll, full / 2-cell vertical scroll, shadow / highlight,
  DMA (68000 to VDP, fill, copy) through timed access slots with the
  68000 halted during bus DMA, the 4-word FIFO, H / V counters with
  their jumps, HBlank / VBlank interrupts and the H-interrupt counter,
  the status register, NTSC / PAL line counts. Mid-line CRAM writes
  land on the dot they were made (palette splits, CRAM dots).
- **Sound**: YM2612 — six 4-operator channels, all eight algorithms,
  feedback, detune / multiple, envelopes with key scaling and SSG-EG,
  LFO tremolo and vibrato, timers A / B, CSM, channel 3 special mode,
  the channel 6 DAC and the discrete chip's 9-bit output with its
  crossover step (switchable). SN76489 PSG — three tones and noise.
  Mixed and resampled to 48 kHz stereo.
- **Controllers**: 3-button and 6-button pads on both ports (the TH
  sequence with its timeout).
- **Cartridges**: .md / .gen / .bin / .smd images, plain or zipped
  (stored, deflated or imploded entries), SMD and interleaved dumps,
  header parsing (region, battery RAM), battery SRAM on odd / even /
  both byte lanes with the $A130F1 switch, serial EEPROM (X24C01, as
  declared in the header), the 512 KiB page mapper of Super Street
  Fighter II (images above 4 MiB).
- Regions: NTSC 60 Hz / PAL 50 Hz from the header, overridable.
- Savestates (they carry the frame on screen when saved), soft reset,
  debug reports, and debug views of the planes, sprites, tiles and
  palette.
- Modelled console: a first model without the trademark security
  system (games run without writing "SEGA" to $A14000).

## 32X

The 32X (Mega Drive 32X / Genesis 32X / Super 32X) runs on top of the
Mega Drive core (`aruangen::mars::Mars`). **No BIOS is needed.**

- **CPUs**: two SH-2s (SH7604, 23 MHz: three times the 68000's clock)
  from AruanCPSX's `aruan-sh2`, with the SH7604's on-chip modules: the
  4 KiB four-way cache (write-through, pseudo-LRU, cache-through /
  associative-purge / address-array / data-array areas, the two-way
  mode with 2 KiB of RAM), the interrupt controller (IRL auto-vectors,
  on-chip vectors and priorities), the division unit (with its 39-clock
  wait and overflow rules), the free-running timer, the watchdog in
  interval mode, the two-channel DMA controller (auto request, DREQ,
  burst / cycle steal, 16-byte units, end interrupts) and the serial
  interface linking master and slave.
- **Adapter**: the 68000 map with the adapter enabled (vector ROM at
  $000000 with the RAM-backed level-4 vector, the fixed and banked
  cartridge windows at $880000 / $900000, frame buffer and overwrite
  image at $840000, the 32X registers at $A15100, "MARS" at $A130EC,
  RV mode for ROM-to-VRAM DMA); the SH-2 map (boot ROMs, system and
  VDP registers, palette, cartridge, frame buffer, 256 KiB SDRAM) with
  wait states from the hardware manual; FM / RV access arbitration;
  the eight communication words; VRES, V, H (H count, HEN), CMD and
  PWM interrupts per CPU; the 68000-to-SH-2 DREQ FIFO (two 4-word
  blocks) feeding SH-2 DMA; the Z80's bank window onto the registers.
- **VDP**: two 1-Mbit frame buffers with the line table, packed-pixel,
  direct-colour and run-length lines, the one-dot screen shift, auto
  fill, the overwrite image, byte writes of 0 ignored, swaps at the
  vertical blank (at once in blank mode), the VBLK / HBLK / PEN / FEN
  flags (FEN shows the per-line DRAM refresh), the 240-line PAL mode,
  and compositing with the Mega Drive picture: PRI and each colour's
  through bit put the 32X pixel in front of or behind the Mega Drive,
  whose colour-0 pixels are transparent.
- **PWM**: both channels with their 3-entry FIFOs, cycle register,
  routing (left / right / swapped / off), mono writes, the timer
  interrupt and DREQ for DMA-fed sound, mixed with the YM2612 and PSG
  and resampled to 48 kHz.
- **Start-up without BIOS**: our own 68000 vector ROM and SH-2 boot
  programs, written from the hardware manual's description (cache on,
  checksum to communication word 8, the initial data from the header
  at $3C0 copied to SDRAM, VBR, "M_OK" / "S_OK", the start addresses).
  The cartridge's own initial program at $3F0 runs as on the console.
  Sega's boot ROMs can be used instead (`Bios32x`), never required.
- Cartridges: .32x / .bin images, plain or zipped, detected by the
  header ("SEGA 32X" or the "MARS" user header); battery RAM and
  serial EEPROM as on the Mega Drive; 4 MiB of ROM.
- Savestates carry the composited picture; reset sends VRES; debug
  report and views (both frame buffers, the 32X palette).

## Usage

```rust
use aruangen::md::{button, Inputs, MegaDrive, Region};

let mut md = MegaDrive::load("game.zip".as_ref())?;
md.set_six_button(0, true);
md.set_inputs(Inputs { pads: [button::START | button::A, 0] });
md.run_frame();
let (pixels, width, height) = md.framebuffer(); // 256/320 x 224/240, 0x00RRGGBB
let audio = md.take_audio();                     // interleaved stereo i16, 48 kHz
let state = md.save_state();                     // md.load_state(&state)
let battery = md.nvram();                        // md.set_nvram(&data)
let hz = md.refresh_rate();
md.set_region(Region::Europe);                   // power cycle as a PAL console
```

32X usage:

```rust
use aruangen::mars::{Bios32x, Mars, is_32x_image};

let mut m = Mars::load("game.32x".as_ref())?;              // built-in boot
// let bios = Bios32x::from_dir("BIOS Files".as_ref())?;   // optional
// let mut m = Mars::load_with_bios("game.32x".as_ref(), Some(bios))?;
m.set_inputs(Inputs { pads: [button::START, 0] });
m.run_frame();
let (pixels, width, height) = m.framebuffer();  // 320 x 224 / 240 when the 32X shows
let audio = m.take_audio();                     // Mega Drive sound + PWM, 48 kHz stereo
let state = m.save_state();                     // m.load_state(&state)
```

`Mars` has the same methods as `MegaDrive` (`set_six_button`, `reset`,
`refresh_rate`, `nvram` / `set_nvram` / `take_nvram_dirty`, `region` /
`set_region`, `title`, `frame_count`, `debug_report`, `debug_views`).

## Building

```sh
cargo build --release
cargo test --release --workspace
cargo run --release --example mdshot -- <game.zip> 600 out.png start@300
cargo run --release --example mdsurvey -- <folder> 900
cargo run --release --example marsshot -- <game.zip> 900 out.png start@600
cargo run --release --example marssurvey -- <folder> 1800 <shots dir>
```

The 68000, Z80 and SH-2 cores come from the AruanCPSX repository
(github.com/aruantec/AES_CPS-X).

Test ROMs run when present in `%LOCALAPPDATA%/AruanGEN/testdata`
(`MD_TEST_ROMS`) and are skipped otherwise:
- **VDP Port Access Test ROM** (Nemesis): 121 of 122 pass (FIFO, DMA
  transfer / fill / copy in all their corner cases, busy flags, read
  targets, byte swapping, HV latch, blanking flags). "FIFO Wait States"
  still fails: it needs the exact dot positions of the access slots.
- **Sprite Masking and Overflow** (Nemesis): all nine cases in H32 and
  H40.
- **68000**: BCD verifier (flamewing), opcode sizes (r57shell) and
  illegal opcodes (Charles MacDonald) pass; the CPU core also passes
  every SingleStepTests 68000 vector, cycle counts included.
- Shadow / highlight, 1536-colour, CRAM-dot, window and V-counter test
  programs and the Overdrive / Overdrive 2 demos run (checked by eye).

Speed: about 800-1100 frames per second single-threaded in release
builds (13-18 times real time) on a desktop PC, measured in gameplay.

32X:
- **32X 240p Test Suite** (Dasutin, `%LOCALAPPDATA%/AruanGEN/testdata/32x`,
  `MARS_TEST_ROMS`): boots to its menu.
- A small 32X program assembled inside the unit tests (68000 + both
  SH-2s) boots with the built-in start-up, draws and answers through
  the communication ports; the SH7604 modules have their own tests.
- All 31 US / European 32X games of the test library boot, show their
  32X picture, play sound and reach gameplay (Doom, Virtua Racing
  Deluxe, Star Wars Arcade, Knuckles' Chaotix, Space Harrier, After
  Burner, Virtua Fighter, Mortal Kombat II, Metal Head, Kolibri, Shadow
  Squadron, Tempo, Blackthorne and the rest) — with the built-in
  start-up and with Sega's boot ROMs alike; none needs the BIOS.
- Speed: 125-215 frames per second single-threaded (2-3.5 times real
  time), measured over 30 s of each game. The two SH-2s take turns
  every 24 of their clocks; longer turns run faster (96 clocks: +15%)
  but let one CPU see the other's writes later, shorter ones cost speed
  (8 clocks: -15%).

Known gaps:
- Only mode 5 (no Master System mode 4).
- Layers are drawn per line: register and VRAM changes in the middle of
  a line take effect on the next one (CRAM changes are dot-exact).
- The window bug (plane A columns next to a left-side window) and the
  partial-column vertical scroll quirk are not modelled; demos that
  write CRAM in step with the beam (direct-colour DMA) need dot-exact
  access slots and do not show their picture.
- A Z80 access to 68000 memory delays the Z80 but not the 68000.
- LFO vibrato depth is approximated from the documented cent values.
- 32X: contention between the 68000 and the two SH-2s is modelled by
  fixed wait states only (no bus arbitration); an SH-2 reading the
  cartridge while RV = 1 is served instead of waiting; palette accesses
  outside the blanking periods are served; Mega Drive interlace modes
  and H32 are not composited with a 32X picture (the 32X has neither);
  the SH-2 instruction timings are the manual's minimums without
  pipeline contention; the user break controller and SH-2 standby
  modes are register storage only. The real boot ROMs reach the games
  about 20 frames later than the built-in start-up (they test SDRAM
  first).
- The HV-counter latch and light guns, the Mega-CD, and EEPROM
  boards wired differently from Sega's are not emulated; .7z archives
  are not read.

## License

MIT. No ROMs are included.
