# AruanGEN

AES Oxide - Sega console emulator cores in Rust: Mega Drive / Genesis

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

## Building

```sh
cargo build --release
cargo test --release --workspace
cargo run --release --example mdshot -- <game.zip> 600 out.png start@300
cargo run --release --example mdsurvey -- <folder> 900
```

The 68000 and Z80 cores come from the AruanCPSX repository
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
- The HV-counter latch and light guns, the Mega-CD / 32X, and EEPROM
  boards wired differently from Sega's are not emulated; .7z archives
  are not read.

## License

MIT. No ROMs are included.
