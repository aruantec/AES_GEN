//! Saturn disc images: CUE sheets (binary data / audio files, WAVE, MP3
//! and FLAC audio), CloneCD `.ccd` + `.img`, Alcohol `.mds` + `.mdf`,
//! plain `.iso` / `.bin` images, and `.7z` / `.zip` archives holding any
//! of them (extracted once into a cache folder). Plus the system ID at
//! the start of the disc and ISO 9660 lookups.
//!
//! Addresses are frame addresses (FAD = LBA + 150). Every sector the
//! table of contents covers exists: gaps no file stores read as silence
//! (audio) or as zero-filled data sectors with a valid header.
//! Compressed audio is decoded on a worker thread per track, started on
//! first access; a read blocks until its sector is decoded, so the bytes
//! never depend on timing.

use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

/// Frame addresses (FAD) count the two-second lead-in: FAD = LBA + 150.
pub const FAD_OFFSET: u32 = 150;
/// Bytes of a raw sector.
pub const RAW: usize = 2352;
/// Stereo frames of 44.1 kHz audio in one sector.
const SECTOR_FRAMES: u64 = 588;
/// Decoded audio tracks kept in memory at once.
const MAX_LIVE: usize = 3;
/// The next audio file starts decoding this close to the current one's end.
const PREFETCH_FRAMES: u64 = 10 * 44100;
const SYNC: [u8; 12] = [
    0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0,
];

/// One track of the table of contents.
#[derive(Clone, Debug)]
pub struct Track {
    pub number: u8,
    /// FAD of INDEX 01 (the first sector of the track proper).
    pub start: u32,
    /// Sectors from `start` to the next track's INDEX 01 (or lead-out).
    pub sectors: u32,
    pub audio: bool,
    /// Control / ADR byte as the TOC reports it (0x41 data, 0x01 audio).
    pub ctrl_adr: u8,
    /// 1 or 2 for data tracks, 0 for audio.
    pub mode: u8,
    /// Sectors before `start` that belong to this track (INDEX 00 or
    /// PREGAP).
    pub pregap: u32,
}

/// What the CD block reads. Raw sectors are 2352 bytes: data sectors
/// with sync + header + user data (mode 1: 2048 bytes at offset 16;
/// mode 2: subheader at 16, user data at 24), audio sectors as 588
/// stereo frames of 16-bit little-endian PCM.
pub trait SectorSource: Send {
    fn tracks(&self) -> &[Track];
    /// FAD of the lead-out.
    fn lead_out(&self) -> u32;
    /// False when the sector does not exist.
    fn read_raw(&mut self, fad: u32, out: &mut [u8; 2352]) -> bool;
}

/// The system ID (first 256 bytes of the disc), strings with trailing
/// spaces cut.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Header {
    pub hardware_id: String,
    pub maker: String,
    pub product: String,
    pub version: String,
    pub date: String,
    pub device: String,
    /// Compatible area symbols, e.g. "JTUE".
    pub area: String,
    pub peripherals: String,
    pub title: String,
    pub ip_size: u32,
    pub master_stack: u32,
    pub slave_stack: u32,
    pub first_read_addr: u32,
    pub first_read_size: u32,
}

impl Header {
    /// Parses the first 256 bytes of the system area.
    pub fn parse(b: &[u8]) -> Option<Header> {
        if b.len() < 256 || !b.starts_with(b"SEGA ") {
            return None;
        }
        let s = |a: usize, n: usize| {
            String::from_utf8_lossy(&b[a..a + n])
                .trim_end_matches([' ', '\0'])
                .to_string()
        };
        let w = |a: usize| u32::from_be_bytes(b[a..a + 4].try_into().unwrap());
        Some(Header {
            hardware_id: s(0, 16),
            maker: s(0x10, 16),
            product: s(0x20, 10),
            version: s(0x2A, 6),
            date: s(0x30, 8),
            device: s(0x38, 8),
            area: s(0x40, 10),
            peripherals: s(0x50, 16),
            title: s(0x60, 112),
            ip_size: w(0xE0),
            master_stack: w(0xE8),
            slave_stack: w(0xEC),
            first_read_addr: w(0xF0),
            first_read_size: w(0xF4),
        })
    }
}

/// An ISO 9660 directory record. "." and ".." keep those names; file
/// names lose their ";1" version.
#[derive(Clone, Debug, PartialEq)]
pub struct DirEntry {
    pub name: String,
    /// FAD of the first sector of the extent.
    pub fad: u32,
    pub size: u32,
    /// File flags (bit 1 = directory).
    pub flags: u8,
}

impl DirEntry {
    pub fn is_dir(&self) -> bool {
        self.flags & 2 != 0
    }
    /// The "." record (the directory itself).
    pub fn is_self(&self) -> bool {
        self.name == "."
    }
    /// The ".." record.
    pub fn is_parent(&self) -> bool {
        self.name == ".."
    }
}

// ---------------------------------------------------------------- sectors

fn bcd(v: u32) -> u8 {
    ((v / 10) << 4 | v % 10) as u8
}

/// Minutes, seconds, frames of a FAD (75 frames per second).
pub fn fad_to_msf(fad: u32) -> (u32, u32, u32) {
    (fad / 4500, fad / 75 % 60, fad % 75)
}

pub fn msf_to_fad(m: u32, s: u32, f: u32) -> u32 {
    (m * 60 + s) * 75 + f
}

/// The 4-byte sector header (BCD address + mode).
fn sector_header(fad: u32, mode: u8) -> [u8; 4] {
    let (m, s, f) = fad_to_msf(fad);
    [bcd(m), bcd(s), bcd(f), mode]
}

const EDC_TABLE: [u32; 256] = {
    // Reflected form of (x^16 + x^15 + x^2 + 1)(x^16 + x^2 + x + 1).
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xD801_8001
            } else {
                c >> 1
            };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
};

/// Error detection code over `b` (ECMA-130 14.3).
pub fn edc(b: &[u8]) -> u32 {
    b.iter().fold(0u32, |c, &x| {
        (c >> 8) ^ EDC_TABLE[((c ^ x as u32) & 0xFF) as usize]
    })
}

/// GF(2^8) with x^8 + x^4 + x^3 + x^2 + 1: (exp, log).
const GF: ([u8; 512], [u8; 256]) = {
    let mut exp = [0u8; 512];
    let mut log = [0u8; 256];
    let mut v: u32 = 1;
    let mut i = 0;
    while i < 255 {
        exp[i] = v as u8;
        exp[i + 255] = v as u8;
        log[v as usize] = i as u8;
        v <<= 1;
        if v & 0x100 != 0 {
            v ^= 0x11D;
        }
        i += 1;
    }
    (exp, log)
};

fn gf_mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.0[GF.1[a as usize] as usize + GF.1[b as usize] as usize]
    }
}

fn gf_div(a: u8, b: u8) -> u8 {
    if a == 0 {
        0
    } else {
        GF.0[GF.1[a as usize] as usize + 255 - GF.1[b as usize] as usize]
    }
}

/// Two parity bytes for a Reed-Solomon vector of length `n` whose check
/// equations are sum(v) = 0 and sum(v[i] * a^(n-1-i)) = 0; the parity
/// takes the last two places.
fn rs_parity(data: impl Iterator<Item = u8>, n: usize) -> (u8, u8) {
    let (mut s0, mut s1) = (0u8, 0u8);
    for (i, v) in data.enumerate() {
        s0 ^= v;
        s1 ^= gf_mul(v, GF.0[n - 1 - i]);
    }
    let p0 = gf_div(s0 ^ s1, 3); // 3 = a^1 + a^0
    (p0, s0 ^ p0)
}

/// P and Q parity of a sector (ECMA-130 Annex A) over bytes 12..2076,
/// written to 2076..2352. The 2064 bytes are 1032 16-bit words; each
/// byte position within a word forms its own set of vectors.
fn ecc_fill(s: &mut [u8; RAW]) {
    let at = |w: usize, plane: usize| 12 + 2 * w + plane;
    for plane in 0..2 {
        for col in 0..43 {
            let (a, b) = rs_parity((0..24).map(|m| s[at(43 * m + col, plane)]), 26);
            s[at(43 * 24 + col, plane)] = a;
            s[at(43 * 25 + col, plane)] = b;
        }
        for diag in 0..26 {
            let (a, b) = rs_parity(
                (0..43).map(|m| s[at((44 * m + 43 * diag) % 1118, plane)]),
                45,
            );
            s[at(1118 + diag, plane)] = a;
            s[at(1144 + diag, plane)] = b;
        }
    }
}

/// Builds a full sector around user data already at `out[16..2064]`
/// (mode 1) or `out[24..2072]` (mode 2 form 1): sync, header, EDC, ECC.
fn finish_data_sector(out: &mut [u8; RAW], fad: u32, mode: u8) {
    out[..12].copy_from_slice(&SYNC);
    out[12..16].copy_from_slice(&sector_header(fad, mode));
    if mode == 2 {
        // Form 1 subheader (submode: data), twice.
        out[16..24].copy_from_slice(&[0, 0, 8, 0, 0, 0, 8, 0]);
        let e = edc(&out[16..2072]);
        out[2072..2076].copy_from_slice(&e.to_le_bytes());
        // The header does not take part in mode 2 parity.
        let hdr: [u8; 4] = out[12..16].try_into().unwrap();
        out[12..16].fill(0);
        ecc_fill(out);
        out[12..16].copy_from_slice(&hdr);
    } else {
        let e = edc(&out[..2064]);
        out[2064..2068].copy_from_slice(&e.to_le_bytes());
        out[2068..2076].fill(0);
        ecc_fill(out);
    }
}

// ---------------------------------------------------------------- layout

#[derive(Clone, Copy, Debug)]
enum Src {
    /// Sectors stored `size` bytes each: 2048 = user data only, 2336 =
    /// mode 2 without sync / header, 2352 (or more, with subchannel) =
    /// raw.
    Data {
        file: usize,
        offset: u64,
        size: u32,
        mode: u8,
        end: u64,
    },
    /// Raw 16-bit stereo PCM; `swap` = big-endian samples.
    Pcm {
        file: usize,
        offset: u64,
        swap: bool,
        end: u64,
    },
    /// Compressed audio decoded on demand; `frame` = first stereo frame.
    Coded { stream: usize, frame: u64 },
}

#[derive(Clone, Copy, Debug)]
struct Extent {
    fad: u32,
    len: u32,
    src: Src,
}

struct Live {
    /// Interleaved stereo samples decoded so far, and whether decoding
    /// finished (the length is then exactly `frames * 2`).
    state: Mutex<(Vec<i16>, bool)>,
    cv: Condvar,
    stop: AtomicBool,
}

/// One compressed audio file.
struct Stream {
    path: PathBuf,
    /// Length in 44.1 kHz frames promised to the table of contents.
    frames: u64,
    live: Option<Arc<Live>>,
}

/// A layout under construction: tracks and extents in sector positions
/// that become FADs once track 1's start is known.
#[derive(Default)]
struct Layout {
    tracks: Vec<Track>,
    extents: Vec<Extent>,
    files: Vec<File>,
    streams: Vec<Stream>,
    end: u32,
}

impl Layout {
    fn add_file(&mut self, path: &Path) -> Result<usize, String> {
        let f = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        self.files.push(f);
        Ok(self.files.len() - 1)
    }
}

pub struct Disc {
    tracks: Vec<Track>,
    lead_out: u32,
    extents: Vec<Extent>,
    files: Vec<File>,
    streams: Vec<Stream>,
    /// Live streams, least recently used first.
    lru: Vec<usize>,
    name: String,
    path: PathBuf,
}

impl SectorSource for Disc {
    fn tracks(&self) -> &[Track] {
        &self.tracks
    }

    fn lead_out(&self) -> u32 {
        self.lead_out
    }

    fn read_raw(&mut self, fad: u32, out: &mut [u8; 2352]) -> bool {
        if fad >= self.lead_out {
            return false;
        }
        let i = self.extents.partition_point(|e| e.fad <= fad);
        if i > 0 {
            let e = self.extents[i - 1];
            if fad < e.fad + e.len {
                return self.read_extent(e, fad - e.fad, fad, out).is_ok();
            }
        }
        // A gap: silence, or an empty sector of the owning data track.
        out.fill(0);
        match self.track_at(fad) {
            Some(t) if !t.audio && t.mode == 2 => {
                out[..12].copy_from_slice(&SYNC);
                out[12..16].copy_from_slice(&sector_header(fad, 2));
            }
            Some(t) if !t.audio => finish_data_sector(out, fad, 1),
            _ => {}
        }
        true
    }
}

/// Reads `buf.len()` bytes at `pos` (nothing at or past `end`),
/// zero-filling what the file does not hold.
fn read_at(f: &mut File, pos: u64, end: u64, buf: &mut [u8]) -> io::Result<()> {
    let n = end.saturating_sub(pos).min(buf.len() as u64) as usize;
    let mut got = 0;
    if n > 0 {
        f.seek(SeekFrom::Start(pos))?;
        while got < n {
            match f.read(&mut buf[got..n])? {
                0 => break,
                k => got += k,
            }
        }
    }
    buf[got..].fill(0);
    Ok(())
}

impl Disc {
    /// Opens an image, a folder holding one, or an archive (extracted to
    /// [`default_cache_dir`]).
    pub fn open(path: &Path) -> Result<Disc, String> {
        Self::open_with_cache(path, &default_cache_dir())
    }

    pub fn open_with_cache(path: &Path, cache: &Path) -> Result<Disc, String> {
        check_file(path)?;
        if path.is_dir() {
            let img = find_image(path, 3).ok_or("no disc image in this folder")?;
            return Self::open_with_cache(&img, cache);
        }
        let (layout, sheet) = match ext_of(path).as_str() {
            "7z" | "zip" => {
                let dir = extract_archive(path, cache)?;
                let img = find_image(&dir, 4).ok_or("the archive holds no disc image")?;
                let mut d = Self::open_with_cache(&img, cache)?;
                d.name = stem_of(path);
                d.path = path.to_path_buf();
                return Ok(d);
            }
            "cue" => (open_cue(path)?, path.to_path_buf()),
            "ccd" => (open_ccd(path)?, path.to_path_buf()),
            "mds" => (open_mds(path)?, path.to_path_buf()),
            "mdf" => {
                let mds = sibling(path, &["mds"]).ok_or("an .mdf needs its .mds next to it")?;
                (open_mds(&mds)?, mds)
            }
            _ => match sibling(path, &["cue", "ccd"]) {
                // An image named like a sheet next to it: the sheet has
                // the audio tracks.
                Some(s) => return Self::open_with_cache(&s, cache),
                None => (open_plain(path)?, path.to_path_buf()),
            },
        };
        Self::assemble(layout, &sheet)
    }

    fn assemble(mut l: Layout, path: &Path) -> Result<Disc, String> {
        if l.tracks.is_empty() {
            return Err("the image has no tracks".into());
        }
        // Track 1 starts at FAD 150 whatever precedes it.
        let shift = FAD_OFFSET as i64 - l.tracks[0].start as i64;
        let mv = |v: u32| (v as i64 + shift).max(0) as u32;
        for t in &mut l.tracks {
            t.start = mv(t.start);
        }
        let mut extents = Vec::new();
        for e in l.extents.into_iter().filter(|e| e.len > 0) {
            let from = e.fad as i64 + shift;
            let cut = (-from).max(0) as u32;
            if cut >= e.len {
                continue;
            }
            let c = cut as u64;
            let src = match e.src {
                Src::Data {
                    file,
                    offset,
                    size,
                    mode,
                    end,
                } => Src::Data {
                    file,
                    offset: offset + c * size as u64,
                    size,
                    mode,
                    end,
                },
                Src::Pcm {
                    file,
                    offset,
                    swap,
                    end,
                } => Src::Pcm {
                    file,
                    offset: offset + c * RAW as u64,
                    swap,
                    end,
                },
                Src::Coded { stream, frame } => Src::Coded {
                    stream,
                    frame: frame + c * SECTOR_FRAMES,
                },
            };
            extents.push(Extent {
                fad: (from + cut as i64) as u32,
                len: e.len - cut,
                src,
            });
        }
        extents.sort_by_key(|e| e.fad);
        let lead_out = mv(l.end).max(extents.last().map_or(0, |e| e.fad + e.len));
        let n = l.tracks.len();
        for i in 0..n {
            let next = if i + 1 < n {
                l.tracks[i + 1].start
            } else {
                lead_out
            };
            l.tracks[i].sectors = next.saturating_sub(l.tracks[i].start);
        }
        Ok(Disc {
            tracks: l.tracks,
            lead_out,
            extents,
            files: l.files,
            streams: l.streams,
            lru: Vec::new(),
            name: stem_of(path),
            path: path.to_path_buf(),
        })
    }

    /// Display name (the image's file stem, or the archive's).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The sheet / image / archive that was opened.
    pub fn path(&self) -> &Path {
        &self.path
    }

    fn read_extent(&mut self, e: Extent, i: u32, fad: u32, out: &mut [u8; RAW]) -> io::Result<()> {
        match e.src {
            Src::Data {
                file,
                offset,
                size,
                mode,
                end,
            } => {
                let pos = offset + i as u64 * size as u64;
                let f = &mut self.files[file];
                match size {
                    2048 => {
                        out.fill(0);
                        let at = if mode == 2 { 24 } else { 16 };
                        read_at(f, pos, end, &mut out[at..at + 2048])?;
                        finish_data_sector(out, fad, mode);
                    }
                    2336 => {
                        read_at(f, pos, end, &mut out[16..])?;
                        out[..12].copy_from_slice(&SYNC);
                        out[12..16].copy_from_slice(&sector_header(fad, 2));
                    }
                    _ => read_at(f, pos, end, out)?,
                }
            }
            Src::Pcm {
                file,
                offset,
                swap,
                end,
            } => {
                read_at(
                    &mut self.files[file],
                    offset + i as u64 * RAW as u64,
                    end,
                    out,
                )?;
                if swap {
                    out.chunks_exact_mut(2).for_each(|p| p.swap(0, 1));
                }
            }
            Src::Coded { stream, frame } => {
                self.read_coded(stream, frame + i as u64 * SECTOR_FRAMES, out)
            }
        }
        Ok(())
    }

    /// Starts decoding a stream (if it is not live) and marks it the most
    /// recently used; drops the oldest beyond [`MAX_LIVE`].
    fn touch(&mut self, s: usize) -> Arc<Live> {
        self.lru.retain(|&x| x != s);
        self.lru.push(s);
        while self.lru.len() > MAX_LIVE {
            let old = self.lru.remove(0);
            if let Some(l) = self.streams[old].live.take() {
                l.stop.store(true, Ordering::Relaxed);
            }
        }
        let st = &mut self.streams[s];
        if let Some(l) = &st.live {
            return l.clone();
        }
        let live = Arc::new(Live {
            state: Mutex::new((Vec::with_capacity(st.frames as usize * 2), false)),
            cv: Condvar::new(),
            stop: AtomicBool::new(false),
        });
        st.live = Some(live.clone());
        let (path, frames, l2) = (st.path.clone(), st.frames, live.clone());
        let spawned = std::thread::Builder::new()
            .name("aes-sat-audio".into())
            .spawn(move || decode_stream(&path, frames, &l2));
        if spawned.is_err() {
            decode_stream(&st.path, st.frames, &live);
        }
        live
    }

    fn read_coded(&mut self, s: usize, frame: u64, out: &mut [u8; RAW]) {
        out.fill(0);
        let frames = self.streams[s].frames;
        if frame >= frames {
            return;
        }
        let live = self.touch(s);
        if frame + PREFETCH_FRAMES >= frames
            && s + 1 < self.streams.len()
            && self.streams[s + 1].live.is_none()
        {
            self.touch(s + 1);
            self.touch(s);
        }
        let need = ((frame + SECTOR_FRAMES).min(frames) * 2) as usize;
        let mut g = live.state.lock().unwrap_or_else(|e| e.into_inner());
        while g.0.len() < need && !g.1 {
            g = live.cv.wait(g).unwrap_or_else(|e| e.into_inner());
        }
        let from = (frame * 2) as usize;
        let have = g.0.len().min(need);
        for (k, v) in g.0[from.min(have)..have].iter().enumerate() {
            out[k * 2..k * 2 + 2].copy_from_slice(&v.to_le_bytes());
        }
    }

    /// 2048 bytes of user data of a data sector (mode 1, or mode 2 form 1).
    pub fn read_user(&mut self, fad: u32) -> Option<Box<[u8; 2048]>> {
        if self.track_at(fad)?.audio {
            return None;
        }
        let mut raw = [0u8; RAW];
        if !self.read_raw(fad, &mut raw) {
            return None;
        }
        let at = if raw[15] == 2 { 24 } else { 16 };
        Some(Box::new(raw[at..at + 2048].try_into().unwrap()))
    }

    /// The track a FAD belongs to (a pregap counts to the following
    /// track, a postgap to the one before).
    pub fn track_at(&self, fad: u32) -> Option<&Track> {
        if fad >= self.lead_out {
            return None;
        }
        self.tracks
            .iter()
            .rev()
            .find(|t| t.start.saturating_sub(t.pregap) <= fad)
            .or(self.tracks.first())
    }

    /// User data of the first 16 sectors of track 1 (32 KiB): the system
    /// ID, the security code and the area code.
    pub fn system_area(&mut self) -> Option<Vec<u8>> {
        let t = self.tracks.first()?;
        if t.audio {
            return None;
        }
        let start = t.start;
        let mut v = Vec::with_capacity(16 * 2048);
        for i in 0..16 {
            v.extend_from_slice(&self.read_user(start + i)?[..]);
        }
        Some(v)
    }

    pub fn header(&mut self) -> Option<Header> {
        Header::parse(&self.system_area()?)
    }

    /// Records of a directory extent, in on-disc order.
    pub fn read_dir(&mut self, fad: u32, size: u32) -> Vec<DirEntry> {
        let mut v = Vec::new();
        for s in 0..size.div_ceil(2048).min(4096) {
            let Some(b) = self.read_user(fad + s) else {
                break;
            };
            let mut p = 0;
            while p + 34 <= 2048 {
                let len = b[p] as usize;
                if len < 34 || p + len > 2048 {
                    break;
                }
                let r = &b[p..p + len];
                let nl = r[32] as usize;
                let raw = &r[33..(33 + nl).min(len)];
                let name = match raw {
                    [0] => ".".to_string(),
                    [1] => "..".to_string(),
                    _ => {
                        let s = String::from_utf8_lossy(raw).to_string();
                        match s.rfind(';') {
                            Some(k) => s[..k].to_string(),
                            None => s,
                        }
                    }
                };
                v.push(DirEntry {
                    name,
                    fad: u32::from_le_bytes(r[2..6].try_into().unwrap()) + FAD_OFFSET,
                    size: u32::from_le_bytes(r[10..14].try_into().unwrap()),
                    flags: r[25],
                });
                p += len;
            }
        }
        v
    }

    /// The root directory (FAD, size) of the primary volume descriptor.
    fn root(&mut self) -> Option<(u32, u32)> {
        let start = self.tracks.first()?.start;
        for i in 16..32 {
            let vd = self.read_user(start + i)?;
            if &vd[1..6] != b"CD001" || vd[0] == 0xFF {
                return None;
            }
            if vd[0] == 1 {
                let r = &vd[156..190];
                let lba = u32::from_le_bytes(r[2..6].try_into().unwrap());
                let size = u32::from_le_bytes(r[10..14].try_into().unwrap());
                return Some((lba + FAD_OFFSET, size));
            }
        }
        None
    }

    /// Root directory records in on-disc order ("." and ".." included).
    pub fn root_entries(&mut self) -> Vec<DirEntry> {
        match self.root() {
            Some((fad, size)) => self.read_dir(fad, size),
            None => Vec::new(),
        }
    }

    /// Finds "DIR/FILE.BIN" (case-insensitive, version ignored).
    pub fn find_file(&mut self, path: &str) -> Option<DirEntry> {
        let (mut fad, mut size) = self.root()?;
        let parts: Vec<&str> = path.split(['/', '\\']).filter(|p| !p.is_empty()).collect();
        let key = |s: &str| {
            s.split(';')
                .next()
                .unwrap_or("")
                .trim_end_matches('.')
                .to_ascii_uppercase()
        };
        for (k, part) in parts.iter().enumerate() {
            let want = key(part);
            let e = self
                .read_dir(fad, size)
                .into_iter()
                .filter(|e| !e.is_self() && !e.is_parent())
                .find(|e| key(&e.name) == want)?;
            if k + 1 == parts.len() {
                return Some(e);
            }
            if !e.is_dir() {
                return None;
            }
            (fad, size) = (e.fad, e.size);
        }
        None
    }
}

impl Drop for Disc {
    fn drop(&mut self) {
        for s in &mut self.streams {
            if let Some(l) = s.live.take() {
                l.stop.store(true, Ordering::Relaxed);
            }
        }
    }
}

// ---------------------------------------------------------------- files

fn ext_of(p: &Path) -> String {
    p.extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default()
}

fn stem_of(p: &Path) -> String {
    p.file_stem()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default()
}

fn files_in(dir: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = fs::read_dir(dir)
        .map(|r| r.flatten().map(|e| e.path()).collect())
        .unwrap_or_default();
    v.sort();
    v
}

/// A file next to `p` with the same stem and one of `exts`
/// (case-insensitive).
fn sibling(p: &Path, exts: &[&str]) -> Option<PathBuf> {
    let files = files_in(p.parent()?);
    let stem = stem_of(p);
    exts.iter().find_map(|x| {
        files
            .iter()
            .find(|q| q.is_file() && ext_of(q) == *x && stem_of(q).eq_ignore_ascii_case(&stem))
            .cloned()
    })
}

/// Rank of a file as the image to open in a folder (lower wins).
fn image_rank(p: &Path) -> Option<u8> {
    Some(match ext_of(p).as_str() {
        "cue" => 0,
        "ccd" => 1,
        "mds" => 2,
        "iso" => 3,
        "bin" => 4,
        "img" => 5,
        _ => return None,
    })
}

/// The image in a folder: .cue before .ccd, .mds, .iso, .bin, .img; this
/// level before subfolders (up to `depth` levels down).
fn find_image(dir: &Path, depth: u32) -> Option<PathBuf> {
    let entries = files_in(dir);
    let best = entries
        .iter()
        .filter(|p| p.is_file())
        .filter_map(|p| Some((image_rank(p)?, p)))
        .min_by_key(|(r, _)| *r)
        .map(|(_, p)| p.clone());
    if best.is_some() || depth == 0 {
        return best;
    }
    entries
        .iter()
        .filter(|p| p.is_dir())
        .find_map(|d| find_image(d, depth - 1))
}

/// Refuses what [`Disc::open`] cannot read, without reading much.
pub fn check_file(path: &Path) -> Result<(), String> {
    if path.is_dir() {
        return find_image(path, 3)
            .map(|_| ())
            .ok_or_else(|| "no disc image in this folder".to_string());
    }
    const KNOWN: &str = "expected .cue, .ccd, .mds, .iso, .bin, .img, .7z or .zip";
    match ext_of(path).as_str() {
        "rar" => return Err("RAR archives are not supported (repack it as .7z or .zip)".into()),
        "chd" => return Err("CHD images are not supported (convert it to .cue/.bin)".into()),
        "cue" | "ccd" | "mds" | "mdf" | "iso" | "bin" | "img" | "7z" | "zip" => {}
        "" => return Err(format!("the file has no extension; {KNOWN}")),
        e => return Err(format!(".{e} files are not supported; {KNOWN}")),
    }
    if !path.is_file() {
        return Err(format!("{} does not exist", path.display()));
    }
    Ok(())
}

/// Where archives are extracted to.
pub fn default_cache_dir() -> PathBuf {
    std::env::temp_dir().join("aruangen-saturn")
}

/// The file a sheet names: as written, then case-insensitively, then the
/// same stem with another extension, then (for binary data) the only
/// image-sized file in the folder.
fn resolve_file(dir: &Path, name: &str, binary: bool) -> Result<PathBuf, String> {
    let direct = dir.join(name);
    if direct.is_file() {
        return Ok(direct);
    }
    let want = Path::new(name)
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default();
    let files: Vec<PathBuf> = files_in(dir).into_iter().filter(|p| p.is_file()).collect();
    let fname = |p: &PathBuf| {
        p.file_name()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_default()
    };
    if let Some(p) = files.iter().find(|p| fname(p).eq_ignore_ascii_case(&want)) {
        return Ok(p.clone());
    }
    let stem = stem_of(Path::new(&want));
    let skip = [
        "cue", "ccd", "mds", "sub", "txt", "nfo", "jpg", "png", "html", "url",
    ];
    let mut same: Vec<&PathBuf> = files
        .iter()
        .filter(|p| stem_of(p).eq_ignore_ascii_case(&stem) && !skip.contains(&ext_of(p).as_str()))
        .collect();
    same.sort_by_key(|p| {
        ["bin", "iso", "img"]
            .iter()
            .position(|x| *x == ext_of(p))
            .unwrap_or(9)
    });
    if let Some(p) = same.first() {
        return Ok((*p).clone());
    }
    if binary {
        let sized: Vec<&PathBuf> = files
            .iter()
            .filter(|p| ["bin", "iso", "img"].contains(&ext_of(p).as_str()))
            .filter(|p| {
                let n = p.metadata().map(|m| m.len()).unwrap_or(0);
                n > 0 && (n % 2352 == 0 || n % 2048 == 0)
            })
            .collect();
        if sized.len() == 1 {
            return Ok(sized[0].clone());
        }
    }
    Err(format!(
        "the sheet names \"{name}\", which is not in {}",
        dir.display()
    ))
}

/// Whether a file holds sector sync at `pos`.
fn has_sync(f: &mut File, pos: u64) -> bool {
    let mut b = [0u8; 12];
    f.seek(SeekFrom::Start(pos)).is_ok() && f.read_exact(&mut b).is_ok() && b == SYNC
}

// ---------------------------------------------------------------- CUE

#[derive(Debug, Default, Clone)]
struct CueTrack {
    number: u8,
    /// 0 = audio.
    mode: u8,
    size: u32,
    indexes: Vec<(u8, u32)>,
    pregap: u32,
    postgap: u32,
    control: u8,
}

#[derive(Debug)]
struct CueFile {
    name: String,
    kind: String,
    tracks: Vec<CueTrack>,
}

/// Splits a sheet line into words; "quoted strings" stay whole.
fn words(line: &str) -> Vec<String> {
    let mut v = Vec::new();
    let mut cur = String::new();
    let (mut quoted, mut any) = (false, false);
    for c in line.chars() {
        match c {
            '"' => {
                quoted = !quoted;
                any = true;
            }
            c if c.is_whitespace() && !quoted => {
                if any {
                    v.push(std::mem::take(&mut cur));
                    any = false;
                }
            }
            c => {
                cur.push(c);
                any = true;
            }
        }
    }
    if any {
        v.push(cur);
    }
    v
}

fn parse_msf(s: &str) -> Option<u32> {
    let mut it = s.split(':').map(|x| x.trim().parse::<u32>().ok());
    let (m, sec, f) = (it.next()??, it.next()??, it.next()??);
    Some(msf_to_fad(m, sec, f))
}

fn last(files: &mut [CueFile]) -> Option<&mut CueTrack> {
    files.last_mut()?.tracks.last_mut()
}

fn parse_cue(text: &str) -> Result<Vec<CueFile>, String> {
    let mut files: Vec<CueFile> = Vec::new();
    for (ln, line) in text.lines().enumerate() {
        let w = words(line.trim_start_matches('\u{feff}'));
        let Some(cmd) = w.first() else { continue };
        let bad = || format!("cue line {}: {}", ln + 1, line.trim());
        match cmd.to_ascii_uppercase().as_str() {
            "FILE" => {
                if w.len() < 2 {
                    return Err(bad());
                }
                let (name, kind) = if w.len() >= 3 {
                    (
                        w[1..w.len() - 1].join(" "),
                        w[w.len() - 1].to_ascii_uppercase(),
                    )
                } else {
                    (w[1].clone(), "BINARY".into())
                };
                files.push(CueFile {
                    name,
                    kind,
                    tracks: Vec::new(),
                });
            }
            "TRACK" => {
                let f = files.last_mut().ok_or_else(bad)?;
                let number = w.get(1).and_then(|n| n.parse().ok()).ok_or_else(bad)?;
                let (mode, size) = match w.get(2).map(|s| s.to_ascii_uppercase()).as_deref() {
                    Some("AUDIO") => (0, 2352),
                    Some("MODE1/2048") => (1, 2048),
                    Some("MODE1/2352") => (1, 2352),
                    Some("MODE2/2048") | Some("MODE2/2048/FORM1") => (2, 2048),
                    Some("MODE2/2336") => (2, 2336),
                    Some("MODE2/2352") => (2, 2352),
                    Some(m) => return Err(format!("cue track mode {m} is not supported")),
                    None => return Err(bad()),
                };
                let control = if mode == 0 { 0 } else { 4 };
                f.tracks.push(CueTrack {
                    number,
                    mode,
                    size,
                    control,
                    ..Default::default()
                });
            }
            "INDEX" => {
                let t = last(&mut files).ok_or_else(bad)?;
                let n = w.get(1).and_then(|n| n.parse().ok()).ok_or_else(bad)?;
                let at = w.get(2).and_then(|s| parse_msf(s)).ok_or_else(bad)?;
                t.indexes.push((n, at));
            }
            "PREGAP" => {
                let t = last(&mut files).ok_or_else(bad)?;
                t.pregap = w.get(1).and_then(|s| parse_msf(s)).ok_or_else(bad)?;
            }
            "POSTGAP" => {
                let t = last(&mut files).ok_or_else(bad)?;
                t.postgap = w.get(1).and_then(|s| parse_msf(s)).ok_or_else(bad)?;
            }
            "FLAGS" => {
                let t = last(&mut files).ok_or_else(bad)?;
                for f in &w[1..] {
                    t.control |= match f.to_ascii_uppercase().as_str() {
                        "PRE" => 1,
                        "DCP" => 2,
                        "4CH" => 8,
                        _ => 0,
                    };
                }
            }
            _ => {}
        }
    }
    files.retain(|f| !f.tracks.is_empty());
    if files.is_empty() {
        return Err("the cue sheet lists no tracks".into());
    }
    Ok(files)
}

/// What one sheet FILE holds.
enum Media {
    /// Raw sectors; `swap` = big-endian audio samples.
    Bin {
        file: usize,
        len: u64,
        swap: bool,
    },
    /// 16-bit stereo 44.1 kHz WAV data at `offset`.
    Pcm {
        file: usize,
        offset: u64,
        len: u64,
    },
    Coded {
        stream: usize,
        frames: u64,
    },
}

fn open_cue(path: &Path) -> Result<Layout, String> {
    let raw = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let text = match String::from_utf8(raw) {
        Ok(s) => s,
        Err(e) => e.into_bytes().iter().map(|&b| b as char).collect(),
    };
    let cue = parse_cue(&text)?;
    let dir = path.parent().unwrap_or(Path::new("."));
    let mut l = Layout::default();

    // Resolve the files, then count compressed audio in parallel.
    let mut media = Vec::new();
    let mut coded = Vec::new();
    for cf in &cue {
        let binary = matches!(cf.kind.as_str(), "BINARY" | "MOTOROLA");
        let p = resolve_file(dir, &cf.name, binary)?;
        let m = if binary && !matches!(ext_of(&p).as_str(), "mp3" | "flac" | "wav") {
            let file = l.add_file(&p)?;
            let len = l.files[file].metadata().map(|m| m.len()).unwrap_or(0);
            Media::Bin {
                file,
                len,
                swap: cf.kind == "MOTOROLA",
            }
        } else if let Some((offset, len)) = wav_pcm(&p) {
            let file = l.add_file(&p)?;
            Media::Pcm { file, offset, len }
        } else {
            coded.push(media.len());
            l.streams.push(Stream {
                path: p,
                frames: 0,
                live: None,
            });
            Media::Coded {
                stream: l.streams.len() - 1,
                frames: 0,
            }
        };
        media.push(m);
    }
    let paths: Vec<PathBuf> = coded
        .iter()
        .map(|&mi| match media[mi] {
            Media::Coded { stream, .. } => l.streams[stream].path.clone(),
            _ => unreachable!(),
        })
        .collect();
    for (&mi, n) in coded.iter().zip(count_all(&paths)) {
        if let Media::Coded { stream, frames } = &mut media[mi] {
            let n = n.map_err(|e| format!("{}: {e}", l.streams[*stream].path.display()))?;
            *frames = n;
            l.streams[*stream].frames = n;
        }
    }

    let mut pos: u32 = 0;
    for (cf, m) in cue.iter().zip(&media) {
        let base = pos;
        let mut extra = 0u32;
        let mut byte = 0u64;
        let mut prev: Option<(u32, u32)> = None; // (first sector, size)
        let mut last_end = 0u32;
        for (k, t) in cf.tracks.iter().enumerate() {
            let mut size = t.size;
            let first = t.indexes.iter().map(|i| i.1).min().unwrap_or(0);
            let idx1 = t.indexes.iter().find(|i| i.0 == 1).map_or(first, |i| i.1);
            if let (Media::Bin { file, len, .. }, 0) = (m, k)
                && t.mode != 0
                && first == 0
            {
                // A data file stored with another sector size than the
                // sheet says ("MODE1/2048" over raw sectors, or back).
                let sync = has_sync(&mut l.files[*file], 0);
                size = match size {
                    2048 if sync && len % 2352 == 0 => 2352,
                    2352 if !sync && len % 2048 == 0 => 2048,
                    s => s,
                };
            }
            byte = match prev {
                Some((pf, ps)) => byte + first.saturating_sub(pf) as u64 * ps as u64,
                None => first as u64 * size as u64,
            };
            extra += t.pregap;
            let units_end = match cf.tracks.get(k + 1) {
                Some(n) => n
                    .indexes
                    .iter()
                    .map(|i| i.1)
                    .min()
                    .unwrap_or(first)
                    .max(first),
                None => match m {
                    Media::Bin { len, .. } => {
                        first + len.saturating_sub(byte).div_ceil(size as u64) as u32
                    }
                    Media::Pcm { len, .. } => len.div_ceil(RAW as u64) as u32,
                    Media::Coded { frames, .. } => frames.div_ceil(SECTOR_FRAMES) as u32,
                },
            };
            let src = match *m {
                Media::Bin { file, len, swap } if t.mode == 0 => Src::Pcm {
                    file,
                    offset: byte,
                    swap,
                    end: len,
                },
                Media::Bin { file, len, .. } => Src::Data {
                    file,
                    offset: byte,
                    size,
                    mode: t.mode,
                    end: len,
                },
                Media::Pcm { file, offset, len } => Src::Pcm {
                    file,
                    offset: offset + first as u64 * RAW as u64,
                    swap: false,
                    end: offset + len,
                },
                Media::Coded { stream, .. } => Src::Coded {
                    stream,
                    frame: first as u64 * SECTOR_FRAMES,
                },
            };
            if t.mode != 0 && !matches!(src, Src::Data { .. }) {
                return Err(format!("track {} is data in an audio file", t.number));
            }
            l.extents.push(Extent {
                fad: base + extra + first,
                len: units_end - first,
                src,
            });
            l.tracks.push(Track {
                number: t.number,
                start: base + extra + idx1,
                sectors: 0,
                audio: t.mode == 0,
                ctrl_adr: t.control << 4 | 1,
                mode: t.mode,
                pregap: t.pregap + idx1 - first,
            });
            extra += t.postgap;
            prev = Some((first, size));
            last_end = units_end;
        }
        pos = base + extra + last_end;
    }
    l.end = pos;
    Ok(l)
}

// ---------------------------------------------------------------- CloneCD

type Section = (String, Vec<(String, String)>);

fn ini_sections(text: &str) -> Vec<Section> {
    let mut v: Vec<Section> = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.starts_with('[') && line.ends_with(']') {
            v.push((
                line[1..line.len() - 1].trim().to_ascii_lowercase(),
                Vec::new(),
            ));
        } else if let (Some((k, val)), Some(s)) = (line.split_once('='), v.last_mut()) {
            s.1.push((k.trim().to_ascii_lowercase(), val.trim().to_string()));
        }
    }
    v
}

fn ini_num(s: &str) -> Option<i64> {
    let s = s.trim();
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(h) => i64::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

/// A CloneCD control file: the TOC from its `[Entry n]` sections (point,
/// control, PLBA or PMin/PSec/PFrame), modes and indexes from
/// `[TRACK n]`; the `.img` holds every sector from LBA 0 raw.
fn open_ccd(path: &Path) -> Result<Layout, String> {
    let text = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let secs = ini_sections(&String::from_utf8_lossy(&text));
    let get = |kv: &[(String, String)], k: &str| {
        kv.iter()
            .find(|(a, _)| a == k)
            .and_then(|(_, v)| ini_num(v))
    };
    // (point, control, plba)
    let mut toc: Vec<(i64, i64, i64)> = Vec::new();
    for (name, kv) in &secs {
        if !name.starts_with("entry") || get(kv, "session").unwrap_or(1) != 1 {
            continue;
        }
        let point = get(kv, "point").unwrap_or(-1);
        let msf = || {
            Some(
                msf_to_fad(
                    get(kv, "pmin")? as u32,
                    get(kv, "psec")? as u32,
                    get(kv, "pframe")? as u32,
                ) as i64
                    - 150,
            )
        };
        if let Some(plba) = get(kv, "plba").or_else(msf) {
            toc.push((point, get(kv, "control").unwrap_or(0), plba));
        }
    }
    let track_sec = |n: i64| {
        secs.iter()
            .find(|(s, _)| *s == format!("track {n}"))
            .map(|(_, kv)| kv.as_slice())
    };
    let img = resolve_file(
        path.parent().unwrap_or(Path::new(".")),
        &format!("{}.img", stem_of(path)),
        true,
    )?;
    let mut l = Layout::default();
    let file = l.add_file(&img)?;
    let len = l.files[file].metadata().map(|m| m.len()).unwrap_or(0);
    let mut tracks: Vec<(i64, i64, i64)> = toc
        .iter()
        .copied()
        .filter(|e| (1..=99).contains(&e.0))
        .collect();
    tracks.sort_by_key(|e| e.0);
    if tracks.is_empty() {
        return Err("the .ccd lists no tracks".into());
    }
    for (point, control, plba) in tracks {
        let kv = track_sec(point);
        let audio = control & 4 == 0;
        let mode = kv.and_then(|kv| get(kv, "mode")).unwrap_or(1);
        let idx1 = kv.and_then(|kv| get(kv, "index 1")).unwrap_or(plba);
        let idx0 = kv.and_then(|kv| get(kv, "index 0")).unwrap_or(idx1);
        l.tracks.push(Track {
            number: point as u8,
            start: (idx1 + 150).max(0) as u32,
            sectors: 0,
            audio,
            ctrl_adr: (control as u8 & 0x0F) << 4 | 1,
            mode: if audio { 0 } else { mode.clamp(1, 2) as u8 },
            pregap: (idx1 - idx0).max(0) as u32,
        });
    }
    let stored = (len / RAW as u64) as u32;
    let src = Src::Data {
        file,
        offset: 0,
        size: RAW as u32,
        mode: 1,
        end: len,
    };
    l.extents.push(Extent {
        fad: FAD_OFFSET,
        len: stored,
        src,
    });
    let lead = toc
        .iter()
        .find(|e| e.0 == 0xA2)
        .map(|e| (e.2 + 150).max(0) as u32);
    l.end = lead.unwrap_or(FAD_OFFSET + stored);
    Ok(l)
}

// ---------------------------------------------------------------- Alcohol

/// An Alcohol media descriptor: header (session blocks at 0x50), session
/// block (24 bytes: block count at 10, track blocks at 20), 80-byte
/// track blocks (mode, subchannel, ADR/control, track, point, ... extra
/// block offset at 0x0C, sector size at 0x10, PLBA at 0x24, file offset
/// at 0x28, file name block at 0x34), extra blocks (pregap, length).
fn open_mds(path: &Path) -> Result<Layout, String> {
    let d = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if !d.starts_with(b"MEDIA DESCRIPTOR") || d.len() < 0x58 {
        return Err("not an .mds file".into());
    }
    let u16_at = |p: usize| d.get(p..p + 2).map(|b| u16::from_le_bytes([b[0], b[1]]));
    let u32_at = |p: usize| {
        d.get(p..p + 4)
            .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
    };
    let u64_at = |p: usize| {
        d.get(p..p + 8)
            .map(|b| u64::from_le_bytes(b.try_into().unwrap()))
    };
    let bad = || "damaged .mds file".to_string();
    let ses = u32_at(0x50).ok_or_else(bad)? as usize;
    let blocks = *d.get(ses + 10).ok_or_else(bad)? as usize;
    let tblk = u32_at(ses + 20).ok_or_else(bad)? as usize;
    let dir = path.parent().unwrap_or(Path::new("."));
    let mut l = Layout::default();
    let mut opened: Vec<(String, usize)> = Vec::new();
    // (point, control, size, plba, offset, pregap, length, file)
    let mut ts: Vec<(u8, u8, u32, u32, u64, u32, u32, usize)> = Vec::new();
    for i in 0..blocks {
        let b = tblk + i * 80;
        let point = *d.get(b + 4).ok_or_else(bad)?;
        if !(1..=99).contains(&point) {
            continue;
        }
        let ext = u32_at(b + 12).ok_or_else(bad)? as usize;
        let (pregap, length) = match (u32_at(ext), u32_at(ext + 4)) {
            (Some(a), Some(n)) if ext != 0 => (a, n),
            _ => (0, 0),
        };
        let fblk = u32_at(b + 0x34).ok_or_else(bad)? as usize;
        let name_at = u32_at(fblk).ok_or_else(bad)? as usize;
        let name = if d.get(fblk + 4).copied().unwrap_or(0) != 0 {
            let s: Vec<u16> = (0..)
                .map_while(|k| u16_at(name_at + 2 * k).filter(|&c| c != 0))
                .collect();
            String::from_utf16_lossy(&s)
        } else {
            let tail = d.get(name_at..).ok_or_else(bad)?;
            String::from_utf8_lossy(
                &tail[..tail.iter().position(|&c| c == 0).unwrap_or(tail.len())],
            )
            .to_string()
        };
        let name = match name.strip_prefix("*.") {
            Some(x) => format!("{}.{x}", stem_of(path)),
            None => name,
        };
        let file = match opened.iter().find(|(n, _)| *n == name) {
            Some((_, f)) => *f,
            None => {
                let f = l.add_file(&resolve_file(dir, &name, true)?)?;
                opened.push((name, f));
                f
            }
        };
        let size = u16_at(b + 16).ok_or_else(bad)? as u32;
        let plba = u32_at(b + 0x24).ok_or_else(bad)?;
        let offset = u64_at(b + 0x28).ok_or_else(bad)?;
        ts.push((
            point,
            d[b + 2] & 0x0F,
            size,
            plba,
            offset,
            pregap,
            length,
            file,
        ));
    }
    ts.sort_by_key(|t| t.0);
    if ts.is_empty() {
        return Err("the .mds lists no tracks".into());
    }
    let mut end = 0;
    for (k, &(point, ctl, size, plba, offset, pregap, length, file)) in ts.iter().enumerate() {
        let audio = ctl & 4 == 0;
        let flen = l.files[file].metadata().map(|m| m.len()).unwrap_or(0);
        let mut h = [0u8; 16];
        let f = &mut l.files[file];
        let ok = f.seek(SeekFrom::Start(offset)).is_ok() && f.read_exact(&mut h).is_ok();
        let mode = match audio {
            true => 0,
            false if ok && h[..12] == SYNC && h[15] == 2 => 2,
            false => 1,
        };
        // The first track's pregap is the lead-in, never stored.
        let stored_gap = if k == 0 { 0 } else { pregap };
        let fad = plba + FAD_OFFSET - stored_gap.min(plba + FAD_OFFSET);
        let len = stored_gap + length;
        let size = if size >= 2048 { size } else { RAW as u32 };
        l.extents.push(Extent {
            fad,
            len,
            src: Src::Data {
                file,
                offset,
                size,
                mode,
                end: flen,
            },
        });
        l.tracks.push(Track {
            number: point,
            start: plba + FAD_OFFSET,
            sectors: 0,
            audio,
            ctrl_adr: ctl << 4 | 1,
            mode,
            pregap,
        });
        end = end.max(fad + len);
    }
    l.end = end;
    Ok(l)
}

// ---------------------------------------------------------------- plain

fn open_plain(path: &Path) -> Result<Layout, String> {
    let mut l = Layout::default();
    let file = l.add_file(path)?;
    let f = &mut l.files[file];
    let len = f.metadata().map(|m| m.len()).unwrap_or(0);
    let mut h = [0u8; 16];
    let raw = f.read_exact(&mut h).is_ok() && h[..12] == SYNC && len % RAW as u64 == 0;
    let (size, mode) = if raw {
        (RAW as u32, if h[15] == 2 { 2 } else { 1 })
    } else if len % 2048 == 0 {
        (2048, 1)
    } else if len % 2336 == 0 {
        (2336, 2)
    } else {
        return Err("the image size is not a whole number of sectors".into());
    };
    let n = (len / size as u64) as u32;
    l.extents.push(Extent {
        fad: 0,
        len: n,
        src: Src::Data {
            file,
            offset: 0,
            size,
            mode,
            end: len,
        },
    });
    l.tracks.push(Track {
        number: 1,
        start: 0,
        sectors: 0,
        audio: false,
        ctrl_adr: 0x41,
        mode,
        pregap: 0,
    });
    l.end = n;
    Ok(l)
}

// ---------------------------------------------------------------- audio

/// Offset and length of the samples of a WAV file that already is 16-bit
/// stereo 44.1 kHz PCM (read straight from the file, no decoding).
fn wav_pcm(p: &Path) -> Option<(u64, u64)> {
    let mut f = File::open(p).ok()?;
    let flen = f.metadata().ok()?.len();
    let mut h = [0u8; 12];
    f.read_exact(&mut h).ok()?;
    if &h[..4] != b"RIFF" || &h[8..12] != b"WAVE" {
        return None;
    }
    let mut pos = 12u64;
    let mut fmt_ok = false;
    while pos + 8 <= flen {
        let mut c = [0u8; 8];
        f.seek(SeekFrom::Start(pos)).ok()?;
        f.read_exact(&mut c).ok()?;
        let size = u32::from_le_bytes(c[4..8].try_into().unwrap()) as u64;
        match &c[..4] {
            b"fmt " => {
                let mut b = [0u8; 16];
                f.read_exact(&mut b).ok()?;
                let tag = u16::from_le_bytes([b[0], b[1]]);
                let ch = u16::from_le_bytes([b[2], b[3]]);
                let rate = u32::from_le_bytes(b[4..8].try_into().unwrap());
                let bits = u16::from_le_bytes([b[14], b[15]]);
                fmt_ok = tag == 1 && ch == 2 && rate == 44100 && bits == 16;
            }
            b"data" => {
                let start = pos + 8;
                let room = flen - start;
                let len = if size == 0 || size == 0xFFFF_FFFF {
                    room
                } else {
                    size.min(room)
                };
                return fmt_ok.then_some((start, len & !3));
            }
            _ => {}
        }
        pos += 8 + size + (size & 1);
    }
    None
}

type Format = Box<dyn symphonia::core::formats::FormatReader + 'static>;

/// Opens a compressed audio file: (reader, track id, sample rate).
fn open_audio(p: &Path) -> Result<(Format, u32, u32), String> {
    use symphonia::core::formats::probe::Hint;
    use symphonia::core::formats::{FormatOptions, TrackType};
    use symphonia::core::io::MediaSourceStream;
    use symphonia::core::meta::MetadataOptions;
    let f = File::open(p).map_err(|e| e.to_string())?;
    let mss = MediaSourceStream::new(Box::new(f), Default::default());
    let mut hint = Hint::new();
    hint.with_extension(&ext_of(p));
    let fmt = symphonia::default::get_probe()
        .probe(
            &hint,
            mss,
            FormatOptions::default(),
            MetadataOptions::default(),
        )
        .map_err(|e| format!("unreadable audio: {e}"))?;
    let t = fmt
        .default_track(TrackType::Audio)
        .ok_or("no audio track")?;
    let cp = t
        .codec_params
        .as_ref()
        .and_then(|c| c.audio())
        .ok_or("no audio parameters")?;
    let rate = cp.sample_rate.ok_or("unknown sample rate")?;
    let id = t.id;
    Ok((fmt, id, rate))
}

/// Frames a source of `n` frames at `rate` becomes at 44.1 kHz.
fn resampled_len(n: u64, rate: u32) -> u64 {
    if rate == 44100 {
        n
    } else {
        (n * 44100).div_ceil(rate as u64)
    }
}

/// Frames a packet contributes after the encoder delay / padding the
/// container reports are cut.
fn packet_frames(pk: &symphonia::core::packet::Packet) -> u64 {
    pk.dur
        .get()
        .saturating_sub(pk.trim_start.get() + pk.trim_end.get())
}

/// Length of a compressed audio file in 44.1 kHz frames, from its packet
/// durations (demuxing only, no decoding).
fn count_frames(p: &Path) -> Result<u64, String> {
    let (mut fmt, id, rate) = open_audio(p)?;
    let mut n = 0u64;
    loop {
        match fmt.next_packet() {
            Ok(Some(pk)) if pk.track_id == id => n += packet_frames(&pk),
            Ok(Some(_)) => {}
            Ok(None) | Err(symphonia::core::errors::Error::IoError(_)) => break,
            Err(e) => return Err(e.to_string()),
        }
    }
    Ok(resampled_len(n, rate))
}

/// Counts several files on a few threads.
fn count_all(paths: &[PathBuf]) -> Vec<Result<u64, String>> {
    let workers = std::thread::available_parallelism()
        .map_or(4, |n| n.get())
        .min(8);
    let out: Mutex<Vec<Option<Result<u64, String>>>> = Mutex::new(vec![None; paths.len()]);
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..workers.min(paths.len()) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(p) = paths.get(i) else { break };
                    let r = count_frames(p);
                    out.lock().unwrap()[i] = Some(r);
                }
            });
        }
    });
    out.into_inner()
        .unwrap()
        .into_iter()
        .map(|r| r.unwrap_or_else(|| Err("not counted".into())))
        .collect()
}

/// Decodes a whole file into `live` as 44.1 kHz stereo; the result is
/// exactly `frames` long (silence-padded or cut). A packet that fails to
/// decode becomes silence of its length, so later audio never shifts.
fn decode_stream(p: &Path, frames: u64, live: &Live) {
    use symphonia::core::codecs::audio::AudioDecoderOptions;
    let want = (frames * 2) as usize;
    let push = |v: &[i16]| {
        let mut g = live.state.lock().unwrap_or_else(|e| e.into_inner());
        let room = want - g.0.len().min(want);
        g.0.extend_from_slice(&v[..v.len().min(room)]);
        drop(g);
        live.cv.notify_all();
    };
    let run = || -> Result<(), String> {
        let (mut fmt, id, rate) = open_audio(p)?;
        let params = fmt
            .tracks()
            .iter()
            .find(|t| t.id == id)
            .and_then(|t| t.codec_params.as_ref())
            .and_then(|c| c.audio())
            .ok_or("no audio parameters")?
            .clone();
        let mut dec = symphonia::default::get_codecs()
            .make_audio_decoder(&params, &AudioDecoderOptions::default())
            .map_err(|e| e.to_string())?;
        let mut src: Vec<i16> = Vec::new();
        let mut held: Vec<i16> = Vec::new(); // the whole file when resampling
        while !live.stop.load(Ordering::Relaxed) {
            let pk = match fmt.next_packet() {
                Ok(Some(pk)) if pk.track_id == id => pk,
                Ok(Some(_)) => continue,
                _ => break,
            };
            let expect = packet_frames(&pk) as usize;
            let mut stereo: Vec<i16> = match dec.decode(&pk) {
                Ok(buf) => {
                    let n = buf.frames();
                    let c = buf.spec().channels().count().max(1);
                    src.clear();
                    src.resize(n * c, 0);
                    buf.copy_to_slice_interleaved::<i16, _>(&mut src[..]);
                    (0..n)
                        .flat_map(|i| [src[i * c], src[i * c + (c > 1) as usize]])
                        .collect()
                }
                Err(_) => vec![0; expect * 2],
            };
            if rate == 44100 {
                push(&stereo);
            } else {
                held.append(&mut stereo);
            }
        }
        if rate != 44100 && !live.stop.load(Ordering::Relaxed) {
            push(&resample(&held, rate));
        }
        Ok(())
    };
    // Whatever happens (even a decoder panic), finish the stream so no
    // read waits forever.
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(run));
    let mut g = live.state.lock().unwrap_or_else(|e| e.into_inner());
    g.0.resize(want, 0);
    g.1 = true;
    drop(g);
    live.cv.notify_all();
}

/// Linear interpolation of interleaved stereo from `rate` to 44.1 kHz
/// (integer arithmetic).
fn resample(v: &[i16], rate: u32) -> Vec<i16> {
    let n = v.len() / 2;
    if n == 0 {
        return Vec::new();
    }
    let out = resampled_len(n as u64, rate);
    let mut o = Vec::with_capacity(out as usize * 2);
    for j in 0..out {
        let num = j * rate as u64;
        let i = (num / 44100) as usize;
        let frac = (num % 44100) as i64;
        for c in 0..2 {
            let a = v[i.min(n - 1) * 2 + c] as i64;
            let b = v[(i + 1).min(n - 1) * 2 + c] as i64;
            o.push((a + ((b - a) * frac).div_euclid(44100)) as i16);
        }
    }
    o
}

// ---------------------------------------------------------------- archives

/// Extracts an archive once into `cache/<name>-<size>-<mtime>`; a marker
/// file written last tells a complete extraction from a broken one.
fn extract_archive(path: &Path, cache: &Path) -> Result<PathBuf, String> {
    let meta = fs::metadata(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mtime = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_secs());
    let clean: String = stem_of(path)
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || " -_.()".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect();
    let dir = cache.join(format!("{}-{:x}-{:x}", clean.trim(), meta.len(), mtime));
    let marker = dir.join(".complete");
    if marker.is_file() {
        return Ok(dir);
    }
    if dir.exists() {
        fs::remove_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let r = match ext_of(path).as_str() {
        "7z" => sevenz_rust2::decompress_file(path, &dir).map_err(|e| format!("7z: {e}")),
        _ => unzip(path, &dir),
    };
    if let Err(e) = r {
        let _ = fs::remove_dir_all(&dir);
        return Err(e);
    }
    fs::write(&marker, b"ok").map_err(|e| e.to_string())?;
    Ok(dir)
}

/// The path inside `root` for an archive entry name; None for names that
/// try to leave it.
fn entry_path(root: &Path, name: &str) -> Option<PathBuf> {
    let mut p = root.to_path_buf();
    for part in name.split(['/', '\\']) {
        match part {
            "" | "." => {}
            ".." => return None,
            s if s.contains(':') => return None,
            s => p.push(s),
        }
    }
    (p != root).then_some(p)
}

/// Extracts a zip archive (stored and deflated entries, zip64 sizes).
fn unzip(path: &Path, dest: &Path) -> Result<(), String> {
    let err = |e: io::Error| format!("zip: {e}");
    let mut f = File::open(path).map_err(err)?;
    let flen = f.metadata().map_err(err)?.len();
    let tail_len = flen.min(22 + 0xFFFF + 20);
    let mut tail = vec![0u8; tail_len as usize];
    f.seek(SeekFrom::Start(flen - tail_len)).map_err(err)?;
    f.read_exact(&mut tail).map_err(err)?;
    let le16 = |b: &[u8], p: usize| u16::from_le_bytes([b[p], b[p + 1]]) as u64;
    let le32 = |b: &[u8], p: usize| u32::from_le_bytes(b[p..p + 4].try_into().unwrap()) as u64;
    let le64 = |b: &[u8], p: usize| u64::from_le_bytes(b[p..p + 8].try_into().unwrap());
    let eocd = (0..tail.len().saturating_sub(21))
        .rev()
        .find(|&p| tail[p..p + 4] == [0x50, 0x4B, 5, 6])
        .ok_or("zip: no central directory")?;
    let (mut count, mut cd_size, mut cd_off) = (
        le16(&tail, eocd + 10),
        le32(&tail, eocd + 12),
        le32(&tail, eocd + 16),
    );
    if (count == 0xFFFF || cd_off == 0xFFFF_FFFF)
        && eocd >= 20
        && tail[eocd - 20..eocd - 16] == [0x50, 0x4B, 6, 7]
    {
        let rec = le64(&tail, eocd - 20 + 8);
        let mut z = [0u8; 56];
        f.seek(SeekFrom::Start(rec)).map_err(err)?;
        f.read_exact(&mut z).map_err(err)?;
        if z[..4] == [0x50, 0x4B, 6, 6] {
            (count, cd_size, cd_off) = (le64(&z, 32), le64(&z, 40), le64(&z, 48));
        }
    }
    if cd_size > 64 << 20 {
        return Err("zip: central directory too large".into());
    }
    let mut cd = vec![0u8; cd_size as usize];
    f.seek(SeekFrom::Start(cd_off)).map_err(err)?;
    f.read_exact(&mut cd).map_err(err)?;
    let mut p = 0usize;
    for _ in 0..count {
        if p + 46 > cd.len() || cd[p..p + 4] != [0x50, 0x4B, 1, 2] {
            return Err("zip: damaged central directory".into());
        }
        let (flags, method) = (le16(&cd, p + 8), le16(&cd, p + 10));
        let (mut csize, mut size, mut local) =
            (le32(&cd, p + 20), le32(&cd, p + 24), le32(&cd, p + 42));
        let (nl, xl, cl) = (
            le16(&cd, p + 28) as usize,
            le16(&cd, p + 30) as usize,
            le16(&cd, p + 32) as usize,
        );
        let name =
            String::from_utf8_lossy(cd.get(p + 46..p + 46 + nl).ok_or("zip: damaged entry")?)
                .to_string();
        let mut x = p + 46 + nl;
        let xend = (x + xl).min(cd.len());
        while x + 4 <= xend {
            let (id, len) = (le16(&cd, x), le16(&cd, x + 2) as usize);
            if id == 1 {
                // Zip64: the 64-bit values of the fields that overflowed.
                let mut q = x + 4;
                for v in [&mut size, &mut csize, &mut local] {
                    if *v == 0xFFFF_FFFF && q + 8 <= (x + 4 + len).min(xend) {
                        *v = le64(&cd, q);
                        q += 8;
                    }
                }
            }
            x += 4 + len;
        }
        p = p + 46 + nl + xl + cl;
        let Some(out) = entry_path(dest, &name) else {
            continue;
        };
        if name.ends_with('/') || name.ends_with('\\') {
            fs::create_dir_all(&out).map_err(err)?;
            continue;
        }
        if flags & 1 != 0 {
            return Err("zip: encrypted entries are not supported".into());
        }
        let mut lh = [0u8; 30];
        f.seek(SeekFrom::Start(local)).map_err(err)?;
        f.read_exact(&mut lh).map_err(err)?;
        f.seek(SeekFrom::Start(local + 30 + le16(&lh, 26) + le16(&lh, 28)))
            .map_err(err)?;
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent).map_err(err)?;
        }
        let mut w = BufWriter::new(File::create(&out).map_err(err)?);
        let mut src = BufReader::with_capacity(1 << 16, (&mut f).take(csize));
        let n = match method {
            0 => io::copy(&mut src, &mut w).map_err(err)?,
            8 => inflate(src, &mut w).map_err(err)?,
            m => return Err(format!("zip: compression method {m} is not supported")),
        };
        w.flush().map_err(err)?;
        if n != size {
            return Err(format!("zip: {name} is damaged"));
        }
    }
    Ok(())
}

/// LSB-first bit reader.
struct Bits<R: Read> {
    r: R,
    acc: u64,
    n: u32,
}

impl<R: Read> Bits<R> {
    fn get(&mut self, k: u32) -> io::Result<u32> {
        while self.n < k {
            let mut b = [0u8; 1];
            if self.r.read(&mut b)? == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "deflate data ends early",
                ));
            }
            self.acc |= (b[0] as u64) << self.n;
            self.n += 8;
        }
        let v = (self.acc & ((1u64 << k) - 1)) as u32;
        self.acc >>= k;
        self.n -= k;
        Ok(v)
    }
}

/// A canonical Huffman code: how many codes each length has, and the
/// symbols in code order.
struct Huff {
    count: [u16; 16],
    syms: Vec<u16>,
}

impl Huff {
    fn new(lens: &[u8]) -> Huff {
        let mut count = [0u16; 16];
        for &l in lens {
            count[l as usize] += 1;
        }
        count[0] = 0;
        let mut offs = [0u16; 16];
        for i in 1..16 {
            offs[i] = offs[i - 1] + count[i - 1];
        }
        let mut syms = vec![0u16; lens.len()];
        for (s, &l) in lens.iter().enumerate() {
            if l != 0 {
                syms[offs[l as usize] as usize] = s as u16;
                offs[l as usize] += 1;
            }
        }
        Huff { count, syms }
    }

    /// One symbol: the codes of a length are consecutive numbers that
    /// follow the codes of all shorter lengths (each length doubling).
    fn read<R: Read>(&self, b: &mut Bits<R>) -> io::Result<u16> {
        let (mut code, mut first, mut idx) = (0i32, 0i32, 0i32);
        for len in 1..16 {
            code |= b.get(1)? as i32;
            let n = self.count[len] as i32;
            if code < first + n {
                return Ok(self.syms[(idx + code - first) as usize]);
            }
            idx += n;
            first = (first + n) << 1;
            code <<= 1;
        }
        Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "bad deflate code",
        ))
    }
}

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

/// Raw deflate (RFC 1951) from `r` to `w`; returns the bytes written.
fn inflate<R: Read, W: Write>(r: R, w: &mut W) -> io::Result<u64> {
    const WINDOW: usize = 32768;
    const FLUSH: usize = 4 << 20;
    let bad = |m: &str| io::Error::new(io::ErrorKind::InvalidData, m.to_string());
    let mut b = Bits { r, acc: 0, n: 0 };
    let mut out: Vec<u8> = Vec::with_capacity(FLUSH + 65536);
    let mut total = 0u64;
    let mut flush = |out: &mut Vec<u8>, w: &mut W| -> io::Result<()> {
        let n = out.len() - WINDOW;
        w.write_all(&out[..n])?;
        total += n as u64;
        out.drain(..n);
        Ok(())
    };
    loop {
        let last = b.get(1)? == 1;
        match b.get(2)? {
            0 => {
                let skip = b.n % 8;
                b.get(skip)?;
                let len = b.get(16)?;
                if len != !b.get(16)? & 0xFFFF {
                    return Err(bad("bad stored block"));
                }
                for _ in 0..len {
                    out.push(b.get(8)? as u8);
                }
            }
            t @ (1 | 2) => {
                let (lit, dist) = if t == 1 {
                    let mut l = [8u8; 288];
                    l[144..256].fill(9);
                    l[256..280].fill(7);
                    (Huff::new(&l), Huff::new(&[5u8; 30]))
                } else {
                    let hlit = b.get(5)? as usize + 257;
                    let hdist = b.get(5)? as usize + 1;
                    let hclen = b.get(4)? as usize + 4;
                    const ORDER: [usize; 19] = [
                        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
                    ];
                    let mut cl = [0u8; 19];
                    for &o in &ORDER[..hclen] {
                        cl[o] = b.get(3)? as u8;
                    }
                    let ch = Huff::new(&cl);
                    let mut lens: Vec<u8> = Vec::with_capacity(hlit + hdist);
                    while lens.len() < hlit + hdist {
                        let (v, n) = match ch.read(&mut b)? {
                            s @ 0..=15 => (s as u8, 1),
                            16 => (
                                *lens.last().ok_or_else(|| bad("bad length repeat"))?,
                                3 + b.get(2)?,
                            ),
                            17 => (0, 3 + b.get(3)?),
                            _ => (0, 11 + b.get(7)?),
                        };
                        lens.extend(std::iter::repeat_n(v, n as usize));
                    }
                    if lens.len() > hlit + hdist {
                        return Err(bad("bad code lengths"));
                    }
                    (Huff::new(&lens[..hlit]), Huff::new(&lens[hlit..]))
                };
                loop {
                    let s = lit.read(&mut b)? as usize;
                    if s < 256 {
                        out.push(s as u8);
                        if out.len() >= FLUSH {
                            flush(&mut out, w)?;
                        }
                        continue;
                    }
                    if s == 256 {
                        break;
                    }
                    let k = s - 257;
                    if k >= 29 {
                        return Err(bad("bad length"));
                    }
                    let len = LEN_BASE[k] as usize + b.get(LEN_EXTRA[k] as u32)? as usize;
                    let d = dist.read(&mut b)? as usize;
                    if d >= 30 {
                        return Err(bad("bad distance"));
                    }
                    let back = DIST_BASE[d] as usize + b.get(DIST_EXTRA[d] as u32)? as usize;
                    if back > out.len() {
                        return Err(bad("distance before the start"));
                    }
                    let from = out.len() - back;
                    for i in 0..len {
                        out.push(out[from + i]);
                    }
                    if out.len() >= FLUSH {
                        flush(&mut out, w)?;
                    }
                }
            }
            _ => return Err(bad("bad block type")),
        }
        if out.len() >= FLUSH {
            flush(&mut out, w)?;
        }
        if last {
            break;
        }
    }
    w.write_all(&out)?;
    Ok(total + out.len() as u64)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A scratch folder removed when dropped.
    struct Tmp(PathBuf);

    impl Tmp {
        fn new(name: &str) -> Tmp {
            let p = std::env::temp_dir()
                .join(format!("aruangen-disc-test-{name}-{}", std::process::id()));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap();
            Tmp(p)
        }
        fn put(&self, name: &str, data: &[u8]) -> PathBuf {
            let p = self.0.join(name);
            fs::create_dir_all(p.parent().unwrap()).unwrap();
            fs::write(&p, data).unwrap();
            p
        }
    }

    impl Drop for Tmp {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn dir_rec(name: &[u8], lba: u32, size: u32, flags: u8) -> Vec<u8> {
        let len = 33 + name.len() + (name.len() + 1) % 2;
        let mut r = vec![0u8; len];
        r[0] = len as u8;
        r[2..6].copy_from_slice(&lba.to_le_bytes());
        r[6..10].copy_from_slice(&lba.to_be_bytes());
        r[10..14].copy_from_slice(&size.to_le_bytes());
        r[14..18].copy_from_slice(&size.to_be_bytes());
        r[25] = flags;
        r[32] = name.len() as u8;
        r[33..33 + name.len()].copy_from_slice(name);
        r
    }

    fn system_id() -> Vec<u8> {
        let mut b = vec![b' '; 256];
        let mut put = |a: usize, s: &str| b[a..a + s.len()].copy_from_slice(s.as_bytes());
        put(0, "SEGA SEGASATURN ");
        put(0x10, "SEGA ENTERPRISES");
        put(0x20, "MK-81000");
        put(0x2A, "V1.000");
        put(0x30, "19951117");
        put(0x38, "CD-1/1");
        put(0x40, "JTUE");
        put(0x50, "JA");
        put(0x60, "TEST GAME");
        for (a, v) in [
            (0xE0, 0x1800u32),
            (0xE4, 0),
            (0xE8, 0x0600_2000),
            (0xEC, 0x0600_1000),
            (0xF0, 0x0600_4000),
            (0xF4, 0),
        ] {
            b[a..a + 4].copy_from_slice(&v.to_be_bytes());
        }
        b
    }

    /// A 2048-byte-sector image: system ID, a PVD, a root holding DATA/
    /// and FILE.BIN, DATA/ holding SUB.TXT; sector i of 30.. holds i.
    fn make_iso(sectors: u32) -> Vec<u8> {
        let mut v = vec![0u8; sectors as usize * 2048];
        v[..256].copy_from_slice(&system_id());
        let s = |n: usize| n * 2048;
        v[s(16)] = 1;
        v[s(16) + 1..s(16) + 6].copy_from_slice(b"CD001");
        v[s(16) + 156..s(16) + 190].copy_from_slice(&dir_rec(&[0], 20, 2048, 2));
        v[s(17)] = 0xFF;
        v[s(17) + 1..s(17) + 6].copy_from_slice(b"CD001");
        let mut root = Vec::new();
        root.extend(dir_rec(&[0], 20, 2048, 2));
        root.extend(dir_rec(&[1], 20, 2048, 2));
        root.extend(dir_rec(b"DATA", 21, 2048, 2));
        root.extend(dir_rec(b"FILE.BIN;1", 30, 5000, 0));
        v[s(20)..s(20) + root.len()].copy_from_slice(&root);
        let mut sub = Vec::new();
        sub.extend(dir_rec(&[0], 21, 2048, 2));
        sub.extend(dir_rec(&[1], 20, 2048, 2));
        sub.extend(dir_rec(b"SUB.TXT;1", 31, 10, 0));
        v[s(21)..s(21) + sub.len()].copy_from_slice(&sub);
        for i in 30..sectors as usize {
            v[s(i)..s(i + 1)].fill(i as u8);
        }
        v
    }

    /// The same image with raw 2352-byte sectors.
    fn make_raw(sectors: u32) -> Vec<u8> {
        let iso = make_iso(sectors);
        let mut v = Vec::new();
        for (i, user) in iso.chunks(2048).enumerate() {
            let mut s = [0u8; RAW];
            s[16..2064].copy_from_slice(user);
            finish_data_sector(&mut s, i as u32 + FAD_OFFSET, 1);
            v.extend_from_slice(&s);
        }
        v
    }

    fn wav(rate: u32, ch: u16, samples: &[i16]) -> Vec<u8> {
        let data: Vec<u8> = samples.iter().flat_map(|s| s.to_le_bytes()).collect();
        let mut v = Vec::new();
        v.extend(b"RIFF");
        v.extend((36 + data.len() as u32).to_le_bytes());
        v.extend(b"WAVEfmt ");
        v.extend(16u32.to_le_bytes());
        v.extend(1u16.to_le_bytes());
        v.extend(ch.to_le_bytes());
        v.extend(rate.to_le_bytes());
        v.extend((rate * ch as u32 * 2).to_le_bytes());
        v.extend((ch * 2).to_le_bytes());
        v.extend(16u16.to_le_bytes());
        v.extend(b"data");
        v.extend((data.len() as u32).to_le_bytes());
        v.extend(data);
        v
    }

    fn read(d: &mut Disc, fad: u32) -> [u8; RAW] {
        let mut s = [0u8; RAW];
        assert!(d.read_raw(fad, &mut s), "fad {fad}");
        s
    }

    fn samples(s: &[u8; RAW]) -> Vec<i16> {
        s.chunks(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect()
    }

    #[test]
    fn msf_and_bcd() {
        assert_eq!(fad_to_msf(150), (0, 2, 0));
        assert_eq!(msf_to_fad(1, 2, 3), 4653);
        assert_eq!(sector_header(4653, 1), [0x01, 0x02, 0x03, 1]);
        assert_eq!(
            sector_header(msf_to_fad(74, 59, 74), 2),
            [0x74, 0x59, 0x74, 2]
        );
        assert_eq!(parse_msf("03:36:60"), Some(msf_to_fad(3, 36, 60)));
    }

    #[test]
    fn synthesized_sectors_carry_sync_header_edc_and_parity() {
        let mut s = [0u8; RAW];
        s[16..2064]
            .iter_mut()
            .enumerate()
            .for_each(|(i, b)| *b = (i * 7) as u8);
        finish_data_sector(&mut s, 166, 1);
        assert_eq!(s[..12], SYNC);
        assert_eq!(s[12..16], [0x00, 0x02, 0x16, 1]);
        // A CRC over data followed by its own value leaves no remainder.
        assert_eq!(edc(&s[..2068]), 0);
        // Every P and Q vector satisfies both check equations.
        let at = |w: usize, p: usize| 12 + 2 * w + p;
        let check = |v: Vec<u8>| {
            let n = v.len();
            let s0 = v.iter().fold(0, |a, &x| a ^ x);
            let s1 = v
                .iter()
                .enumerate()
                .fold(0, |a, (i, &x)| a ^ gf_mul(x, GF.0[n - 1 - i]));
            (s0, s1) == (0, 0)
        };
        for p in 0..2 {
            for c in 0..43 {
                assert!(check((0..26).map(|m| s[at(43 * m + c, p)]).collect()));
            }
            for d in 0..26 {
                let mut v: Vec<u8> = (0..43)
                    .map(|m| s[at((44 * m + 43 * d) % 1118, p)])
                    .collect();
                v.extend([s[at(1118 + d, p)], s[at(1144 + d, p)]]);
                assert!(check(v));
            }
        }
    }

    #[test]
    fn header_parses_the_system_id() {
        let h = Header::parse(&system_id()).unwrap();
        assert_eq!(h.hardware_id, "SEGA SEGASATURN");
        assert_eq!(h.maker, "SEGA ENTERPRISES");
        assert_eq!(h.product, "MK-81000");
        assert_eq!(h.version, "V1.000");
        assert_eq!(h.date, "19951117");
        assert_eq!(h.device, "CD-1/1");
        assert_eq!(h.area, "JTUE");
        assert_eq!(h.peripherals, "JA");
        assert_eq!(h.title, "TEST GAME");
        assert_eq!(
            (h.ip_size, h.master_stack, h.slave_stack),
            (0x1800, 0x0600_2000, 0x0600_1000)
        );
        assert_eq!((h.first_read_addr, h.first_read_size), (0x0600_4000, 0));
        assert!(Header::parse(&[0u8; 256]).is_none());
    }

    #[test]
    fn cue_with_iso_and_wave_tracks() {
        let t = Tmp::new("cuewav");
        t.put("g.iso", &make_iso(40));
        // Track 2: plain 44.1 kHz stereo (read straight), 1.5 sectors.
        let a: Vec<i16> = (0..882 * 2).map(|i| i as i16 - 900).collect();
        t.put("g 02.wav", &wav(44100, 2, &a));
        // Track 3: mono 22.05 kHz (decoded and resampled), 300 frames.
        let b: Vec<i16> = (0..300).map(|i| (i * 100) as i16).collect();
        t.put("g 03.wav", &wav(22050, 1, &b));
        let cue = "FILE \"g.iso\" BINARY\r\n  TRACK 01 MODE1/2048\r\n    INDEX 01 00:00:00\r\n    POSTGAP 00:02:00\r\n\
                   FILE \"g 02.wav\" WAVE\r\n  TRACK 02 AUDIO\r\n    PREGAP 00:02:00\r\n    INDEX 01 00:00:00\r\n\
                   FILE \"g 03.wav\" WAVE\r\n  TRACK 03 AUDIO\r\n    INDEX 01 00:00:00\r\n";
        let p = t.put("g.cue", cue.as_bytes());
        let mut d = Disc::open(&p).unwrap();
        assert_eq!(d.name(), "g");
        let tr: Vec<(u8, u32, u32, bool, u8)> = d
            .tracks()
            .iter()
            .map(|t| (t.number, t.start, t.sectors, t.audio, t.ctrl_adr))
            .collect();
        assert_eq!(
            tr,
            [
                (1, 150, 40 + 150 + 150, false, 0x41),
                (2, 490, 2, true, 0x01),
                (3, 492, 2, true, 0x01)
            ]
        );
        assert_eq!(d.lead_out(), 494);
        assert_eq!(d.tracks()[1].pregap, 150);
        // Data: synthesized sync / header, user data from the file.
        let s = read(&mut d, 150 + 35);
        assert_eq!(s[..12], SYNC);
        assert_eq!(s[12..16], sector_header(185, 1));
        assert!(s[16..2064].iter().all(|&b| b == 35));
        assert_eq!(edc(&s[..2068]), 0);
        // Postgap: an empty mode 1 sector; pregap: silence.
        let s = read(&mut d, 150 + 40 + 10);
        assert_eq!((s[15], s[16..2064].iter().all(|&b| b == 0)), (1, true));
        assert!(read(&mut d, 400).iter().all(|&b| b == 0));
        assert!(d.read_user(400).is_none());
        // Track 2 samples, the half sector after them silent.
        let s = samples(&read(&mut d, 490));
        assert_eq!(s[..], a[..1176]);
        let s = samples(&read(&mut d, 491));
        assert_eq!(s[..588], a[1176..]);
        assert!(s[588..].iter().all(|&v| v == 0));
        // Track 3: doubled rate, both channels, interpolated.
        let s = samples(&read(&mut d, 492));
        assert_eq!(&s[..8], &[0, 0, 50, 50, 100, 100, 150, 150]);
        let s = samples(&read(&mut d, 493));
        assert_eq!(s[(600 - 588) * 2 - 2], 29900);
        assert!(s[(600 - 588) * 2..].iter().all(|&v| v == 0));
        let mut x = [0u8; RAW];
        assert!(!d.read_raw(494, &mut x));
        // System area, ISO 9660.
        assert_eq!(&d.system_area().unwrap()[..16], b"SEGA SEGASATURN ");
        assert_eq!(d.header().unwrap().title, "TEST GAME");
        let root = d.root_entries();
        let names: Vec<&str> = root.iter().map(|e| e.name.as_str()).collect();
        assert_eq!(names, [".", "..", "DATA", "FILE.BIN"]);
        assert!(root[0].is_self() && root[1].is_parent() && root[2].is_dir());
        assert_eq!((root[3].fad, root[3].size), (180, 5000));
        assert_eq!(
            d.find_file("data/sub.txt;1").map(|e| (e.fad, e.size)),
            Some((181, 10))
        );
        assert_eq!(d.find_file("FILE.BIN").map(|e| e.fad), Some(180));
        assert!(d.find_file("NOPE.BIN").is_none());
    }

    #[test]
    fn single_bin_with_index_00_and_01() {
        let t = Tmp::new("bin2352");
        let mut img = make_raw(40);
        // Audio: 150 pregap sectors + 10 track sectors, sample = sector no.
        for i in 0..160u32 {
            img.extend(std::iter::repeat_n((i as u16).to_le_bytes(), RAW / 2).flatten());
        }
        t.put("x.bin", &img);
        let cue = "FILE \"x.bin\" BINARY\n  TRACK 01 MODE1/2352\n    INDEX 01 00:00:00\n  TRACK 02 AUDIO\n    INDEX 00 00:00:40\n    INDEX 01 00:02:40\n";
        let p = t.put("x.cue", cue.as_bytes());
        let mut d = Disc::open(&p).unwrap();
        let tr: Vec<(u32, u32, u32)> = d
            .tracks()
            .iter()
            .map(|t| (t.start, t.sectors, t.pregap))
            .collect();
        assert_eq!(tr, [(150, 190, 0), (340, 10, 150)]);
        assert_eq!(d.lead_out(), 350);
        assert_eq!(samples(&read(&mut d, 190))[0], 0); // stored pregap
        assert_eq!(samples(&read(&mut d, 341))[5], 151);
        assert!(d.track_at(200).unwrap().audio);
        assert_eq!(d.header().unwrap().product, "MK-81000");
        assert_eq!(read(&mut d, 160)[..], img[10 * RAW..11 * RAW]);
    }

    #[test]
    fn plain_images_detect_their_sector_size() {
        let t = Tmp::new("plain");
        for (name, data) in [
            ("a.iso", make_iso(40)),
            ("b.iso", make_raw(40)),
            ("c.bin", make_raw(40)),
        ] {
            let p = t.put(name, &data);
            let mut d = Disc::open(&p).unwrap();
            assert_eq!((d.tracks().len(), d.lead_out()), (1, 190), "{name}");
            assert_eq!(d.header().unwrap().area, "JTUE");
            assert!(d.read_user(185).unwrap().iter().all(|&b| b == 35));
        }
        // Synthesized and stored raw sectors agree byte for byte.
        let mut a = Disc::open(&t.0.join("a.iso")).unwrap();
        let mut b = Disc::open(&t.0.join("b.iso")).unwrap();
        for fad in [150, 166, 170, 189] {
            assert_eq!(read(&mut a, fad), read(&mut b, fad));
        }
    }

    #[test]
    fn cue_file_name_mismatch_falls_back() {
        let t = Tmp::new("mismatch");
        t.put("Game.bin", &make_raw(40));
        let p = t.put(
            "Game.cue",
            b"FILE \"Game.iso\" BINARY\n  TRACK 01 MODE1/2352\n    INDEX 01 00:00:00\n",
        );
        assert_eq!(Disc::open(&p).unwrap().header().unwrap().title, "TEST GAME");
        // Another stem: the only image-sized file of the folder.
        let t = Tmp::new("mismatch2");
        t.put("track.bin", &make_raw(40));
        t.put("notes.txt", b"hello");
        // "MODE1/2048" over raw sectors is read as raw.
        let p = t.put(
            "other.cue",
            b"FILE \"missing.iso\" BINARY\n  TRACK 01 MODE1/2048\n    INDEX 01 00:00:00\n",
        );
        let mut d = Disc::open(&p).unwrap();
        assert_eq!(
            (d.lead_out(), d.header().unwrap().product.as_str()),
            (190, "MK-81000")
        );
    }

    #[test]
    fn motorola_audio_is_byte_swapped() {
        let t = Tmp::new("motorola");
        t.put("d.iso", &make_iso(40));
        t.put("a.raw", &[0x12, 0x34].repeat(RAW / 2));
        let cue = "FILE d.iso BINARY\nTRACK 01 MODE1/2048\nINDEX 01 00:00:00\nFILE a.raw MOTOROLA\nTRACK 02 AUDIO\nINDEX 01 00:00:00\n";
        let p = t.put("d.cue", cue.as_bytes());
        let mut d = Disc::open(&p).unwrap();
        assert_eq!(d.tracks()[1].start, 190);
        assert_eq!(read(&mut d, 190)[..2], [0x34, 0x12]);
    }

    #[test]
    fn ccd_img() {
        let t = Tmp::new("ccd");
        let mut img = make_raw(40);
        img.extend(vec![0x11u8; RAW * 20]);
        t.put("c.img", &img);
        t.put("c.sub", &[0u8; 96]);
        let ccd = "[CloneCD]\nVersion=3\n[Disc]\nTocEntries=5\nSessions=1\n\
            [Entry 0]\nSession=1\nPoint=0xa0\nControl=0x04\nPLBA=4350\n\
            [Entry 1]\nSession=1\nPoint=0xa1\nControl=0x00\nPLBA=58350\n\
            [Entry 2]\nSession=1\nPoint=0xa2\nControl=0x00\nPMin=0\nPSec=2\nPFrame=60\nPLBA=60\n\
            [Entry 3]\nSession=1\nPoint=0x01\nControl=0x04\nPLBA=0\n\
            [Entry 4]\nSession=1\nPoint=0x02\nControl=0x00\nPMin=0\nPSec=2\nPFrame=45\n\
            [TRACK 1]\nMODE=1\nINDEX 1=0\n[TRACK 2]\nMODE=0\nINDEX 0=40\nINDEX 1=45\n";
        let p = t.put("c.ccd", ccd.as_bytes());
        let mut d = Disc::open(&p).unwrap();
        let tr: Vec<(u8, u32, u32, bool, u8, u32)> = d
            .tracks()
            .iter()
            .map(|t| (t.number, t.start, t.sectors, t.audio, t.ctrl_adr, t.pregap))
            .collect();
        assert_eq!(
            tr,
            [(1, 150, 45, false, 0x41, 0), (2, 195, 15, true, 0x01, 5)]
        );
        assert_eq!(d.lead_out(), 210);
        assert_eq!(d.header().unwrap().title, "TEST GAME");
        assert!(read(&mut d, 200).iter().all(|&b| b == 0x11));
    }

    #[test]
    fn archives_extract_once_and_open() {
        let t = Tmp::new("7z");
        let src = t.0.join("src");
        let inner = src.join("Some Game").join("disc");
        fs::create_dir_all(&inner).unwrap();
        fs::write(inner.join("g.iso"), make_iso(40)).unwrap();
        fs::write(
            inner.join("g.cue"),
            b"FILE \"g.iso\" BINARY\n  TRACK 01 MODE1/2048\n    INDEX 01 00:00:00\n",
        )
        .unwrap();
        let arc = t.0.join("Game (Japan).7z");
        sevenz_rust2::compress_to_path(&src, &arc).unwrap();
        let cache = t.0.join("cache");
        let mut d = Disc::open_with_cache(&arc, &cache).unwrap();
        assert_eq!(d.name(), "Game (Japan)");
        assert_eq!(d.header().unwrap().title, "TEST GAME");
        drop(d);
        let dirs: Vec<PathBuf> = files_in(&cache);
        assert_eq!(dirs.len(), 1);
        assert!(dirs[0].join(".complete").is_file());
        // A complete extraction is reused; a half one is redone.
        fs::write(dirs[0].join("stamp"), b"x").unwrap();
        Disc::open_with_cache(&arc, &cache).unwrap();
        assert!(dirs[0].join("stamp").is_file());
        fs::remove_file(dirs[0].join(".complete")).unwrap();
        Disc::open_with_cache(&arc, &cache).unwrap();
        assert!(!dirs[0].join("stamp").exists());
    }

    /// A zip with a stored image in a subfolder and a deflated sheet.
    fn make_zip(entries: &[(&str, u16, &[u8], u32)]) -> Vec<u8> {
        let (mut z, mut cd) = (Vec::new(), Vec::new());
        for &(name, method, data, size) in entries {
            let local = z.len() as u32;
            let crc = 0u32; // not checked by the reader
            let common = |v: &mut Vec<u8>| {
                v.extend(20u16.to_le_bytes());
                v.extend(0u16.to_le_bytes());
                v.extend(method.to_le_bytes());
                v.extend([0u8; 4]);
                v.extend(crc.to_le_bytes());
                v.extend((data.len() as u32).to_le_bytes());
                v.extend(size.to_le_bytes());
                v.extend((name.len() as u16).to_le_bytes());
                v.extend(0u16.to_le_bytes());
            };
            z.extend([0x50, 0x4B, 3, 4]);
            common(&mut z);
            z.extend(name.as_bytes());
            z.extend(data);
            cd.extend([0x50, 0x4B, 1, 2, 20, 0]);
            common(&mut cd);
            cd.extend([0u8; 6]); // comment length, disk, internal attributes
            cd.extend(0u32.to_le_bytes());
            cd.extend(local.to_le_bytes());
            cd.extend(name.as_bytes());
        }
        let off = z.len() as u32;
        z.extend(&cd);
        z.extend([0x50, 0x4B, 5, 6, 0, 0, 0, 0]);
        z.extend((entries.len() as u16).to_le_bytes());
        z.extend((entries.len() as u16).to_le_bytes());
        z.extend((cd.len() as u32).to_le_bytes());
        z.extend(off.to_le_bytes());
        z.extend(0u16.to_le_bytes());
        z
    }

    const CUE_FIXED: &str = "73f3f471555072d7cb2cce575270f2f4730c8ae4525008097274f656303054f0f5777135d4373230b1008a2a2878fab9b84680c40d0cacc0880b00";
    const DYNAMIC: &str = "65d6317614311405d19c5578095d52b75a0a1d70c80830ec7f2ba45411fe68eeb1675ee9ebfb8fcf8fafcfdf7f7efdfcb8be7dfd73a16be89aba6e5d8faea5ebd5b5751d7f7a30d6600ef66010166112366114560dab46fe46560dab8655c3aa61d5b06a5835ac9a564dab66fe75564daba655d3aa69d5b46a5a755b755b755b75e71b65d56dd56dd56dd56dd56dd563d563d563d563d5932fba558f558f558f558f55cbaa65d5b26a59b5ac5af9fd59b5ac5a562dab5eab5eab5eab5eab5eab5eabdecc8255af55af55dbaa6dd5b66a5bb5adda566dab76d6caaa6dd5b1ea5875ac3a561dab8e55c7aa63d5c988764533a35776f4ca905e59d22b537a654baf8ce99535bd32a7577cffcd7c7c1dfa2e7da7be5bdfb1efda77eeb3f764f019ed507cd97c32fa64f5c9ec93dd27c34f969f4c3fd97e6643195fe69fec3f09002900490069008900a900c900774b1e5f4a4052405a4062406a4072407a4082408ac0d3a7467c8902a902c902e90209032903490369038903ab6fa1f8d207120852089208d208120952099209d209de3ed6e24b2a482b482c482d482e482f483048314832d87d4dc6976a906c906e90709072907490769078907a70fadc3ddffe02";

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    #[test]
    fn inflate_reads_fixed_and_dynamic_blocks() {
        let mut o = Vec::new();
        inflate(&hex(DYNAMIC)[..], &mut o).unwrap();
        let want: Vec<u8> = (0..200)
            .flat_map(|i| format!("SEGA SATURN {i}\n").into_bytes())
            .collect();
        assert_eq!(o, want);
        let mut o = Vec::new();
        inflate(&hex(CUE_FIXED)[..], &mut o).unwrap();
        assert_eq!(
            o,
            b"FILE \"G.iso\" BINARY\n  TRACK 01 MODE1/2048\n    INDEX 01 00:00:00\n"
        );
    }

    #[test]
    fn zip_with_folders_opens() {
        let t = Tmp::new("zip");
        let iso = make_iso(40);
        let cue = hex(CUE_FIXED);
        let z = make_zip(&[
            ("Game/", 0, b"", 0),
            ("Game/Disc/G.iso", 0, &iso, iso.len() as u32),
            ("Game/Disc/G.cue", 8, &cue, 64),
            ("../evil.txt", 0, b"x", 1),
        ]);
        let p = t.put("Zipped.zip", &z);
        let cache = t.0.join("cache");
        let mut d = Disc::open_with_cache(&p, &cache).unwrap();
        assert_eq!((d.name(), d.lead_out()), ("Zipped", 190));
        assert_eq!(d.header().unwrap().title, "TEST GAME");
        assert!(!t.0.join("evil.txt").exists() && !cache.join("evil.txt").exists());
    }

    #[test]
    fn folders_find_their_image() {
        let t = Tmp::new("folder");
        t.put("A/B/g.iso", &make_iso(40));
        t.put(
            "A/B/g.cue",
            b"FILE \"g.iso\" BINARY\n  TRACK 01 MODE1/2048\n    INDEX 01 00:00:00\n",
        );
        let d = Disc::open(&t.0.join("A")).unwrap();
        assert_eq!(d.path().extension().unwrap(), "cue");
        // An image with a sheet of the same name opens through the sheet.
        let d = Disc::open(&t.0.join("A/B/g.iso")).unwrap();
        assert_eq!(d.path().extension().unwrap(), "cue");
    }

    #[test]
    fn check_file_refuses_what_it_cannot_open() {
        let t = Tmp::new("check");
        let rar = t.put("x.rar", b"Rar!");
        let chd = t.put("x.chd", b"MComprHD");
        let doc = t.put("x.pdf", b"%PDF");
        let iso = t.put("x.iso", &make_iso(40));
        assert!(
            check_file(&rar)
                .unwrap_err()
                .contains("RAR archives are not supported")
        );
        assert!(check_file(&chd).unwrap_err().contains("CHD"));
        assert!(check_file(&doc).unwrap_err().contains(".pdf"));
        assert!(check_file(&t.0.join("gone.cue")).is_err());
        assert!(check_file(&iso).is_ok());
        assert!(check_file(&t.0).is_ok());
        assert!(Disc::open(&rar).is_err());
        let bad = t.put(
            "bad.cue",
            b"FILE \"x.iso\" BINARY\n  TRACK 01 MODE3/2048\n    INDEX 01 00:00:00\n",
        );
        assert!(Disc::open(&bad).is_err());
    }

    #[test]
    fn decoded_audio_is_identical_after_eviction() {
        let t = Tmp::new("evict");
        t.put("d.iso", &make_iso(40));
        let mut cue = String::from("FILE d.iso BINARY\nTRACK 01 MODE1/2048\nINDEX 01 00:00:00\n");
        for k in 0..5 {
            // 32 kHz mono: always decoded and resampled.
            let s: Vec<i16> = (0..32000).map(|i| ((i * (k + 3)) % 20000) as i16).collect();
            t.put(&format!("t{k}.wav"), &wav(32000, 1, &s));
            cue += &format!(
                "FILE t{k}.wav WAVE\nTRACK {:02} AUDIO\nINDEX 01 00:00:00\n",
                k + 2
            );
        }
        let p = t.put("d.cue", cue.as_bytes());
        let mut d = Disc::open(&p).unwrap();
        assert_eq!(d.tracks()[1].sectors, 75);
        let fads: Vec<u32> = d.tracks()[1..].iter().map(|t| t.start + 40).collect();
        let first: Vec<[u8; RAW]> = fads.iter().map(|&f| read(&mut d, f)).collect();
        assert!(d.streams.iter().filter(|s| s.live.is_some()).count() <= MAX_LIVE);
        let again: Vec<[u8; RAW]> = fads.iter().map(|&f| read(&mut d, f)).collect();
        assert!(first == again);
        assert!(first[0].iter().any(|&b| b != 0));
    }

    const SATURN: &str = "F:/Gaming/Games/Consoles/Sega/Saturn";

    fn cache() -> PathBuf {
        std::env::var_os("AES_SAT_CACHE").map_or_else(default_cache_dir, PathBuf::from)
    }

    fn toc_line(d: &Disc) -> String {
        let t = d.tracks();
        let audio = t.iter().filter(|t| t.audio).count();
        format!(
            "{} tracks ({} data, {audio} audio), lead-out {}",
            t.len(),
            t.len() - audio,
            d.lead_out()
        )
    }

    /// Frames the decoder really produces for a file (before the pad / cut
    /// to the promised length).
    fn decoded_frames(p: &Path) -> u64 {
        use symphonia::core::codecs::audio::AudioDecoderOptions;
        let (mut fmt, id, rate) = open_audio(p).unwrap();
        let params = fmt
            .tracks()
            .iter()
            .find(|t| t.id == id)
            .unwrap()
            .codec_params
            .as_ref()
            .unwrap()
            .audio()
            .unwrap()
            .clone();
        let mut dec = symphonia::default::get_codecs()
            .make_audio_decoder(&params, &AudioDecoderOptions::default())
            .unwrap();
        let mut n = 0u64;
        while let Ok(Some(pk)) = fmt.next_packet() {
            n += match dec.decode(&pk) {
                Ok(b) => b.frames() as u64,
                Err(_) => packet_frames(&pk),
            };
        }
        resampled_len(n, rate)
    }

    #[test]
    #[ignore]
    fn real_game() {
        let game = std::env::var("AES_SAT_GAME")
            .unwrap_or_else(|_| format!("{SATURN}/Sega Rally/Sega Rally.cue"));
        let t0 = std::time::Instant::now();
        let mut d = Disc::open_with_cache(Path::new(&game), &cache()).unwrap();
        println!(
            "{} opened in {:?}: {}",
            d.name(),
            t0.elapsed(),
            toc_line(&d)
        );
        for t in d.tracks() {
            println!(
                "  track {:2} start {:6} sectors {:6} pregap {:3} ctrl {:02X} mode {}",
                t.number, t.start, t.sectors, t.pregap, t.ctrl_adr, t.mode
            );
        }
        let sa = d.system_area().unwrap();
        assert_eq!(&sa[..16], b"SEGA SEGASATURN ");
        println!("{:#?}", d.header().unwrap());
        for e in d.root_entries().iter().take(12) {
            println!(
                "  {:20} fad {:6} size {:9} flags {:02X}",
                e.name, e.fad, e.size, e.flags
            );
        }
        // Every sector of the first audio track, timed; the decoded
        // length must match what the TOC promised.
        if let Some(t) = d.tracks().iter().find(|t| t.audio).cloned() {
            let t0 = std::time::Instant::now();
            let first = read(&mut d, t.start);
            println!("first audio sector after {:?}", t0.elapsed());
            let mut loud = 0;
            for f in t.start..t.start + t.sectors {
                loud += read(&mut d, f).iter().any(|&b| b != 0) as u32;
            }
            println!(
                "track {}: {} sectors, {loud} not silent, read in {:?}",
                t.number,
                t.sectors,
                t0.elapsed()
            );
            assert!(loud > 0);
            assert_eq!(read(&mut d, t.start), first);
            for (k, s) in d.streams.iter().enumerate() {
                let real = decoded_frames(&s.path);
                if real != s.frames {
                    println!("  stream {k}: promised {} decoded {}", s.frames, real);
                }
            }
        }
    }

    /// Real raw sectors equal the ones built around their user data.
    #[test]
    #[ignore]
    fn real_raw_sectors_match_synthesized() {
        let game = std::env::var("AES_SAT_RAW")
            .unwrap_or_else(|_| format!("{SATURN}/Cotton 2 (English v0.9)/Cotton 2 (English v0.9)/Cotton 2 (English v0.9).cue"));
        let mut d = Disc::open(Path::new(&game)).unwrap();
        let mut checked = 0;
        for fad in (150..d.tracks()[0].start + d.tracks()[0].sectors).step_by(97) {
            let raw = read(&mut d, fad);
            if raw[15] != 1 {
                continue;
            }
            let mut s = [0u8; RAW];
            s[16..2064].copy_from_slice(&raw[16..2064]);
            finish_data_sector(&mut s, fad, 1);
            assert!(s == raw, "fad {fad}");
            checked += 1;
        }
        println!("{checked} sectors match");
        assert!(checked > 100);
    }

    /// Opens every image of the Saturn folder (archives into the cache).
    #[test]
    #[ignore]
    fn survey() {
        let root = std::env::var("AES_SAT_DIR").unwrap_or_else(|_| SATURN.into());
        let mut items: Vec<PathBuf> = files_in(Path::new(&root))
            .into_iter()
            .filter(|p| {
                let n = p.file_name().unwrap().to_string_lossy().to_string();
                n != "media"
                    && !n.contains("BIOS")
                    && !n.contains("Batch CIA")
                    && (p.is_dir() || matches!(ext_of(p).as_str(), "7z" | "zip" | "rar"))
            })
            .collect();
        // Each image of a folder with several (Space Harrier's versions).
        let mut extra = Vec::new();
        for p in &items {
            if p.is_dir() {
                let imgs: Vec<PathBuf> = files_in(p)
                    .into_iter()
                    .filter(|q| matches!(ext_of(q).as_str(), "ccd" | "mds"))
                    .collect();
                if imgs.len() > 1 {
                    extra.extend(imgs.into_iter().skip(1));
                }
            }
        }
        items.extend(extra);
        for p in items {
            let t0 = std::time::Instant::now();
            let label = p.file_name().unwrap().to_string_lossy().to_string();
            match Disc::open_with_cache(&p, &cache()) {
                Ok(mut d) => {
                    let opened = t0.elapsed();
                    let h = d.header();
                    let (title, product, area) = h
                        .as_ref()
                        .map_or(("?".into(), "?".into(), "?".into()), |h| {
                            (h.title.clone(), h.product.clone(), h.area.clone())
                        });
                    let kind = ext_of(d.path());
                    println!(
                        "{label} [{kind}] | {title} | {product} | {area} | {} | open {:?}",
                        toc_line(&d),
                        opened
                    );
                    assert!(h.is_some(), "{label}: no system ID");
                    assert!(!d.root_entries().is_empty(), "{label}: no ISO 9660 root");
                    // One sector from the middle of every audio track.
                    let audio: Vec<Track> =
                        d.tracks().iter().filter(|t| t.audio).cloned().collect();
                    for t in audio {
                        if read(&mut d, t.start + t.sectors / 2)
                            .iter()
                            .all(|&b| b == 0)
                        {
                            let loud = (t.start..t.start + t.sectors)
                                .filter(|&f| read(&mut d, f).iter().any(|&b| b != 0))
                                .count();
                            println!(
                                "    track {} silent mid-way; {loud} of {} sectors hold sound",
                                t.number, t.sectors
                            );
                        }
                    }
                }
                Err(e) => println!("{label} | refused: {e}"),
            }
        }
    }
}
