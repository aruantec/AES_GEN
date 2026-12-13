//! Disc images: GD-ROM dumps as `.gdi` sheets (one file per track) and
//! DiscJuggler `.cdi` images (CD-ROMs, MIL-CD), the ISO 9660 file
//! lookup the start-up needs, and the boot loader's scrambled-load
//! order for CD-ROM programs.
//!
//! Addresses are logical block addresses (LBA); the drive's frame
//! addresses (FAD) are LBA + 150.

use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

/// Sectors before LBA 0 (the two-second lead-in every FAD counts).
pub const FAD_OFFSET: u32 = 150;
/// First LBA of a GD-ROM's high-density area.
pub const HD_AREA_LBA: u32 = 45000;

#[derive(Clone, Debug)]
pub struct Track {
    pub number: u8,
    /// LBA of the first sector (after any pregap).
    pub lba: u32,
    pub sectors: u32,
    pub audio: bool,
    /// 1 = mode 1, 2 = mode 2 (data tracks).
    pub mode: u8,
    /// 1 = low-density / first session, 2 = high-density / second.
    pub session: u8,
    file: usize,
    /// Byte offset of the first sector in its file.
    offset: u64,
    /// Bytes per stored sector (2048, 2336, 2352, 2448).
    sector_size: u32,
}

impl Track {
    pub fn end(&self) -> u32 {
        self.lba + self.sectors
    }
}

pub struct Disc {
    pub tracks: Vec<Track>,
    files: Vec<File>,
    pub paths: Vec<PathBuf>,
    /// A GD-ROM (tracks in the high-density area).
    pub gd: bool,
    /// A CD whose bootstrap names a GD-ROM device (rebuilt GD-ROM
    /// programs).
    pub gd_like: bool,
    pub name: String,
}

fn rd_u32(b: &[u8], p: usize) -> u32 {
    u32::from_le_bytes(b[p..p + 4].try_into().unwrap())
}

impl Disc {
    /// A `.gdi` sheet or a `.cdi` image (or a folder holding one sheet).
    pub fn open(path: &Path) -> Result<Disc, String> {
        let path = if path.is_dir() {
            let gdi = std::fs::read_dir(path)
                .map_err(|e| format!("{}: {e}", path.display()))?
                .filter_map(|e| e.ok())
                .map(|e| e.path())
                .find(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("gdi")));
            gdi.ok_or_else(|| format!("{}: no .gdi sheet in the folder", path.display()))?
        } else {
            path.to_path_buf()
        };
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        match ext.as_str() {
            "gdi" => Self::open_gdi(&path),
            "cdi" => Self::open_cdi(&path),
            _ => Err(format!("{}: not a .gdi or .cdi image", path.display())),
        }
    }

    fn open_gdi(path: &Path) -> Result<Disc, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let dir = path.parent().unwrap_or(Path::new("."));
        let mut lines = text.lines().filter(|l| !l.trim().is_empty());
        let count: usize = lines
            .next()
            .and_then(|l| l.trim().parse().ok())
            .ok_or_else(|| format!("{}: bad track count", path.display()))?;
        let mut d = Disc {
            tracks: Vec::new(),
            files: Vec::new(),
            paths: Vec::new(),
            gd: true,
            gd_like: false,
            name: String::new(),
        };
        for line in lines.take(count) {
            let f = split_gdi_line(line);
            if f.len() < 5 {
                return Err(format!("{}: bad line {line:?}", path.display()));
            }
            let num: u8 = f[0]
                .parse()
                .map_err(|_| format!("bad track number in {line:?}"))?;
            let lba: u32 = f[1].parse().map_err(|_| format!("bad LBA in {line:?}"))?;
            let ty: u32 = f[2].parse().map_err(|_| format!("bad type in {line:?}"))?;
            let size: u32 = f[3]
                .parse()
                .map_err(|_| format!("bad sector size in {line:?}"))?;
            let offset: u64 = f.get(5).and_then(|o| o.parse().ok()).unwrap_or(0);
            let p = dir.join(&f[4]);
            let file = File::open(&p).map_err(|e| format!("{}: {e}", p.display()))?;
            let len = file.metadata().map(|m| m.len()).unwrap_or(0);
            let sectors = (len.saturating_sub(offset) / size as u64) as u32;
            d.files.push(file);
            d.paths.push(p);
            d.tracks.push(Track {
                number: num,
                lba,
                sectors,
                audio: ty == 0,
                mode: if ty == 0 { 0 } else { 1 },
                session: if lba >= HD_AREA_LBA { 2 } else { 1 },
                file: d.files.len() - 1,
                offset,
                sector_size: size,
            });
        }
        d.tracks.sort_by_key(|t| t.lba);
        d.name = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        d.detect_modes();
        Ok(d)
    }

    fn open_cdi(path: &Path) -> Result<Disc, String> {
        let mut f = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let len = f.metadata().map_err(|e| e.to_string())?.len();
        if len < 16 {
            return Err(format!("{}: too small for a CDI image", path.display()));
        }
        let mut tail = [0u8; 8];
        f.seek(SeekFrom::Start(len - 8))
            .map_err(|e| e.to_string())?;
        f.read_exact(&mut tail).map_err(|e| e.to_string())?;
        let version = rd_u32(&tail, 0);
        let hdr = rd_u32(&tail, 4) as u64;
        let pos = match version {
            0x8000_0006 => len.checked_sub(hdr),
            0x8000_0004 | 0x8000_0005 => Some(hdr),
            _ => None,
        }
        .filter(|&p| p < len)
        .ok_or_else(|| {
            format!(
                "{}: not a DiscJuggler image (version {version:08X})",
                path.display()
            )
        })?;
        let mut h = Vec::new();
        f.seek(SeekFrom::Start(pos)).map_err(|e| e.to_string())?;
        f.read_to_end(&mut h).map_err(|e| e.to_string())?;
        let bad = || format!("{}: damaged CDI header", path.display());
        let mut c = Cursor { b: &h, p: 0 };
        let sessions = c.u16().ok_or_else(bad)?;
        let mut tracks = Vec::new();
        let mut data_pos: u64 = 0;
        let mut number = 1u8;
        for s in 0..sessions {
            if s > 0 {
                // The session trailer's length differs between versions:
                // find the next track's marks instead (the track count
                // sits 6 bytes in front of them).
                const MARK: [u8; 10] = [0, 0, 1, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF];
                match h[c.p.min(h.len())..]
                    .windows(20)
                    .position(|w| w[..10] == MARK && w[10..] == MARK)
                {
                    Some(i) if c.p + i >= 6 => c.p = c.p + i - 6,
                    _ => break,
                }
            }
            let n = c.u16().ok_or_else(bad)?;
            if n == 0 {
                break;
            }
            for _ in 0..n {
                let t = c.track(version).ok_or_else(bad)?;
                let size = match t.size_code {
                    0 => 2048,
                    1 => 2336,
                    2 => 2352,
                    3 => 2368,
                    _ => 2448,
                };
                tracks.push(Track {
                    number,
                    // start_lba + pregap is the frame address of the first
                    // data sector.
                    lba: (t.start_lba + t.pregap).saturating_sub(FAD_OFFSET),
                    sectors: t.length,
                    audio: t.mode == 0,
                    mode: t.mode as u8,
                    session: (s + 1).min(2) as u8,
                    file: 0,
                    offset: data_pos + t.pregap as u64 * size as u64,
                    sector_size: size,
                });
                data_pos += t.total as u64 * size as u64;
                number = number.wrapping_add(1);
            }
        }
        if tracks.is_empty() {
            return Err(bad());
        }
        let mut d = Disc {
            tracks,
            files: vec![f],
            paths: vec![path.to_path_buf()],
            gd: false,
            gd_like: false,
            name: String::new(),
        };
        d.name = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        d.detect_modes();
        d.gd_like = d
            .ip_bin()
            .is_some_and(|ip| ip[0x20..0x30].windows(6).any(|w| w == b"GD-ROM"));
        Ok(d)
    }

    /// Raw 2352-byte data tracks: tell mode 1 from mode 2 by the header
    /// byte of their first sector.
    fn detect_modes(&mut self) {
        for i in 0..self.tracks.len() {
            let t = self.tracks[i].clone();
            if t.audio || t.sector_size != 2352 {
                continue;
            }
            let mut b = [0u8; 16];
            if self.read_at(t.file, t.offset, &mut b) && b[0] == 0 && b[1] == 0xFF {
                self.tracks[i].mode = b[15].clamp(1, 2);
            }
        }
    }

    fn read_at(&mut self, file: usize, off: u64, out: &mut [u8]) -> bool {
        let f = &mut self.files[file];
        f.seek(SeekFrom::Start(off)).is_ok() && f.read_exact(out).is_ok()
    }

    pub fn track_at(&self, lba: u32) -> Option<&Track> {
        self.tracks.iter().find(|t| lba >= t.lba && lba < t.end())
    }

    /// The 2048 user bytes of data sector `lba`.
    pub fn read_sector(&mut self, lba: u32, out: &mut [u8]) -> bool {
        let Some(t) = self.track_at(lba).cloned() else {
            return false;
        };
        let skip = match (t.sector_size, t.mode) {
            (2048, _) => 0,
            (2336, _) => 8,
            (_, 2) => 24,
            _ => 16,
        };
        let off = t.offset + (lba - t.lba) as u64 * t.sector_size as u64 + skip;
        let n = out.len().min(2048);
        self.read_at(t.file, off, &mut out[..n])
    }

    /// The whole stored sector (2352 bytes of audio, or the raw data
    /// sector), zero-padded when the image keeps less.
    pub fn read_raw(&mut self, lba: u32, out: &mut [u8; 2352]) -> bool {
        let Some(t) = self.track_at(lba).cloned() else {
            return false;
        };
        let n = (t.sector_size as usize).min(2352);
        out.fill(0);
        let off = t.offset + (lba - t.lba) as u64 * t.sector_size as u64;
        self.read_at(t.file, off, &mut out[..n])
    }

    /// The track the console boots from: the last data track (of the
    /// high-density area on a GD-ROM, of the last session on a CD).
    pub fn boot_track(&self) -> Option<&Track> {
        self.tracks
            .iter()
            .filter(|t| !t.audio)
            .max_by_key(|t| (t.session, t.lba))
    }

    /// First LBA of the boot area (where IP.BIN starts).
    pub fn boot_lba(&self) -> Option<u32> {
        let t = self.boot_track()?;
        if self.gd {
            // The high-density area's first data track carries IP.BIN.
            return self
                .tracks
                .iter()
                .find(|t| !t.audio && t.lba >= HD_AREA_LBA)
                .map(|t| t.lba)
                .or(Some(t.lba));
        }
        Some(t.lba)
    }

    /// The 32 KiB bootstrap (IP.BIN).
    pub fn ip_bin(&mut self) -> Option<Vec<u8>> {
        let lba = self.boot_lba()?;
        let mut v = vec![0u8; 0x8000];
        for i in 0..16 {
            if !self.read_sector(lba + i, &mut v[i as usize * 2048..(i as usize + 1) * 2048]) {
                return None;
            }
        }
        (&v[..16] == b"SEGA SEGAKATANA ").then_some(v)
    }

    /// Find `name` in the ISO 9660 root directory of the boot area:
    /// (LBA, size).
    pub fn find_file(&mut self, name: &str) -> Option<(u32, u32)> {
        let base = self.boot_lba()?;
        let mut pvd = [0u8; 2048];
        if !self.read_sector(base + 16, &mut pvd) || &pvd[1..6] != b"CD001" {
            return None;
        }
        let root = &pvd[156..190];
        let (mut lba, size) = (rd_u32(root, 2), rd_u32(root, 10));
        let want = name.to_ascii_uppercase();
        let mut left = size as i64;
        let mut sec = [0u8; 2048];
        while left > 0 {
            if !self.read_sector(lba, &mut sec) {
                return None;
            }
            let mut p = 0;
            while p < 2048 {
                let len = sec[p] as usize;
                if len == 0 || p + len > 2048 {
                    break;
                }
                let nl = sec[p + 32] as usize;
                let raw = &sec[p + 33..(p + 33 + nl).min(2048)];
                let n = String::from_utf8_lossy(raw).to_ascii_uppercase();
                let n = n.split(';').next().unwrap_or("").trim_end_matches('.');
                if n == want {
                    return Some((rd_u32(&sec, p + 2), rd_u32(&sec, p + 10)));
                }
                p += len;
            }
            lba += 1;
            left -= 2048;
        }
        None
    }

    /// Read `size` bytes of a file starting at `lba`.
    pub fn read_file(&mut self, lba: u32, size: u32) -> Option<Vec<u8>> {
        let mut v = vec![0u8; (size as usize).div_ceil(2048) * 2048];
        for (i, chunk) in v.chunks_mut(2048).enumerate() {
            if !self.read_sector(lba + i as u32, chunk) {
                return None;
            }
        }
        v.truncate(size as usize);
        Some(v)
    }

    /// Last LBA + 1 of the disc (the lead-out).
    pub fn leadout(&self) -> u32 {
        self.tracks.iter().map(|t| t.end()).max().unwrap_or(0)
    }
}

/// GDI fields; a file name may be quoted (with spaces).
fn split_gdi_line(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut quoted = false;
    for ch in line.trim().chars() {
        match ch {
            '"' => quoted = !quoted,
            c if c.is_whitespace() && !quoted => {
                if !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                }
            }
            c => cur.push(c),
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

struct CdiTrack {
    pregap: u32,
    length: u32,
    mode: u32,
    start_lba: u32,
    total: u32,
    size_code: u32,
}

struct Cursor<'a> {
    b: &'a [u8],
    p: usize,
}

impl Cursor<'_> {
    fn skip(&mut self, n: usize) {
        self.p += n;
    }
    fn u8(&mut self) -> Option<u8> {
        let v = *self.b.get(self.p)?;
        self.p += 1;
        Some(v)
    }
    fn u16(&mut self) -> Option<u16> {
        let v = u16::from_le_bytes(self.b.get(self.p..self.p + 2)?.try_into().ok()?);
        self.p += 2;
        Some(v)
    }
    fn u32(&mut self) -> Option<u32> {
        let v = u32::from_le_bytes(self.b.get(self.p..self.p + 4)?.try_into().ok()?);
        self.p += 4;
        Some(v)
    }

    /// One track descriptor of the session table.
    fn track(&mut self, version: u32) -> Option<CdiTrack> {
        if self.u32()? != 0 {
            self.skip(8);
        }
        const MARK: [u8; 10] = [0, 0, 1, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF];
        if self.b.get(self.p..self.p + 10)? != MARK || self.b.get(self.p + 10..self.p + 20)? != MARK
        {
            return None;
        }
        self.skip(20 + 4);
        let name_len = self.u8()? as usize;
        self.skip(name_len + 11 + 4 + 4);
        if self.u32()? == 0x8000_0000 {
            self.skip(8);
        }
        self.skip(2);
        let pregap = self.u32()?;
        let length = self.u32()?;
        self.skip(6);
        let mode = self.u32()?;
        self.skip(12);
        let start_lba = self.u32()?;
        let total = self.u32()?;
        self.skip(16);
        let size_code = self.u32()?;
        self.skip(29);
        if version != 0x8000_0002 {
            self.skip(5);
            if self.u32()? == 0xFFFF_FFFF {
                self.skip(78);
            }
        }
        Some(CdiTrack {
            pregap,
            length,
            mode,
            start_lba,
            total,
            size_code,
        })
    }
}

/// The bootstrap's region marks as a disc made for every region carries
/// them (IP.BIN, the public layout): the area symbols of the meta
/// information (0x30, one position per region: J, U, E) and the area
/// protection slots at 0x3700 (eight 32-byte slots, a 4-byte branch past
/// the slot, then 28 characters of text; slots 0-2 = Japan, USA, Europe).
/// The boot ROM refuses a disc whose marks leave out the console's
/// region ("Please insert game disc." for the PAL-only Sonic Adventure on
/// an American console). `sector` = the 2048-byte sector `index` of the
/// bootstrap (0-15) as read; only the two sectors holding the marks
/// change, and only when the disc's own bootstrap is there.
pub fn region_free_sector(index: u32, sector: &mut [u8]) {
    const SLOTS: [&[u8; 28]; 3] = [
        b"For JAPAN,TAIWAN,PHILIPINES.",
        b"For USA and CANADA.         ",
        b"For EUROPE.                 ",
    ];
    match index {
        0 if sector.len() >= 0x38 && &sector[..16] == b"SEGA SEGAKATANA " => {
            sector[0x30..0x33].copy_from_slice(b"JUE");
        }
        6 if sector.len() >= 0x760 => {
            for (k, text) in SLOTS.iter().enumerate() {
                let at = 0x700 + k * 0x20;
                // Only slots laid out as the bootstrap's own (a branch,
                // then text or spaces).
                let slot = &sector[at + 4..at + 32];
                if slot.iter().all(|&c| (0x20..0x7F).contains(&c)) {
                    sector[at + 4..at + 32].copy_from_slice(&text[..]);
                }
            }
        }
        _ => {}
    }
}

/// Undo the boot loader's scrambled load of a CD-ROM program: the file
/// is read in chunks (2 MiB down to 32 bytes), each chunk's 32-byte
/// slices in an order drawn from a seeded generator.
pub fn descramble(src: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; src.len()];
    let mut seed = src.len() as u32 & 0xFFFF;
    let mut next = || {
        seed = (seed.wrapping_mul(2109).wrapping_add(9273)) & 0x7FFF;
        (seed + 0xC000) & 0xFFFF
    };
    let mut pos = 0usize; // read position in the scrambled file
    let mut dst = 0usize; // chunk start in the output
    let mut left = src.len();
    let mut chunk = 2048 * 1024;
    let mut idx = Vec::new();
    while chunk >= 32 {
        while left >= chunk {
            let slices = chunk / 32;
            idx.clear();
            idx.extend(0..slices);
            for i in (0..slices).rev() {
                let x = ((next() as usize) * i) >> 16;
                idx.swap(i, x);
                let o = dst + 32 * idx[i];
                out[o..o + 32].copy_from_slice(&src[pos..pos + 32]);
                pos += 32;
            }
            left -= chunk;
            dst += chunk;
        }
        chunk >>= 1;
    }
    out[dst..dst + left].copy_from_slice(&src[pos..pos + left]);
    out
}
