//! Game images inside zip archives: stored, deflated (`flate2`) and
//! imploded entries (PKZIP 1.x method 6, still common in old ROM
//! collections, decoded here from the format's public description).
//! Archives with a prefix in front are read by locating the central
//! directory; ones without a directory through their local headers.

use std::io::Read;

/// Whether `raw` looks like a zip archive (local header at the start, or
/// an end-of-directory record near the end).
pub fn is_zip(raw: &[u8]) -> bool {
    if raw.starts_with(b"PK") {
        return true;
    }
    let tail = raw.len().saturating_sub(22 + 0xFFFF);
    raw.len() >= 22
        && (tail..=raw.len() - 22)
            .rev()
            .any(|p| raw[p..p + 4] == *b"PK")
}

/// The best entry for a game image: one whose name ends in one of
/// `exts` (lower case, with the dot), else the largest file.
pub fn first_image(raw: &[u8], exts: &[&str]) -> Result<Vec<u8>, String> {
    match central_directory(raw) {
        Some(entries) => {
            let pick = entries
                .iter()
                .filter(|e| !e.name.ends_with('/'))
                .max_by_key(|e| (exts.iter().any(|x| e.name.ends_with(x)), e.size))
                .ok_or("zip holds no file")?;
            if pick.size > 64 << 20 {
                return Err("zip entry too large".into());
            }
            extract(raw, pick)
        }
        None => from_local_headers(raw, exts).ok_or_else(|| "not a readable zip".to_string()),
    }
}

struct Entry {
    name: String,
    method: u16,
    flags: u16,
    csize: usize,
    size: usize,
    /// Offset of the local header in `raw`.
    local: usize,
}

fn le16(raw: &[u8], p: usize) -> Option<usize> {
    raw.get(p..p + 2)
        .map(|b| u16::from_le_bytes([b[0], b[1]]) as usize)
}

fn le32(raw: &[u8], p: usize) -> Option<usize> {
    raw.get(p..p + 4)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize)
}

/// The entries listed in the central directory. Archives with bytes in
/// front of them (self-extractor stubs, padding) are handled by
/// measuring where the directory really is against where it says it is.
fn central_directory(raw: &[u8]) -> Option<Vec<Entry>> {
    let tail = raw.len().saturating_sub(22 + 0xFFFF);
    let eocd = (tail..raw.len().saturating_sub(21))
        .rev()
        .find(|&p| raw[p..p + 4] == *b"PK")?;
    let count = le16(raw, eocd + 10)?;
    let cd_size = le32(raw, eocd + 12)?;
    let cd_off = le32(raw, eocd + 16)?;
    let real_cd = eocd.checked_sub(cd_size)?;
    let shift = real_cd.checked_sub(cd_off)?;
    let mut out = Vec::with_capacity(count);
    let mut p = real_cd;
    for _ in 0..count {
        if raw.get(p..p + 4)? != b"PK" {
            return None;
        }
        let (nlen, xlen, clen) = (le16(raw, p + 28)?, le16(raw, p + 30)?, le16(raw, p + 32)?);
        out.push(Entry {
            name: String::from_utf8_lossy(raw.get(p + 46..p + 46 + nlen)?).to_ascii_lowercase(),
            method: le16(raw, p + 10)? as u16,
            flags: le16(raw, p + 8)? as u16,
            csize: le32(raw, p + 20)?,
            size: le32(raw, p + 24)?,
            local: le32(raw, p + 42)? + shift,
        });
        p += 46 + nlen + xlen + clen;
    }
    Some(out)
}

fn extract(raw: &[u8], e: &Entry) -> Result<Vec<u8>, String> {
    let l = e.local;
    if raw.get(l..l + 4) != Some(b"PK") {
        return Err("zip entry header missing".into());
    }
    let (nlen, xlen) = (
        le16(raw, l + 26).unwrap_or(0),
        le16(raw, l + 28).unwrap_or(0),
    );
    let start = l + 30 + nlen + xlen;
    let data = raw
        .get(start..start + e.csize)
        .ok_or("zip entry truncated")?;
    inflate(e.method, e.flags, data, e.size)
        .ok_or_else(|| "damaged or unsupported zip entry".to_string())
}

fn inflate(method: u16, flags: u16, data: &[u8], size: usize) -> Option<Vec<u8>> {
    let out = match method {
        0 => data.to_vec(),
        8 => {
            let mut out = Vec::with_capacity(size);
            flate2::read::DeflateDecoder::new(data)
                .read_to_end(&mut out)
                .ok()?;
            out
        }
        6 => explode(data, size, flags).ok()?,
        _ => return None,
    };
    (out.len() == size).then_some(out)
}

/// Walk the local file headers of an archive whose central directory is
/// missing or damaged.
fn from_local_headers(raw: &[u8], exts: &[&str]) -> Option<Vec<u8>> {
    let mut best: Option<(Vec<u8>, bool)> = None;
    let mut p = 0;
    while raw.get(p..p + 4) == Some(b"PK") {
        let flags = le16(raw, p + 6)? as u16;
        let method = le16(raw, p + 8)? as u16;
        let (csize, size) = (le32(raw, p + 18)?, le32(raw, p + 22)?);
        let (nlen, xlen) = (le16(raw, p + 26)?, le16(raw, p + 28)?);
        let name = String::from_utf8_lossy(raw.get(p + 30..p + 30 + nlen)?).to_ascii_lowercase();
        let start = p + 30 + nlen + xlen;
        let data = raw.get(start..(start + csize).min(raw.len()))?;
        if let Some(out) = inflate(method, flags, data, size).filter(|o| !o.is_empty()) {
            let known = exts.iter().any(|e| name.ends_with(e));
            let better = match &best {
                None => true,
                Some((b, k)) => (known && !k) || (known == *k && out.len() > b.len()),
            };
            if better {
                best = Some((out, known));
            }
        }
        if csize == 0 {
            break;
        }
        p = start + csize;
    }
    best.map(|b| b.0)
}

/// LSB-first bit reader.
struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    acc: u64,
    n: u32,
}

impl Bits<'_> {
    #[inline]
    fn fill(&mut self) {
        while self.n <= 56 {
            let b = self.data.get(self.pos).copied().unwrap_or(0);
            self.pos += 1;
            self.acc |= (b as u64) << self.n;
            self.n += 8;
        }
    }
    #[inline]
    fn peek(&mut self, k: u32) -> u32 {
        self.fill();
        (self.acc & ((1u64 << k) - 1)) as u32
    }
    #[inline]
    fn skip(&mut self, k: u32) {
        self.acc >>= k;
        self.n -= k;
    }
    #[inline]
    fn get(&mut self, k: u32) -> u32 {
        let v = self.peek(k);
        self.skip(k);
        v
    }
    fn exhausted(&self) -> bool {
        self.pos > self.data.len() + 8
    }
}

/// A Shannon-Fano code as a 16-bit lookup: entry = symbol << 8 | length.
struct SfTree {
    table: Vec<u16>,
}

impl SfTree {
    /// Read a tree of `n` symbols: a count byte, then bytes holding
    /// (run length - 1) << 4 | (bit length - 1).
    fn read(data: &[u8], pos: &mut usize, n: usize) -> Result<SfTree, String> {
        let count = *data.get(*pos).ok_or("imploded data truncated")? as usize + 1;
        *pos += 1;
        let mut lens = Vec::with_capacity(n);
        for _ in 0..count {
            let b = *data.get(*pos).ok_or("imploded data truncated")?;
            *pos += 1;
            for _ in 0..(b >> 4) + 1 {
                lens.push((b & 15) + 1);
            }
        }
        if lens.len() != n {
            return Err("bad imploded code table".into());
        }
        // Codes: walk the symbols from the longest code to the shortest
        // (ties: highest symbol first), counting down from the top of a
        // 16-bit space.
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by_key(|&i| (lens[i], i));
        let mut codes = vec![0u16; n];
        let (mut code, mut step, mut last) = (0u32, 0u32, 0u8);
        for &i in order.iter().rev() {
            code = code.wrapping_add(step);
            if lens[i] != last {
                last = lens[i];
                step = 1 << (16 - last);
            }
            codes[i] = code as u16;
        }
        let mut table = vec![0u16; 1 << 16];
        for i in 0..n {
            let l = lens[i] as u32;
            // Codes are sent most significant bit first; the reader is
            // LSB first, so index by the reversed code.
            let rev = codes[i].reverse_bits() as u32 & ((1 << l) - 1);
            let mut k = rev;
            while k < 1 << 16 {
                table[k as usize] = (i as u16) << 8 | l as u16;
                k += 1 << l;
            }
        }
        Ok(SfTree { table })
    }

    #[inline]
    fn decode(&self, b: &mut Bits) -> u32 {
        let e = self.table[b.peek(16) as usize];
        b.skip((e & 0xFF) as u32);
        (e >> 8) as u32
    }
}

/// Decompress an imploded entry. `flags` bit 1: 8 KiB window (else 4
/// KiB); bit 2: literals are coded with a third tree (else sent raw).
pub fn explode(data: &[u8], size: usize, flags: u16) -> Result<Vec<u8>, String> {
    let big = flags & 2 != 0;
    let lit_tree = flags & 4 != 0;
    let mut pos = 0;
    let lit = if lit_tree {
        Some(SfTree::read(data, &mut pos, 256)?)
    } else {
        None
    };
    let len_t = SfTree::read(data, &mut pos, 64)?;
    let dist_t = SfTree::read(data, &mut pos, 64)?;
    let low_bits = if big { 7 } else { 6 };
    let min_len = if lit_tree { 3 } else { 2 };
    let mut b = Bits {
        data: &data[pos..],
        pos: 0,
        acc: 0,
        n: 0,
    };
    let mut out = Vec::with_capacity(size);
    while out.len() < size {
        if b.exhausted() {
            return Err("imploded data truncated".into());
        }
        if b.get(1) == 1 {
            let v = match &lit {
                Some(t) => t.decode(&mut b),
                None => b.get(8),
            };
            out.push(v as u8);
        } else {
            let low = b.get(low_bits);
            let dist = (dist_t.decode(&mut b) << low_bits | low) as usize + 1;
            let mut len = len_t.decode(&mut b) as usize;
            if len == 63 {
                len += b.get(8) as usize;
            }
            len += min_len;
            for _ in 0..len {
                if out.len() >= size {
                    break;
                }
                // Before the start of the output the window holds zeros.
                let v = if dist <= out.len() {
                    out[out.len() - dist]
                } else {
                    0
                };
                out.push(v);
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    /// A one-entry zip (stored or deflated), with `prefix` junk in front.
    fn zip(name: &str, data: &[u8], deflate: bool, prefix: &[u8]) -> Vec<u8> {
        let body = if deflate {
            let mut e =
                flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::default());
            e.write_all(data).unwrap();
            e.finish().unwrap()
        } else {
            data.to_vec()
        };
        let method: u16 = if deflate { 8 } else { 0 };
        let mut z = prefix.to_vec();
        let local = 0u32; // offsets as written by a tool that did not see the prefix
        z.extend_from_slice(b"PK\x03\x04");
        z.extend_from_slice(&20u16.to_le_bytes());
        z.extend_from_slice(&0u16.to_le_bytes());
        z.extend_from_slice(&method.to_le_bytes());
        z.extend_from_slice(&[0; 8]); // time, date, crc
        z.extend_from_slice(&(body.len() as u32).to_le_bytes());
        z.extend_from_slice(&(data.len() as u32).to_le_bytes());
        z.extend_from_slice(&(name.len() as u16).to_le_bytes());
        z.extend_from_slice(&0u16.to_le_bytes());
        z.extend_from_slice(name.as_bytes());
        z.extend_from_slice(&body);
        let cd = z.len() - prefix.len();
        z.extend_from_slice(b"PK\x01\x02");
        z.extend_from_slice(&[20, 0, 20, 0, 0, 0]);
        z.extend_from_slice(&method.to_le_bytes());
        z.extend_from_slice(&[0; 8]);
        z.extend_from_slice(&(body.len() as u32).to_le_bytes());
        z.extend_from_slice(&(data.len() as u32).to_le_bytes());
        z.extend_from_slice(&(name.len() as u16).to_le_bytes());
        z.extend_from_slice(&[0; 12]); // extra, comment, disk, attrs
        z.extend_from_slice(&local.to_le_bytes());
        z.extend_from_slice(name.as_bytes());
        let cd_size = z.len() - prefix.len() - cd;
        z.extend_from_slice(b"PK\x05\x06");
        z.extend_from_slice(&[0; 4]);
        z.extend_from_slice(&1u16.to_le_bytes());
        z.extend_from_slice(&1u16.to_le_bytes());
        z.extend_from_slice(&(cd_size as u32).to_le_bytes());
        z.extend_from_slice(&(cd as u32).to_le_bytes());
        z.extend_from_slice(&0u16.to_le_bytes());
        z
    }

    #[test]
    fn stored_and_deflated_entries() {
        let data: Vec<u8> = (0..5000u32).map(|i| (i * 7 % 251) as u8).collect();
        for deflate in [false, true] {
            let z = zip("game.bin", &data, deflate, &[]);
            assert!(is_zip(&z));
            assert_eq!(first_image(&z, &[".bin"]).unwrap(), data);
        }
    }

    #[test]
    fn bytes_in_front_of_the_archive() {
        // Seen in the wild: "PK00" in front of the first local header.
        let data = vec![0x42u8; 1000];
        let z = zip("game.bin", &data, true, b"PK00");
        assert!(is_zip(&z));
        assert_eq!(first_image(&z, &[".bin"]).unwrap(), data);
    }

    #[test]
    fn archive_without_a_directory() {
        let data = vec![0x17u8; 300];
        let mut z = zip("game.bin", &data, true, &[]);
        let cd = z.windows(4).position(|w| w == b"PK\x01\x02").unwrap();
        z.truncate(cd);
        assert!(!is_zip(&z) || first_image(&z, &[".bin"]).is_ok());
        assert_eq!(first_image(&z, &[".bin"]).unwrap(), data);
    }
}
