use crate::saturn::disc::{Disc, SectorSource};
use chd::{Chd, metadata::Metadata};
use std::{fs::File, io::BufReader, path::Path};

struct Compressed {
    file: Chd<BufReader<File>>,
    hunk: Vec<u8>,
    packed: Vec<u8>,
    cached: Option<u32>,
}
#[derive(Clone, Copy)]
pub(super) struct Track {
    pub start: u32,
    pub end: u32,
    offset: u32,
    pub audio: bool,
    raw: bool,
}
pub(super) struct Media {
    pub tracks: Vec<Track>,
    compressed: Option<Compressed>,
    disc: Option<Disc>,
}
impl Media {
    pub fn open(path: &Path) -> Result<Self, String> {
        let mut tracks = vec![];
        if !path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("chd"))
        {
            let disc = Disc::open(path)?;
            for t in disc.tracks() {
                let start = t.start.saturating_sub(150);
                tracks.push(Track {
                    start,
                    end: start.saturating_add(t.sectors),
                    offset: 0,
                    audio: t.audio,
                    raw: true,
                });
            }
            return Ok(Self {
                tracks,
                compressed: None,
                disc: Some(disc),
            });
        }
        let mut file = Chd::open(
            BufReader::new(File::open(path).map_err(|e| e.to_string())?),
            None,
        )
        .map_err(|e| e.to_string())?;
        let metas: Vec<Metadata> = file
            .metadata_refs()
            .try_into()
            .map_err(|e: chd::Error| e.to_string())?;
        let (mut physical, mut logical) = (0u32, 0u32);
        for m in metas {
            let s = String::from_utf8_lossy(&m.value);
            if !s.starts_with("TRACK:") {
                continue;
            }
            let field = |k: &str| {
                s.split_ascii_whitespace()
                    .find_map(|f| f.strip_prefix(k))
                    .unwrap_or("")
            };
            let count = field("FRAMES:")
                .parse::<u32>()
                .map_err(|_| "invalid CHD track length")?;
            let gap = field("PREGAP:").parse::<u32>().unwrap_or(0);
            let skip = if field("PGTYPE:").starts_with('V') {
                gap
            } else {
                0
            };
            if count > 500000 || gap > count || tracks.len() >= 99 {
                return Err("invalid CD layout".into());
            }
            let audio = field("TYPE:") == "AUDIO";
            let start = logical + gap;
            logical = start + count - skip;
            if logical > 500000 {
                return Err("Disc exceeds CD address space".into());
            }
            tracks.push(Track {
                start,
                end: logical,
                offset: physical + skip,
                audio,
                raw: field("TYPE:") != "MODE1",
            });
            physical += count.next_multiple_of(4);
        }
        if tracks.is_empty()
            || file.header().hunk_size() % 2448 != 0
            || file.header().hunk_size() == 0
        {
            return Err("Expected a CD CHD".into());
        }
        let hunk = file.get_hunksized_buffer();
        Ok(Self {
            tracks,
            compressed: Some(Compressed {
                file,
                hunk,
                packed: vec![],
                cached: None,
            }),
            disc: None,
        })
    }
    pub fn sector(&mut self, lba: u32, out: &mut [u8; 2352]) -> bool {
        let Some(t) = self.tracks.iter().find(|t| lba >= t.start && lba < t.end) else {
            return false;
        };
        if let Some(d) = &mut self.disc {
            return d.read_raw(lba + 150, out);
        }
        let c = self.compressed.as_mut().unwrap();
        let loc = (t.offset + lba - t.start) as usize * 2448;
        let n = (loc / c.hunk.len()) as u32;
        if c.cached != Some(n) {
            c.cached = None;
            let Ok(mut h) = c.file.hunk(n) else {
                return false;
            };
            if h.read_hunk_in(&mut c.packed, &mut c.hunk).is_err() {
                return false;
            }
            c.cached = Some(n);
        }
        let i = loc % c.hunk.len();
        if t.raw {
            out.copy_from_slice(&c.hunk[i..i + 2352]);
            if t.audio {
                for p in out.chunks_exact_mut(2) {
                    p.swap(0, 1)
                }
            }
        } else {
            out.fill(0);
            out[16..2064].copy_from_slice(&c.hunk[i..i + 2048]);
        }
        true
    }
    pub fn data(&mut self, start: usize, len: usize) -> Result<Vec<u8>, String> {
        let mut out = vec![];
        let mut sector = [0; 2352];
        for i in start / 2048..(start + len).div_ceil(2048) {
            if !self.sector(i as u32, &mut sector) {
                return Err(format!("Unreadable boot sector {i}"));
            }
            out.extend_from_slice(&sector[16..2064]);
        }
        Ok(out[start % 2048..start % 2048 + len].to_vec())
    }
}
