//! The backup library of the built-in start-up: the BUP_* calls the
//! system library documents (BUP_Init through the vector at $06000358,
//! then BUP_SelPart, BUP_Format, BUP_Stat, BUP_Write, BUP_Read,
//! BUP_Delete, BUP_Dir, BUP_Verify, BUP_GetDate, BUP_SetDate through the
//! function table BUP_Init leaves at the library address, $06000354 points
//! to it) on the internal 32 KiB backup RAM (device 0) and, when one is
//! in the slot, the backup RAM cartridge (device 1, 512 KiB in 512-byte
//! blocks); the floppy answers "no device".
//!
//! Storage: 64-byte blocks (512 on the cartridge); blocks 0 and 1 hold "BackUpRam Format" four
//! times each (an unformatted RAM is formatted at BUP_Init, as the
//! console's start-up does). A file starts with a block whose first
//! longword is $80000000, followed by the name (11 bytes), the language
//! byte, the comment (10 bytes), the date (minutes since 1980), the data
//! size, the list of the file's further block numbers (16-bit, ending with
//! 0) and the data; further blocks start with a zero longword and carry 60
//! data bytes each.

use super::bus::Bus;
use super::hle;

pub const BLOCK: usize = 64;
/// The cartridge's block size.
pub const CART_BLOCK: usize = 512;
const MAGIC: &[u8; 16] = b"BackUpRam Format";
/// The library table: function i is at table + 4 + 4 i.
const FUNCS: u32 = 10;
pub const ID_INIT: u32 = 0x56;
const ID_BASE: u32 = 0x80;
pub const LIB_VAR: u32 = 0x0600_0354;

const NON: u32 = 1;
const UNFORMAT: u32 = 2;
const NOT_ENOUGH: u32 = 4;
const NOT_FOUND: u32 = 5;
const FOUND: u32 = 6;
const NO_MATCH: u32 = 7;

/// Service ids of the library functions (stubs in the ROM).
pub fn ids() -> std::ops::Range<u32> {
    ID_BASE..ID_BASE + FUNCS
}

pub fn formatted(ram: &[u8]) -> bool {
    (0..8).all(|i| &ram[i * 16..i * 16 + 16] == MAGIC)
}

pub fn format(ram: &mut [u8]) {
    ram.fill(0);
    for i in 0..8 {
        ram[i * 16..i * 16 + 16].copy_from_slice(MAGIC);
    }
}

fn r32(b: &[u8], o: usize) -> u32 {
    u32::from_be_bytes(b[o..o + 4].try_into().unwrap())
}

/// Files: (start block, name, language, comment, date, size, blocks).
struct File {
    start: usize,
    name: [u8; 11],
    lang: u8,
    comment: [u8; 10],
    date: u32,
    size: u32,
    blocks: Vec<usize>,
    skip: usize,
}

/// Block size of a device's storage: 64 bytes on the internal 32 KiB,
/// 512 on the larger cartridge.
fn block_of(ram: &[u8]) -> usize {
    if ram.len() > 0x8000 { CART_BLOCK } else { BLOCK }
}

fn data_blocks(size: usize, block: usize, blocks: usize) -> (usize, usize) {
    // The first block's header: 34 bytes + 2 per further block + the end
    // word. Find the smallest number of further blocks that fits.
    for extra in 0..blocks {
        let head = 34 + 2 * extra + 2;
        let room = block + extra * (block - 4) - head;
        if room >= size {
            return (extra, head);
        }
    }
    (blocks, block)
}

fn files(ram: &[u8]) -> Vec<File> {
    let block = block_of(ram);
    let blocks = ram.len() / block;
    let mut out = Vec::new();
    for b in 2..blocks {
        let o = b * block;
        if r32(ram, o) != 0x8000_0000 {
            continue;
        }
        let mut name = [0; 11];
        name.copy_from_slice(&ram[o + 4..o + 15]);
        let mut comment = [0; 10];
        comment.copy_from_slice(&ram[o + 16..o + 26]);
        let size = r32(ram, o + 30);
        let (extra, head) = data_blocks(size as usize, block, blocks);
        if extra >= blocks {
            continue;
        }
        let mut list = vec![b];
        let mut seen = vec![false; blocks];
        seen[b] = true;
        let stride = block - 4;
        let first = 1 + (block - 34) / 2;
        for i in 0..=extra {
            let pos = 30 + 2 * i;
            let p = list[pos / stride] * block + 4 + pos % stride;
            let next = u16::from_be_bytes([ram[p], ram[p + 1]]) as usize;
            if i == extra && next == 0 {
                out.push(File {
                    start: b, name, lang: ram[o + 15], comment, date: r32(ram, o + 26),
                    size, blocks: list.clone(), skip: head - 4,
                });
                break;
            }
            if i == extra || next < 2 || next >= blocks || seen[next] || r32(ram, next * block) != 0 {
                break;
            }
            seen[next] = true;
            list.push(next);
        }
        // A valid chain always wins, including fragmented files. Old
        // internal saves could overwrite the spilled table with payload.
        // Recover only the sole file with a contiguous first block list,
        // zero continuation markers and no conflicting file headers.
        if out.last().is_none_or(|f| f.start != b) && block == BLOCK && b == 2
            && head > block && list.iter().take(first).copied().eq(2..2 + first)
            && ram[3 * block..].chunks_exact(block).all(|c| c[..4] == [0; 4])
        {
            let end = 3 + (size as usize).div_ceil(stride);
            if end <= blocks {
                out.push(File {
                    start: b, name, lang: ram[o + 15], comment, date: r32(ram, o + 26),
                    size, blocks: (2..end).collect(), skip: stride,
                });
            }
        }
    }
    out
}

fn used(ram: &[u8]) -> Vec<bool> {
    let blocks = ram.len() / block_of(ram);
    let mut u = vec![false; blocks];
    u[0] = true;
    u[1] = true;
    for f in files(ram) {
        for b in f.blocks {
            if b < blocks {
                u[b] = true;
            }
        }
    }
    u
}

/// Data bytes of a file in order.
fn read_data(ram: &[u8], f: &File) -> Vec<u8> {
    let block = block_of(ram);
    f.blocks.iter().flat_map(|&b| {
        let p = b * block;
        ram[p + 4..p + block].iter().copied()
    }).skip(f.skip).take(f.size as usize).collect()
}

fn name_eq(a: &[u8; 11], b: &[u8]) -> bool {
    let n = b.iter().take(11).position(|&c| c == 0).unwrap_or(11.min(b.len()));
    let mut x = [0u8; 11];
    x[..n].copy_from_slice(&b[..n]);
    *a == x
}

fn get_bytes(bus: &mut Bus, a: u32, n: usize) -> Vec<u8> {
    (0..n as u32).map(|i| bus.read8(a + i)).collect()
}

fn put_bytes(bus: &mut Bus, a: u32, d: &[u8]) {
    bus.bup_writes.push((a, d.len() as u32));
    for (i, &v) in d.iter().enumerate() {
        bus.write8(a + i as u32, v);
    }
}

/// The backup cartridge's data, when one is in the slot.
fn cart_read(bus: &mut Bus) -> Option<Vec<u8>> {
    bus.cart.backup().map(|m| m.to_vec())
}

/// Stores the backup cartridge's data (marks it dirty for the front end).
fn cart_write(bus: &mut Bus, data: &[u8]) {
    if let Some(m) = bus.cart.backup_mut() {
        m.copy_from_slice(data);
    }
}

/// A device's storage, copied out: 0 = the internal backup RAM, 1 = the
/// cartridge (None = not connected; the floppy never is).
fn device(bus: &mut Bus, dev: u32) -> Option<Vec<u8>> {
    match dev {
        0 => Some(bus.bram.to_vec()),
        1 => cart_read(bus),
        _ => None,
    }
}

fn store(bus: &mut Bus, dev: u32, ram: &[u8]) {
    match dev {
        0 => {
            bus.bram.copy_from_slice(ram);
            bus.bram_dirty = true;
        }
        1 => cart_write(bus, ram),
        _ => {}
    }
}

/// BUP_Init (lib, work, config[3]).
pub fn init(bus: &mut Bus, args: [u32; 6]) -> u32 {
    let lib = args[0];
    for i in 0..FUNCS {
        let a = lib + 4 + i * 4;
        let v = hle::service_stub(ID_BASE + i);
        put_bytes(bus, a, &v.to_be_bytes());
    }
    // $06000354 keeps pointing at the start-up ROM's copy of the table:
    // Sega Rally clears the start of its library area after BUP_Init and
    // then calls BUP_Stat through $354 (with the table at the library
    // address it jumped to 0 once Start reached its save menu).
    put_bytes(bus, LIB_VAR, &hle::BUP_TABLE.to_be_bytes());
    // BupConfig per device (unit id, partitions): built-in memory 1 / 1,
    // external cartridge 2 / 1 when one is connected, the floppy none
    // (0 = not connected).
    let cart = cart_read(bus).is_some();
    let cfg = args[2];
    for (i, (u, p)) in [(1u16, 1u16), if cart { (2, 1) } else { (0, 0) }, (0, 0)].iter().enumerate() {
        let a = cfg + i as u32 * 4;
        put_bytes(bus, a, &u.to_be_bytes());
        put_bytes(bus, a + 2, &p.to_be_bytes());
    }
    if !formatted(&bus.bram) {
        format(&mut bus.bram);
        bus.bram_dirty = true;
    }
    0
}

/// The library functions (id = base + index).
pub fn call(bus: &mut Bus, id: u32, args: [u32; 6]) -> u32 {
    let dev = args[0];
    let f = id - ID_BASE;
    // BUP_GetDate / BUP_SetDate need no device.
    if f == 8 {
        // (date, BupDate*): year-1980, month, day, hour, minute, weekday
        let m = args[0] as u64;
        let (y, mo, d, wd, h, mi, _) = super::smpc::civil(m * 60);
        put_bytes(bus, args[1], &[(y - 1980) as u8, mo as u8, d as u8, h as u8, mi as u8, wd as u8]);
        return 0;
    }
    if f == 9 {
        let b = get_bytes(bus, args[0], 6);
        let secs = super::smpc::to_secs(1980 + b[0] as u32, b[1] as u32, b[2] as u32, b[3] as u32, b[4] as u32, 0);
        return (secs / 60) as u32;
    }
    let Some(mut ram) = device(bus, dev) else {
        return NON;
    };
    if f != 1 && !formatted(&ram) {
        return UNFORMAT;
    }
    let (r, changed) = on_device(bus, f, args, &mut ram);
    if changed {
        store(bus, dev, &ram);
    }
    r
}

/// Function `f` on one device's storage: (answer, storage changed).
fn on_device(bus: &mut Bus, f: u32, args: [u32; 6], ram: &mut [u8]) -> (u32, bool) {
    let block = block_of(ram);
    let blocks = ram.len() / block;
    match f {
        // BUP_SelPart
        0 => (0, false),
        // BUP_Format
        1 => {
            format(ram);
            (0, true)
        }
        // BUP_Stat (device, datasize, BupStat*)
        2 => {
            let free = used(ram).iter().filter(|&&u| !u).count() as u32;
            // The last word is compared with the blocks a save needs
            // (Cotton 2 asks for 49 blocks and refuses to start with
            // "insufficient storage" when it is smaller): the free blocks.
            let words = [ram.len() as u32, blocks as u32, block as u32, free * block as u32, free, free];
            for (i, w) in words.iter().enumerate() {
                put_bytes(bus, args[2] + i as u32 * 4, &w.to_be_bytes());
            }
            (0, false)
        }
        // BUP_Write (device, BupDir*, data, wmode)
        3 => {
            let dir = get_bytes(bus, args[1], 36);
            let size = r32(&dir, 28);
            let old = files(ram).into_iter().find(|f| name_eq(&f.name, &dir[..12]));
            if let Some(o) = &old {
                if args[3] != 0 {
                    return (FOUND, false);
                }
                ram[o.start * block..o.start * block + 4].fill(0);
            }
            let (extra, _) = data_blocks(size as usize, block, blocks);
            let u = used(ram);
            let free: Vec<usize> = (2..blocks).filter(|&b| !u[b]).collect();
            if free.len() < extra + 1 {
                if let Some(o) = &old {
                    ram[o.start * block..o.start * block + 4].copy_from_slice(&0x8000_0000u32.to_be_bytes());
                }
                return (NOT_ENOUGH, false);
            }
            let data = get_bytes(bus, args[2], size as usize);
            let start = free[0];
            let o = start * block;
            ram[o..o + block].fill(0);
            ram[o..o + 4].copy_from_slice(&0x8000_0000u32.to_be_bytes());
            let n = dir[..12].iter().take(11).position(|&c| c == 0).unwrap_or(11);
            ram[o + 4..o + 4 + n].copy_from_slice(&dir[..n]);
            ram[o + 15] = dir[23];
            let c = dir[12..23].iter().take(10).position(|&c| c == 0).unwrap_or(10);
            ram[o + 16..o + 16 + c].copy_from_slice(&dir[12..12 + c]);
            ram[o + 26..o + 30].copy_from_slice(&dir[24..28]);
            ram[o + 30..o + 34].copy_from_slice(&size.to_be_bytes());
            // Stream the allocation list, terminator and payload over
            // the same chain, excluding each continuation's marker.
            let mut bytes = free[1..=extra].iter()
                .flat_map(|&b| (b as u16).to_be_bytes())
                .chain([0, 0])
                .chain(data)
                .chain(std::iter::repeat(0));
            for (i, &b) in free[..=extra].iter().enumerate() {
                let p = b * block;
                if i != 0 {
                    ram[p..p + 4].fill(0);
                }
                let offset = if i == 0 { 34 } else { 4 };
                for dst in &mut ram[p + offset..p + block] {
                    *dst = bytes.next().unwrap();
                }
            }
            (0, true)
        }
        // BUP_Read (device, name, data) / BUP_Verify
        4 | 7 => {
            let name = get_bytes(bus, args[1], 12);
            let Some(fl) = files(ram).into_iter().find(|fl| name_eq(&fl.name, &name)) else {
                return (NOT_FOUND, false);
            };
            let data = read_data(ram, &fl);
            if f == 4 {
                put_bytes(bus, args[2], &data);
                (0, false)
            } else {
                let mem = get_bytes(bus, args[2], data.len());
                (if mem == data { 0 } else { NO_MATCH }, false)
            }
        }
        // BUP_Delete (device, name)
        5 => {
            let name = get_bytes(bus, args[1], 12);
            let Some(fl) = files(ram).into_iter().find(|fl| name_eq(&fl.name, &name)) else {
                return (NOT_FOUND, false);
            };
            ram[fl.start * block..fl.start * block + 4].fill(0);
            (0, true)
        }
        // BUP_Dir (device, name prefix, table size, BupDir*): the number
        // of files whose name starts with the prefix.
        6 => {
            let prefix = get_bytes(bus, args[1], 12);
            let n = prefix.iter().position(|&c| c == 0).unwrap_or(11).min(11);
            let list: Vec<File> = files(ram).into_iter().filter(|fl| fl.name[..n] == prefix[..n]).collect();
            for (i, fl) in list.iter().take(args[2] as usize).enumerate() {
                let mut e = [0u8; 36];
                e[..11].copy_from_slice(&fl.name);
                e[12..22].copy_from_slice(&fl.comment);
                e[23] = fl.lang;
                e[24..28].copy_from_slice(&fl.date.to_be_bytes());
                e[28..32].copy_from_slice(&fl.size.to_be_bytes());
                e[32..34].copy_from_slice(&(fl.blocks.len() as u16).to_be_bytes());
                put_bytes(bus, args[3] + i as u32 * 36, &e);
            }
            (list.len() as u32, false)
        }
        _ => (0, false),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn write_read_dir_delete_round_trip() {
        let mut bus = Bus::new(Vec::new(), true);
        init(&mut bus, [0x0600_4000, 0, 0x0600_5000, 0, 0, 0]);
        assert!(formatted(&bus.bram));
        let dir = 0x0600_6000;
        let mut e = [0u8; 36];
        e[..8].copy_from_slice(b"GAME_001");
        e[12..16].copy_from_slice(b"SAVE");
        e[28..32].copy_from_slice(&300u32.to_be_bytes());
        put_bytes(&mut bus, dir, &e);
        let data: Vec<u8> = (0..300u32).map(|i| (i * 7) as u8).collect();
        put_bytes(&mut bus, 0x0600_7000, &data);
        assert_eq!(call(&mut bus, ID_BASE + 3, [0, dir, 0x0600_7000, 0, 0, 0]), 0);
        put_bytes(&mut bus, 0x0600_8000, b"GAME_001\0\0\0\0");
        assert_eq!(call(&mut bus, ID_BASE + 4, [0, 0x0600_8000, 0x0600_9000, 0, 0, 0]), 0);
        assert_eq!(get_bytes(&mut bus, 0x0600_9000, 300), data);
        put_bytes(&mut bus, 0x0600_8100, b"GAME\0");
        assert_eq!(call(&mut bus, ID_BASE + 6, [0, 0x0600_8100, 4, 0x0600_A000, 0, 0]), 1);
        assert_eq!(call(&mut bus, ID_BASE + 3, [0, dir, 0x0600_7000, 1, 0, 0]), FOUND);
        assert_eq!(call(&mut bus, ID_BASE + 5, [0, 0x0600_8000, 0, 0, 0, 0]), 0);
        assert_eq!(call(&mut bus, ID_BASE + 4, [0, 0x0600_8000, 0x0600_9000, 0, 0, 0]), NOT_FOUND);
        assert_eq!(call(&mut bus, ID_BASE + 2, [1, 0, 0, 0, 0, 0]), NON);
    }

    #[test]
    fn large_save_spans_allocation_table_and_reads_legacy_blocks() {
        let mut bus = Bus::new(Vec::new(), true);
        init(&mut bus, [0x0600_4000, 0, 0x0600_5000, 0, 0, 0]);
        let dir = 0x0600_6000;
        let src = 0x0600_7000;
        let dst = 0x0600_9000;
        let data: Vec<_> = (0..1856).map(|i| (i * 13 + 7) as u8).collect();
        put_bytes(&mut bus, dir, b"LARGE");
        put_bytes(&mut bus, dir + 28, &1856u32.to_be_bytes());
        put_bytes(&mut bus, src, &data);
        assert_eq!(call(&mut bus, ID_BASE + 3, [0, dir, src, 0, 0, 0]), 0);
        assert_eq!(call(&mut bus, ID_BASE + 4, [0, dir, dst, 0, 0, 0]), 0);
        assert_eq!(get_bytes(&mut bus, dst, data.len()), data);
        // Old writes put the payload directly in continuation blocks,
        // overwriting the part of the list beyond the first block.
        for (i, chunk) in data.chunks(60).enumerate() {
            let at = (3 + i) * 64;
            bus.bram[at..at + 64].fill(0);
            bus.bram[at + 4..at + 4 + chunk.len()].copy_from_slice(chunk);
        }
        assert_eq!(call(&mut bus, ID_BASE + 7, [0, dir, src, 0, 0, 0]), 0);
    }

    #[test]
    fn cartridge_storage_uses_512_byte_blocks() {
        let mut bus = Bus::new(Vec::new(), true);
        let mut ram = vec![0u8; 0x8_0000];
        format(&mut ram);
        let dir = 0x0600_6000;
        let mut e = [0u8; 36];
        e[..7].copy_from_slice(b"CARTSAV");
        e[28..32].copy_from_slice(&3000u32.to_be_bytes());
        put_bytes(&mut bus, dir, &e);
        let data: Vec<u8> = (0..3000u32).map(|i| (i * 13 + 1) as u8).collect();
        put_bytes(&mut bus, 0x0600_7000, &data);
        assert_eq!(on_device(&mut bus, 3, [1, dir, 0x0600_7000, 0, 0, 0], &mut ram), (0, true));
        assert_eq!(on_device(&mut bus, 2, [1, 0, 0x0600_8000, 0, 0, 0], &mut ram), (0, false));
        let stat: Vec<u32> = (0..6).map(|i| u32::from_be_bytes(get_bytes(&mut bus, 0x0600_8000 + i * 4, 4).try_into().unwrap())).collect();
        // 3000 bytes: the first block's 512 - 48 header bytes + 5 more blocks.
        assert_eq!(&stat[..5], &[0x8_0000, 1024, 512, (1024 - 2 - 6) * 512, 1024 - 2 - 6]);
        put_bytes(&mut bus, 0x0600_8100, b"CARTSAV\0\0\0\0\0");
        assert_eq!(on_device(&mut bus, 4, [1, 0x0600_8100, 0x0600_9000, 0, 0, 0], &mut ram), (0, false));
        assert_eq!(get_bytes(&mut bus, 0x0600_9000, 3000), data);
        // No cartridge in the slot: device 1 answers "no device".
        assert_eq!(call(&mut bus, ID_BASE + 2, [1, 0, 0x0600_8000, 0, 0, 0]), NON);
    }

    #[test]
    fn the_library_table_survives_the_library_area_being_cleared() {
        let mut bus = Bus::new(hle::rom(), true);
        let lib = 0x0604_2A00;
        init(&mut bus, [lib, 0x0604_6A00, 0x0600_5000, 0, 0, 0]);
        put_bytes(&mut bus, lib, &[0; 0x28]);
        let table = u32::from_be_bytes(get_bytes(&mut bus, LIB_VAR, 4).try_into().unwrap());
        for i in 0..FUNCS {
            let e = u32::from_be_bytes(get_bytes(&mut bus, table + 4 + i * 4, 4).try_into().unwrap());
            assert_eq!(e, hle::service_stub(ID_BASE + i), "BUP function {i}");
        }
    }

    #[test]
    fn the_backup_cartridge_is_device_1() {
        use crate::saturn::cart::{Cart, Cartridge};
        let mut bus = Bus::new(hle::rom(), true);
        bus.cart = Cart::new(Cartridge::Backup);
        // BupConfig: built-in memory (1, 1), the cartridge (2, 1).
        init(&mut bus, [0x0604_2A00, 0x0604_6A00, 0x0600_5000, 0, 0, 0]);
        assert_eq!(get_bytes(&mut bus, 0x0600_5004, 4), [0, 2, 0, 1]);
        let dir = 0x0600_6000;
        let mut e = [0u8; 36];
        e[..6].copy_from_slice(b"ONCART");
        e[28..32].copy_from_slice(&700u32.to_be_bytes());
        put_bytes(&mut bus, dir, &e);
        let data: Vec<u8> = (0..700u32).map(|i| (i * 3 + 7) as u8).collect();
        put_bytes(&mut bus, 0x0600_7000, &data);
        assert!(!bus.cart.take_dirty());
        assert_eq!(call(&mut bus, ID_BASE + 3, [1, dir, 0x0600_7000, 0, 0, 0]), 0);
        assert!(bus.cart.take_dirty(), "the front end sees the cartridge changed");
        // On the cartridge, not in the internal RAM.
        put_bytes(&mut bus, 0x0600_8000, b"ONCART\0\0\0\0\0\0");
        assert_eq!(call(&mut bus, ID_BASE + 4, [0, 0x0600_8000, 0x0600_9000, 0, 0, 0]), NOT_FOUND);
        assert_eq!(call(&mut bus, ID_BASE + 4, [1, 0x0600_8000, 0x0600_9000, 0, 0, 0]), 0);
        assert_eq!(get_bytes(&mut bus, 0x0600_9000, 700), data);
        // A read does not mark it changed.
        assert!(!bus.cart.take_dirty());
        // Its status: 512 KiB in 512-byte blocks.
        assert_eq!(call(&mut bus, ID_BASE + 2, [1, 0, 0x0600_A000, 0, 0, 0]), 0);
        assert_eq!(get_bytes(&mut bus, 0x0600_A004, 8), [0, 0, 4, 0, 0, 0, 2, 0]);
    }
}
