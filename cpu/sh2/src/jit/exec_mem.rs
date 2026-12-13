//! Executable memory for generated code, W^X: the same pages are mapped
//! twice, once read+write (where code is written) and once read+execute
//! (where it runs), so nothing is ever writable and executable at once
//! and writing needs no protection changes (a file-mapping section on
//! Windows, a memfd on Linux). If that is unavailable, one mapping is
//! kept read+execute and made writable only while being written.

use std::ffi::c_void;

const PAGE: usize = 4096;

pub struct ExecMem {
    /// Where the code runs.
    exec: *mut u8,
    /// Where it is written (== exec when toggling protections).
    write: *mut u8,
    size: usize,
    dual: bool,
}

#[cfg(windows)]
mod os {
    use std::ffi::c_void;

    const MEM_COMMIT: u32 = 0x1000;
    const MEM_RESERVE: u32 = 0x2000;
    const MEM_RELEASE: u32 = 0x8000;
    const PAGE_READWRITE: u32 = 0x04;
    const PAGE_EXECUTE_READ: u32 = 0x20;
    const PAGE_EXECUTE_READWRITE: u32 = 0x40;
    const FILE_MAP_WRITE: u32 = 0x02;
    const FILE_MAP_READ: u32 = 0x04;
    const FILE_MAP_EXECUTE: u32 = 0x20;

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn VirtualAlloc(addr: *mut c_void, size: usize, kind: u32, prot: u32) -> *mut c_void;
        fn VirtualProtect(addr: *mut c_void, size: usize, prot: u32, old: *mut u32) -> i32;
        fn VirtualFree(addr: *mut c_void, size: usize, kind: u32) -> i32;
        fn CreateFileMappingW(
            file: isize,
            attrs: *mut c_void,
            prot: u32,
            size_hi: u32,
            size_lo: u32,
            name: *const u16,
        ) -> isize;
        fn MapViewOfFile(
            map: isize,
            access: u32,
            off_hi: u32,
            off_lo: u32,
            size: usize,
        ) -> *mut c_void;
        fn UnmapViewOfFile(addr: *const c_void) -> i32;
        fn CloseHandle(h: isize) -> i32;
    }

    /// (exec view, write view).
    pub unsafe fn alloc_dual(size: usize) -> Option<(*mut u8, *mut u8)> {
        unsafe {
            let h = CreateFileMappingW(
                -1,
                std::ptr::null_mut(),
                PAGE_EXECUTE_READWRITE,
                (size as u64 >> 32) as u32,
                size as u32,
                std::ptr::null(),
            );
            if h == 0 {
                return None;
            }
            let w = MapViewOfFile(h, FILE_MAP_READ | FILE_MAP_WRITE, 0, 0, size);
            let x = MapViewOfFile(h, FILE_MAP_READ | FILE_MAP_EXECUTE, 0, 0, size);
            // The views keep the section alive.
            CloseHandle(h);
            if w.is_null() || x.is_null() {
                if !w.is_null() {
                    UnmapViewOfFile(w);
                }
                if !x.is_null() {
                    UnmapViewOfFile(x);
                }
                return None;
            }
            Some((x as *mut u8, w as *mut u8))
        }
    }

    pub unsafe fn free_dual(x: *mut u8, w: *mut u8, _size: usize) {
        unsafe {
            UnmapViewOfFile(x as *const c_void);
            UnmapViewOfFile(w as *const c_void);
        }
    }

    pub unsafe fn alloc(size: usize) -> *mut u8 {
        unsafe {
            VirtualAlloc(
                std::ptr::null_mut(),
                size,
                MEM_COMMIT | MEM_RESERVE,
                PAGE_EXECUTE_READ,
            ) as *mut u8
        }
    }

    pub unsafe fn protect(p: *mut c_void, len: usize, writable: bool) -> bool {
        let mut old = 0u32;
        let prot = if writable {
            PAGE_READWRITE
        } else {
            PAGE_EXECUTE_READ
        };
        unsafe { VirtualProtect(p, len, prot, &mut old) != 0 }
    }

    pub unsafe fn free(p: *mut u8, _size: usize) {
        unsafe {
            VirtualFree(p as *mut c_void, 0, MEM_RELEASE);
        }
    }
}

#[cfg(target_os = "linux")]
mod os {
    use std::ffi::c_void;

    const PROT_READ: i32 = 1;
    const PROT_WRITE: i32 = 2;
    const PROT_EXEC: i32 = 4;
    const MAP_SHARED: i32 = 0x01;
    const MAP_PRIVATE: i32 = 0x02;
    const MAP_ANONYMOUS: i32 = 0x20;
    const MFD_CLOEXEC: u32 = 1;

    unsafe extern "C" {
        fn mmap(
            addr: *mut c_void,
            len: usize,
            prot: i32,
            flags: i32,
            fd: i32,
            off: i64,
        ) -> *mut c_void;
        fn mprotect(addr: *mut c_void, len: usize, prot: i32) -> i32;
        fn munmap(addr: *mut c_void, len: usize) -> i32;
        fn memfd_create(name: *const u8, flags: u32) -> i32;
        fn ftruncate(fd: i32, len: i64) -> i32;
        fn close(fd: i32) -> i32;
    }

    fn ok(p: *mut c_void) -> bool {
        p as isize != -1 && !p.is_null()
    }

    pub unsafe fn alloc_dual(size: usize) -> Option<(*mut u8, *mut u8)> {
        unsafe {
            let fd = memfd_create(c"sh2-code".as_ptr() as *const u8, MFD_CLOEXEC);
            if fd < 0 {
                return None;
            }
            if ftruncate(fd, size as i64) != 0 {
                close(fd);
                return None;
            }
            let w = mmap(
                std::ptr::null_mut(),
                size,
                PROT_READ | PROT_WRITE,
                MAP_SHARED,
                fd,
                0,
            );
            let x = mmap(
                std::ptr::null_mut(),
                size,
                PROT_READ | PROT_EXEC,
                MAP_SHARED,
                fd,
                0,
            );
            close(fd);
            if !ok(w) || !ok(x) {
                if ok(w) {
                    munmap(w, size);
                }
                if ok(x) {
                    munmap(x, size);
                }
                return None;
            }
            Some((x as *mut u8, w as *mut u8))
        }
    }

    pub unsafe fn free_dual(x: *mut u8, w: *mut u8, size: usize) {
        unsafe {
            munmap(x as *mut c_void, size);
            munmap(w as *mut c_void, size);
        }
    }

    pub unsafe fn alloc(size: usize) -> *mut u8 {
        let p = unsafe {
            mmap(
                std::ptr::null_mut(),
                size,
                PROT_READ | PROT_EXEC,
                MAP_PRIVATE | MAP_ANONYMOUS,
                -1,
                0,
            )
        };
        if ok(p) {
            p as *mut u8
        } else {
            std::ptr::null_mut()
        }
    }

    pub unsafe fn protect(p: *mut c_void, len: usize, writable: bool) -> bool {
        let prot = if writable {
            PROT_READ | PROT_WRITE
        } else {
            PROT_READ | PROT_EXEC
        };
        unsafe { mprotect(p, len, prot) == 0 }
    }

    pub unsafe fn free(p: *mut u8, size: usize) {
        unsafe {
            munmap(p as *mut c_void, size);
        }
    }
}

impl ExecMem {
    pub fn new(size: usize) -> Option<ExecMem> {
        let size = size.next_multiple_of(PAGE);
        // SAFETY: fresh mappings, owned by the result.
        if let Some((exec, write)) = unsafe { os::alloc_dual(size) } {
            return Some(ExecMem {
                exec,
                write,
                size,
                dual: true,
            });
        }
        let p = unsafe { os::alloc(size) };
        if p.is_null() {
            return None;
        }
        Some(ExecMem {
            exec: p,
            write: p,
            size,
            dual: false,
        })
    }

    /// Address code runs at.
    pub fn base(&self) -> u64 {
        self.exec as u64
    }

    pub fn size(&self) -> usize {
        self.size
    }

    /// Copy `bytes` to offset `off`.
    pub fn write(&mut self, off: usize, bytes: &[u8]) {
        assert!(off + bytes.len() <= self.size);
        if bytes.is_empty() {
            return;
        }
        // SAFETY: inside our mapping; single-threaded use, and no
        // generated code runs while we write.
        unsafe {
            if self.dual {
                std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.write.add(off), bytes.len());
                return;
            }
            let lo = off & !(PAGE - 1);
            let hi = (off + bytes.len()).next_multiple_of(PAGE);
            let p = self.exec.add(lo) as *mut c_void;
            assert!(os::protect(p, hi - lo, true), "cannot make code writable");
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.exec.add(off), bytes.len());
            assert!(
                os::protect(p, hi - lo, false),
                "cannot make code executable"
            );
        }
    }
}

impl Drop for ExecMem {
    fn drop(&mut self) {
        // SAFETY: our mappings, no longer used.
        unsafe {
            if self.dual {
                os::free_dual(self.exec, self.write, self.size);
            } else {
                os::free(self.exec, self.size);
            }
        }
    }
}
