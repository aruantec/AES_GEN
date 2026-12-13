//! AruanGEN — Sega console emulator cores. Each console is its own
//! module: the Mega Drive / Genesis (`md`) and the 32X (`mars`), which
//! runs on top of it.

pub mod archive;
pub mod dc;
pub mod mars;
pub mod saturn;
pub mod md;
pub mod scd;

#[cfg(feature = "host-gpu")]
pub mod present;

pub enum Picture {
    Cpu(std::sync::Arc<Vec<u32>>),
    #[cfg(feature = "host-gpu")]
    Gpu(present::Frame),
}

impl std::ops::Deref for Picture {
    type Target = std::sync::Arc<Vec<u32>>;

    fn deref(&self) -> &Self::Target {
        match self {
            Self::Cpu(p) => p,
            #[cfg(feature = "host-gpu")]
            Self::Gpu(p) => p.pixels(),
        }
    }
}
