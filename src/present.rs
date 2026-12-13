//! Device shared with the host display. Install before opening a renderer.
use std::sync::{Arc, OnceLock};
use wgpu::{Adapter, Buffer, BufferUsages as Usage, Device, Queue};

type Host = (Adapter, Device, Queue);
static HOST: OnceLock<Host> = OnceLock::new();

pub fn install(adapter: &Adapter, device: &Device, queue: &Queue) {
    let _ = HOST.set((adapter.clone(), device.clone(), queue.clone()));
}

pub(crate) fn host() -> Option<&'static Host> {
    HOST.get()
}

#[derive(Default)]
pub(crate) struct Pool(Vec<Arc<Buffer>>);

impl Pool {
    // The consumer holds its lease through queue submission. The next write
    // on that queue is then ordered after the last display read.
    pub fn copy(
        &mut self,
        enc: &mut wgpu::CommandEncoder,
        src: &Buffer,
        offset: u64,
        bytes: u64,
    ) -> Option<Frame> {
        let (_, dev, _) = host()?;
        if bytes == 0 || bytes > dev.limits().max_storage_buffer_binding_size as u64 {
            return None;
        }
        let buffer = if let Some(b) = self
            .0
            .iter()
            .find(|b| Arc::strong_count(b) == 1 && b.size() >= bytes)
        {
            b.clone()
        } else {
            self.0.retain(|b| Arc::strong_count(b) > 1);
            if self.0.len() >= 5 {
                return None;
            }
            let b = Arc::new(dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("display frame"),
                size: bytes,
                usage: Usage::STORAGE | Usage::COPY_DST | Usage::COPY_SRC,
                mapped_at_creation: false,
            }));
            self.0.push(b.clone());
            b
        };
        enc.copy_buffer_to_buffer(src, offset, &buffer, 0, bytes);
        Some(Frame {
            buffer,
            bytes,
            pixels: OnceLock::new(),
        })
    }
}

#[derive(Debug)]
pub struct Frame {
    pub buffer: Arc<Buffer>,
    bytes: u64,
    pixels: OnceLock<Arc<Vec<u32>>>,
}

impl Frame {
    // Only CPU consumers such as savestate thumbnails need this copy.
    pub fn pixels(&self) -> &Arc<Vec<u32>> {
        self.pixels.get_or_init(|| {
            let (_, dev, q) = host().unwrap();
            let staging = dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("display snapshot"),
                size: self.bytes,
                usage: Usage::COPY_DST | Usage::MAP_READ,
                mapped_at_creation: false,
            });
            let mut enc = dev.create_command_encoder(&Default::default());
            enc.copy_buffer_to_buffer(&self.buffer, 0, &staging, 0, self.bytes);
            let submission = q.submit([enc.finish()]);
            let slice = staging.slice(..);
            slice.map_async(wgpu::MapMode::Read, |_| {});
            let _ = dev.poll(wgpu::PollType::Wait {
                submission_index: Some(submission),
                timeout: None,
            });
            let Ok(view) = slice.get_mapped_range() else {
                return Arc::new(vec![0; self.bytes as usize / 4]);
            };
            let pixels = view
                .chunks_exact(4)
                .map(|p| u32::from_le_bytes(p.try_into().unwrap()))
                .collect();
            drop(view);
            staging.unmap();
            Arc::new(pixels)
        })
    }
}
