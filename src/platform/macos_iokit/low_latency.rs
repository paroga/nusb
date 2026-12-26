use std::{ffi::c_void, slice, sync::Arc};

use io_kit_sys::ret::IOReturn;
use log::warn;

use super::{
    iokit_c::{
        kUSBLowLatencyFrameListBuffer, kUSBLowLatencyReadBuffer, kUSBLowLatencyWriteBuffer,
        IOUSBIsocFrame, IOUSBLowLatencyIsocFrame, UInt32,
    },
    Interface,
};
use crate::transfer::{Allocator, Buffer, Direction};

/// Memory shared with the kernel, as required for low latency transfers.
struct SharedMemory {
    ptr: *mut c_void,
    interface: Arc<Interface>,
}

unsafe impl Send for SharedMemory {}
unsafe impl Sync for SharedMemory {}

impl SharedMemory {
    fn new(
        interface: &Arc<Interface>,
        len: usize,
        buffer_type: UInt32,
    ) -> Result<SharedMemory, IOReturn> {
        let ptr = interface
            .interface
            .low_latency_create_buffer(len, buffer_type)?;
        Ok(SharedMemory {
            ptr,
            interface: interface.clone(),
        })
    }
}

impl Drop for SharedMemory {
    fn drop(&mut self) {
        // SAFETY: allocated in `new`, and the owner doesn't use it anymore.
        if let Err(e) = unsafe {
            self.interface
                .interface
                .low_latency_destroy_buffer(self.ptr)
        } {
            warn!("Failed to free low latency buffer: {e:x}");
        }
    }
}

/// The memory for low latency isochronous transfers on an interface.
///
/// The kernel maps it once, and not for each transfer.
pub(crate) struct LowLatencyBuffer {
    /// The memory of a [`Buffer`] with [`Allocator::LowLatency`]
    data: SharedMemory,
    direction: Direction,
    /// Space for `max_packets` of [`IOUSBLowLatencyIsocFrame`]
    frames: SharedMemory,
    max_packets: usize,
}

impl LowLatencyBuffer {
    /// The `Buffer` must not be used after dropping the `LowLatencyBuffer`.
    pub(super) fn new(
        interface: &Arc<Interface>,
        direction: Direction,
        len: usize,
        max_packets: usize,
    ) -> Result<(LowLatencyBuffer, Buffer), IOReturn> {
        let len_u32 = len.try_into().expect("length overflow");
        let data_type = match direction {
            Direction::Out => kUSBLowLatencyWriteBuffer,
            Direction::In => kUSBLowLatencyReadBuffer,
        };
        let frames_len = max_packets
            .checked_mul(size_of::<IOUSBLowLatencyIsocFrame>())
            .expect("length overflow");

        let data = SharedMemory::new(interface, len, data_type)?;
        let frames = SharedMemory::new(interface, frames_len, kUSBLowLatencyFrameListBuffer)?;
        let buffer = Buffer {
            ptr: data.ptr.cast(),
            len: 0,
            requested_len: len_u32,
            capacity: len_u32,
            allocator: Allocator::LowLatency,
        };
        let low_latency = LowLatencyBuffer {
            data,
            direction,
            frames,
            max_packets,
        };
        Ok((low_latency, buffer))
    }

    /// Whether the buffer can be used for a low latency transfer.
    pub(super) fn supports(
        &self,
        interface: &Arc<Interface>,
        direction: Direction,
        packets: usize,
    ) -> bool {
        Arc::ptr_eq(&self.data.interface, interface)
            && self.direction == direction
            && packets <= self.max_packets
    }

    /// Prepare the frame list for a transfer of `frames`, of which there are at most `max_packets`.
    pub(super) fn set_frames(
        &mut self,
        frames: &[IOUSBIsocFrame],
    ) -> *mut IOUSBLowLatencyIsocFrame {
        assert!(frames.len() <= self.max_packets);
        let ptr: *mut IOUSBLowLatencyIsocFrame = self.frames.ptr.cast();
        for (i, f) in frames.iter().enumerate() {
            // SAFETY: there is space for `max_packets`, and no pending transfer, as this is `&mut`.
            unsafe {
                ptr.add(i).write(IOUSBLowLatencyIsocFrame {
                    frStatus: f.frStatus,
                    frReqCount: f.frReqCount,
                    frActCount: f.frActCount,
                    frTimeStamp: std::mem::zeroed(),
                })
            }
        }
        ptr
    }

    /// Get the results of a transfer.
    ///
    /// # Safety
    /// The transfer must have been completed, and `set_frames` called with this number of frames.
    pub(super) unsafe fn frames(&self, count: usize) -> &[IOUSBLowLatencyIsocFrame] {
        unsafe { slice::from_raw_parts(self.frames.ptr.cast(), count) }
    }
}
