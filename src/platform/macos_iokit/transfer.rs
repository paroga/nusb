use std::{
    mem::{self, ManuallyDrop},
    sync::Arc,
};

use io_kit_sys::ret::{kIOReturnIsoTooOld, kIOReturnSuccess, IOReturn};

use super::{
    iokit_c::{kUSBLowLatencyIsochTransferKey, IOUSBIsocFrame, IOUSBLowLatencyIsocFrame},
    Interface, LowLatencyBuffer,
};
use crate::{
    transfer::{
        iso::IsoPacket, Allocator, Buffer, Completion, Direction, IsoBuffer, IsoCompletion,
    },
    Speed,
};

pub struct TransferData {
    pub(super) buf: *mut u8,
    pub(super) capacity: u32,
    pub(super) requested_len: u32,
    pub(super) actual_len: u32,
    pub(super) status: IOReturn,
    allocator: Allocator,

    /// The packets of an isochronous transfer
    packets: Vec<IsoPacket>,
    /// `packets` as passed to IOKit
    pub(super) iso_frames: Vec<IOUSBIsocFrame>,
    /// Owns the memory of `buf`, if allocated with [`Allocator::LowLatency`]
    low_latency: Option<LowLatencyBuffer>,
    /// Whether the results are in `low_latency` instead of `iso_frames`
    is_low_latency: bool,
}

impl Drop for TransferData {
    fn drop(&mut self) {
        drop(Buffer {
            ptr: self.buf,
            len: 0,
            requested_len: 0,
            capacity: self.capacity,
            allocator: self.allocator,
        });
    }
}

impl TransferData {
    pub(super) fn new() -> TransferData {
        let mut empty = ManuallyDrop::new(Vec::with_capacity(0));
        TransferData {
            buf: empty.as_mut_ptr(),
            capacity: 0,
            requested_len: 0,
            actual_len: 0,
            status: kIOReturnSuccess,
            allocator: Allocator::Default,
            packets: Vec::new(),
            iso_frames: Vec::new(),
            low_latency: None,
            is_low_latency: false,
        }
    }

    pub fn put_buffer(&mut self, buffer: Buffer, direction: Direction) {
        // Assumes that there is no previous buffer; this would leak it
        debug_assert!(self.capacity == 0);
        let buffer = ManuallyDrop::new(buffer);
        self.buf = buffer.ptr;
        self.capacity = buffer.capacity;
        self.allocator = buffer.allocator;
        self.actual_len = 0;
        self.requested_len = match direction {
            Direction::Out => buffer.len,
            Direction::In => buffer.requested_len,
        };
    }

    pub fn put_iso_buffer(&mut self, buffer: IsoBuffer, direction: Direction) {
        let IsoBuffer {
            low_latency,
            data,
            packets,
        } = buffer;
        self.put_buffer(data, direction);
        self.iso_frames.clear();
        self.iso_frames
            .extend(packets.iter().map(|p| IOUSBIsocFrame {
                // Remains if the frame is not executed.
                frStatus: kIOReturnIsoTooOld,
                // Not submitted if this doesn't fit, see `iso_packets_fit`.
                frReqCount: p.requested_len.try_into().unwrap_or(u16::MAX),
                frActCount: 0,
            }));
        self.packets = packets;
        self.low_latency = low_latency;
        self.is_low_latency = false;
    }

    /// Prepare for a low latency transfer, if the buffer supports it.
    pub fn low_latency_frames(
        &mut self,
        interface: &Arc<Interface>,
        direction: Direction,
    ) -> Option<*mut IOUSBLowLatencyIsocFrame> {
        let low_latency = self
            .low_latency
            .as_mut()
            .filter(|l| l.supports(interface, direction, self.iso_frames.len()))?;
        self.is_low_latency = true;
        Some(low_latency.set_frames(&self.iso_frames))
    }

    /// Whether IOKit supports the length of all packets.
    pub fn iso_packets_fit(&self) -> bool {
        self.packets
            .iter()
            .all(|p| p.requested_len <= u16::MAX as u32)
    }

    /// # Safety
    /// The transfer must have been completed to initialize the buffer. The direction must be correct.
    pub unsafe fn take_completion(&mut self, direction: Direction) -> Completion {
        let status = super::status_to_transfer_result(self.status);

        let mut empty = ManuallyDrop::new(Vec::new());
        let ptr = mem::replace(&mut self.buf, empty.as_mut_ptr());
        let capacity = mem::replace(&mut self.capacity, 0);
        let len = match direction {
            Direction::Out => self.requested_len,
            Direction::In => self.actual_len,
        };
        let requested_len = mem::replace(&mut self.requested_len, 0);
        let actual_len = mem::replace(&mut self.actual_len, 0) as usize;

        let buffer = Buffer {
            ptr,
            len,
            requested_len,
            capacity,
            allocator: mem::replace(&mut self.allocator, Allocator::Default),
        };

        Completion {
            status,
            actual_len,
            buffer,
        }
    }

    /// # Safety
    /// The transfer must have been completed. The direction must be correct.
    pub unsafe fn take_iso_completion(&mut self, direction: Direction) -> IsoCompletion {
        let Completion { buffer, status, .. } = unsafe { self.take_completion(direction) };
        let mut packets = mem::take(&mut self.packets);
        let low_latency = self.low_latency.take();
        if let Some(l) = low_latency.as_ref().filter(|_| self.is_low_latency) {
            for (f, r) in self
                .iso_frames
                .iter_mut()
                .zip(unsafe { l.frames(packets.len()) })
            {
                f.frStatus = r.frStatus;
                f.frActCount = r.frActCount;
            }
        }
        for (p, f) in packets.iter_mut().zip(&self.iso_frames) {
            p.actual_len = f.frActCount as u32;
            let not_executed =
                [kIOReturnIsoTooOld, kUSBLowLatencyIsochTransferKey].contains(&f.frStatus);
            p.status = match status {
                // The transfer was rejected or cancelled before this packet.
                Err(e) if not_executed => Err(e),
                _ => super::status_to_transfer_result(f.frStatus),
            };
        }
        IsoCompletion {
            buffer: IsoBuffer {
                low_latency,
                ..IsoBuffer::from_transfer(buffer, packets)
            },
            status,
        }
    }
}

unsafe impl Send for TransferData {}
unsafe impl Sync for TransferData {}

/// The number of 1 ms bus frames taken by `packets` service intervals.
///
/// `None` if `interval` (the `bInterval` of the endpoint) is invalid, or if it isn't a whole number
/// of frames. As transfers start with a frame, there would be a gap before the next one.
pub(super) fn iso_frame_span(speed: Speed, interval: u8, packets: usize) -> Option<u64> {
    if !(1..=16).contains(&interval) {
        return None;
    }
    let intervals = packets as u64 * (1 << (interval - 1));
    match speed {
        Speed::Low => None,
        Speed::Full => Some(intervals),
        // The interval is in microframes
        _ => (intervals % 8 == 0).then_some(intervals / 8),
    }
}

#[test]
fn test_iso_frame_span() {
    assert_eq!(iso_frame_span(Speed::Full, 1, 8), Some(8));
    assert_eq!(iso_frame_span(Speed::High, 1, 8), Some(1));
    assert_eq!(iso_frame_span(Speed::High, 4, 8), Some(8));
    assert_eq!(iso_frame_span(Speed::High, 5, 1), Some(2));
    assert_eq!(iso_frame_span(Speed::Super, 1, 4), None);
    assert_eq!(iso_frame_span(Speed::Super, 1, 12), None);
    assert_eq!(iso_frame_span(Speed::High, 0, 8), None);
    assert_eq!(iso_frame_span(Speed::High, 17, 8), None);
}

#[test]
fn test_iso_completion() {
    use crate::transfer::TransferError;
    let mut t = TransferData::new();

    t.put_iso_buffer(IsoBuffer::new(Buffer::new(16), 2, 8), Direction::In);
    unsafe { t.buf.write_bytes(1, 3) };
    t.iso_frames[0].frActCount = 3;
    t.iso_frames[0].frStatus = kIOReturnSuccess;
    t.status = io_kit_sys::ret::kIOReturnAborted;
    assert!(t.iso_packets_fit());
    let c = unsafe { t.take_iso_completion(Direction::In) };
    let error = Err(TransferError::Cancelled);
    assert!(c.buffer.packets().eq([Ok(&[1; 3][..]), error]));

    t.put_iso_buffer(IsoBuffer::new(Buffer::new(140000), 2, 70000), Direction::In);
    assert!(!t.iso_packets_fit());
    t.status = io_kit_sys::ret::kIOReturnBadArgument;
    let c = unsafe { t.take_iso_completion(Direction::In) };
    let error = Err(TransferError::InvalidArgument);
    assert!(c.buffer.packets().eq([error; 2]));
}
